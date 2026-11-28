#!/usr/bin/env python3
"""Three independent actions in one terminal; the C++ client owns each Goal."""

import fcntl
import argparse
import json
import math
import os
import selectors
import shlex
import signal
import subprocess
import sys
import time
from dataclasses import asdict, dataclass
from pathlib import Path

import yaml

from demo_run_record import ManagedProcess, RunRecord, process_identity, process_inventory
from demo_robot_observation import IdleNotReady, RobotObservation
from demo_runtime_manifest import verify
from tool_assembly import load_tool_assembly, validate_tcp_configuration


WORK_JOINTS = [-math.pi, math.pi/2, -math.pi/2, math.pi/2, math.pi/2, math.radians(-65)]


@dataclass(frozen=True)
class ActionSpec:
    kind: str
    label: str
    cycles: int

    @property
    def quantity(self):
        if self.kind == 'knead':
            return f'一个动作连续 {self.cycles} 圈'
        return f'{self.cycles} 次'


ACTIONS = (ActionSpec('push', '推', 3), ActionSpec('press', '按', 10), ActionSpec('knead', '揉', 3))


@dataclass
class ActionRun:
    spec: ActionSpec
    task_id: str
    directory: str
    submitted: bool = False
    goal_uuid: str | None = None
    result: dict | None = None
    command_id: int | None = None
    status: str = 'preparing'
    event_start: int = 0


class EnableSequenceFailure(RuntimeError):
    pass


class Demo:
    def __init__(self, workspace, knead_args=()):
        self.ws = Path(workspace).resolve()
        self.knead_args = list(knead_args)
        self.record = RunRecord(self.ws)
        self.children = []
        self.observer = None
        self.client = None
        self.interrupted = False
        self.execution_submitted = False
        self.safe_to_close = True
        self.client_events = []
        self.pending_event_bytes = b''
        self.event_reader = None
        self.command_id = 0
        self.result = None
        self.lock = None
        self.configuration_number = 0
        self.action = None
        self.actions = []

    def interrupt(self, *_):
        self.interrupted = True
        if self.execution_submitted and self.client and self.client.process.poll() is None:
            # Python's handler only latches intent; the main loop logs and signals.
            self.cancel_pending = True

    def check(self):
        if self.record.failed.is_set():
            if self.execution_submitted:
                self.request_cancel('logging failure')
            raise RuntimeError('logging failed; no further task submission')
        for child in self.children:
            if child.name in ('real-system', 'real-task', 'client') and child.process.poll() is not None:
                raise RuntimeError(f'{child.name} exited unexpectedly: {child.process.returncode}')
        if self.interrupted:
            if self.execution_submitted:
                if not getattr(self, 'cancel_signaled', False):
                    self.request_cancel('Ctrl-C')
                    self.cancel_pending = False
            else:
                raise InterruptedError('preparation canceled; no further actions submitted')

    def request_cancel(self, reason):
        if getattr(self, 'cancel_signaled', False):
            return
        self.cancel_signaled = True
        self.record.event('cancel_intent', reason=reason)
        if self.client and self.client.process.poll() is None:
            self.client.signal(signal.SIGINT)
            print('已请求取消，等待同一任务的停止和恢复确认。', flush=True)

    def spawn(self, name, argv, *, stdin=False):
        self.check()
        child = ManagedProcess(self.record, name, argv, stdin=stdin)
        self.children.append(child)
        return child

    def foreground(self, name, argv, timeout=30):
        child = self.spawn(name, argv)
        deadline = time.monotonic() + timeout
        while child.process.poll() is None:
            self.check()
            if time.monotonic() >= deadline:
                error = EnableSequenceFailure if name == 'enable-sequence' else RuntimeError
                raise error(f'{name} timeout; inspect the raw logs')
            if self.observer:
                self.observer.spin()
            else:
                time.sleep(.02)
        if child.finish() != 0:
            error = EnableSequenceFailure if name == 'enable-sequence' else RuntimeError
            raise error(f'{name} failed; see {name}.stdout.log / {name}.stderr.log')

    def confirm(self, text, expected=''):
        print(text, flush=True)
        selector = selectors.DefaultSelector()
        selector.register(sys.stdin, selectors.EVENT_READ)
        try:
            while True:
                self.check()
                if self.observer:
                    self.observer.spin()
                if selector.select(.05):
                    line = sys.stdin.readline()
                    if not line:
                        raise InterruptedError('terminal input closed')
                    answer = line.strip()
                    self.record.event('operator_confirmation', prompt=text, answer=answer)
                    if answer != expected:
                        raise InterruptedError('operator did not confirm')
                    return
        finally:
            selector.close()

    def read_events(self):
        if self.event_reader is None:
            path = self.record.path/'client.events.jsonl'
            if not path.exists():
                return []
            self.event_reader = path.open('rb')
        self.pending_event_bytes += self.event_reader.read()
        rows = []
        while b'\n' in self.pending_event_bytes:
            line, self.pending_event_bytes = self.pending_event_bytes.split(b'\n', 1)
            row = json.loads(line)
            self.record.event('client_event', payload=row)
            self.client_events.append(row)
            self.observe_client_event(row)
            if row['event'] == 'error':
                self.record.fault(row['message'], origin='formal_client',
                                  client_event=row, raw_log='client.events.jsonl')
            rows.append(row)
        return rows

    def observe_client_event(self, row):
        action = self.action
        if action is None or not action.submitted:
            return
        kind = row['event']
        if kind in ('goal_accepted', 'late_goal_accepted'):
            if row.get('task_id') != action.task_id or row.get('revision') != 1:
                return
            uuid = row['goal_uuid']
            if any(other is not action and other.goal_uuid == uuid for other in self.actions):
                self.record.event('old_goal_event_ignored', payload=row)
                return
            if action.goal_uuid is not None and uuid != action.goal_uuid:
                raise RuntimeError('current action received a different Goal UUID')
            action.goal_uuid = self.record.goal_uuid = uuid
        elif kind in ('feedback', 'result', 'goal_request'):
            data = yaml.safe_load(row['ros_message_yaml'])
            revision = data.get('task_revision', data.get('revision'))
            # Journal context can change before an old feedback callback arrives.
            if data.get('task_id') != action.task_id or revision != 1:
                return
            if kind == 'result':
                if not action.goal_uuid or row.get('goal_uuid') != action.goal_uuid:
                    raise RuntimeError('result task/revision/Goal identity mismatch')
                action.result = self.result = row
            elif kind == 'feedback' and data.get('current_segment_id') == action.spec.kind + '_1':
                phase = row['phase']
                if phase != getattr(self, 'last_phase', None):
                    self.last_phase = phase
                    print(f'{action.spec.label}：阶段 {phase}，{row.get("segment", "")}', flush=True)

    def wait_event(self, name, timeout, *, command_id=None):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.check()
            self.read_events()
            for row in self.client_events:
                if row['event'] == name and (command_id is None or row.get('command_id') == command_id):
                    return row
            if self.observer:
                self.observer.spin()
            else:
                time.sleep(.02)
        raise RuntimeError(f'client event {name} timed out; outcome must be inspected')

    def command(self, line, timeout=30):
        self.command_id += 1
        self.client.send(line)
        done = self.wait_event('command_complete', timeout, command_id=self.command_id)
        if done['state_unknown'] or done['recovery_required']:
            self.safe_to_close = False
            raise RuntimeError('formal client retains UNKNOWN or recovery responsibility')
        return done

    def query(self, task=None):
        line = '--query-state' if task is None else f'--task-id {task} --query-state'
        before = len(self.client_events)
        done = self.command(line)
        states = [r for r in self.client_events[before:] if r['event'] == 'state' and
                  r.get('task_id') == (task if task is not None else 'manual_task')]
        if done['exit_code'] != 0 or len(states) != 1:
            raise RuntimeError('state query did not produce one valid response')
        row = states[0]
        if row['active']:
            self.safe_to_close = False
            raise RuntimeError('another task is active')
        if task and row['response_task_id'] != task:
            raise RuntimeError('final task identity mismatch')
        if (row['response_task_id'] and row['phase'] in (8, 9, 10, 11) and
            (not row['stop_confirmed'] or not row['recovery_confirmed'])):
            self.safe_to_close = False
            raise RuntimeError('server retains unconfirmed stop/recovery; inspect the existing task')
        return row

    def startup(self):
        from ament_index_python.packages import get_package_prefix
        if os.environ.get('ROS_DOMAIN_ID') != '66' or os.environ.get('ROS_LOCALHOST_ONLY') != '0':
            raise RuntimeError('requires real domain 66 and localhost-only=0')
        self.lock = (self.ws/'.agents/free-space-demo.lock').open('a')
        try:
            fcntl.flock(self.lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError('another unified demo owns the startup lock')
        inventory = process_inventory()
        self.record.save('processes-before.json', inventory)
        # Other ROS domains may be used for isolated software tests; a driver
        # or an unreadable/unspecified control process is always a blocker.
        blockers = [p for p in inventory if p.get('role') != 'ros_daemon' and
                    (p['domain'] in ('66', '<unset>', '<unreadable>') or
                     any('jaka_driver' in a for a in p['argv'][:2]))]
        if blockers:
            print(json.dumps(blockers, ensure_ascii=False, indent=2), flush=True)
            raise RuntimeError('existing control processes detected; no second system started')
        self.record.archive()
        self.record.save('runtime-manifest.json', verify(self.ws))
        prefixes = {p: get_package_prefix(p) for p in
                    ('massage_task_client', 'jaka_driver', 'massage_task', 'massage_description', 'moveit_ros_move_group')}
        for name, prefix in prefixes.items():
            if not Path(prefix).resolve().is_relative_to(self.ws):
                # The existing shutdown overlay is a documented local symlink.
                if name != 'moveit_ros_move_group' or Path(prefix) != self.ws/'.native/moveit_shutdown_overlay':
                    raise RuntimeError(f'package from another workspace: {name}={prefix}')
        self.record.save('runtime-prefixes.json', prefixes)
        self.tool_assembly = load_tool_assembly(Path(prefixes['massage_description']) / 'share/massage_description')
        self.record.save('tool-assembly.json', self.tool_assembly)
        self.client_exe = str(Path(prefixes['massage_task_client'])/'lib/massage_task_client/manual_task_client')
        help_text = subprocess.check_output([self.client_exe, '--help'], text=True)
        if '--event-log' not in help_text or '--cancel-on-interrupt' not in help_text:
            raise RuntimeError('client binary is stale; build the affected packages first')
        # Validate overrides through the formal parser before any controller startup.
        self.foreground('knead-profile-preflight', [self.client_exe, '--dry-run',
            '--cycle-segment', 'profile_preflight,knead,0,0,0,3', *self.knead_args])
        for name, path in (
                ('client' , Path(self.client_exe)),
                ('driver', Path(prefixes['jaka_driver'])/'lib/jaka_driver/jaka_driver')):
            self.record.save(name + '-binary.json', dict(path=str(path), sha256=__import__('hashlib').sha256(path.read_bytes()).hexdigest()))
        self.record.save('parameters.json', dict(robot_ip='192.0.2.10', domain=66,
                         execution_mode='free_space', cycles=[a.cycles for a in ACTIONS],
                         actions=[asdict(a) for a in ACTIONS], push_length_m=.08,
                         press_stroke_m=.004, press_hold_s=0, knead_cli_overrides=self.knead_args,
                         knead_effective_source="formal C++ dry-run request", work_joints_rad=WORK_JOINTS,
                         force_control=False, whole_task_preplanning=False))
        self.observer = RobotObservation(self.record)
        self.record.stage = 'startup'
        print('启动唯一真机系统……', flush=True)
        self.spawn('real-system', ['ros2', 'launch', 'massage_bringup', 'real.launch.py',
                   'robot_ip:=192.0.2.10', 'connect:=true', 'auto_login:=false',
                   'start_move_group:=true', 'use_massage_head:=true', 'use_rviz:=false',
                   'auto_home:=false', 'native_world_wrench_confirmed:=false'])
        self.observer.wait_services(['/jaka_driver/login', '/jaka_driver/power_on', '/jaka_driver/enable_robot'], self.check)
        self.observer.lifecycle_owner(self.check)
        print('登录、上电、使能……', flush=True)
        self.foreground('enable-sequence', [sys.executable, str(self.ws/'scripts/real_enable_robot.py')], timeout=65)
        self.observer.wait_services(['/get_planning_scene'], self.check)
        self.spawn('real-task', ['ros2', 'launch', 'massage_bringup', 'technique_task_real.launch.py',
                   'start_real_system:=false', 'enable_native_force_backend:=false',
                   'enable_whole_task_preplanning:=false'])
        self.observer.wait_services(['/massage_task/get_technique_task_state',
                                    '/massage_task/execute_technique_task/_action/send_goal'], self.check)
        self.client = self.spawn('client', [self.client_exe, '--environment', 'real', '--session',
                                  '--cancel-on-interrupt', '--event-log', str(self.record.path/'client.events.jsonl')], stdin=True)
        self.wait_event('session_ready', 15)
        self.query()

    def verify_sources(self):
        verify(self.ws)
        for relative, sha in self.record.manifest.items():
            if __import__('hashlib').sha256((self.ws/relative).read_bytes()).hexdigest() != sha:
                raise RuntimeError(f'source/configuration changed during this run: {relative}')

    def begin_action(self, spec, index):
        self.check()
        if not self.safe_to_close or self.execution_submitted:
            raise RuntimeError('previous action stop/recovery is not confirmed')
        if self.action is not None and self.action.status != 'succeeded':
            raise RuntimeError('previous action did not succeed; remaining actions forbidden')
        if index != len(self.actions) + 1 or ACTIONS[index-1] != spec:
            raise RuntimeError('action order mismatch; never repeat a submitted action')
        task_id = 'real_free_space_' + self.record.path.name.replace('-', '_') + '_' + spec.kind
        directory = f'actions/{index:02d}-{spec.kind}'
        (self.record.path/directory).mkdir(mode=0o700, parents=True, exist_ok=False)
        self.action = ActionRun(spec, task_id, directory, event_start=len(self.client_events))
        self.actions.append(self.action)
        self.record.task_id, self.record.goal_uuid = task_id, None
        self.result, self.last_phase = None, None
        self.configuration_number = 0
        if hasattr(self, 'sample_configuration'):
            del self.sample_configuration
        self.record.stage = spec.kind + ':preparation'
        self.record.save(directory + '/action.json', asdict(self.action))
        self.record.event('action_started', action=asdict(self.action))
        print(f'\n第 {index}/3 组：{spec.label} {spec.quantity}。', flush=True)

    def action_file(self, name):
        return self.action.directory + '/' + name

    def action_summaries(self):
        by_kind = {action.spec.kind: action for action in self.actions}
        return [asdict(by_kind[spec.kind]) if spec.kind in by_kind else
                dict(spec=asdict(spec), status='not_started', submitted=False)
                for spec in ACTIONS]

    def preparation_idle(self):
        if self.execution_submitted:
            raise RuntimeError('preparation wait cannot retry after task submission')
        reported = None
        while True:
            self.check()
            try:
                current = self.observer.idle(check=self.check)
                self.check()
                if reported is not None:
                    print('已确认新鲜反馈和关节停稳，继续准备。', flush=True)
                return current
            except IdleNotReady as error:
                reason = str(error)
                self.record.event('preparation_wait', reason=reason, execution_submitted=False)
                self.check()
                if reason != reported:
                    print(f'继续等待：{reason}。可按 Ctrl-C 取消启动。', flush=True)
                    reported = reason

    def configuration(self):
        from std_srvs.srv import Trigger
        from massage_msgs.srv import GetAdmittanceState, GetRapidRate, GetToolDriveState
        self.record.stage = self.action.spec.kind + ':configuration'
        self.preparation_idle()
        self.observer.unique_graph(task=True)
        if self.observer.latest['tcp'][1].header.frame_id != 'jaka_user_frame_0':
            raise RuntimeError('actual cabinet user frame differs from the world frame model')
        tool = json.loads(self.observer.call('/jaka_driver/get_tool_configuration', Trigger).message)
        self.configuration_number += 1
        self.record.save(self.action_file(f'tool-configuration-{self.configuration_number}.json'), tool)
        validate_tcp_configuration(tool, self.tool_assembly)
        rate = self.observer.call('/jaka_driver/get_rapid_rate', GetRapidRate)
        if not math.isfinite(rate.rapid_rate) or not 0 < rate.rapid_rate <= 1:
            raise RuntimeError('invalid rapid rate')
        drive = self.observer.call('/jaka_driver/get_tool_drive_state', GetToolDriveState)
        force = self.observer.call('/jaka_driver/get_admittance_state', GetAdmittanceState)
        if drive.enabled or force.force_control_enabled or force.manual_admittance_commanded or not force.control_idle:
            raise RuntimeError('tool drive, force mode or control ownership not idle')
        configuration = dict(tool=tool, rapid_rate=rate.rapid_rate)
        if hasattr(self, 'sample_configuration') and configuration != self.sample_configuration:
            raise RuntimeError('tool configuration or rapid rate changed after sampling; no task sent')
        self.sample_configuration = configuration
        return rate.rapid_rate

    def prepare_point(self):
        from rosidl_runtime_py.convert import message_to_yaml
        action = self.action
        spec = action.spec
        self.record.stage = spec.kind + ':sampling'
        current = self.preparation_idle()
        self.observer.unique_graph(task=True)
        sample = dict(unit='rad', order=[f'J{i}' for i in range(1, 7)], joints=list(current.position),
                      source='unique jaka_driver SDK get_joint_position',
                      sdk_feedback_header=dict(sec=current.header.stamp.sec, nanosec=current.header.stamp.nanosec),
                      captured_at=__import__('datetime').datetime.now().astimezone().isoformat(),
                      target_id=spec.kind + '_reference', point_semantics='common-reference')
        self.record.save(self.action_file('joint_sample.json'), sample)
        self.record.save(self.action_file('joint_position.yaml'), message_to_yaml(current).encode())
        model_path = self.record.path/self.action_file('robot.urdf')
        point_path = self.record.path/self.action_file('workpoint.json')
        self.foreground(spec.kind + '-model-expansion', ['xacro', 'src/massage_description/urdf/jaka_s5_massage.urdf.xacro',
                        'use_massage_head:=true', 'use_rviz_sim:=false', '-o', str(model_path)])
        self.foreground(spec.kind + '-workpoint-conversion', [sys.executable, 'scripts/prepare_joint_workpoint.py',
                        '--input', str(self.record.path/self.action_file('joint_sample.json')),
                        '--urdf', str(model_path),
                        '--model-config', 'src/massage_description/config/controller_example_kinematics.yaml',
                        '--tool-config', 'src/massage_description/urdf/massage_head.xacro',
                        '--output', str(point_path)])
        self.preparation_idle()
        archive = json.loads(point_path.read_text())
        q = [archive['work_point']['position'][k] for k in ('x', 'y', 'z')]
        tcp = self.observer.latest['tcp'][1]
        if tcp.header.frame_id != 'jaka_user_frame_0':
            raise RuntimeError('TCP feedback uses a different user frame')
        actual = [v/1000 for v in (tcp.twist.linear.x, tcp.twist.linear.y, tcp.twist.linear.z)]
        if not all(math.isfinite(v) for v in q + actual) or math.dist(q, actual) > .001:
            raise RuntimeError('offline tool-tip FK disagrees with cabinet TCP by more than 1 mm')
        xyz = ','.join(format(v, '.17g') for v in q)
        args = ['--task-id', action.task_id, '--revision', '1', '--execute', '--confirm-real-execution']
        segment = f'{spec.kind}_1,{spec.kind},{xyz},{spec.cycles}' + (',0' if spec.kind == 'press' else '')
        args += ['--cycle-segment', segment]
        if spec.kind == 'knead':
            args += self.knead_args
        self.record.save(self.action_file('request.json'), dict(task_id=action.task_id, revision=1,
                         action=asdict(spec), point_m=q, session_args=args))
        self.foreground(spec.kind + '-offline-validation', [self.client_exe, '--environment', 'real', '--dry-run'] + args)
        print(f'{spec.label}参考点 P（m）：{q}', flush=True)
        if spec.kind == 'push':
            print(f'推终点：{[q[0], q[1]+.08, q[2]]}；+Y 80 mm / 112.702 mm/s。', flush=True)
        elif spec.kind == 'press':
            print(f'按最低点：{[q[0], q[1], q[2]-.004]}；-Z 4 mm 后上返 / 峰速 8 mm/s / 保持 0 s。', flush=True)
        else:
            # Decode the exact frozen C++ request; no Python profile defaults/formulas.
            dry = (self.record.path/(spec.kind + '-offline-validation.stdout.log')).read_text()
            frozen = yaml.safe_load(dry.split('DRY_RUN_GOAL_BEGIN\n', 1)[1].split('DRY_RUN_GOAL_END', 1)[0])
            segment = frozen['segments'][0]
            profiles = json.loads(dry.split('DRY_RUN_KNEAD_PROFILES_BEGIN\n', 1)[1]
                                  .split('DRY_RUN_KNEAD_PROFILES_END', 1)[0])
            if len(profiles) != 1:
                raise RuntimeError('formal dry-run must provide exactly one effective knead profile')
            profile = profiles[0]
            if (profile['segment_id'] != segment['segment_id'] or
                    profile['profile_version'] != 2 or segment['knead_profile_version'] != 2 or
                    segment['knead_cycle_duration'] != 0 or
                    profile['cycles'] != segment['knead_cycles'] or profile['cycles'] != spec.cycles):
                raise RuntimeError('formal dry-run knead profile does not match the frozen whole-action request')
            radius = profile['radius_m'] * 1000
            peak = profile['peak_speed_m_s'] * 1000
            ramp = profile['ramp_duration_s']
            self.record.save(self.action_file('effective-knead-profile.json'),
                             dict(**profile, radius_mm=radius, peak_mm_s=peak, ramp_s=ramp,
                                  source='formal C++ frozen dry-run Goal'))
            print(f'揉首点：{[q[0]+radius/1000, q[1], q[2]]}；一个动作连续 {profile["cycles"]} 圈；'
                  f'半径 {radius:g} mm / 峰速 {peak:g} mm/s / 只在首尾各缓变 {ramp:g} s；'
                  f'总路长 {profile["total_distance_m"]*1000:.6f} mm / '
                  f'总参考时长 {profile["total_duration_s"]:.6f} s。', flush=True)
            passages = '；'.join(f'第 {p["circle"]} 圈界 {p["time_s"]:.6f} s / '
                                 f'{p["speed_m_s"]*1000:g} mm/s' for p in profile['circle_passages'])
            if passages:
                print(f'{passages}；圈界连续经过，不归零、不等待停稳。', flush=True)
        print(f'本组 {spec.quantity}；经 work 进场 → {spec.label} → 回 work。\n'
              'work=[-180,90,-90,90,90,-65] deg。', flush=True)
        print(f'当前柜端速度倍率：{self.sample_configuration["rapid_rate"]}；以上为名义参数。', flush=True)
        return shlex.join(args)

    def execute(self, line):
        action = self.action
        if action is None:
            raise RuntimeError('no prepared action')
        if action.submitted or self.execution_submitted:
            raise RuntimeError('this action already submitted its only task; never resend')
        self.check()
        self.verify_sources()
        self.configuration()
        for name in ('jaka_driver', 'move_group', 'technique_task_real_node'):
            self.observer.parameters(name, self.check, directory=action.directory)
        self.query()
        self.check()
        self.record.stage = action.spec.kind + ':execution'
        self.execution_submitted = True
        self.safe_to_close = False
        self.command_id += 1
        action.submitted, action.command_id, action.status = True, self.command_id, 'running'
        self.record.event('action_submitted', action=asdict(action))
        self.client.send(line)
        done = self.wait_event('command_complete', 940, command_id=self.command_id)
        if done['state_unknown'] or done['recovery_required']:
            raise RuntimeError('UNKNOWN/recovery responsibility retained; never resend')
        if action.result is None:
            current_events = [row for row in self.client_events[action.event_start:]
                              if row.get('task_id') == action.task_id and row.get('revision') == 1]
            if (any(row['event'] == 'goal_request' for row in current_events) and
                not any(row['event'] == 'goal_rejected' for row in current_events)):
                raise RuntimeError('request sent without a confirmed result')
            self.observer.idle()
            self.safe_to_close = True
            self.execution_submitted = False
            action.status = 'failed'
            raise RuntimeError('request refused before sending a Goal')
        result = action.result
        data = yaml.safe_load(result['ros_message_yaml'])
        if (data['task_id'] != action.task_id or data['task_revision'] != 1 or
            result['goal_uuid'] != action.goal_uuid):
            raise RuntimeError('result task/revision identity mismatch')
        self.record.save(self.action_file('result.json'), result)
        if not result['stop_confirmed'] or not result['recovery_confirmed'] or result['recovery_required']:
            raise RuntimeError('stop or recovery unconfirmed')
        state = self.query(self.record.task_id)
        state_data = yaml.safe_load(state['ros_message_yaml'])
        if state_data['task_revision'] != 1 or state_data['phase'] != result['phase']:
            raise RuntimeError('final state revision mismatch')
        if not state['stop_confirmed'] or not state['recovery_confirmed']:
            raise RuntimeError('final server state did not confirm stop/recovery')
        self.record.save(self.action_file('final-state.json'), state)
        # rclcpp_action::ResultCode uses ROS GoalStatus: SUCCEEDED=4.
        succeeded = result['result_code'] == 4 and result['success'] and result['phase'] == 8 and done['exit_code'] == 0
        self.observer.idle(expected_joints=WORK_JOINTS if succeeded else None)
        self.safe_to_close = True
        self.execution_submitted = False
        action.status = 'failed'
        if succeeded:
            if (data['completed_segments'] != 1 or data['completed_repetitions'] != 1 or
                data['completed_cycles'] != action.spec.cycles):
                raise RuntimeError('final single-action completion counters mismatch')
            confirmed = False
            for event in self.client_events[action.event_start:]:
                if event['event'] == 'feedback':
                    feedback = yaml.safe_load(event['ros_message_yaml'])
                    if (feedback.get('task_id') == action.task_id and feedback.get('task_revision') == 1 and
                        feedback.get('current_segment_id') == action.spec.kind + '_1' and
                        feedback.get('cycle_progress_known') and feedback.get('completed_cycles') == action.spec.cycles and
                        feedback.get('total_cycles') == action.spec.cycles):
                        confirmed = True
            if not confirmed:
                raise RuntimeError('current action cycle feedback evidence missing')
            action.status = 'succeeded'
            self.record.save(self.action_file('summary.json'), asdict(action))
            self.record.event('action_completed', action=asdict(action))
            print(f'{action.spec.label}完成：{action.spec.quantity}，已回 work 并确认停稳。', flush=True)
            return 0
        action.status = 'canceled' if result['phase'] == 9 else 'failed'
        self.record.save(self.action_file('summary.json'), asdict(action))
        self.record.event('action_completed', action=asdict(action))
        print(f'任务未完成：phase={result["phase"]}；停止和恢复已确认。', flush=True)
        return 3

    def hold(self):
        self.record.event('protected_hold', safe_to_close=False)
        try:
            self.record.save('protected-summary.json', dict(result=self.result, safe_to_close=False,
                             actions=self.action_summaries(),
                             logging_complete=not self.record.failed.is_set(),
                             logging_errors=self.record.failures,
                             processes=[p.identity for p in self.children]))
        except Exception:
            pass
        print('结果或停止状态未确认：保留客户端及系统，不重发、不自动返程。\n'
              '可输入 state 查询；本入口不会自动杀死驱动。日志：' + str(self.record.path), flush=True)
        while True:
            try:
                # Keep collectors alive even after input EOF or repeated Ctrl-C.
                selector = selectors.DefaultSelector()
                selector.register(sys.stdin, selectors.EVENT_READ)
                ready = selector.select(1)
                selector.close()
                if ready and sys.stdin.readline().strip() == 'state' and self.client.process.poll() is None:
                    self.client.send(f'--task-id {self.record.task_id} --query-state')
                if self.observer:
                    self.observer.spin()
                time.sleep(.05)
                self.read_events()
            except Exception as error:
                print(f'诊断查询异常：{error}', flush=True)
                time.sleep(1)

    def cleanup(self):
        self.record.stage = 'cleanup'
        errors = []
        if self.client and self.client.process.poll() is None:
            try:
                self.client.send('quit')
                self.client.finish(5)
            except Exception as error:
                self.record.exception(error)
                try:
                    self.client.shutdown()
                except Exception as shutdown_error:
                    errors.append(str(shutdown_error))
        for child in reversed(self.children):
            if child is self.client:
                continue
            try:
                child.shutdown()
            except Exception as error:
                errors.append(str(error))
                self.record.exception(error)
        if self.observer:
            self.observer.close()
        after = process_inventory()
        remains = [row for child in self.children for row in child.members()]
        self.record.save('processes-after.json', after)
        self.record.save('summary.json', dict(result=self.result, safe_to_close=self.safe_to_close,
                         actions=self.action_summaries(),
                         all_actions_succeeded=all(a['status'] == 'succeeded' for a in self.action_summaries()),
                         completed_cycles=sum(a.result['completed_cycles'] for a in self.actions
                                              if a.status == 'succeeded'),
                         logging_complete=not self.record.failed.is_set(), logging_errors=self.record.failures,
                         fault_count=self.record.fault_count, fault_log='faults.jsonl',
                         cleanup_errors=errors, owned_remaining=remains))
        if remains or errors or self.record.failed.is_set():
            raise RuntimeError('cleanup/logging incomplete; see summary.json')

    def run(self):
        signal.signal(signal.SIGINT, self.interrupt)
        signal.signal(signal.SIGTERM, self.interrupt)
        print('日志目录：' + str(self.record.path), flush=True)
        code = 2
        try:
            self.startup()
            for index, spec in enumerate(ACTIONS, 1):
                self.begin_action(spec, index)
                self.confirm(f'人工移到{spec.label}的自由空间参考位置，确认全程无接触、退出拖动并停稳后按 Enter。')
                self.configuration()
                line = self.prepare_point()
                self.confirm(f'确认本组{spec.label} {spec.quantity}的现场完整路线和上述参数，按 Enter 执行。')
                code = self.execute(line)
                if code != 0:
                    break
                self.check()
            if code == 0:
                print('全部完成：推 3 次、按 10 次、揉一个动作连续 3 圈，共 16 个周期。', flush=True)
        except Exception as error:
            code = 2
            if self.action is not None and self.action.status not in ('succeeded', 'canceled'):
                self.action.status = ('unconfirmed' if not self.safe_to_close else
                                      'canceled' if isinstance(error, InterruptedError) else 'failed')
            if isinstance(error, EnableSequenceFailure):
                self.record.event('enable_sequence_failed', message=str(error), raw_logs='enable-sequence.*.log')
            else:
                self.record.exception(error)
            print(f'停止推进：{error}\n日志：{self.record.path}', flush=True)
            if not self.safe_to_close:
                if self.execution_submitted:
                    self.request_cancel('execution exception')
                self.hold()
        finally:
            if self.safe_to_close:
                try:
                    self.cleanup()
                except Exception as error:
                    self.record.exception(error)
                    print(f'清理异常：{error}', flush=True)
                    code = 2
        return code


def main():
    parser = argparse.ArgumentParser(description='单终端自由空间三组；本入口会连接真机，运行前需当次授权。')
    for name in ('knead-radius-mm', 'knead-peak-speed-mm-s', 'knead-ramp-s'):
        parser.add_argument('--'+name, type=str, help='透传正式 C++ 请求；默认 12.5 mm / 50 mm/s / 0.2 s')
    options = parser.parse_args()
    knead_args = []
    for name, value in vars(options).items():
        if value is not None:
            knead_args += ['--'+name.replace('_', '-'), value]
    if not sys.stdin.isatty():
        print('需要交互终端以完成每组两次 Enter 确认。', file=sys.stderr)
        return 2
    try:
        return Demo(Path(__file__).resolve().parents[1], knead_args).run()
    except Exception as error:
        import traceback
        traceback.print_exc()
        return 2


if __name__ == '__main__':
    sys.exit(main())
