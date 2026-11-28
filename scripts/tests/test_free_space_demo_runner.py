"""Software-only supervisor tests: no ROS initialization or hardware processes."""
import json
import io
import os
from pathlib import Path
import signal
import sys
import tempfile
import time
import shutil
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from demo_run_record import ManagedProcess, RunRecord, process_identity
from free_space_demo_runner import ACTIONS, ActionRun, Demo, WORK_JOINTS
from demo_robot_observation import IdleNotReady, RobotObservation
from demo_runtime_manifest import source_hashes, verify


class EvidenceTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.ws = Path(self.temp.name)
        self.record = RunRecord(self.ws)

    def tearDown(self):
        self.record.close()
        self.temp.cleanup()

    def rows(self):
        return [json.loads(line) for line in (self.record.path/'events.jsonl').read_text().splitlines()]

    def test_codes_keep_their_origin_and_unknowns(self):
        self.record.catalog[-2] = dict(symbol='ERR_INVALID_PARAMETER', meaning='invalid parameter')
        for origin, code in [('sdk', -2), ('sdk', 987654), ('controller', -2), ('project', -2), ('project', None)]:
            self.record.fault('全部原始信息\n第二行', origin=origin, code=code)
        rows = self.rows()
        self.assertEqual(rows[0]['official']['symbol'], 'ERR_INVALID_PARAMETER')
        self.assertIn('待核实', rows[1]['official']['meaning'])
        self.assertIn('固件', rows[2]['official']['meaning'])
        self.assertIsNone(rows[3]['official'])
        self.assertIsNone(rows[4]['raw_code'])
        self.assertEqual(rows[4]['message'], '全部原始信息\n第二行')

    def test_full_exception_and_complete_source(self):
        p = self.ws/'scripts/failure.py'
        p.parent.mkdir()
        code = 'def fail():\n    raise RuntimeError("full information")\nfail()\n'
        p.write_text(code)
        self.record.save('source/scripts/failure.py', code.encode())
        try:
            exec(compile(code, str(p), 'exec'))
        except RuntimeError as error:
            self.record.exception(error)
        row = self.rows()[0]
        self.assertIn('RuntimeError: full information', row['traceback'])
        source = row['source'][-1]
        self.assertIn('def fail()', Path(source['complete_code']).read_text())
        self.assertTrue(source['full_source_preserved'])

    def test_write_failure_latches_and_prevents_spawn(self):
        with patch('demo_run_record.os.write', side_effect=OSError('disk full')):
            self.record.event('test')
        self.assertTrue(self.record.failed.is_set())
        with patch('demo_run_record.subprocess.Popen') as popen:
            with self.assertRaises(RuntimeError):
                ManagedProcess(self.record, 'never-start', [sys.executable, '-c', 'pass'])
            popen.assert_not_called()

    def test_raw_logs_and_identity_scoped_cleanup(self):
        child = ManagedProcess(self.record, 'stream', [sys.executable, '-c',
            'import sys,time; print("original stdout",flush=True); print("original stderr",file=sys.stderr,flush=True); time.sleep(30)'])
        pid = child.process.pid
        deadline = time.monotonic() + 3
        while (self.record.path/'stream.stderr.log').stat().st_size == 0 and time.monotonic() < deadline:
            time.sleep(.01)
        child.shutdown()
        self.assertIsNone(process_identity(pid))
        self.assertIn(b'original stdout', (self.record.path/'stream.stdout.log').read_bytes())
        self.assertIn(b'original stderr', (self.record.path/'stream.stderr.log').read_bytes())
        self.assertTrue(any(row['event'] == 'process_signal' for row in self.rows()))

    def test_lifecycle_output_has_no_enhanced_fault(self):
        child = ManagedProcess(self.record, 'enable-sequence', [sys.executable, '-c',
            'print("[ERROR] lifecycle raw information")'])
        self.assertEqual(child.finish(), 0)
        self.assertFalse(any(row['event'] == 'fault' for row in self.rows()))
        self.assertIn(b'lifecycle raw information', (self.record.path/'enable-sequence.stdout.log').read_bytes())

    def test_signal_never_targets_reused_pid(self):
        child = object.__new__(ManagedProcess)
        child.process = Mock(pid=123)
        child.identity = dict(start_ticks='1')
        child.record = self.record
        child.name = 'test'
        with patch('demo_run_record.process_identity', return_value=dict(start_ticks='2')), patch('demo_run_record.os.kill') as kill:
            child.signal(signal.SIGKILL)
        kill.assert_not_called()

    def test_group_cleanup_uses_live_descendant_when_parent_gone(self):
        child = object.__new__(ManagedProcess)
        child.record, child.name = self.record, 'orphaned-launch'
        row = dict(pid=321, start_ticks='12', sid=123, state='S')
        child.members = Mock(return_value=[row])
        with patch('demo_run_record.process_identity', return_value=row), patch('demo_run_record.os.kill') as kill:
            child.signal(signal.SIGTERM, group=True)
        kill.assert_called_once_with(321, signal.SIGTERM)

    def test_official_table_and_full_snapshot_are_versioned(self):
        source = Path(__file__).resolve().parents[2]/'src/jaka_driver/include/jaka_driver/jkerr.h'
        target = self.ws/'src/jaka_driver/include/jaka_driver/jkerr.h'
        target.parent.mkdir(parents=True)
        shutil.copy2(source, target)
        (self.ws/'scripts').mkdir()
        with patch('demo_run_record.subprocess.check_output', return_value=b'version\n'):
            self.record.archive()
        self.assertEqual(self.record.catalog[-2]['symbol'], 'ERR_INVALID_PARAMETER')
        self.assertEqual(self.record.catalog[10004]['symbol'], 'GRPC_DEADLINE_EXCEEDED')
        self.assertNotIn(10000, self.record.catalog)
        self.assertEqual(target.read_bytes(), (self.record.path/'source'/target.relative_to(self.ws)).read_bytes())
        self.assertEqual(len(self.record.catalog), 57)

    def test_manifest_rejects_configuration_drift(self):
        (self.ws/'src').mkdir()
        (self.ws/'scripts').mkdir()
        p = self.ws/'src/config.yaml'
        p.write_text('rate: 1')
        (self.ws/'.native').mkdir()
        (self.ws/'.native/free-space-demo-manifest.json').write_text(json.dumps(dict(schema=2, build=dict(returncode=0), sources=source_hashes(self.ws), binaries={})))
        with patch('demo_runtime_manifest.runtime_hashes', return_value={}):
            verify(self.ws)
            p.write_text('rate: 2')
            with self.assertRaises(RuntimeError):
                verify(self.ws)


class SupervisorTests(unittest.TestCase):
    def make_demo(self):
        demo = object.__new__(Demo)
        demo.record = Mock()
        demo.record.failed.is_set.return_value = False
        demo.children = []
        demo.knead_args = []
        demo.execution_submitted = False
        demo.interrupted = False
        demo.safe_to_close = True
        demo.action = None
        demo.actions = []
        demo.result = None
        demo.client_events = []
        demo.command_id = 0
        demo.configuration_number = 0
        demo.pending_event_bytes = b''
        demo.event_reader = None
        demo.record.path = Path('/test-log')
        demo.record.task_id = None
        demo.record.goal_uuid = None
        demo.client = Mock()
        demo.observer = Mock()
        demo.client.process.poll.return_value = None
        return demo

    def current_action(self, demo, spec=None, *, task='own_task', uuid='own_uuid'):
        spec = spec or ACTIONS[0]
        action = ActionRun(spec, task, 'actions/01-' + spec.kind)
        action.goal_uuid = uuid
        demo.action = action
        demo.actions.append(action)
        demo.record.task_id = task
        demo.record.goal_uuid = uuid
        return action

    def ready_result(self, demo, *, counters=None, task=None, uuid=None):
        action = demo.action
        counters = counters or dict(completed_segments=1, completed_repetitions=1,
                                    completed_cycles=action.spec.cycles)
        data = dict(task_id=task or action.task_id, task_revision=1, **counters)
        result = dict(ros_message_yaml=json.dumps(data), goal_uuid=uuid or action.goal_uuid,
                      result_code=4, success=True, phase=8, completed_cycles=counters['completed_cycles'], stop_confirmed=True,
                      recovery_confirmed=True, recovery_required=False)
        action.result = demo.result = result
        demo.verify_sources = Mock()
        demo.configuration = Mock()
        demo.query = Mock(return_value=dict(stop_confirmed=True, recovery_confirmed=True,
            ros_message_yaml=json.dumps(dict(task_id=action.task_id, task_revision=1, phase=8))))
        demo.wait_event = Mock(return_value=dict(exit_code=0, state_unknown=False, recovery_required=False))
        demo.client_events = [dict(event='feedback', task_id=action.task_id, revision=1,
            ros_message_yaml=json.dumps(dict(task_id=action.task_id, task_revision=1,
                current_segment_id=action.spec.kind + '_1', cycle_progress_known=True,
                total_cycles=action.spec.cycles, completed_cycles=action.spec.cycles)))]
        return result

    def test_before_goal_interrupt_stops_startup(self):
        demo = self.make_demo()
        demo.interrupt()
        with self.assertRaises(InterruptedError):
            demo.check()
        demo.client.signal.assert_not_called()

    def test_during_goal_interrupt_cancels_only_client_once(self):
        demo = self.make_demo()
        demo.execution_submitted = True
        demo.interrupt()
        demo.check()
        demo.check()
        demo.client.signal.assert_called_once_with(signal.SIGINT)

    def test_interrupt_latched_before_submission_still_cancels_after_submission(self):
        demo = self.make_demo()
        demo.interrupted = True
        demo.execution_submitted = True
        demo.check()
        demo.client.signal.assert_called_once_with(signal.SIGINT)

    def test_logging_failure_requests_cancel(self):
        demo = self.make_demo()
        demo.execution_submitted = True
        demo.record.failed.is_set.return_value = True
        with self.assertRaises(RuntimeError):
            demo.check()
        demo.client.signal.assert_called_once_with(signal.SIGINT)

    def test_unknown_forbids_next_stage(self):
        demo = self.make_demo()
        demo.command_id = 0
        demo.safe_to_close = True
        demo.wait_event = Mock(return_value=dict(state_unknown=True, recovery_required=False))
        with self.assertRaises(RuntimeError):
            demo.command('--query-state')
        self.assertFalse(demo.safe_to_close)
        demo.client.send.assert_called_once_with('--query-state')

    def test_six_enter_confirmations_and_three_action_order(self):
        demo = self.make_demo()
        demo.startup = Mock()
        demo.configuration = Mock()
        demo.confirm = Mock()
        demo.begin_action = Mock(side_effect=lambda spec, index: self.current_action(demo, spec,
            task=f'task_{index}', uuid=None))
        demo.prepare_point = Mock(side_effect=lambda: demo.action.spec.kind + ' task')
        def execute(line):
            demo.action.status = 'succeeded'
            return 0
        demo.execute = Mock(side_effect=execute)
        demo.cleanup = Mock()
        order = Mock()
        for name in ('startup', 'begin_action', 'confirm', 'configuration', 'prepare_point', 'execute', 'cleanup'):
            order.attach_mock(getattr(demo, name), name)
        with patch('free_space_demo_runner.signal.signal'):
            self.assertEqual(demo.run(), 0)
        demo.startup.assert_called_once()
        self.assertEqual(demo.confirm.call_count, 6)
        self.assertTrue(all('Enter' in call.args[0] for call in demo.confirm.call_args_list))
        self.assertTrue(all(call.kwargs.get('expected', '') == '' for call in demo.confirm.call_args_list))
        self.assertFalse(any('YES' in call.args[0] for call in demo.confirm.call_args_list))
        self.assertEqual(demo.configuration.call_count, 3)
        self.assertEqual(demo.begin_action.call_args_list,
                         [unittest.mock.call(spec, index) for index, spec in enumerate(ACTIONS, 1)])
        self.assertEqual([call.args[0] for call in demo.execute.call_args_list],
                         ['push task', 'press task', 'knead task'])
        self.assertEqual([call[0] for call in order.mock_calls],
            ['startup'] + ['begin_action', 'confirm', 'configuration', 'prepare_point', 'confirm', 'execute']*3 + ['cleanup'])
        demo.cleanup.assert_called_once()

    def test_confirmation_accepts_enter_and_rejects_yes(self):
        for answer in ('\n', 'yes\n', 'YES\n'):
            with self.subTest(answer=answer):
                demo = self.make_demo()
                selector = Mock()
                selector.select.return_value = [object()]
                with patch('free_space_demo_runner.selectors.DefaultSelector', return_value=selector), \
                        patch('free_space_demo_runner.sys.stdin', io.StringIO(answer)):
                    if answer == '\n':
                        demo.confirm('确认后按 Enter。')
                    else:
                        with self.assertRaises(InterruptedError):
                            demo.confirm('确认后按 Enter。')
                selector.close.assert_called_once()

    def test_sampling_failure_never_sends_goal(self):
        demo = self.make_demo()
        demo.safe_to_close = True
        demo.record.path = Path('/test-log')
        for name in ('startup', 'configuration', 'confirm', 'cleanup', 'execute'):
            setattr(demo, name, Mock())
        demo.begin_action = Mock(side_effect=lambda spec, index: self.current_action(demo, spec))
        demo.prepare_point = Mock(side_effect=RuntimeError('FK failed'))
        with patch('free_space_demo_runner.signal.signal'):
            self.assertEqual(demo.run(), 2)
        demo.execute.assert_not_called()
        demo.cleanup.assert_called_once()

    def test_failure_or_cancel_in_second_action_stops_remaining_groups(self):
        for outcome in ('failed', 'canceled', 'exception', 'interrupt'):
            with self.subTest(outcome=outcome):
                demo = self.make_demo()
                for name in ('startup', 'configuration', 'confirm', 'cleanup'):
                    setattr(demo, name, Mock())
                demo.begin_action = Mock(side_effect=lambda spec, index: self.current_action(demo, spec,
                    task=f'task_{index}', uuid=None))
                demo.prepare_point = Mock(side_effect=lambda: demo.action.spec.kind + ' task')
                def execute(line):
                    if demo.action.spec.kind == 'push':
                        demo.action.status = 'succeeded'
                        return 0
                    demo.action.status = outcome
                    if outcome == 'exception':
                        raise RuntimeError('second action failed')
                    if outcome == 'interrupt':
                        raise InterruptedError('operator canceled')
                    return 3
                demo.execute = Mock(side_effect=execute)
                with patch('free_space_demo_runner.signal.signal'):
                    self.assertNotEqual(demo.run(), 0)
                self.assertEqual(demo.begin_action.call_count, 2)
                self.assertEqual(demo.execute.call_count, 2)
                self.assertEqual(demo.confirm.call_count, 4)
                demo.cleanup.assert_called_once()

    def test_begin_action_requires_previous_success_and_confirmed_stop(self):
        for status, safe in [('preparing', True), ('failed', True), ('canceled', True),
                             ('unknown', False), ('succeeded', False)]:
            with self.subTest(status=status, safe=safe), tempfile.TemporaryDirectory() as temp:
                demo = self.make_demo()
                demo.record.path = Path(temp)
                previous = self.current_action(demo)
                previous.status = status
                demo.safe_to_close = safe
                with self.assertRaises(RuntimeError):
                    demo.begin_action(ACTIONS[1], 2)
                self.assertIs(demo.action, previous)
                self.assertEqual(len(demo.actions), 1)
                demo.client.send.assert_not_called()

    def test_begin_action_resets_context_and_has_unique_task_and_directory(self):
        with tempfile.TemporaryDirectory() as temp:
            demo = self.make_demo()
            demo.record.path = Path(temp)
            tasks, directories = [], []
            for index, spec in enumerate(ACTIONS, 1):
                demo.begin_action(spec, index)
                current = demo.action
                tasks.append(current.task_id)
                directories.append(current.directory)
                self.assertEqual(current.directory, f'actions/{index:02d}-{spec.kind}')
                self.assertFalse(current.submitted)
                self.assertIsNone(current.goal_uuid)
                self.assertIsNone(current.result)
                self.assertIsNone(demo.result)
                self.assertIsNone(demo.record.goal_uuid)
                self.assertFalse(demo.execution_submitted)
                current.status = 'succeeded'
                current.submitted = True
                current.goal_uuid = 'old_uuid'
                current.result = demo.result = dict(event='result')
                demo.record.goal_uuid = 'old_uuid'
                demo.execution_submitted = False
            self.assertEqual(len(set(tasks)), 3)
            self.assertEqual(len(set(directories)), 3)
            self.assertEqual([spec.cycles for spec in ACTIONS], [3, 10, 3])

    def test_three_independent_samples_and_single_segment_requests_do_not_overwrite(self):
        with tempfile.TemporaryDirectory() as temp:
            demo = self.make_demo()
            demo.ws = Path(temp)
            record = RunRecord(demo.ws)
            self.addCleanup(record.close)
            demo.record = record
            demo.client_exe = '/software-only/manual_task_client'
            demo.sample_configuration = dict(rapid_rate=.5)
            serializer = SimpleNamespace(message_to_yaml=lambda _: 'original joint feedback')
            outputs = []
            def foreground(name, argv, timeout=30):
                if '--dry-run' in argv:
                    goal = dict(segments=[dict(segment_id='knead_1', knead_radius=.0125,
                                              knead_peak_speed_m_s=.05, knead_ramp_duration_s=.2,
                                              knead_cycle_duration=0, knead_profile_version=2,
                                              knead_action_duration_s=4.91238898038469, knead_cycles=3)])
                    profile = dict(segment_id='knead_1', profile_version=2, cycles=3,
                                   radius_m=.0125, peak_speed_m_s=.05, ramp_duration_s=.2,
                                   circumference_m=.07853981633974483,
                                   total_distance_m=.2356194490192345, total_duration_s=4.91238898038469,
                                   circle_passages=[dict(circle=1,time_s=1.6707963267948966,speed_m_s=.05),
                                                    dict(circle=2,time_s=3.241592653589793,speed_m_s=.05)])
                    (record.path/(name+'.stdout.log')).write_text(
                        'DRY_RUN_GOAL_BEGIN\n'+json.dumps(goal)+'\nDRY_RUN_GOAL_END\n'
                        'DRY_RUN_KNEAD_PROFILES_BEGIN\n'+json.dumps([profile])+'\nDRY_RUN_KNEAD_PROFILES_END\n')
                if '--output' in argv:
                    output = Path(argv[argv.index('--output')+1])
                    outputs.append(output)
                    output.write_text(json.dumps(dict(work_point=dict(position=dict(zip(('x','y','z'), point))))))
            demo.foreground = Mock(side_effect=foreground)
            requests, samples = [], []
            with patch.dict(sys.modules, {'rosidl_runtime_py.convert': serializer}):
                for index, spec in enumerate(ACTIONS, 1):
                    demo.begin_action(spec, index)
                    demo.sample_configuration = dict(rapid_rate=.5)
                    point = [.2 + index/100, .1, .3]
                    current = SimpleNamespace(position=[index/10]*6,
                        header=SimpleNamespace(stamp=SimpleNamespace(sec=index, nanosec=0)))
                    demo.preparation_idle = Mock(return_value=current)
                    demo.observer.latest = dict(tcp=(0, SimpleNamespace(
                        header=SimpleNamespace(frame_id='jaka_user_frame_0'),
                        twist=SimpleNamespace(linear=SimpleNamespace(x=point[0]*1000, y=100, z=300)))))
                    line = demo.prepare_point()
                    self.assertEqual(line.count('--cycle-segment'), 1)
                    directory = record.path/demo.action.directory
                    request = json.loads((directory/'request.json').read_text())
                    sample = json.loads((directory/'joint_sample.json').read_text())
                    requests.append(request)
                    samples.append(sample)
                    segment = request['session_args'][request['session_args'].index('--cycle-segment')+1].split(',')
                    self.assertEqual(segment[:2], [spec.kind+'_1', spec.kind])
                    self.assertEqual(int(segment[5]), spec.cycles)
                    self.assertEqual(request['point_m'], point)
                    self.assertEqual(sample['joints'], [index/10]*6)
                    if spec.kind == 'knead':
                        effective = json.loads((directory/'effective-knead-profile.json').read_text())
                        self.assertEqual(effective['profile_version'], 2)
                        self.assertEqual(effective['cycles'], 3)
                        self.assertEqual(effective['total_duration_s'], 4.91238898038469)
                        self.assertEqual([p['speed_m_s'] for p in effective['circle_passages']], [.05,.05])
                        self.assertNotIn('period_s', effective)
                    demo.action.status = 'succeeded'
            self.assertEqual(len(set(outputs)), 3)
            self.assertEqual(len(set(request['task_id'] for request in requests)), 3)
            self.assertEqual(len(list(record.path.glob('actions/*/joint_sample.json'))), 3)
            self.assertEqual(len(list(record.path.glob('actions/*/request.json'))), 3)
            self.assertFalse(record.failed.is_set())

    def test_current_result_counters_and_feedback_match_each_group(self):
        for spec in ACTIONS:
            with self.subTest(kind=spec.kind):
                demo = self.make_demo()
                self.current_action(demo, spec)
                self.ready_result(demo)
                self.assertEqual(demo.execute('one task'), 0)
                self.assertEqual(demo.action.status, 'succeeded')
                self.assertTrue(demo.action.submitted)
                demo.observer.idle.assert_called_once_with(expected_joints=WORK_JOINTS)
                with self.assertRaisesRegex(RuntimeError, 'never resend'):
                    demo.execute('one task')
                demo.client.send.assert_called_once_with('one task')

    def test_wrong_counters_or_old_cycle_evidence_cannot_succeed(self):
        for mismatch in ('segments', 'repetitions', 'cycles', 'old_feedback', 'total_cycles'):
            with self.subTest(mismatch=mismatch):
                demo = self.make_demo()
                self.current_action(demo, ACTIONS[1])
                counters = dict(completed_segments=1, completed_repetitions=1, completed_cycles=10)
                if mismatch in ('segments', 'repetitions', 'cycles'):
                    counters['completed_' + mismatch] = 3
                self.ready_result(demo, counters=counters)
                if mismatch == 'old_feedback':
                    demo.client_events[0]['task_id'] = 'old_push_task'
                    feedback = json.loads(demo.client_events[0]['ros_message_yaml'])
                    feedback['task_id'] = 'old_push_task'
                    demo.client_events[0]['ros_message_yaml'] = json.dumps(feedback)
                elif mismatch == 'total_cycles':
                    feedback = json.loads(demo.client_events[0]['ros_message_yaml'])
                    feedback['total_cycles'] = 3
                    demo.client_events[0]['ros_message_yaml'] = json.dumps(feedback)
                with self.assertRaises(RuntimeError):
                    demo.execute('one task')
                self.assertNotEqual(demo.action.status, 'succeeded')

    def test_accepted_result_code_is_not_terminal_success(self):
        demo = self.make_demo()
        self.current_action(demo)
        result = self.ready_result(demo)
        result['result_code'] = 1
        self.assertNotEqual(demo.execute('one task'), 0)
        self.assertNotEqual(demo.action.status, 'succeeded')
        self.assertTrue(demo.safe_to_close)
        demo.observer.idle.assert_called_once_with(expected_joints=None)
        with self.assertRaisesRegex(RuntimeError, 'never resend'):
            demo.execute('one task')
        demo.client.send.assert_called_once_with('one task')

    def test_old_task_feedback_result_and_acceptance_cannot_replace_current_context(self):
        demo = self.make_demo()
        previous = self.current_action(demo, task='old_task', uuid='old_uuid')
        previous.status = 'succeeded'
        current = self.current_action(demo, ACTIONS[1], task='new_task', uuid='new_uuid')
        current.submitted, current.command_id = True, 7
        rows = [dict(event='goal_accepted', task_id='old_task', revision=1, goal_uuid='old_uuid'),
                dict(event='feedback', task_id='old_task', revision=1, phase=4,
                    ros_message_yaml=json.dumps(dict(task_id='old_task', task_revision=1))),
                dict(event='result', task_id='old_task', revision=1, goal_uuid='old_uuid',
                    ros_message_yaml=json.dumps(dict(task_id='old_task', task_revision=1))),
                dict(event='goal_accepted', task_id='new_task', revision=1, goal_uuid='old_uuid'),
                dict(event='feedback', task_id='new_task', revision=1, phase=4,
                    ros_message_yaml=json.dumps(dict(task_id='old_task', task_revision=1)))]
        demo.event_reader = io.BytesIO(b''.join((json.dumps(row)+'\n').encode() for row in rows))
        demo.read_events()
        self.assertIsNone(current.result)
        self.assertIsNone(demo.result)
        self.assertEqual(current.goal_uuid, 'new_uuid')
        self.assertEqual(demo.record.goal_uuid, 'new_uuid')
        self.assertEqual(len(demo.client_events), len(rows))
        self.assertEqual(sum(call.args[0] == 'client_event' for call in demo.record.event.call_args_list), len(rows))

    def test_current_task_result_with_wrong_uuid_is_rejected_without_replacement(self):
        demo = self.make_demo()
        current = self.current_action(demo, ACTIONS[1], task='new_task', uuid='new_uuid')
        current.submitted, current.command_id = True, 7
        row = dict(event='result', task_id='new_task', revision=1, goal_uuid='wrong_uuid',
                   ros_message_yaml=json.dumps(dict(task_id='new_task', task_revision=1)))
        demo.event_reader = io.BytesIO((json.dumps(row)+'\n').encode())
        with self.assertRaisesRegex(RuntimeError, 'identity'):
            demo.read_events()
        self.assertIsNone(current.result)
        self.assertIsNone(demo.result)
        self.assertEqual(current.goal_uuid, 'new_uuid')

    def test_matching_current_acceptance_and_result_are_kept(self):
        demo = self.make_demo()
        current = self.current_action(demo, ACTIONS[1], task='new_task', uuid=None)
        current.submitted, current.command_id = True, 7
        result = dict(event='result', task_id='new_task', revision=1, goal_uuid='new_uuid',
            ros_message_yaml=json.dumps(dict(task_id='new_task', task_revision=1)))
        rows = [dict(event='goal_accepted', task_id='new_task', revision=1, goal_uuid='new_uuid'), result]
        demo.event_reader = io.BytesIO(b''.join((json.dumps(row)+'\n').encode() for row in rows))
        demo.read_events()
        self.assertEqual(current.goal_uuid, 'new_uuid')
        self.assertEqual(current.result, result)
        self.assertEqual(demo.result, result)

    def test_preparation_pause_waits_then_continues_without_submission(self):
        demo = self.make_demo()
        self.current_action(demo)
        current = object()
        demo.observer.idle.side_effect = [IdleNotReady('paused'), IdleNotReady('busy'), current]
        self.assertIs(demo.preparation_idle(), current)
        self.assertEqual(demo.observer.idle.call_count, 3)
        demo.client.send.assert_not_called()
        demo.client.signal.assert_not_called()
        self.assertFalse(demo.execution_submitted)

    def test_preparation_wait_propagates_hard_failures(self):
        demo = self.make_demo()
        demo.observer.idle.side_effect = RuntimeError('collision')
        with self.assertRaisesRegex(RuntimeError, 'collision'):
            demo.preparation_idle()
        self.assertEqual(demo.observer.idle.call_count, 1)

    def test_preparation_wait_obeys_interrupt_and_logging_failure(self):
        for failure in ('interrupt', 'logging'):
            with self.subTest(failure=failure):
                demo = self.make_demo()
                def not_ready(**kwargs):
                    if failure == 'interrupt':
                        demo.interrupted = True
                    else:
                        demo.record.failed.is_set.return_value = True
                    raise IdleNotReady('paused')
                demo.observer.idle.side_effect = not_ready
                with self.assertRaises(RuntimeError if failure == 'logging' else InterruptedError):
                    demo.preparation_idle()
                self.assertEqual(demo.observer.idle.call_count, 1)
                demo.client.send.assert_not_called()

    def test_preparation_wait_is_forbidden_after_submission(self):
        demo = self.make_demo()
        demo.execution_submitted = True
        with self.assertRaisesRegex(RuntimeError, 'after task submission'):
            demo.preparation_idle()
        demo.observer.idle.assert_not_called()

    def test_post_submission_idle_timeout_keeps_system_protected(self):
        demo = self.make_demo()
        self.current_action(demo)
        demo.command_id = 0
        demo.result = None
        demo.client_events = []
        demo.verify_sources = Mock()
        demo.configuration = Mock()
        demo.query = Mock()
        demo.wait_event = Mock(return_value=dict(state_unknown=False, recovery_required=False))
        demo.observer.idle.side_effect = IdleNotReady('busy')
        with self.assertRaises(IdleNotReady):
            demo.execute('one task')
        self.assertFalse(demo.safe_to_close)
        self.assertEqual(demo.observer.idle.call_count, 1)
        demo.client.send.assert_called_once_with('one task')

    def test_readiness_timeout_stops_without_a_goal(self):
        observer = object.__new__(RobotObservation)
        observer.node = Mock()
        observer.node.get_service_names_and_types.return_value = []
        observer.spin = Mock()
        check = Mock()
        with patch('demo_robot_observation.time.monotonic', side_effect=[0, 0, 2]):
            with self.assertRaises(RuntimeError):
                observer.wait_services(['/not-ready'], check, timeout=1)
        check.assert_called_once()

    def test_existing_control_process_refuses_before_archive_or_spawn(self):
        with tempfile.TemporaryDirectory() as temp:
            demo = self.make_demo()
            demo.ws = Path(temp)
            (demo.ws/'.agents').mkdir()
            blocker = dict(domain='66', argv=['jaka_driver'], pid=123)
            fake = SimpleNamespace(get_package_prefix=Mock())
            with patch.dict(os.environ, ROS_DOMAIN_ID='66', ROS_LOCALHOST_ONLY='0'), \
                    patch.dict(sys.modules, {'ament_index_python.packages': fake}), \
                    patch('free_space_demo_runner.process_inventory', return_value=[blocker]):
                with self.assertRaises(RuntimeError):
                    demo.startup()
            demo.record.archive.assert_not_called()
            demo.lock.close()

    def test_result_identity_mismatch_retains_system_and_cannot_resend(self):
        demo = self.make_demo()
        self.current_action(demo)
        self.ready_result(demo, task='wrong_task')
        with self.assertRaisesRegex(RuntimeError, 'identity'):
            demo.execute('one task')
        self.assertFalse(demo.safe_to_close)
        with self.assertRaisesRegex(RuntimeError, 'never resend'):
            demo.execute('one task')
        demo.client.send.assert_called_once_with('one task')

    def test_observer_keeps_supervisor_signal_handlers(self):
        from rclpy.signals import SignalHandlerOptions
        record = Mock()
        with patch('rclpy.init') as init, patch('rclpy.create_node') as node:
            observer = RobotObservation(record)
        init.assert_called_once_with(signal_handler_options=SignalHandlerOptions.NO)
        topics = [call.args[1] for call in node.return_value.create_subscription.call_args_list]
        self.assertIn('/jaka_driver/execute_cartesian_move/_action/feedback', topics)

    def test_parameter_snapshot_uses_humble_read_only_services(self):
        from rcl_interfaces.srv import ListParameters, GetParameters
        from rcl_interfaces.msg import ParameterValue
        observer = object.__new__(RobotObservation)
        observer.record = Mock()
        observer.node = Mock()
        listed = ListParameters.Response()
        listed.result.names = ['actual_rate']
        values = GetParameters.Response()
        value = ParameterValue()
        value.type = 3
        value.double_value = .5
        values.values = [value]
        responses = [listed, values]
        def client(kind, name):
            resource = Mock()
            resource.wait_for_service.return_value = True
            resource.call_async.return_value.done.return_value = True
            resource.call_async.return_value.result.return_value = responses.pop(0)
            return resource
        observer.node.create_client.side_effect = client
        observer.parameters('jaka_driver', Mock())
        observer.record.save.assert_called_once()
        saved = observer.record.save.call_args.args[1]
        self.assertEqual(saved['names'], ['actual_rate'])
        self.assertIn('double_value: 0.5', saved['ros_message_yaml'])
        self.assertEqual(observer.node.destroy_client.call_count, 2)

    def test_known_moveit_helpers_are_allowed_and_duplicates_refused(self):
        observer = object.__new__(RobotObservation)
        observer.record = Mock()
        observer.node = Mock()
        nodes = [(name, '/') for name in ('jaka_driver', 'move_group', 'technique_task_real_node',
            'manual_task_client', 'free_space_demo_observer', 'move_group_private_1',
            'transform_listener_impl_1', '_ros2cli_daemon_66')]
        observer.node.get_node_names_and_namespaces.return_value = nodes
        observer.node.get_publishers_info_by_topic.return_value = [SimpleNamespace(node_name='jaka_driver')]
        observer.node.get_publisher_names_and_types_by_node.side_effect = lambda name, ns: [
            ('/monitored_planning_scene', ['moveit_msgs/msg/PlanningScene'])] if name.startswith('move_group_private_') else []
        observer.node.get_service_names_and_types_by_node.side_effect = lambda name, ns: [
            ('/get_planning_scene', ['moveit_msgs/srv/GetPlanningScene'])] if name.startswith('move_group_private_') else []
        with patch('rclpy.action.get_action_server_names_and_types_by_node', return_value=[]):
            observer.unique_graph(task=True)
            observer.node.get_node_names_and_namespaces.return_value = nodes + [('jaka_driver', '/')]
            with self.assertRaisesRegex(RuntimeError, 'duplicate'):
                observer.unique_graph(task=True)


class ObservationTests(unittest.TestCase):
    def observation(self, *, motion=lambda _: 0, collision=0, power=1, servo=1,
                    joint_age=0, tcp_age=0, unstable=False, frozen_stamps=False, tcp_value=0):
        observer = object.__new__(RobotObservation)
        observer.record = Mock()
        observer.node = Mock()
        observer.latest, observer.joints = {}, []
        self.now = 100.0
        def stamped(t, **fields):
            ns = round(t*1e9)
            return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(
                sec=ns//10**9, nanosec=ns%10**9)), **fields)
        def spin():
            self.now += .05
            acquired = 100.0 if frozen_stamps else self.now
            joints = stamped(acquired-joint_age, name=[f'joint_{i}' for i in range(1, 7)],
                position=[self.now if unstable else .1]*6)
            observer.latest = dict(robot=(self.now, SimpleNamespace(motion_state=motion(self.now),
                power_state=power, servo_state=servo, collision_state=collision)),
                joints=(self.now, joints), tcp=(self.now, stamped(acquired-tcp_age,
                    twist=SimpleNamespace(linear=SimpleNamespace(x=tcp_value, y=0, z=0),
                                          angular=SimpleNamespace(x=0, y=0, z=0)))))
            observer.joints.append((self.now, joints))
        observer.spin = spin
        observer.node.get_clock.return_value.now.side_effect = lambda: SimpleNamespace(nanoseconds=round(self.now*1e9))
        return observer

    def test_pause_and_busy_are_not_ready_until_idle(self):
        for state in (1, 3):
            with self.subTest(state=state):
                observer = self.observation(motion=lambda t: state if t < 100.35 else 0)
                with patch('demo_robot_observation.time.monotonic', side_effect=lambda: self.now):
                    current = observer.idle(timeout=1)
                self.assertGreaterEqual(self.now, 100.35)
                self.assertEqual(current.position, [.1]*6)
                observer.record.event.assert_called_once()
                self.assertEqual(observer.record.event.call_args.args[0], 'idle_verified')

    def test_persistent_pause_has_bounded_not_ready_probe(self):
        observer = self.observation(motion=lambda _: 1)
        check = Mock()
        with patch('demo_robot_observation.time.monotonic', side_effect=lambda: self.now):
            with self.assertRaisesRegex(IdleNotReady, 'motion=1'):
                observer.idle(timeout=.5, check=check)
        self.assertGreaterEqual(check.call_count, 5)
        self.assertEqual(observer.record.event.call_args.args[0], 'idle_not_ready')

    def test_hard_safety_failures_are_immediate(self):
        for settings in (dict(motion=lambda _: 2), dict(motion=lambda _: 4),
                         dict(motion=lambda _: 9), dict(collision=1), dict(power=0), dict(servo=0)):
            with self.subTest(settings=settings):
                observer = self.observation(**settings)
                with patch('demo_robot_observation.time.monotonic', side_effect=lambda: self.now):
                    with self.assertRaises(RuntimeError) as result:
                        observer.idle(timeout=1)
                self.assertNotIsInstance(result.exception, IdleNotReady)
                self.assertAlmostEqual(self.now, 100.05)

    def test_stale_feedback_unstable_joints_or_replayed_stamps_cannot_pass(self):
        for settings in (dict(joint_age=2), dict(tcp_age=2), dict(unstable=True), dict(frozen_stamps=True)):
            with self.subTest(settings=settings):
                observer = self.observation(**settings)
                with patch('demo_robot_observation.time.monotonic', side_effect=lambda: self.now):
                    with self.assertRaises(IdleNotReady):
                        observer.idle(timeout=.5)
                self.assertFalse(any(call.args[0] == 'idle_verified' for call in observer.record.event.call_args_list))

    def test_fresh_hard_failure_is_not_hidden_by_other_missing_feedback(self):
        for state in (2, 4):
            with self.subTest(state=state):
                observer = self.observation(motion=lambda _: state)
                original_spin = observer.spin
                def spin():
                    original_spin()
                    del observer.latest['tcp']
                    observer.latest['joints'] = (self.now-2, observer.latest['joints'][1])
                observer.spin = spin
                with patch('demo_robot_observation.time.monotonic', side_effect=lambda: self.now):
                    with self.assertRaisesRegex(RuntimeError, 'abnormal motion state') as result:
                        observer.idle(timeout=1)
                self.assertNotIsInstance(result.exception, IdleNotReady)
                self.assertAlmostEqual(self.now, 100.05)

    def test_non_finite_tcp_feedback_is_a_hard_failure(self):
        for value in (float('nan'), float('inf')):
            with self.subTest(value=value):
                observer = self.observation(tcp_value=value)
                with patch('demo_robot_observation.time.monotonic', side_effect=lambda: self.now):
                    with self.assertRaisesRegex(RuntimeError, 'invalid TCP') as result:
                        observer.idle(timeout=1)
                self.assertNotIsInstance(result.exception, IdleNotReady)

    def test_callback_drain_archives_every_queued_message(self):
        observer = object.__new__(RobotObservation)
        observer.record, observer.node, observer.rclpy = Mock(), Mock(), Mock()
        observer.latest, observer.joints, observer.received = {}, [], 0
        pending = list(range(12))
        def spin_once(*args, **kwargs):
            if pending:
                observer.receive('robot', pending.pop(0))
        observer.rclpy.spin_once.side_effect = spin_once
        serializer = SimpleNamespace(message_to_yaml=lambda message: str(message))
        with patch.dict(sys.modules, {'rosidl_runtime_py.convert': serializer}), \
                patch('demo_robot_observation.time.monotonic', return_value=100):
            observer.spin()
        self.assertEqual(pending, [])
        self.assertEqual(observer.record.event.call_count, 12)
        self.assertEqual(observer.latest['robot'][1], 11)

    def test_callback_drain_has_a_bound_even_with_continuous_feedback(self):
        observer = object.__new__(RobotObservation)
        observer.node, observer.rclpy, observer.received = Mock(), Mock(), 0
        observer.rclpy.spin_once.side_effect = lambda *args, **kwargs: setattr(observer, 'received', observer.received+1)
        with patch('demo_robot_observation.time.monotonic', return_value=100):
            observer.spin()
        self.assertEqual(observer.received, 33)


if __name__ == '__main__':
    unittest.main()
