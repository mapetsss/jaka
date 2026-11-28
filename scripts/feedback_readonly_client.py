#!/usr/bin/env python3
"""Bounded STATE-only R1 observation. No motion/configuration/SDK entry points."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import socket
import threading
import time

from demo_run_record import RunRecord, process_identity, process_inventory
from feedback_streams import TOPICS, has_nonfinite
from feedback_topic_observer import FeedbackTopicObserver
from feedback_policy import LEGACY_150_POLICY
from feedback_discovery import (DiscoveryEvidence, SampleAssessment, local_graph,
                                bounded_deadline)

SERVICE = '/jaka_driver/native_force_control'
SIGNALS = ['mode', 'get_tcp_position', 'get_joint_position', 'get_user_frame_id',
           'get_ft_ctrl_frame', 'get_torque_ref_point', 'get_torque_sensor_data',
           'get_ft_ctrl_frame', 'get_torque_ref_point']


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def validate_plan(plan, authorization):
    if plan['schema'] != 'lkc_readonly_run_v1' or plan['service'] != SERVICE:
        raise ValueError('not an R1 readonly plan')
    if plan['request'] != {'command': 3, 'session_id': ''}:
        raise ValueError('only unleased STATE=3 is permitted')
    if plan['maximum_requests'] != 3 or len(plan['request_slots_relative_s']) != 3:
        raise ValueError('exactly three planned slots; no resubmission')
    times = [*plan['request_slots_relative_s'], plan['observation_s'],
             plan['future_wait_s'], plan['service_discovery_s'], plan['observer_deadline_s']]
    if any(type(x) not in (float, int) or not math.isfinite(x) or x <= 0 for x in times):
        raise ValueError('invalid schedule')
    if (sorted(set(plan['request_slots_relative_s'])) != plan['request_slots_relative_s'] or
            plan['request_slots_relative_s'][-1] >= plan['observation_s'] or
            plan['observer_deadline_s'] < plan['observation_s']):
        raise ValueError('invalid slot order/window')
    if str(plan['domain']) != os.environ.get('ROS_DOMAIN_ID'):
        raise RuntimeError('domain differs from frozen plan before ROS init')
    if plan['mode'] == 'field':
        if (plan['domain'] != 66 or os.environ.get('ROS_LOCALHOST_ONLY') != '0' or
                plan['expected_node'] != 'jaka_driver' or
                plan['request_slots_relative_s'] != [2, 5, 8] or
                plan['observation_s'] != 10 or plan['future_wait_s'] != 2 or
                plan['service_discovery_s'] != 2 or plan['observer_deadline_s'] != 30):
            raise ValueError('field protocol may not be widened')
        if (not authorization or authorization.get('plan_sha256') != plan['_sha256'] or
                authorization.get('explicit_user_authorization') is not True or
                authorization.get('scope') != 'R1_STATE_only_max3_10s' or
                not authorization.get('source')):
            raise RuntimeError('no matching current authorization')
    elif plan['mode'] == 'isolated_fixture':
        if (plan['domain'] in (0, 66) or os.environ.get('ROS_LOCALHOST_ONLY') != '1' or
                os.environ.get('JAKA_TEST_DOMAIN_ID') != str(plan['domain']) or
                plan['expected_node'] != 'readonly_feedback_fixture'):
            raise RuntimeError('refuse unknown or real fixture domain')
    else:
        raise ValueError('unknown mode')


def host_guard(plan):
    """OS-only identity check; never creates a ROS/SDK connection."""
    if str(plan['domain']) != os.environ.get('ROS_DOMAIN_ID'):
        raise RuntimeError('domain changed')
    if plan['mode'] != 'field':
        return
    expected = plan['expected_process']
    actual = process_identity(expected['pid'])
    if not actual or actual['start_ticks'] != expected['start_ticks']:
        raise RuntimeError('driver PID/start changed; no reconnect')
    env = dict(v.split(b'=', 1) for v in Path(f"/proc/{expected['pid']}/environ").read_bytes().split(b'\0') if b'=' in v)
    if env.get(b'ROS_DOMAIN_ID') != b'66' or env.get(b'ROS_LOCALHOST_ONLY') != b'0':
        raise RuntimeError('driver environment changed')
    if sha(f"/proc/{expected['pid']}/exe") != plan['driver_executable_sha256']:
        raise RuntimeError('driver executable changed')
    if Path('/proc/sys/kernel/random/boot_id').read_text().strip() != expected['boot_id']:
        raise RuntimeError('boot changed')
    maps = Path(f"/proc/{expected['pid']}/maps").read_text()
    sdks = {x.split()[-1] for x in maps.splitlines() if 'libjakaAPI' in x}
    if sdks != {plan['SDK_path']} or sha(plan['SDK_path']) != plan['SDK_sha256']:
        raise RuntimeError('mapped SDK changed')
    others = [p for p in process_inventory() if p.get('domain') == '66' and
              (p['pid'], p.get('start_ticks')) != (expected['pid'], expected['start_ticks'])]
    if others:
        raise RuntimeError('another real-domain process: '+str(others))


class Slots:
    """Single-use intents; conservative UNKNOWN if dispatch never returned."""
    def __init__(self, offsets):
        self.rows = [dict(offset_s=x, result='NOT_SENT') for x in offsets]
        self.pending = None
        self.stopped = False

    def begin(self, index):
        if self.stopped or self.pending is not None or self.rows[index]['result'] != 'NOT_SENT':
            raise RuntimeError('no retries, duplicate slots, or overlapping requests')
        self.rows[index]['result'] = 'UNKNOWN_dispatch_may_have_happened'
        self.pending = index

    def received(self, index):
        if self.pending != index:
            raise RuntimeError('unexpected completion')
        self.rows[index]['result'] = 'REPLY_RECEIVED'
        self.pending = None


class PreflightUnavailable(RuntimeError):
    def __init__(self, code, *, invalid=False):
        super().__init__(code)
        self.code, self.invalid = code, invalid


def graph_complete(nodes, expected, own):
    allowed = {(expected, '/'), (own, '/')}
    if not set(nodes).issubset(allowed) or len(set(nodes)) != len(nodes):
        raise RuntimeError('unknown/duplicate nodes '+str(nodes))
    return set(nodes) == allowed


def check_state(row, received_ns, plan, previous=None):
    if (not row['success'] or row['error_code'] or not row['mode_valid'] or
            row['force_control_enabled'] or row['session_id'] or
            any(row[k] for k in ('motion_active', 'faulted', 'stopping', 'release_active', 'recovery_required'))):
        raise RuntimeError('STATE not confirmed idle/force-off/unleased; no further reads')
    b = row['read_batch']
    if (not b['valid'] or not b['mode_valid'] or b['force_enabled'] or b['session_id'] or
            b['feedback_source'] != 'state_sdk' or not b['joints_valid'] or
            b['signal_names'] != SIGNALS or any(b['signal_error_codes']) or
            any(len(b[k]) != 9 for k in ('signal_start_monotonic_ns', 'signal_end_monotonic_ns', 'signal_error_codes'))):
        raise RuntimeError('invalid or non-R1 STATE batch')
    if (b['host_id'] != socket.gethostname() or
            b['boot_id'] != Path('/proc/sys/kernel/random/boot_id').read_text().strip() or
            b['start_monotonic_ns'] <= 0 or
            not b['start_monotonic_ns'] <= b['end_monotonic_ns'] <= row['response_send_monotonic_ns'] <= received_ns or
            any(not b['start_monotonic_ns'] <= a <= z <= b['end_monotonic_ns']
                for a, z in zip(b['signal_start_monotonic_ns'], b['signal_end_monotonic_ns'])) or has_nonfinite(row)):
        raise RuntimeError('clock/host/nonfinite STATE evidence invalid')
    if plan['mode'] == 'field' and ('/'+str(plan['expected_process']['pid'])+'/') not in b['reader_instance_id']:
        raise RuntimeError('STATE reader does not belong to frozen driver')
    if previous and (b['reader_instance_id'] != previous['reader_instance_id'] or
            b['batch_id'] <= previous['batch_id'] or b['start_monotonic_ns'] <= previous['start_monotonic_ns']):
        raise RuntimeError('duplicate/regressed or changed-reader STATE')
    return dict(collection_ms=(b['end_monotonic_ns']-b['start_monotonic_ns'])/1e6,
        start_to_future_completion_ms=(received_ns-b['start_monotonic_ns'])/1e6,
        actual_decision_age_ms=None, strict=False, hardware_samples=None)


def run(plan, authorization, workspace):
    validate_plan(plan, authorization)
    host_guard(plan)
    for path, expected in plan.get('candidate_sources', {}).items():
        if sha(path) != expected:
            raise RuntimeError('candidate source identity changed: '+path)
    for path, expected in plan.get('message_files', {}).items():
        if sha(path) != expected:
            raise RuntimeError('message closure identity changed: '+path)
    import rclpy
    from massage_msgs.srv import NativeForceControl
    import massage_msgs.srv._native_force_control as generated
    from rosidl_runtime_py.convert import message_to_ordereddict
    if not Path(generated.__file__).resolve().is_relative_to(Path(plan['message_prefix']).resolve()):
        raise RuntimeError('loaded message from wrong prefix')

    record = RunRecord(workspace)
    record.save('plan.json', plan)
    if authorization:
        record.save('authorization.json', authorization)
    slots = Slots(plan['request_slots_relative_s'])
    outcome = dict(result='incomplete', requests=slots.rows, hardware_timestamp=None,
        actual_decision_age_ms=None, strict=False, physical_no_contact_independently_confirmed=False,
        hardware_commands=0, driver_start_login_logout=0, parameter_motion_force_commands=0)
    preflight = dict(checks=0, snapshots=0)
    observer = node = client = None
    discovery = None
    initialized = False
    previous = None
    dispatched = []
    until = time.monotonic()+plan['observer_deadline_s']
    outer_ns = int(until*1e9)
    outcome['deadlines'] = dict(outer_deadline_ns=outer_ns,
        startup_discovery_budget_s=plan['service_discovery_s'],
        startup_budget_source='v1 service_discovery_s; field remains 2 seconds',
        runtime_feedback_max_age_ms=150,future_wait_s=plan['future_wait_s'],
        observation_s=plan['observation_s'],shutdown_budget_s=2)
    try:
        rclpy.init(args=[])
        initialized = True
        node = rclpy.create_node('feedback_readonly_client')
        from rclpy.utilities import get_rmw_implementation_identifier
        preflight['rmw_identifier'] = get_rmw_implementation_identifier()
        preflight['discovery_environment'] = {key: os.environ.get(key) for key in
            ('ROS_DOMAIN_ID', 'ROS_LOCALHOST_ONLY', 'RMW_IMPLEMENTATION', 'ROS_DISCOVERY_SERVER',
             'FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE', 'CYCLONEDDS_URI')}

        assessment = SampleAssessment(lambda: node.get_clock().now().nanoseconds, policy=LEGACY_150_POLICY)
        discovery = DiscoveryEvidence(plan['expected_node'], node.get_name(), policy=LEGACY_150_POLICY)
        observer = FeedbackTopicObserver(node, record, capacity=1, inspect=assessment.inspect,
            capture_qos_events=True,
            source_identity=dict(domain=plan['domain'], expected_node=plan['expected_node'],
                                 expected_process=plan.get('expected_process')))
        client = node.create_client(NativeForceControl, SERVICE)

        def graph_guard():
            # Evaluate every dimension even if the service is absent. No
            # application service is called by local_graph().
            graph = local_graph(node, observer)
            snapshot = discovery.evaluate(graph,observer.statistics(),assessment.snapshot(),
                now=time.monotonic_ns(),executor_ok=observer.thread.is_alive() and observer._spin_error is None,
                recording_ok=observer.streams.healthy() and not record.failed.is_set())
            preflight['snapshots'] += 1
            preflight['snapshot'] = snapshot
            preflight['nodes_at_deadline'] = [(x['name'],x['namespace']) for x in graph['nodes']]
            preflight['publishers_at_deadline'] = {t:g['publishers'] for t,g in graph['topics'].items()}
            observer.streams.submit_evidence('R1_discovery_snapshot',snapshot=snapshot)
            if snapshot['fatal_codes']:
                raise PreflightUnavailable(snapshot['fatal_codes'][0],invalid=True)
            for key in ('nodes','service_graph','graph_queries', *(t+'/'+layer for t in TOPICS for layer in ('publisher','admission'))):
                check=snapshot['checks'][key]
                if check['status']!='ready':raise PreflightUnavailable(check['reason_code'])

        def passive_guard():
            observer.require_healthy()
            if any(s['event_counts'].get(reason, 0) for s in observer.statistics().values()
                   for reason in ('controller_diagnostic_fault', 'nonfinite_observation',
                                  'source_identity_changed', 'invalid_source_clock', 'malformed_diagnostic')):
                raise PreflightUnavailable('OBSERVED_FAULT_RETAINED',invalid=True)
            raw = observer.streams.snapshot(TOPICS[0], max_receive_age_ns=150_000_000)
            diag = observer.streams.snapshot(TOPICS[5], max_receive_age_ns=150_000_000)
            if raw is None or diag is None:
                raise PreflightUnavailable('FRESH_ROBOT_DIAGNOSTIC_UNAVAILABLE')
            d = json.loads(diag.payload['data'])
            if (d['controller_code'] or not d['valid'] or d['sdk_read_error'] or
                    not 0 <= time.monotonic_ns()-d['read_monotonic_ns'] <= 150_000_000 or
                    any(d[k] != v or raw.payload[k] != v for k, v in
                        (('motion_state', 0), ('power_state', 1), ('servo_state', 1), ('collision_state', 0)))):
                raise PreflightUnavailable('PASSIVE_NOT_FRESH_STATIONARY_HEALTHY_ENABLED')

        startup_start_ns=time.monotonic_ns()
        startup_end_ns=bounded_deadline(outer_ns,startup_start_ns,plan['service_discovery_s'])
        discovery_end=startup_end_ns/1e9
        outcome['deadlines'].update(startup_start_ns=startup_start_ns,startup_deadline_ns=startup_end_ns)
        record.event('R1_startup_begin',deadlines=outcome['deadlines'])
        ready = False
        while time.monotonic() < discovery_end:
            preflight['checks'] += 1
            failures=[]
            now=time.monotonic_ns()
            service_ready=client.service_is_ready()
            discovery.book.put('service_transport','ready' if service_ready else 'waiting',
                'STATE_SERVICE_READY' if service_ready else 'STATE_SERVICE_NOT_READY',
                'client.service_is_ready_no_request',{},now)
            # Graph and receive checks are independent of service readiness.
            try:
                graph_guard()
            except PreflightUnavailable as error:
                failures.append(error.code)
                if error.invalid:raise
            try:
                passive_guard()
                discovery.book.put('R1_passive_admission','ready','R1_PASSIVE_READY','150ms_and_robot_diagnostic',{},now)
            except PreflightUnavailable as error:
                failures.append(error.code)
                discovery.book.put('R1_passive_admission','invalid' if error.invalid else 'waiting',
                    error.code,'150ms_and_robot_diagnostic',{},now)
                if error.invalid:raise
            if not service_ready:failures.insert(0,'STATE_SERVICE_NOT_READY')
            preflight['unmet_codes']=failures
            if not failures:
                ready=True
                break
            time.sleep(min(.25,max(0,discovery_end-time.monotonic())))
        preflight['structured_checks']=discovery.book.checks
        preflight['transitions']=discovery.book.transitions
        preflight['service_ready']=discovery.book.checks['service_transport']['status']=='ready'
        preflight['deadline_reason']='STARTUP_READY' if ready else 'STARTUP_OUTER_DEADLINE' if startup_end_ns==outer_ns else 'STARTUP_DISCOVERY_DEADLINE'
        observer.streams.submit_evidence('R1_startup_end',at_ns=time.monotonic_ns(),
            reason_code=preflight['deadline_reason'],unmet_codes=preflight.get('unmet_codes',[]))
        if not ready:
            try:
                graph_guard()  # Deadline snapshot; never reopens expired admission.
            except PreflightUnavailable:
                pass
            raise RuntimeError('NOT_SENT: discovery/passive preflight unavailable')
        record.event('preflight_passed', graph=node.get_node_names_and_namespaces(),
            physical_no_contact_independently_confirmed=False)
        if record.failed.is_set():
            raise RuntimeError('preflight evidence not durable')
        start_ns=time.monotonic_ns()
        start=start_ns/1e9
        observation_end_ns=bounded_deadline(outer_ns,start_ns,plan['observation_s'])
        observation_end=observation_end_ns/1e9
        outcome['deadlines']['formal_window_deadline_ns']=observation_end_ns
        outcome['observation_start_monotonic_ns'] = start_ns
        for i, offset in enumerate(plan['request_slots_relative_s']):
            due = start+offset
            if due>=observation_end:
                slots.rows[i]['reason']='outside remaining formal/outer budget; NOT_SENT'
                slots.stopped=True
                continue
            while time.monotonic() < due:
                observer.require_healthy()
                time.sleep(min(.01, max(0, due-time.monotonic())))
            if slots.stopped:
                slots.rows[i]['reason'] = 'previous failure/unknown; not sent'
                continue
            # Never catch up a slot after another response consumed its window.
            if time.monotonic() >= start+(plan['request_slots_relative_s'][i+1]
                    if i+1 < len(slots.rows) else plan['observation_s']):
                slots.rows[i]['reason'] = 'missed slot; no catch-up'
                continue
            boundary = slots.rows[i]
            boundary['guard_start_ns'] = time.monotonic_ns()
            try:
                host_guard(plan)
                graph_guard()
                passive_guard()
                boundary['guard_end_ns'] = time.monotonic_ns()
                request = NativeForceControl.Request()
                request.command = NativeForceControl.Request.STATE
                request.session_id = ''
                full = message_to_ordereddict(request)
                # Exact full body is saved before dispatch; no plan parameter
                # is copied onto the request except the STATE constant.
                record.event('service_request_intent', slot=i, service=SERVICE, request=full)
                boundary['intent_fsync_return_ns'] = time.monotonic_ns()
                if record.failed.is_set():
                    raise RuntimeError('intent not durable: NOT_SENT')
                passive_guard()
                if time.monotonic()>=observation_end:
                    raise RuntimeError('formal/outer deadline before dispatch: NOT_SENT')
                slots.begin(i)
                future = client.call_async(request)
                boundary['call_async_return_ns'] = time.monotonic_ns()
                timing = {}
                def completed(done, timing=timing):
                    timing['future_completion_callback_ns'] = time.monotonic_ns()
                future.add_done_callback(completed)
                dispatched.append((i, future, timing))
                deadline = bounded_deadline(observation_end_ns,time.monotonic_ns(),plan['future_wait_s'])/1e9
                while not future.done() and time.monotonic() < deadline:
                    observer.require_healthy()
                    time.sleep(.005)
                if not future.done():
                    raise RuntimeError('UNKNOWN: client deadline; SDK may continue; no retry')
                # Future.done can precede its completion callback by one GIL turn.
                boundary['future_done_observed_ns'] = time.monotonic_ns()
                boundary.update(timing)
                received = timing.get('future_completion_callback_ns', boundary['future_done_observed_ns'])
                boundary['host_response_time_kind'] = ('future_completion_callback' if
                    'future_completion_callback_ns' in timing else 'main_future_done_observation')
                raw = message_to_ordereddict(future.result())
                slots.received(i)
                record.event('service_response', slot=i, service=SERVICE, response=raw,
                             host_response_monotonic_ns=received)
                boundary['response_fsync_return_ns'] = time.monotonic_ns()
                record.save(f'response-{i+1}.json', dict(response=raw, host_response_monotonic_ns=received))
                boundary['timing'] = check_state(raw, received, plan, previous)
                previous = raw['read_batch']
            except Exception as error:
                boundary['reason'] = str(error)
                slots.stopped = True
                record.event('fault', message=str(error), slot=i, result=boundary['result'])
        while time.monotonic() < observation_end:
            observer.require_healthy()
            time.sleep(.01)
        outcome['observation_end_monotonic_ns'] = time.monotonic_ns()
        outcome['formal_window_complete']=observation_end_ns>=start_ns+int(plan['observation_s']*1e9)
        for i, future, timing in dispatched:
            if slots.rows[i]['result'] != 'REPLY_RECEIVED' and future.done():
                try:
                    record.save(f'late-response-{i+1}.json', dict(response=message_to_ordereddict(future.result()),
                        timing=timing, result_remains='UNKNOWN; not adopted after deadline'))
                    slots.rows[i]['late_reply_saved'] = True
                except Exception as error:
                    slots.rows[i]['late_reply_error'] = str(error)
        outcome['result'] = 'read_only_observation_complete' if outcome['formal_window_complete'] and all(
            x['result'] == 'REPLY_RECEIVED' and 'timing' in x for x in slots.rows) else 'incomplete_no_retry'
    except (Exception, KeyboardInterrupt) as error:
        outcome.update(result='stopped_no_retry', error=str(error), exception_type=type(error).__name__)
    finally:
        shutdown = observer.close(2) if observer else dict(complete=True, worker_joined=True, executor_closed=True)
        outcome.update(observer_shutdown=shutdown, logging_failed=record.failed.is_set() or not shutdown['complete'])
        if discovery is not None:
            preflight['structured_checks']=discovery.book.checks
            preflight['transitions']=discovery.book.transitions
            preflight['all_unmet']=discovery.book.summary()
        outcome['preflight'] = preflight
        if outcome.get('error') and shutdown['worker_joined']:
            record.event('fault', message=outcome['error'], origin='R1_preflight_or_observation',
                         request_results=slots.rows, preflight=preflight)
        if client is not None and shutdown['executor_closed']:
            node.destroy_client(client)
        if node is not None and shutdown['executor_closed']:
            node.destroy_node()
        if initialized and shutdown['executor_closed']:
            rclpy.try_shutdown()
        outcome['client_shutdown'] = shutdown['worker_joined'] and shutdown['executor_closed']
        outcome['requests_attempted'] = sum(x['result'] != 'NOT_SENT' for x in slots.rows)
        outcome['accepted_readonly_evidence'] = (outcome['result'] == 'read_only_observation_complete' and
            not outcome['logging_failed'] and outcome['client_shutdown'] and
            not any(s['event_counts'].get(reason, 0) for s in shutdown.get('streams', {}).values()
                    for reason in ('controller_diagnostic_fault', 'nonfinite_observation')))
        record.save('outcome.json', outcome)
        if shutdown['worker_joined']:
            record.close()
    print(json.dumps(dict(record_path=str(record.path), outcome=outcome), ensure_ascii=False))
    return 0 if outcome['accepted_readonly_evidence'] else 2


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--plan', type=Path, required=True)
    p.add_argument('--authorization', type=Path)
    p.add_argument('--workspace', type=Path, required=True)
    args = p.parse_args()
    plan = json.loads(args.plan.read_text())
    plan['_sha256'] = sha(args.plan)
    return run(plan, json.loads(args.authorization.read_text()) if args.authorization else None, args.workspace)


if __name__ == '__main__':
    raise SystemExit(main())
