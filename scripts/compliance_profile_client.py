#!/usr/bin/env python3
"""One explicit compliance request, finite observation, existing RunRecord evidence.

Never starts a driver, creates an SDK session, retries a write or runs recovery.
Use --plan for the exact request and execution identity; --authorization for the
matching field receipt. Tests require a localhost-only synthetic endpoint guard.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import time
import threading

from demo_run_record import RunRecord, process_identity
from feedback_streams import has_nonfinite
from feedback_policy import OBSERVATION_NS
from feedback_topic_observer import FeedbackTopicObserver


PENDING = 'configuration_acknowledged_observation_pending'
OBSERVED = 'observed_configuration_confirmed_not_physical_calibration'


class DiagnosticHistory:
    """Update on every frame; later normal frames retain faults and coverage loss."""
    def __init__(self, gap_ns=OBSERVATION_NS):
        self.gap_ns = gap_ns
        self.last = None
        self.faults = []
        self.coverage_errors = []
        self.received = 0

    def receive(self, row):
        self.received += 1
        if self.last is not None:
            if row['sequence'] != self.last['sequence'] + 1:
                self.coverage_errors.append('sequence gap or duplicate')
            if row['session_epoch'] != self.last['session_epoch']:
                self.coverage_errors.append('session changed')
            delta = row['read_monotonic_ns'] - self.last['read_monotonic_ns']
            if not 0 < delta <= self.gap_ns:
                self.coverage_errors.append('host interval invalid or gap')
        if not row['valid'] or row['sdk_read_error']:
            self.coverage_errors.append('invalid read; controller code unknown')
        if (row.get('controller_code') or (row['valid'] and (row['motion_state'] != 0 or
              row['power_state'] != 1 or row['servo_state'] != 1 or row['collision_state']))):
            self.faults.append(row)
        self.last = row

    def summary(self):
        return dict(received=self.received, faults=self.faults,
                    coverage_errors=self.coverage_errors,
                    hardware_sample_count=None, hardware_time=None,
                    note='sequence is driver host-read sequence, not hardware sampling')


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def guard(plan, authorization):
    if str(plan['domain']) != os.environ.get('ROS_DOMAIN_ID'):
        raise RuntimeError('domain differs from reviewed plan')
    if plan['mode'] == 'isolated_sdk_stub':
        if (os.environ.get('ROS_LOCALHOST_ONLY') != '1' or
                os.environ.get('JAKA_TEST_DOMAIN_ID') != str(plan['domain']) or
                plan['domain'] in (0, 66) or plan['expected_node'] != 'compliance_sdk_stub'):
            raise RuntimeError('refuse real/unknown test environment before ROS init')
    elif plan['mode'] == 'field':
        if (not authorization or authorization.get('plan_sha256') != plan['_sha256'] or
                authorization.get('explicit_user_authorization') is not True or
                authorization.get('maximum_write_requests') != 1 or
                not authorization.get('source')):
            raise RuntimeError('missing matching explicit field authorization')
        current = process_identity(plan['driver_pid'])
        if not current or current['start_ticks'] != str(plan['driver_start_ticks']):
            raise RuntimeError('driver identity changed; no relogin or restart')
        if sha(f"/proc/{plan['driver_pid']}/exe") != plan['driver_executable_sha256']:
            raise RuntimeError('driver executable changed')
    else:
        raise RuntimeError('unknown endpoint mode')


def run(plan, authorization, workspace):
    guard(plan, authorization)
    import rclpy
    from rosidl_runtime_py.convert import message_to_ordereddict
    from massage_msgs.srv import SetComplianceProfile, GetComplianceOperation

    record = RunRecord(workspace)
    record.save('plan.json', plan)
    record.stage = 'compliance_configuration_only'
    tracker = DiagnosticHistory()
    tracker_lock = threading.Lock()
    receipt = dict(result='incomplete', writes_sent=0, driver_result=None,
                   physical_compensation_verified=False, request_boundaries=[])
    node = None
    observer = None
    failure = None
    initialized = False
    try:
        rclpy.init(args=[])
        initialized = True
        node = rclpy.create_node('compliance_profile_client')

        def inspect(topic, raw):
            problems = ['nonfinite_observation'] if has_nonfinite(raw) else []
            if topic.endswith('controller_diagnostics'):
                row = json.loads(raw['data'])
                with tracker_lock:
                    tracker.receive(row)
                if row.get('controller_code'):
                    problems.append('controller_diagnostic_fault')
                if not row.get('valid') or row.get('sdk_read_error'):
                    problems.append('diagnostic_invalid')
            return problems

        observer = FeedbackTopicObserver(node, record, inspect=inspect,
            capacity=plan.get('feedback_cache_capacity', 1),
            source_identity={key: plan.get(key) for key in
                ('domain', 'expected_node', 'driver_pid', 'driver_start_ticks', 'driver_executable_sha256')})

        def history():
            with tracker_lock:
                return tracker.summary()

        def spin(seconds):
            until = time.monotonic()+seconds
            while time.monotonic() < until:
                time.sleep(min(.02, max(0, until-time.monotonic())))
                observer.require_healthy()

        spin(1)

        def endpoints(service):
            guard(plan, authorization)
            nodes = node.get_node_names_and_namespaces()
            allowed = {(plan['expected_node'], '/'), (node.get_name(), '/')}
            if set(nodes) != allowed or len(nodes) != 2:
                raise RuntimeError(f'unknown or duplicate endpoint: {nodes}')
            owners = []
            for name, namespace in nodes:
                for actual, _ in node.get_service_names_and_types_by_node(name, namespace):
                    if actual == service:
                        owners.append(name)
            if owners != [plan['expected_node']]:
                raise RuntimeError(f'unexpected service owners {owners}')
            for topic, count in observer.statistics().items():
                if not count['received']:
                    continue  # Missing streams remain explicit in outcome; not invented as received.
                infos = node.get_publishers_info_by_topic(topic)
                if len(infos) != 1 or infos[0].node_name != plan['expected_node']:
                    raise RuntimeError('unknown/duplicate feedback publisher '+topic)

        def call(kind, service, request, write=False):
            boundary = dict(service=service, write=write, entered_ns=time.monotonic_ns())
            receipt['request_boundaries'].append(boundary)
            observer.require_healthy()
            boundary['endpoint_guard_start_ns'] = time.monotonic_ns()
            endpoints(service)
            boundary['endpoint_guard_end_ns'] = time.monotonic_ns()
            if write and not history()['received']:
                raise RuntimeError("diagnostic stream unavailable; refuse new write")
            if write and receipt['writes_sent']:
                raise RuntimeError('one-shot write bound exceeded')
            client = node.create_client(kind, service)
            try:
                boundary['discovery_start_ns'] = time.monotonic_ns()
                if not client.wait_for_service(timeout_sec=3):
                    raise RuntimeError('service unavailable; no request sent')
                boundary['discovery_end_ns'] = time.monotonic_ns()
                boundary['intent_start_ns'] = time.monotonic_ns()
                record.event('service_request', service=service, request=message_to_ordereddict(request))
                boundary['intent_fsync_return_ns'] = time.monotonic_ns()
                if record.failed.is_set():
                    raise RuntimeError('write intent not persisted; refuse request')
                if write:
                    receipt['writes_sent'] += 1
                future = client.call_async(request)
                boundary['call_async_return_ns'] = time.monotonic_ns()
                until = time.monotonic()+plan.get('response_timeout_seconds', 15)
                while not future.done() and time.monotonic() < until:
                    spin(.02)
                if not future.done():
                    raise RuntimeError('UNKNOWN response deadline; write may have executed; no retry')
                boundary['future_done_observed_ns'] = time.monotonic_ns()
                response = future.result()
                record.event('service_response', service=service, response=message_to_ordereddict(response))
                boundary['response_fsync_return_ns'] = time.monotonic_ns()
                return response
            finally:
                node.destroy_client(client)
                boundary['client_destroyed_ns'] = time.monotonic_ns()

        request = SetComplianceProfile.Request()
        for key, value in plan['request'].items():
            setattr(request, key, value)
        response = call(SetComplianceProfile, '/jaka_driver/set_compliance_profile', request, write=True)
        receipt['operation_id'] = response.operation_id
        result = json.loads(response.operation_json)
        record.save('configuration-response.json', result)
        # A response acknowledges configuration only. Even diagnostic/partial results
        # continue the bounded passive observation and read-only final query.
        until = time.monotonic()+plan.get('maximum_observation_seconds', 7)
        query_number = 0
        while result.get('writes_started') and not result.get('observation_closed_monotonic_ns'):
            if time.monotonic() >= until:
                raise RuntimeError('observation deadline; final state unconfirmed')
            spin(.05)
            q = GetComplianceOperation.Request()
            q.operation_id = response.operation_id
            final = call(GetComplianceOperation, '/jaka_driver/get_compliance_operation', q)
            query_number += 1
            result = json.loads(final.operation_json)
        receipt.update(driver_result=result, query_count=query_number,
                       result=result.get('result', 'unknown'))
    except Exception as error:
        receipt.update(result='unknown_or_stopped_no_retry', error=str(error), accepted=False,
                       exception_type=type(error).__name__)
        failure = error
    finally:
        shutdown = observer.close() if observer is not None else dict(complete=True, worker_joined=True)
        with tracker_lock:
            diagnostic_history = tracker.summary()
        scoped_faults = [f for f in diagnostic_history['faults']
                         if f.get('operation_id') == receipt.get('operation_id')]
        receipt.update(diagnostic_history=diagnostic_history,
                       streams=shutdown.get('streams', {}), observer_shutdown=shutdown,
                       logging_failed=record.failed.is_set() or not shutdown['complete'],
                       observer_operation_faults=scoped_faults)
        receipt['accepted'] = (failure is None and receipt['result'] == OBSERVED and
            not scoped_faults and not diagnostic_history['coverage_errors'] and
            diagnostic_history['received'] > 0 and not receipt['logging_failed'])
        if failure is not None and shutdown['worker_joined']:
            record.exception(failure)
        lifecycle_safe = shutdown.get('executor_closed', True)
        if node is not None and lifecycle_safe:
            node.destroy_node()
        if initialized and lifecycle_safe:
            rclpy.try_shutdown()
        receipt['client_shutdown'] = shutdown['worker_joined'] and lifecycle_safe
        receipt['node_context_cleanup_deferred'] = not lifecycle_safe
        try:
            record.save('outcome.json', receipt)
        finally:
            # Do not close descriptors underneath a blocked fsync. The client
            # reports incomplete shutdown; its owning supervisor handles exit.
            if shutdown['worker_joined']:
                record.close()
    print(json.dumps(dict(record_path=str(record.path), outcome=receipt), ensure_ascii=False))
    return 0 if receipt.get('accepted') else 2


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--plan', type=Path, required=True)
    p.add_argument('--authorization', type=Path)
    p.add_argument('--workspace', type=Path, default=Path(__file__).resolve().parents[1])
    args = p.parse_args()
    plan = json.loads(args.plan.read_text())
    plan['_sha256'] = sha(args.plan)
    auth = json.loads(args.authorization.read_text()) if args.authorization else None
    return run(plan, auth, args.workspace)


if __name__ == '__main__':
    raise SystemExit(main())
