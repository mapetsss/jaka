"""SDK/ROS-free lifecycle substitutes; never launch production programs."""
import contextlib
import importlib.util
import io
import json
from pathlib import Path
import signal
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

SCRIPTS = Path(__file__).resolve().parents[1] / 'scripts'


def load(name, filename):
    spec = importlib.util.spec_from_file_location(name, SCRIPTS / filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


session_module = load('real_task_session', 'real_task_session.py')


def future(value):
    result = Mock()
    result.done.return_value = True
    result.result.return_value = value
    return result


class RealTaskSessionTest(unittest.TestCase):
    def setUp(self):
        self.identifier = '1234567890abcdef' * 2
        self.node = Mock()
        self.node.get_node_names_and_namespaces.return_value = []
        self.node.get_service_names_and_types.return_value = []
        self.node.create_client.side_effect = lambda *args: self.service()
        self.process = Mock()
        self.process.poll.return_value = None
        self.middleware = Mock()
        self.modules = {
            'rclpy': self.middleware,
            'std_srvs': SimpleNamespace(),
            'std_srvs.srv': SimpleNamespace(Trigger=SimpleNamespace(Request=SimpleNamespace)),
        }
        middleware_patch = patch.dict(sys.modules, self.modules)
        middleware_patch.start()
        self.addCleanup(middleware_patch.stop)
        self.session = session_module.RealTaskSession(
            self.node, self.identifier, '/massage_task/push', lambda: False)

    def service(self):
        client = Mock()
        client.service_is_ready.return_value = True
        client.call_async.return_value = future(
            SimpleNamespace(success=True, message=self.identifier))
        return client

    def spawn(self, *args, **kwargs):
        self.node.get_node_names_and_namespaces.return_value = [
            ('real_technique_modules_node', '/')]
        return self.process

    def start(self):
        with patch.dict(sys.modules, self.modules), patch.object(
                session_module.subprocess, 'Popen', side_effect=self.spawn) as popen:
            self.assertTrue(self.session.start())
        return popen

    def test_existing_node_or_service_refuses_without_launching(self):
        for node_present in (True, False):
            self.node.get_node_names_and_namespaces.return_value = (
                [('real_technique_modules_node', '/')] if node_present else [])
            self.node.get_service_names_and_types.return_value = (
                [] if node_present else [('/massage_task/cancel_motion_flow', ['std_srvs/srv/Trigger'])])
            with patch.dict(sys.modules, self.modules), patch.object(
                    session_module.subprocess, 'Popen') as popen, self.assertRaisesRegex(
                        RuntimeError, 'refusing reuse'):
                self.session.start()
            popen.assert_not_called()

    def test_matching_readiness_precedes_dispatch_and_receipt_precedes_exit(self):
        popen = self.start()
        args, kwargs = popen.call_args
        self.assertIn('start_real_system:=false', args[0])
        self.assertIn('task_session_id:=' + self.identifier, args[0])
        self.assertIn('task_endpoint:=/massage_task/push', args[0])
        self.assertTrue(kwargs['start_new_session'])
        self.session.before_submit()
        self.assertTrue(self.session.submitted)
        with patch.dict(sys.modules, self.modules):
            self.session.result_received()
            self.process.poll.return_value = 0
            self.assertTrue(self.session.wait_for_exit())
            self.session.close()
        self.assertTrue(self.session.acknowledged)
        self.assertEqual(self.node.destroy_client.call_count, 2)
        self.process.terminate.assert_not_called()
        self.process.kill.assert_not_called()

    def test_foreign_readiness_does_not_authorize_dispatch_or_kill_child(self):
        service = self.service()
        service.call_async.return_value = future(SimpleNamespace(success=True, message='old-session'))
        self.node.create_client.side_effect = None
        self.node.create_client.return_value = service
        with patch.dict(sys.modules, self.modules), patch.object(
                session_module.subprocess, 'Popen', side_effect=self.spawn), self.assertRaisesRegex(
                    RuntimeError, 'wrong identity'):
            self.session.start()
        with contextlib.redirect_stderr(io.StringIO()):
            self.session.close()
        self.assertFalse(self.session.submitted)
        self.process.terminate.assert_not_called()

    def test_duplicate_discovery_refuses_before_any_goal(self):
        self.start()
        self.node.get_node_names_and_namespaces.return_value *= 2
        with self.assertRaisesRegex(RuntimeError, 'uniqueness'):
            self.session.before_submit()
        self.assertFalse(self.session.submitted)

    def test_late_feedback_is_checked_until_ready_without_submitting_or_relaunching(self):
        service = self.service()
        service.call_async.side_effect = [future(SimpleNamespace(
            success=False, message=self.identifier + '; ROBOT_FEEDBACK_MISSING')),
            future(SimpleNamespace(success=False, message=self.identifier + '; batch valid=0')),
            future(SimpleNamespace(success=True, message=self.identifier))]
        self.node.create_client.side_effect = None
        self.node.create_client.return_value = service
        popen = self.start()
        popen.assert_called_once()
        self.assertEqual(service.call_async.call_count, 3)
        self.assertFalse(self.session.submitted)
        service.call_async.side_effect = None
        self.session.before_submit()
        self.assertTrue(self.session.submitted)
        self.assertEqual(service.call_async.call_count, 4)
        with self.assertRaisesRegex(RuntimeError, 'no goal submitted'):
            self.session.before_submit()
        self.assertEqual(service.call_async.call_count, 4)

    def test_readiness_timeout_preserves_latest_feedback_rejection(self):
        service = self.service()
        reason = self.identifier + '; STATE_BATCH_TIME_INVALID_OR_STALE'
        service.call_async.return_value = future(SimpleNamespace(success=False, message=reason))
        self.node.create_client.side_effect = None
        self.node.create_client.return_value = service
        with patch.object(session_module.subprocess, 'Popen', side_effect=self.spawn) as popen, \
                patch.object(session_module.time, 'monotonic', side_effect=[0, 0, 0, 31]), \
                self.assertRaisesRegex(RuntimeError, 'STATE_BATCH_TIME_INVALID_OR_STALE'):
            self.session.start()
        popen.assert_called_once()
        self.assertFalse(self.session.ready)
        self.assertFalse(self.session.submitted)
        self.process.terminate.assert_not_called()

    def test_feedback_lost_after_readiness_refuses_submission_and_retains_node(self):
        for reason in ('STATE_RESPONSE_TIMEOUT', 'ROBOT_FEEDBACK_MISSING',
                       'FEEDBACK_IDENTITY_INVALID_OR_CHANGED', 'tool_valid=0',
                       'mode_valid=0', 'recovery_required=1'):
            with self.subTest(reason=reason):
                self.session.ready = True
                self.session.process = self.process
                self.node.get_node_names_and_namespaces.return_value = [
                    ('real_technique_modules_node', '/')]
                self.session.ready_client = self.service()
                self.session.ready_client.call_async.return_value = future(SimpleNamespace(
                    success=False, message=self.identifier + '; ' + reason))
                with self.assertRaisesRegex(RuntimeError, reason):
                    self.session.before_submit()
                self.assertFalse(self.session.ready)
                self.assertFalse(self.session.submitted)
                with contextlib.redirect_stderr(io.StringIO()):
                    self.session.close()
                self.assertFalse(self.session.acknowledged)
                self.process.terminate.assert_not_called()

    def test_pre_submit_transport_timeout_is_not_retried_or_acknowledged(self):
        self.start()
        pending = future(None)
        pending.done.return_value = False
        self.session.ready_client.call_async.return_value = pending
        with patch.object(session_module.time, 'monotonic', side_effect=[0, 6]), \
                self.assertRaisesRegex(RuntimeError, 'response unknown'):
            self.session.before_submit()
        self.session.ready_client.remove_pending_request.assert_called_once_with(pending)
        self.assertFalse(self.session.submitted)
        self.assertFalse(self.session.ready)
        self.assertFalse(self.session.acknowledged)

    def test_interrupt_during_pre_submit_readiness_does_not_dispatch(self):
        self.start()
        self.session.interrupted = lambda: True
        with self.assertRaisesRegex(RuntimeError, 'interrupted during readiness'):
            self.session.before_submit()
        self.assertFalse(self.session.submitted)

    def test_child_start_failure_does_not_retry_or_reuse(self):
        self.process.poll.return_value = 1
        with patch.dict(sys.modules, self.modules), patch.object(
                session_module.subprocess, 'Popen', side_effect=self.spawn) as popen:
            with self.assertRaisesRegex(RuntimeError, 'launch exited'):
                self.session.start()
        popen.assert_called_once()
        self.assertFalse(self.session.submitted)

    def test_missing_readiness_times_out_and_retains_child(self):
        def no_ready(*args, **kwargs):
            return self.process
        with patch.dict(sys.modules, self.modules), patch.object(
                session_module.subprocess, 'Popen', side_effect=no_ready), patch.object(
                session_module.time, 'monotonic', side_effect=[0, 31]), self.assertRaisesRegex(
                    RuntimeError, 'readiness timed out'):
            self.session.start()
        self.process.terminate.assert_not_called()

    def test_exit_timeout_or_failure_preserves_node_and_reports_failure(self):
        self.start()
        self.session.submitted = True
        for status in (None, 1):
            self.process.poll.return_value = status
            with patch.dict(sys.modules, self.modules), patch.object(
                    session_module.time, 'monotonic', side_effect=[0, 11]), contextlib.redirect_stderr(io.StringIO()):
                self.assertFalse(self.session.wait_for_exit())
                self.session.close()
        self.process.terminate.assert_not_called()
        self.process.kill.assert_not_called()

    def test_lost_receipt_does_not_terminate_or_retry_motion(self):
        self.start()
        self.session.submitted = True
        pending = future(None)
        pending.done.return_value = False
        self.session.received_client.call_async.return_value = pending
        with patch.dict(sys.modules, self.modules), patch.object(
                session_module.time, 'monotonic', side_effect=[0, 6]), self.assertRaisesRegex(
                    RuntimeError, 'response unknown'):
            self.session.result_received()
        self.assertFalse(self.session.acknowledged)
        self.process.terminate.assert_not_called()

    def test_unsubmitted_interrupt_closes_only_owned_idle_admission(self):
        self.start()
        with patch.dict(sys.modules, self.modules), contextlib.redirect_stderr(io.StringIO()):
            self.session.close()
        self.assertTrue(self.session.acknowledged)
        self.assertFalse(self.session.submitted)
        endpoints = [call.args[1] for call in self.node.create_client.call_args_list]
        self.assertTrue(all('/session_' + self.identifier + '/' in item for item in endpoints))


class FourEntryLifecycleTest(unittest.TestCase):
    def run_entry(self, kind, *, recovery=False, stopped=True, rejected=False, startup=True,
                  lost_result=False, interrupt=False, delayed_acceptance=False,
                  target_reached=True, with_feedback=False):
        output = io.StringIO()
        order = []
        result = SimpleNamespace(success=not recovery, target_reached=target_reached,
                                 stop_confirmed=stopped, recovery_required=recovery, message='完成')
        wrapped = SimpleNamespace(status=5 if interrupt else 4, result=(
            result if kind == 'descend_to_force' else SimpleNamespace(result=result)))
        finished = future(wrapped)
        finished.done.side_effect = [False, True]
        if lost_result:
            finished.result.side_effect = RuntimeError('result communication unknown')
        handle = Mock(accepted=not rejected)
        handle.get_result_async.return_value = finished
        action = Mock()
        action.wait_for_server.return_value = True

        def send(goal, **kwargs):
            order.append('goal')
            self.assertEqual(len(kwargs['goal_uuid'].uuid), 16)
            for field, value in values.items():
                self.assertEqual(getattr(goal, field), [value] if field == 'direction_deg' else value)
            if with_feedback:
                feedback = SimpleNamespace(stage='按压')
                kwargs['feedback_callback'](SimpleNamespace(feedback=(
                    feedback if kind == 'descend_to_force' else SimpleNamespace(progress=feedback))))
            if interrupt:
                signal.getsignal(signal.SIGINT)(signal.SIGINT, None)
            accepted = future(handle)
            if delayed_acceptance:
                accepted.done.side_effect = [False, False, True]
            return accepted

        action.send_goal_async.side_effect = send
        session = Mock()
        session.start.side_effect = lambda: order.append('ready') or startup
        session.before_submit.side_effect = lambda: order.append('admit')
        session.wait_for_exit.return_value = True

        def receipt():
            self.assertIn('"recovery_required"', output.getvalue())
            order.append('receipt')

        session.result_received.side_effect = receipt
        middleware = Mock()

        def cancel(request):
            order.append(('cancel', request))
            return future(SimpleNamespace())

        middleware.create_node.return_value.create_client.return_value.call_async.side_effect = cancel
        types = {name: SimpleNamespace(Goal=SimpleNamespace)
                 for name in ('RunPress', 'RunPush', 'RunKnead', 'DescendToForce')}
        modules = {
            'real_technique_client': load('shared_real_client', 'real_technique_client.py'),
            'rclpy': middleware,
            'rclpy.action': SimpleNamespace(ActionClient=Mock(return_value=action)),
            'rclpy.signals': SimpleNamespace(SignalHandlerOptions=SimpleNamespace(NO=0)),
            'massage_msgs': SimpleNamespace(), 'massage_msgs.action': SimpleNamespace(**types),
            'unique_identifier_msgs': SimpleNamespace(),
            'unique_identifier_msgs.msg': SimpleNamespace(UUID=SimpleNamespace),
            'action_msgs': SimpleNamespace(),
            'action_msgs.srv': SimpleNamespace(CancelGoal=SimpleNamespace(
                Request=lambda: SimpleNamespace(goal_info=SimpleNamespace(
                    goal_id=None, stamp=SimpleNamespace(sec=0, nanosec=0))))),
            'rosidl_runtime_py': SimpleNamespace(),
            'rosidl_runtime_py.convert': SimpleNamespace(message_to_ordereddict=vars),
            'real_task_session': SimpleNamespace(RealTaskSession=Mock(return_value=session)),
        }
        client = load('entry_under_test', 'run_descend_to_force.py' if kind == 'descend_to_force'
                      else 'real_technique_client.py')
        values = {'target_force_n': 5} if kind == 'descend_to_force' else {
            'maximum_force_n': 5, 'duration_s': 60, 'frequency_per_min': 50}
        if kind == 'push':
            values.update(stroke_mm=20, direction_deg=0)
        if kind == 'knead':
            values.update(radius_mm=10)
        with patch.dict(sys.modules, modules), contextlib.redirect_stdout(output), contextlib.redirect_stderr(io.StringIO()):
            try:
                code = client.execute(values) if kind == 'descend_to_force' else client.execute(kind, values)
            except RuntimeError:
                if not lost_result:
                    raise
                code = 1
        session.close.assert_called_once()
        middleware.shutdown.assert_called_once()
        if with_feedback:
            self.assertEqual(json.loads(output.getvalue().splitlines()[1]), {'stage': '按压'})
            self.assertEqual(json.loads(output.getvalue().splitlines()[-1]), vars(result))
        return code, session, action, handle, order

    def test_all_four_entries_start_once_submit_once_and_acknowledge_after_output(self):
        for kind in ('press', 'push', 'knead', 'descend_to_force'):
            with self.subTest(kind=kind):
                code, session, action, _, order = self.run_entry(kind)
                self.assertEqual(code, 0)
                self.assertEqual(order, ['ready', 'admit', 'goal', 'receipt'])
                session.start.assert_called_once()
                action.send_goal_async.assert_called_once()
                session.wait_for_exit.assert_called_once()

    def test_recovery_or_unconfirmed_stop_cannot_report_clean_exit(self):
        for kind in ('press', 'push', 'knead', 'descend_to_force'):
            for recovery, stopped in ((True, True), (False, False)):
                with self.subTest(kind=kind, recovery=recovery, stopped=stopped):
                    code, session, action, _, _ = self.run_entry(kind, recovery=recovery, stopped=stopped)
                    self.assertEqual(code, 1)
                    session.result_received.assert_called_once()
                    if recovery:
                        session.wait_for_exit.assert_not_called()
                    else:
                        session.wait_for_exit.assert_called_once()
                    action.send_goal_async.assert_called_once()

    def test_ctrl_c_keeps_action_cancel_and_waits_for_result(self):
        for kind in ('press', 'push', 'knead', 'descend_to_force'):
            code, session, action, handle, _ = self.run_entry(kind, interrupt=True)
            self.assertEqual(code, 130)
            handle.cancel_goal_async.assert_called_once()
            session.result_received.assert_called_once()
            action.send_goal_async.assert_called_once()

    def test_interrupted_start_or_rejected_goal_never_retries(self):
        for kind in ('press', 'push', 'knead', 'descend_to_force'):
            for startup, rejected in ((False, False), (True, True)):
                with self.subTest(kind=kind, startup=startup, rejected=rejected):
                    code, session, action, _, _ = self.run_entry(
                        kind, startup=startup, rejected=rejected)
                    self.assertEqual(code, 130 if not startup else 1)
                    self.assertEqual(action.send_goal_async.call_count, int(startup))
                    session.result_received.assert_not_called()

    def test_lost_action_result_is_not_acknowledged_or_replayed(self):
        for kind in ('press', 'push', 'knead', 'descend_to_force'):
            with self.subTest(kind=kind):
                code, session, action, _, _ = self.run_entry(kind, lost_result=True)
                self.assertEqual(code, 1)
                session.result_received.assert_not_called()
                session.wait_for_exit.assert_not_called()
                action.send_goal_async.assert_called_once()

    def test_cancel_during_delayed_acceptance_targets_only_the_owned_uuid(self):
        for kind in ('press', 'push', 'knead', 'descend_to_force'):
            with self.subTest(kind=kind):
                code, session, action, handle, order = self.run_entry(
                    kind, interrupt=True, delayed_acceptance=True)
                self.assertEqual(code, 130)
                requests = [item[1] for item in order if isinstance(item, tuple)]
                self.assertEqual(len(requests), 1)
                sent_uuid = action.send_goal_async.call_args.kwargs['goal_uuid'].uuid
                self.assertEqual(requests[0].goal_info.goal_id.uuid, sent_uuid)
                self.assertTrue(any(sent_uuid))
                self.assertEqual(requests[0].goal_info.stamp.sec, 0)
                self.assertEqual(requests[0].goal_info.stamp.nanosec, 0)
                action.send_goal_async.assert_called_once()
                handle.cancel_goal_async.assert_called_once()
                session.result_received.assert_called_once()

    def test_flat_and_nested_feedback_and_results_keep_their_wire_content(self):
        for kind in ('press', 'push', 'knead', 'descend_to_force'):
            with self.subTest(kind=kind):
                self.assertEqual(self.run_entry(kind, with_feedback=True)[0], 0)

    def test_only_descent_requires_target_reached_in_addition_to_success(self):
        for kind in ('press', 'push', 'knead', 'descend_to_force'):
            with self.subTest(kind=kind):
                code = self.run_entry(kind, target_reached=False)[0]
                self.assertEqual(code, 1 if kind == 'descend_to_force' else 0)


class ManagedLaunchTest(unittest.TestCase):
    def test_managed_launch_rejects_system_start_and_propagates_child_failure(self):
        class Configuration:
            def __init__(self, name):
                self.name = name

            def perform(self, context):
                return context[self.name]

        modules = {
            'ament_index_python': SimpleNamespace(),
            'ament_index_python.packages': SimpleNamespace(get_package_share_directory=Mock()),
            'launch': SimpleNamespace(LaunchDescription=Mock()),
            'launch.actions': SimpleNamespace(**{name: Mock() for name in (
                'DeclareLaunchArgument', 'IncludeLaunchDescription', 'OpaqueFunction', 'RegisterEventHandler')}),
            'launch.conditions': SimpleNamespace(IfCondition=Mock()),
            'launch.launch_description_sources': SimpleNamespace(PythonLaunchDescriptionSource=Mock()),
            'launch.substitutions': SimpleNamespace(LaunchConfiguration=Configuration),
            'launch.event_handlers': SimpleNamespace(OnProcessExit=Mock()),
            'launch_ros': SimpleNamespace(),
            'launch_ros.actions': SimpleNamespace(Node=Mock()),
            'launch_ros.parameter_descriptions': SimpleNamespace(ParameterValue=Mock()),
            'moveit_configs_utils': SimpleNamespace(MoveItConfigsBuilder=Mock()),
        }
        path = SCRIPTS.parents[1] / 'massage_bringup/launch/real_techniques.launch.py'
        spec = importlib.util.spec_from_file_location('managed_launch_under_test', path)
        launch = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, modules):
            spec.loader.exec_module(launch)
            context = {'task_session_id': '1' * 32, 'start_real_system': 'false'}
            self.assertEqual(launch._check_session(context), [])
            self.assertEqual(launch._task_exited(SimpleNamespace(returncode=0), context), [])
            with self.assertRaisesRegex(RuntimeError, 'exit code 2'):
                launch._task_exited(SimpleNamespace(returncode=2), context)
            context['start_real_system'] = 'true'
            with self.assertRaisesRegex(RuntimeError, 'start_real_system'):
                launch._check_session(context)
            context['task_session_id'] = ''
            self.assertEqual(launch._task_exited(SimpleNamespace(returncode=2), context), [])


if __name__ == '__main__':
    unittest.main()
