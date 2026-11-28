"""One CLI owns one task launch; uncertain outcomes never terminate that launch."""
import subprocess
import sys
import time


class RealTaskSession:
    def __init__(self, node, identifier, endpoint, interrupted):
        self.node = node
        self.identifier = identifier
        self.endpoint = endpoint
        self.interrupted = interrupted
        self.process = None
        self.ready = False
        self.submitted = False
        self.acknowledged = False
        self.clients = []

    def _task_nodes(self):
        return [(name, namespace) for name, namespace in
                self.node.get_node_names_and_namespaces()
                if name == 'real_technique_modules_node']

    def start(self):
        import rclpy
        from std_srvs.srv import Trigger

        # Discovery is an additional refusal check. The task process itself holds
        # the domain's flock before constructing a node, including in manual launch.
        rclpy.spin_once(self.node, timeout_sec=.1)
        services = {name for name, _ in self.node.get_service_names_and_types()}
        if self._task_nodes() or '/massage_task/cancel_motion_flow' in services:
            raise RuntimeError('task node already running; refusing reuse or takeover')
        if self.interrupted():
            return False
        prefix = '/massage_task/session_' + self.identifier
        self.ready_client = self.node.create_client(Trigger, prefix + '/ready')
        self.clients.append(self.ready_client)
        self.received_client = self.node.create_client(Trigger, prefix + '/result_received')
        self.clients.append(self.received_client)
        self.process = subprocess.Popen([
            'ros2', 'launch', 'massage_bringup', 'real_techniques.launch.py',
            'start_real_system:=false', 'task_session_id:=' + self.identifier,
            'task_endpoint:=' + self.endpoint,
        ], start_new_session=True)
        # Communication budget only. Readiness comes from the matching service reply.
        deadline = time.monotonic() + 30.0
        last_reason = 'task node or readiness service not discovered'
        while time.monotonic() < deadline:
            self.check()
            if self.interrupted():
                return False
            nodes = self._task_nodes()
            if len(nodes) > 1:
                raise RuntimeError('multiple task nodes discovered; no goal will be submitted')
            if len(nodes) == 1 and self.ready_client.service_is_ready():
                response = self._call(self.ready_client, deadline=deadline)
                if self._readiness_response(response):
                    self.ready = True
                    return True
                last_reason = response.message
            rclpy.spin_once(self.node, timeout_sec=.1)
        raise RuntimeError('owned task node readiness timed out; launch retained for diagnosis: '
                           + last_reason)

    def _readiness_response(self, response):
        if (response.message != self.identifier and
                (response.success or not response.message.startswith(self.identifier + '; '))):
            raise RuntimeError('owned task node readiness has wrong identity: ' + response.message)
        return response.success

    def check(self):
        if self.process is not None and self.process.poll() is not None:
            raise RuntimeError('owned task launch exited before its result/cleanup was confirmed')

    def before_submit(self):
        self.check()
        if self.submitted or not self.ready or len(self._task_nodes()) != 1:
            raise RuntimeError('task node identity/uniqueness unavailable; no goal submitted')
        # Initial readiness is never permanent authorization. Re-read immediately
        # before dispatch; the task's preparation still independently reads again.
        self.ready = False
        response = self._call(self.ready_client)
        if not self._readiness_response(response):
            raise RuntimeError('task feedback no longer ready; no goal submitted: ' + response.message)
        self.check()
        if len(self._task_nodes()) != 1:
            raise RuntimeError('task node uniqueness changed during readiness; no goal submitted')
        self.ready = True
        if self.interrupted():
            raise RuntimeError('task submission interrupted during readiness; no goal submitted')
        # Mark before dispatch: an exception during send leaves an unknown outcome.
        self.submitted = True

    def _call(self, client, *, deadline=None):
        import rclpy
        from std_srvs.srv import Trigger

        pending = client.call_async(Trigger.Request())
        response_deadline = time.monotonic() + 5.0
        if deadline is not None:
            response_deadline = min(response_deadline, deadline)
        while not pending.done() and time.monotonic() < response_deadline:
            # Drain the response even if the child has exited after sending it.
            rclpy.spin_once(self.node, timeout_sec=.05)
        if not pending.done():
            client.remove_pending_request(pending)
            raise RuntimeError('task session response unknown; node is not terminated')
        response = pending.result()
        if response is None:
            raise RuntimeError('task session returned no response')
        return response

    def result_received(self):
        response = self._call(self.received_client)
        if not response.success or response.message != self.identifier:
            raise RuntimeError('task result receipt was not acknowledged')
        self.acknowledged = True

    def wait_for_exit(self):
        import rclpy

        deadline = time.monotonic() + 10.0
        while self.process.poll() is None and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=.05)
        if self.process.poll() != 0:
            print('Task exit unconfirmed or failed; preserve node and inspect its diagnostics',
                  file=sys.stderr)
            return False
        return True

    def close(self):
        try:
            # No goal has been sent, so close this unused session's admission only.
            # The task still independently requires fresh idle/ownership evidence.
            if self.ready and not self.submitted and not self.acknowledged:
                self.result_received()
        finally:
            if self.process is not None and self.process.poll() is None:
                print('Task node retained pending stop, result delivery or recovery; '
                      'new commands will refuse reuse', file=sys.stderr)
            for client in self.clients:
                self.node.destroy_client(client)
