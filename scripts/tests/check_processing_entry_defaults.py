"""Exercise default read-only entries with synthetic FT in a fresh local domain.

No robot driver, motion client, force controller or simulator is launched.
"""
from pathlib import Path
import os
import runpy
import signal
import subprocess
import tempfile
import time


def main():
    root = Path(__file__).resolve().parents[2]
    isolation = runpy.run_path(str(
        root / 'src/massage_mujoco/massage_mujoco/test_isolation.py'))
    domain = isolation['prepare_test_domain']()
    os.environ['JAKA_TEST_DOMAIN_ID'] = str(domain)
    from ament_index_python.packages import get_package_prefix
    import rclpy
    from geometry_msgs.msg import WrenchStamped

    def executable(package, name):
        return str(Path(get_package_prefix(package)) / 'lib' / package / name)

    # Approved retired entrypoints are no longer installed; do not execute stale binaries.
    retired = ('sdk_test', 'servoj_demo', 'fixed_joint1_negative_goal', 'native_joint_move_smoke')
    assert all(not Path(executable('jaka_driver', name)).exists() for name in retired), \
        'Stale retired binaries remain in the selected installation; rebuild/clean that installation'

    idle = subprocess.run([executable('massage_jaka', 'real_tool_drive_smoke_demo')],
                          capture_output=True, text=True, timeout=5)
    assert idle.returncode == 0 and 'SAFE IDLE' in (idle.stdout + idle.stderr), idle

    rclpy.init(domain_id=domain)
    node = rclpy.create_node('processing_defaults_fixture')
    publisher = node.create_publisher(WrenchStamped, '/massage/ft_sensor/wrench_raw', 10)
    children = []
    try:
        with tempfile.TemporaryDirectory(prefix='processing-defaults-') as tmp:
            streams = []
            try:
                for name in ('force_admittance_demo', 'wrench_processing_demo'):
                    stream = open(Path(tmp) / (name + '.log'), 'w+')
                    streams.append(stream)
                    children.append(subprocess.Popen(
                        [executable('massage_motion', name)],
                        stdout=stream, stderr=subprocess.STDOUT))
                deadline = time.monotonic() + 5
                while publisher.get_subscription_count() != 2:
                    assert time.monotonic() < deadline, 'FT subscriptions did not appear'
                    rclpy.spin_once(node, timeout_sec=.02)
                names = {name for name, _ in node.get_node_names_and_namespaces()}
                assert names <= {'processing_defaults_fixture', 'force_admittance_demo',
                                 'wrench_processing_demo'}, names
                # Default MuJoCo massage-head FT frame, with strictly increasing stamps.
                for _ in range(120):
                    message = WrenchStamped()
                    message.header.frame_id = 'massage_head_link'
                    message.header.stamp = node.get_clock().now().to_msg()
                    publisher.publish(message)
                    rclpy.spin_once(node, timeout_sec=.01)
                time.sleep(.1)
            finally:
                for child in children:
                    if child.poll() is None:
                        child.send_signal(signal.SIGINT)
                for child in children:
                    try:
                        child.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        child.kill()
                        child.wait()
                        raise
                logs = []
                for stream in streams:
                    stream.seek(0)
                    logs.append(stream.read())
                    stream.close()
            assert all(child.returncode == 0 for child in children), logs
            assert len(logs) == 2 and all('基线标定完成' in log for log in logs), logs
            print(f'PASS: retired entries, SAFE IDLE and both FT baselines; domain={domain}')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
