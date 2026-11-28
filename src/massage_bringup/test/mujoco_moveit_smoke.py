"""Manual headless MoveIt -> MuJoCo check in an unoccupied local ROS domain."""
import argparse
import os
from pathlib import Path
import signal
import subprocess
import time
from massage_mujoco.test_isolation import prepare_test_domain, assert_mujoco_endpoints


def check_endpoints(domain):
    import rclpy
    rclpy.init(domain_id=domain)
    node = rclpy.create_node('mujoco_smoke_preflight')
    try:
        # Allow discovery to converge before checking exact endpoint ownership.
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        assert_mujoco_endpoints(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=False)
    domain = prepare_test_domain()
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY="1")
    with (args.output_dir / "system.log").open("w") as log:
        system = subprocess.Popen([
            "ros2", "launch", "massage_bringup", "sim.launch.py",
            f"simulation_domain_id:={domain}", "use_rviz:=false",
            "use_mujoco_viewer:=false", "run_demo:=false",
        ], env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        forced = False
        try:
            time.sleep(5)
            if system.poll() is not None:
                raise RuntimeError("MuJoCo system exited before the test")
            check_endpoints(domain)
            with (args.output_dir / "ptp.log").open("w") as task_log:
                task = subprocess.Popen([
                    "ros2", "launch", "massage_bringup", "ptp_joint_move.launch.py",
                    "backend:=mujoco", "use_massage_head:=true", "execute:=true",
                    "target_joint_positions:=[-3.111592653589793,1.5707963267948966,"
                    "-1.5707963267948966,1.5707963267948966,1.5707963267948966,-1.3089969389957472]",
                    "maximum_joint_travel:=0.1", "planning_attempts:=1",
                ], env=env, stdout=task_log, stderr=subprocess.STDOUT, start_new_session=True)
                try:
                    result = task.wait(timeout=40)
                finally:
                    if task.poll() is None:
                        os.killpg(task.pid, signal.SIGKILL)
                        task.wait()
                if result:
                    raise RuntimeError("MuJoCo PTP check failed; see ptp.log")
            # ros2 launch may return zero even when its task process failed.
            if "PTP第1段执行完成" not in (args.output_dir / "ptp.log").read_text():
                raise RuntimeError("PTP completion evidence is missing; see ptp.log")
            print("MoveIt -> MuJoCo short PTP: PASS", flush=True)
        finally:
            if system.poll() is None:
                system.send_signal(signal.SIGINT)
                try:
                    system.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    forced = True
                    os.killpg(system.pid, signal.SIGKILL)
                    system.wait()
            print("System shutdown required SIGKILL: " + str(forced), flush=True)
        shutdown_log = (args.output_dir / "system.log").read_text()
        if forced or 'process has died' in shutdown_log or 'Segmentation fault' in shutdown_log:
            raise RuntimeError('Simulation did not exit cleanly; see system.log')


if __name__ == "__main__":
    main()
