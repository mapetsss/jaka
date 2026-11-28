"""Finite, headless ROS entry for a six-axis non-human physical contact task."""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
import time

import rclpy
from rclpy.parameter import Parameter
from rclpy.utilities import remove_ros_args
from std_srvs.srv import Trigger

from massage_mujoco.ros_node import MujocoNode
from massage_mujoco.test_isolation import prepare_test_domain, assert_mujoco_endpoints


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--technique', choices=('press', 'push', 'knead'), required=True)
    parser.add_argument('--output', type=Path, required=True)
    options = parser.parse_args(remove_ros_args(args=args)[1:])
    if options.output.exists():
        raise FileExistsError(options.output)
    # Never inherit the real system domain, including direct ros2 run.
    domain = prepare_test_domain()
    rclpy.init(domain_id=domain)
    node = None
    try:
        node = MujocoNode(parameter_overrides=[
            Parameter('contact_task_fixture', value=True),
            Parameter('contact_task_technique', value=options.technique),
            Parameter('use_mujoco_viewer', value=False),
        ])
        discovery_end = time.monotonic() + 2
        while time.monotonic() < discovery_end:
            rclpy.spin_once(node, timeout_sec=0.05)
        assert_mujoco_endpoints(node)
        response = node._start_contact_task(Trigger.Request(), Trigger.Response())
        if not response.success:
            raise RuntimeError(response.message)
        deadline = time.monotonic() + 35
        while not node._contact_task.finished:
            if time.monotonic() > deadline:
                raise RuntimeError('physical task wall-clock timeout')
            rclpy.spin_once(node, timeout_sec=0.05)
        task = node._contact_task
        evidence = dict(technique=options.technique, domain=domain, state=task.state,
                        fault=task.fault, peak_force=task.peak_force,
                        recovery_confirmed=task.recovery_confirmed,
                        peak_lateral=task.peak_lateral, final_force=task.force,
                        events=task.events, trace=task.trace,
                        trace_columns=['simulation_time_s', 'phase', 'raw_force_n', 'tcp_x_m',
                                       'tcp_y_m', 'tcp_z_m', 'filtered_force_n'],
                        configuration=asdict(task.config), physics_step_s=node._runtime.model.opt.timestep,
                        backend='six-axis MujocoRuntime, no cabinet or SDK')
        options.output.parent.mkdir(parents=True, exist_ok=True)
        # Preserve earlier evidence; an existing destination is an error.
        with options.output.open('x') as stream:
            json.dump(evidence, stream, indent=2)
        print(json.dumps({k: v for k, v in evidence.items() if k != 'trace'}), flush=True)
        if task.state != 'COMPLETE':
            raise RuntimeError('contact task did not complete; see evidence')
    finally:
        if node is not None:
            # A shutdown does not promise physical unloading; terminate this
            # simulation, never send a recovery command to an external system.
            node._runtime.clear_trajectory_feedforward()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
