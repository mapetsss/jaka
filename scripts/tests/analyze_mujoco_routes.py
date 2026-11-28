#!/usr/bin/env python3
"""Offline FK of recorded simulation joints; no ROS nodes or control commands."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
from massage_mujoco.runtime import MujocoRuntime


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('directory', type=Path)
    args = parser.parse_args()
    runtime = MujocoRuntime()
    report = {'scope': 'recorded six-axis air motion, not contact validation', 'techniques': {}}
    for technique in ('press', 'push', 'knead'):
        with (args.directory / f'{technique}_normal_joints.csv').open() as stream:
            rows = list(csv.DictReader(stream))
        segments = {}
        for row in rows:
            if 'execute_technique' not in row['segment'] or row['owner'] != 'FOLLOW_JOINT_TRAJECTORY':
                continue
            position, _ = runtime.tool_pose_for_positions([float(row[f'q{i}']) for i in range(1, 7)])
            segments.setdefault(row['segment'], []).append([float(row['ros_s']), *position])
        results = []
        for segment, samples in segments.items():
            values = np.asarray(samples)
            entry = dict(segment=segment, samples=len(values),
                         duration_s=float(values[-1, 0]-values[0, 0]),
                         xyz_span_mm=(np.ptp(values[:, 1:], axis=0)*1000).tolist())
            if technique == 'knead':
                x = values[:, 1]+.471238630147741
                y = values[:, 2]-.156275068796867
                angle = np.unwrap(np.arctan2(y, x))
                radius = np.hypot(x, y)
                entry['measured_turns'] = float((angle[-1]-angle[0])/(2*np.pi))
                entry['radius_about_requested_center_mm'] = [float(radius.min()*1000), float(radius.max()*1000)]
            results.append(entry)
            with (args.directory / f'{segment}_tcp.csv').open('w') as stream:
                writer = csv.writer(stream)
                writer.writerow(['simulation_time_s', 'world_x_m', 'world_y_m', 'world_z_m'])
                writer.writerows(samples)
        report['techniques'][technique] = results
    report['nominal_times_s'] = {'press_three_cycles': 6, 'push_each_stroke': 8, 'knead_three_circles': 12}
    report['limitations'] = ('TCP spans include tracking and segment-entry transients; '
                             'they are not calibrated contact strokes or a physical force measurement.')
    (args.directory / 'measured_geometry.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
