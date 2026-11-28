#!/usr/bin/env python3
"""Compare references and feedback in the cabinet clock; never changes motion."""
import argparse
import bisect
import json
import math
from pathlib import Path
import statistics


def compare(rows, delay_ms=None):
    if not rows:
        raise ValueError('empty cabinet trace')
    times = [row['call_start_ns'] for row in rows]
    if any(b <= a for a, b in zip(times, times[1:])):
        raise ValueError('command times must strictly advance')
    technique = rows[0]['technique']
    errors = []
    for row in rows:
        feedback = row['feedback']
        if not feedback['valid']:
            continue
        aligned = (feedback['read_start_ns'] - int(delay_ms * 1e6) if delay_ms is not None
                   else row['aligned_feedback_read_ns'])
        index = bisect.bisect_right(times, aligned) - 1
        if index < 0:
            continue  # No reference existed at this time; do not invent an initial command.
        target = rows[index]['command_pose']
        actual = feedback['pose']
        errors.append([actual[i] - target[i] for i in range(3)])
    intervals = [(b-a)/1e6 for a, b in zip(times, times[1:])]
    debt = [(row['call_start_ns']-row['planned_ns'])/1e6 for row in rows]
    controlled_axes = (0, 1, 2) if technique == 'press' else (0, 1)
    def rms(axes):
        return math.sqrt(statistics.mean(sum(error[i]**2 for i in axes) for error in errors)) if errors else None
    return dict(technique=technique, submitted_points=len(rows), compared_feedback=len(errors),
                feedback_time_kind='SDK read start; not sensor acquisition time',
                mean_send_interval_ms=statistics.mean(intervals) if intervals else None,
                maximum_send_interval_ms=max(intervals) if intervals else None,
                maximum_start_lateness_ms=max(debt),
                xyz_rms_error_mm=rms((0, 1, 2)), controlled_axes_rms_error_mm=rms(controlled_axes),
                maximum_absolute_normal_error_mm=max(abs(error[2]) for error in errors) if errors else None,
                execution_index_available=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trace', type=Path)
    parser.add_argument('--delay-ms', type=float)
    args = parser.parse_args()
    if args.delay_ms is not None and (not math.isfinite(args.delay_ms) or args.delay_ms < 0):
        parser.error('delay must be finite and nonnegative')
    print(json.dumps(compare([json.loads(line) for line in args.trace.read_text().splitlines()],
                             args.delay_ms), indent=2, allow_nan=False))
