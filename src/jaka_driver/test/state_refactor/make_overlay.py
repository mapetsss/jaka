#!/usr/bin/env python3
"""Generate fail-closed, test-only copies with measurement scopes.

No branch/expression/constant/clock/SDK call is substituted. CMake compiles these
copies only into benchmark targets; normal targets compile original sources.
All anchors must match once. The script is identical in baseline and candidate.
"""
import argparse
import hashlib
import json
from pathlib import Path

EDITS = []


def replace_once(text, before, after):
    if text.count(before) != 1:
        raise ValueError(f'Expected one source anchor, got {text.count(before)}: {before!r}')
    EDITS.append((before, after))
    return text.replace(before, after, 1)


def insert_once(text, anchor, addition, before=False):
    return replace_once(text, anchor, addition + anchor if before else anchor + addition)


def overlay(name, text):
    original = text
    EDITS.clear()
    text = insert_once(text, text.splitlines(keepends=True)[0], '#include "measurement.hpp"\n', before=True)
    if name == 'follow_joint_trajectory_server':
        for method in ('abort_motion_and_exit_servo', 'exit_servo_mode'):
            anchor = f'int FollowJointTrajectoryServer::{method}()\n{{'
            text = insert_once(text, anchor, f'\n    state_bench::Region measured("{method}");')
        text = insert_once(text,
            '    do {\n        {',
            '\n            state_bench::Region measured("confirm_stopped_observation");', before=False)
        text = replace_once(text,
            '        std::this_thread::sleep_for(std::chrono::milliseconds(10));\n    } while (FeedbackClock::now() < deadline);',
            '        { state_bench::Pause wait; std::this_thread::sleep_for(std::chrono::milliseconds(10)); }\n    } while (FeedbackClock::now() < deadline);')
        text = insert_once(text,
            '    const auto finish = [this, &cleanup_confirmed]() {',
            '\n        state_bench::Region measured("trajectory_finish");')
        text = insert_once(text,
            '    if (use_edg_)\n    {\n        int init_ret;\n        {',
            '\n            state_bench::Region measured("edg_request");')
        text = insert_once(text,
            '    std::string filter_description;\n    {',
            '\n        state_bench::Region measured("servo_request");')
    elif name == 'native_cartesian_move_server':
        text = insert_once(text,
            '  while (rclcpp::ok() && !shutting_down_.load())\n  {',
            '\n    state_bench::iteration();')
        # Lifetime ends on continue/return too. Explicit closing before the
        # existing sleep leaves wall-clock waits outside measured decisions.
        text = insert_once(text,
            '    // Positive hold is a queue barrier inside this one Goal.',
            '    {\n    state_bench::Region measured("linear_decision");\n', before=True)
        # A pause primitive, rather than moving the sleep/continue across C++
        # scopes, keeps lifetime and control flow unchanged.
        text = replace_once(text, '          std::this_thread::sleep_for(period);\n          continue;',
            '          { state_bench::Pause wait; std::this_thread::sleep_for(period); }\n          continue;')
        text = insert_once(text,
            '\n    std::this_thread::sleep_for(period);',
            '\n    } // measured linear decision and existing progress guards\n', before=True)
        # The transition has occurred before the existing log. Hook after the
        # log statement, preserving the actual production hold_started clock.
        # Both reviewed versions keep the actual hold-entry log inside this
        # decision region. Accept its old local and new context projections;
        # exactly one must exist, with no algorithm or metric substitution.
        hold_stamps = [
            'static_cast<long long>(std::chrono::duration_cast<std::chrono::nanoseconds>(hold_started.time_since_epoch()).count()));',
            'static_cast<long long>(std::chrono::duration_cast<std::chrono::nanoseconds>(cycle.hold_started().time_since_epoch()).count()));']
        matching = [anchor for anchor in hold_stamps if text.count(anchor)]
        if len(matching) != 1:
            raise ValueError('Expected exactly one original/context hold timestamp log')
        text = insert_once(text, matching[0], '\n          state_bench::decision("hold_enter");')
    else:
        raise ValueError(f'Unknown overlay {name}')
    stripped = text
    for before, after in reversed(EDITS):
        if stripped.count(after) != 1:
            raise ValueError('Cannot uniquely strip test overlay')
        stripped = stripped.replace(after, before, 1)
    if stripped != original:
        raise ValueError('Stripping measurement hooks changed production source')
    return text


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--source', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    files = {}
    for name in ('follow_joint_trajectory_server', 'native_cartesian_move_server'):
        source = args.source / f'{name}.cpp'
        original = source.read_bytes()
        changed = overlay(name, original.decode()).encode()
        target = args.output / source.name
        target.write_bytes(changed)
        files[str(source.resolve())] = {'source_sha256': hashlib.sha256(original).hexdigest(),
            'overlay_sha256': hashlib.sha256(changed).hexdigest(), 'overlay': str(target.resolve()),
            'stripped_matches_source': True, 'reversible_edits': list(EDITS)}
    (args.output / 'source-overlay.json').write_text(json.dumps({'test_only': True, 'files': files}, indent=2) + '\n')


if __name__ == '__main__':
    main()
