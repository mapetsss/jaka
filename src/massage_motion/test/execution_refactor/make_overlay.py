#!/usr/bin/env python3
"""A1 test-only original decision overlay, fail-closed and byte-reversible.

Only Client/Handle aliases name the separate RPC double. Actual ROS includes,
UUID formatting, decoder, locks, branches, clocks and retry constants remain.
"""
import argparse
import hashlib
import json
from pathlib import Path


def generate(source):
    original = source.read_bytes()
    text = original.decode()
    edits = []

    def replace(before, after):
        nonlocal text
        if text.count(before) != 1:
            raise ValueError(f'Expected one anchor, got {text.count(before)}: {before!r}')
        text = text.replace(before, after, 1)
        edits.append({'before': before, 'after': after})

    def add(anchor, addition):
        replace(anchor, anchor + addition)

    add('#include "rclcpp_action/rclcpp_action.hpp"',
        '\n#include "rpc.hpp"\n#include "hooks.hpp"')
    replace('  using Client = rclcpp_action::Client<Action>;',
            '  using Client = a1_test_rpc::Client<Action>;')
    replace('  using Handle = rclcpp_action::ClientGoalHandle<Action>;',
            '  using Handle = a1_test_rpc::Handle<Action>;')
    add('    ~PreparationGuard()\n    {',
        '\n      a1_bench::check_thread();\n      state_bench::Region a1_region("preparation_guard");')
    add('  OperationPtr begin(std::shared_ptr<massage_motion::ExecutionCancellation> cancellation)\n  {',
        '\n    a1_bench::check_thread();\n    state_bench::Region a1_region("begin");')
    candidates = ['  Result cancel_with_result()\n  {',
                  '  CancelRequestResult request_cancel()\n  {']
    matches = [anchor for anchor in candidates if anchor in text]
    if len(matches) != 1:
        raise ValueError('Cannot identify exactly one original/new public cancel entry')
    add(matches[0], '\n    a1_bench::check_thread();\n    state_bench::Region a1_region("cancel_request");')
    add('    double execution_timeout, Decode decode, std::function<void()> interrupt = {})\n  {',
        '\n    a1_bench::check_thread();\n    state_bench::Region a1_region("run");')
    add('    options.goal_response_callback = [operation](typename Handle::SharedPtr handle) {',
        '\n        a1_bench::before_callback();\n        state_bench::Region a1_region("goal_response");\n        a1_bench::callback("goal_response_callback");')
    add('    options.result_callback = [weak_operation, decode](const typename Handle::WrappedResult & wrapped) {',
        '\n        a1_bench::before_callback();\n        state_bench::Region a1_region("result_callback");\n        a1_bench::callback("result_callback");')
    add('        client->async_cancel_goal(handle, [operation, goal_id = handle->get_goal_id()](auto response) {',
        '\n          a1_bench::before_callback();\n          state_bench::Region a1_region("cancel_response");\n          a1_bench::callback("cancel_response_callback");')
    add('    for (;;) {', '\n      a1_bench::poll(); // Only after submit returned, outside all original locks.')
    replace('      std::this_thread::sleep_for(std::chrono::milliseconds(5));\n    }\n  }\n\nprivate:',
            '      { state_bench::Pause a1_wait; std::this_thread::sleep_for(std::chrono::milliseconds(5)); }\n    }\n  }\n\nprivate:')
    stripped = text
    for edit in reversed(edits):
        if stripped.count(edit['after']) != 1:
            raise ValueError('Cannot uniquely reverse an A1 overlay edit')
        stripped = stripped.replace(edit['after'], edit['before'], 1)
    if stripped.encode() != original:
        raise ValueError('A1 overlay does not strip to byte-identical original source')
    return text, {'source': str(source.resolve()),
                  'source_sha256': hashlib.sha256(original).hexdigest(),
                  'overlay_sha256': hashlib.sha256(text.encode()).hexdigest(),
                  'stripped_matches_source': True, 'reversible_edits': edits}


def extract_native_decoder(source):
    """Copy the exact production lambda, without another decoder implementation."""
    original = source.read_bytes()
    opening = b'      [](const typename Handle::WrappedResult & wrapped) {'
    closing = b'\n      });\n  }\n};'
    if original.count(opening) != 1 or original.count(closing) != 1:
        raise ValueError('Native decoder extraction requires unique original lambda anchors')
    start = original.index(opening)
    end = original.index(closing) + len(b'\n      }')
    if end <= start:
        raise ValueError('Native decoder anchors are out of order')
    fragment = original[start:end]
    prefix = b'''#pragma once
// Test-only exact source extraction. Not an added native-wrapper interrupt API.
#include "massage_motion/action_execution_lifecycle.hpp"
namespace a1_extracted_native {
template<typename Action> struct Decoder {
  using Common = massage_motion::ActionExecutionLifecycle<Action>;
  using Handle = typename Common::Handle;
  using Result = typename Common::Result;
  using Error = typename Common::Error;
  using Status = typename Common::Status;
  static auto get()
  {
    return
'''
    suffix = b''';
  }
};
}  // namespace a1_extracted_native
'''
    generated = prefix + fragment + suffix
    stripped = generated[len(prefix):len(generated) - len(suffix)]
    reconstructed = original[:start] + stripped + original[end:]
    if stripped != fragment or reconstructed != original:
        raise ValueError('Native decoder extraction does not strip/reconstruct exact source bytes')
    digest = lambda data: hashlib.sha256(data).hexdigest()
    return generated, {
        'source': str(source.resolve()), 'source_sha256': digest(original),
        'fragment_sha256': digest(fragment), 'fragment_start_byte': start,
        'fragment_end_byte_exclusive': end, 'fragment_bytes': len(fragment),
        'generated_header_sha256': digest(generated),
        'stripped_generated_fragment_sha256': digest(stripped),
        'reconstructed_source_sha256': digest(reconstructed),
        'stripped_fragment_matches_source': True, 'reconstructed_matches_source': True,
        'scope': 'exact native decoder supplied to the real Common public Decode boundary; not native wrapper interrupt forwarding'}


def dep_escape(path):
    return str(path.resolve()).replace('\\', '\\\\').replace('$', '$$').replace(' ', '\\ ').replace('#', '\\#').replace(':', '\\:')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--source', required=True, type=Path)
    parser.add_argument('--native-source', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    text, receipt = generate(args.source)
    native, receipt['native_decoder'] = extract_native_decoder(args.native_source)
    target = args.output / 'massage_motion/action_execution_lifecycle.hpp'
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(text)
    native_target = args.output / 'a1_native_decoder.hpp'
    native_target.write_bytes(native)
    (args.output / 'source-overlay.json').write_text(json.dumps(receipt, indent=2) + '\n')
    outputs = [target, native_target, args.output / 'source-overlay.json']
    inputs = [args.source, args.native_source, Path(__file__)]
    (args.output / 'inputs.d').write_text(' '.join(map(dep_escape, outputs)) + ': ' +
                                       ' '.join(map(dep_escape, inputs)) + '\n')


if __name__ == '__main__':
    main()
