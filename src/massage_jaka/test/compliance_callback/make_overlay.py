#!/usr/bin/env python3
"""Root-only future build step: exact pinned inputs -> NEW reversible test overlay.

No imports of project/runtime modules, compilation or payload execution. Refuse
old output, changed sources, ambiguous anchors and any non-identical reverse.
"""
import argparse
import difflib
import hashlib
import json
from pathlib import Path
import re

SOURCES = {
    'src/massage_jaka/src/force/jaka_compliance_controller.cpp':
        'fd37660450eee2f922b4bc72b38d2b34ecd63c814d6f65acb42974e32dc81498',
    'src/massage_jaka/src/jaka_tool_drive_client.cpp':
        '24f90c9432654e77be5fe9c098916e4db9ac042675f7037a9c64776bddedf952',
    'src/massage_jaka/src/force/jaka_native_force_controller.cpp':
        '1cb7aadb15fde009ccf2d22195e50a9d44d721e4426531a02fba2cc02f3a06e5',
    'src/massage_motion/include/massage_motion/execution_callback_executor.hpp':
        '1b2dcc59878397a482e0ef04698e9ceabbc2ce5e582c759b10d0c2723bf18c2d',
    'src/massage_motion/src/wrench_subscriber.cpp':
        '8a237e5c09dd34989ad35866ad821cb62df1a4bbf3cac56d049214abff6374ee',
}
# Exact accepted atomic source variants, not a signature/SHA wildcard.
ATOMIC_SOURCES = {
    'src/massage_jaka/src/force/jaka_compliance_controller.cpp':
        'ff54e2ba0ed798f61a35df04d475380371017aeb0ef842b4d3bcdff03d7616a3',
    'src/massage_jaka/src/jaka_tool_drive_client.cpp':
        '4edc82e40036b420e39c961a220d29228db4e1313c81d32d13916743688bad9d',
    'src/massage_jaka/src/force/jaka_native_force_controller.cpp':
        '27dd98ae573f256d2217702ee6038814553309e2d92e2cd4299a8aff345627e5',
}
# Exact 2026-10-22 SDK integration fix: owned strict release debt is not Fault.
# Preserve the previous frozen variants; the same atomic measurement anchors apply.
INTEGRATION_ATOMIC_SOURCES = {
    'src/massage_jaka/src/force/jaka_native_force_controller.cpp':
        'b9b4d3f9060c7c8ed9fb42a2b01b9447c0f32811d73cd398ef36b43be803f7c3',
}
# Exact I7 UNKNOWN COMPLETE reconciliation source. Keep every prior frozen SHA.
COMPLETION_RECONCILIATION_ATOMIC_SOURCES = {
    'src/massage_jaka/src/force/jaka_native_force_controller.cpp':
        '289498b1923c4c2e150be41938d1b44e34e1b1039689d5e0d79834fe85c49344',
}
METHODS = {
    'report_operation': 'Report', 'last_operation_evidence': 'Evidence', 'call': 'Call',
    'call_mode': 'CallMode', 'configure': 'Configure', 'start': 'Start',
    'commission': 'Commission', 'start_operation': 'StartOperation', 'stop': 'Stop',
    'feedback': 'FeedbackSnapshot', 'wait_for_feedback': 'WaitFeedback',
    'adopt_mode_locked': 'AdoptMode', 'refresh_mode': 'RefreshMode',
    'release_command': 'ReleaseCommand', 'begin_release': 'BeginRelease',
    'complete_release': 'CompleteRelease', 'reset': 'Reset',
    'reset_with_result': 'ResetResult', 'status': 'Status', 'session_id': 'Session',
}


def sha(data):
    return hashlib.sha256(data).hexdigest()


def transform(relative, original):
    text = original.decode('utf-8')
    atomic = sha(original) in (ATOMIC_SOURCES.get(relative), INTEGRATION_ATOMIC_SOURCES.get(relative),
                                COMPLETION_RECONCILIATION_ATOMIC_SOURCES.get(relative))
    edits = []

    def edit(old, new, name):
        nonlocal text
        if text.count(old) != 1:
            raise ValueError(f'{relative}: {name}: anchor count={text.count(old)}, wanted1')
        edits.append({'name': name, 'before': old, 'after': new})
        text = text.replace(old, new, 1)

    first = text.splitlines(keepends=True)[0]
    edit(first, first + '#include "production_hooks.hpp"\n', 'private hook include')
    if relative.endswith('jaka_native_force_controller.cpp'):
        old = 'config_(std::move(config))\n{\n'
        edit(old, old + '''  const auto a2_owner=a2_callback::construction(a2_owned::Role::Caller);
  const auto a2_service=a2_callback::construction(a2_owned::Role::Service);
  const auto a2_feedback=a2_callback::construction(a2_owned::Role::Feedback);
  a2_callback::bind_object(this,a2_owner);
  a2_callback::Scope a2_scope(a2_owner,a2_callback::Site::Construct);
''', 'constructor explicit owner before worker creation')
        for field, role in [('service', 'Service'), ('feedback', 'Feedback')]:
            old = f'  {field}_callbacks_=std::make_unique<ExecutionCallbackExecutor>(node);'
            edit(old, '  {a2_callback::ConstructionRole a2_role(a2_owned::Role::' + role + ');\n' +
                 old + '\n  }', field + ' construction role')
        old = '[this](geometry_msgs::msg::TwistStamped::SharedPtr m,const rclcpp::MessageInfo &info) {'
        edit(old, old.replace('[this]', '[this,a2_owner=a2_feedback]') +
             '\n      a2_callback::Scope a2_scope(a2_owner,a2_callback::Site::Tcp);', 'TCP callback full body')
        old = '[this](sensor_msgs::msg::JointState::ConstSharedPtr message,const rclcpp::MessageInfo &info) {'
        edit(old, old.replace('[this]', '[this,a2_owner=a2_feedback]') +
             '\n      a2_callback::Scope a2_scope(a2_owner,a2_callback::Site::Joint);', 'joint callback full body')
        old = '[this]{refresh_mode();}'
        edit(old, '[this,a2_owner=a2_service]{a2_callback::Scope a2_scope(a2_owner,a2_callback::Site::Timer);refresh_mode();}',
             'original20ms timer callback')
        old = '[this, issued=now, generation=pending_generation_, session=pending_session_]('
        if atomic:
            old = '[this, issued=now, generation, session]('
        new = ('[this, a2_owner=a2_callback::with_role(a2_callback::object_context(this),a2_owned::Role::Service), '
               'issued=now, generation, session](' if atomic else
               '[this, a2_owner=a2_callback::with_role(a2_callback::object_context(this),a2_owned::Role::Service), issued=now, generation=pending_generation_, session=pending_session_](')
        edit(old, new, 'STATE response captures explicit owner')
        old = 'rclcpp::Client<Service>::SharedFuture response) {\n'
        edit(old, old + '      a2_callback::Scope a2_scope(a2_owner,a2_callback::Site::StateResponse);\n',
             'STATE full callback before generation/timeout checks')
        methods = METHODS
        if atomic:
            # These are real result-freeze/cached-snapshot bodies, not synthetic
            # last-result getters. All other baseline hooks keep their sites.
            methods = {method: site for method, site in METHODS.items()
                       if method not in ('report_operation', 'last_operation_evidence')}
            methods['freeze_operation_locked'] = 'Report'
            methods['snapshot_from_cached_mode_locked'] = 'Evidence'
        for method, site in methods.items():
            pattern = r'JakaNativeForceController::' + re.escape(method) + r'\([^)]*\)(?: const)?\s*\{'
            matches = list(re.finditer(pattern, text))
            if len(matches) != 1:
                raise ValueError(f'{method}: definition anchors={len(matches)}, wanted1')
            old = matches[0].group()
            edit(old, old + '\n  a2_callback::Scope a2_scope(a2_callback::object_context(this),a2_callback::Site::' + site + ');\n',
                 'full method ' + method)
        old = 'JakaNativeForceController::~JakaNativeForceController()\n{\n'
        edit(old, old + '  a2_callback::Scope a2_scope(a2_callback::object_context(this),a2_callback::Site::Destroy);\n',
             'destructor preserves original explicit two-worker join')
    elif relative.endswith('execution_callback_executor.hpp'):
        old = '    try {\n      worker_ = std::thread([this]() {\n'
        edit(old, '    const auto a2_owner=a2_callback::construction();\n' +
             '    try {\n      worker_ = std::thread([this,a2_owner]() {\n' +
             '          a2_callback::WorkerRegistration a2_worker(a2_owner);\n',
             'worker captures token before startup; registration not spin Region')
    elif relative.endswith('wrench_subscriber.cpp'):
        old = '[this](geometry_msgs::msg::WrenchStamped::SharedPtr message,const rclcpp::MessageInfo &info)\n        {\n'
        edit(old, old.replace('[this]', '[this,a2_owner=a2_callback::construction(a2_owned::Role::Feedback)]') +
             '            a2_callback::Scope a2_scope(a2_owner,a2_callback::Site::Wrench);\n',
             'wrench full callback before source rejection')
    elif relative.endswith('jaka_compliance_controller.cpp'):
        old = '      tf_listener_(tf_buffer_)\n{\n'
        edit(old, old + '    const auto a2_owner=a2_callback::construction(a2_owned::Role::Caller);\n'
             '    const auto a2_feedback=a2_callback::construction(a2_owned::Role::Feedback);\n'
             '    a2_callback::bind_object(this,a2_owner);\n'
             '    a2_callback::Scope a2_scope(a2_owner,a2_callback::Site::LegacyConstruct);\n',
             'legacy explicit object owner before subscriptions')
        for message, site in [('sensor_msgs::msg::JointState', 'LegacyJoint'),
                              ('massage_msgs::msg::RobotMsg', 'LegacyRobot')]:
            old = f'[this](const {message}::SharedPtr message)\n        {{\n'
            edit(old, old.replace('[this]', '[this,a2_owner=a2_feedback]') +
                 f'            a2_callback::Scope a2_scope(a2_owner,a2_callback::Site::{site});\n',
                 'legacy full callback ' + site)
        old = '    monitor_thread_ = std::thread(&JakaComplianceController::monitor_loop, this);'
        edit(old, '    const auto a2_monitor=a2_callback::with_role(\n'
             '        a2_callback::object_context(this),a2_owned::Role::Monitor);\n'
             '    monitor_thread_ = std::thread([this,a2_monitor] {\n'
             '        a2_callback::WorkerRegistration a2_worker(a2_monitor);\n'
             '        monitor_loop();\n    });',
             'real monitor captures object owner before original thread startup')
        old = '    while (rclcpp::ok() && !stop_requested_.load())\n    {\n'
        edit(old, old + '        a2_callback::Scope a2_iteration(a2_callback::object_context(this),\n'
             '            a2_callback::Site::LegacyMonitorIteration);\n', 'original complete monitor iteration')
        old = '        for (std::size_t axis = 0; axis < current.wrench.size(); ++axis)\n'
        edit(old, '        a2_callback::Scope a2_guard_passed(a2_callback::object_context(this),\n'
             '            a2_callback::Site::LegacyMonitorGuardPassed);\n' + old,
             'monitor passed real feedback robot TF and guard branches')
        methods = {
            'capabilities':'LegacyCapabilities', 'start':'LegacyStart', 'configure':'LegacyConfigure',
            'stop':'LegacyStop', 'update_reference':'LegacyUpdate',
            'update_reference_with_result':'LegacyUpdateResult', 'feedback':'LegacyFeedback',
            'current_tool_translation':'LegacyTranslation', 'capture_initial_state':'LegacyCapture',
            'reset':'LegacyReset', 'reset_with_result':'LegacyResetResult', 'status':'LegacyStatus',
            'robot_ready':'LegacyRobotReady', 'set_force_control_frame':'LegacyFrame',
            'verify_configuration':'LegacyVerify', 'set_soft_limits':'LegacySoftLimits',
            'configure_axes':'LegacyAxes', 'set_enabled':'LegacyEnable',
            'monitor_loop':'LegacyMonitorLoop', 'set_result':'LegacyResult',
        }
        if atomic:
            del methods['set_result']
            methods['freeze_result'] = 'LegacyResult'
        for method, site in methods.items():
            pattern = r'JakaComplianceController::' + re.escape(method) + r'\([^)]*\)(?: const)?\s*\{'
            matches = list(re.finditer(pattern, text))
            if len(matches) != 1:
                raise ValueError(f'legacy {method}: definition anchors={len(matches)}, wanted1')
            old = matches[0].group()
            edit(old, old + '\n    a2_callback::Scope a2_scope(a2_callback::object_context(this),a2_callback::Site::' + site + ');\n',
                 'legacy full method ' + method)
        old = 'JakaComplianceController::~JakaComplianceController()\n{\n'
        edit(old, old + '    a2_callback::Scope a2_scope(a2_callback::object_context(this),a2_callback::Site::LegacyDestroy);\n',
             'legacy destructor retains original join and bounded disable fallback')
    elif relative.endswith('jaka_tool_drive_client.cpp'):
        old = '    : node_(std::move(node)), config_(std::move(config))\n{\n'
        edit(old, old + '    const auto a2_owner=a2_callback::construction(a2_owned::Role::Caller);\n'
             '    a2_callback::bind_object(this,a2_owner);\n'
             '    a2_callback::Scope a2_scope(a2_owner,a2_callback::Site::ToolConstruct);\n',
             'tool explicit caller object owner')
        methods = [('set_axis','ToolSetAxis'),('configure','ToolConfigure'),('start','ToolStart'),
                   ('stop','ToolStop'),('state','ToolState'),('verify','ToolVerify')]
        if atomic:
            # Public wrappers delegate once; instrument the actual unchanged
            # stop/readback bodies, including START's existing cleanup path.
            methods = [(('stop_with_snapshot' if method == 'stop' else
                         'read_state' if method == 'state' else method), site)
                       for method, site in methods]
        for method, site in methods:
            pattern = r'JakaToolDriveClient::' + method + r'\([^)]*\)(?: const)?\s*\{'
            matches = list(re.finditer(pattern, text))
            if len(matches) != 1:
                raise ValueError(f'tool {method}: definition anchors={len(matches)}, wanted1')
            old = matches[0].group()
            edit(old, old + '\n    a2_callback::Scope a2_scope(a2_callback::object_context(this),a2_callback::Site::' + site + ');\n',
                 'tool full method ' + method)
    reverse = text
    for change in reversed(edits):
        if reverse.count(change['after']) != 1:
            raise ValueError('ambiguous reverse ' + change['name'])
        reverse = reverse.replace(change['after'], change['before'], 1)
    if reverse.encode('utf-8') != original:
        raise ValueError('reverse differs from full original bytes')
    return text.encode('utf-8'), edits


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--root', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    root = args.root.resolve(strict=True)
    output = args.output.absolute()
    if output.exists() or output.is_symlink():
        raise ValueError('fresh output directory required; never overwrite')
    # Prepare/check every input and reverse in memory before writing anything.
    prepared = []
    for relative, expected in SOURCES.items():
        source = root / relative
        if source.resolve(strict=True) != source or not source.is_file():
            raise ValueError('noncanonical source')
        original = source.read_bytes()
        if sha(original) not in (expected, ATOMIC_SOURCES.get(relative), INTEGRATION_ATOMIC_SOURCES.get(relative),
                                 COMPLETION_RECONCILIATION_ATOMIC_SOURCES.get(relative)):
            raise ValueError('frozen source SHA mismatch: ' + relative)
        changed, edits = transform(relative, original)
        prepared.append((relative, source, original, changed, edits))
    output.mkdir(parents=False, exist_ok=False)
    records = []
    for relative, source, original, changed, edits in prepared:
        name = ('include/massage_motion/execution_callback_executor.hpp' if relative.endswith('.hpp')
                else 'src/' + source.name)
        target = output / name
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(changed)
        before = output / 'before' / relative
        before.parent.mkdir(parents=True, exist_ok=True)
        before.write_bytes(original)
        old, new = original.decode().splitlines(keepends=True), changed.decode().splitlines(keepends=True)
        stem = source.name
        ndiff = list(difflib.ndiff(old, new))
        if ''.join(difflib.restore(ndiff, 1)).encode() != original or ''.join(difflib.restore(ndiff, 2)).encode() != changed:
            raise ValueError('full ndiff restoration failed')
        (output / (stem + '.ndiff')).write_text(''.join(ndiff))
        (output / (stem + '.patch')).write_text(''.join(difflib.unified_diff(old,new,fromfile=relative,tofile=name)))
        records.append({'source':str(source),'source_sha256':sha(original),'output':str(target),
                        'output_sha256':sha(changed),'edits':edits,'reverse_full_bytes_equal':True})
    (output / 'source-overlay.json').write_text(json.dumps({'test_only':True,'root':str(root),
        'generator_sha256':sha(Path(__file__).read_bytes()),'files':records},indent=2)+'\n')
    (output / 'generated.stamp').write_text('reversible-source-preparation-only\n')


if __name__ == '__main__':
    main()
