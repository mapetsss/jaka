#!/usr/bin/env python3
"""Production compliance bridge -> real client, SDK substitute only, dynamic domain."""
import hashlib
import json
import os
from pathlib import Path
import runpy
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'scripts'))
from demo_run_record import process_inventory, process_identity


def save(path, value):
    with Path(path).open('x') as out:
        json.dump(value, out, ensure_ascii=False, indent=2)
        out.write('\n')


def main(packet):
    out = Path(packet)/'L3'
    attempt = 1
    while out.exists():
        attempt += 1
        out = Path(packet)/f'L3-attempt{attempt}'
    out.mkdir(exist_ok=False)
    before = process_inventory()
    save(out/'processes-before.json', before)
    isolate = runpy.run_path(str(ROOT/'src/massage_mujoco/massage_mujoco/test_isolation.py'))
    domain = isolate['prepare_test_domain']()
    os.environ['JAKA_TEST_DOMAIN_ID'] = str(domain)
    save(out/'isolation.json', dict(domain=domain, localhost_only=os.environ['ROS_LOCALHOST_ONLY'],
         occupied_domains_before=sorted(isolate['occupied_domains']()), source='actual proc environ plus UDP ports'))
    build = ROOT/'.native/compensation-reliability-20261016/build/jaka_driver'
    binary = build/'compliance_sdk_stub'
    linkage = subprocess.check_output(['ldd', str(binary)], text=True)
    (out/'stub-ldd.txt').write_text(linkage)
    if 'libjakaAPI' in linkage:
        raise RuntimeError('fixture must not link real SDK')
    # Both native fixture and actual client reject a missing isolation contract.
    bad_env = dict(os.environ)
    bad_env.pop('JAKA_TEST_DOMAIN_ID', None)
    denied = subprocess.run([str(binary), str(out/'denied'), 'normal', '1'], env=bad_env,
                            capture_output=True, text=True)
    save(out/'entry-rejection.json', dict(exit=denied.returncode, stderr=denied.stderr))
    assert denied.returncode == 64
    outcomes = []
    spawned = []
    for mode in ('normal', 'delayed'):
        # Re-evaluate before each fixture. This is an OS-only inventory; no discovery
        # or requests in any already-running physical domain.
        if domain in isolate['occupied_domains']():
            raise RuntimeError('test domain became occupied before fixture startup')
        journal = out/(mode+'-operations')
        fixture_log = (out/(mode+'-fixture.log')).open('x')
        fixture = subprocess.Popen([str(binary), str(journal), mode, '15'],
                                   stdout=fixture_log, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        identity = process_identity(fixture.pid)
        spawned.append(identity)
        request = dict(sensor_compensation=1, compliance_type=0,
          compliance_linear_speed_limit_mm_s=2., compliance_angular_speed_limit_rad_s=.1,
          approach_linear_speed_limit_mm_s=3., approach_angular_speed_limit_rad_s=.2)
        plan = dict(mode='isolated_sdk_stub', domain=domain, expected_node='compliance_sdk_stub',
                    fixture_pid=fixture.pid, fixture_start_ticks=identity['start_ticks'],
                    request=request, maximum_observation_seconds=3, response_timeout_seconds=3,
                    synthetic=True, source_units='N and N*m, synthetic source and derived world from same sensor')
        plan_file = out/(mode+'-plan.json')
        save(plan_file, plan)
        try:
            result = subprocess.run([sys.executable, str(ROOT/'scripts/compliance_profile_client.py'),
                                     '--plan', str(plan_file)], capture_output=True, text=True,
                                    timeout=20, env=dict(os.environ))
            (out/(mode+'-client.stdout')).write_text(result.stdout)
            (out/(mode+'-client.stderr')).write_text(result.stderr)
            summary = json.loads(result.stdout.strip().splitlines()[-1])
            summary['exit'] = result.returncode
            outcome = summary['outcome']
            expected = 'observed_configuration_confirmed_not_physical_calibration' if mode=='normal' else 'adopted_values_with_diagnostic'
            assert outcome['result'] == expected, outcome
            assert outcome['writes_sent'] == 1
            assert outcome['client_shutdown']
            assert bool(outcome['accepted']) == (mode=='normal')
            if mode == 'delayed':
                assert outcome['observer_operation_faults'][0]['controller_code'] == 983151
                assert outcome['driver_result']['diagnostics'][0]['controller_code'] == 983151
                assert outcome['driver_result']['observation_frames'][-1]['controller_code'] == 0
            events = [json.loads(s) for s in (Path(summary['record_path'])/'events.jsonl').read_text().splitlines()]
            source = [e['ros_message']['wrench'] for e in events if e.get('topic')=='/jaka_driver/wrench']
            assert source and source[0]['force']['x'] == 31 and source[0]['torque']['y'] == .04
            save(out/(mode+'-result.json'), summary)
            outcomes.append(dict(mode=mode, result=outcome['result'], record=summary['record_path'],
                                 diagnostic_count=len(outcome['diagnostic_history']['faults']),
                                 raw_force31_retained=True, torque_unit_independent=True))
        finally:
            if fixture.poll() is None and process_identity(fixture.pid)['start_ticks']==identity['start_ticks']:
                fixture.send_signal(signal.SIGINT)
            try:
                fixture.wait(timeout=5)
            except subprocess.TimeoutExpired:
                fixture.kill()
                fixture.wait(timeout=5)
            fixture_log.close()
            save(out/(mode+'-cleanup.json'), dict(pid=fixture.pid, exit=fixture.returncode,
                 still_exists=process_identity(fixture.pid), processes=process_inventory()))
        # Avoid using a recently-used DDS port range for the second fixture.
        domain = isolate['prepare_test_domain']() if mode=='normal' else domain
        os.environ['JAKA_TEST_DOMAIN_ID'] = str(domain)
    after = process_inventory()
    save(out/'processes-after.json', after)
    old = {(p['pid'], p.get('start_ticks')) for p in before}
    new = [p for p in after if (p['pid'], p.get('start_ticks')) not in old]
    save(out/'cleanup.json', dict(spawned=spawned, new_ros_processes=new,
         fixture_exit_codes='both reaped by owned parent', hardware_service_requests=0))
    assert not new, new
    save(out/'RESULT.json', dict(passed=True, runs=outcomes, hardware_calls=0,
                                prior_domains_preserved=True))
    print(json.dumps(dict(passed=True, runs=outcomes), ensure_ascii=False))


if __name__ == '__main__':
    main(sys.argv[1])
