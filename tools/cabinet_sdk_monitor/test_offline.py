#!/usr/bin/env python3
"""Runs only libfake/probe; never executes the vendor SDK or executor."""
import hashlib
import json
import os
from pathlib import Path
import signal
import statistics
import subprocess
import time
import analyze

BASE = Path(__file__).resolve().parent
BUILD = Path(os.environ.get('JAKA_MONITOR_BUILD', str(BASE / 'build/v2')))
RUN = BUILD / ('offline-' + time.strftime('%Y%m%d-%H%M%S'))
RUN.mkdir()
ENV = dict(os.environ)
ENV.pop('LD_PRELOAD', None)
ENV.pop('JAKA_MONITOR_SHM', None)


def case(name, changes=None, capacity=2048, hang=False, leave=False):
    path = RUN / (name + '.shm')
    capture = RUN / (name + '.bin')
    collector = subprocess.Popen([str(BUILD / 'collector'), str(path), str(capture), str(capacity)], env=ENV)
    for _ in range(200):
        if path.exists() and path.stat().st_size == 64 + capacity * 256:
            break
        time.sleep(.005)
    time.sleep(.02)
    env = dict(ENV, LD_PRELOAD=str(BUILD / 'libjaka_monitor.so'), JAKA_MONITOR_SHM=str(path))
    env.update(changes or {})
    if leave:
        collector.terminate()
        assert collector.wait() == 0
    start = time.monotonic_ns()
    process = subprocess.Popen([str(BUILD / 'probe')], env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    if hang:
        time.sleep(.25)
        process.kill()
    stdout, stderr = process.communicate(timeout=15)
    (RUN / (name + ".stderr")).write_bytes(stderr)
    assert process.returncode == (-9 if hang else 0), (name, process.returncode, stderr)
    if not leave:
        time.sleep(.04)
        collector.terminate()
        assert collector.wait() == 0
    else:
        # Recovery of immutable committed slots after collector absence.
        raw = path.read_bytes()
        capture.write_bytes(raw[:64] + b''.join(raw[i:i+256] for i in range(64, len(raw), 256) if any(raw[i:i+8])))
    report = analyze.analyze(str(capture), str(RUN / name))
    return report, stdout, time.monotonic_ns() - start


results = {}
r, _, _ = case('all', {'LD_DEBUG': 'bindings'})
assert r['events'] == 28 and r['complete']
assert all(v['N'] == 1 for v in r['api_duration'].values())
_, events, _, _ = analyze.load(str(RUN / 'all.bin'))
servo = [e for e in events if e['api'] == 13]
assert servo[0]['d'] == [1, 2, 3, 4, 5, 6] and servo[0]['i'][9] == 7
assert r['inferred_13_call_span']['N'] == 1
binding = (RUN / 'all.stderr').read_text()
for symbol in __import__('re').findall(r'"([^"]+)"', (BASE / 'symbols.inc').read_text()):
    assert any('to ' in line and 'libjaka_monitor.so' in line and 'probe' in line and symbol in line for line in binding.splitlines())
    assert any('libjaka_monitor.so' in line and 'libfake.so' in line and symbol in line for line in binding.splitlines())
assert [e for e in events if e['api'] == 0 and e['kind'] == 2][0]['i'][:3] == [-17, 1, 0]
results['all_14'] = 'pass (including raw outputs, errno and input oracle)'
corrupt = RUN / 'truncated.bin'
corrupt.write_bytes((RUN / 'all.bin').read_bytes()[:-1])
assert not analyze.analyze(str(corrupt), str(RUN / 'truncated'))['complete']
results['truncated_capture_detected'] = 'pass'
r, _, _ = case('recursive', {'FAKE_RECURSE': '1'})
assert r['events'] == 28 and r['complete']
results['recursion_bypass'] = 'pass; nested SDK-internal getter intentionally not recorded'
for api in range(14):
    r, _, _ = case('failure-' + str(api), {'FAKE_FAIL': str(api)})
    assert len(r['failures']) == 1 and r['failures'][0]['ret'] == -77
    assert r['failures'][0]['valid'] == 0
    r, _, _ = case('short-' + str(api), {'FAKE_FAIL': str(api), 'SHORT': '1'})
    assert r['events'] == 2 * (api + 1)
    r, _, _ = case('throw-' + str(api), {'FAKE_THROW': str(api)})
    assert len(r['exceptions']) == 1 and r['exceptions'][0]['valid'] == 0
results['each_failure_short_exception'] = '42 scenarios pass'
r, _, _ = case('threads', {'THREADS': '1'})
assert r['events'] == 800 and r['complete']
_, events, _, _ = analyze.load(str(RUN / 'threads.bin'))
assert len(set(e['tid'] for e in events)) == 2
r, _, _ = case('shared_threads', {'THREADS': '1', 'THREAD_SHARED': '1'})
_, shared_events, _, _ = analyze.load(str(RUN / 'shared_threads.bin'))
assert r['events'] == 800 and r['complete'] and len(set(e['object'] for e in shared_events)) == 1
results['multithread_interleave'] = 'pass; separate and shared fake objects'
r, _, _ = case('hung', {'FAKE_HANG': '7'}, hang=True)
assert len(r['unfinished_calls']) == 1 and r['unfinished_calls'][0]['api'] == 7
results['not_returned'] = 'pass'
r, _, _ = case('full', capacity=4)
assert r['dropped'] == 24 and r['events'] == 4 and not r['complete']
r, _, _ = case('collector_exit', leave=True)
assert r['events'] == 28
results['full_and_collector_absent_exit'] = 'pass (mapping remains for recovery)'
r, _, _ = case('slow_success', {'FAKE_DELAY': '160000'})
assert all(v['gt_150ms'] == 1 for v in r['api_duration'].values())
r, _, _ = case('combo', {'FAKE_COMBO': '1'})
assert r['inferred_13_call_span']['ge_8ms'] == 0 or r['inferred_13_call_span']['N'] == 1
_, events, _, _ = analyze.load(str(RUN / 'combo.bin'))
combined = max(e['end_ns'] for e in events) - min(e['start_ns'] for e in events)
assert combined > 8000000
assert r['inferred_read_through_next_servo_span_not_cycle']['ge_8ms'] == 1
results['6ms_read_plus_3ms_submit'] = {'observed_span_ms': combined / 1e6, 'cycle_acceptance': 'not measurable by interposition'}
r, _, _ = case('slow_failure', {'FAKE_DELAY': '160000', 'FAKE_FAIL': '0', 'SHORT': '1'})
assert r['api_duration']['get_robot_status']['gt_150ms'] == 1 and len(r['failures']) == 1
# Abrupt collector death does not damage immutable mapping; offline recovery.
path = RUN / 'crash.shm'
collector = subprocess.Popen([str(BUILD / 'collector'), str(path), str(RUN / 'crash.bin'), '100'], env=ENV)
time.sleep(.05)
collector.kill()
collector.wait()
subprocess.check_call([str(BUILD / 'probe')], env=dict(ENV, LD_PRELOAD=str(BUILD / 'libjaka_monitor.so'), JAKA_MONITOR_SHM=str(path)), stdout=subprocess.DEVNULL)
subprocess.check_call(['python3', str(BASE / 'recover.py'), str(path), str(RUN / 'crash-recovered.bin')], stdout=subprocess.DEVNULL)
assert len(analyze.load(str(RUN / 'crash-recovered.bin'))[1]) == 28
# Reusing a claimed map must refuse before main.
proc = subprocess.run([str(BUILD / 'probe')], env=dict(ENV, LD_PRELOAD=str(BUILD / 'libjaka_monitor.so'), JAKA_MONITOR_SHM=str(path)), capture_output=True)
assert proc.returncode == 125
results['crash_recovery_reuse_rejected'] = 'pass'
# Init failure before probe main; missing SDK symbols with /bin/true.
for name, executable, extra in [('missing_mapping', BUILD / 'probe', {}), ('missing_symbols', '/bin/true', {})]:
    proc = subprocess.run([str(executable)], env=dict(ENV, LD_PRELOAD=str(BUILD / 'libjaka_monitor.so')), capture_output=True)
    assert proc.returncode == 125
results['initialization_symbol_failure'] = 'pass; startup rejected exit 125'
# Independent repetitions, no real SDK. Measure probe's own timer, exclude loader/startup.
baseline = []
monitored = []
for n in range(5):
    plain = subprocess.check_output([str(BUILD / 'probe')], env=dict(ENV, LOOPS='2000'))
    baseline.append(int(plain) / 28000)
    _, output, _ = case('overhead-' + str(n), {'LOOPS': '2000'}, capacity=60000)
    monitored.append(int(output) / 28000)
results['overhead_ns_per_call'] = {'baseline': baseline, 'enabled': monitored,
    'median_delta': statistics.median(monitored) - statistics.median(baseline),
    'conditions': 'host Linux, -O2, 28000 zero-delay fake calls/run, 5 runs, collector active 10ms polling, prefaulted 15MB MAP_SHARED; no CPU isolation/RT scheduling; no cabinet inference'}
(RUN / 'results.json').write_text(json.dumps(results, indent=2))
print(RUN)
print(json.dumps(results, indent=2))
