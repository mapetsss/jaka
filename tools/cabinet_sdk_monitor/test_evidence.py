#!/usr/bin/env python3
"""Offline risk tests: fake SDK only; synthetic/v1 fixtures and guard-page outputs."""
import argparse
import json
import os
from pathlib import Path
import signal
import statistics
import struct
import subprocess
import time
import unittest

import analyze
import motion_layout

BASE = Path(__file__).resolve().parent
BUILD = Path(os.environ.get('JAKA_MONITOR_BUILD', str(BASE / 'build/v2')))
ENV = dict(os.environ)
ENV.pop('LD_PRELOAD', None)
ENV.pop('JAKA_MONITOR_SHM', None)
RUN = None
BASELINE = None


def capture(name, changes=None, capacity=128, hang=False, version=2, collector_absent=False):
    build = BUILD if version == 2 else BASELINE
    mapping, binary = RUN / (name + '.shm'), RUN / (name + '.bin')
    collector = subprocess.Popen([str(build / 'collector'), str(mapping), str(binary), str(capacity)], env=ENV)
    try:
        for _ in range(400):
            if (mapping.exists() and mapping.stat().st_size == 64 + capacity * 256 and
                    binary.exists() and mapping.read_bytes()[:8] in (b'JKMON001', b'JKMON002')):
                break
            time.sleep(.002)
        else:
            raise AssertionError('collector did not initialize')
        if collector_absent:
            collector.terminate()
            assert collector.wait(timeout=5) == 0
        env = dict(ENV, LD_PRELOAD=str(build / 'libjaka_monitor.so'), JAKA_MONITOR_SHM=str(mapping))
        env.update(changes or {})
        process = subprocess.Popen([str(BUILD / 'probe')], env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        if hang:
            time.sleep(.1)
            process.kill()
        stdout, stderr = process.communicate(timeout=15)
        assert process.returncode == (-signal.SIGKILL if hang else 0), (name, stderr)
    finally:
        if version == 1:
            time.sleep(.025)  # Frozen legacy collector lacks the v2 final drain.
        if collector.poll() is None:
            collector.terminate()
            assert collector.wait(timeout=5) == 0
    if collector_absent:
        binary = RUN / (name + '-recovered.bin')
        subprocess.check_call(['python3', str(BASE / 'recover.py'), str(mapping), str(binary)], stdout=subprocess.DEVNULL)
    return binary, stdout


def serial(tid=10, obj=20, call_base=0, start=1000000):
    events = []
    for api in range(13):
        row = dict(call=call_base + api + 1, tid=tid, object=obj, api=api, start_ns=start,
                   end_ns=0, kind=1, ret=0, valid=0)
        events.append(row)
        end = dict(row, end_ns=start + (2000000 if api == 0 else 100000), kind=2, valid=1)
        events.append(end)
        start = end['end_ns'] + 700000
    return events


def write_fixture(name, events):
    rows = []
    for n, event in enumerate(events):
        sequence = event.get('sequence', n + 1)
        rows.append(analyze.RECORD.pack(sequence, sequence, event['call'], event['tid'], event['object'],
                                       event['start_ns'], event['end_ns'], event['api'], event['kind'],
                                       event['ret'], event['valid'], *([0] * 16 + [0.] * 6 + [1])))
    count = max([e.get('sequence', n + 1) for n, e in enumerate(events)] or [0])
    header = analyze.HEADER.pack(b'JKMON001', 1, 1024, count, 0,
                                 sum(e['kind'] == 1 for e in events), 123, 1)
    path = RUN / (name + '.bin')
    path.write_bytes(header + b''.join(rows))
    return path


def report(name, events):
    return analyze.analyze(str(write_fixture(name, events)), str(RUN / name))


class EvidenceTests(unittest.TestCase):
    def test_known_sum_span_gaps_and_failure_denominators(self):
        for name, failed_kind in [('timing', None), ('failed-timing', 2), ('exception-timing', 3)]:
            events = serial()
            if failed_kind:
                events[3].update(kind=failed_kind, ret=-77 if failed_kind == 2 else 0, valid=0)
            r = report(name, events)
            self.assertTrue(r['complete'])
            batch = r['inferred_batches'][0]
            self.assertEqual((batch['remaining12_sum_ns'], batch['remaining12_span_ns'], batch['remaining12_gaps_ns']),
                             (1200000, 8900000, 7700000))
            self.assertEqual(batch['raw_indexes'][1]['entry_file_offset'], 64 + 2 * 256)
            self.assertEqual(batch['slowest_full']['api'], 0)
            self.assertEqual(batch['slowest_remaining12']['api'], 1)
            self.assertEqual(r['decomposition']['remaining12_sum_ns']['ge_8ms'], 0)
            self.assertEqual(r['decomposition']['remaining12_span_ns']['ge_8ms'], 1)
            self.assertEqual(r['decomposition']['remaining12_span_ns']['denominator'], 1)
            self.assertEqual(r['api_duration']['get_motion_status']['N'], 1)
            self.assertEqual(len(r['failures']) + len(r['exceptions']), int(failed_kind is not None))

    def test_interleaved_threads_and_partial_sequences(self):
        a, b = serial(), serial(tid=11, obj=20, call_base=100, start=1100000)
        mixed = sorted(a + b, key=lambda e: e['start_ns'] if e['kind'] == 1 else e['end_ns'])
        r = report('threads-sequences', mixed)
        self.assertTrue(r['complete'])
        self.assertEqual(r['decomposition']['eligible_complete_sequences'], 2)
        r = report('short-sequence', serial()[:6])
        self.assertEqual(r['decomposition']['eligible_complete_sequences'], 0)
        self.assertEqual(len(r['incomplete_sequence_details']), 1)
        interleaved = serial()
        interleaved[8]['object'] = interleaved[9]['object'] = 99
        r = report('object-interleave', interleaved)
        self.assertEqual(r['decomposition']['eligible_complete_sequences'], 0)
        self.assertTrue(r['incomplete_sequence_details'])

    def test_corruption_and_event_pairing(self):
        cases = {}
        e = serial(); e[3]['tid'] = 99; cases['cross-thread-return'] = e
        e = serial(); e[3]['object'] = 99; cases['cross-object-return'] = e
        e = serial(); e[3]['call'] = 99; cases['mismatched-call'] = e
        e = serial(); e[3]['end_ns'] = e[3]['start_ns'] - 1; cases['negative-duration'] = e
        e = serial(); e[2]['start_ns'] = e[3]['start_ns'] = e[1]['end_ns'] - 1; cases['negative-gap'] = e
        e = serial(); e[3]['sequence'] = 3; cases['duplicate-sequence'] = e
        e = serial(); e[2]['call'] = e[3]['call'] = 1; cases['duplicate-call'] = e
        e = serial(); e.pop(3)
        for n, row in enumerate(e):
            row['sequence'] = n + 1 if n < 3 else n + 2
        cases['missing-return-sequence'] = e
        e = serial(); e.pop(2); cases['orphan-return'] = e
        e = serial()[:-1]; cases['unfinished-last'] = e
        e = serial(); e[3].update(ret=-77, valid=1); cases['failed-output-valid'] = e
        for name, events in cases.items():
            with self.subTest(name=name):
                r = report(name, events)
                self.assertFalse(r['complete'])
                self.assertEqual(r['decomposition']['eligible_complete_sequences'], 0)
                self.assertTrue(r['pair_anomalies'] or r['corrupt_offsets'] or
                                r['unfinished_calls'] or r['orphan_returns'])

    def test_motion_bytes_and_noncanonical_BOOL(self):
        scenarios = [('normal', {})]
        for field in motion_layout.BOOL_FIELDS:
            for value in [-1, 2, 32689]:
                scenarios.append(('bool-%d-%d' % (field, value),
                                  dict(FAKE_MOTION_FIELD=str(field), FAKE_MOTION_RAW=str(value))))
        for name, extra in scenarios:
            with self.subTest(name=name):
                env = dict(MOTION_ONLY='1', FAKE_MOTION_NORMAL='1', FAKE_INPUT_ERRNO='7', **extra)
                path, _ = capture(name, env)
                r = analyze.analyze(str(path), str(RUN / name))
                self.assertTrue(r['complete'])
                h, events, _, _ = analyze.load(str(path))
                self.assertEqual(h[1], 2)
                evidence = events[1]['motion_raw']
                expected = [17, -23, 1, 0, 5, 2, 0, 0, 0, 0, 0]
                if extra:
                    field = int(extra['FAKE_MOTION_FIELD'])
                    expected[field] = int(extra['FAKE_MOTION_RAW'])
                    self.assertIn(motion_layout.NAMES[field], evidence['noncanonical_BOOL'])
                    self.assertEqual(len(r['output_contract_warnings']), 1)
                else:
                    self.assertEqual(r['output_contract_warnings'], [])
                self.assertEqual(bytes.fromhex(evidence['raw_hex']), struct.pack('<11i', *expected))
                self.assertEqual(list(evidence['fields'][n] for n in motion_layout.NAMES), expected)
                # Probe independently checks errno/return/output, with an inaccessible guard page.
        for name, extra, hang in [('failed-motion', dict(FAKE_FAIL='1'), False),
                                  ('failed-no-read', dict(FAKE_FAIL='1', FAKE_MOTION_NO_WRITE='1', GUARD_UNREADABLE='1'), False),
                                  ('throw-motion', dict(FAKE_THROW='1'), False),
                                  ('hung-motion', dict(FAKE_HANG='1'), True)]:
            path, _ = capture(name, dict(MOTION_ONLY='1', FAKE_MOTION_NORMAL='1', **extra), hang=hang)
            r = analyze.analyze(str(path), str(RUN / name))
            self.assertEqual(r['motion_evidence']['raw_available'], 0)
            _, events, _, _ = analyze.load(str(path))
            self.assertTrue(all(not e['motion_raw']['available'] for e in events))
            self.assertEqual(len(r['unfinished_calls']), int(hang))

    def test_layout_rejection_and_legacy_absence(self):
        path, _ = capture('layout-good', dict(MOTION_ONLY='1'))
        original = path.read_bytes()
        for name, offset, value in [('layout-id', 128, 1), ('layout-size', 184, 48),
                                    ('payload-version', 192, 9), ('projection', 72, 7)]:
            raw = bytearray(original)
            struct.pack_into('<q', raw, 64 + 256 + offset, value)
            bad = RUN / (name + '.bin'); bad.write_bytes(raw)
            with self.assertRaisesRegex(ValueError, 'layout|mismatch'):
                analyze.load(str(bad))
        for name, offset, value in [('header-version', 8, 7), ('header-magic', 0, 7)]:
            raw = bytearray(original); struct.pack_into('<Q', raw, offset, value)
            bad = RUN / (name + '.bin'); bad.write_bytes(raw)
            with self.assertRaises(ValueError):
                analyze.load(str(bad))
        raw = bytearray(original); struct.pack_into('<Q', raw, 64 + 256 + 248, 1)
        bad = RUN / 'mixed-record-version.bin'; bad.write_bytes(raw)
        self.assertTrue(analyze.load(str(bad))[2])
        r = report('legacy-no-bytes', serial())
        self.assertEqual(r['motion_evidence']['raw_available'], 0)
        self.assertEqual(r['motion_evidence']['legacy_no_structure_bytes'], 1)
        with self.assertRaisesRegex(ValueError, 'already exists'):
            analyze.analyze(str(RUN / 'legacy-no-bytes.bin'), str(RUN / 'legacy-no-bytes'))
        disguised = bytearray((RUN / 'legacy-no-bytes.bin').read_bytes())
        # v1 reserved bytes may resemble v2 metadata: format, never content sniffing, controls decode.
        for offset, value in [(128, motion_layout.layout_id()), (184, 44), (192, 1)]:
            struct.pack_into('<q', disguised, 64 + 3 * 256 + offset, value)
        struct.pack_into('<11i', disguised, 64 + 3 * 256 + 136, *([32689] * 11))
        legacy_path = RUN / 'legacy-disguised.bin'; legacy_path.write_bytes(disguised)
        self.assertFalse(analyze.load(str(legacy_path))[1][3]['motion_raw']['available'])
        if BASELINE:
            legacy_decoder = subprocess.run(['python3', str(BASELINE / 'analyze.py'), str(path),
                                             str(RUN / 'must-not-old-decode')], capture_output=True)
            self.assertNotEqual(legacy_decoder.returncode, 0)
            self.assertIn(b'unsupported format', legacy_decoder.stderr)

    def test_startup_format_pairing(self):
        for version, magic in [(1, b'JKMON001'), (2, b'JKMON002')]:
            if version == 2 and not BASELINE:
                continue
            mapping = RUN / ('incompatible-%d.shm' % version)
            mapping.write_bytes(analyze.HEADER.pack(magic, version, 2, 0, 0, 0, 0, 0) + bytes(512))
            mapping.chmod(0o600)
            library = (BUILD if version == 1 else BASELINE) / 'libjaka_monitor.so'
            process = subprocess.run([str(BUILD / 'probe')], capture_output=True,
                                     env=dict(ENV, LD_PRELOAD=str(library), JAKA_MONITOR_SHM=str(mapping)))
            self.assertEqual(process.returncode, 125)
            self.assertEqual(process.stdout, b'')
            self.assertEqual(analyze.HEADER.unpack(mapping.read_bytes()[:64])[3:6], (0, 0, 0))

    def test_saturation_and_absent_collector(self):
        for name, capacity, absent in [('full-motion', 2, False), ('absent-motion', 128, True)]:
            path, _ = capture(name, dict(MOTION_ONLY='1', LOOPS='10'), capacity=capacity, collector_absent=absent)
            r = analyze.analyze(str(path), str(RUN / name))
            self.assertEqual(r['dropped'], 18 if capacity == 2 else 0)
            self.assertEqual(r['complete'], not (capacity == 2))


def overhead():
    loops, repetitions = 20000, 7
    samples = dict(plain=[], v2=[], v1=[])
    for repeat in range(repetitions):
        # Alternate order to expose ordinary host drift; no hard real-time claims.
        order = ['plain', 'v1', 'v2'] if repeat % 2 == 0 else ['v2', 'v1', 'plain']
        for mode in order:
            if mode == 'v1' and not BASELINE:
                continue
            env = dict(MOTION_ONLY='1', FAKE_MOTION_NORMAL='1', LOOPS=str(loops))
            if mode == 'plain':
                output = subprocess.check_output([str(BUILD / 'probe')], env=dict(ENV, **env))
            else:
                _, output = capture('overhead-%s-%d' % (mode, repeat), env,
                                    capacity=loops * 2 + 64, version=1 if mode == 'v1' else 2)
            samples[mode].append(int(output) / loops)
    medians = {mode: statistics.median(values) for mode, values in samples.items() if values}
    result = dict(ns_per_motion_call=samples, medians_ns=medians,
                  conditions='host Linux; same new fake/probe -O2; 20000 success MotionStatus calls/run, '
                             '7 alternating runs; guard page and 44-byte independent output oracle in all modes; '
                             'collector active 10ms polling, prefaulted ~10MB append-only mapping; '
                             'probe timer excludes loader/init, includes fixture setup; no CPU pinning/RT/mlock; '
                             'elapsed wall time includes scheduling; v1 binary is frozen pre-change monitor/collector; '
                             'host noise prevents claiming a stable small increment or cabinet timing')
    result['v2_minus_plain_median_ns'] = medians['v2'] - medians['plain']
    if 'v1' in medians:
        result['v2_minus_v1_median_ns'] = medians['v2'] - medians['v1']
        result['paired_v2_minus_v1_ns'] = [v2 - v1 for v1, v2 in zip(samples['v1'], samples['v2'])]
    (RUN / 'overhead.json').write_text(json.dumps(result, indent=2))
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline-build', type=Path, help='frozen v1 monitor/collector/analyze directory, optional')
    args = parser.parse_args()
    BASELINE = args.baseline_build.resolve() if args.baseline_build else None
    RUN = BUILD / ('evidence-' + time.strftime('%Y%m%d-%H%M%S'))
    RUN.mkdir()
    result = unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(EvidenceTests))
    summary = dict(tests=result.testsRun, failures=len(result.failures), errors=len(result.errors),
                   fake_sdk_only=True, run_dir=str(RUN))
    if result.wasSuccessful():
        summary['overhead'] = overhead()
    (RUN / 'results.json').write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary, indent=2))
    raise SystemExit(0 if result.wasSuccessful() else 1)
