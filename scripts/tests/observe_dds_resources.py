#!/usr/bin/env python3
"""Read-only process/session evidence; never creates ROS endpoints or sends commands."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import time

ROOT = Path(__file__).resolve().parents[2]


def process_sample(pid):
    proc = Path('/proc') / str(pid)
    stat = (proc / 'stat').read_text().rsplit(')', 1)[1].split()
    env = dict(part.split(b'=', 1) for part in
               (proc / 'environ').read_bytes().split(b'\0') if b'=' in part)
    return dict(pid=pid, start_ticks=stat[19], state=stat[0],
                rss_bytes=int(stat[21]) * os.sysconf('SC_PAGE_SIZE'),
                cpu_ticks=int(stat[11]) + int(stat[12]), threads=int(stat[17]),
                file_descriptors=len(list((proc / 'fd').iterdir())),
                command=(proc / 'cmdline').read_bytes().replace(b'\0', b' ').decode(errors='replace'),
                domain=env.get(b'ROS_DOMAIN_ID', b'unset').decode(),
                rmw=env.get(b'RMW_IMPLEMENTATION', b'unset').decode())


def session_summary(text):
    commands = [dict(re.findall(r'(\w+)=([^\s]+)', line))
                for line in text.splitlines() if line.startswith('session command_exit=')]
    return dict(commands=len(commands),
                actual_goals=len(re.findall(r'CLIENT TIMING:.* event=goal_send ', text)),
                unknown_commands=sum(row.get('state_unknown') == 'true' for row in commands),
                exit_codes={code: sum(row.get('command_exit') == code for row in commands)
                            for code in sorted({row.get('command_exit') for row in commands})},
                probe_timeouts=len(re.findall(r'probe_reply_timeout', text)),
                request_timeouts=len(re.findall(r'manual_task_client:.*timed out', text)),
                last_diagnostics=commands[-1] if commands else None)


class ResourceObservation:
    def __init__(self, output, interval=2):
        self.output = Path(output)
        self.interval = interval
        self.started = time.monotonic()
        self.last = 0
        self.identities = {}
        self.rows = {}
        self.output.mkdir(parents=True, exist_ok=True)

    def register(self, pids):
        for pid in pids:
            try:
                sample = process_sample(pid)
            except (FileNotFoundError, ProcessLookupError):
                continue
            key = (pid, sample['start_ticks'])
            if key not in self.rows:
                previous = self.identities.get(pid)
                if previous is not None and previous != sample['start_ticks']:
                    self.rows[(pid, previous)]['ended'] = True
                self.identities[pid] = sample['start_ticks']
                self.rows[key] = dict(first=sample, last=sample, max_rss_bytes=sample['rss_bytes'],
                                      max_file_descriptors=sample['file_descriptors'],
                                      max_threads=sample['threads'], samples=0, ended=False)
                library_paths = {line.split()[-1] for line in
                                 Path(f'/proc/{pid}/maps').read_text().splitlines()
                                 if any(token in line for token in ('/librmw_', '/libddsc.', '/libfastrtps.'))
                                 and line.split()[-1].startswith('/')}
                self.rows[key]['middleware_libraries'] = {
                    path: hashlib.sha256(Path(path).read_bytes()).hexdigest()
                    for path in sorted(library_paths)}

    def sample(self, force=False):
        now = time.monotonic()
        if not force and now - self.last < self.interval:
            return
        self.last = now
        observed = []
        for pid, ticks in list(self.identities.items()):
            row = self.rows[(pid, ticks)]
            try:
                current = process_sample(pid)
            except (FileNotFoundError, ProcessLookupError):
                current = None
            if current is None or current['start_ticks'] != ticks:
                row['ended'] = True
                del self.identities[pid]
                observed.append(dict(pid=pid, start_ticks=ticks, ended=True))
                continue
            row['last'] = current
            row['samples'] += 1
            for key in ('rss_bytes', 'file_descriptors', 'threads'):
                row['max_' + key] = max(row['max_' + key], current[key])
            observed.append(current)
        with (self.output / 'resources.jsonl').open('a') as stream:
            stream.write(json.dumps(dict(elapsed_s=now-self.started, processes=observed)) + '\n')

    def finish(self, logs=()):
        self.sample(force=True)
        log_data = {}
        for path in logs:
            path = Path(path)
            raw = path.read_bytes()
            log_data[str(path)] = dict(bytes=len(raw), sha256=hashlib.sha256(raw).hexdigest(),
                                      **session_summary(raw.decode(errors='replace')))
        summary = dict(seconds=time.monotonic()-self.started, interval_s=self.interval,
                       processes=list(self.rows.values()), sessions=log_data,
                       note='Finite observation; no leak-free or long-term stability claim')
        (self.output / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
        return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pid', type=int, action='append', required=True)
    parser.add_argument('--session-log', action='append', default=[])
    parser.add_argument('--output', required=True)
    parser.add_argument('--fingerprint', action='append', default=[],
                        help='read-only build/config files to hash into the evidence')
    parser.add_argument('--seconds', type=float, default=120)
    parser.add_argument('--interval', type=float, default=2)
    args = parser.parse_args()
    output = Path(args.output).resolve()
    if not output.is_relative_to(ROOT / '.agents'):
        parser.error('output must be under .agents')
    if not 0 < args.seconds <= 86400 or not .2 <= args.interval <= 60:
        parser.error('seconds must be 0..86400, interval 0.2..60')
    if output.exists():
        parser.error('output must be a new directory')
    observer = ResourceObservation(output, args.interval)
    fingerprints = {str(Path(path).resolve()): hashlib.sha256(Path(path).read_bytes()).hexdigest()
                    for path in args.fingerprint}
    (output / 'fingerprints.json').write_text(json.dumps(fingerprints, indent=2) + '\n')
    observer.register(args.pid)
    if len(observer.identities) != len(set(args.pid)):
        parser.error('every requested process must exist and be readable')
    try:
        deadline = time.monotonic() + args.seconds
        while time.monotonic() < deadline and observer.identities:
            observer.sample()
            time.sleep(min(args.interval, max(0, deadline-time.monotonic())))
    finally:
        result = observer.finish(args.session_log)
        print(json.dumps(dict(seconds=result['seconds'], processes=len(result['processes']))))


if __name__ == '__main__':
    main()
