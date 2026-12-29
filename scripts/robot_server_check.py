#!/usr/bin/env python3
"""Start offline containers and verify live hardware data before SERVER READY.

Only Python's standard library is needed on the Pi host. ROS/OpenCV/ZeroMQ
probes execute in the existing images; no image rebuild or runtime download.
"""

import argparse
from collections import deque
import json
import math
from pathlib import Path
import queue
import subprocess
import sys
import threading
import time


SERVICES = ('micro_ros_agent', 'robot_base', 'robot_camera')
NAMES = dict(zip(SERVICES, ('robot_micro_ros_agent', 'robot_base', 'robot_camera')))
PREFIX = 'ROBOT_CHECK '


class Reporter:
    def __init__(self, stream=None):
        self.stream = sys.stdout if stream is None else stream
        self.previous = {}

    def line(self, status, detail):
        colors = {'OK': '32', 'SERVER READY': '32', 'FAIL': '31', 'WAIT': '33'}
        text = f'[{status}] {detail}'
        if self.stream.isatty():
            text = f'\033[{colors[status]}m{text}\033[0m'
        print(text, file=self.stream, flush=True)

    def show(self, service, label, ready, detail):
        key = service, label
        value = ready, detail
        if self.previous.get(key) != value:
            self.line('OK' if ready else 'WAIT', f'{NAMES[service]} | {label}: {detail}')
            self.previous[key] = value


def docker_run(arguments, timeout=15):
    return subprocess.run(arguments, capture_output=True, text=True, timeout=timeout, check=True)


def container_states(compose):
    ids = docker_run([*compose, 'ps', '--all', '--quiet', *SERVICES]).stdout.split()
    if not ids:
        raise ValueError('Docker khong tim thay container robot nao')
    entries = json.loads(docker_run(['docker', 'inspect', *ids]).stdout)
    states = {entry['Config']['Labels']['com.docker.compose.service']: entry
              for entry in entries}
    for service in SERVICES:
        if service not in states:
            raise ValueError(f'{NAMES[service]}: container khong ton tai')
    return states


def check_states(states, baseline):
    failures = {}
    for service, entry in states.items():
        state = entry['State']
        if (state['Status'] != 'running' or state.get('Paused') or
                state.get('OOMKilled') or entry['RestartCount'] != baseline[service] or
                state.get('Health', {}).get('Status') == 'unhealthy'):
            failures[service] = (
                f"status={state['Status']}, exit={state.get('ExitCode')}, "
                f"OOMKilled={state.get('OOMKilled', False)}, "
                f"restarts={entry['RestartCount']} (ban dau {baseline[service]}); "
                f"{state.get('Error') or 'xem log ben duoi'}")
    return failures


class Probe:
    def __init__(self, compose, service, mode, duration, events):
        source = Path(__file__).with_name('robot_server_probe.py').read_text(encoding='utf-8')
        command = [*compose, 'exec', '-T', service, 'bash', '-c',
                   'source /opt/ros/humble/setup.bash && '
                   'source /robot_ws/install/setup.bash && exec python3 -u -c "$@"',
                   'robot-readiness', source, mode, str(duration)]
        self.process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                        stderr=subprocess.STDOUT, text=True, bufsize=1)
        self.logs = deque(maxlen=12)
        self.thread = threading.Thread(target=self.read, args=(events, service), daemon=True)
        self.thread.start()

    def read(self, events, service):
        for line in self.process.stdout:
            if line.startswith(PREFIX):
                try:
                    events.put((time.monotonic(), json.loads(line[len(PREFIX):])))
                except ValueError:
                    self.logs.append(line.rstrip())
            else:
                self.logs.append(line.rstrip())
        events.put((time.monotonic(), {'probe_exit': service}))

    def close(self):
        # EOF is consumed by the remote probe, so docker exec leaves no background probe.
        try:
            self.process.stdin.close()
            self.process.wait(timeout=4)
        except (BrokenPipeError, subprocess.TimeoutExpired):
            self.process.terminate()
            try:
                self.process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=2)
        self.thread.join(timeout=1)
        self.process.stdout.close()


def diagnose(compose, services, reporter):
    for service in services:
        reporter.line('FAIL', f'{NAMES[service]} | log gan nhat:')
        try:
            result = docker_run([*compose, 'logs', '--no-color', '--tail', '25', service])
            text = (result.stdout + result.stderr).strip()
            print(text or '(container chua ghi log)', file=reporter.stream, flush=True)
        except (subprocess.SubprocessError, OSError) as error:
            reporter.line('FAIL', f'Khong doc duoc log {NAMES[service]}: {error}')


def start_and_check(compose, timeout, reporter):
    probes, failed = [], set()
    try:
        try:
            subprocess.run([*compose, 'up', '-d', '--no-build', '--pull', 'never'],
                           check=True, timeout=120)
        except subprocess.SubprocessError:
            failed.update(SERVICES)
            raise ValueError('Docker khong bat duoc day du 3 container')
        states = container_states(compose)
        baseline = {service: entry['RestartCount'] for service, entry in states.items()}
        errors = check_states(states, baseline)
        if errors:
            failed.update(errors)
            raise ValueError('; '.join(f'{NAMES[s]}: {e}' for s, e in errors.items()))
        for service in SERVICES:
            reporter.line('WAIT', f'{NAMES[service]}: container running; dang kiem tra du lieu that...')
        events = queue.Queue()
        deadline = time.monotonic() + timeout
        snapshots, seen, stable_since = {}, {}, None
        for service, mode in (('robot_base', 'base'), ('robot_camera', 'camera')):
            probes.append(Probe(compose, service, mode, timeout + 5, events))
        last_inspect = 0.0
        while time.monotonic() < deadline:
            try:
                timestamp, payload = events.get(timeout=0.1)
                if 'probe_exit' in payload:
                    service = payload['probe_exit']
                    failed.update(('micro_ros_agent', 'robot_base') if service == 'robot_base'
                                  else ('robot_camera',))
                    raise ValueError(f'{NAMES[service]}: tien trinh kiem tra dung; xem log probe ben duoi')
                for service, checks in payload.items():
                    if service not in SERVICES or not checks:
                        raise ValueError('Probe tra ket qua khong hop le')
                    snapshots[service], seen[service] = checks, timestamp
                    for label, (ready, detail) in checks.items():
                        reporter.show(service, label, ready, detail)
            except queue.Empty:
                pass
            now = time.monotonic()
            if now - last_inspect >= 0.5:
                current = container_states(compose)
                errors = check_states(current, baseline)
                for service in SERVICES:
                    if current[service]['Id'] != states[service]['Id']:
                        errors[service] = 'container bi thay the trong khi kiem tra; chay lai start'
                last_inspect = time.monotonic()
                if errors:
                    failed.update(errors)
                    raise ValueError('; '.join(f'{NAMES[s]}: {e}' for s, e in errors.items()))
            now = time.monotonic()
            if now >= deadline:
                break
            for service, probe in zip(('robot_base', 'robot_camera'), probes):
                if probe.process.poll() is not None:
                    failed.update(('micro_ros_agent', 'robot_base') if service == 'robot_base'
                                  else ('robot_camera',))
                    raise ValueError(f'{NAMES[service]}: probe da dung; xem log probe ben duoi')
            healthy = all(service in snapshots and now - seen[service] <= 0.75 and
                          all(value[0] for value in snapshots[service].values())
                          for service in SERVICES)
            if healthy:
                if stable_since is None:
                    stable_since = now
                    reporter.line('WAIT', 'Tat ca du lieu OK; xac nhan on dinh lien tuc 2 giay...')
                if now - stable_since >= 2.0:
                    for service in SERVICES:
                        reporter.line('OK', f'{NAMES[service]}: san sang')
                    reporter.line('SERVER READY', 'Robot host san sang; cho laptop ket noi va gui lenh.')
                    return 0
            else:
                if stable_since is not None:
                    reporter.line('WAIT', 'Mat trang thai san sang; dang kiem tra lai du lieu...')
                stable_since = None
        for service in SERVICES:
            checks = snapshots.get(service, {})
            if not checks or time.monotonic() - seen.get(service, 0) > 0.75:
                failed.add(service)
                reporter.line('FAIL', f'{NAMES[service]}: khong co ket qua kiem tra moi')
            for label, (ready, detail) in checks.items():
                if not ready:
                    failed.add(service)
                    reporter.line('FAIL', f'{NAMES[service]} | {label}: {detail}')
        if not failed:
            failed.update(SERVICES)
        raise ValueError(f'Het {timeout:g}s cho du lieu on dinh; SERVER READY chua dat')
    except KeyboardInterrupt:
        reporter.line('FAIL', 'Da huy kiem tra. Container van chay; chua xac nhan SERVER READY.')
        return 130
    except (ValueError, KeyError, OSError, subprocess.SubprocessError) as error:
        reporter.line('FAIL', str(error))
        for probe in probes:
            if probe.logs:
                print('\n'.join(probe.logs), file=reporter.stream, flush=True)
        diagnose(compose, failed or SERVICES, reporter)
        return 1
    finally:
        for probe in probes:
            probe.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--env-file', required=True)
    parser.add_argument('--compose-file', required=True)
    parser.add_argument('--timeout', type=float, default=120.0)
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('--timeout phai la so giay duong, huu han')
    compose = ['docker', 'compose', '--env-file', args.env_file, '-f', args.compose_file]
    return start_and_check(compose, args.timeout, Reporter())


if __name__ == '__main__':
    sys.exit(main())
