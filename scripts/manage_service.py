"""Start/status/stop the loopback web console on Nano; never enables hardware."""
import argparse
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import time
import urllib.request


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('action', choices=['start', 'status', 'stop'])
    parser.add_argument('--data-dir', default='/home/isaac/rebot_console_data')
    parser.add_argument('--python', default='/home/isaac/rebot_lerobot/.venv/bin/python')
    parser.add_argument('--allow-hardware', action='store_true', help='Make hardware controls available without enabling a motor')
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    data = Path(args.data_dir).resolve()
    data.mkdir(parents=True, exist_ok=True)
    pidfile = data/'server.pid'

    def status():
        try:
            with urllib.request.urlopen('http://127.0.0.1:8765/api/status', timeout=2) as response:
                value = json.load(response)
            return value if value.get('ok') and 'hardware' in value.get('status', {}) else None
        except (OSError, ValueError):
            return None

    current = status()
    if args.action == 'status':
        print(json.dumps(current or {'ok': False, 'message': 'Console is not running'}, ensure_ascii=False))
        return
    if args.action == 'stop' or (args.allow_hardware and current and not current['status']['hardware']['ready']):
        if not current:
            print('Console is already stopped')
            return
        session = current['status']
        if session.get('connected') or session.get('powered') or session.get('recording') or session.get('vla', {}).get('running'):
            raise SystemExit('Console is active; finish the session before stopping or switching modes')
        if (session.get('capture_test') or {}).get('state') == 'running':
            raise SystemExit('Wait for the camera capture to finish before switching modes')
        pid = int(pidfile.read_text())
        command = Path(f'/proc/{pid}/cmdline').read_bytes().replace(b'\0', b' ')
        if b'-m rebot_console' not in command or b'--allow-hardware' in command:
            raise SystemExit('PID does not match the managed mock-only console; not stopping it')
        os.kill(pid, signal.SIGINT)
        if args.action == 'stop':
            print('Console stop requested')
            return
        for _ in range(100):
            proc = Path(f'/proc/{pid}/stat')
            if not proc.exists() or proc.read_text().split()[2] == 'Z':
                break
            time.sleep(.1)
        else:
            raise SystemExit('The previous console is still closing; check its log')
        current = None
    if current:
        print('Console already running: http://127.0.0.1:8765')
        return
    probe = socket.socket()
    occupied = probe.connect_ex(('127.0.0.1', 8765)) == 0
    probe.close()
    if occupied:
        raise SystemExit('Port 8765 is used by another service; not replacing it')
    env = os.environ.copy()
    env['PYTHONPATH'] = str(root)
    command = [args.python, '-u', '-m', 'rebot_console', '--data-dir', str(data)]
    if args.allow_hardware:
        command.append('--allow-hardware')
    with (data/'server.log').open('a') as log:
        process = subprocess.Popen(command,
                                   cwd=root, env=env, stdin=subprocess.DEVNULL, stdout=log,
                                   stderr=subprocess.STDOUT, start_new_session=True)
    pidfile.write_text(str(process.pid))
    for _ in range(30):
        if status():
            print(f'Console ready pid={process.pid}: http://127.0.0.1:8765')
            return
        if process.poll() is not None:
            break
        time.sleep(.2)
    raise SystemExit('Console startup failed; inspect server.log')


if __name__ == '__main__':
    main()
