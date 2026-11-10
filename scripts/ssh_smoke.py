"""Exercise the installed HTTP service and real LeRobot writer, mock data only."""
import argparse
from html.parser import HTMLParser
import json
from pathlib import Path
import time
import urllib.request


class TokenParser(HTMLParser):
    token = None

    def handle_starttag(self, tag, attrs):
        attrs = dict(attrs)
        if tag == 'meta' and attrs.get('name') == 'rebot-token':
            self.token = attrs.get('content')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--url', default='http://127.0.0.1:8765')
    parser.add_argument('--report', default='ssh-smoke-report.json')
    args = parser.parse_args()
    token_parser = TokenParser()
    with urllib.request.urlopen(args.url) as response:
        token_parser.feed(response.read().decode())
    assert token_parser.token and token_parser.token != '__REBOT_TOKEN__'

    def api(path, message=None):
        request = urllib.request.Request(args.url + path, data=json.dumps(message).encode() if message else None,
                                         headers={'Content-Type': 'application/json', 'X-Rebot-Token': token_parser.token})
        with urllib.request.urlopen(request, timeout=20) as response:
            data = json.load(response)
        assert data['ok'], data
        return data

    def command(action, **payload):
        return api('/api/command', {'action': action, **payload})['status']

    def wait_recording(timeout=20):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            status = command('heartbeat')
            if not status['recording']:
                assert not status['last_error'], status
                return
            time.sleep(.3)
        raise AssertionError('Recording did not finish')

    status = api('/api/status')['status']
    if status['connected']:
        assert status['mode'] == 'mock', 'Never run this smoke against connected real hardware'
        command('hold')
        command('disconnect')
    command('demo', task='SIMULATION ONLY: Pick up the red block and place it in the tray.')
    wait_recording()
    teaching = api('/api/episodes')['episodes'][0]
    assert teaching['simulation'] is True and teaching['frame_count'] >= 80, teaching
    command('review', id=teaching['id'], success=True, note='SSH automated simulation test, not real demonstration')
    print('PASS mock teaching recording/review', teaching['id'], teaching['frame_count'], flush=True)
    command('replay', id=teaching['id'])
    wait_recording()
    replay = api('/api/episodes')['episodes'][0]
    assert replay['id'] != teaching['id'] and replay['collection_kind'] == 'replay' and replay['simulation'] is True
    command('review', id=replay['id'], success=True, note='SSH simulated replay test only')
    command('hold')
    print('PASS mock replay recording/review', replay['id'], replay['frame_count'], flush=True)
    command('export', ids=[replay['id']], split='train')
    deadline = time.monotonic() + 150
    while time.monotonic() < deadline:
        status = command('heartbeat')
        result = status.get('export_result') or {}
        if result.get('state') == 'error':
            raise AssertionError(result)
        if result.get('state') == 'done':
            break
        time.sleep(.5)
    else:
        raise AssertionError('Export timed out')
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    output = Path(result['output_dir'])
    provenance = json.loads((output/'rebot_provenance.json').read_text())
    assert provenance['simulation'] is True and 'simulation' in output.parts
    dataset = LeRobotDataset(result['repo_id'], root=output)
    sample = dataset[0]
    assert tuple(sample['action'].shape) == (7,)
    assert tuple(sample['observation.state'].shape) == (7,)
    assert sample['observation.images.front'].shape[0] == 3
    assert len(dataset) >= 80
    report = {'ok': True, 'scope': 'SSH HTTP end-to-end; software simulation only, no motor enable',
              'teaching_id': teaching['id'], 'replay_id': replay['id'], 'export': result,
              'loaded_frames': len(dataset), 'features': list(dataset.features),
              'hardware_motion_tested': False}
    Path(args.report).write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
    print('PASS real LeRobot v3 export and reload', len(dataset), output, flush=True)
    command('disconnect')


if __name__ == '__main__':
    main()
