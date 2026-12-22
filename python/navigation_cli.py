"""Send a coordinate goal to the running vehicle service and supervise its lease."""
import argparse
import json
import math
import time
from http.client import HTTPException
from urllib.error import HTTPError
from urllib.request import Request, urlopen
from uuid import uuid4


def request(base, path, payload=None):
    data = None if payload is None else json.dumps(payload).encode('utf-8')
    message = Request(base + '/api/v1/' + path, data=data, headers={'Content-Type': 'application/json'})
    try:
        # The server allows up to two seconds for the initial stopped plan.
        # Renewals remain short so transport failures can be reconciled within
        # the independent movement lease.
        with urlopen(message, timeout=2.3 if path == 'autonomy/start' else 0.8) as response:
            return json.load(response)
    except HTTPError as exc:
        body = exc.read().decode(errors='replace')
        try:
            code = json.loads(body).get('code')
        except (ValueError, AttributeError):
            code = None
        if code in ('control_timeout', 'stale_request', 'localization_unavailable', 'scan_unavailable'):
            raise OSError(f'HTTP {exc.code}: {body}') from exc
        raise RuntimeError(f'HTTP {exc.code}: {body}') from exc
    except HTTPException as exc:
        raise OSError(str(exc)) from exc


def navigate(base, goal, speed, timeout):
    started = time.monotonic()
    deadline = started + timeout
    # Wait for the service and a fresh fix before arming. No motion has been
    # requested yet, so reconnecting here is safe.
    while True:
        try:
            status = request(base, 'status')
            if status.get('moving') or status.get('controlBusy'):
                raise RuntimeError('Vehicle must be stationary and available')
            if status.get('map', {}).get('pose'):
                break
        except OSError:
            pass
        if time.monotonic() >= deadline:
            raise TimeoutError('Waiting for vehicle localization timed out')
        time.sleep(0.25)
    identity = {'bootId': status['bootId'], 'operationId': uuid4().hex,
                'controlEpoch': status.get('controlEpoch', 0)}
    start = dict(identity, kind='navigation', mapId=status['map']['mapId'],
                 goal={'x': goal[0], 'y': goal[1]}, speed=speed)
    terminal = False
    prior_operation = status.get('autonomy')
    try:
        # A lost start response is ambiguous. Query the same operation ID
        # before retrying, and never arm a second independent goal.
        while True:
            if time.monotonic() >= deadline:
                raise TimeoutError('Navigation start timed out')
            try:
                operation = request(base, 'autonomy/start', start)
                break
            except OSError:
                print(json.dumps({'connection': 'reconnecting', 'phase': 'start'}), flush=True)
                while time.monotonic() < deadline:
                    try:
                        status = request(base, 'status')
                        break
                    except OSError:
                        time.sleep(0.15)
                else:
                    raise TimeoutError('Vehicle reconnect timed out')
                if status['bootId'] != identity['bootId']:
                    raise RuntimeError('Vehicle restarted during navigation start')
                operation = status.get('autonomy', {})
                if operation.get('operationId') == identity['operationId']:
                    break
                if status.get('controlBusy') or status.get('moving') or status.get('autonomy') != prior_operation:
                    raise RuntimeError('Another operation took control during reconnect')
                time.sleep(0.15)
        print(json.dumps({'goal': start['goal'], 'operation': operation}), flush=True)
        reconnecting = False
        sequence = -1
        while time.monotonic() < deadline:
            try:
                if reconnecting:
                    status = request(base, 'status')
                    operation = status.get('autonomy', {})
                    if status['bootId'] != identity['bootId'] or operation.get('operationId') != identity['operationId']:
                        raise RuntimeError('Navigation ownership changed during reconnect')
                    print(json.dumps({'connection': 'restored', 'operation': operation}), flush=True)
                    reconnecting = False
                if operation['state'] not in ('arrived', 'failed', 'stopped'):
                    sequence = max(sequence, operation.get('updateSequence', -1)) + 1
                    operation = request(base, 'autonomy/renew', dict(identity, speed=speed, seq=sequence))
                status = request(base, 'status')
            except OSError:
                if not reconnecting:
                    print(json.dumps({'connection': 'reconnecting', 'phase': 'renew'}), flush=True)
                reconnecting = True
                time.sleep(0.10)
                continue
            record = {'elapsed_s': round(time.monotonic() - started, 3),
                      'operation': operation, 'pose': status.get('map', {}).get('pose'),
                      'moving': status.get('moving'), 'lidar': status.get('lidar')}
            print(json.dumps(record, ensure_ascii=False), flush=True)
            if operation['state'] in ('arrived', 'failed', 'stopped'):
                terminal = not status['moving']
                if operation['state'] == 'arrived' and terminal:
                    return 0
                return 1
            time.sleep(0.25)
        raise TimeoutError('Navigation test timed out')
    finally:
        if not terminal:
            stop_deadline = time.monotonic() + 3
            while True:
                try:
                    print(json.dumps({'stop': request(base, 'autonomy/stop', identity)}), flush=True)
                    break
                except Exception as exc:
                    if time.monotonic() >= stop_deadline:
                        print(f'Stop acknowledgement unavailable: {exc}; vehicle may continue navigating; local stop is required', flush=True)
                        break
                    time.sleep(0.15)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--goal', nargs=2, type=float, required=True, metavar=('X', 'Y'))
    parser.add_argument('--speed', type=int, default=100)
    parser.add_argument('--timeout', type=float, default=30)
    parser.add_argument('--base-url', default='http://127.0.0.1:8080')
    args = parser.parse_args()
    if not all(math.isfinite(v) for v in args.goal) or not 1 <= args.speed <= 100 or not 0 < args.timeout <= 120:
        parser.error('Goal must be finite, speed 1–100, and timeout 0–120 seconds')
    try:
        return navigate(args.base_url.rstrip('/'), args.goal, args.speed, args.timeout)
    except (RuntimeError, TimeoutError, OSError, KeyboardInterrupt) as exc:
        print(str(exc), flush=True)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
