"""Run the production web launch in isolation and exercise its ROS bridge."""

import asyncio
from contextlib import contextmanager
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
from urllib.request import urlopen

from tornado.websocket import websocket_connect


def free_ports():
    with socket.socket() as http, socket.socket() as ws:
        for sock in (http, ws):
            sock.bind(('127.0.0.1', 0))
        return [sock.getsockname()[1] for sock in (http, ws)]


@contextmanager
def web_server(run, http, ws, suffix):
    tmp_dir = run / 'web_tmp'
    tmp_dir.mkdir(exist_ok=True)
    env = dict(os.environ, TMPDIR=str(tmp_dir))
    with (run / 'logs' / f'web-{suffix}.log').open('w') as log:
        process = subprocess.Popen(
            ['ros2', 'launch', 'repair_web', 'web.launch.py', f'http_port:={http}', f'ws_port:={ws}'],
            env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            yield process
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=10)


async def connect(ws_port, process):
    for _ in range(40):
        assert process.poll() is None, 'web launch exited'
        try:
            return await websocket_connect(f'ws://127.0.0.1:{ws_port}', connect_timeout=1)
        except OSError:
            await asyncio.sleep(0.25)
    raise AssertionError('rosbridge did not accept connections')


async def receive(ws, predicate):
    async with asyncio.timeout(15):
        while True:
            payload = await ws.read_message()
            assert payload is not None, 'rosbridge disconnected'
            message = json.loads(payload)
            if predicate(message):
                return message


async def call(ws, endpoint, identifier, args):
    await ws.write_message(dict(op='call_service', service=endpoint, id=identifier, args=args))
    reply = await receive(ws, lambda msg: msg.get('id') == identifier and
                          msg.get('op') == 'service_response')
    assert reply['result'], reply
    return reply['values']


async def exercise(process, http, ws_port, task_id=None):
    ws = await connect(ws_port, process)
    try:
        with urlopen(f'http://127.0.0.1:{http}/config.json', timeout=2) as response:
            assert sorted(json.load(response)['robots']) == [f'robot{i}' for i in range(1, 5)]
        await ws.write_message(dict(op='subscribe', topic='/control/status',
                                    type='repair_interfaces/msg/SystemStatus'))
        status = await receive(ws, lambda m: m.get('topic') == '/control/status' and
                               len(m['msg']['robots']) == 4 and
                               all(r['state'] != 10 for r in m['msg']['robots']
                                   if r['robot_id'] in ('robot1', 'robot4')))
        assert sorted(r['robot_id'] for r in status['msg']['robots']) == [f'robot{i}' for i in range(1, 5)]
        if task_id is None:
            assert next(r['battery'] for r in status['msg']['robots']
                        if r['robot_id'] == 'robot4') < 40.0
            request = {'items': [{'item': 'part_A', 'count': 1}], 'workplace': 'lift_1', 'robot_ids': []}
            accepted = await call(ws, '/work/request', 'new', request)
            assert accepted['accepted'], accepted
            task_id = accepted['task_id']
            await receive(ws, lambda m: m.get('topic') == '/control/status' and any(
                t['task_id'] == task_id and t['state'] == 1 for t in m['msg']['tasks']))
            rejected = await call(ws, '/work/request', 'low-battery',
                                  dict(request, workplace='lift_2'))
            assert not rejected['accepted'], rejected
            cancel = await call(ws, '/work/cancel', 'cancel', {'task_id': task_id})
            assert cancel['accepted'], cancel
        await receive(ws, lambda m: m.get('topic') == '/control/status' and any(
            t['task_id'] == task_id and t['state'] == 6 for t in m['msg']['tasks']))
        return task_id
    finally:
        ws.close()


def main():
    run = Path(os.environ['EXPERIMENT_RUN_DIR'])
    http, ws = free_ports()
    print(f'Isolated ports: HTTP {http}, WebSocket {ws}', flush=True)
    with web_server(run, http, ws, 'first') as proc:
        task_id = asyncio.run(exercise(proc, http, ws))
    with web_server(run, http, ws, 'restart') as proc:
        asyncio.run(exercise(proc, http, ws, task_id))
    print(f'HTTP config, WebSocket task/status/cancel, and bridge restart verified: {task_id}', flush=True)


if __name__ == '__main__':
    main()
