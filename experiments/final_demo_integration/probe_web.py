import asyncio
import json
import urllib.request

import websockets

host = '127.0.0.1'
with urllib.request.urlopen(f'http://{host}:8080/config.json', timeout=5) as http:
    config = json.load(http)
assert config['locations']['items']['toolbox_A']['request_group'] == 'toolboxes'
print('Web HTTP config served, request grouping present', flush=True)

async def probe():
    async with websockets.connect(f'ws://{host}:9090', max_size=2**23) as web:
        async def send(op, **values):
            await web.send(json.dumps({'op': op, **values}))

        await send('subscribe', topic='/control/status', type='repair_interfaces/msg/SystemStatus')
        stock_caps = {'supply.stock_box_s', 'supply.stock_box_l'}
        async with asyncio.timeout(10):
            while True:
                message = json.loads(await web.recv())
                if message.get('topic') == '/control/status':
                    before = message['msg']
                    break
        assert all(not c['enabled'] for c in before['capabilities'] if c['name'] in stock_caps)
        assert stock_caps <= {c['name'] for c in before['capabilities']}
        counts = {c['item']: c['count'] for c in before['inventory']}
        assert (counts['toolbox_A'], counts['toolbox_B']) == (4, 4)
        await send('call_service', id='stock-gate', service='/work/request',
                   args={'items': [{'item': 'stock_box_s', 'count': 1}],
                         'workplace': 'lift_1', 'robot_ids': ['robot3']})
        async with asyncio.timeout(15):
            while True:
                response = json.loads(await web.recv())
                if response.get('id') == 'stock-gate':
                    assert response.get('result') and not response['values']['accepted'], response
                    assert 'stock_validation' in response['values']['message'], response
                    print('Web stock request rejected by stock_validation gate', flush=True)
                    break
        await send('call_service', id='operator-recovery', service='/control/operator_recovery',
                   args={'command': 'complete', 'robot_ids': [], 'items': [], 'params': ''})
        async with asyncio.timeout(10):
            while True:
                response = json.loads(await web.recv())
                if response.get('id') == 'operator-recovery':
                    assert response.get('result') and response['values']['code'] == 'INVALID', response
                    print('Web operator recovery reached control input validation', flush=True)
                    break
        print('Motion omitted: approved navigation checkpoint unavailable', flush=True)

asyncio.run(probe())
