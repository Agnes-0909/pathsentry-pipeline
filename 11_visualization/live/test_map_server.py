"""Offline checks for the live map. No ROS, cameras or motor interface."""
import asyncio
import ipaddress
import json
import unittest

from map_server import Server, Session, HEALTH


def sample(t=1000, x=0):
    return dict(run="1", mode="drive", goal=3, phase="driving", t=t,
                x=x, y=.25, yaw=.08, v=.08, body=[.24, .034, .19],
                grid=[x-2.025, -.775, .05, 80, 40],
                cells=".#"+"?"*3198, path=[[x, .25], [x+.5, .29]])


class MapTests(unittest.TestCase):
    def test_rolling_frames_and_end(self):
        s = Session()
        s.accept(sample())
        s.accept(sample(1060, .05))
        s.accept(sample(1020, .04))
        s.accept(dict(run="1", mode="drive", goal=3, phase="arrived"))
        s.accept(sample(1100, .1))
        last = json.loads(s.snapshot())
        self.assertEqual(last['phase'], 'arrived')
        self.assertEqual(last['t']-last['start'], 60)
        self.assertEqual(last['number'], 2)
        self.assertEqual(last['trail'], [[0, .25], [.05, .25]])
        self.assertAlmostEqual(last['grid'][0], -1.975)
        self.assertEqual(last['cells'], '.#'+'?'*3198)
        self.assertEqual(json.loads(s.frames[0])['phase'], 'driving')
        self.assertEqual(json.loads(s.frames[1])['path'][0], [.05, .25])

    def test_reset_even_when_no_valid_data(self):
        s = Session()
        s.accept(sample())
        s.accept(dict(run="2", mode="inspect", goal=2, phase="starting"))
        s.accept(dict(run="2", mode="inspect", goal=2, phase="aborted"))
        self.assertFalse(s.frames or s.trail)
        self.assertNotIn('x', json.loads(s.snapshot()))
        self.assertEqual(s.state['phase'], 'aborted')

    def test_reject_bad_grid(self):
        s = Session()
        s.accept(sample())
        s.accept(dict(sample(1100), cells='#'))
        s.accept(dict(sample(1200), grid=[1, 2, .05, 40, 80]))
        self.assertEqual(s.state['t'], 1000)


class HttpTests(unittest.IsolatedAsyncioTestCase):
    async def test_read_only_and_push(self):
        # Ephemeral loopback TCP port. Do not bind either vehicle socket.
        app = Server(ipaddress.ip_interface('127.0.0.1/32'), True)
        server = await asyncio.start_server(app.handle, '127.0.0.1', 0)
        port = server.sockets[0].getsockname()[1]

        async def query(req):
            reader, writer = await asyncio.open_connection('127.0.0.1', port)
            self.addCleanup(writer.close)
            writer.write(req+b' HTTP/1.1\r\nHost: localhost\r\n\r\n')
            header = await reader.readuntil(b'\r\n\r\n')
            return int(header.split()[1]), reader

        async with server:
            self.assertEqual((await query(b'POST /'))[0], 405)
            self.assertEqual((await query(b'GET /../map_server.py'))[0], 404)
            self.assertEqual(await (await query(b'GET /health'))[1].read(), HEALTH)
            code, sse = await query(b'GET /events')
            self.assertEqual(code, 200)

            async def event():
                data = await asyncio.wait_for(sse.readuntil(b'\n\n'), 1)
                return json.loads(data.split(b'data: ')[1])

            self.assertEqual((await event())['phase'], 'idle')
            app.session.accept(sample())
            self.assertEqual((await event())['cells'], sample()['cells'])
            app.session.accept(dict(run="1", mode="drive", goal=3, phase="aborted"))
            self.assertEqual((await event())['phase'], 'aborted')
            frames = json.loads(await (await query(b'GET /history'))[1].read())
            self.assertEqual(frames[0]['t'], 1000)
            self.assertEqual(len(frames), 1)


if __name__ == '__main__':
    unittest.main()
