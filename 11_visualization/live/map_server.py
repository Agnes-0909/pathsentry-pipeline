#!/usr/bin/env python3
"""Read-only X5 viewer. No ROS settings, camera, serial port or command channel."""
import asyncio
from collections import deque
import http.client
import ipaddress
import json
import math
import os
from pathlib import Path
import socket
import struct
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
PORT = 8088
IDLE_SECONDS = 1800
END = {'arrived', 'checked', 'aborted'}
HEALTH = b'pathsentry-map-v1'
MAX_VIEWERS = 12


def encode(data):
    return json.dumps(data, separators=(',', ':'), allow_nan=False).encode()


class Session:
    """One in-memory mission. Live readers skip intermediate frames if slow."""
    def __init__(self):
        self.state = {'phase': 'idle'}
        self.frames = deque(maxlen=1800)
        self.trail = []
        self.viewers = set()
        self.last_use = self.received = time.monotonic()

    def accept(self, msg):
        run, mode, goal, phase = (msg[k] for k in ('run', 'mode', 'goal', 'phase'))
        if phase not in END and phase not in ('starting', 'mapping', 'driving', 'stopping'):
            return
        if self.state.get('run') == run and self.state['phase'] in END:
            return
        if phase == 'starting' or self.state.get('run') != run:
            self.frames.clear()
            self.trail.clear()
            self.state = dict(run=run, mode=mode, goal=goal, phase='starting')
        if phase in END:
            self.state['phase'] = phase
        elif phase != 'starting':
            x0, y0, resolution, width, height = msg['grid']
            if (width, height) != (80, 40) or resolution <= 0 or len(msg['cells']) != width*height:
                return
            x, y = msg['x'], msg['y']
            if self.frames and msg['t'] <= self.state['t']:
                return
            if not self.trail or math.dist(self.trail[-1], (x, y)) >= .01:
                self.trail.append((x, y))
            if 'start' not in self.state:
                self.state['start'] = msg['t']
            msg['start'] = self.state['start']
            msg['number'] = self.state.get('number', 0) + 1
            self.frames.append(encode(msg))
            self.state = msg
        self.last_use = self.received = time.monotonic()
        for event in self.viewers:
            event.set()

    def snapshot(self):
        return encode(dict(self.state, trail=self.trail,
                           age=round(1000*(time.monotonic()-self.received))))

    async def stream(self, writer):
        event = asyncio.Event()
        self.viewers.add(event)
        event.set()
        try:
            while True:
                try:
                    await asyncio.wait_for(event.wait(), 3)
                    event.clear()
                    writer.write(b'data: ' + self.snapshot() + b'\n\n')
                except asyncio.TimeoutError:
                    writer.write(b': pulse\n\n')
                await asyncio.wait_for(writer.drain(), 3)
                self.last_use = time.monotonic()
        finally:
            self.viewers.discard(event)


class Server:
    def __init__(self, address, simulation):
        self.address = address
        self.sim = simulation
        self.port = PORT + 10000 if simulation else PORT
        self.page = (HERE / 'index.html').read_bytes()
        self.session = Session()
        self.connections = 0

    def receive(self, sock):
        try:
            data, meta, flags, _ = sock.recvmsg(8192, socket.CMSG_SPACE(12))
            if flags & (socket.MSG_TRUNC | socket.MSG_CTRUNC):
                return
            if not any(level == socket.SOL_SOCKET and kind == socket.SCM_CREDENTIALS and
                       struct.unpack('3i', payload)[1] in (0, os.getuid())
                       for level, kind, payload in meta):
                return
            msg = json.loads(data)
            if (msg['mode'] == 'simulation') == self.sim:
                self.session.accept(msg)
        except (BlockingIOError, ValueError, KeyError, TypeError, IndexError, struct.error):
            pass

    async def serve(self):
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as local:
            local.setsockopt(socket.SOL_SOCKET, socket.SO_PASSCRED, 1)
            local.bind('\0pathsentry-map-test-v1' if self.sim else '\0pathsentry-map-v1')
            local.setblocking(False)
            server = await asyncio.start_server(self.handle, str(self.address.ip), self.port, limit=8192)
            loop = asyncio.get_running_loop()
            loop.add_reader(local, self.receive, local)
            try:
                async with server:
                    while time.monotonic() - self.session.last_use < IDLE_SECONDS:
                        await asyncio.sleep(10)
            finally:
                loop.remove_reader(local)

    async def handle(self, reader, writer):
        self.connections += 1
        try:
            peer = ipaddress.ip_address(writer.get_extra_info('peername')[0])
            if self.connections > 24 or peer not in self.address.network:
                return
            req = await asyncio.wait_for(reader.readuntil(b'\r\n\r\n'), 3)
            method, url, _ = req.split(b'\r\n', 1)[0].split()
            status, mime, body = '200 OK', 'text/plain', b''
            live = False
            if method != b'GET':
                status = '405 Method Not Allowed'
            elif url in (b'/', b'/index.html'):
                mime, body = 'text/html; charset=utf-8', self.page
            elif url == b'/health':
                body = HEALTH
            elif url == b'/events' and len(self.session.viewers) < MAX_VIEWERS:
                mime, live = 'text/event-stream', True
            elif url == b'/history':
                mime, body = 'application/json', b'['+b','.join(self.session.frames)+b']'
            else:
                status = '503 Busy' if url == b'/events' else '404 Not Found'
            headers = (f'HTTP/1.1 {status}\r\nContent-Type: {mime}\r\n'
                       'Cache-Control: no-store\r\nConnection: close\r\n'
                       'X-Content-Type-Options: nosniff\r\n'
                       "Content-Security-Policy: default-src 'none'; style-src 'unsafe-inline'; "
                       "script-src 'unsafe-inline'; connect-src 'self'; img-src data:; frame-ancestors 'none'\r\n")
            if not live:
                headers += f'Content-Length: {len(body)}\r\n'
            writer.write((headers+'\r\n').encode())
            if live:
                await self.session.stream(writer)
            else:
                writer.write(body)
                await asyncio.wait_for(writer.drain(), 5)
        except (ValueError, OSError, asyncio.TimeoutError, asyncio.IncompleteReadError, asyncio.LimitOverrunError):
            pass
        finally:
            self.connections -= 1
            writer.close()


def lan():
    interfaces = json.loads(subprocess.check_output(['/usr/sbin/ip', '-j', '-4', 'addr', 'show', 'up']))
    for iface in sorted(interfaces, key=lambda i: i['ifname'] != 'wlan0'):
        for a in iface['addr_info']:
            if a['scope'] == 'global':
                ip = ipaddress.ip_interface(f"{a['local']}/{a['prefixlen']}")
                if ip.ip.is_private and not ip.ip.is_loopback:
                    return ip
    raise RuntimeError('No private LAN interface available')


def ready(ip):
    conn = http.client.HTTPConnection(str(ip), PORT, timeout=.35)
    try:
        conn.request('GET', '/health')
        return conn.getresponse().read(64) == HEALTH
    except (OSError, http.client.HTTPException):
        return False
    finally:
        conn.close()


def ensure():
    address = lan()
    if not ready(address.ip):
        # Detach from SSH and the vehicle process. Drop credentials before
        # accepting HTTP. Do not install a service or modify boot settings.
        user = dict(user='nobody', group='nogroup', extra_groups=[]) if os.geteuid() == 0 else {}
        subprocess.Popen([sys.executable, '-I', str(HERE / 'map_server.py'), '--serve', str(address)],
                         stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                         cwd='/', start_new_session=True, env={'PATH': '/usr/bin:/bin'}, **user)
        for _ in range(25):
            time.sleep(.06)
            if ready(address.ip):
                break
        else:
            raise RuntimeError('Unable to start the map viewer')
    print(f'实时地图（只读） http://{address.ip}:{PORT}/', flush=True)


if __name__ == '__main__':
    if sys.argv[1:] == ['--ensure']:
        ensure()
    elif sys.argv[1:] == ['--simulation']:
        asyncio.run(Server(ipaddress.ip_interface('127.0.0.1/32'), True).serve())
    elif len(sys.argv) == 3 and sys.argv[1] == '--serve':
        asyncio.run(Server(ipaddress.ip_interface(sys.argv[2]), False).serve())
    else:
        sys.exit('Use ./run_auto_driving --map')
