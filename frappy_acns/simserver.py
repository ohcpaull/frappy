# *****************************************************************************
# This program is free software; you can redistribute it and/or modify it under
# the terms of the GNU General Public License as published by the Free Software
# Foundation; either version 2 of the License, or (at your option) any later
# version.
#
# This program is distributed in the hope that it will be useful, but WITHOUT
# ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS
# FOR A PARTICULAR PURPOSE.  See the GNU General Public License for more
# details.
#
# You should have received a copy of the GNU General Public License along with
# this program; if not, write to the Free Software Foundation, Inc.,
# 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA
#
# Module authors:
#   Oliver Paull <oliverp@ansto.gov.au>
# *****************************************************************************
"""Shared parts of the ACNS device simulators.

A simulator here speaks the device's real wire protocol on a TCP port, so the
driver runs unchanged, including its IO class and any library under it
(pyMeCom, pyModbusTCP, requests). Each simulator has three parts:

- a **model** (:class:`SimModel` subclass): the device's state and physics.
  Time comes from ``model.clock``, so a test can replace it and step time.
- a **protocol** object per connection, with ``feed(bytes) -> bytes``: framing
  and decoding. :class:`LineProtocol`, :class:`HttpProtocol` and
  :class:`ModbusTcpProtocol` cover most devices.
- a **server**, :class:`SimTcpServer`: listens, and can be switched off and on
  like a device's power, to test how a driver reconnects.

Two ways to run a simulator:

- **Inside a node:** a :class:`SimServer` module in the cfg file, declared
  before the driver modules. The driver's ``uri`` points at
  ``tcp://127.0.0.1:<port>``. The module's parameters let a client change the
  simulation (switch the device off, inject a fault, ...).
- **Standalone:** ``python -m frappy_acns.<device>_sim --port <port>``, with the
  real node cfg pointed at that port.
"""

import argparse
import json
import math
import socket
import struct
import threading
import time
from urllib.parse import parse_qsl, urlsplit

from frappy.core import BoolType, Command, FloatRange, IDLE, IntRange, \
    Parameter, Property, Readable, StringType, WARN


# --------------------------------------------------------------------------
# Model and clock

class SimModel:
    """State and physics of one simulated device.

    Every request handler takes ``self.lock`` and calls :meth:`advance` first,
    which steps the physics up to the present. So there is no background
    thread, and a test that replaces ``self.clock`` controls time completely.
    """
    #: longest single physics step (s); longer gaps are split up
    max_step = 0.1

    def __init__(self):
        self.lock = threading.RLock()
        self.clock = time.monotonic
        self._last = None
        #: simulation time: inside step() the time at the end of that step
        #: (use this, not self.clock(), for anything that happens during steps)
        self.t = self.clock()

    def advance(self):
        """Step the physics from the last call up to now."""
        with self.lock:
            now = self.clock()
            if self._last is None:
                self._last = self.t = now
                return
            dt = now - self._last
            if dt <= 0:
                return
            t = self._last
            self._last = now
            while dt > 1e-12:
                h = min(dt, self.max_step)
                t += h
                self.t = t
                self.step(h)
                dt -= h
            self.t = now

    def set_clock(self, clock):
        """Use another clock from now on, e.g. a :class:`ManualClock` in a test."""
        with self.lock:
            self.advance()
            self.clock = clock
            self._last = self.t = clock()

    def step(self, dt):
        """Advance the physics by dt seconds. Override."""

    def power_lost(self):
        """Called when the device is switched off. Override to drop settings
        the real device does not keep without power."""


class ManualClock:
    """A clock for tests: time only moves when :meth:`advance` is called."""

    def __init__(self, start=1000.0):
        self.now = start

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds


def approach(value, target, rate, dt):
    """Move value towards target by at most rate * dt."""
    step = rate * dt
    if abs(target - value) <= step:
        return target
    return value + step if target > value else value - step


def relax(value, target, tau, dt):
    """First-order lag: value moves towards target with time constant tau."""
    if tau <= 0:
        return target
    return target + (value - target) * math.exp(-dt / tau)


# --------------------------------------------------------------------------
# Protocols: one object per connection, feed(bytes) -> bytes to send

class LineProtocol:
    """Text lines: one request line in, at most one reply line out.

    :param handler: function(line: str) -> reply str, or None for no reply
    :param eol: request terminator (bytes). Surrounding CR/LF are stripped.
    :param reply_eol: appended to every reply
    """

    def __init__(self, handler, eol=b'\n', reply_eol=b'\n', encoding='ascii'):
        self.handler = handler
        self.eol = eol
        self.reply_eol = reply_eol
        self.encoding = encoding
        self.buffer = b''

    def feed(self, data):
        self.buffer += data
        out = []
        while self.eol in self.buffer:
            line, self.buffer = self.buffer.split(self.eol, 1)
            line = line.strip(b'\r\n')
            if not line:
                continue
            reply = self.handler(line.decode(self.encoding, 'replace'))
            if reply is not None:
                out.append(reply.encode(self.encoding) + self.reply_eol)
        return b''.join(out)


class HttpProtocol:
    """Minimal HTTP/1.1 server side, enough for a JSON REST API.

    :param handler: function(method, path, query: dict, body: bytes) ->
        (status code, JSON-serialisable object)

    Keeps the connection open between requests, as ``requests`` expects.
    """
    REASONS = {200: 'OK', 400: 'Bad Request', 404: 'Not Found', 405: 'Method Not Allowed',
               500: 'Internal Server Error', 501: 'Not Implemented'}

    def __init__(self, handler):
        self.handler = handler
        self.buffer = b''

    def feed(self, data):
        self.buffer += data
        out = []
        while True:
            head_end = self.buffer.find(b'\r\n\r\n')
            if head_end < 0:
                break
            head = self.buffer[:head_end].decode('latin1').split('\r\n')
            headers = {}
            for line in head[1:]:
                key, _, value = line.partition(':')
                headers[key.strip().lower()] = value.strip()
            length = int(headers.get('content-length', 0) or 0)
            if len(self.buffer) < head_end + 4 + length:
                break  # body not complete yet
            body = self.buffer[head_end + 4:head_end + 4 + length]
            self.buffer = self.buffer[head_end + 4 + length:]
            try:
                method, target, _ = head[0].split(' ', 2)
            except ValueError:
                out.append(self._response(400, {'message': 'bad request line'}))
                continue
            url = urlsplit(target)
            try:
                status, obj = self.handler(method, url.path, dict(parse_qsl(url.query)), body)
            except Exception as e:  # pylint: disable=broad-except
                status, obj = 500, {'message': repr(e)}
            out.append(self._response(status, obj))
        return b''.join(out)

    def _response(self, status, obj):
        body = json.dumps(obj).encode()
        head = (f'HTTP/1.1 {status} {self.REASONS.get(status, "Error")}\r\n'
                f'Content-Type: application/json\r\n'
                f'Content-Length: {len(body)}\r\n'
                f'Connection: keep-alive\r\n\r\n')
        return head.encode('latin1') + body


class ModbusError(Exception):
    """Raised by a Modbus model to answer with an exception code."""
    ILLEGAL_FUNCTION = 1
    ILLEGAL_DATA_ADDRESS = 2
    ILLEGAL_DATA_VALUE = 3
    SLAVE_DEVICE_FAILURE = 4

    def __init__(self, code):
        super().__init__(code)
        self.code = code


class ModbusTcpProtocol:
    """Modbus TCP server side: MBAP framing and function codes 3, 4, 6 and 16.

    :param model: object with ``read_input_registers(address, count)``,
        ``read_holding_registers(address, count)`` (both return a list of
        ints) and ``write_registers(address, values)``. Each may raise
        :class:`ModbusError`. The unit id is ignored, as most gateways do.
    """

    def __init__(self, model):
        self.model = model
        self.buffer = b''

    def feed(self, data):
        self.buffer += data
        out = []
        while len(self.buffer) >= 7:
            tid, pid, length, unit = struct.unpack('>HHHB', self.buffer[:7])
            if len(self.buffer) < 6 + length:
                break
            pdu = self.buffer[7:6 + length]
            self.buffer = self.buffer[6 + length:]
            if pid != 0 or not pdu:
                continue  # not Modbus: a real server drops it
            reply = self._pdu(pdu)
            out.append(struct.pack('>HHHB', tid, 0, len(reply) + 1, unit) + reply)
        return b''.join(out)

    def _pdu(self, pdu):
        fc = pdu[0]
        try:
            if fc in (3, 4):
                address, count = struct.unpack('>HH', pdu[1:5])
                if not 1 <= count <= 125:
                    raise ModbusError(ModbusError.ILLEGAL_DATA_VALUE)
                if fc == 3:
                    regs = self.model.read_holding_registers(address, count)
                else:
                    regs = self.model.read_input_registers(address, count)
                return struct.pack(f'>BB{count}H', fc, 2 * count, *[r & 0xFFFF for r in regs])
            if fc == 6:
                address, value = struct.unpack('>HH', pdu[1:5])
                self.model.write_registers(address, [value])
                return pdu[:5]
            if fc == 16:
                address, count, nbytes = struct.unpack('>HHB', pdu[1:6])
                if nbytes != 2 * count or len(pdu) < 6 + nbytes:
                    raise ModbusError(ModbusError.ILLEGAL_DATA_VALUE)
                values = list(struct.unpack(f'>{count}H', pdu[6:6 + nbytes]))
                self.model.write_registers(address, values)
                return struct.pack('>BHH', fc, address, count)
            raise ModbusError(ModbusError.ILLEGAL_FUNCTION)
        except ModbusError as e:
            return bytes([fc | 0x80, e.code])
        except struct.error:
            return bytes([fc | 0x80, ModbusError.ILLEGAL_DATA_VALUE])


# --------------------------------------------------------------------------
# TCP server

class SimTcpServer:
    """Serves a protocol on a TCP port, and can be switched off and on.

    :param protocol_factory: called once per connection, returns an object
        with ``feed(bytes) -> bytes``
    :param port: 0 picks a free port. ``self.port`` is the real one, and stays
        the same after :meth:`power_off` / :meth:`power_on`.

    Test hooks: ``mute = True`` reads requests but never answers, ``delay``
    waits before each answer.
    """

    def __init__(self, protocol_factory, port=0, host='127.0.0.1', log=None):
        self.protocol_factory = protocol_factory
        self.host = host
        self.port = port
        self.log = log
        self.mute = False
        self.delay = 0.0
        self.requests = 0
        self._listener = None
        self._conns = []
        self._lock = threading.Lock()

    @property
    def online(self):
        return self._listener is not None

    @property
    def connections(self):
        with self._lock:
            return len(self._conns)

    def start(self):
        """Start listening. Returns the port."""
        self.power_on()
        return self.port

    def power_on(self):
        if self._listener:
            return
        ls = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        ls.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            ls.bind((self.host, self.port))
        except OSError:
            ls.close()
            raise
        ls.listen(8)
        self.port = ls.getsockname()[1]
        self._listener = ls
        threading.Thread(target=self._accept, args=(ls,), daemon=True,
                         name=f'sim-accept-{self.port}').start()

    def power_off(self, rst=True):
        """Stop listening and close every connection.

        rst=True resets the connections, as a rebooted device does when the
        client sends on its old connection; rst=False closes them cleanly.
        """
        ls, self._listener = self._listener, None
        if ls:
            try:
                ls.shutdown(socket.SHUT_RDWR)  # wakes the thread blocked in accept()
            except OSError:
                pass
            ls.close()
        with self._lock:
            conns, self._conns = self._conns, []
        for conn in conns:
            if rst:
                conn.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack('ii', 1, 0))
            try:
                conn.close()
            except OSError:
                pass

    stop = power_off

    def _accept(self, ls):
        while True:
            try:
                conn, addr = ls.accept()
            except OSError:
                return
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            with self._lock:
                self._conns.append(conn)
            if self.log:
                self.log.debug('connection from %s:%d', *addr)
            threading.Thread(target=self._serve, args=(conn,), daemon=True,
                             name=f'sim-conn-{self.port}').start()

    def _serve(self, conn):
        protocol = self.protocol_factory()
        try:
            while True:
                try:
                    data = conn.recv(4096)
                except OSError:
                    return
                if not data:
                    return
                self.requests += 1
                try:
                    reply = protocol.feed(data)
                except Exception as e:  # pylint: disable=broad-except
                    if self.log:
                        self.log.error('simulator error on %r: %r', data, e)
                    reply = b''
                if reply and not self.mute:
                    if self.delay:
                        time.sleep(self.delay)
                    try:
                        conn.sendall(reply)
                    except OSError:
                        return
        finally:
            with self._lock:
                if conn in self._conns:
                    self._conns.remove(conn)
            try:
                conn.close()
            except OSError:
                pass


# --------------------------------------------------------------------------
# Frappy module: a simulated device inside a node

class SimServer(Readable):
    """A simulated device, served on a TCP port inside this node.

    Declare it in the cfg **before** the modules that talk to it, and point
    their ``uri`` at ``tcp://127.0.0.1:<port>``. The server starts when the
    module is created rather than in initModule: modules are created in cfg
    order but initialised later, and some drivers talk to their device while
    being created (the IO-Link master scans its ports).

    value: the number of open client connections.
    """
    visibility = 'w--'  # experts only (a cfg can override it)
    port = Property('TCP port of the simulated device (0: any free port)',
                    IntRange(0, 65535), default=0)
    host = Property('address the simulated device listens on', StringType(),
                    default='127.0.0.1')

    value = Parameter('open client connections', IntRange(0))
    online = Parameter('device switched on. False closes every connection and '
                       'refuses new ones, like a device without power',
                       BoolType(), readonly=False, default=True)
    pollinterval = Parameter(default=2)

    model = None
    server = None
    _power_timer = None

    def __init__(self, name, logger, cfgdict, srv):
        super().__init__(name, logger, cfgdict, srv)
        self.model = self.create_model()
        self.server = SimTcpServer(self.create_protocol, self.port, self.host, self.log)
        self.server.start()
        self.log.info('simulated device listening on %s:%d', self.host, self.server.port)

    def create_model(self):
        """Return the SimModel. Override."""
        raise NotImplementedError

    def create_protocol(self):
        """Return a new protocol object, for one connection. Override."""
        raise NotImplementedError

    def read_value(self):
        return self.server.connections

    def read_status(self):
        if not self.server.online:
            return WARN, 'switched off'
        return IDLE, f'listening on {self.host}:{self.server.port}'

    def read_online(self):
        return self.server.online

    def write_online(self, value):
        if self._power_timer:
            self._power_timer.cancel()
            self._power_timer = None
        if value:
            self.server.power_on()
        elif self.server.online:
            self.server.power_off()
            self.model.power_lost()
        self.read_status()
        return value

    @Command(FloatRange(0, 3600, unit='s'))
    def power_cycle(self, off_time):
        """switch the device off, and on again after off_time"""
        self.write_online(False)
        self.online = False
        self._power_timer = threading.Timer(off_time, self._power_on_again)
        self._power_timer.daemon = True
        self._power_timer.start()

    def _power_on_again(self):
        self._power_timer = None
        self.server.power_on()
        self.online = True
        self.read_status()

    def shutdownModule(self):
        if self._power_timer:
            self._power_timer.cancel()
        self.server.stop(rst=False)
        super().shutdownModule()


# --------------------------------------------------------------------------
# Standalone

def standalone_parser(description, default_port):
    """argparse parser with the common --host / --port options"""
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument('--host', default='127.0.0.1',
                        help='address to listen on (default 127.0.0.1; 0.0.0.0 for all)')
    parser.add_argument('--port', type=int, default=default_port,
                        help=f'TCP port (default {default_port})')
    return parser


def serve_forever(protocol_factory, host, port, banner):
    """Run a simulator outside Frappy until Ctrl-C."""
    server = SimTcpServer(protocol_factory, port, host)
    server.start()
    print(f'{banner}, listening on {host}:{server.port} (Ctrl-C to stop)', flush=True)
    try:
        while True:
            time.sleep(3600)
    except KeyboardInterrupt:
        pass
    finally:
        server.stop(rst=False)
