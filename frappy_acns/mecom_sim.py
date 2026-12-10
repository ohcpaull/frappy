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
"""Simulated Meerstetter TEC controllers (MeCom over TCP).

Stands in for the TEC-1161 controllers of the sample changer and the tumbler:
one TCP port, like the serial server in front of the real RS-485 bus, with one
or more TEC addresses behind it, two channels (MeCom instances 1 and 2) each.
The real drivers (:mod:`frappy_acns.sample_changer`, :mod:`frappy_acns.tumbler`)
and pyMeCom run unchanged.

Protocol (Meerstetter MeCom, ASCII)::

    request  #AASSSS<payload>CCCC\\r     AA address, SSSS sequence number,
    reply    !AASSSS<payload>CCCC\\r     CCCC CRC-16/CCITT of everything before it
    ?VRPPPPII            read parameter PPPP, instance II -> 8 hex digits
    VSPPPPIIVVVVVVVV     set parameter -> empty payload (ACK)
    +EE                  error reply, e.g. +05 parameter not available

Like the real bus: a request with a bad CRC, or for an address with no TEC,
gets no reply (the client times out).

Thermal model, per channel: with the output on, the object temperature moves
towards the target with ``time_constant`` but never faster than ``max_rate``;
with it off, it relaxes to ``ambient`` with ``off_time_constant``. Current and
voltage follow from the heat that takes. "Temperature is stable" (1200) is 2
once the temperature has been within ``stable_band`` of the target for
``stable_time``.

Inside a node: :class:`MeComSim` (see ``sim_sample_changer_cfg.py``).
Standalone::

    python -m frappy_acns.mecom_sim --port 50000 --address 6
"""

import random
import struct

from frappy.core import ArrayOf, FloatRange, IntRange, Parameter, Property
from frappy_acns.simserver import LineProtocol, SimModel, SimServer, relax, approach, \
    serve_forever, standalone_parser

try:
    from mecom.mecom import MeFrame
    _crc = MeFrame().CalcCRC_CCITT
except ImportError:  # pyMeCom missing: same CRC (CRC-16/XMODEM), done here
    def _crc(data):
        crc = 0
        for byte in data:
            crc ^= byte << 8
            for _ in range(8):
                crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else crc << 1
                crc &= 0xFFFF
        return crc


def crc16(data: bytes) -> int:
    """MeCom checksum: CRC-16/CCITT (XMODEM) over the frame before the CRC."""
    return _crc(data)


# MeCom error codes (pyMeCom commands.ERRORS)
EER_CMD_NOT_AVAILABLE = 1
EER_FORMAT = 4
EER_PAR_NOT_AVAILABLE = 5
EER_PAR_NOT_WRITABLE = 6
EER_PAR_OUT_OF_RANGE = 7
EER_PAR_INST_NOT_AVAILABLE = 8

F, I = 'FLOAT32', 'INT32'

#: id -> (format, writable, (min, max) or None, name). Only what the drivers use,
#: plus the identification ones. The formats match pyMeCom's TEC table.
PARAMETERS = {
    100: (I, False, None, 'Device Type'),
    101: (I, False, None, 'Hardware Version'),
    102: (I, False, None, 'Serial Number'),
    103: (I, False, None, 'Firmware Version'),
    104: (I, False, None, 'Device Status'),
    105: (I, False, None, 'Error Number'),
    108: (I, False, None, 'Parameter System: Save Data to Flash'),
    1000: (F, False, None, 'Object Temperature'),
    1001: (F, False, None, 'Sink Temperature'),
    1011: (F, False, None, 'Ramp Object Temperature'),
    1020: (F, False, None, 'Actual Output Current'),
    1021: (F, False, None, 'Actual Output Voltage'),
    1200: (I, False, None, 'Temperature is Stable'),
    2010: (I, True, (0, 3), 'Output Enable Status'),
    3000: (F, True, (-50.0, 150.0), 'Target Object Temperature'),
    3010: (F, True, (0.0, 1000.0), 'Kp'),
    3011: (F, True, (0.0, 1000.0), 'Ti'),
    3012: (F, True, (0.0, 1000.0), 'Td'),
    3013: (F, True, (0.0, 1000.0), 'D Part Damping PT1'),
}

#: Device Status (104)
STATUS_READY, STATUS_RUN = 1, 2


class TecChannel:
    """One output channel of a TEC controller."""

    def __init__(self, ambient):
        self.temp = ambient
        self.ramp_target = ambient      # 1011: the internal ramped setpoint
        self.target = 25.0              # 3000
        self.enable = 0                 # 2010: 0 static off, 1 static on, 2 live, 3 HW enable
        self.current = 0.0
        self.voltage = 0.0
        self.stable_since = None
        self.pid = {3010: 200.0, 3011: 1.0, 3012: 0.25, 3013: 0.3}

    @property
    def on(self):
        return self.enable in (1, 3)


class MeComModel(SimModel):
    """Several TEC controllers (addresses) with two channels each."""
    resistance = 2.0        # Ohm, Peltier element
    conductance = 0.4       # W/K, object to sink
    heat_capacity = 8.0     # J/K, object
    max_current = 6.0       # A

    def __init__(self, addresses=(6,), channels=2, ambient=22.0, time_constant=15.0,
                 max_rate=1.0, off_time_constant=60.0, stable_band=0.1, stable_time=3.0,
                 noise=0.0):
        super().__init__()
        self.ambient = ambient
        self.time_constant = time_constant
        self.max_rate = max_rate
        self.off_time_constant = off_time_constant
        self.stable_band = stable_band
        self.stable_time = stable_time
        self.noise = noise
        self.tecs = {addr: [TecChannel(ambient) for _ in range(channels)] for addr in addresses}
        self.serial = {addr: 1161000 + addr for addr in addresses}

    # -- physics --
    def step(self, dt):
        for channels in self.tecs.values():
            for ch in channels:
                old = ch.temp
                if ch.on:
                    ch.ramp_target = ch.target
                    goal = relax(ch.temp, ch.target, self.time_constant, dt)
                    ch.temp = approach(ch.temp, goal, self.max_rate, dt)
                    # heat the Peltier element moves: leak to ambient plus warming/cooling
                    power = abs(self.conductance * (ch.temp - self.ambient)
                                + self.heat_capacity * (ch.temp - old) / dt)
                    ch.current = min(self.max_current, (power / self.resistance) ** 0.5)
                    ch.voltage = ch.current * self.resistance
                    if abs(ch.temp - ch.target) <= self.stable_band:
                        if ch.stable_since is None:
                            ch.stable_since = self.t
                    else:
                        ch.stable_since = None
                else:
                    ch.temp = relax(ch.temp, self.ambient, self.off_time_constant, dt)
                    ch.current = ch.voltage = 0.0
                    ch.stable_since = None

    def stability(self, ch):
        """1200: 0 regulation not active, 1 not stable, 2 stable"""
        if not ch.on:
            return 0
        if ch.stable_since is not None and self.t - ch.stable_since >= self.stable_time:
            return 2
        return 1

    # -- parameter access --
    def get(self, address, pid, inst):
        """value of parameter pid, instance inst; raises MeComError"""
        ch = self._channel(address, pid, inst)
        if pid == 1000:
            return ch.temp + (random.gauss(0, self.noise) if self.noise else 0.0)
        if pid == 1001:
            return self.ambient + 0.5 * ch.current * ch.voltage
        if pid == 1011:
            return ch.ramp_target
        if pid == 1020:
            return ch.current
        if pid == 1021:
            return ch.voltage
        if pid == 1200:
            return self.stability(ch)
        if pid == 2010:
            return ch.enable
        if pid == 3000:
            return ch.target
        if pid in ch.pid:
            return ch.pid[pid]
        channels = self.tecs[address]
        return {100: 1161, 101: 200, 102: self.serial[address], 103: 541, 105: 0, 108: 0,
                104: STATUS_RUN if any(c.on for c in channels) else STATUS_READY}[pid]

    def set(self, address, pid, inst, value):
        ch = self._channel(address, pid, inst)
        _, writable, limits, _ = PARAMETERS[pid]
        if not writable:
            raise MeComError(EER_PAR_NOT_WRITABLE)
        if limits and not limits[0] <= value <= limits[1]:
            raise MeComError(EER_PAR_OUT_OF_RANGE)
        if pid == 2010:
            ch.enable = int(value)
            if ch.on:
                ch.ramp_target = ch.temp
        elif pid == 3000:
            ch.target = value
        else:
            ch.pid[pid] = value

    def _channel(self, address, pid, inst):
        if pid not in PARAMETERS:
            raise MeComError(EER_PAR_NOT_AVAILABLE)
        channels = self.tecs[address]
        if not 1 <= inst <= len(channels):
            raise MeComError(EER_PAR_INST_NOT_AVAILABLE)
        return channels[inst - 1]

    # -- frames --
    def handle_frame(self, frame):
        """one request frame (without CR) -> reply frame (without CR), or None"""
        if len(frame) < 11 or frame[0] != '#':
            return None
        try:
            if int(frame[-4:], 16) != crc16(frame[:-4].encode('ascii')):
                return None  # bad CRC: the device stays silent
            address = int(frame[1:3], 16)
        except ValueError:
            return None
        if address not in self.tecs:
            return None  # nobody on the bus with that address
        head = '!' + frame[1:7]
        payload = frame[7:-4]
        with self.lock:
            self.advance()
            try:
                body = head + self._execute(address, payload)
            except MeComError as e:
                body = f'{head}+{e.code:02X}'
        return body + f'{crc16(body.encode("ascii")):04X}'

    def _execute(self, address, payload):
        try:
            if payload.startswith('?VR'):
                pid, inst = int(payload[3:7], 16), int(payload[7:9], 16)
                value = self.get(address, pid, inst)
                fmt = PARAMETERS[pid][0]
                raw = struct.pack('>f', value) if fmt == F else struct.pack('>i', int(value))
                return raw.hex().upper()
            if payload.startswith('VS'):
                pid, inst = int(payload[2:6], 16), int(payload[6:8], 16)
                if pid not in PARAMETERS:
                    raise MeComError(EER_PAR_NOT_AVAILABLE)
                raw = bytes.fromhex(payload[8:16])
                if len(raw) != 4:
                    raise MeComError(EER_FORMAT)
                fmt = PARAMETERS[pid][0]
                value = struct.unpack('>f' if fmt == F else '>i', raw)[0]
                self.set(address, pid, inst, value)
                return ''
        except ValueError:
            raise MeComError(EER_FORMAT) from None
        raise MeComError(EER_CMD_NOT_AVAILABLE)


class MeComError(Exception):
    def __init__(self, code):
        super().__init__(code)
        self.code = code


def mecom_protocol(model):
    """a LineProtocol for MeCom frames on one connection"""
    return LineProtocol(model.handle_frame, eol=b'\r', reply_eol=b'\r')


class MeComSim(SimServer):
    """Simulated Meerstetter TEC controllers, MeCom over TCP.

    Point the TEC modules' uri at tcp://127.0.0.1:<port>.
    """
    addresses = Property('MeCom addresses of the simulated TEC controllers',
                         ArrayOf(IntRange(1, 254), 1, 32), default=[6])
    channels = Property('channels per controller (MeCom instances 1..n)',
                        IntRange(1, 2), default=2)

    ambient = Parameter('ambient (heat sink) temperature', FloatRange(-20, 60, unit='degC'),
                        readonly=False, default=22.0)
    time_constant = Parameter('how fast the object temperature follows the target',
                              FloatRange(0.1, 3600, unit='s'), readonly=False, default=15.0)
    max_rate = Parameter('fastest temperature change the TEC manages',
                         FloatRange(0.001, 100, unit='K/s'), readonly=False, default=1.0)
    noise = Parameter('standard deviation of the object temperature reading',
                      FloatRange(0, 10, unit='K'), readonly=False, default=0.005)

    def create_model(self):
        return MeComModel(self.addresses, self.channels, self.ambient, self.time_constant,
                          self.max_rate, noise=self.noise)

    def create_protocol(self):
        return mecom_protocol(self.model)

    def _set(self, name, value):
        with self.model.lock:
            self.model.advance()
            setattr(self.model, name, value)
        return value

    def write_ambient(self, value):
        return self._set('ambient', value)

    def write_time_constant(self, value):
        return self._set('time_constant', value)

    def write_max_rate(self, value):
        return self._set('max_rate', value)

    def write_noise(self, value):
        return self._set('noise', value)


def main():
    parser = standalone_parser(__doc__.splitlines()[0], 50000)
    parser.add_argument('--address', type=int, action='append',
                        help='MeCom address of a TEC (repeat for more; default 6)')
    parser.add_argument('--ambient', type=float, default=22.0)
    args = parser.parse_args()
    model = MeComModel(args.address or [6], ambient=args.ambient, noise=0.005)
    serve_forever(lambda: mecom_protocol(model), args.host, args.port,
                  f'simulated MeCom TECs at addresses {sorted(model.tecs)}')


if __name__ == '__main__':
    main()
