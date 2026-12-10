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
"""Simulated Sensirion SFC5xxx mass flow controller (SHDLC over TCP).

Stands in for the controller behind its TCP serial server, so
:mod:`frappy_acns.sensirion` (``SensirionIO``, ``MassFlowSensor``,
``MassFlowController``) runs unchanged.

Frames (Sensirion SFC5xxx SHDLC Interface Reference V1.9)::

    request  7E | Adr CMD L  TxData        CHK | 7E
    reply    7E | Adr CMD State L RxData   CHK | 7E

CHK is the inverted low byte of the sum of the bytes between the 7E's.
0x7E, 0x7D, 0x11 and 0x13 inside a frame are sent as 0x7D, byte ^ 0x20.
State is 0 or an execution error code (0x01 wrong data length, 0x02 unknown
command, 0x04 parameter out of range, 0x22 checksum error, ...).

Commands: 0x00 setpoint (read: 1 byte scaling; write: scaling + float),
0x08 measured flow, 0xD2 device status, 0x40 calibration information
(memory size, and valid / gas / gas ID / unit / full scale of a location),
0x44 the loaded calibration (gas, gas ID, unit, full scale, thermal
conductivity), 0x45 load calibration (takes ``load_time``; the setpoint
goes to 0). Scaling 0 is normalised (fraction of full scale), 1 physical.

Model: the flow follows the setpoint with ``time_constant``, up to the full
scale of the loaded calibration. Without inlet gas pressure
(``gas_pressure = False``) the flow is 0 and the device state register has
bit 10, 'missing gas pressure'.

Standalone::

    python -m frappy_acns.sensirion_sim --port 4001
"""

import random
import struct
import time

from frappy.core import BoolType, FloatRange, Parameter
from frappy_acns.simserver import SimModel, SimServer, relax, serve_forever, standalone_parser

START = 0x7E
ESCAPE = 0x7D
STUFFED = {0x7E, 0x7D, 0x11, 0x13}

# execution error codes (sensirion.ErrorCode)
WRONG_DATA_LENGTH = 0x01
UNKNOWN_CMD = 0x02
PARAM_OUT_OF_RANGE = 0x04
CHECKSUM_ERROR = 0x22

MISSING_GAS_PRESSURE = 1 << 10   # device state register bit

#: unit code: prefix (x10^n), unit (1 standard litre), timebase (4 minute)
SLM = (0, 1, 4)

#: the device's calibration memory: None is an empty location
DEFAULT_CALIBRATIONS = [
    {'gas': 'N2', 'gas_ID': 8, 'fullscale': 5.0, 'unit': SLM, 'conductivity': 25970},
    {'gas': 'Ar', 'gas_ID': 1, 'fullscale': 7.0, 'unit': SLM, 'conductivity': 17740},
    None,
    {'gas': 'He', 'gas_ID': 2, 'fullscale': 25.0, 'unit': SLM, 'conductivity': 38800},
    {'gas': 'CO2', 'gas_ID': 25, 'fullscale': 3.5, 'unit': SLM, 'conductivity': 16620},
]


def checksum(content: bytes) -> int:
    return ~sum(content) & 0xFF


def stuff(content: bytes) -> bytes:
    out = bytearray()
    for b in content:
        if b in STUFFED:
            out += bytes([ESCAPE, b ^ 0x20])
        else:
            out.append(b)
    return bytes(out)


def unstuff(data: bytes) -> bytes:
    out = bytearray()
    escaped = False
    for b in data:
        if escaped:
            out.append(b ^ 0x20)
            escaped = False
        elif b == ESCAPE:
            escaped = True
        else:
            out.append(b)
    return bytes(out)


def miso_frame(address, command, state, data=b''):
    """a complete reply frame, start and stop included"""
    content = bytes([address, command, state, len(data)]) + data
    return bytes([START]) + stuff(content + bytes([checksum(content)])) + bytes([START])


class SensirionModel(SimModel):
    def __init__(self, calibrations=None, loaded=0, time_constant=0.5, noise=0.0,
                 load_time=0.3):
        super().__init__()
        self.calibrations = list(calibrations or DEFAULT_CALIBRATIONS)
        self.loaded = loaded
        self.setpoint = 0.0       # physical units of the loaded calibration
        self.flow = 0.0
        self.time_constant = time_constant
        self.noise = noise        # relative to full scale
        self.load_time = load_time
        self.gas_pressure = True

    @property
    def calibration(self):
        return self.calibrations[self.loaded]

    @property
    def fullscale(self):
        return self.calibration['fullscale']

    def step(self, dt):
        goal = self.setpoint if self.gas_pressure else 0.0
        self.flow = relax(self.flow, goal, self.time_constant, dt)

    def state_register(self):
        return 0 if self.gas_pressure else MISSING_GAS_PRESSURE

    def handle(self, request: bytes):
        """unstuffed MOSI content (Adr CMD L Data CHK) -> complete reply frame"""
        if len(request) < 4:
            return None
        address, command, length = request[0], request[1], request[2]
        if checksum(request[:-1]) != request[-1]:
            return miso_frame(address, command, CHECKSUM_ERROR)
        data = request[3:-1]
        if len(data) != length:
            return miso_frame(address, command, WRONG_DATA_LENGTH)
        with self.lock:
            self.advance()
            try:
                reply = self.execute(command, data)
            except ExecutionError as e:
                return miso_frame(address, command, e.code)
        if reply is LOAD_DELAY:  # loading a calibration takes a while
            time.sleep(self.load_time)
            reply = b''
        return miso_frame(address, command, 0, reply)

    def execute(self, command, data):
        if command == 0x00:  # setpoint
            if not data or data[0] not in (0, 1):
                raise ExecutionError(PARAM_OUT_OF_RANGE if data else WRONG_DATA_LENGTH)
            scale = 1.0 if data[0] == 1 else self.fullscale
            if len(data) == 1:
                return struct.pack('>f', self.setpoint / scale)
            if len(data) != 5:
                raise ExecutionError(WRONG_DATA_LENGTH)
            value = struct.unpack('>f', data[1:5])[0] * scale
            if not 0 <= value <= self.fullscale * 1.0001:
                raise ExecutionError(PARAM_OUT_OF_RANGE)
            self.setpoint = value
            return b''
        if command == 0x08:  # measured value
            if len(data) != 1 or data[0] not in (0, 1):
                raise ExecutionError(WRONG_DATA_LENGTH)
            flow = self.flow
            if self.noise and flow:
                flow = max(0.0, flow + random.gauss(0, self.noise * self.fullscale))
            return struct.pack('>f', flow if data[0] == 1 else flow / self.fullscale)
        if command == 0xD2:  # device status
            if len(data) != 1:
                raise ExecutionError(WRONG_DATA_LENGTH)
            return struct.pack('>IB', self.state_register(), 0)
        if command == 0x40:  # calibration information
            if data == b'\x00':
                return struct.pack('>I', len(self.calibrations))
            if len(data) != 5:
                raise ExecutionError(WRONG_DATA_LENGTH)
            location = struct.unpack('>I', data[1:])[0]
            if location >= len(self.calibrations):
                raise ExecutionError(PARAM_OUT_OF_RANGE)
            calibration = self.calibrations[location]
            if data[0] == 0x10:
                return bytes([calibration is not None])
            if calibration is None:
                raise ExecutionError(PARAM_OUT_OF_RANGE)
            return self.calibration_field(calibration, data[0])
        if command == 0x44:  # current calibration
            if len(data) != 1:
                raise ExecutionError(WRONG_DATA_LENGTH)
            return self.calibration_field(self.calibration, data[0])
        if command == 0x45:  # load calibration
            if len(data) != 4:
                raise ExecutionError(WRONG_DATA_LENGTH)
            location = struct.unpack('>I', data)[0]
            if location >= len(self.calibrations) or self.calibrations[location] is None:
                raise ExecutionError(PARAM_OUT_OF_RANGE)
            self.loaded = location
            self.setpoint = 0.0
            return LOAD_DELAY
        raise ExecutionError(UNKNOWN_CMD)

    @staticmethod
    def calibration_field(calibration, sub):
        if sub == 0x11:
            return calibration['gas'].encode() + b'\x00'
        if sub == 0x12:
            return struct.pack('>I', calibration['gas_ID'])
        if sub == 0x13:
            return struct.pack('>bBB', *calibration['unit'])
        if sub == 0x14:
            return struct.pack('>f', calibration['fullscale'])
        if sub == 0x17:
            return struct.pack('>H', calibration['conductivity'] & 0xFFFF)
        raise ExecutionError(PARAM_OUT_OF_RANGE)


LOAD_DELAY = object()


class ExecutionError(Exception):
    def __init__(self, code):
        super().__init__(code)
        self.code = code


class ShdlcProtocol:
    """splits the byte stream into 7E ... 7E frames"""

    def __init__(self, model):
        self.model = model
        self.buffer = b''

    def feed(self, data):
        self.buffer += data
        out = []
        while True:
            start = self.buffer.find(bytes([START]))
            if start < 0:
                self.buffer = b''
                break
            end = self.buffer.find(bytes([START]), start + 1)
            if end < 0:
                self.buffer = self.buffer[start:]
                break
            if end == start + 1:  # 7E 7E: the first was a stray stop byte
                self.buffer = self.buffer[end:]
                continue
            frame = self.buffer[start + 1:end]
            self.buffer = self.buffer[end + 1:]
            reply = self.model.handle(unstuff(frame))
            if reply:
                out.append(reply)
        return b''.join(out)


class SensirionSim(SimServer):
    """Simulated Sensirion SFC5xxx mass flow controller, SHDLC over TCP.

    Point the Sensirion io uri at tcp://127.0.0.1:<port>.
    """
    gas_pressure = Parameter('inlet gas pressure present. False: no flow, and the device '
                             "reports 'missing gas pressure'", BoolType(), readonly=False,
                             default=True)
    time_constant = Parameter('how fast the flow follows the setpoint', FloatRange(0, 600, unit='s'),
                              readonly=False, default=0.5)
    noise = Parameter('noise on the measured flow, as a fraction of full scale',
                      FloatRange(0, 0.1), readonly=False, default=0.0005)

    def create_model(self):
        return SensirionModel(time_constant=self.time_constant, noise=self.noise)

    def create_protocol(self):
        return ShdlcProtocol(self.model)

    def _set(self, name, value):
        with self.model.lock:
            self.model.advance()
            setattr(self.model, name, value)
        return value

    def write_gas_pressure(self, value):
        return self._set('gas_pressure', value)

    def write_time_constant(self, value):
        return self._set('time_constant', value)

    def write_noise(self, value):
        return self._set('noise', value)


def main():
    parser = standalone_parser(__doc__.splitlines()[0], 4001)
    args = parser.parse_args()
    model = SensirionModel(noise=0.0005)
    serve_forever(lambda: ShdlcProtocol(model), args.host, args.port,
                  'simulated Sensirion SFC5xxx')


if __name__ == '__main__':
    main()
