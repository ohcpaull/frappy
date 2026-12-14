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
"""Simulated Moxa MGate CANopen -> Modbus TCP gateway with Maxon EPOS4 drives.

Stands in for the tumbler's rotation drive(s). Speaks Modbus TCP, so
:class:`frappy_acns.modbusTCP.ModbusIO` and pyModbusTCP run unchanged, and the
register windows are the ones in :data:`frappy_acns.epos4.TAG_MAP`:

==========  ==========================================  =====================
offset      input registers (read, FC4)                 holding (write, FC6/16)
==========  ==========================================  =====================
0           statusword                                  controlword
1           controlword (readback)                      mode of operation
2           error code                                  target position (I32)
3           mode of operation display (in the HIGH byte)
4, 5        position actual (I32)                       target velocity (I32)
6, 7        position demand (I32)                       analog output A, mV (I32)
8, 9        velocity actual averaged (I32, rpm)
10, 11      velocity demand (I32, rpm)
12, 13      current actual averaged (I32, mA)
14          torque actual averaged (per mille)
==========  ==========================================  =====================

Each drive has its own pair of windows, at ``input_offset`` / ``holding_offset``
(the properties of the same name on the driver). Any address outside a window
answers Modbus exception 2, as the real gateway does.

The drive follows the CiA-402 state machine (shutdown 0x06, switch on 0x07,
enable operation 0x0F, disable voltage 0x00, quick stop 0x02, fault reset
0x80). In Cyclic Synchronous Velocity (mode 9) the analog output sets the
speed, as wired on the tumbler: ``(mV / 1000 - zero_voltage) * rpm_per_volt``.
The measured speed follows that at ``accel`` rpm/s, times ``gain`` (an
analog calibration error, 1.0 = none). Other modes are accepted but do not
move the motor.

Assumptions not checked on hardware (see WORKLOG 5.8):

- The mode of operation is written to the low byte of its holding register
  and read back in the high byte of input register 3, as the driver expects.
- When the 'Drive enable' interlock (the shroud) opens, the drive drops to
  switch on disabled and ignores controlwords. When it closes again while
  the controlword is still 0x0F, the drive enables again by itself.

Simulation controls (on :class:`EPOS4GatewaySim`): ``interlock_open``,
``gain``, ``accel``, ``noise``, ``drop_voltage_writes`` (the gateway
acknowledges analog output writes that never reach the drive), and the
command ``inject_fault``.

Standalone::

    python -m frappy_acns.epos4_sim --port 1502
"""

import random

from frappy.core import ArrayOf, BoolType, Command, FloatRange, IntRange, \
    Parameter, Property, TupleOf
from frappy_acns.simserver import ModbusError, ModbusTcpProtocol, SimModel, \
    SimServer, approach, serve_forever, standalone_parser

# CiA-402 statusword state bits (low byte)
NOT_READY, SOD, RTSO, SO, OE, QSA, FRA, FAULT = 0x00, 0x40, 0x21, 0x23, 0x27, 0x07, 0x0F, 0x08
VOLTAGE_ENABLED = 0x0010
WARNING = 0x0080
REMOTE = 0x0200
TARGET_REACHED = 0x0400

CSV = 9
INPUT_WINDOW = 15
HOLDING_WINDOW = 8


def split32(value):
    value = int(value) & 0xFFFFFFFF
    return [value >> 16, value & 0xFFFF]


def join32(hi, lo):
    value = (hi << 16) | lo
    return value - 0x100000000 if value & 0x80000000 else value


class Drive:
    """One EPOS4 behind the gateway."""

    def __init__(self, input_offset=0, holding_offset=0):
        self.input_offset = input_offset
        self.holding_offset = holding_offset
        self.state = SOD
        self.holding = [0] * HOLDING_WINDOW     # what the gateway last wrote
        self.mode = 0                           # 0x6061 modes of operation display
        self.speed = 0.0                        # rpm
        self.position = 0.0                     # encoder counts
        self.current = 0.0                      # mA
        self.error_code = 0
        self.interlock_open = False

    @property
    def controlword(self):
        return self.holding[0]

    @property
    def analog_mv(self):
        return join32(*self.holding[6:8])

    def statusword(self, at_speed):
        word = self.state | REMOTE
        if self.state != NOT_READY:
            word |= VOLTAGE_ENABLED
        if self.state == OE and at_speed:
            word |= TARGET_REACHED
        return word

    def write_controlword(self, cw, previous):
        """CiA-402 transitions"""
        if self.state in (FAULT, FRA):
            if cw & 0x80 and not previous & 0x80:  # rising edge of fault reset
                self.state = SOD
                self.error_code = 0
            return
        if self.interlock_open:
            return  # power stage disabled by the 'Drive enable' input
        if not cw & 0x02:                       # disable voltage
            self.state = SOD
        elif not cw & 0x04:                     # quick stop
            self.state = QSA if self.state == OE else SOD
        elif cw & 0x0F == 0x06:                 # shutdown
            if self.state in (SOD, SO, OE):
                self.state = RTSO
        elif cw & 0x0F == 0x07:                 # switch on / disable operation
            if self.state in (RTSO, OE):
                self.state = SO
        elif cw & 0x0F == 0x0F:                 # enable operation
            # from RTSO this is 'Switch on & Enable operation' (transitions 3+4)
            if self.state in (RTSO, SO, QSA):
                self.state = OE

    def set_interlock(self, open_):
        self.interlock_open = open_
        if open_:
            if self.state not in (FAULT, FRA):
                self.state = SOD
        elif self.state == SOD and self.controlword & 0x0F == 0x0F:
            self.state = OE  # assumption: re-enables by itself, see module doc

    def fault(self, code):
        self.state = FAULT
        self.error_code = code

    def power_lost(self):
        """Drive and gateway rebooted: Switch on disabled, nothing written yet.
        The motor has run down; the interlock (a physical input) is kept."""
        self.state = SOD
        self.holding = [0] * HOLDING_WINDOW
        self.mode = 0
        self.speed = 0.0
        self.current = 0.0
        self.error_code = 0


class GatewayModel(SimModel):
    """The gateway and its drives, as Modbus register windows."""

    def __init__(self, drives=((0, 0),), zero_voltage=1.0, rpm_per_volt=1000.0,
                 accel=400.0, gain=1.0, noise=0.0, counts_per_turn=4096):
        super().__init__()
        self.drives = [Drive(i, h) for i, h in drives]
        self.zero_voltage = zero_voltage
        self.rpm_per_volt = rpm_per_volt
        self.accel = accel                  # rpm/s, also the quick stop deceleration
        self.coast = 200.0                  # rpm/s, with the power stage off
        self.gain = gain
        self.noise = noise
        self.counts_per_turn = counts_per_turn
        self.drop_voltage_writes = False

    def demand(self, drive):
        """velocity demand (rpm) the drive works towards"""
        if drive.state != OE or drive.mode != CSV:
            return 0.0
        return (drive.analog_mv / 1000.0 - self.zero_voltage) * self.rpm_per_volt

    def step(self, dt):
        for d in self.drives:
            old = d.speed
            if d.state in (OE, QSA):
                d.speed = approach(d.speed, self.demand(d) * self.gain, self.accel, dt)
            else:
                d.speed = approach(d.speed, 0.0, self.coast, dt)
            d.position += d.speed / 60.0 * self.counts_per_turn * dt
            accel = abs(d.speed - old) / dt
            d.current = (150.0 + 0.3 * abs(d.speed) + 0.5 * accel) if d.state in (OE, QSA) else 0.0

    # -- register windows --
    def _find(self, address, holding):
        for d in self.drives:
            base = d.holding_offset if holding else d.input_offset
            size = HOLDING_WINDOW if holding else INPUT_WINDOW
            if base <= address < base + size:
                return d, address - base
        raise ModbusError(ModbusError.ILLEGAL_DATA_ADDRESS)

    def _input(self, d, index):
        demand = self.demand(d)
        speed = d.speed + (random.uniform(-self.noise, self.noise) if self.noise and d.speed else 0.0)
        values = [d.statusword(abs(d.speed - demand * self.gain) < 1.0), d.controlword,
                  d.error_code, (d.mode & 0xFF) << 8,
                  *split32(round(d.position)), *split32(round(d.position)),
                  *split32(round(speed)), *split32(round(demand)),
                  *split32(round(d.current)), min(1000, int(d.current / 3))]
        return values[index]

    def read_input_registers(self, address, count):
        with self.lock:
            self.advance()
            result = []
            for a in range(address, address + count):
                d, index = self._find(a, holding=False)
                result.append(self._input(d, index))
            return result

    def read_holding_registers(self, address, count):
        with self.lock:
            result = []
            for a in range(address, address + count):
                d, index = self._find(a, holding=True)
                result.append(d.holding[index])
            return result

    def write_registers(self, address, values):
        with self.lock:
            self.advance()
            targets = [self._find(a, holding=True) for a in range(address, address + len(values))]
            for (d, index), value in zip(targets, values):
                if index in (6, 7) and self.drop_voltage_writes:
                    continue  # acknowledged, but never reaches the drive
                previous = d.holding[index]
                d.holding[index] = value
                if index == 0:
                    d.write_controlword(value, previous)
                elif index == 1:
                    d.mode = value & 0xFF

    # -- simulation controls --
    def set_interlock(self, open_):
        with self.lock:
            self.advance()
            for d in self.drives:
                d.set_interlock(open_)

    def power_lost(self):
        with self.lock:
            self.advance()
            for drive in self.drives:
                drive.power_lost()

    def inject_fault(self, code, drive=0):
        with self.lock:
            self.advance()
            self.drives[drive].fault(code)


class EPOS4GatewaySim(SimServer):
    """Simulated Moxa CANopen -> Modbus TCP gateway with EPOS4 drives.

    Point the ModbusIO uri at tcp://127.0.0.1:<port>.
    """
    drives = Property('(input_offset, holding_offset) of each drive behind the gateway',
                      ArrayOf(TupleOf(IntRange(0, 0xFFFF), IntRange(0, 0xFFFF)), 1, 16),
                      default=[(0, 0)])
    zero_speed_voltage = Property('analog voltage for 0 rpm', FloatRange(), default=1.0)
    rpm_per_volt = Property('motor rpm per volt above zero_speed_voltage', FloatRange(), default=1000.0)

    interlock_open = Parameter("'Drive enable' interlock open (shroud off): the drives "
                               "drop to switch on disabled", BoolType(), readonly=False, default=False)
    gain = Parameter('measured speed / commanded speed (analog calibration error)',
                     FloatRange(0, 2), readonly=False, default=1.0)
    accel = Parameter('acceleration of the motor', FloatRange(1, 100000, unit='rpm/s'),
                      readonly=False, default=400.0)
    noise = Parameter('noise on the measured speed', FloatRange(0, 1000, unit='rpm'),
                      readonly=False, default=2.0)
    drop_voltage_writes = Parameter('the gateway acknowledges analog output writes, '
                                    'but they never reach the drive',
                                    BoolType(), readonly=False, default=False)

    def create_model(self):
        return GatewayModel(self.drives, self.zero_speed_voltage, self.rpm_per_volt,
                            self.accel, self.gain, self.noise)

    def create_protocol(self):
        return ModbusTcpProtocol(self.model)

    def _set(self, name, value):
        with self.model.lock:
            self.model.advance()
            setattr(self.model, name, value)
        return value

    def write_interlock_open(self, value):
        self.model.set_interlock(value)
        return value

    def write_gain(self, value):
        return self._set('gain', value)

    def write_accel(self, value):
        return self._set('accel', value)

    def write_noise(self, value):
        return self._set('noise', value)

    def write_drop_voltage_writes(self, value):
        return self._set('drop_voltage_writes', value)

    @Command(IntRange(1, 0xFFFF))
    def inject_fault(self, error_code):
        """put the first drive into FAULT with this error code (e.g. 0x8611
        following error); reset_fault on the drive module clears it"""
        self.model.inject_fault(error_code)


def main():
    parser = standalone_parser(__doc__.splitlines()[0], 1502)
    parser.add_argument('--drive', action='append', metavar='INPUT_OFFSET,HOLDING_OFFSET',
                        help='register windows of a drive (repeat for more; default 0,0)')
    args = parser.parse_args()
    drives = [tuple(int(x) for x in d.split(',')) for d in args.drive or ['0,0']]
    model = GatewayModel(drives, noise=2.0)
    serve_forever(lambda: ModbusTcpProtocol(model), args.host, args.port,
                  f'simulated EPOS4 gateway with drives at {drives}')


if __name__ == '__main__':
    main()
