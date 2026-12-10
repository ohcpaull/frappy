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
"""Simulated West 4100 furnace controller (Modbus TCP).

Stands in for the blue furnace's controller, so
:class:`frappy_acns.furnace.West4100` and :class:`~frappy_acns.modbusTCP.ModbusIO`
run unchanged. Registers, as the driver reads them (FC4; FC3 gives the same):

====  ==================================  =========================
addr  meaning                             unit
====  ==================================  =========================
1     process variable (temperature)      degC, integer
2     setpoint (writable, FC6/FC16)       degC, integer
3     output power                        %, integer
21    working (ramping) setpoint          degC, integer
====  ==================================  =========================

Other addresses answer Modbus exception 2. The register map comes from the
driver, not from a West manual: check it against the real controller.

Model: the working setpoint moves towards the setpoint at ``ramp_rate``
(0: jumps). A proportional controller with feed-forward drives the heater
(0..100 %); the furnace loses heat to ``ambient`` and reaches ``max_temp``
at full power, with time constant ``time_constant``.

Simulation controls (on :class:`FurnaceSim`): ``setpoint`` (the driver itself
cannot write one), ``ramp_rate``, ``ambient``, ``time_constant``.

Standalone::

    python -m frappy_acns.furnace_sim --port 1503
"""

from frappy.core import FloatRange, Parameter
from frappy_acns.simserver import ModbusError, ModbusTcpProtocol, SimModel, \
    SimServer, approach, serve_forever, standalone_parser

PV, SP, POWER, WSP = 1, 2, 3, 21


class FurnaceModel(SimModel):
    def __init__(self, ambient=22.0, setpoint=22.0, ramp_rate=10.0, time_constant=120.0,
                 max_temp=1200.0, gain=0.5):
        super().__init__()
        self.ambient = ambient
        self.temp = ambient
        self.setpoint = setpoint
        self.working_setpoint = ambient
        self.ramp_rate = ramp_rate          # degC/min, 0: no ramp
        self.time_constant = time_constant  # s
        self.max_temp = max_temp            # degC at 100 % power
        self.gain = gain                    # % per degC of error
        self.power = 0.0                    # %

    def step(self, dt):
        if self.ramp_rate > 0:
            self.working_setpoint = approach(self.working_setpoint, self.setpoint,
                                             self.ramp_rate / 60.0, dt)
        else:
            self.working_setpoint = self.setpoint
        span = self.max_temp - self.ambient
        hold = 100.0 * (self.working_setpoint - self.ambient) / span   # feed-forward
        self.power = min(100.0, max(0.0, hold + self.gain * (self.working_setpoint - self.temp)))
        equilibrium = self.ambient + span * self.power / 100.0
        self.temp += (equilibrium - self.temp) * min(1.0, dt / self.time_constant)

    def registers(self):
        return {PV: round(self.temp), SP: round(self.setpoint), POWER: round(self.power),
                WSP: round(self.working_setpoint)}

    def read_input_registers(self, address, count):
        with self.lock:
            self.advance()
            regs = self.registers()
            try:
                return [regs[a] & 0xFFFF for a in range(address, address + count)]
            except KeyError:
                raise ModbusError(ModbusError.ILLEGAL_DATA_ADDRESS) from None

    read_holding_registers = read_input_registers

    def write_registers(self, address, values):
        with self.lock:
            self.advance()
            if address != SP or len(values) != 1:
                raise ModbusError(ModbusError.ILLEGAL_DATA_ADDRESS)
            if values[0] > self.max_temp:
                raise ModbusError(ModbusError.ILLEGAL_DATA_VALUE)
            self.setpoint = values[0]


class FurnaceSim(SimServer):
    """Simulated West 4100 furnace controller, Modbus TCP.

    Point the furnace module's uri at tcp://127.0.0.1:<port>.
    """
    setpoint = Parameter('furnace setpoint (the West4100 driver cannot write one)',
                         FloatRange(0, 1200, unit='degC'), readonly=False, default=22.0)
    ramp_rate = Parameter('setpoint ramp, 0: no ramp', FloatRange(0, 1000, unit='degC/min'),
                          readonly=False, default=10.0)
    ambient = Parameter('room temperature', FloatRange(-20, 60, unit='degC'),
                        readonly=False, default=22.0)
    time_constant = Parameter('thermal time constant of the furnace',
                              FloatRange(0.1, 36000, unit='s'), readonly=False, default=120.0)

    def create_model(self):
        return FurnaceModel(self.ambient, self.setpoint, self.ramp_rate, self.time_constant)

    def create_protocol(self):
        return ModbusTcpProtocol(self.model)

    def _set(self, name, value):
        with self.model.lock:
            self.model.advance()
            setattr(self.model, name, value)
        return value

    def read_setpoint(self):
        return self.model.setpoint

    def write_setpoint(self, value):
        return self._set('setpoint', round(value))

    def write_ramp_rate(self, value):
        return self._set('ramp_rate', value)

    def write_ambient(self, value):
        return self._set('ambient', value)

    def write_time_constant(self, value):
        return self._set('time_constant', value)


def main():
    parser = standalone_parser(__doc__.splitlines()[0], 1503)
    parser.add_argument('--setpoint', type=float, default=22.0)
    args = parser.parse_args()
    model = FurnaceModel(setpoint=args.setpoint)
    serve_forever(lambda: ModbusTcpProtocol(model), args.host, args.port,
                  'simulated West 4100 furnace controller')


if __name__ == '__main__':
    main()
