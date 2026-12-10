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
"""Simulated Oxford Instruments Mercury iTC and IPS (SCPI-like text protocol).

Stands in for the Mercury iTC temperature controllers of AVM-1 and CF-10 and
for the AVM-1 magnet's Mercury IPS, so :mod:`frappy_psi.mercury` and
:mod:`frappy_psi.ips_mercury` run unchanged, including their IO class.

Protocol, one line each way (LF)::

    *IDN?                              IDN:OXFORD INSTRUMENTS:MERCURY ITC:...
    READ:DEV:DB6.T1:TEMP:SIG:TEMP      STAT:DEV:DB6.T1:TEMP:SIG:TEMP:4.2000K
    READ:DEV:DB6.T1:TEMP:LOOP:P:I:D    STAT:DEV:DB6.T1:TEMP:LOOP:P:5.0:I:1.0:D:0.0
    SET:DEV:DB6.T1:TEMP:LOOP:TSET:10   STAT:SET:DEV:DB6.T1:TEMP:LOOP:TSET:10:VALID

A board (slot) exists as soon as it is addressed, with its kind taken from its
name, as on the real instrument: ``.T`` TEMP, ``.H`` HTR, ``.P`` PRES, ``.V`` or
``.G`` AUX (gas valve), and ``GRP*`` / ``PSU*`` the IPS power supply. Addressing
a slot as the wrong kind, or an unknown item, answers ``...:INVALID``, as the
real Mercury does (the driver then reports an invalid reply).

The parts of the tree that are simulated:

- TEMP: ``SIG:TEMP|RES``; ``LOOP:ENAB|TSET|RENA|RSET|P|I|D|PIDT|HTR``.
  With the loop enabled the controller holds the (ramped) setpoint, up to the
  heater's power limit; otherwise the heater's own voltage heats. The stage
  loses heat to its base temperature. TSET reads back the ramping setpoint
  while a ramp runs (RENA ON), which is what the driver watches.
- HTR: ``SIG:VOLT|CURR|POWR``, ``RES``, ``VLIM``. Setting VOLT switches the loop
  that uses the heater to manual, as the real controller does.
- PRES: ``SIG:PRES``; ``LOOP:FAUT|PRST|FSET|P|I|D|PIDT``. With a valve linked,
  the pressure follows the valve opening; FAUT ON regulates the valve to PRST,
  FAUT OFF drives it to FSET. Without one it is a plain gauge.
- AUX: ``SIG:PERC`` (valve opening).
- PSU (IPS): ``SIG:VOLT|CURR|PCUR|CSET|FSET|RCST|RFST|FLD|PFLD|RCUR|RFLD|SWHT|SWHN``,
  ``ACTN``, ``ATOB``, ``IND``, ``STAT``, ``SWONT``, ``SWOFT``, as in the
  MercuryiPS manual. Starts clamped, switch heater off, magnet persistent.
  The switch heater, its open/close times, the refused ramps while the switch
  changes, the drop back to HOLD after a ramp and a quench are modelled as on
  the real supply: see :class:`PsuBoard`.

Which heater a temperature loop drives, which valve a pressure loop moves and
the base temperatures are set with the ``loops``, ``valves``, ``bases`` and
``pressures`` properties of :class:`MercurySim`.

Standalone::

    python -m frappy_acns.mercury_sim --port 7020 [--ips]
"""

import json
import math
import random

from frappy.core import ArrayOf, Command, EnumType, FloatRange, Parameter, Property, StringType
from frappy.errors import BadValueError
from frappy.datatypes import ValueType
from frappy_acns.simserver import LineProtocol, SimModel, SimServer, approach, relax, \
    serve_forever, standalone_parser


def fmt(value, unit=''):
    if isinstance(value, str):
        return value
    if math.isinf(value):
        return 'inf'  # no unit: the driver compares a ramp of 'inf' as text
    return f'{value:.4f}{unit}'


def on_off(value):
    return 'ON' if value else 'OFF'


def parse_on_off(text):
    if text not in ('ON', 'OFF'):
        raise ValueError(text)
    return text == 'ON'


def parse_float(text):
    """value as sent by the driver, possibly with a unit"""
    text = text.strip()
    if text.lower().startswith('inf'):
        return math.inf
    i = len(text)
    while i and not (text[i - 1].isdigit() or text[i - 1] == '.'):
        i -= 1
    return float(text[:i])


class Item:
    """one leaf of the tree: getter, and setter (None: read only)"""

    def __init__(self, get, set_=None):
        self.get = get
        self.set = set_


class Board:
    kind = ''

    def __init__(self, model, slot):
        self.model = model
        self.slot = slot

    def tree(self):
        """nested dict of Item"""
        raise NotImplementedError

    def step(self, dt):
        pass


class TempBoard(Board):
    kind = 'TEMP'
    conductance = 0.05      # W/K to the base temperature
    heat_capacity = 1.0     # J/K
    control_time = 8.0      # s, closed loop response

    def __init__(self, model, slot):
        super().__init__(model, slot)
        self.base = model.bases.get(slot, 4.0)
        self.temp = self.base
        self.enable = False
        self.target = self.base
        self.setpoint = self.base   # the ramping setpoint
        self.ramp_enable = False
        self.ramp = 1.0             # K/min
        self.pid = {'P': 20.0, 'I': 5.0, 'D': 0.0}
        self.pid_table = False
        self.heater = model.loops.get(slot)

    def heater_board(self):
        return self.model.board(self.heater, HtrBoard) if self.heater else None

    def set_enable(self, value):
        self.enable = value
        if value:
            self.setpoint = self.temp if self.ramp_enable else self.target

    def set_target(self, value):
        self.target = value
        if not self.ramp_enable or not self.enable:
            self.setpoint = value

    def set_ramp_enable(self, value):
        self.ramp_enable = value
        if value:
            self.setpoint = self.temp
        else:
            self.setpoint = self.target

    def resistance(self):
        return 10.0 + 1000.0 * math.exp(-self.temp / 30.0)

    def tree(self):
        return {
            'SIG': {'TEMP': Item(lambda: fmt(self.temp + self.model.noise(0.0005 * self.temp), 'K')),
                    'RES': Item(lambda: fmt(self.resistance(), 'O'))},
            'LOOP': {
                'ENAB': Item(lambda: on_off(self.enable), lambda v: self.set_enable(parse_on_off(v))),
                'TSET': Item(lambda: fmt(self.setpoint if self.ramp_enable and self.enable else self.target, 'K'),
                             lambda v: self.set_target(parse_float(v))),
                'RENA': Item(lambda: on_off(self.ramp_enable),
                             lambda v: self.set_ramp_enable(parse_on_off(v))),
                'RSET': Item(lambda: fmt(self.ramp, 'K/m'),
                             lambda v: setattr(self, 'ramp', parse_float(v))),
                'PIDT': Item(lambda: on_off(self.pid_table),
                             lambda v: setattr(self, 'pid_table', parse_on_off(v))),
                'HTR': Item(lambda: self.heater or 'None'),
                **{k: Item(lambda k=k: fmt(self.pid[k]), lambda v, k=k: self.pid.__setitem__(k, parse_float(v)))
                   for k in 'PID'},
            },
        }

    def step(self, dt):
        heater = self.heater_board()
        power = 0.0
        if heater:
            if self.enable:
                if self.ramp_enable and not math.isinf(self.ramp):
                    self.setpoint = approach(self.setpoint, self.target, self.ramp / 60.0, dt)
                else:
                    self.setpoint = self.target
                want = (self.conductance * (self.setpoint - self.base)
                        + self.heat_capacity * (self.setpoint - self.temp) / self.control_time)
                heater.set_power(want)
            power = heater.power()
        self.temp += (power - self.conductance * (self.temp - self.base)) / self.heat_capacity * dt
        self.temp = max(self.temp, 0.3 * self.base)


class HtrBoard(Board):
    kind = 'HTR'

    def __init__(self, model, slot):
        super().__init__(model, slot)
        self.res = 40.0     # Ohm
        self.vlim = 40.0    # V -> 40 W
        self.volt = 0.0

    def power(self):
        return self.volt ** 2 / self.res

    def set_power(self, watts):
        self.volt = min(self.vlim, math.sqrt(max(0.0, watts) * self.res))

    def set_volt(self, value):
        # a manual heater voltage switches the loop using this heater to manual
        for board in self.model.boards.values():
            if isinstance(board, TempBoard) and board.heater == self.slot:
                board.enable = False
        self.volt = min(self.vlim, max(0.0, value))

    def tree(self):
        return {
            'SIG': {'VOLT': Item(lambda: fmt(self.volt, 'V'), lambda v: self.set_volt(parse_float(v))),
                    'CURR': Item(lambda: fmt(self.volt / self.res, 'A')),
                    'POWR': Item(lambda: fmt(self.power(), 'W'))},
            'RES': Item(lambda: fmt(self.res, 'O'), lambda v: setattr(self, 'res', max(10.0, parse_float(v)))),
            'VLIM': Item(lambda: fmt(self.vlim, 'V'), lambda v: setattr(self, 'vlim', parse_float(v))),
        }


class PresBoard(Board):
    kind = 'PRES'
    response_time = 3.0     # s, pressure following the valve
    min_pressure = 1.0      # mbar, valve closed
    max_pressure = 30.0     # mbar, valve open
    valve_speed = 10.0      # %/s
    auto_gain = 2.0         # %/s per mbar

    def __init__(self, model, slot):
        super().__init__(model, slot)
        self.valve = model.valves.get(slot)
        fixed = model.pressures.get(slot)
        self.pressure = fixed if fixed is not None else (self.min_pressure if self.valve else 1000.0)
        self.auto = False
        self.setpoint = 5.0         # PRST, mbar
        self.flow_set = 0.0         # FSET, %
        self.pid = {'P': 1.0, 'I': 1.0, 'D': 0.0}
        self.pid_table = False

    def valve_board(self):
        return self.model.board(self.valve, AuxBoard) if self.valve else None

    def tree(self):
        return {
            'SIG': {'PRES': Item(lambda: fmt(self.pressure + self.model.noise(0.001 * self.pressure), 'mB'))},
            'LOOP': {
                'FAUT': Item(lambda: on_off(self.auto), lambda v: setattr(self, 'auto', parse_on_off(v))),
                'PRST': Item(lambda: fmt(self.setpoint, 'mB'), lambda v: setattr(self, 'setpoint', parse_float(v))),
                'FSET': Item(lambda: fmt(self.flow_set, '%'), lambda v: self.set_flow(parse_float(v))),
                'PIDT': Item(lambda: on_off(self.pid_table),
                             lambda v: setattr(self, 'pid_table', parse_on_off(v))),
                **{k: Item(lambda k=k: fmt(self.pid[k]), lambda v, k=k: self.pid.__setitem__(k, parse_float(v)))
                   for k in 'PID'},
            },
        }

    def set_flow(self, value):
        if not 0 <= value <= 100:
            raise ValueError(value)
        self.flow_set = value

    def step(self, dt):
        valve = self.valve_board()
        if not valve:
            return
        if self.auto:
            valve.perc += self.auto_gain * (self.setpoint - self.pressure) * dt
            valve.perc = min(100.0, max(0.0, valve.perc))
        else:
            valve.perc = approach(valve.perc, self.flow_set, self.valve_speed, dt)
        goal = self.min_pressure + (self.max_pressure - self.min_pressure) * valve.perc / 100.0
        self.pressure = relax(self.pressure, goal, self.response_time, dt)


class AuxBoard(Board):
    kind = 'AUX'

    def __init__(self, model, slot):
        super().__init__(model, slot)
        self.perc = 0.0

    def tree(self):
        return {'SIG': {'PERC': Item(lambda: fmt(self.perc, '%'))}}


ACTIONS = ('HOLD', 'RTOS', 'RTOZ', 'CLMP')
CURRENT_EPSILON = 0.1   # A: output and magnet current 'match' (manual 4.4.20, typically 100 mA)
STAT_QUENCH = 0x100     # PSU STAT bit 'Quench detected'
QUENCH_CLAMP_DELAY = 20.0  # s below 1 A after a quench, then clamp and heater off (manual 4.1)
EPS = 1e-9  # s: physics steps add up time in floats


class PsuBoard(Board):
    """The magnet power supply group (GRPZ) of a Mercury iPS, with a persistent switch.

    Currents are kept in A; fields are current / ATOB. Behaviour as in the
    MercuryiPS Operator's Manual (Issue 18, 2017) unless marked *assumed*:

    - Power-up: the output is clamped (ACTN CLMP). Only HOLD unclamps it; RTOS
      and RTOZ are refused while clamped (*assumed*: answered INVALID).
    - RTOS / RTOZ ramp the output current to CSET or zero at RCST/RFST, then
      hold it there: ACTN stays RTOS / RTOZ (the 'drop back into Hold' of the
      manual is the sweep status 'At rest (Hold)', not the activity; legacy
      X command, section 11.4.2.3). RCUR/RFLD give the rate actually used.
    - CLMP is only accepted with the output below 1 A (legacy A command).
    - SWHT ON is checked: it is refused (INVALID, *assumed*) unless the output
      current matches the magnet's persistent current within 0.1 A. SWHN does
      the same without the check.
    - The switch opens SWONT ms after the heater goes on and closes SWOFT ms
      after it goes off. The magnet must not be ramped meanwhile: RTOS and RTOZ
      are refused during these times (INVALID, *assumed*; the PSI driver
      handles a refusal reported either way).
    - SWHT reads back the new state only ``switch_delay`` after it was set
      (*assumed* length: the PSI driver allows for up to 10 s).
    - With the switch open the magnet current follows the output; with it
      closed the magnet stays persistent at PCUR/PFLD.
    - quench(): output and magnet current drop to zero and STAT bit 0x100 is
      set. 20 s later the output is clamped and the heater turned off. HOLD
      clears the quench.
    - Power loss: clamped and heater off on power-up. A persistent magnet keeps
      its field; a driven one (switch open) is discharged (*assumed*).
    """
    kind = 'PSU'

    def __init__(self, model, slot):
        super().__init__(model, slot)
        self.atob = model.atob                                # A/T
        self.inductance = 10.0                                # H (IND)
        self.current = 0.0                                    # output (leads), A
        self.magnet = model.persistent_field * self.atob      # magnet, A
        self.cset = 0.0                                       # target current, A
        self.rate = model.field_ramp * self.atob              # target rate, A/min
        self.working_rate = 0.0                               # rate used, A/min
        self.action = 'CLMP'
        self.heater = False
        self.heater_before = False      # reported until switch_delay has passed
        self.heater_changed = -math.inf
        self.switch_open = False
        self.switch_on_ms = model.switch_ms
        self.switch_off_ms = model.switch_ms
        self.status = 0
        self.quench_low_since = None

    # ---- state
    def field(self, amps):
        return fmt(amps / self.atob, 'T')

    def reported_heater(self):
        if self.model.t - self.heater_changed < self.model.switch_delay:
            return self.heater_before
        return self.heater

    def switch_changing(self):
        wait_ms = self.switch_on_ms if self.heater else self.switch_off_ms
        return self.model.t - self.heater_changed < wait_ms / 1000

    def voltage(self):
        if not self.switch_open:
            return 0.0
        return self.inductance * self.working_rate / 60.0

    # ---- settings
    def set_action(self, value):
        if value not in ACTIONS:
            raise ValueError(value)
        if value in ('RTOS', 'RTOZ') and (self.action == 'CLMP' or self.status & STAT_QUENCH
                                          or self.switch_changing()):
            raise ValueError(f'{value} refused')
        if value == 'CLMP' and abs(self.current) >= 1.0:
            raise ValueError('output not below 1 A')
        if value == 'HOLD':
            self.status &= ~STAT_QUENCH
            self.quench_low_since = None
        self.action = value

    def set_heater(self, value, checked):
        on = parse_on_off(value)
        if on == self.heater:
            return  # no new switch time
        if on and abs(self.current - self.magnet) > CURRENT_EPSILON:
            if checked:
                raise ValueError('output and magnet current do not match')
            self.model.warnings.append(
                f'{self.slot}: switch heater forced on with the output at {self.current:g} A, '
                f'magnet at {self.magnet:g} A')
        self.heater_before = self.reported_heater()
        self.heater = on
        self.heater_changed = self.model.t

    def set_cset(self, value):
        amps = parse_float(value)
        if self.model.max_field and abs(amps) > self.model.max_field * self.atob:
            raise ValueError(value)
        self.cset = amps

    def set_fset(self, value):
        self.set_cset(str(parse_float(value) * self.atob))

    def set_rcst(self, value):
        self.rate = abs(parse_float(value))

    def set_rfst(self, value):
        self.rate = abs(parse_float(value)) * self.atob

    def set_atob(self, value):
        atob = parse_float(value)
        if not 0 < atob <= 1000:
            raise ValueError(value)
        self.atob = atob

    def set_ms(self, name, value):
        ms = parse_float(value)
        if not 0 <= ms <= 60000:
            raise ValueError(value)
        setattr(self, name, ms)

    def tree(self):
        return {
            'SIG': {'VOLT': Item(lambda: fmt(self.voltage(), 'V')),
                    'CURR': Item(lambda: fmt(self.current, 'A')),
                    'PCUR': Item(lambda: fmt(self.magnet, 'A')),
                    'CSET': Item(lambda: fmt(self.cset, 'A'), self.set_cset),
                    'FSET': Item(lambda: self.field(self.cset), self.set_fset),
                    'RCST': Item(lambda: fmt(self.rate, 'A/m'), self.set_rcst),
                    'RFST': Item(lambda: fmt(self.rate / self.atob, 'T/m'), self.set_rfst),
                    'FLD': Item(lambda: self.field(self.current)),
                    'PFLD': Item(lambda: self.field(self.magnet)),
                    'RCUR': Item(lambda: fmt(self.working_rate, 'A/m')),
                    'RFLD': Item(lambda: fmt(self.working_rate / self.atob, 'T/m')),
                    'SWHT': Item(lambda: on_off(self.reported_heater()),
                                 lambda v: self.set_heater(v, checked=True)),
                    'SWHN': Item(lambda: on_off(self.reported_heater()),
                                 lambda v: self.set_heater(v, checked=False))},
            'ACTN': Item(lambda: self.action, self.set_action),
            'ATOB': Item(lambda: fmt(self.atob, 'A/T'), self.set_atob),
            'IND': Item(lambda: fmt(self.inductance, 'H')),
            'STAT': Item(lambda: f'{self.status:08x}'),
            'SWONT': Item(lambda: fmt(self.switch_on_ms, 'ms'), lambda v: self.set_ms('switch_on_ms', v)),
            'SWOFT': Item(lambda: fmt(self.switch_off_ms, 'ms'), lambda v: self.set_ms('switch_off_ms', v)),
        }

    # ---- physics
    def quench(self):
        self.status |= STAT_QUENCH
        self.current = self.magnet = 0.0
        self.working_rate = 0.0
        self.action = 'HOLD'
        self.quench_low_since = self.model.t

    def power_lost(self):
        if self.switch_open and abs(self.magnet) > CURRENT_EPSILON:
            self.model.warnings.append(f'{self.slot}: power lost while driven at '
                                       f'{self.magnet / self.atob:g} T: magnet discharged')
            self.magnet = 0.0
        self.current = self.working_rate = 0.0
        self.action = 'CLMP'
        self.heater = self.heater_before = self.switch_open = False
        self.heater_changed = -math.inf
        self.status = 0
        self.quench_low_since = None

    def step(self, dt):
        elapsed = self.model.t - self.heater_changed
        if self.heater:
            if elapsed >= self.switch_on_ms / 1000 - EPS:
                self.switch_open = True
        elif elapsed >= self.switch_off_ms / 1000 - EPS:
            self.switch_open = False
        if self.quench_low_since is not None:
            if self.model.t - self.quench_low_since >= QUENCH_CLAMP_DELAY - EPS:
                self.action = 'CLMP'
                self.heater = self.heater_before = self.switch_open = False
                self.heater_changed = -math.inf
                self.quench_low_since = None
            return
        goal = {'RTOS': self.cset, 'RTOZ': 0.0}.get(self.action)
        old = self.current
        if goal is not None:
            self.current = approach(self.current, goal, self.rate / 60.0, dt)
        self.working_rate = abs(self.current - old) / dt * 60.0
        if self.switch_open:
            self.magnet = self.current


BOARD_KINDS = {'T': TempBoard, 'H': HtrBoard, 'P': PresBoard, 'V': AuxBoard, 'G': AuxBoard}


def board_class(slot):
    """kind of a slot from its name, e.g. DB6.T1 -> TempBoard; None if unknown"""
    if slot.startswith(('GRP', 'PSU')):
        return PsuBoard
    _, _, channel = slot.partition('.')
    return BOARD_KINDS.get(channel[:1])


class MercuryModel(SimModel):
    """One Mercury instrument: boards created on first use."""

    def __init__(self, instrument='itc', loops=None, valves=None, bases=None, pressures=None, *,
                 noise=False, field_ramp=1.0, switch_ms=60000, switch_delay=2.0, atob=9.5,
                 persistent_field=0.0, max_field=0.0):
        super().__init__()
        self.instrument = instrument
        self.loops = dict(loops or {})
        self.valves = dict(valves or {})
        self.bases = dict(bases or {})
        self.pressures = dict(pressures or {})
        self.with_noise = noise
        self.field_ramp = field_ramp
        self.switch_ms = switch_ms
        self.switch_delay = switch_delay
        self.atob = atob
        self.persistent_field = persistent_field
        self.max_field = max_field    # 0: no limit
        self.boards = {}
        self.warnings = []
        for slot in list(self.loops) + list(self.loops.values()) + list(self.valves) + list(self.valves.values()):
            self.board(slot)

    def noise(self, sigma):
        return random.gauss(0, sigma) if self.with_noise else 0.0

    def board(self, slot, expected=None):
        """the board in a slot, created on first use; None if the slot name is not valid"""
        board = self.boards.get(slot)
        if board is None:
            cls = board_class(slot)
            if cls is None or (cls is PsuBoard) != (self.instrument == 'ips'):
                return None
            board = self.boards[slot] = cls(self, slot)
        if expected and not isinstance(board, expected):
            return None
        return board

    def step(self, dt):
        for board in list(self.boards.values()):
            board.step(dt)

    def power_lost(self):
        with self.lock:
            self.advance()
            for board in self.boards.values():
                if isinstance(board, PsuBoard):
                    board.power_lost()

    def quench(self, slot='GRPZ'):
        with self.lock:
            self.advance()
            board = self.board(slot, PsuBoard)
            if board is None:
                raise ValueError(f'no magnet power supply {slot!r}')
            board.quench()

    def handle_line(self, line):
        with self.lock:
            self.advance()
            if line == '*IDN?':
                name = 'MERCURY IPS' if self.instrument == 'ips' else 'MERCURY ITC'
                return f'IDN:OXFORD INSTRUMENTS:{name}:SIM00001:2.6.04.000'
            parts = line.split(':')
            if parts[0] in ('READ', 'SET') and len(parts) >= 5 and parts[1] == 'DEV':
                return self._dev(parts[0], parts[2], parts[3], parts[4:])
            return f'STAT:{line}:INVALID'

    def _dev(self, verb, slot, kind, rest):
        adr = f'DEV:{slot}:{kind}'
        board = self.board(slot)
        if board is None or board.kind != kind:
            return f'STAT:{adr}:{":".join(rest)}:INVALID'
        node = board.tree()
        path = []
        while rest and isinstance(node.get(rest[0]), dict):
            path.append(rest[0])
            node = node[rest.pop(0)]
        head = ':'.join([adr] + path)
        if verb == 'READ':
            if not rest:
                return f'STAT:{head}:INVALID'
            out = []
            for name in rest:
                item = node.get(name)
                if not isinstance(item, Item):
                    return f'STAT:{head}:{name}:INVALID'
                out += [name, item.get()]
            return f'STAT:{head}:' + ':'.join(out)
        # SET: name:value pairs
        if not rest or len(rest) % 2:
            return f'STAT:SET:{head}:{":".join(rest)}:INVALID'
        out = []
        for name, value in zip(rest[::2], rest[1::2]):
            item = node.get(name)
            valid = 'INVALID'
            if isinstance(item, Item) and item.set:
                try:
                    item.set(value)
                    valid = 'VALID'
                except ValueError:
                    pass
            out += [name, value, valid]
        return f'STAT:SET:{head}:' + ':'.join(out)


class MercurySim(SimServer):
    """Simulated Oxford Instruments Mercury iTC or IPS.

    Point the Mercury IO uri at tcp://127.0.0.1:<port>.
    """
    instrument = Property('which Mercury', EnumType(itc=0, ips=1), default=0)
    loops = Property('heater driven by each temperature loop, e.g. {"DB6.T1": "DB1.H1"}',
                     ValueType(dict), default={})
    valves = Property('valve moved by each pressure loop, e.g. {"DB8.P1": "DB4.V1"}',
                      ValueType(dict), default={})
    bases = Property('base temperature of each temperature board (K, default 4)',
                     ValueType(dict), default={})
    pressures = Property('pressure of each gauge without a valve (mbar, default 1000)',
                         ValueType(dict), default={})
    field_ramp = Property('IPS field ramp rate to start with', FloatRange(0, 100, unit='T/min'),
                          default=1.0)
    switch_time = Property('IPS switch open/close times (SWONT, SWOFT; AVM-1: 60 s)',
                           FloatRange(0, 60, unit='s'), default=60.0)
    switch_delay = Property('IPS: time until SWHT reads back a new switch heater state',
                            FloatRange(0, 10, unit='s'), default=2.0)
    atob = Property('IPS current to field ratio (ATOB)', FloatRange(0.001, 1000, unit='A/T'),
                    default=9.5)
    persistent_field = Property('IPS: persistent field of the magnet at start',
                                FloatRange(unit='T'), default=0.0)
    max_field = Property('IPS: setpoints above this are refused (0: no limit)',
                         FloatRange(0, unit='T'), default=0.0)

    warnings = Parameter('the last things the real instrument would have objected to',
                         ArrayOf(StringType(), 0, 5), default=[])

    def create_model(self):
        return MercuryModel(self.instrument.name, self.loops, self.valves, self.bases,
                            self.pressures, noise=True, field_ramp=self.field_ramp,
                            switch_ms=self.switch_time * 1000, switch_delay=self.switch_delay,
                            atob=self.atob, persistent_field=self.persistent_field,
                            max_field=self.max_field)

    def create_protocol(self):
        return LineProtocol(self.model.handle_line, encoding='latin1')

    def read_warnings(self):
        return list(self.model.warnings[-5:])

    @Command()
    def quench(self):
        """IPS: quench the magnet (output and magnet current to zero, then clamped)"""
        if self.instrument.name != 'ips':
            raise BadValueError('not an IPS')
        self.model.quench()


def main():
    parser = standalone_parser(__doc__.splitlines()[0], 7020)
    parser.add_argument('--ips', action='store_true', help='an IPS instead of an iTC')
    parser.add_argument('--loops', type=json.loads, default={},
                        help='e.g. \'{"DB6.T1": "DB1.H1"}\'')
    parser.add_argument('--valves', type=json.loads, default={},
                        help='e.g. \'{"DB8.P1": "DB4.V1"}\'')
    args = parser.parse_args()
    model = MercuryModel('ips' if args.ips else 'itc', args.loops, args.valves, noise=True)
    serve_forever(lambda: LineProtocol(model.handle_line, encoding='latin1'), args.host, args.port,
                  f'simulated Mercury {model.instrument.upper()}')


if __name__ == '__main__':
    main()
