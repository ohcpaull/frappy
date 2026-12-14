#!/usr/bin/env python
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
"""Protocol-level simulator for the mm4 needle valve / pressure controller.

Used *instead of* the ``Mm4IO`` module (``mm4_io``) in a config file. The real
``frappy_acns.mm4`` modules (``Pressure``, ``Valve``, ``RoomPressure``) run
unchanged against it and send their normal text commands here.

The reply parsing is not copied: ``do`` and ``get`` are taken straight from the
real ``Mm4IO`` (see the class body), so ERR handling, NONE values, unit
stripping and the reply-count check are the same code that runs on hardware.
Only ``communicate`` (the wire) is replaced, by the simulated board below.

Commands answered (everything ``frappy_acns.mm4`` sends), chained with ';':

    queries, reply '<words> <value>'      sets, no reply unless refused
    ``*IDN?``                              ``SETPOINT <mbar>``
    ``PRESSURE?``       mbar or NONE       ``MODE AUTO`` / ``MODE MANUAL``
    ``SETPOINT?``       mbar or NONE       ``VALVE SET <%>``
    ``MODE?``           AUTO, MANUAL,      ``STOP``
                        HOMING, NOT HOMED  ``ALARM RESET``
    ``ALARM?``          tag,text|...       ``ALARM OK``
    ``VALVE?``          % or NONE
    ``VALVE MOVING?``   0 or 1
    ``BAROMETER?``      mbar or NONE

A refused set replies ``ERR <code> <text>``.

Board model (deliberately simple):

* the valve motor moves toward its target at ``valve_speed``
* the pot pressure relaxes (time constant ``tau``) toward
  ``base_pressure + pressure_per_percent * valve``, so opening the valve
  raises the pressure
* in AUTO the board moves the valve target with an integral controller on
  (setpoint - pressure)

Things the remote command set cannot do are sim-only parameters on this module,
so the error paths of the driver can be tested from a SECoP client:

    ``homed``             write False: valve loses its home (as after power-up,
                          MODE NOT HOMED); write True: home it, as at the touch
                          screen (MODE HOMING, then MANUAL)
    ``fault``             raise a fault cause, e.g. 'F-1,valve motor stalled';
                          latches until ALARM RESET after writing '' again
    ``warning``           raise a warning, e.g. 'W-1,pressure high';
                          cleared by ALARM OK (the pressure module's ok_warning)
    ``sensor_ok``         False: PRESSURE? answers NONE
    ``barometer_fitted``  False: BAROMETER? answers NONE

Behaviour not documented anywhere but the driver, so chosen here and worth
checking against the firmware:

* ``VALVE SET`` is refused in AUTO (the driver always sends MODE MANUAL first)
* ``MODE AUTO`` is refused while a fault is latched, the valve is not homed or
  homing, or no setpoint has been given (SETPOINT? answers NONE at start)
* a new fault drops AUTO to MANUAL and holds the valve
* ``STOP`` while homing aborts the homing (MODE NOT HOMED)
* the board carries on with the rest of a chained line after a refused set
"""

import math
import random
import threading
import time

from frappy.core import BoolType, Communicator, FloatRange, Parameter, StringType
from frappy.errors import RangeError

from .mm4 import Mm4IO


class Mm4Sim(Communicator):
    """Simulated mm4 pressure controller (protocol level)."""

    visibility = 'w--'  # experts only (a cfg can override it)

    # Real reply handling, borrowed from the hardware IO class. These are plain
    # functions that only call self.communicate(), which is defined below.
    do = Mm4IO.do
    get = Mm4IO.get

    idn = Parameter('*IDN? response', StringType(),
                    default='MercShore,iPC,SIM,1.0', readonly=False)

    # --- sim-only knobs (see the module docstring) ---
    homed = Parameter('valve homed; write False to lose the home, '
                      'True to home it (as at the touch screen)',
                      BoolType(), default=True, readonly=False)
    fault = Parameter("simulated fault cause, 'F-<n>,<text>'; '' = cause gone",
                      StringType(), default='', readonly=False)
    warning = Parameter("simulated warning, 'W-<n>,<text>'; cleared by ALARM OK",
                        StringType(), default='', readonly=False)
    sensor_ok = Parameter('False: the pressure transducer gives no reading',
                          BoolType(), default=True, readonly=False)
    barometer_fitted = Parameter('False: BAROMETER? answers NONE',
                                 BoolType(), default=True, readonly=False)

    # --- model tunables ---
    base_pressure = Parameter('pot pressure with the valve shut',
                              FloatRange(0, unit='mbar'), default=1.0, readonly=False)
    pressure_per_percent = Parameter('rise of the settled pressure per % valve opening',
                                     FloatRange(0.001, unit='mbar/%'), default=0.3,
                                     readonly=False)
    tau = Parameter('time constant of the pressure following the valve',
                    FloatRange(0.1, unit='s'), default=5.0, readonly=False)
    valve_speed = Parameter('valve motor speed', FloatRange(0.1, unit='%/s'),
                            default=5.0, readonly=False)
    room_pressure = Parameter('pressure the simulated barometer reads',
                              FloatRange(0, unit='mbar'), default=1013.25, readonly=False)
    noise = Parameter('relative noise on the pressure readings',
                      FloatRange(0, 0.1), default=0.002, readonly=False)

    _lock = None           # one command line at a time, as on the real link
    _mode = 'MANUAL'       # 'MANUAL', 'AUTO', 'HOMING' or 'NOT HOMED'
    _valve = 0.0           # physical valve position / %
    _valve_target = 0.0    # where the motor is driving to / %
    _pressure = 0.0        # pot pressure / mbar (without noise)
    _setpoint = None       # mbar, None until a SETPOINT is given
    _faults = None         # latched faults: list of 'F-n,text'
    _last = 0.0            # time.monotonic() of the last model update

    def earlyInit(self):
        super().earlyInit()
        self._lock = threading.RLock()
        self._faults = []
        self._pressure = self.base_pressure
        self._last = time.monotonic()

    # ---- board model -------------------------------------------------------

    def _advance(self):
        """bring the model up to the present time"""
        now = time.monotonic()
        dt = min(now - self._last, 10.0)   # never take a huge single step
        self._last = now
        self._run(dt)

    def _run(self, seconds):
        """advance the model by *seconds*, in small steps"""
        while seconds > 0:
            dt = min(seconds, 0.1)
            self._step(dt)
            seconds -= dt

    def _step(self, dt):
        # 1. in AUTO the board moves the valve target to bring the pressure to
        #    the setpoint. Integral control on a first-order lag is critically
        #    damped for gain = 1 / (4 * tau * pressure_per_percent), so the
        #    loop settles without overshoot whatever the tunables are set to.
        if self._mode == 'AUTO':
            gain = 1.0 / (4.0 * self.tau * self.pressure_per_percent)
            error = self._setpoint - self._pressure
            self._valve_target = clamp(self._valve_target + gain * error * dt, 0.0, 100.0)

        # 2. the motor moves the valve toward its target at valve_speed
        #    (when not homed, the board does not drive it at all)
        if self._mode != 'NOT HOMED':
            max_move = self.valve_speed * dt
            self._valve += clamp(self._valve_target - self._valve, -max_move, max_move)

        # 3. homing ends when the valve reaches the closed end
        if self._mode == 'HOMING' and self._valve <= 0.0:
            self._valve = self._valve_target = 0.0
            self._mode = 'MANUAL'
            self.homed = True

        # 4. the pressure relaxes toward the value for the present opening
        settled = self.base_pressure + self.pressure_per_percent * self._valve
        self._pressure += (settled - self._pressure) * (1.0 - math.exp(-dt / self.tau))

    def _hold_valve(self):
        """stop the motor where it is"""
        self._valve_target = self._valve

    # ---- sim-only knobs ----------------------------------------------------

    def write_homed(self, value):
        with self._lock:
            self._advance()
            if not value:
                self._mode = 'NOT HOMED'
                self._hold_valve()
                return False
            if self._mode == 'NOT HOMED':
                self._mode = 'HOMING'
                self._valve_target = 0.0
            # still False while homing: _step sets it True at the closed end
            return self._mode not in ('HOMING', 'NOT HOMED')

    def write_fault(self, value):
        value = value.strip()
        if value and not value.startswith('F-'):
            raise RangeError("a fault looks like 'F-1,valve motor stalled'")
        with self._lock:
            self._advance()
            if value and value not in self._faults:
                self._faults.append(value)
                if self._mode == 'AUTO':
                    self._mode = 'MANUAL'
                    self._hold_valve()
        return value

    def write_warning(self, value):
        value = value.strip()
        if value and not value.startswith('W-'):
            raise RangeError("a warning looks like 'W-1,pressure high'")
        return value

    # ---- protocol ----------------------------------------------------------

    def communicate(self, command):
        with self._lock:
            self.comLog(f'> {command}')
            self._advance()
            replies = []
            for chunk in command.split(';'):
                chunk = chunk.strip().upper()
                if not chunk:
                    continue
                if chunk.endswith('?'):
                    replies.append(self._query(chunk[:-1].strip()))
                else:
                    refused = self._set(chunk)
                    if refused:
                        replies.append(refused)
            reply = ';'.join(replies)
            self.comLog(f'< {reply}')
            return reply

    def _query(self, words):
        """reply to the query '<words>?'"""
        if words == '*IDN':
            return self.idn
        if words == 'PRESSURE':
            if not self.sensor_ok:
                return 'PRESSURE NONE'
            reading = self._pressure * (1.0 + random.uniform(-1.0, 1.0) * self.noise)
            return f'PRESSURE {reading:.3f} mbar'
        if words == 'SETPOINT':
            if self._setpoint is None:
                return 'SETPOINT NONE'
            return f'SETPOINT {self._setpoint:.1f} mbar'
        if words == 'MODE':
            return f'MODE {self._mode}'
        if words == 'ALARM':
            alarms = self._faults + ([self.warning] if self.warning else [])
            return 'ALARM ' + ('|'.join(alarms) or 'NONE')   # faults first
        if words == 'VALVE':
            if self._mode == 'NOT HOMED':
                return 'VALVE NONE'   # the board does not know where it is
            return f'VALVE {self._valve:.2f} %'
        if words == 'VALVE MOVING':
            moving = abs(self._valve_target - self._valve) > 0.005
            return f'VALVE MOVING {int(moving)}'
        if words == 'BAROMETER':
            if not self.barometer_fitted:
                return 'BAROMETER NONE'
            reading = self.room_pressure + random.uniform(-0.05, 0.05)
            return f'BAROMETER {reading:.2f} mbar'
        return 'ERR 1 unknown command'

    def _set(self, chunk):
        """do the set command *chunk*; return an 'ERR ...' reply or None"""
        if chunk.startswith('SETPOINT '):
            value = parse_number(chunk[len('SETPOINT '):])
            if value is None or not 0 <= value <= 1000:
                return 'ERR 2 setpoint must be 0..1000 mbar'
            self._setpoint = value
            return None

        if chunk.startswith('MODE '):
            mode = chunk[len('MODE '):].strip()
            if mode not in ('AUTO', 'MANUAL'):
                return 'ERR 2 mode must be AUTO or MANUAL'
            refused = self._refuse_when_not_homed()
            if refused:
                return refused
            if mode == 'AUTO':
                if self._faults:
                    return 'ERR 3 fault active: reset it first'
                if self._setpoint is None:
                    return 'ERR 7 no setpoint'
                if self._mode != 'AUTO':
                    self._mode = 'AUTO'
                    self._hold_valve()   # the controller starts from here
            elif self._mode == 'AUTO':
                self._mode = 'MANUAL'
                self._hold_valve()
            return None

        if chunk.startswith('VALVE SET '):
            value = parse_number(chunk[len('VALVE SET '):])
            if value is None or not 0 <= value <= 100:
                return 'ERR 2 valve position must be 0..100 %'
            refused = self._refuse_when_not_homed()
            if refused:
                return refused
            if self._mode == 'AUTO':
                return 'ERR 6 in AUTO: set MODE MANUAL first'
            self._valve_target = value
            return None

        if chunk == 'STOP':
            if self._mode == 'HOMING':
                self._mode = 'NOT HOMED'   # homing aborted
                self.homed = False
            elif self._mode == 'AUTO':
                self._mode = 'MANUAL'
            self._hold_valve()
            return None

        if chunk == 'ALARM RESET':
            if not self.fault:   # only once the cause has gone
                self._faults.clear()
            return None

        if chunk == 'ALARM OK':
            self.warning = ''
            return None

        return 'ERR 1 unknown command'

    def _refuse_when_not_homed(self):
        if self._mode == 'NOT HOMED':
            return 'ERR 4 valve not homed'
        if self._mode == 'HOMING':
            return 'ERR 5 valve homing'
        return None


def clamp(value, low, high):
    return max(low, min(high, value))


def parse_number(text):
    """float(text), or None if it is not a number"""
    try:
        return float(text)
    except ValueError:
        return None
