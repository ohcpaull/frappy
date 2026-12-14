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
"""Protocol-level simulator for a Huber Unistat speaking PB.

Used *instead of* the ``UnistatIO`` communicator, the same way
:mod:`frappy_acns.pfeiffer_sim` stands in for a Pfeiffer gauge:
:class:`frappy_acns.unistat.Unistat405` runs against it unchanged.

It answers raw PB command strings, so it exercises the parts of the driver most
likely to be silently wrong - the temperature sign rule, the echoed address
check, and the 7FFF "not released" path - without any hardware.

Set ``e_grade`` to ``'basic'`` to make the Explore- and Exclusive-grade
addresses answer 7FFF, which is how many real units behave and which the driver
has to survive.

The thermal model is deliberately crude: a first-order approach of the bath
temperature toward the setpoint, with the process sensor lagging the bath. The
point is to exercise the protocol, not to model a heat exchanger.
"""

import time

from frappy.core import Communicator, Command, EnumType, FloatRange, Parameter, BoolType

from .unistat import NOT_RELEASED, Status1, encode_raw

#: E-grade of each address this simulator implements, so 'basic' can refuse the
#: ones a Basic-licence device would refuse. From the manual's command table.
E_GRADE = {
    0x00: 'basic', 0x01: 'basic', 0x02: 'explore', 0x03: 'basic',
    0x04: 'explore', 0x05: 'basic', 0x06: 'basic', 0x07: 'basic',
    0x0A: 'basic', 0x0F: 'basic', 0x13: 'exclusive', 0x14: 'basic',
    0x16: 'basic',
}

GRADE_ALLOWS = {
    'basic': {'basic'},
    'explore': {'basic', 'explore'},
    'exclusive': {'basic', 'explore', 'exclusive'},
}


class UnistatSim(Communicator):
    """Simulated Huber Unistat (protocol level)."""

    visibility = 'w--'  # experts only (a cfg can override it)

    e_grade = Parameter(
        'licence level to simulate - "basic" makes vTR, vPow and vTmpMode '
        'answer 7FFF, as an unlicensed device does',
        EnumType('e_grade', basic=0, explore=1, exclusive=2),
        default=2, readonly=False)
    ambient = Parameter('temperature the bath drifts toward when control is off',
                        FloatRange(unit='degC'), default=22.0, readonly=False)
    time_constant = Parameter('first-order time constant of the bath',
                              FloatRange(0.1, unit='s'), default=60.0,
                              readonly=False)
    process_lag = Parameter('extra lag of the process sensor behind the bath',
                            FloatRange(0, unit='s'), default=30.0, readonly=False)
    process_connected = Parameter(
        'whether a Pt100 is plugged into the LEMOSA connector - when false, '
        'vTE answers -151.00 degC as the real device does',
        BoolType(), default=True, readonly=False)
    fail_error = Parameter('error number to report (0 = none)',
                           FloatRange(), default=0, readonly=False)
    fail_warning = Parameter('warning number to report (0 = none)',
                             FloatRange(), default=0, readonly=False)

    # simulated device state, in raw LSB units where the table says so
    _setpoint = 2500          # 25.00 degC
    _bath = 2200.0            # 22.00 degC
    _process = 2200.0
    _control_active = 0
    _control_mode = 0
    _circulation = 0
    _last = 0.0
    #: cleared after the first vStatus1 read, like the real "no restart" bit
    _first_status_read = True
    #: monotonic time the compressor started, or None
    _cooling_since = None

    def earlyInit(self):
        super().earlyInit()
        self._last = time.monotonic()
        self._bath = self.ambient * 100.0
        self._process = self._bath

    @Command()
    def restart(self):
        """power interruption: the thermostat restarts

        Settings written over PB are not kept (as the driver's WARN says): the
        setpoint goes back to the one stored in the unit and temperature control
        is off (Pilot ONE 'auto start' off, assumed). The 'no restart' bit of
        vStatus1 reads 0 on the next read.
        """
        self._advance()
        self._setpoint = type(self)._setpoint
        self._control_active = 0
        self._control_mode = 0
        self._circulation = 0
        self._first_status_read = True

    # -- the model ---------------------------------------------------------
    def _advance(self):
        """Step the thermal model forward to now."""
        now = time.monotonic()
        dt = now - self._last
        self._last = now
        if dt <= 0:
            return
        goal = self._setpoint if self._control_active else self.ambient * 100.0
        # first-order approach; clamped so a long pause cannot overshoot
        alpha = min(1.0, dt / self.time_constant)
        self._bath += (goal - self._bath) * alpha
        beta = min(1.0, dt / (self.time_constant + self.process_lag))
        self._process += (self._bath - self._process) * beta
        if self._control_active:
            if self._cooling_since is None:
                self._cooling_since = now
        else:
            self._cooling_since = None

    def _status1(self):
        bits = 0
        if self._control_active:
            bits |= 1 << Status1.CONTROL_ACTIVE
            bits |= 1 << Status1.PUMP
            bits |= 1 << Status1.COMPRESSOR
            bits |= 1 << Status1.COOLING_AVAILABLE
        if self._circulation:
            bits |= 1 << Status1.CIRCULATION
        if self._control_mode:
            bits |= 1 << Status1.PROCESS_MODE
        if int(self.fail_error):
            bits |= 1 << Status1.ERROR
        if int(self.fail_warning):
            bits |= 1 << Status1.WARNING
        if not self._first_status_read:
            # reads 0 only on the very first read after a restart
            bits |= 1 << Status1.NO_RESTART
        self._first_status_read = False
        return bits

    # -- the table ---------------------------------------------------------
    def _read(self, address):
        """Current raw value of one address, or None if we do not implement it."""
        self._advance()
        if address == 0x00:
            return self._setpoint
        if address == 0x01:
            return int(round(self._bath))
        if address == 0x02:
            return int(round(self._bath)) - 50  # return is a little cooler
        if address == 0x03:
            return 1000 + (400 if self._control_active or self._circulation else 0)
        if address == 0x04:
            return int((self._setpoint - self._bath) * 0.5)
        if address == 0x05:
            return int(self.fail_error)
        if address == 0x06:
            return int(self.fail_warning)
        if address == 0x07:
            if not self.process_connected:
                return -15100  # the manual's "temperature not available"
            return int(round(self._process))
        if address == 0x0A:
            return self._status1()
        if address == 0x0F:
            return 85
        if address == 0x13:
            return self._control_mode
        if address == 0x14:
            return self._control_active
        if address == 0x16:
            return self._circulation
        return None

    def _write(self, address, raw):
        """Apply a set, then return the value the device would echo."""
        self._advance()
        if address == 0x00:
            self._setpoint = raw
        elif address == 0x05:
            if raw == 1:
                self.fail_error = 0
            return int(self.fail_error)
        elif address == 0x06:
            if raw == 1:
                self.fail_warning = 0
            return int(self.fail_warning)
        elif address == 0x13:
            self._control_mode = 1 if raw else 0
        elif address == 0x14:
            self._control_active = 1 if raw else 0
        elif address == 0x16:
            self._circulation = 1 if raw else 0
        return self._read(address)

    # -- protocol ----------------------------------------------------------
    def communicate(self, command):
        self.comLog('> %s', command)
        cmd = command.strip()
        # The real device answers nothing at all to a malformed command, which
        # the driver sees as a timeout. Mirror that rather than inventing an
        # error reply the protocol has no way to express.
        if len(cmd) != 8 or not cmd.startswith('{M'):
            self.log.info('UnistatSim: ignoring malformed command %r', command)
            return ''
        try:
            address = int(cmd[2:4], 16)
        except ValueError:
            self.log.info('UnistatSim: non-hex address in %r', command)
            return ''
        field = cmd[4:8]

        grade = E_GRADE.get(address)
        if grade is None or grade not in GRADE_ALLOWS[self.e_grade.name]:
            raw = NOT_RELEASED
        elif field == '****':
            raw = self._read(address)
            raw = NOT_RELEASED if raw is None else raw
        else:
            try:
                written = int(field, 16)
            except ValueError:
                self.log.info('UnistatSim: non-hex value in %r', command)
                return ''
            # incoming value fields are two's complement; the table stores
            # signed counts for temperatures, so sign-extend before applying
            if written >= 0x8000 and address in (0x00, 0x05, 0x06):
                written -= 0x10000
            raw = self._write(address, written)
            raw = NOT_RELEASED if raw is None else raw

        reply = f'{{S{address:02X}{encode_raw(raw)}'
        self.comLog('< %s', reply)
        return reply
