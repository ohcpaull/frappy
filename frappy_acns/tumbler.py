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
"""The Tumbler.

Maxon EPOS4 motors provide the rotation and talk CANopen; they are connected to
a Moxa Mport 5121 CANopen -> ModbusTCP gateway, one register window per drive.
Meerstetter TEC devices provide the temperature control and talk MeCom - those
modules reuse ``MeComIO`` / ``TECBase`` from :mod:`frappy_acns.sample_changer`
and are combined with the rotation in :class:`TumblerPosition`.

All EPOS4/CiA-402 behaviour lives in :mod:`frappy_acns.epos4`; only what is
specific to the tumbler belongs here. The rotation axis is commanded through
an analog output voltage rather than CANopen 0x60FF, because of a shroud
interlock that must be able to stop and restart it without any intervention
from this driver - see :class:`frappy_acns.epos4.EPOS4Velocity` for the full
explanation of why, and why that class must never send a controlword to
resume motion on this axis.

The interlock and the ``stop`` command act through different mechanisms, which
is worth knowing when reading the status: the interlock gates the drive's
'Drive enable' digital input, while ``stop`` leaves the drive enabled and
commands zero speed on the analog output.
"""

from frappy.core import Attached, Command, FloatRange, Parameter, \
    StatusType, nopoll, IDLE, WARN, ERROR

from .epos4 import EPOS4Velocity
from .sample_changer import SamplePosition


class TumblerRotation(EPOS4Velocity):
    """Continuous rotation of a tumbler axis, via analog-voltage CSV.

    Configure one module per drive, all sharing a single ``ModbusIO``, each
    with the ``input_offset`` / ``holding_offset`` of its register window in
    the gateway, and with ``zero_speed_voltage`` / ``rpm_per_volt`` /
    ``output_voltage_min`` / ``output_voltage_max`` set to this axis's actual
    calibration if it differs from the EPOS4Velocity defaults.
    """


class TumblerPosition(SamplePosition):
    """One tumbler position, as clients see it: temperature first, rotation second.

    ``value`` / ``target`` / ``status`` are the TEC temperature loop, inherited
    unchanged from :class:`~frappy_acns.sample_changer.SamplePosition`. The
    rotation of the same position is exposed through the ``rotation_*``
    parameters and commands, which forward to an attached
    :class:`TumblerRotation` module. Configure that module with
    ``export=False`` so clients only see this one.

    The rotation module keeps its own Modbus IO, poll thread and CiA-402 state
    machine. Nothing EPOS4-specific is reimplemented here: its parameter
    updates are mirrored through callbacks (see :meth:`initModule`), so there
    is no extra Modbus traffic and a slow or dead TEC can't hold up rotation
    polling, or the other way round. Writes are different: a write to
    ``rotation_target`` goes through this module, so it waits for a MeCom
    transaction in progress, and while it waits for the drive no
    temperature is polled. ``stop_rotation`` is a command, which takes no
    module lock, so it is the reliable way to stop.

    Status: while the temperature status is IDLE, a rotation drive fault
    (ERROR) or lost communication with the drive shows up here as WARN, with
    the rotation's text. Any other temperature status (BUSY, WARN, ERROR) is
    shown unchanged, so waiting for the temperature still works. A rotation
    that is merely not enabled (WARN in ``rotation_status``) is not
    propagated, because that is the normal state of an idle axis.
    """
    rotation = Attached(TumblerRotation)

    rotation_value = Parameter('actual rotation speed', FloatRange(unit='rpm'))
    rotation_target = Parameter('commanded rotation speed',
                                FloatRange(0, 1300, unit='rpm'), readonly=False)
    rotation_status = Parameter('status of the rotation drive',
                                StatusType(TumblerRotation))

    # parameter of the rotation module -> parameter of this module mirroring it
    _MIRRORED = {'value': 'rotation_value', 'target': 'rotation_target',
                 'status': 'rotation_status'}

    def initModule(self):
        super().initModule()
        rot = self.rotation
        if rot.export:
            self.log.warning('attached rotation module %r is exported - '
                             'set export=False so clients see only %r',
                             rot.name, self.name)
        # Mirror the rotation parameters with callbacks on the rotation module.
        # rot.addCallback(src, func, *args) makes rot.announceUpdate(src) -
        # which every poll, write or 'rot.<src> = ...' goes through - call
        #     func(*args, value)        after a good value, or
        #     func(*args, value, err)   after an error.
        # With func=self.announceUpdate and args=(dst,) that is
        # self.announceUpdate(dst, value[, err]): stored here and sent to the
        # clients. Two details:
        # - callbacks only run for updates announceUpdate actually publishes:
        #   a changed value, a new or cleared error, or an unchanged value
        #   repeated after omit_unchanged_within (0.1 s by default). The
        #   rotation's status never repeats unchanged values (HasStates
        #   status has update_unchanged='never'), so it only calls back on a
        #   change.
        # - they run right away, in whichever thread made the update: the
        #   drive_io poll thread for polled values, a client request thread
        #   for writes and commands.
        # Frappy silently ignores any exception raised inside a callback, so a
        # wrong name here would make the mirror do nothing, with no error
        # logged. The initial copy uses the same table, so a bad name raises
        # KeyError right here at startup instead.
        # The callbacks are the only source of the rotation_* values; the
        # read_rotation_* methods below only report what they stored.
        for src, dst in self._MIRRORED.items():
            pobj = rot.parameters[src]
            self.announceUpdate(dst, pobj.value, pobj.readerror)  # value now
            rot.addCallback(src, self.announceUpdate, dst)        # all updates
        # callbacks run in the order they were added, so rotation_status is
        # already updated by the mirror above when this one runs
        rot.addCallback('status', self._rotation_status_changed)

    # -- writes / commands: forward to the rotation module ---------------------
    def write_rotation_target(self, value):
        # the wrapped write_target validates, drives the state machine and
        # announces rotation.target, which comes back via the callback
        self.rotation.write_target(value)
        return self.rotation.target

    @Command
    def stop_rotation(self):
        """stop the rotation (the temperature control is not affected)"""
        self.rotation.stop()

    @Command
    def reset_rotation_fault(self):
        """acknowledge a fault of the rotation drive"""
        self.rotation.reset_fault()

    # -- combined status -------------------------------------------------------
    def read_status(self):
        temp = super().read_status()
        if temp[0] != IDLE:
            return temp
        rot = self.parameters['rotation_status']  # mirrored, no Modbus access
        if rot.readerror:
            return WARN, f'rotation: {rot.readerror}'
        if rot.value[0] >= ERROR:
            return WARN, f'rotation: {rot.value[1]}'
        return temp

    def _rotation_status_changed(self, value, err=None):
        """callback for rotation.status, called in the thread that changed it

        Does not set self.status itself. Everything else that sets status
        (read_status, SamplePosition.write_target) runs under this module's
        accessLock, and this callback must not take that lock: it would then
        wait for MeCom. Setting status without the lock could be overwritten
        by a read_status that had computed its result a moment earlier.
        Instead, ask this module's poll thread to call doPoll - and so
        read_status - right away, the same way HasStates.start_machine does.
        value/err are not needed: read_status uses the rotation_status
        mirrored just before this.

        The price: status follows a rotation change once the tec_io poll
        thread is free - normally within about 0.1 s, but after any MeCom
        transaction in progress (up to the pyMeCom timeout), and only if the
        triggered read_value succeeds. rotation_status itself is always
        immediate.
        """
        if self.pollInfo:  # None until this module's poll thread has started
            self.pollInfo.trigger(True)

    # A client 'read' calls the read_ method and then returns the stored
    # value, without looking at a stored error (Dispatcher._getParameterValue).
    # Without these, a read during a drive outage would return the last good
    # value as if it were current, and clients would drop the error they got
    # from the update. They only report what the callbacks stored: no
    # hardware access, and @nopoll so the poller never calls them.
    @nopoll
    def read_rotation_value(self):
        return self._mirrored('rotation_value')

    @nopoll
    def read_rotation_status(self):
        return self._mirrored('rotation_status')

    def _mirrored(self, pname):
        """the value stored by the mirror callback, or raise its error"""
        pobj = self.parameters[pname]
        err = pobj.readerror
        if err:
            # raise a copy: the read wrapper appends to the exception's
            # raising_methods, and the stored object is shared with the
            # rotation module's parameter
            raise type(err)(*err.args, **err.kwds)
        return pobj.value
