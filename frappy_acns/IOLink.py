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
"""IO-Link masters and devices, using the "JSON Integration for IO-Link" REST API.

The layers, from the network up:

    RestIO        (rest.py)  generic HTTP: session, timeout, errors
    IOLinkIO      (here)     the JSON Integration API (/iolink/v1). Builds every
                             URL and unpacks every reply, so the modules above
                             only see port numbers, bytes and plain dicts.
    IOLinkMaster  (here)     one per master: port overview, and it can create
                             a module for every port with a device
    IOLinkDevice  (here)     one per port: port and device status. Subclasses
                             turn the raw process data into a value.

All modules share one IOLinkIO, so there is a single HTTP connection.

Two ways to set up a node (see cfg/balluff_cfg.py). They can be mixed.

1. By hand: one module per device, giving its class and port, e.g.
       Mod('rtd', 'frappy_acns.IOLink.PepperlFuchsRTD', '...', io='io', port=7)

2. By scan: one IOLinkMaster. At server start it asks the master which ports
   have a device, and creates '<master name>_port<n>' for each, picking the
   class from DEVICE_CLASSES. Ports already configured by hand are skipped.
"""

from .rest import RestIO, HTTPStatusError
from frappy.core import HasIO, Readable, Parameter, Property, StringType, IntRange, FloatRange, \
    BoolType, ArrayOf, StructOf, nopoll, IDLE, WARN, ERROR
from frappy.dynamic import Pinata
from frappy.errors import CommunicationFailedError, ConfigError, ReadFailedError


# Port state ('statusInfo') when a device is connected and talking IO-Link.
# Any other state (e.g. 'DEACTIVATED') means there is no device to talk to.
DEVICE_ONLINE = 'DEVICE_ONLINE'

# Standard ISDU index, the same on every IO-Link device (IO-Link spec).
ISDU_DEVICE_STATUS = 36     # 0x24, one byte, optional on the device

# The iolinkError code the master replies with when a device has no such index.
ISDU_INDEX_NOT_AVAILABLE = 0x8011

# Device Status (ISDU 36) -> SECoP status
DEVICE_STATUS = {
    0: (IDLE, ''),
    1: (WARN, 'maintenance required'),
    2: (WARN, 'out of specification'),
    3: (WARN, 'functional check'),
    4: (ERROR, 'failure'),
}

# The class the master's scan creates for each known device, by
# (vendor ID, device ID) from the device's identification. A port with any
# other device gets an IOLinkRawDevice. Add a line here when you write a class
# for a new device.
DEVICE_CLASSES = {
    (1, 984323): 'frappy_acns.IOLink.PepperlFuchsRTD',     # Pepperl+Fuchs ICA-AI-RTD-IO-V1
}
RAW_DEVICE_CLASS = 'frappy_acns.IOLink.IOLinkRawDevice'


# ---------------------------------------------------------------------------
# Unpacking replies. Plain functions, so they can be tested without a server.

# JSON key in a device identification reply -> member of
# IOLinkDevice.identification (vendor_id and device_id are added separately)
IDENTIFICATION_KEYS = {
    'vendorName': 'vendor_name',
    'vendorText': 'vendor_text',
    'productName': 'product_name',
    'productId': 'product_id',
    'productText': 'product_text',
    'serialNumber': 'serial_number',
    'hardwareRevision': 'hardware_revision',
    'firmwareRevision': 'firmware_revision',
    'applicationSpecificTag': 'application_specific_tag',
    'ioLinkRevision': 'io_link_revision',
}

# JSON key in the gateway identification reply -> member of
# IOLinkMaster.gateway_identification
GATEWAY_KEYS = {
    'vendorName': 'vendor_name',
    'productName': 'product_name',
    'productId': 'product_id',
    'serialNumber': 'serial_number',
    'hardwareRevision': 'hardware_revision',
    'firmwareRevision': 'firmware_revision',
    'macAddress': 'mac_address',
    'productInstanceUri': 'product_instance_uri',
}


def pick_text(reply, keys):
    """Copy the text fields named in keys out of a JSON reply.

    A missing field becomes ''. Devices leave out the optional ones (the
    Banner S15C has no hardwareRevision, for example), so this way the result
    always has every member of the StructOf it is written to.
    """
    if not isinstance(reply, dict):
        raise CommunicationFailedError(f'expected a JSON object, got {reply!r}')
    return {name: str(reply.get(key, '')) for key, name in keys.items()}


def parse_identification(reply):
    """Device identification reply -> dict for IOLinkDevice.identification."""
    result = pick_text(reply, IDENTIFICATION_KEYS)
    try:
        # These two are mandatory in IO-Link.
        result['vendor_id'] = int(reply['vendorId'])
        result['device_id'] = int(reply['deviceId'])
    except (KeyError, TypeError, ValueError) as exc:
        raise CommunicationFailedError(f'invalid IO-Link identification: {reply!r}') from exc
    return result


def iolink_error_code(exc):
    """The IO-Link error code inside an HTTPStatusError, or None.

    For example, reading an index the device does not have gives HTTP 400 with
    {"code": 311, "iolinkError": {"code": 32785, "message": "Index not available"}}
    """
    try:
        return exc.body['iolinkError']['code']
    except (KeyError, TypeError):
        return None


# ---------------------------------------------------------------------------
# Communication

class IOLinkIO(RestIO):
    """Communicator for an IO-Link master with the JSON Integration REST API.

    All IO-Link URLs and JSON unpacking live here. Methods take a port number,
    plus the master number (1 unless the gateway has several masters), and
    return plain Python data.

    Method names start with get_, not read_: Frappy reserves read_<name> for
    reading a parameter called <name>, and refuses to load a class with a
    read_ method that has no parameter.
    """
    base_path = Property('root of the JSON Integration API on the master',
                         StringType(), default='/iolink/v1')

    _aliases = None   # {(master_number, port): device alias}, read from /devices

    def _path(self, *parts):
        """Join base_path and parts: _path('masters', 1, 'ports') -> '/iolink/v1/masters/1/ports'"""
        return '/'.join([self.base_path.rstrip('/')] + [str(part) for part in parts])

    def device_alias(self, port, master_number=1):
        """The alias the API uses for the device on a port, e.g. 'master1port5'.

        IO-Link addresses a device by its port, the API by an alias. Aliases
        can be renamed in the master's web UI, so they are read from /devices
        (once, and again whenever a port is not found) rather than assumed.
        """
        key = (master_number, port)
        if self._aliases is None or key not in self._aliases:
            reply = self.get(self._path('devices'))
            try:
                self._aliases = {
                    (int(dev['masterNumber']), int(dev['portNumber'])): str(dev['deviceAlias'])
                    for dev in reply
                }
            except (KeyError, TypeError, ValueError) as exc:
                raise CommunicationFailedError(f'invalid /devices reply: {reply!r}') from exc
        if key not in self._aliases:
            raise ConfigError(f'IO-Link master {master_number} has no port {port}')
        return self._aliases[key]

    def get_ports(self, master_number=1):
        """State of every port of a master, as a list of
        {'port': 1, 'status': 'DEVICE_ONLINE', 'device_alias': 'master1port1'}
        """
        reply = self.get(self._path('masters', master_number, 'ports'))
        try:
            return [
                {
                    'port': int(item['portNumber']),
                    'status': str(item['statusInfo']),
                    'device_alias': str(item.get('deviceAlias', '')),
                }
                for item in reply
            ]
        except (KeyError, TypeError, ValueError, AttributeError) as exc:
            raise CommunicationFailedError(f'invalid port list: {reply!r}') from exc

    def get_port_status(self, port, master_number=1):
        """State of one port, e.g. 'DEVICE_ONLINE' or 'DEACTIVATED'."""
        reply = self.get(self._path('masters', master_number, 'ports', port, 'status'))
        try:
            return str(reply['statusInfo'])
        except (KeyError, TypeError) as exc:
            raise CommunicationFailedError(f'invalid port status: {reply!r}') from exc

    def get_gateway_identification(self):
        """Identification of the gateway, i.e. the box the master is in."""
        return pick_text(self.get(self._path('gateway', 'identification')), GATEWAY_KEYS)

    def get_identification(self, port, master_number=1):
        """Identification of the device on a port, see parse_identification()."""
        alias = self.device_alias(port, master_number)
        return parse_identification(self.get(self._path('devices', alias, 'identification')))

    def get_process_data(self, port, master_number=1):
        """Input process data of the device on a port, as (raw bytes, valid).

        valid is the device's own flag. False means the bytes are not a usable
        measurement just now.
        """
        alias = self.device_alias(port, master_number)
        reply = self.get(self._path('devices', alias, 'processdata', 'getdata', 'value'),
                         params={'format': 'byteArray'})
        try:
            data = reply['ioLink']
            return bytes(data['value']), bool(data['valid'])
        except (KeyError, TypeError, ValueError) as exc:
            raise CommunicationFailedError(f'invalid process data: {reply!r}') from exc

    def get_isdu(self, port, index, subindex=None, master_number=1):
        """Read one ISDU parameter (index and subindex are decimal). Returns raw bytes.

        Raises HTTPStatusError if the device refuses. iolink_error_code(exc)
        then gives the IO-Link reason, e.g. ISDU_INDEX_NOT_AVAILABLE.
        """
        alias = self.device_alias(port, master_number)
        parts = ['devices', alias, 'parameters', index]
        if subindex is not None:
            parts += ['subindices', subindex]
        reply = self.get(self._path(*parts, 'value'), params={'format': 'byteArray'})
        try:
            return bytes(reply['value'])
        except (KeyError, TypeError, ValueError) as exc:
            raise CommunicationFailedError(f'invalid ISDU reply: {reply!r}') from exc


# ---------------------------------------------------------------------------
# Modules

class IOLinkBase(HasIO, Readable):
    """What masters and devices share: the IO and the master number."""
    ioClass = IOLinkIO

    master_number = Property('number of the IO-Link master on the gateway (1 unless it has several)',
                             IntRange(1, 16), default=1)


class IOLinkMaster(IOLinkBase, Pinata):
    """One IO-Link master: port overview and gateway identification.

    It is also a Frappy Pinata (frappy/dynamic.py). While the server starts,
    before the other modules are created, Frappy calls scanModules(). With
    populate=True, that asks the master which ports have a device and creates
    a module '<this module's name>_port<n>' for each. The class comes from
    DEVICE_CLASSES, or is IOLinkRawDevice for a device not listed there.

    - Ports that already have a module in the cfg file (same io, same port)
      are skipped, so hand-written and scanned modules can be mixed.
    - The scan only runs at startup. A device plugged in later needs a server
      restart.
    - If the master cannot be reached at startup, no port modules are created
      and an error is logged. The server still starts.
    """
    export = True   # Pinata sets export = False, but this module has useful parameters

    populate = Property('create a module for every port with a device', BoolType(), default=True)

    value = Parameter('number of ports with a device online', IntRange(0, 16))

    ports = Parameter(
        'state of every port',
        ArrayOf(StructOf(port=IntRange(1, 16), status=StringType(), device_alias=StringType()), 0, 16),
        default=[],
    )

    gateway_identification = Parameter(
        'identification of the gateway the master is in',
        StructOf(
            vendor_name=StringType(),
            product_name=StringType(),
            product_id=StringType(),
            serial_number=StringType(),
            hardware_revision=StringType(),
            firmware_revision=StringType(),
            mac_address=StringType(),
            product_instance_uri=StringType(),
        ),
    )

    def initialReads(self):
        # The gateway identification never changes, so it is read once only.
        self.read_gateway_identification()

    @nopoll
    def read_gateway_identification(self):
        return self.io.get_gateway_identification()

    def read_value(self):
        self.ports = self.io.get_ports(self.master_number)
        return sum(1 for port in self.ports if port['status'] == DEVICE_ONLINE)

    def read_status(self):
        return IDLE, f'{self.value} of {len(self.ports)} ports have a device online'

    def scanModules(self):
        """Yield (name, cfg) for a module on every port with a device (Pinata hook)."""
        if not self.populate:
            return

        # Ask the master everything first, so that a failure part way through
        # creates no modules at all rather than some of them.
        try:
            by_hand = self._ports_configured_by_hand()
            found = []
            for port in self.io.get_ports(self.master_number):
                if port['status'] != DEVICE_ONLINE:
                    continue
                if port['port'] in by_hand:
                    self.log.info('port %d is configured by hand, not scanned', port['port'])
                    continue
                found.append((port['port'], self.io.get_identification(port['port'], self.master_number)))
        except CommunicationFailedError as exc:
            self.log.error('IO-Link scan failed, no port modules created: %s', exc)
            return

        for port, ident in found:
            cls = DEVICE_CLASSES.get((ident['vendor_id'], ident['device_id']), RAW_DEVICE_CLASS)
            self.log.info('port %d: %s %s -> %s', port, ident['vendor_name'], ident['product_name'], cls)
            # The same options a Mod(...) line in a cfg file would give.
            yield f'{self.name}_port{port}', {
                'cls': cls,
                'description': f"{ident['vendor_name']} {ident['product_name']} on IO-Link port {port}",
                'io': self.io.name,
                'port': port,
                'master_number': self.master_number,
            }

    def _ports_configured_by_hand(self):
        """Ports of this master that already have a module in the cfg file.

        The cfg file stores each option as {'value': ...}, so
        Mod('rtd', ..., io='io', port=7) appears here as
        {'io': {'value': 'io'}, 'port': {'value': 7}, ...}
        """
        ports = set()
        for options in self.secNode.srv.module_cfg.values():
            io = options.get('io', {}).get('value')
            port = options.get('port', {}).get('value')
            master = options.get('master_number', {}).get('value', 1)
            if io == self.io.name and port is not None and master == self.master_number:
                ports.add(port)
        return ports


class IOLinkDevice(IOLinkBase):
    """One IO-Link device on one port of a master.

    Works with any master that has the JSON Integration API. Subclasses set
    value (datatype and unit) and decode(): raw process data bytes -> value.

    status comes from the port (is the device there?) and from the device's
    own Device Status parameter (ISDU 36), if the device has one.
    """
    port = Property('port on the IO-Link master that the device is plugged into',
                    IntRange(1, 16), export=True)

    identification = Parameter(
        'identification of the connected device',
        StructOf(
            vendor_id=IntRange(0, 0xFFFF),
            device_id=IntRange(0, 0xFFFFFF),
            vendor_name=StringType(),
            vendor_text=StringType(),
            product_name=StringType(),
            product_id=StringType(),
            product_text=StringType(),
            serial_number=StringType(),
            hardware_revision=StringType(),
            firmware_revision=StringType(),
            application_specific_tag=StringType(),
            io_link_revision=StringType(),
        ),
    )

    _online = False              # was the device online at the last status poll?
    _has_device_status = True    # set to False once the device turns out to have no ISDU 36

    def decode(self, data):
        """raw process data (bytes, in the order the device sends them) -> value"""
        raise NotImplementedError

    def doPoll(self):
        # Status first: if the device is unplugged, read_value() fails and the
        # status says why. 'finally': if the master is down, read_status()
        # fails, and value should show that error too, not an old reading.
        try:
            self.read_status()
        finally:
            self.read_value()

    def read_value(self):
        data, valid = self.io.get_process_data(self.port, self.master_number)
        if not valid:
            raise ReadFailedError('the device marks its process data as invalid')
        return self.decode(data)

    def read_status(self):
        try:
            port_status = self.io.get_port_status(self.port, self.master_number)
        except CommunicationFailedError:
            self._online = False    # so identification is read again once the master is back
            raise
        if port_status != DEVICE_ONLINE:
            self._online = False
            return ERROR, f'port {self.port}: {port_status}'
        if not self._online:
            # The device is new to us: first poll, plugged in again, or the
            # master was restarted. It may be a different device, so read its
            # identification again.
            self.read_identification()
            self._online = True
        return self.device_status()

    @nopoll
    def read_identification(self):
        # Read by read_status() whenever the device (re)appears, not polled.
        return self.io.get_identification(self.port, self.master_number)

    def device_status(self):
        """SECoP status from the device's Device Status parameter (ISDU 36).

        Device Status is optional in IO-Link. If the device does not have it,
        stop asking and report IDLE.
        """
        if not self._has_device_status:
            return IDLE, ''
        try:
            data = self.io.get_isdu(self.port, ISDU_DEVICE_STATUS, master_number=self.master_number)
        except HTTPStatusError as exc:
            if iolink_error_code(exc) == ISDU_INDEX_NOT_AVAILABLE:
                self.log.info('device has no Device Status (ISDU 36), not asking again')
                self._has_device_status = False
                return IDLE, ''
            raise
        if not data:
            raise CommunicationFailedError('empty Device Status reply')
        return DEVICE_STATUS.get(data[0], (WARN, f'unknown device status {data[0]}'))


class IOLinkRawDevice(IOLinkDevice):
    """Any IO-Link device, with its raw process data bytes as value.

    The scan uses this for devices not in DEVICE_CLASSES, so you can see what a
    new device sends before writing a class with a proper decode().
    """
    value = Parameter('raw input process data, one number per byte',
                      ArrayOf(IntRange(0, 255), 0, 32))

    def decode(self, data):
        return list(data)


class PepperlFuchsRTD(IOLinkDevice):
    """Pepperl+Fuchs ICA-AI-RTD-IO-V1: RTD (e.g. PT100) to IO-Link converter."""

    value = Parameter('Temperature of RTD IO-Link device', FloatRange(unit='degC'))

    def decode(self, data):
        ''' Decode data from RTD device.

        The first two bytes are a 16-bit integer in 0.1 degC, e.g. [0, 239] is
        23.9 degC (checked against the master's own IODD decoding). It is read
        as signed so that temperatures below 0 degC come out negative. That has
        not been seen on hardware yet.
        '''
        return int.from_bytes(data[0:2], 'big', signed=True) / 10.0


class BalluffPressureSensor(IOLinkDevice):
    """ Balluff Pressure Sensor IP67, with display, -1..2 bar """

    value = Parameter('Pressure measured at IO-Link device', FloatRange(unit='mbar'))

    def decode(self, data):
        """Pressure from the first two bytes of the process data.

        The sensor's IODD (as decoded by the master) puts a signed 14-bit
        pressure in the upper bits and two switching-output bits below, e.g.
        [255, 212] -> -11. The unit is taken as mbar: 1 mbar steps fit the
        -1..2 bar range in 14 bits. Check both against the sensor's display.
        """
        return float(int.from_bytes(data[0:2], 'big', signed=True) >> 2)

    @staticmethod
    def from_twos_complement(value, bits=16):
        if value & (1 << (bits - 1)):
            value -= (1 << bits)
        return value