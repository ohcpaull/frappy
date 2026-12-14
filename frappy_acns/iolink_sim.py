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
"""Simulated Balluff BNI XG5-538 IO-Link master (REST over HTTP).

Stands in for the master and the devices plugged into it, so
:mod:`frappy_acns.IOLink` and :mod:`frappy_acns.balluff` (``IOLinkIO``,
``BalluffMaster`` with its port scan, ``IOLinkDevice`` subclasses) run
unchanged. The replies copy the ones captured from the real master on
2026-10-29 (``test/test_iolink.py``).

Served, all GET:

- ``/iolink/v1/devices``, ``/iolink/v1/gateway/identification``
- ``/iolink/v1/masters/1/ports`` and ``.../ports/<n>/status``
- ``/iolink/v1/devices/<alias>/identification``
- ``/iolink/v1/devices/<alias>/processdata/getdata/value`` -> ``{"ioLink": {"valid", "value"}}``
- ``/iolink/v1/devices/<alias>/parameters/<index>[/subindices/<sub>]/value``
  (ISDU; HTTP 400 with IO-Link error 0x8011 for an index the device lacks)
- ``/api/balluff/v1/diagnostics`` and ``.../diagnostics/health``

Ports, as on the real master that day:

====  =====================================  ==========================================
port  device                                 process data
====  =====================================  ==========================================
1     Banner S15C (no class: raw)            2 bytes
3     -- deactivated --
5     Balluff BSP pressure sensor -1..2 bar  int16: pressure (mbar) << 2 | 2 switch bits
7     Pepperl+Fuchs ICA-AI-RTD-IO-V1 (PT100) int16: temperature in 0.1 degC
====  =====================================  ==========================================

The RTD has no Device Status (ISDU 36), so the driver stops asking for it, as
on the real device. The pressure sensor has one.

Simulation controls (on :class:`IOLinkMasterSim`): ``temperature``,
``pressure``, ``health``, and the commands ``unplug`` / ``plug``.

Standalone::

    python -m frappy_acns.iolink_sim --port 8080
"""

import math
import random
import re

from frappy.core import Command, FloatRange, IntRange, Parameter, StringType
from frappy_acns.simserver import HttpProtocol, SimModel, SimServer, serve_forever, \
    standalone_parser

INDEX_NOT_AVAILABLE = {'code': 311, 'message': 'IO-Link parameter access error',
                       'iolinkError': {'code': 0x8011, 'message': 'Index not available'}}
NO_DEVICE = {'code': 313, 'message': 'no device on this port'}

GATEWAY_IDENT = {
    'vendorName': 'Balluff GmbH', 'productName': 'BNI XG5-538-0B5-R067',
    'productId': 'BNI00HL', 'serialNumber': 'SIM0001', 'hardwareRevision': '1',
    'firmwareRevision': '1.4.2', 'macAddress': '00:19:31:00:00:01',
    'productInstanceUri': 'http://www.balluff.com/sim'}

BANNER_IDENT = {
    'vendorId': 451, 'deviceId': 659467, 'vendorName': 'Banner Engineering Corporation',
    'productName': 'S15C', 'productId': 'S15C-B21-KQ', 'serialNumber': '20251215213141',
    'firmwareRevision': '3.0.23'}

PRESSURE_IDENT = {
    'vendorId': 888, 'deviceId': 70185, 'vendorName': 'Balluff GmbH',
    'vendorText': 'www.balluff.com', 'productName': 'BSP V002-EV009-P00S2B-S4',
    'productId': 'BSP00YR', 'productText': 'Pressure Sensor IP67, with display, -1..2 bar',
    'serialNumber': '11537087', 'hardwareRevision': 'v1.2', 'firmwareRevision': 'n011',
    'applicationSpecificTag': 'xxx', 'ioLinkRevision': '1.1'}

RTD_IDENT = {'vendorId': 1, 'deviceId': 984323, 'vendorName': 'Pepperl+Fuchs',
             'productName': 'ICA-AI-RTD-IO-V1', 'serialNumber': '40000123',
             'firmwareRevision': '1.1.0', 'ioLinkRevision': '1.1'}


def int16_bytes(value):
    return list((int(value) & 0xFFFF).to_bytes(2, 'big'))


class Device:
    """An IO-Link device: identification, process data, ISDU parameters."""
    ident = {}
    device_status = 0       # ISDU 36, or None if the device does not have it

    def __init__(self, model):
        self.model = model

    def process_data(self):
        raise NotImplementedError

    def isdu(self, index, subindex):
        if index == 36 and self.device_status is not None:
            return [self.device_status]
        if index == 16:  # vendor name, mandatory on every device
            return list(self.ident.get('vendorName', '').encode())
        return None


class Banner(Device):
    ident = BANNER_IDENT

    def process_data(self):
        return [0, 1]


class PressureSensor(Device):
    ident = PRESSURE_IDENT

    def process_data(self):
        mbar = round(self.model.pressure + random.gauss(0, self.model.noise))
        mbar = max(-1000, min(2000, mbar))
        switch_bits = 0b01 if mbar > 0 else 0b00
        return int16_bytes(mbar << 2 | switch_bits)


class RTD(Device):
    ident = RTD_IDENT
    device_status = None

    def process_data(self):
        # a slow wobble, so a plot shows it is alive
        temp = self.model.temperature + 0.2 * math.sin(self.model.t / 60.0)
        return int16_bytes(round(temp * 10))


class IOLinkModel(SimModel):
    """One master (number 1) with 8 ports."""
    nports = 8

    def __init__(self, temperature=23.9, pressure=-11.0, noise=0.5):
        super().__init__()
        self.temperature = temperature
        self.pressure = pressure
        self.noise = noise
        self.health = 'NORMAL'
        self.devices = {1: Banner(self), 5: PressureSensor(self), 7: RTD(self)}
        self.deactivated = {3}
        self.unplugged = set()

    def alias(self, port):
        return f'master1port{port}'

    def port_status(self, port):
        if port in self.deactivated:
            return 'DEACTIVATED'
        if port in self.devices and port not in self.unplugged:
            return 'DEVICE_ONLINE'
        return 'NO_DEVICE'

    def device(self, alias):
        """the device for an alias: (status, device or error reply)"""
        match = re.fullmatch(r'master1port(\d+)', alias)
        if not match or not 1 <= int(match.group(1)) <= self.nports:
            return 404, {'code': 404, 'message': f'unknown device {alias}'}
        port = int(match.group(1))
        if self.port_status(port) != 'DEVICE_ONLINE':
            return 400, NO_DEVICE
        return 200, self.devices[port]

    def handle(self, method, path, query, body):
        if method != 'GET':
            return 405, {'code': 405, 'message': 'only GET is simulated'}
        with self.lock:
            self.advance()
            return self.get(path.rstrip('/'))

    def get(self, path):  # pylint: disable=too-many-return-statements
        if path == '/iolink/v1/devices':
            return 200, [{'deviceAlias': self.alias(n), 'portNumber': n, 'masterNumber': 1}
                         for n in range(1, self.nports + 1)]
        if path == '/iolink/v1/gateway/identification':
            return 200, GATEWAY_IDENT
        if path == '/iolink/v1/masters/1/ports':
            return 200, [{'portNumber': n, 'statusInfo': self.port_status(n),
                          'deviceAlias': self.alias(n)} for n in range(1, self.nports + 1)]
        match = re.fullmatch(r'/iolink/v1/masters/1/ports/(\d+)/status', path)
        if match:
            port = int(match.group(1))
            if not 1 <= port <= self.nports:
                return 404, {'code': 404, 'message': f'no port {port}'}
            return 200, {'statusInfo': self.port_status(port)}
        match = re.fullmatch(r'/iolink/v1/devices/([^/]+)/(.*)', path)
        if match:
            status, device = self.device(match.group(1))
            if status != 200:
                return status, device
            rest = match.group(2)
            if rest == 'identification':
                return 200, dict(device.ident)
            if rest == 'processdata/getdata/value':
                return 200, {'ioLink': {'valid': True, 'value': device.process_data()}}
            match = re.fullmatch(r'parameters/(\d+)(?:/subindices/(\d+))?/value', rest)
            if match:
                value = device.isdu(int(match.group(1)), match.group(2))
                if value is None:
                    return 400, INDEX_NOT_AVAILABLE
                return 200, {'value': value}
        if path == '/api/balluff/v1/diagnostics':
            return 200, {
                'sysUptime': {'value': int(self.t * 1000) % 2**31, 'unit': 'ms'},
                'supplyVoltage': {'value': 24392, 'unit': 'mV'},
                'actuatorVoltage': {'value': 24549, 'unit': 'mV'},
                'supplyCurrent': {'value': 368, 'unit': 'mA'},
                'actuatorCurrent': {'value': 52, 'unit': 'mA'},
                'internalTemperature': {'value': 44069, 'unit': 'm°C'},
                'operatingHoursCounter': {'value': 823, 'unit': 'h'}}
        if path == '/api/balluff/v1/diagnostics/health':
            return 200, {'health': self.health}
        return 404, {'code': 404, 'message': f'no such resource: {path}'}


class IOLinkMasterSim(SimServer):
    """Simulated Balluff IO-Link master with four ports in use, REST over HTTP.

    Point the IOLinkIO uri at http://127.0.0.1:<port>.
    """
    temperature = Parameter('temperature at the PT100 on port 7', FloatRange(-50, 400, unit='degC'),
                            readonly=False, default=23.9)
    pressure = Parameter('pressure at the sensor on port 5', FloatRange(-1000, 2000, unit='mbar'),
                         readonly=False, default=-11.0)
    health = Parameter("the master's own health: anything but NORMAL gives WARN on the master",
                       StringType(), readonly=False, default='NORMAL')

    def create_model(self):
        return IOLinkModel(self.temperature, self.pressure)

    def create_protocol(self):
        return HttpProtocol(self.model.handle)

    def _set(self, name, value):
        with self.model.lock:
            setattr(self.model, name, value)
        return value

    def write_temperature(self, value):
        return self._set('temperature', value)

    def write_pressure(self, value):
        return self._set('pressure', value)

    def write_health(self, value):
        return self._set('health', value)

    @Command(IntRange(1, 8))
    def unplug(self, port):
        """unplug the device on a port"""
        with self.model.lock:
            self.model.unplugged.add(port)

    @Command(IntRange(1, 8))
    def plug(self, port):
        """plug the device on a port back in"""
        with self.model.lock:
            self.model.unplugged.discard(port)


def main():
    parser = standalone_parser(__doc__.splitlines()[0], 8080)
    args = parser.parse_args()
    model = IOLinkModel()
    serve_forever(lambda: HttpProtocol(model.handle), args.host, args.port,
                  'simulated Balluff IO-Link master')


if __name__ == '__main__':
    main()
