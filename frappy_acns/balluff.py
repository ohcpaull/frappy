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
"""Balluff-specific additions to the IO-Link driver in IOLink.py.

Everything here uses Balluff's own REST API (/api/balluff/v1), so it only
works on a Balluff master. The standard JSON Integration API (/iolink/v1) is
handled in IOLink.py and works on any master that implements it.

Tested on a BNI XG5-538-0B5-R067, firmware 1.4.2.
"""

from .IOLink import IOLinkMaster
from frappy.core import Parameter, Property, StringType, FloatRange, StructOf, WARN
from frappy.errors import CommunicationFailedError


# Balluff sends diagnostics in small units, e.g. {"value": 24392, "unit": "mV"}.
# Factor from the unit Balluff sends to the unit of the parameter.
UNIT_FACTORS = {
    'mV': 0.001,    # -> V
    'mA': 0.001,    # -> A
    'm°C': 0.001,   # -> degC
    'h': 1,         # -> h
}

# JSON key in the /diagnostics reply -> member of BalluffMaster.diagnostics
DIAGNOSTICS_KEYS = {
    'supplyVoltage': 'supply_voltage',
    'supplyCurrent': 'supply_current',
    'actuatorVoltage': 'actuator_voltage',
    'actuatorCurrent': 'actuator_current',
    'internalTemperature': 'internal_temperature',
    'operatingHoursCounter': 'operating_hours',
}


def parse_diagnostics(reply):
    """/api/balluff/v1/diagnostics reply -> dict for BalluffMaster.diagnostics (V, A, degC, h)."""
    result = {}
    for key, name in DIAGNOSTICS_KEYS.items():
        try:
            item = reply[key]
            result[name] = item['value'] * UNIT_FACTORS[item['unit']]
        except (KeyError, TypeError) as exc:
            # also raised for a unit not in UNIT_FACTORS, rather than guessing
            raise CommunicationFailedError(f'unexpected {key} in Balluff diagnostics: {reply!r}') from exc
    return result


class BalluffMaster(IOLinkMaster):
    """IOLinkMaster plus the diagnostics only Balluff's own API has.

    diagnostics: sensor supply and actuator supply voltage and current,
    internal temperature and operating hours. status: WARN when the master
    reports its own health as anything other than NORMAL. Everything else,
    including the port scan, comes unchanged from IOLinkMaster.
    """
    balluff_path = Property("root of Balluff's own REST API", StringType(), default='/api/balluff/v1')

    diagnostics = Parameter(
        'supply, actuator and temperature diagnostics of the master',
        StructOf(
            supply_voltage=FloatRange(unit='V'),
            supply_current=FloatRange(unit='A'),
            actuator_voltage=FloatRange(unit='V'),
            actuator_current=FloatRange(unit='A'),
            internal_temperature=FloatRange(unit='degC'),
            operating_hours=FloatRange(unit='h'),
        ),
    )

    def read_diagnostics(self):
        return parse_diagnostics(self.io.get(f'{self.balluff_path}/diagnostics'))

    def read_status(self):
        reply = self.io.get(f'{self.balluff_path}/diagnostics/health')
        try:
            health = str(reply['health'])
        except (KeyError, TypeError) as exc:
            raise CommunicationFailedError(f'unexpected health reply: {reply!r}') from exc
        # Only 'NORMAL_0' has been seen so far. Anything else means the master
        # itself reports a problem.
        if not health.startswith('NORMAL'):
            return WARN, f'master health: {health}'
        return super().read_status()
