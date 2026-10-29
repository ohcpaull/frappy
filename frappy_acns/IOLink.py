from .rest import RestIO
from frappy.core import Module, HasIO, StringType, IntRange, FloatRange, ArrayOf, StructOf, Parameter, \
    nopoll, IDLE, WARN, ERROR, Readable, Property
from frappy.errors import CommunicationFailedError
from urllib.parse import urljoin

class IOLinkBase(HasIO, Readable):
    ioClass = RestIO

    base_path = Property('base path for IO-Link API', StringType('/iolink/v1'))
    master_number = Parameter('IO-Link master number', IntRange(), readonly=True)

    def get_master_number(self):
        path = urljoin(self.base_path,"/masters")
        response = self.io.get(path)

        self.master_number = response[0]["masterNumber"]

    def initModule(self):

        super().initModule()

        self.get_master_number()

class IOLinkMaster(IOLinkBase):

    ports = Parameter('Port configuration')


class IOLinkDevice(IOLinkBase):


    port = Property('port on the master IO-Link that the device is plugged into',
                    IntRange(1,16), default=None)

    def decode(self, data):
        raise NotImplementedError

    def read_isdu(self, port, index, subindex=None):
        ''' Read one ISDU parameter (index is decimal). Returns raw bytes'''
        path = f"/devices/{self._alias(port)}/parameters/{index}"
        if subindex is not None:
            path + f'/subindices/{subindex}'
        return bytes(self.get(f'{path}/value')['value'])
    
    def read_value(self):
        data, valid = self.io.get_process_data(self.port)
        return self.decode(data)


class PepperlFuchsRTD(IOLinkDevice):

    value = Parameter('Temperature of RTD IO-Link device', FloatRange())


    def decode(self, data):
        ''' Decode data from RTD device. Deivce returns integer that needs to be divided by 10. '''
        return float(data/10.0)

    def read_status(self):
        response = self.io.get_process_data()