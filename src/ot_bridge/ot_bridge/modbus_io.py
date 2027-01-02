"""
modbus_io.py
What:  Register access for the Modbus map behind one interface: a pymodbus server context, an
       in-memory store for tests and a TCP client, plus reading and writing the command and status
       blocks.
Core:  Store, LocalStore, read_command, write_command, write_status, read_status
Shell: new_context, ContextStore, TcpStore, _call
"""

from ot_bridge.modbus_map import (
    COIL_COUNT,
    CellCommand,
    COMMAND_REGISTERS,
    STATUS_BASE,
    STATUS_HALTED,
    STATUS_REFERENCE_SEQ,
    STATUS_REGISTERS,
    STATUS_STEP_ACK,
)
from testbed_params import load

PARAMS = load("ot_bridge", "modbus_io")
MODBUS = load("common", "modbus")

FC_COIL = PARAMS.fc_coil
FC_DISCRETE = PARAMS.fc_discrete
FC_HOLDING = PARAMS.fc_holding
FC_INPUT = PARAMS.fc_input

HOLDING_SIZE = PARAMS.holding_size
INPUT_SIZE = PARAMS.input_size


def new_context():
    """
    Purpose:    Creates a pymodbus device context sized for the map.
    Input:      None.
    Output:     pymodbus device context.
    Complexity: O(registers).
    Hazards:    Supports both pymodbus class names (ModbusSlaveContext and ModbusDeviceContext).
    """
    from pymodbus.datastore import ModbusSequentialDataBlock

    try:
        from pymodbus.datastore import ModbusSlaveContext as DeviceContext
    except ImportError:
        from pymodbus.datastore import ModbusDeviceContext as DeviceContext
    return DeviceContext(
        co=ModbusSequentialDataBlock(0x00, [0] * COIL_COUNT),
        di=ModbusSequentialDataBlock(0x00, [0] * COIL_COUNT),
        hr=ModbusSequentialDataBlock(0x00, [0] * HOLDING_SIZE),
        ir=ModbusSequentialDataBlock(0x00, [0] * INPUT_SIZE),
    )


class Store:
    """Interface every register store implements."""

    def read_holding(self, address, count):
        """
        Purpose:    Reads holding registers.
        Input:      address int; count int.
        Output:     list of int.
        Complexity: O(count).
        Hazards:    NotImplementedError in the base class.
        """
        raise NotImplementedError

    def write_holding(self, address, values):
        """
        Purpose:    Writes holding registers.
        Input:      address int; values sequence of int.
        Output:     None.
        Complexity: O(len(values)).
        Hazards:    NotImplementedError in the base class.
        """
        raise NotImplementedError

    def read_coil(self, address):
        """
        Purpose:    Reads one coil.
        Input:      address int.
        Output:     bool.
        Complexity: O(1).
        Hazards:    NotImplementedError in the base class.
        """
        raise NotImplementedError

    def write_coil(self, address, value):
        """
        Purpose:    Writes one coil.
        Input:      address int; value bool.
        Output:     None.
        Complexity: O(1).
        Hazards:    NotImplementedError in the base class.
        """
        raise NotImplementedError

    def read_input(self, address, count):
        """
        Purpose:    Reads input registers.
        Input:      address int; count int.
        Output:     list of int.
        Complexity: O(count).
        Hazards:    NotImplementedError in the base class.
        """
        raise NotImplementedError

    def write_input(self, address, values):
        """
        Purpose:    Writes input registers.
        Input:      address int; values sequence of int.
        Output:     None.
        Complexity: O(len(values)).
        Hazards:    NotImplementedError in the base class.
        """
        raise NotImplementedError


class ContextStore(Store):
    """Store backed by a pymodbus server context, used by servers."""

    def __init__(self, context=None):
        """
        Purpose:    Wraps a context, or a new one.
        Input:      context device context or None.
        Output:     None.
        Complexity: O(1).
        Hazards:    None.
        """
        self.context = context if context is not None else new_context()

    def read_holding(self, address, count):
        """
        Purpose:    Reads holding registers from the context.
        Input:      address int; count int.
        Output:     list of int.
        Complexity: O(count).
        Hazards:    None.
        """
        return list(self.context.getValues(FC_HOLDING, address, count=count))

    def write_holding(self, address, values):
        """
        Purpose:    Writes holding registers into the context.
        Input:      address int; values sequence of int.
        Output:     None.
        Complexity: O(len(values)).
        Hazards:    None.
        """
        self.context.setValues(FC_HOLDING, address, list(values))

    def read_coil(self, address):
        """
        Purpose:    Reads one coil from the context.
        Input:      address int.
        Output:     bool.
        Complexity: O(1).
        Hazards:    None.
        """
        return bool(self.context.getValues(FC_COIL, address, count=1)[0])

    def write_coil(self, address, value):
        """
        Purpose:    Writes one coil into the context.
        Input:      address int; value bool.
        Output:     None.
        Complexity: O(1).
        Hazards:    None.
        """
        self.context.setValues(FC_COIL, address, [1 if value else 0])

    def read_input(self, address, count):
        """
        Purpose:    Reads input registers from the context.
        Input:      address int; count int.
        Output:     list of int.
        Complexity: O(count).
        Hazards:    None.
        """
        return list(self.context.getValues(FC_INPUT, address, count=count))

    def write_input(self, address, values):
        """
        Purpose:    Writes input registers into the context.
        Input:      address int; values sequence of int.
        Output:     None.
        Complexity: O(len(values)).
        Hazards:    None.
        """
        self.context.setValues(FC_INPUT, address, list(values))


class LocalStore(Store):
    """In-memory store for tests, without pymodbus."""

    def __init__(self):
        """
        Purpose:    Creates zeroed registers and coils.
        Input:      None.
        Output:     None.
        Complexity: O(registers).
        Hazards:    None.
        """
        self._hr = [0] * HOLDING_SIZE
        self._co = [0] * COIL_COUNT
        self._ir = [0] * INPUT_SIZE

    def read_holding(self, address, count):
        """
        Purpose:    Reads holding registers.
        Input:      address int; count int.
        Output:     list of int.
        Complexity: O(count).
        Hazards:    Reads past the end return fewer values.
        """
        return list(self._hr[address : address + count])

    def write_holding(self, address, values):
        """
        Purpose:    Writes holding registers, masked to 16 bits.
        Input:      address int; values sequence of int.
        Output:     None.
        Complexity: O(len(values)).
        Hazards:    None.
        """
        self._hr[address : address + len(values)] = [int(v) & MODBUS.u16_max for v in values]

    def read_coil(self, address):
        """
        Purpose:    Reads one coil.
        Input:      address int.
        Output:     bool.
        Complexity: O(1).
        Hazards:    IndexError past the last coil.
        """
        return bool(self._co[address])

    def write_coil(self, address, value):
        """
        Purpose:    Writes one coil.
        Input:      address int; value bool.
        Output:     None.
        Complexity: O(1).
        Hazards:    IndexError past the last coil.
        """
        self._co[address] = 1 if value else 0

    def read_input(self, address, count):
        """
        Purpose:    Reads input registers.
        Input:      address int; count int.
        Output:     list of int.
        Complexity: O(count).
        Hazards:    None.
        """
        return list(self._ir[address : address + count])

    def write_input(self, address, values):
        """
        Purpose:    Writes input registers, masked to 16 bits.
        Input:      address int; values sequence of int.
        Output:     None.
        Complexity: O(len(values)).
        Hazards:    None.
        """
        self._ir[address : address + len(values)] = [int(v) & MODBUS.u16_max for v in values]


def _call(method, *args, device_id, **kwargs):
    """
    Purpose:    Calls a pymodbus client method with the device-id keyword this pymodbus version
                accepts (device_id, slave or unit).
    Input:      method callable; args; device_id int; kwargs.
    Output:     the method's result.
    Complexity: Up to three calls.
    Hazards:    A TypeError from inside the method is mistaken for a keyword mismatch. IOError when
                the server cannot be reached; pymodbus raises its own type, which is not one.
    """
    from pymodbus.exceptions import ModbusException

    try:
        try:
            return method(*args, device_id=device_id, **kwargs)
        except TypeError:
            try:
                return method(*args, slave=device_id, **kwargs)
            except TypeError:
                return method(*args, unit=device_id, **kwargs)
    except ModbusException as error:
        raise IOError(str(error)) from error


class TcpStore(Store):
    """Store backed by a Modbus TCP client, used by clients of the PLC."""

    def __init__(self, host, port=MODBUS.port, device_id=1, timeout=PARAMS.timeout_s):
        """
        Purpose:    Creates the client (not yet connected).
        Input:      host str; port int; device_id int; timeout float s.
        Output:     None.
        Complexity: O(1).
        Hazards:    None.
        """
        from pymodbus.client import ModbusTcpClient

        self.client = ModbusTcpClient(host, port=port, timeout=timeout)
        self.device_id = device_id

    def connect(self):
        """
        Purpose:    Connects to the server.
        Input:      None.
        Output:     bool, connected or not.
        Complexity: One TCP connect.
        Hazards:    None.
        """
        return self.client.connect()

    def close(self):
        """
        Purpose:    Closes the connection.
        Input:      None.
        Output:     None.
        Complexity: O(1).
        Hazards:    None.
        """
        self.client.close()

    def read_holding(self, address, count):
        """
        Purpose:    Reads holding registers over TCP.
        Input:      address int; count int.
        Output:     list of int.
        Complexity: One request.
        Hazards:    IOError on a Modbus error reply.
        """
        rr = _call(
            self.client.read_holding_registers, address, count=count, device_id=self.device_id
        )
        if rr.isError():
            raise IOError(f"read_holding {address}+{count}: {rr}")
        return list(rr.registers)

    def write_holding(self, address, values):
        """
        Purpose:    Writes holding registers over TCP.
        Input:      address int; values sequence of int.
        Output:     None.
        Complexity: One request.
        Hazards:    IOError on a Modbus error reply.
        """
        rr = _call(self.client.write_registers, address, list(values), device_id=self.device_id)
        if rr.isError():
            raise IOError(f"write_holding {address}: {rr}")

    def read_coil(self, address):
        """
        Purpose:    Reads one coil over TCP.
        Input:      address int.
        Output:     bool.
        Complexity: One request.
        Hazards:    IOError on a Modbus error reply.
        """
        rr = _call(self.client.read_coils, address, count=1, device_id=self.device_id)
        if rr.isError():
            raise IOError(f"read_coil {address}: {rr}")
        return bool(rr.bits[0])

    def write_coil(self, address, value):
        """
        Purpose:    Writes one coil over TCP.
        Input:      address int; value bool.
        Output:     None.
        Complexity: One request.
        Hazards:    IOError on a Modbus error reply.
        """
        rr = _call(self.client.write_coil, address, bool(value), device_id=self.device_id)
        if rr.isError():
            raise IOError(f"write_coil {address}: {rr}")

    def read_input(self, address, count):
        """
        Purpose:    Reads input registers over TCP.
        Input:      address int; count int.
        Output:     list of int.
        Complexity: One request.
        Hazards:    IOError on a Modbus error reply.
        """
        rr = _call(
            self.client.read_input_registers, address, count=count, device_id=self.device_id
        )
        if rr.isError():
            raise IOError(f"read_input {address}+{count}: {rr}")
        return list(rr.registers)


def write_command(store, command):
    """
    Purpose:    Writes a command block at address 0.
    Input:      store Store; command CellCommand.
    Output:     None.
    Complexity: O(registers).
    Hazards:    None.
    """
    store.write_holding(0, command.to_registers())


def read_command(store):
    """
    Purpose:    Reads the command block at address 0.
    Input:      store Store.
    Output:     CellCommand.
    Complexity: O(registers).
    Hazards:    IOError from TCP stores.
    """
    return CellCommand.from_registers(store.read_holding(0, COMMAND_REGISTERS))


def write_status(store, halted, step_ack, reference_seq):
    """
    Purpose:    Writes the robot's status block for the PLC.
    Input:      store Store; halted bool; step_ack int; reference_seq int.
    Output:     None.
    Complexity: O(1).
    Hazards:    None.
    """
    values = [0] * STATUS_REGISTERS
    values[STATUS_HALTED] = 1 if halted else 0
    values[STATUS_STEP_ACK] = int(step_ack) & MODBUS.u16_max
    values[STATUS_REFERENCE_SEQ] = int(reference_seq) & MODBUS.u16_max
    store.write_holding(STATUS_BASE, values)


def read_status(store):
    """
    Purpose:    Reads the robot's status block.
    Input:      store Store.
    Output:     dict with halted, step_ack and reference_seq.
    Complexity: O(1).
    Hazards:    IOError from TCP stores.
    """
    values = store.read_holding(STATUS_BASE, STATUS_REGISTERS)
    return {
        "halted": bool(values[STATUS_HALTED]),
        "step_ack": values[STATUS_STEP_ACK],
        "reference_seq": values[STATUS_REFERENCE_SEQ],
    }
