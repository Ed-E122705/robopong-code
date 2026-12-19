"""A fake STS3215 bus at the byte level, for the unit tests and `sts_gripper_check.py --sim`.

It decodes the packets StsBus writes, keeps a register image per servo and answers like
the real servos (broadcast sync writes get no reply). Every read of the present position
moves each torqued servo one tick toward its goal at its goal speed. An `obstacle`
position stops a finger there, as a ball between the fingers would.
"""

import struct

from .sts_gripper import (BROADCAST_ID, INST_PING, INST_READ, INST_SYNC_WRITE, INST_WRITE,
                          REG_GOAL_POSITION, REG_GOAL_SPEED, REG_LOCK, REG_MAX_ANGLE, REG_MIN_ANGLE,
                          REG_MODE, REG_PRESENT_LOAD, REG_PRESENT_POSITION, REG_PRESENT_TEMPERATURE,
                          REG_PRESENT_VOLTAGE, REG_TORQUE_ENABLE, REG_TORQUE_LIMIT, checksum)


class SimServo:
    def __init__(self, servo_id, position, min_angle=0, max_angle=4095, voltage=12.0):
        self.id = servo_id
        self.mem = bytearray(80)
        self.mem[5] = servo_id
        self.set_u16(REG_MIN_ANGLE, min_angle)
        self.set_u16(REG_MAX_ANGLE, max_angle)
        self.mem[REG_MODE] = 0
        self.mem[REG_LOCK] = 1
        self.set_u16(REG_PRESENT_POSITION, position)
        self.set_u16(REG_GOAL_POSITION, 0)      # a stale goal: enabling torque must not jump here
        self.set_u16(REG_TORQUE_LIMIT, 1000)
        self.mem[REG_PRESENT_VOLTAGE] = int(round(voltage * 10))
        self.mem[REG_PRESENT_TEMPERATURE] = 30
        self.error = 0
        self.obstacle = None
        self._free_side = 0
        self.eeprom_writes = []

    def u16(self, address):
        return struct.unpack_from('<H', self.mem, address)[0]

    def set_u16(self, address, value):
        struct.pack_into('<H', self.mem, address, value)

    @property
    def position(self):
        return self.u16(REG_PRESENT_POSITION)

    def place_obstacle(self, position):
        self.obstacle = position
        self._free_side = 1 if self.position > position else -1

    def tick(self, dt):
        if not self.mem[REG_TORQUE_ENABLE]:
            self.set_u16(REG_PRESENT_LOAD, 0)
            return
        pos, goal = self.position, self.u16(REG_GOAL_POSITION)
        speed = self.u16(REG_GOAL_SPEED) or 3400
        step = max(1, int(speed * dt))
        new = pos + max(-step, min(step, goal - pos))
        blocked = False
        if self.obstacle is not None and new != self.obstacle:
            side = 1 if new > self.obstacle else -1
            if side != self._free_side:
                new, blocked = self.obstacle, True
        if self.obstacle is not None and new == self.obstacle and goal != self.obstacle:
            blocked = (1 if goal > self.obstacle else -1) != self._free_side
        self.set_u16(REG_PRESENT_POSITION, new)
        self.set_u16(REG_PRESENT_LOAD, self.u16(REG_TORQUE_LIMIT) if blocked else 20)

    def write(self, address, data):
        if address < 40 and self.mem[REG_LOCK]:
            return          # EEPROM is locked: real servos ignore the write
        if address < 40:
            self.eeprom_writes.append((address, bytes(data)))
        self.mem[address:address + len(data)] = data


class FakeStsTransport:
    def __init__(self, servos, dt=0.01):
        self.servos = {s.id: s for s in servos}
        self.dt = dt
        self.rx = bytearray()
        self.packets = []      # (id, instruction, params) for every packet written
        self.closed = False
        self.silent = set()    # ids that never answer (unplugged cable)

    def write(self, data):
        data = bytes(data)
        while data:
            if data[:2] != b'\xff\xff':
                raise AssertionError(f'bad header {data.hex(" ")}')
            length = data[3]
            packet, data = data[:4 + length], data[4 + length:]
            if checksum(packet[2:-1]) != packet[-1]:
                raise AssertionError(f'bad checksum {packet.hex(" ")}')
            self._handle(packet[2], packet[4], packet[5:-1])

    def _reply(self, servo, params=b''):
        if servo.id in self.silent:
            return
        body = bytes([servo.id, len(params) + 2, servo.error]) + bytes(params)
        self.rx.extend(b'\xff\xff' + body + bytes([checksum(body)]))

    def _handle(self, servo_id, instruction, params):
        self.packets.append((servo_id, instruction, bytes(params)))
        if instruction == INST_SYNC_WRITE and servo_id == BROADCAST_ID:
            address, size = params[0], params[1]
            for i in range(2, len(params), size + 1):
                servo = self.servos.get(params[i])
                if servo is not None:
                    servo.write(address, params[i + 1:i + 1 + size])
            return
        servo = self.servos.get(servo_id)
        if servo is None:
            return
        if instruction == INST_PING:
            self._reply(servo)
        elif instruction == INST_READ:
            address, size = params[0], params[1]
            if address == REG_PRESENT_POSITION:
                servo.tick(self.dt)
            self._reply(servo, servo.mem[address:address + size])
        elif instruction == INST_WRITE:
            servo.write(params[0], params[1:])
            self._reply(servo)

    def read(self, count, timeout):
        out = bytes(self.rx[:count])
        del self.rx[:count]
        return out

    def flush_input(self):
        self.rx.clear()

    def close(self):
        self.closed = True


class FakeClock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now

    def sleep(self, seconds):
        self.now += max(seconds, 0.001)


def sim_servos(config, at='open'):
    """One SimServo per configured finger, starting at the open (or closed) position."""
    positions = config.open_positions if at == 'open' else config.closed_positions
    return [SimServo(i, p) for i, p in zip(config.ids, positions)]


def make_sim_gripper(gc, ball=False, **kwargs):
    """A StsGripper on simulated servos for GripperConfig gc; ball=True puts the ball between the fingers."""
    from .grip import width_to_count
    from .sts_gripper import StsGripper, sts_config_from_dict
    config = sts_config_from_dict(gc.sts)
    servos = sim_servos(config)
    if ball:
        probe = StsGripper(config, transport=FakeStsTransport([]))
        for servo, p in zip(servos, probe.count_to_positions(width_to_count(gc.ball_diameter_mm, gc))):
            servo.place_obstacle(p)
    return StsGripper(config, transport=FakeStsTransport(servos), **kwargs)
