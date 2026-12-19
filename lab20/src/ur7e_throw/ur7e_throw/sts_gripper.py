"""Custom three-finger gripper: Feetech STS3215 servos on a Waveshare bus-servo adapter.

The adapter shows up as USB 1a86:55d3 -> /dev/ttyACM0 (jumper on B = USB). The servos talk
the Feetech half-duplex protocol at 1 Mbaud. Only the Python standard library is used
(the lab machines have no pyserial).

StsGripper exposes the same methods as hande.HandE, so fitted_ros / pick_ros / the tools
work with either gripper:

    require_active()        check every servo, then hold the current pose with torque on
    move(count, speed, force) -> OBJ status (3 = reached, 2 = stalled closing, 1 = stalled opening)
    open(gc, wait=True)     wait=False is the throw release: ONE broadcast packet, no reply read
    grip_ball(gc)           -> (accepted, width_mm, reason); reopens if rejected
    get('POS' | 'PRE' | 'OBJ' | 'STA' | 'FLT')
    close()                 closes the port and leaves the torque ON (a held ball is not dropped)

"count" is the Hand-E scale kept by grip.py: 0 = fully open, 255 = fully closed. Each servo
maps it linearly between its own calibrated open and closed positions, so fingers that
close with decreasing encoder counts work the same as ones that close with increasing counts.

Speed 0..255 maps to 0..max_speed steps/s. The Hand-E "force" request does not apply; the
grip strength is the servo torque limit (sts.grip_torque_limit, 0..1000 = 0..100 %). Keep it
below the servo's overload threshold (80 % by default) or the servo will cut its own torque
after a couple of seconds holding the ball.
"""

import os
import select
import struct
import termios
import time
from dataclasses import dataclass, field

from .grip import grip_accepted, grip_target_count
from .hande import GripperError

# ---- STS3215 control table (Feetech SMS/STS series) ----
REG_ID = 5
REG_MIN_ANGLE = 9          # 2 bytes, EEPROM
REG_MAX_ANGLE = 11         # 2 bytes, EEPROM
REG_MODE = 33              # 0 = position mode
REG_TORQUE_ENABLE = 40     # 0 off, 1 on, 128 = "this position is the middle (2048)"
REG_ACCELERATION = 41      # 41..49 are written together by every move:
REG_GOAL_POSITION = 42     #   acc(1) goal(2) time(2) speed(2) torque_limit(2)
REG_GOAL_TIME = 44
REG_GOAL_SPEED = 46
REG_TORQUE_LIMIT = 48
REG_LOCK = 55              # 0 = EEPROM writable, 1 = locked
REG_PRESENT_POSITION = 56
REG_PRESENT_SPEED = 58
REG_PRESENT_LOAD = 60
REG_PRESENT_VOLTAGE = 62   # 0.1 V
REG_PRESENT_TEMPERATURE = 63
REG_MOVING = 66
REG_PRESENT_CURRENT = 69

INST_PING = 0x01
INST_READ = 0x02
INST_WRITE = 0x03
INST_SYNC_WRITE = 0x83
BROADCAST_ID = 0xFE

ERROR_BITS = {0: 'input voltage', 1: 'angle sensor', 2: 'overheat', 3: 'overcurrent', 5: 'overload'}

POSITION_MAX = 4095


def checksum(body):
    return (~sum(body)) & 0xFF


def make_packet(servo_id, instruction, params=b''):
    body = bytes([servo_id, len(params) + 2, instruction]) + bytes(params)
    return b'\xff\xff' + body + bytes([checksum(body)])


def decode_error(status):
    names = [name for bit, name in ERROR_BITS.items() if status & (1 << bit)]
    return ', '.join(names) if names else f'0x{status:02x}'


def signed(raw, sign_bit):
    """Feetech sign-magnitude: bit `sign_bit` is the sign, the rest the magnitude."""
    magnitude = raw & ((1 << sign_bit) - 1)
    return -magnitude if raw & (1 << sign_bit) else magnitude


# ---- transport ----

class SerialPort:
    """Raw 8N1 serial port through termios (no pyserial)."""

    def __init__(self, port, baudrate=1_000_000):
        speed = getattr(termios, f'B{baudrate}', None)
        if speed is None:
            raise GripperError(f'Unsupported baud rate {baudrate}')
        try:
            self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        except PermissionError as exc:
            raise GripperError(
                f'Permission denied on {port}. Only c105-8 has the lab\'s USB rule for the Waveshare '
                f'adapter; elsewhere ask for access (sudo setfacl -m "u:$USER:rw" {port}).') from exc
        except OSError as exc:
            raise GripperError(
                f'Cannot open {port}: {exc}. Is the Waveshare plugged into THIS computer '
                '(lsusb -d 1a86:55d3) and is the port name right (ls /dev/ttyACM*)?') from exc
        try:
            self._original = termios.tcgetattr(self.fd)
            attrs = termios.tcgetattr(self.fd)
            attrs[0] = attrs[1] = attrs[3] = 0
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            attrs[4] = attrs[5] = speed
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        except termios.error as exc:
            os.close(self.fd)
            raise GripperError(f'Cannot configure {port}: {exc}') from exc

    def write(self, data):
        view = memoryview(data)
        while view:
            try:
                n = os.write(self.fd, view)
            except BlockingIOError:
                select.select([], [self.fd], [], 0.05)
                continue
            view = view[n:]

    def read(self, count, timeout):
        """Up to `count` bytes, waiting at most `timeout` seconds in total."""
        data = bytearray()
        deadline = time.monotonic() + timeout
        while len(data) < count:
            remaining = deadline - time.monotonic()
            if remaining <= 0 or not select.select([self.fd], [], [], remaining)[0]:
                break
            try:
                chunk = os.read(self.fd, count - len(data))
            except BlockingIOError:
                continue
            if not chunk:
                break
            data.extend(chunk)
        return bytes(data)

    def flush_input(self):
        termios.tcflush(self.fd, termios.TCIFLUSH)

    def close(self):
        try:
            termios.tcsetattr(self.fd, termios.TCSANOW, self._original)
        except termios.error:
            pass
        os.close(self.fd)


class StsBus:
    """Feetech protocol on top of a transport (SerialPort, or a fake one in the tests)."""

    def __init__(self, transport, timeout=0.05, retries=2):
        self.transport = transport
        self.timeout = timeout
        self.retries = retries

    def _status(self, servo_id, param_count):
        expected = param_count + 6
        reply = self.transport.read(expected, self.timeout)
        header = bytes([0xFF, 0xFF, servo_id, param_count + 2])
        start = reply.find(header)
        if start < 0:
            raise GripperError(f'ID {servo_id}: no reply' if not reply else
                               f'ID {servo_id}: unexpected reply {reply.hex(" ")}')
        packet = reply[start:]
        if len(packet) < expected:
            packet += self.transport.read(expected - len(packet), self.timeout)
        if len(packet) < expected:
            raise GripperError(f'ID {servo_id}: short reply {packet.hex(" ")}')
        packet = packet[:expected]
        if checksum(packet[2:-1]) != packet[-1]:
            raise GripperError(f'ID {servo_id}: reply checksum failed')
        if packet[4]:
            raise GripperError(f'ID {servo_id}: servo reports {decode_error(packet[4])} error '
                               f'(status 0x{packet[4]:02x})')
        return packet[5:-1]

    def _transact(self, servo_id, instruction, params, param_count):
        last = None
        for _ in range(self.retries + 1):
            self.transport.flush_input()
            self.transport.write(make_packet(servo_id, instruction, params))
            try:
                return self._status(servo_id, param_count)
            except GripperError as exc:
                if 'servo reports' in str(exc):
                    raise
                last = exc
        raise last

    def ping(self, servo_id):
        self._transact(servo_id, INST_PING, b'', 0)

    def read(self, servo_id, address, count):
        return self._transact(servo_id, INST_READ, bytes([address, count]), count)

    def read_u8(self, servo_id, address):
        return self.read(servo_id, address, 1)[0]

    def read_u16(self, servo_id, address):
        return struct.unpack('<H', self.read(servo_id, address, 2))[0]

    def write(self, servo_id, address, data):
        self._transact(servo_id, INST_WRITE, bytes([address]) + bytes(data), 0)

    def sync_write(self, address, values):
        """values: {servo_id: bytes}, all the same length. Broadcast: the servos do not reply."""
        lengths = {len(v) for v in values.values()}
        if len(lengths) != 1:
            raise ValueError('sync_write needs equal-length data for every servo')
        params = bytearray([address, lengths.pop()])
        for servo_id, data in values.items():
            params.append(servo_id)
            params.extend(data)
        self.transport.write(make_packet(BROADCAST_ID, INST_SYNC_WRITE, params))

    def write_eeprom_u16(self, servo_id, address, value):
        self.write(servo_id, REG_LOCK, b'\x00')
        try:
            self.write(servo_id, address, struct.pack('<H', value))
        finally:
            self.write(servo_id, REG_LOCK, b'\x01')


# ---- configuration ----

# Measured on 2026-12-07 at c105-8 (see lab21/lab22_gripper/aarac_chat.md), after ID 6 was
# re-centred. Open targets are 50 counts short of the measured hard stop (3203, 2105, 3037).
DEFAULT_IDS = (6, 3, 4)
DEFAULT_OPEN = (3153, 2055, 2987)
DEFAULT_CLOSED = (1423, 322, 1201)   # measured close (1427, 326, 1205), 4 counts further in


@dataclass(frozen=True)
class StsConfig:
    port: str = '/dev/ttyACM0'
    baudrate: int = 1_000_000
    ids: tuple = DEFAULT_IDS
    open_positions: tuple = DEFAULT_OPEN
    closed_positions: tuple = DEFAULT_CLOSED
    max_speed: int = 3400            # steps/s at speed request 255 (STS3215 at 12 V)
    release_speed: int = 3400        # steps/s for the throw release (open(wait=False))
    acceleration: int = 254          # units of 100 steps/s^2; 254 = steepest ramp (measured fastest)
    grip_torque_limit: int = 500     # 0..1000 while closing on the ball and holding; keep < 800 (overload)
    open_torque_limit: int = 700     # 0..1000 holding open
    move_torque_limit: int = 1000    # 0..1000 during fast moves (open, release, toggle close); dropped
                                     # back to the holding limit when the move ends
    reach_tolerance: int = 30        # counts from the goal that count as "reached"
    stall_counts: int = 4            # a finger moving less than this ...
    stall_time_s: float = 0.15       # ... for this long is stalled
    poll_s: float = 0.01
    move_timeout_s: float = 4.0
    min_voltage: float = 9.0         # refuse to run on a flat / missing 12 V supply
    reply_timeout_s: float = 0.05


def _int_tuple(raw, key, default, label, low, high):
    value = raw.get(key, default)
    if not isinstance(value, (list, tuple)) or not value:
        raise ValueError(f'{label}.{key} must be a non-empty list')
    out = []
    for v in value:
        if isinstance(v, bool) or not isinstance(v, (int, float)) or v != int(v) or not low <= v <= high:
            raise ValueError(f'{label}.{key} entries must be integers in {low}..{high}, not {v!r}')
        out.append(int(v))
    return tuple(out)


def _scalar(raw, key, default, label, low, high, kind=int):
    value = raw.get(key, default)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f'{label}.{key} must be a number, not {value!r}')
    if kind is int and value != int(value):
        raise ValueError(f'{label}.{key} must be an integer, not {value!r}')
    if not low <= value <= high:
        raise ValueError(f'{label}.{key} must be in {low}..{high}, not {value!r}')
    return kind(value)


def parse_sts_config(raw, label='gripper.sts'):
    """Validate the YAML `sts:` mapping (missing keys use the measured defaults)."""
    if raw is None:
        raw = {}
    if not isinstance(raw, dict):
        raise ValueError(f'{label} must be a YAML mapping')
    known = set(StsConfig.__dataclass_fields__)
    unknown = sorted(set(raw) - known)
    if unknown:
        raise ValueError(f'{label}: unknown key(s) {", ".join(unknown)}')
    d = StsConfig()
    port = raw.get('port', d.port)
    if not isinstance(port, str) or not port:
        raise ValueError(f'{label}.port must be a device path such as /dev/ttyACM0')
    ids = _int_tuple(raw, 'ids', d.ids, label, 0, 253)
    open_positions = _int_tuple(raw, 'open_positions', d.open_positions, label, 0, POSITION_MAX)
    closed_positions = _int_tuple(raw, 'closed_positions', d.closed_positions, label, 0, POSITION_MAX)
    if len(set(ids)) != len(ids):
        raise ValueError(f'{label}.ids must not repeat')
    if not len(ids) == len(open_positions) == len(closed_positions):
        raise ValueError(f'{label}: ids, open_positions and closed_positions need one entry per servo')
    for servo_id, a, b in zip(ids, open_positions, closed_positions):
        if abs(a - b) < 100:
            raise ValueError(f'{label}: ID {servo_id} open {a} and closed {b} are too close; recalibrate')
    config = StsConfig(
        port=port,
        baudrate=_scalar(raw, 'baudrate', d.baudrate, label, 9600, 1_000_000),
        ids=ids, open_positions=open_positions, closed_positions=closed_positions,
        max_speed=_scalar(raw, 'max_speed', d.max_speed, label, 1, 4000),
        release_speed=_scalar(raw, 'release_speed', d.release_speed, label, 1, 4000),
        acceleration=_scalar(raw, 'acceleration', d.acceleration, label, 0, 254),
        grip_torque_limit=_scalar(raw, 'grip_torque_limit', d.grip_torque_limit, label, 1, 1000),
        open_torque_limit=_scalar(raw, 'open_torque_limit', d.open_torque_limit, label, 1, 1000),
        move_torque_limit=_scalar(raw, 'move_torque_limit', d.move_torque_limit, label, 1, 1000),
        reach_tolerance=_scalar(raw, 'reach_tolerance', d.reach_tolerance, label, 1, 500),
        stall_counts=_scalar(raw, 'stall_counts', d.stall_counts, label, 1, 200),
        stall_time_s=_scalar(raw, 'stall_time_s', d.stall_time_s, label, 0.0, 5.0, float),
        poll_s=_scalar(raw, 'poll_s', d.poll_s, label, 0.0, 1.0, float),
        move_timeout_s=_scalar(raw, 'move_timeout_s', d.move_timeout_s, label, 0.1, 30.0, float),
        min_voltage=_scalar(raw, 'min_voltage', d.min_voltage, label, 0.0, 14.0, float),
        reply_timeout_s=_scalar(raw, 'reply_timeout_s', d.reply_timeout_s, label, 0.005, 1.0, float),
    )
    return config


def sts_config_from_dict(d):
    """Rebuild StsConfig from dataclasses.asdict output (lists or tuples)."""
    d = dict(d)
    for key in ('ids', 'open_positions', 'closed_positions'):
        d[key] = tuple(d[key])
    return StsConfig(**d)


def load_gripper_section(path, port=None):
    """GripperConfig from a YAML file with a `gripper:` section of type sts3215 (or that section alone).

    Raises ValueError with the file name on any problem.
    """
    import yaml
    from .grip import parse_gripper_config
    with open(path) as f:
        raw = yaml.safe_load(f) or {}
    section = raw.get('gripper', raw) if isinstance(raw, dict) else None
    if not isinstance(section, dict) or section.get('type') != 'sts3215':
        raise ValueError(f'{path}: needs a gripper: section with type: sts3215')
    if port:
        section = {**section, 'sts': {**(section.get('sts') or {}), 'port': port}}
    try:
        return parse_gripper_config(section)
    except ValueError as exc:
        raise ValueError(f'{path}: {exc}') from exc


# ---- the gripper ----

@dataclass
class _State:
    active: bool = False
    requested: int = 0
    obj: int = 0
    last_positions: tuple = field(default_factory=tuple)


class StsGripper:
    def __init__(self, config=None, transport=None, sleep=time.sleep, clock=time.monotonic):
        self.config = config or StsConfig()
        self._sleep = sleep
        self._clock = clock
        if transport is None:
            transport = SerialPort(self.config.port, self.config.baudrate)
        self.bus = StsBus(transport, timeout=self.config.reply_timeout_s)
        self.state = _State()

    @classmethod
    def from_gripper_config(cls, gc, **kwargs):
        if getattr(gc, 'sts', None) is None:
            raise GripperError('gripper.type is sts3215 but there is no sts: section')
        return cls(sts_config_from_dict(gc.sts), **kwargs)

    # ---- context / lifetime ----

    def close(self):
        """Close the port. Torque stays as it is (ON while gripping), so nothing drops."""
        self.bus.transport.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    # ---- count <-> servo positions ----

    def count_to_positions(self, count):
        f = min(max(count, 0), 255) / 255.0
        c = self.config
        return tuple(int(round(o + f * (k - o))) for o, k in zip(c.open_positions, c.closed_positions))

    def positions_to_count(self, positions):
        c = self.config
        fractions = [(p - o) / (k - o) for p, o, k in zip(positions, c.open_positions, c.closed_positions)]
        return int(round(min(max(sum(fractions) / len(fractions), 0.0), 1.0) * 255))

    def speed_to_steps(self, speed):
        return max(1, int(round(min(max(speed, 0), 255) / 255.0 * self.config.max_speed)))

    # ---- reads ----

    def present_positions(self):
        positions = tuple(signed(self.bus.read_u16(i, REG_PRESENT_POSITION), 15) for i in self.config.ids)
        self.state.last_positions = positions
        return positions

    def read_status(self):
        """Everything worth printing, per servo. Read only."""
        rows = []
        for servo_id in self.config.ids:
            row = {'id': servo_id}
            try:
                row['position'] = signed(self.bus.read_u16(servo_id, REG_PRESENT_POSITION), 15)
                row['torque'] = self.bus.read_u8(servo_id, REG_TORQUE_ENABLE)
                row['mode'] = self.bus.read_u8(servo_id, REG_MODE)
                row['min_angle'] = self.bus.read_u16(servo_id, REG_MIN_ANGLE)
                row['max_angle'] = self.bus.read_u16(servo_id, REG_MAX_ANGLE)
                row['voltage'] = self.bus.read_u8(servo_id, REG_PRESENT_VOLTAGE) / 10.0
                row['temperature'] = self.bus.read_u8(servo_id, REG_PRESENT_TEMPERATURE)
                row['load'] = signed(self.bus.read_u16(servo_id, REG_PRESENT_LOAD), 10)
                row['goal'] = self.bus.read_u16(servo_id, REG_GOAL_POSITION)
                row['torque_limit'] = self.bus.read_u16(servo_id, REG_TORQUE_LIMIT)
            except GripperError as exc:
                row['error'] = str(exc)
            rows.append(row)
        return rows

    def limit_problems(self, rows=None):
        """[(id, min, max, needed_low, needed_high)] for servos whose angle limits block the range."""
        rows = rows or self.read_status()
        c = self.config
        problems = []
        for row, o, k in zip(rows, c.open_positions, c.closed_positions):
            if 'error' in row:
                continue
            low, high = min(o, k), max(o, k)
            if not row['min_angle'] <= low or not high <= row['max_angle']:
                problems.append((row['id'], row['min_angle'], row['max_angle'], low, high))
        return problems

    # ---- Hand-E compatible interface ----

    def require_active(self):
        """Check every servo, then switch torque on holding the current pose (no jump)."""
        c = self.config
        rows = self.read_status()
        for row in rows:
            if 'error' in row:
                raise GripperError(f'{row["error"]}. Check the 12 V servo supply, the Waveshare jumper '
                                   f'(B = USB) and the servo cable to ID {row["id"]}.')
            if row['mode'] != 0:
                raise GripperError(f'ID {row["id"]} is in mode {row["mode"]}, not position mode 0')
            if row['voltage'] < c.min_voltage:
                raise GripperError(f'ID {row["id"]} sees {row["voltage"]:.1f} V; is the 12 V supply on?')
        problems = self.limit_problems(rows)
        if problems:
            text = '; '.join(f'ID {i} limits {lo}-{hi} but needs {a}-{b}' for i, lo, hi, a, b in problems)
            raise GripperError(f'Servo angle limits block the calibrated range ({text}). '
                               'Run: tools/sts_gripper_check.py limits --fix')
        here = tuple(row['position'] for row in rows)
        # Goal := present position first, so enabling torque cannot jump to an old goal.
        self.bus.sync_write(REG_GOAL_POSITION, {i: struct.pack('<H', max(0, p)) for i, p in zip(c.ids, here)})
        self.bus.sync_write(REG_TORQUE_ENABLE, {i: b'\x01' for i in c.ids})
        for servo_id in c.ids:
            if self.bus.read_u8(servo_id, REG_TORQUE_ENABLE) != 1:
                raise GripperError(f'ID {servo_id}: torque enable was not confirmed')
        self.state.active = True
        self.state.requested = self.positions_to_count(here)
        self.state.last_positions = here

    def release_torque(self):
        """Fingers go limp. Anything held WILL drop. Only for the tools / calibration."""
        self.bus.sync_write(REG_TORQUE_ENABLE, {i: b'\x00' for i in self.config.ids})
        self.state.active = False

    def _command(self, count, steps_per_s, torque_limit):
        """One broadcast packet: acceleration, goal, time 0, speed and torque limit for every finger."""
        c = self.config
        goals = self.count_to_positions(count)
        self.bus.sync_write(REG_ACCELERATION, {
            servo_id: struct.pack('<BHHHH', c.acceleration, goal, 0, steps_per_s, torque_limit)
            for servo_id, goal in zip(c.ids, goals)})
        self.state.requested = int(count)
        return goals

    def move(self, count, speed, force=None, timeout=None, fast=None):
        """Go to `count` and wait. Returns 3 reached, 2 stalled while closing, 1 stalled while opening.

        `force` is accepted for Hand-E compatibility and ignored: the torque limit sets the grip.
        fast: move at move_torque_limit, then drop to the holding limit. Default: opening is fast,
        closing is not (closing on the ball must stay at grip_torque_limit to feel it gently).
        """
        if not self.state.active:
            self.require_active()
        c = self.config
        start = self.present_positions()
        closing = count > self.positions_to_count(start)
        hold_limit = c.grip_torque_limit if closing else c.open_torque_limit
        fast = (not closing) if fast is None else fast
        goals = self._command(count, self.speed_to_steps(speed), c.move_torque_limit if fast else hold_limit)
        try:
            return self._wait(count, goals, start, closing, timeout)
        finally:
            if fast and c.move_torque_limit != hold_limit:
                self.bus.sync_write(REG_TORQUE_LIMIT, {i: struct.pack('<H', hold_limit) for i in c.ids})

    def _wait(self, count, goals, start, closing, timeout):
        c = self.config
        self.state.obj = 0
        t0 = self._clock()
        # Stalled = no finger has moved stall_counts from where it was stall_time_s ago. Compare
        # with that anchor, not the previous poll: a poll takes ~1 ms, too short to see motion.
        still_since, anchor = t0, start
        timeout = c.move_timeout_s if timeout is None else timeout
        while True:
            if c.poll_s:
                self._sleep(c.poll_s)
            positions = self.present_positions()
            now = self._clock()
            if all(abs(p - g) <= c.reach_tolerance for p, g in zip(positions, goals)):
                self.state.obj = 3
                return 3
            if any(abs(p - q) >= c.stall_counts for p, q in zip(positions, anchor)):
                still_since, anchor = now, positions
            elif now - still_since >= c.stall_time_s:
                self.state.obj = 2 if closing else 1
                return self.state.obj
            if now - t0 > timeout:
                raise GripperError(f'Gripper did not reach count {count} within {timeout:.1f} s '
                                   f'(positions {positions}, goals {goals})')

    def open(self, gc, wait=True):
        if wait:
            return self.move(gc.open_count, gc.speed)
        # Throw release: a single packet at full speed, nothing read back.
        self.open_to(gc.open_count)
        return None

    def open_to(self, count):
        # Full torque for the fastest release; the next move() sets the holding limit again.
        self._command(count, self.config.release_speed, self.config.move_torque_limit)

    def get(self, variable):
        variable = variable.upper()
        if variable == 'POS':
            return self.positions_to_count(self.present_positions())
        if variable == 'PRE':
            return self.state.requested
        if variable == 'OBJ':
            return self.state.obj
        if variable == 'STA':
            return 3 if self.state.active else 0
        if variable == 'FLT':
            return 0
        raise GripperError(f'Unknown gripper variable {variable}')

    def grip_ball(self, gc):
        """Close on the object. Returns (accepted, width_mm, reason); opens again if rejected."""
        target = grip_target_count(gc)
        obj = self.move(target, gc.speed)
        contact = self.positions_to_count(self.state.last_positions)
        accepted, width, reason = grip_accepted(obj, contact, gc)
        reason += (f' [OBJ {obj}, count {contact}, request {target}, '
                   f'servo positions {dict(zip(self.config.ids, self.state.last_positions))}]')
        if not accepted:
            self.open(gc)
        return accepted, width, reason
