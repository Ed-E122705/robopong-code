"""Custom STS3215 gripper: protocol, driver, config and the bring-up tool, on a simulated bus."""
import struct
from dataclasses import asdict
from types import SimpleNamespace
from pathlib import Path

import pytest

from ur7e_throw.grip import GripperConfig, grip_target_count, parse_gripper_config, width_to_count
from ur7e_throw.hande import GripperError
from ur7e_throw.sts_gripper import (BROADCAST_ID, INST_READ, INST_SYNC_WRITE, REG_ACCELERATION,
                                    REG_GOAL_POSITION, REG_MAX_ANGLE, REG_MIN_ANGLE, REG_TORQUE_ENABLE,
                                    StsConfig, StsGripper, decode_error, make_packet, parse_sts_config,
                                    signed)
from ur7e_throw.sts_sim import FakeClock, FakeStsTransport, SimServo, sim_servos

CONFIG_DIR = Path(__file__).resolve().parents[1] / 'config'


def make(servos=None, config=None):
    config = config or StsConfig()
    transport = FakeStsTransport(servos if servos is not None else sim_servos(config))
    clock = FakeClock()
    return StsGripper(config, transport=transport, sleep=clock.sleep, clock=clock), transport


def gripper_config(**kw):
    raw = {'type': 'sts3215', 'object_width_mm': 40.0, 'stroke_mm': 80.0, 'squeeze_mm': 7.0,
           'accept_below_mm': 5.0, 'accept_above_mm': 1.5, 'speed': 128, **kw}
    return parse_gripper_config(raw)


def place_ball(g, transport, gc, width_mm=None):
    contact = width_to_count(gc.ball_diameter_mm if width_mm is None else width_mm, gc)
    for servo_id, p in zip(g.config.ids, g.count_to_positions(contact)):
        transport.servos[servo_id].place_obstacle(p)
    return contact


# ---- protocol ----

def test_read_packet_matches_the_one_that_worked_on_the_robot():
    # Present-position read of ID 6, as sent by the diagnostic in aarac_chat.md.
    assert make_packet(6, INST_READ, bytes([56, 2])) == bytes.fromhex('ffff06040238 02b9'.replace(' ', ''))


def test_sign_magnitude_and_error_names():
    assert signed(0x8005, 15) == -5 and signed(5, 15) == 5
    assert signed(0x0400 | 300, 10) == -300
    assert decode_error(0x20) == 'overload'
    assert decode_error(0x05) == 'input voltage, overheat'


def test_servo_error_status_is_raised_with_its_name():
    g, t = make()
    t.servos[3].error = 0x04
    with pytest.raises(GripperError, match='ID 3: servo reports overheat'):
        g.present_positions()


# ---- count mapping ----

def test_count_maps_each_finger_between_its_own_open_and_closed_positions():
    g, _ = make()
    c = g.config
    assert g.count_to_positions(0) == c.open_positions
    assert g.count_to_positions(255) == c.closed_positions
    mid = g.count_to_positions(127.5)
    assert all(min(o, k) < m < max(o, k) for m, o, k in zip(mid, c.open_positions, c.closed_positions))
    assert g.positions_to_count(c.open_positions) == 0
    assert g.positions_to_count(c.closed_positions) == 255
    assert g.positions_to_count(g.count_to_positions(100)) == 100
    assert g.count_to_positions(400) == c.closed_positions      # clamped


# ---- activation ----

def test_require_active_holds_the_current_pose_before_enabling_torque():
    servos = sim_servos(StsConfig())
    for s in servos:
        s.set_u16(56, s.position - 300)          # somewhere mid-travel, stale goal 0 in the register
    g, t = make(servos)
    g.require_active()
    syncs = [(p[0], p) for i, inst, p in t.packets if inst == INST_SYNC_WRITE]
    assert [a for a, _ in syncs] == [REG_GOAL_POSITION, REG_TORQUE_ENABLE]   # goal first, then torque
    for s in servos:
        assert s.mem[REG_TORQUE_ENABLE] == 1
        assert s.u16(REG_GOAL_POSITION) == s.position
    before = [s.position for s in servos]
    g.present_positions()
    assert [s.position for s in servos] == before   # no jump
    assert g.get('STA') == 3


def test_require_active_refuses_angle_limits_that_block_the_range():
    # The limits actually read from the gripper on 2026-12-07 (c105-8).
    config = StsConfig()
    servos = [SimServo(6, 1236, 506, 1756), SimServo(3, 89, 1212, 2293), SimServo(4, 1111, 136, 1392)]
    g, t = make(servos, config)
    with pytest.raises(GripperError, match='limits --fix'):
        g.require_active()
    assert all(s.mem[REG_TORQUE_ENABLE] == 0 for s in servos)
    assert [p[0] for p in g.limit_problems()] == [6, 3, 4]


def test_missing_servo_and_flat_supply_are_reported():
    g, t = make()
    t.silent.add(4)
    with pytest.raises(GripperError, match='ID 4: no reply.*12 V'):
        g.require_active()
    servos = sim_servos(StsConfig())
    servos[0].mem[62] = 50                       # 5.0 V
    g, _ = make(servos)
    with pytest.raises(GripperError, match='5.0 V'):
        g.require_active()


# ---- motion ----

def test_open_and_close_reach_their_targets():
    g, t = make()
    g.require_active()
    assert g.move(230, 128) == 3
    assert g.get('PRE') == 230
    assert abs(g.get('POS') - 230) <= 3
    assert g.move(0, 128) == 3
    assert g.get('POS') <= 3


def test_every_move_is_one_broadcast_packet_with_speed_and_torque_limit():
    config = StsConfig(grip_torque_limit=450, open_torque_limit=650)
    g, t = make(config=config)
    g.require_active()
    t.packets.clear()
    g.move(200, 255)
    moves = [p for i, inst, p in t.packets if inst == INST_SYNC_WRITE]
    assert len(moves) == 1 and moves[0][0] == REG_ACCELERATION and moves[0][1] == 9
    _, goal, _, speed, limit = struct.unpack('<BHHHH', moves[0][3:12])
    assert goal == g.count_to_positions(200)[0] and speed == config.max_speed and limit == 450
    t.packets.clear()
    g.move(0, 128)                                # opening is fast: full torque, then the holding limit
    syncs = [p for i, inst, p in t.packets if inst == INST_SYNC_WRITE]
    assert struct.unpack('<BHHHH', syncs[0][3:12])[4] == config.move_torque_limit == 1000
    assert syncs[-1][0] == 48 and struct.unpack('<H', syncs[-1][3:5])[0] == 650
    t.packets.clear()
    g.move(255, 255, fast=True)                   # toggle close: fast, then back to the grip limit
    syncs = [p for i, inst, p in t.packets if inst == INST_SYNC_WRITE]
    assert struct.unpack('<BHHHH', syncs[0][3:12])[4] == 1000
    assert all(s.u16(48) == 450 for s in t.servos.values())


def test_release_is_a_single_packet_and_reads_nothing():
    gc = gripper_config()
    g, t = make()
    g.require_active()
    g.move(grip_target_count(gc), gc.speed)
    t.packets.clear()
    assert g.open(gc, wait=False) is None
    assert len(t.packets) == 1
    servo_id, inst, params = t.packets[0]
    assert (servo_id, inst) == (BROADCAST_ID, INST_SYNC_WRITE)
    _, goal, _, speed, _ = struct.unpack('<BHHHH', params[3:12])
    assert goal == g.config.open_positions[0] and speed == g.config.release_speed
    assert not t.rx


def test_a_blocked_finger_is_reported_as_a_stall():
    gc = gripper_config()
    g, t = make()
    g.require_active()
    place_ball(g, t, gc)
    assert g.move(255, 128) == 2
    assert g.get('OBJ') == 2


def test_timeout_raises():
    g, t = make(config=StsConfig(move_timeout_s=0.2, stall_time_s=10.0))
    g.require_active()
    g.speed_to_steps = lambda speed: 1            # 1 step/s: creeping, never stalls, never arrives
    with pytest.raises(GripperError, match='did not reach'):
        g.move(255, 1)


# ---- grip decision ----

def test_grip_on_the_ball_is_accepted_and_the_torque_stays_on():
    gc = gripper_config()
    g, t = make()
    g.require_active()
    place_ball(g, t, gc)
    accepted, width, reason = g.grip_ball(gc)
    assert accepted, reason
    assert abs(width - 40.0) < 1.0
    g.close()
    assert t.closed and all(s.mem[REG_TORQUE_ENABLE] == 1 for s in t.servos.values())


def test_empty_grip_is_rejected_and_reopens():
    gc = gripper_config()
    g, t = make()
    g.require_active()
    accepted, _, reason = g.grip_ball(gc)
    assert not accepted and 'OBJ 3' in reason
    assert g.get('POS') <= 3


def test_wrong_size_object_is_rejected():
    gc = gripper_config()
    g, t = make()
    g.require_active()
    place_ball(g, t, gc, width_mm=55.0)
    accepted, width, reason = g.grip_ball(gc)
    assert not accepted and 'outside' in reason and width > 50


# ---- config ----

def test_gripper_yaml_section_parses_and_survives_the_settings_round_trip():
    import yaml
    raw = yaml.safe_load((CONFIG_DIR / 'sts_gripper.yaml').read_text())['gripper']
    gc = parse_gripper_config(raw)
    assert gc.type == 'sts3215'
    assert gc.sts['ids'] == (6, 3, 4)
    rebuilt = GripperConfig(**asdict(gc))       # what fitted_ros does with settings['gripper']
    g = StsGripper.from_gripper_config(rebuilt, transport=FakeStsTransport([]))
    assert g.config.open_positions == (3153, 2055, 2987)
    assert g.config.closed_positions == (1423, 322, 1201)


def test_hande_stays_the_default():
    gc = parse_gripper_config({})
    assert gc.type == 'hande' and gc.sts is None


@pytest.mark.parametrize('sts, message', [
    ({'ids': [6, 3]}, 'one entry per servo'),
    ({'ids': [6, 6, 4]}, 'must not repeat'),
    ({'open_positions': [3153, 2055, 5000]}, '0..4095'),
    ({'closed_positions': [3100, 326, 1205]}, 'too close'),
    ({'grip_torque_limit': 1500}, '1..1000'),
    ({'prot': '/dev/ttyACM0'}, 'unknown key'),
])
def test_bad_sts_sections_are_refused(sts, message):
    with pytest.raises(ValueError, match=message):
        parse_sts_config(sts)


def test_bad_gripper_type_and_misplaced_sts_section_are_refused():
    with pytest.raises(ValueError, match='hande or sts3215'):
        parse_gripper_config({'type': 'robotiq'})
    with pytest.raises(ValueError, match='only used with type: sts3215'):
        parse_gripper_config({'sts': {}})


# ---- wiring into the throw ----

def test_fitted_ros_builds_the_gripper_the_config_names(ros, monkeypatch):
    fitted_ros, _ = ros
    import ur7e_throw.sts_gripper as sts_gripper
    made = []
    monkeypatch.setattr(sts_gripper.StsGripper, 'from_gripper_config',
                        classmethod(lambda cls, gc: made.append(gc) or 'sts'))
    monkeypatch.setattr(fitted_ros, 'HandE', lambda ip: f'hande@{ip}')
    settings = {'gripper': asdict(gripper_config())}
    assert fitted_ros.make_gripper(settings, '1.2.3.4') == 'sts'
    assert made[0].sts['port'] == '/dev/ttyACM0'
    assert fitted_ros.make_gripper({'gripper': asdict(parse_gripper_config({}))}, '1.2.3.4') == 'hande@1.2.3.4'


# ---- the bring-up tool, on the simulator ----

def _tool():
    import importlib.util
    path = Path(__file__).resolve().parents[1] / 'tools' / 'sts_gripper_check.py'
    spec = importlib.util.spec_from_file_location('sts_gripper_check', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_check_tool_verify_passes_on_a_healthy_simulated_gripper(capsys):
    code = _tool().main(['verify', '--sim', '--cycles', '1', '--trials', '1'], ask=lambda prompt: '')
    out = capsys.readouterr().out
    assert code == 0, out
    assert 'ALL CHECKS PASSED' in out and 'FAIL' not in out


def test_check_tool_grip_accepts_the_simulated_ball(capsys):
    assert _tool().main(['grip', '--sim'], ask=lambda prompt: '') == 0
    assert 'ACCEPTED' in capsys.readouterr().out


def test_limits_fix_rewrites_only_the_blocking_servos():
    tool = _tool()
    servos = [SimServo(6, 1236, 506, 1756), SimServo(3, 1500, 0, 4095), SimServo(4, 1111, 136, 1392)]
    g, t = make(servos)
    args = type('A', (), {'fix': True})()
    assert tool.cmd_limits(g, None, args) == 0
    assert (servos[0].u16(REG_MIN_ANGLE), servos[0].u16(REG_MAX_ANGLE)) == (0, 4095)
    assert (servos[2].u16(REG_MIN_ANGLE), servos[2].u16(REG_MAX_ANGLE)) == (0, 4095)
    assert servos[1].eeprom_writes == []
    assert all(s.mem[55] == 1 for s in servos)     # EEPROM locked again


def test_toggle_enter_alternates_open_close_and_q_turns_the_torque_off(capsys):
    tool = _tool()
    gc = gripper_config()
    g, t = make()
    g.require_active()
    keys = iter([b'\n', b'x', b'\n', b'\n', b'q'])
    args = SimpleNamespace(speed=50.0, read_key=lambda: next(keys, b''))
    assert tool.cmd_toggle(g, gc, args) == 0
    out = capsys.readouterr().out
    assert [line.split()[0] for line in out.splitlines() if '->' in line] == ['Close', 'Open', 'Close']
    # Close went to exactly the measured close positions, and q left every servo limp.
    goals = [struct.unpack('<BHHHH', p[3:12])[1] for i, inst, p in t.packets
             if inst == INST_SYNC_WRITE and p[0] == REG_ACCELERATION]
    assert goals[0] == 1423 and goals[-1] == 1423
    assert all(s.mem[REG_TORQUE_ENABLE] == 0 for s in t.servos.values())
    assert 'Torque OFF' in out


# ---- the ROS node's logic (GripperController), on the simulator ----

def _controller(ball=False):
    from ur7e_throw.sts_gripper_node import GripperController
    from ur7e_throw.sts_sim import make_sim_gripper
    clock = FakeClock()
    gc = gripper_config()
    g = make_sim_gripper(gc, ball=ball, sleep=clock.sleep, clock=clock)
    return GripperController(g, gc, 50.0), g


def test_controller_toggle_alternates_and_reports_state():
    c, g = _controller()
    assert c.start() == 'open'
    assert c.command('toggle') == (True, 'closed') and c.state == 'closed'
    assert all(abs(p - q) <= g.config.reach_tolerance
               for p, q in zip(g.state.last_positions, g.config.closed_positions))
    assert c.command('toggle') == (True, 'opened') and c.state == 'open'
    assert c.command(' CLOSE ')[0] and c.state == 'closed'


def test_controller_off_releases_torque_and_the_next_command_reenables_it():
    c, g = _controller()
    c.start()
    assert c.command('off') == (True, 'torque off: fingers limp')
    assert c.state == 'off' and all(s.mem[REG_TORQUE_ENABLE] == 0 for s in g.bus.transport.servos.values())
    ok, _ = c.command('toggle')                   # from off, toggle closes
    assert ok and c.state == 'closed'
    assert all(s.mem[REG_TORQUE_ENABLE] == 1 for s in g.bus.transport.servos.values())


def test_controller_close_on_a_ball_is_holding_and_toggle_then_opens():
    c, g = _controller(ball=True)
    c.start()
    ok, message = c.command('close')
    assert ok and c.state == 'holding' and 'holding' in message
    c.command('toggle')
    assert c.state == 'open'


def test_controller_rejects_unknown_commands_and_reports_gripper_errors():
    c, g = _controller()
    c.start()
    assert c.command('grab') == (False, "unknown gripper command 'grab'; use one of open, close, toggle, off")
    g.bus.transport.silent.add(3)
    ok, message = c.command('close')
    assert not ok and 'ID 3: no reply' in message and c.state.startswith('error')


def test_fast_polling_does_not_mistake_slow_steady_motion_for_a_stall():
    # Real servos: a poll takes ~1 ms, so a finger moves only a few counts between polls.
    from ur7e_throw.sts_sim import FakeStsTransport
    config = StsConfig(poll_s=0.0)
    transport = FakeStsTransport(sim_servos(config), dt=0.0005)   # 1 ms of motion per poll (two reads)
    clock = FakeClock()
    transport_reads = transport.read

    def read(count, timeout):                 # every reply costs 0.5 ms of wall time
        clock.now += 0.0005
        return transport_reads(count, timeout)
    transport.read = read
    g = StsGripper(config, transport=transport, sleep=clock.sleep, clock=clock)
    g.require_active()
    assert g.move(255, 255) == 3
