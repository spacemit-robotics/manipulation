#!/usr/bin/env python3
# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Registered SO101 driver through real PTY packets and the normal local device service."""

import errno
import importlib.util
import json
import math
import os
from pathlib import Path
import pty
import select
import subprocess
import sys
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "bindings/python"))
from spacemit_manipulation import DeviceClient, DeviceCommandError  # noqa: E402

CLI = os.environ["MANIPULATION_DEVICE"]
LIBRARY = os.environ["MANIPULATION_FEETECH_BUS"]
CALIBRATE = ROOT / "drivers/arms/so101/tools/calibrate.py"
SPEC = importlib.util.spec_from_file_location("so101_calibration", CALIBRATE)
calibration = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(calibration)
OPERATOR_SPEC = importlib.util.spec_from_file_location(
    "spacemit_manipulation.operator_cli", ROOT / "capabilities/diagnostics/cli/operator_cli.py"
)
operator_cli = importlib.util.module_from_spec(OPERATOR_SPEC)
OPERATOR_SPEC.loader.exec_module(operator_cli)
JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]


class ServoBus:
    """Six register maps with no external devices, deterministic reads and acknowledged writes."""

    def __init__(self):
        self.master, self.slave = pty.openpty()
        self.port = os.ttyname(self.slave)
        self.registers = {motor_id: bytearray(256) for motor_id in range(1, 7)}
        for motor_id in self.registers:
            self.word(motor_id, 3, 777)
            self.registers[motor_id][0:2] = b"\x03\x0a"
            self.word(motor_id, 9, 100)
            self.word(motor_id, 11, 3995)
            self.word(motor_id, 56, 2048 if motor_id < 6 else 2750)
            self.registers[motor_id][40] = 1
        self.requests = []
        self.writes = []
        self.failure = None
        self.drop_goals = False
        self.stall = {}  # motor ID -> encoder position where an object blocks a goal
        self.goal_bias = {}  # motor ID -> stable position error under load, in encoder ticks
        self.next_goal_samples = {}  # motor ID -> transient feedback after its next goal write
        self.goal_samples = {}
        self.disable_on_goal = set()  # motor IDs that lose torque after a target is accepted
        self.enable_on_goal = set()
        self.release_after_enabled_feedback = set()
        self.replace_enabled_goal_in_feedback = {}
        self.follow_goal_on_enable = set()
        self.moving_flag_on_staged_goal = set()
        self.displacement_on_staged_goal = {}
        self.response_delay = 0
        self.done = threading.Event()
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def word(self, motor_id, address, value):
        self.registers[motor_id][address : address + 2] = value.to_bytes(2, "little")

    def close(self):
        self.done.set()
        self.thread.join(1)
        os.close(self.master)
        os.close(self.slave)

    def run(self):
        pending = bytearray()
        while not self.done.is_set():
            if not select.select([self.master], [], [], 0.02)[0]:
                continue
            try:
                pending.extend(os.read(self.master, 1024))
            except OSError:
                return
            while len(pending) >= 6 and len(pending) >= pending[3] + 4:
                count = pending[3] + 4
                packet = bytes(pending[:count])
                del pending[:count]
                if packet[:2] != b"\xff\xff" or sum(packet[2:]) & 255 != 255:
                    return
                motor_id, instruction = packet[2], packet[4]
                parameters = packet[5:-1]
                self.requests.append((motor_id, instruction, parameters))
                if instruction == 3:
                    address, data = parameters[0], parameters[1:]
                    self.writes.append((motor_id, address, data))
                    if not (address == 42 and self.drop_goals):  # Acknowledged even when lost.
                        self.registers[motor_id][address : address + len(data)] = data
                        if address == 40 and data[0] and motor_id in self.follow_goal_on_enable:
                            goal = int.from_bytes(self.registers[motor_id][42:44], "little")
                            self.word(motor_id, 56, self.stall.get(motor_id, goal))
                            self.registers[motor_id][66] = 0
                        if address == 42 and not self.registers[motor_id][40]:
                            if motor_id in self.moving_flag_on_staged_goal:
                                self.registers[motor_id][66] = 1
                            if motor_id in self.displacement_on_staged_goal:
                                position = int.from_bytes(self.registers[motor_id][56:58], "little")
                                self.word(
                                    motor_id,
                                    56,
                                    position + self.displacement_on_staged_goal.pop(motor_id),
                                )
                        if address == 42 and motor_id in self.enable_on_goal:
                            self.registers[motor_id][40] = 1
                        if address == 42 and self.registers[motor_id][40]:
                            stop = self.stall.get(motor_id)
                            position = (
                                int.from_bytes(data[:2], "little") + self.goal_bias.get(motor_id, 0)
                                if stop is None
                                else stop
                            )
                            self.word(motor_id, 56, position)
                            self.goal_samples[motor_id] = iter(
                                self.next_goal_samples.pop(motor_id, ())
                            )
                            if motor_id in self.disable_on_goal:
                                self.registers[motor_id][40] = 0
                    payload = b""
                elif instruction == 2:
                    address, width = parameters
                    payload = bytes(self.registers[motor_id][address : address + width])
                    if address == 0 and width == 71 and self.registers[motor_id][40]:
                        if motor_id in self.release_after_enabled_feedback:
                            self.release_after_enabled_feedback.remove(motor_id)
                            self.registers[motor_id][40] = 0
                        goal = self.replace_enabled_goal_in_feedback.get(motor_id)
                        if goal is not None:
                            payload = payload[:42] + goal.to_bytes(2, "little") + payload[44:]
                    if address == 0 and width == 71 and motor_id in self.goal_samples:
                        ticks = next(self.goal_samples[motor_id], None)
                        if ticks is not None:
                            payload = payload[:56] + ticks.to_bytes(2, "little") + payload[58:]
                else:
                    return
                body = bytes([motor_id, len(payload) + 2, 0]) + payload
                reply = b"\xff\xff" + body + bytes([(~sum(body)) & 255])
                failure = self.failure
                if failure == "timeout":
                    continue
                if failure == "checksum":
                    reply = reply[:-1] + bytes([reply[-1] ^ 1])
                if failure == "partial":
                    reply = reply[:-10]
                if failure == "id":
                    reply = reply[:2] + bytes([motor_id + 1]) + reply[3:]
                try:
                    if self.response_delay:
                        time.sleep(self.response_delay)
                    if failure == "fragment":
                        for offset in range(0, len(reply), 7):
                            os.write(self.master, reply[offset : offset + 7])
                            time.sleep(0.0005)
                    else:
                        os.write(self.master, reply)
                except OSError:
                    return


class So101Tests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="so101-contract-")
        self.addCleanup(self.temp.cleanup)
        self.directory = Path(self.temp.name)
        self.bus = ServoBus()
        self.addCleanup(self.bus.close)
        self.arm_calibration = {
            name: dict(id=i + 1, homing_offset=0, range_min=300, range_max=3800)
            for i, name in enumerate(JOINTS)
        }
        self.gripper_calibration = dict(motor_id=6, closed_ticks=2031, open_ticks=3468)
        self.plan = dict(
            schema_version=3,
            device=dict(
                driver="so101",
                model="so101",
                arm=dict(
                    device_id="arm_main",
                    resource_id="so101_test_" + self.directory.name,
                    maximum_age_s=0.5,
                    joints=[dict(name=name, minimum_rad=-2, maximum_rad=2) for name in JOINTS],
                ),
                options=dict(port=self.bus.port, arm_calibration="arm.json"),
            ),
            steps=[],
        )
        self.filename = self.directory / "device.json"
        self.save()

    def save(self):
        self.filename.write_text(json.dumps(self.plan))
        (self.directory / "arm.json").write_text(json.dumps(self.arm_calibration))
        (self.directory / "gripper.json").write_text(json.dumps(self.gripper_calibration))

    def gripper(self):
        self.plan["device"]["effector"] = dict(
            device_id="gripper_main", channels=["gripper"], feedback="position", maximum_age_s=0.5
        )
        self.plan["device"]["options"]["gripper_calibration"] = "gripper.json"
        self.save()

    def client(self, motion=True):
        return DeviceClient(
            CLI,
            self.filename,
            allow_motion=motion,
            allow_enable=motion,
            allow_disable=motion,
            allow_effector_enable=motion,
            allow_effector_disable=motion,
        )

    def call(self, command):
        return subprocess.run(
            [CLI, command, str(self.filename)], text=True, capture_output=True, timeout=5
        )

    def test_connect_inspect_disconnect_never_writes(self):
        self.gripper()
        with self.client(False) as client:
            state = client.state()
            self.assertEqual(len(state["joints_rad"]), 5)
            self.assertAlmostEqual(state["joints_rad"][0], 2048 * 2 * math.pi / 4095 - math.pi)
            self.assertAlmostEqual(state["effector_positions"][0], (2750 - 2031) / 1437)
            self.assertTrue(state["effector_enabled"])
            self.assertIs(state["joint_reference_verified"], True)
        self.assertTrue(self.bus.requests)
        self.assertTrue(all(instruction == 2 for _, instruction, _ in self.bus.requests))
        self.assertEqual(self.bus.writes, [])

    def test_joint_step_reports_device_timeout_after_a_partial_move(self):
        self.gripper()
        self.plan["device"]["arm"]["timeout_s"] = 10
        self.save()
        # The joint moves, then remains still outside the arrival tolerance. The CLI must allow
        # the device deadline and confirmed hold to finish, retaining the structured result.
        self.bus.stall[1] = 2055
        context = SimpleNamespace(
            plan=lambda unused: self.filename,
            binary=lambda unused: CLI,
            describe=lambda unused: json.loads(self.call("describe").stdout),
        )
        args = SimpleNamespace(
            operation="joint-step", plan=None, joint="shoulder_pan", delta=0.05, speed=0.2
        )
        with self.assertRaisesRegex(DeviceCommandError, "point deadline exceeded") as failure:
            operator_cli.joint_move(context, args)
        self.assertEqual(failure.exception.result["status"], "timed_out")
        # The timeout has to say which joint missed and how to recover, not just that it expired.
        self.assertIn("shoulder_pan off by", failure.exception.result["detail"])
        self.assertIn("gravity or static friction", failure.exception.result["detail"])
        self.assertEqual(int.from_bytes(self.bus.registers[1][56:58], "little"), 2055)
        self.assertTrue(self.bus.writes)
        self.assertTrue(all(address == 42 for _, address, _ in self.bus.writes))

    def test_joint_step_preserves_other_goals_with_static_position_error(self):
        self.gripper()
        self.plan["device"]["arm"]["timeout_s"] = 0.3
        self.save()
        self.bus.word(3, 42, 2817)
        self.bus.word(3, 56, 2826)
        self.bus.goal_bias[3] = 9
        other_goals = {
            motor_id: bytes(self.bus.registers[motor_id][42:48]) for motor_id in range(2, 7)
        }
        with self.client() as client:
            started = time.monotonic()
            result = client.jog_arm(0, 0.05, 0.2)
            self.assertLess(time.monotonic() - started, 1.0)
            self.assertEqual(result["status"], "succeeded")
            self.assertIn("target_reached", result["detail"])
        self.assertEqual(
            [(motor_id, address) for motor_id, address, _ in self.bus.writes], [(1, 42)]
        )
        self.assertEqual(int.from_bytes(self.bus.registers[1][56:58], "little"), 2081)
        self.assertEqual(int.from_bytes(self.bus.registers[3][56:58], "little"), 2826)
        for motor_id, goal in other_goals.items():
            self.assertEqual(bytes(self.bus.registers[motor_id][42:48]), goal)

    def test_joint_step_keeps_arrival_tolerance_for_the_selected_joint(self):
        self.plan["device"]["arm"]["timeout_s"] = 0.1
        self.save()
        # A residual that is harmless on an uncommanded joint still prevents the selected joint
        # from being reported as arrived. Keep the resulting fault latch and confirmed stop.
        self.bus.goal_bias[1] = 9
        with self.client() as client:
            with self.assertRaisesRegex(DeviceCommandError, "point deadline exceeded") as failure:
                client.jog_arm(0, 0.05, 0.2)
            self.assertEqual(failure.exception.result["status"], "timed_out")
            self.assertTrue(client.state()["latched"])

    def test_joint_move_still_checks_arrival_on_every_joint(self):
        self.plan["device"]["arm"]["timeout_s"] = 0.1
        self.save()
        self.bus.goal_bias[3] = 9
        with self.client() as client:
            with self.assertRaises(DeviceCommandError) as failure:
                client.move_arm([0.05] * 5, 0.2)
            self.assertIsInstance(failure.exception.result, dict)
            self.assertEqual(failure.exception.result["status"], "timed_out")
            self.assertTrue(client.state()["latched"])
        self.assertEqual({motor_id for motor_id, _, _ in self.bus.writes}, set(range(1, 6)))

    def test_joint_step_rejects_unsafe_inputs_and_other_joint_state_without_writes(self):
        with self.client() as client:
            for index, delta, speed in ((5, 0.05, 0.2), (0, 3, 0.2), (0, 0.05, 0.00001)):
                with self.subTest(index=index, delta=delta, speed=speed):
                    with self.assertRaises(DeviceCommandError):
                        client.jog_arm(index, delta, speed)
        for address, value in ((40, 0), (33, 1), (65, 0x04), (66, 1)):
            with self.subTest(address=address):
                before = self.bus.registers[3][address]
                self.bus.registers[3][address] = value
                with self.client() as client:
                    with self.assertRaises(DeviceCommandError):
                        client.jog_arm(0, 0.05, 0.2)
                self.bus.registers[3][address] = before
        self.assertEqual(self.bus.writes, [])

    def test_missing_arm_calibration_allows_inspect_but_rejects_enable_and_move(self):
        del self.plan["device"]["options"]["arm_calibration"]
        self.save()
        with self.client() as client:
            self.assertEqual(len(client.state()["joints_rad"]), 5)
            self.assertIs(client.state()["joint_reference_verified"], False)
            with self.assertRaises(DeviceCommandError):
                client.move_arm([0.1] * 5, 0.1)
            with self.assertRaises(DeviceCommandError):
                client.jog_arm(0, 0.05, 0.2)
            with self.assertRaises(DeviceCommandError):
                client.enable_arm()
        self.assertEqual(self.bus.writes, [])

    def test_config_validation_is_offline_and_rejects_unusable_mappings(self):
        self.assertEqual(self.call("validate").returncode, 0)
        self.assertEqual(self.bus.requests, [])
        self.plan["device"]["options"]["arm_ids"] = "1,1,3,4,5"
        self.save()
        self.assertNotEqual(self.call("validate").returncode, 0)
        self.assertEqual(self.bus.requests, [])

    def test_joint_point_mapping_holding_and_explicit_torque(self):
        with self.client() as client:
            result = client.move_arm([0.1, -0.2, 0.3, -0.4, 0.5], 0.1)
            self.assertEqual(result["status"], "succeeded")
            for index, target in enumerate([0.1, -0.2, 0.3, -0.4, 0.5]):
                ticks = int.from_bytes(self.bus.registers[index + 1][56:58], "little")
                self.assertEqual(ticks, round((target + math.pi) * 4095 / (2 * math.pi)))
            self.assertEqual(client.hold_arm()["status"], "succeeded")
            self.assertTrue(all(self.bus.registers[i][40] == 1 for i in range(1, 6)))
            client.disable_arm()
            self.assertFalse(client.state()["enabled"])
            writes_before = len(self.bus.writes)
            with self.assertRaises(DeviceCommandError):
                client.move_arm([0.0] * 5, 0.1)
            self.assertEqual(writes_before, len(self.bus.writes))
            client.enable_arm()
            self.assertTrue(client.state()["enabled"])
            new_writes = self.bus.writes[writes_before:]
            self.assertEqual([address for _, address, _ in new_writes], [42] * 5 + [40] * 5)

    def test_target_outside_calibration_is_rejected_without_writes(self):
        for name in JOINTS:
            self.arm_calibration[name].update(range_min=1800, range_max=2300)
        self.save()
        with self.client() as client:
            with self.assertRaises(DeviceCommandError):
                client.move_arm([1] * 5, 0.1)
        self.assertEqual(self.bus.writes, [])

    def test_enable_outside_the_travel_names_every_joint_without_writes(self):
        for motor_id in range(1, 7):
            self.bus.registers[motor_id][40] = 0
        self.arm_calibration["shoulder_lift"].update(range_min=2100, range_max=3800)
        self.arm_calibration["elbow_flex"].update(range_min=300, range_max=2000)
        self.save()
        with self.client() as client:
            with self.assertRaises(DeviceCommandError) as raised:
                client.enable_arm()
        message = str(raised.exception)
        self.assertIn("shoulder_lift at", message)
        self.assertIn("elbow_flex at", message)
        self.assertNotIn("shoulder_pan", message)
        self.assertFalse(any(address == 40 for _, address, _ in self.bus.writes))

    def test_enable_tolerance_holds_the_measured_pose_but_keeps_target_limits(self):
        self.plan["device"]["options"]["enable_limit_tolerance_ticks"] = 8
        elbow = self.plan["device"]["arm"]["joints"][2]
        elbow["maximum_rad"] = 3000 * (2 * math.pi / 4095) - math.pi
        self.bus.word(3, 56, 3007)
        for motor_id in range(1, 7):
            self.bus.registers[motor_id][40] = 0
        self.save()
        with self.client() as client:
            before = client.state()
            client.enable_arm()
            self.assertTrue(client.state()["enabled"])
            self.assertEqual(self.bus.registers[6][40], 0)
            writes_before = len(self.bus.writes)
            with self.assertRaisesRegex(DeviceCommandError, "target outside joint limits"):
                client.move_arm(before["joints_rad"], 0.1)
            self.assertEqual(len(self.bus.writes), writes_before)
            target = list(before["joints_rad"])
            target[2] = 2985 * (2 * math.pi / 4095) - math.pi
            self.assertEqual(client.move_arm(target, 0.1)["status"], "succeeded")

    def test_enable_tolerance_rejects_large_drift_and_keeps_a_taught_reserve(self):
        self.plan["device"]["options"]["enable_limit_tolerance_ticks"] = 8
        self.plan["device"]["arm"]["joints"][2]["maximum_rad"] = (
            3000 * (2 * math.pi / 4095) - math.pi
        )
        for motor_id in range(1, 7):
            self.bus.registers[motor_id][40] = 0
        for position, taught_maximum in ((3009, 3800), (3007, 3014), (3007, 3006)):
            with self.subTest(position=position, taught_maximum=taught_maximum):
                self.bus.word(3, 56, position)
                self.arm_calibration["elbow_flex"]["range_max"] = taught_maximum
                self.save()
                with self.client() as client:
                    with self.assertRaisesRegex(DeviceCommandError, "elbow_flex at"):
                        client.enable_arm()
                self.assertEqual(self.bus.writes, [])

    def test_startup_recovery_from_outside_taught_limit_uses_only_inward_ram_goals(self):
        tick_rad = 2 * math.pi / 4095
        self.plan["device"]["options"]["recover_start_position"] = "true"
        self.plan["device"]["arm"]["joints"][1]["minimum_rad"] = 860.75 * tick_rad - math.pi
        self.plan["device"]["arm"]["joints"][2]["maximum_rad"] = 3051.25 * tick_rad - math.pi
        self.arm_calibration["shoulder_lift"]["range_min"] = 845
        self.arm_calibration["elbow_flex"]["range_max"] = 3067
        self.bus.word(2, 9, 845)
        self.bus.word(3, 11, 3067)
        self.bus.word(2, 56, 852)
        self.bus.word(3, 56, 3070)
        for motor in range(1, 7):
            self.bus.registers[motor][40] = 0
        self.bus.follow_goal_on_enable = set(range(1, 6))
        self.bus.moving_flag_on_staged_goal = {2, 3}
        self.save()
        with self.client() as client:
            client.enable_arm()
            state = client.state()
            self.assertTrue(state["enabled"])
            position = [round((q + math.pi) / tick_rad) for q in state["joints_rad"]]
            self.assertEqual(position[1:3], [852, 3043])
            self.assertEqual(position[0], 2048)
        goals = {
            motor: int.from_bytes(data[:2], "little")
            for motor, address, data in self.bus.writes
            if address == 42
        }
        self.assertEqual([address for _, address, _ in self.bus.writes], [42] * 5 + [40] * 5)
        self.assertEqual([goals[2], goals[3]], [852, 3043])
        self.assertEqual(self.bus.registers[6][40], 0)

    def prepare_goal_enabled_arm(self):
        self.gripper()
        self.plan["device"]["options"]["recover_start_position"] = "true"
        for motor in range(1, 7):
            self.bus.registers[motor][40] = 0
        self.bus.enable_on_goal = set(range(1, 6))
        self.save()

    def test_startup_rejects_initial_mixed_torque_before_any_goal_write(self):
        self.prepare_goal_enabled_arm()
        self.bus.registers[2][40] = 1
        with self.client() as client:
            with self.assertRaisesRegex(DeviceCommandError, "partial torque state"):
                client.enable_arm()
        self.assertEqual(self.bus.writes, [])
        self.assertEqual([self.bus.registers[i][40] for i in range(1, 7)], [0, 1, 0, 0, 0, 0])

    def test_startup_accepts_all_servos_enabling_on_verified_hold_targets(self):
        self.prepare_goal_enabled_arm()
        with self.client() as client:
            client.enable_arm()
            state = client.state()
            self.assertTrue(state["enabled"])
            self.assertFalse(state["moving"] or state["latched"] or state["effector_enabled"])
        self.assertEqual(
            [(i, addr) for i, addr, _ in self.bus.writes], [(i, 42) for i in range(1, 6)]
        )

    def test_startup_confirms_inward_recovery_already_started_by_goal(self):
        self.prepare_goal_enabled_arm()
        self.arm_calibration["elbow_flex"]["range_max"] = 3067
        self.plan["device"]["arm"]["joints"][2]["maximum_rad"] = (
            3051.25 * (2 * math.pi / 4095) - math.pi
        )
        self.bus.word(3, 11, 3067)
        self.bus.word(3, 56, 3070)
        self.save()
        with self.client() as client:
            client.enable_arm()
            self.assertFalse(client.state()["latched"])
        self.assertEqual(int.from_bytes(self.bus.registers[3][56:58], "little"), 3043)
        self.assertEqual([addr for _, addr, _ in self.bus.writes], [42] * 5)

    def test_auto_enable_rejects_mixed_torque_drift_and_changed_goal(self):
        for case, detail in (("partial", "partial"), ("drift", "path"), ("goal", "goal")):
            with self.subTest(case=case):
                self.prepare_goal_enabled_arm()
                self.bus.goal_bias.clear()
                self.bus.replace_enabled_goal_in_feedback.clear()
                self.bus.writes.clear()
                if case == "partial":
                    self.bus.enable_on_goal = {1}
                elif case == "drift":
                    self.bus.goal_bias[1] = 4
                else:
                    self.bus.replace_enabled_goal_in_feedback[1] = 1200
                with self.client() as client:
                    with self.assertRaisesRegex(DeviceCommandError, detail):
                        client.enable_arm()
                    self.assertTrue(client.state()["latched"])
                self.assertFalse(
                    any(addr == 40 or motor == 6 for motor, addr, _ in self.bus.writes)
                )

    def test_torque_loss_during_startup_confirmation_never_reenergizes_released_axis(self):
        self.prepare_goal_enabled_arm()
        self.bus.release_after_enabled_feedback = {2}
        with self.client() as client:
            with self.assertRaisesRegex(DeviceCommandError, "lost healthy enabled feedback"):
                client.enable_arm()
            self.assertTrue(client.state()["latched"])
        self.assertEqual([addr for motor, addr, _ in self.bus.writes if motor == 2], [42])
        self.assertFalse(self.bus.registers[2][40])
        self.assertFalse(any(motor == 6 for motor, _, _ in self.bus.writes))

    def test_startup_recovery_already_enabled_at_the_servo_limit(self):
        tick_rad = 2 * math.pi / 4095
        self.plan["device"]["options"]["recover_start_position"] = "true"
        self.plan["device"]["arm"]["joints"][2]["maximum_rad"] = 3051.25 * tick_rad - math.pi
        self.arm_calibration["elbow_flex"]["range_max"] = 3067
        self.bus.word(3, 11, 3067)
        self.bus.word(3, 56, 3067)
        self.save()
        with self.client() as client:
            client.enable_arm()
            state = client.state()
            self.assertEqual(round((state["joints_rad"][2] + math.pi) / tick_rad), 3067)
            self.assertEqual([address for _, address, _ in self.bus.writes], [42] * 5)
            for motor, address, command in self.bus.writes:
                if motor == 3 and address == 42:
                    self.assertEqual(int.from_bytes(command[:2], "little"), 3067)
            with self.assertRaisesRegex(DeviceCommandError, "target outside joint limits"):
                client.follow_arm(state["joints_rad"], 0.2)
            target = list(state["joints_rad"])
            target[2] = 3000 * tick_rad - math.pi
            self.assertEqual(client.follow_arm(target, 0.2)["status"], "succeeded")
            self.assertEqual(int.from_bytes(self.bus.registers[3][56:58], "little"), 3000)

    def test_roll_can_hold_its_measured_start_and_move_back_into_software_travel(self):
        self.gripper()
        options = self.plan["device"]["options"]
        self.plan["device"]["arm"]["joints"][4].update(minimum_rad=-2.7, maximum_rad=2.8)
        self.arm_calibration["wrist_roll"].update(range_min=0, range_max=4095)
        self.bus.word(5, 9, 0)
        self.bus.word(5, 11, 4095)
        for start in (3965, 125, 4095):
            with self.subTest(start=start):
                self.bus.word(5, 56, start)
                for motor in range(1, 6):
                    self.bus.registers[motor][40] = 0
                self.bus.writes.clear()
                options["recover_start_position"] = "false"
                self.save()
                with self.client() as client:
                    with self.assertRaisesRegex(DeviceCommandError, "wrist_roll at"):
                        client.enable_arm()
                self.assertFalse(self.bus.writes)
                options["recover_start_position"] = "true"
                self.save()
                with self.client() as client:
                    client.enable_arm()
                    state = client.state()
                    self.assertTrue(state["enabled"])
                    self.assertFalse(state["moving"] or state["latched"])
                    self.assertAlmostEqual(
                        state["joints_rad"][4], start * (2 * math.pi / 4095) - math.pi
                    )
                    self.assertEqual(
                        [
                            int.from_bytes(data[:2], "little")
                            for motor, address, data in self.bus.writes
                            if motor == 5 and address == 42
                        ],
                        [start],
                    )
                    self.assertFalse(any(motor == 6 for motor, _, _ in self.bus.writes))
                    with self.assertRaisesRegex(DeviceCommandError, "target outside joint limits"):
                        client.follow_arm(state["joints_rad"], 0.2)
                    delta = math.copysign(2.6, state["joints_rad"][4]) - state["joints_rad"][4]
                    self.assertEqual(client.jog_arm(4, delta, 0.15)["status"], "succeeded")

        self.arm_calibration["wrist_roll"]["range_max"] = 3950
        self.bus.word(5, 11, 3950)
        self.bus.word(5, 56, 3965)
        self.bus.writes.clear()
        self.save()
        with self.client() as client:
            with self.assertRaisesRegex(DeviceCommandError, "wrist_roll at"):
                client.enable_arm()
        self.assertFalse(self.bus.writes)

    def test_startup_recovery_can_hold_after_reentering_the_hardware_travel(self):
        tick_rad = 2 * math.pi / 4095
        self.plan["device"]["options"]["recover_start_position"] = "true"
        self.plan["device"]["arm"]["joints"][2]["maximum_rad"] = 3051.25 * tick_rad - math.pi
        self.arm_calibration["elbow_flex"]["range_max"] = 3067
        self.bus.word(3, 11, 3067)
        self.bus.word(3, 56, 3070)
        self.bus.stall[3] = 3067
        self.save()
        with self.client() as client:
            client.enable_arm()
            self.assertTrue(client.state()["enabled"])
        elbow_goals = [
            int.from_bytes(data[:2], "little")
            for motor, address, data in self.bus.writes
            if motor == 3 and address == 42
        ]
        self.assertEqual(elbow_goals, [3043, 3067])

    def test_startup_recovery_stops_if_encoder_moves_with_staged_goal(self):
        self.plan["device"]["options"]["recover_start_position"] = "true"
        self.plan["device"]["arm"]["joints"][2]["maximum_rad"] = (
            3000.25 * (2 * math.pi / 4095) - math.pi
        )
        self.bus.word(3, 56, 3007)
        for motor in range(1, 7):
            self.bus.registers[motor][40] = 0
        self.bus.moving_flag_on_staged_goal = {3}
        self.bus.displacement_on_staged_goal = {3: 3}
        self.save()
        with self.client() as client:
            with self.assertRaisesRegex(DeviceCommandError, "arm moved while preparing enable"):
                client.enable_arm()
        self.assertEqual([address for _, address, _ in self.bus.writes], [42] * 5)

    def test_startup_recovery_rejects_a_large_correction_before_writing(self):
        self.plan["device"]["options"]["recover_start_position"] = "true"
        self.plan["device"]["arm"]["joints"][2]["maximum_rad"] = (
            3000 * (2 * math.pi / 4095) - math.pi
        )
        self.bus.word(3, 56, 3030)
        for motor in range(1, 7):
            self.bus.registers[motor][40] = 0
        self.save()
        with self.client() as client:
            with self.assertRaisesRegex(DeviceCommandError, "elbow_flex at"):
                client.enable_arm()
        self.assertEqual(self.bus.writes, [])

    def test_late_state_read_does_not_lock_out_the_next_jog(self):
        with self.client() as client:
            self.bus.response_delay = 0.015
            with self.assertRaisesRegex(DeviceCommandError, "state deadline exceeded") as failure:
                client.state(timeout=0.04)
            self.assertFalse(failure.exception.latched)
            self.bus.response_delay = 0
            self.assertFalse(client.state()["latched"])
            self.assertFalse(self.bus.writes)
            self.assertEqual(client.jog_arm(0, 0.05)["status"], "succeeded")

    def test_jog_recovers_only_inward_and_must_arrive_inside_limits(self):
        tick_rad = 2 * math.pi / 4095
        self.plan["device"]["options"]["enable_limit_tolerance_ticks"] = 8
        self.plan["device"]["arm"]["joints"][2]["maximum_rad"] = 3000 * tick_rad - math.pi
        self.save()
        self.bus.word(3, 56, 3007)
        self.bus.next_goal_samples[3] = [3007, 3004, 2999]
        with self.client() as client:
            self.assertEqual(client.jog_arm(2, -30 * tick_rad, 0.15)["status"], "succeeded")
        self.assertEqual([(motor, addr) for motor, addr, _ in self.bus.writes], [(3, 42)])

        for samples in ([3008], [3006, 2999, 3001]):
            with self.subTest(samples=samples), self.client() as client:
                self.bus.word(3, 56, 3007)
                self.bus.next_goal_samples[3] = samples
                with self.assertRaisesRegex(DeviceCommandError, "outside joint limits during jog"):
                    client.jog_arm(2, -30 * tick_rad, 0.15)
                self.assertTrue(client.state()["latched"])

        self.bus.word(3, 56, 3009)
        self.bus.writes.clear()
        with self.client() as client:
            with self.assertRaisesRegex(DeviceCommandError, "outside recovery limits"):
                client.jog_arm(2, -30 * tick_rad, 0.15)
        self.assertEqual(self.bus.writes, [])

    def test_gripper_move_with_the_arm_released_says_to_enable_the_arm(self):
        self.gripper()
        for motor_id in range(1, 6):
            self.bus.registers[motor_id][40] = 0
        with self.client() as client:
            with self.assertRaisesRegex(DeviceCommandError, "arm is not enabled"):
                client.move_effector([1.0], 0.5)
        self.assertEqual(self.bus.writes, [])

    def test_enable_requires_goal_readback_before_any_torque_write(self):
        self.gripper()
        for motor_id in range(1, 7):
            self.bus.registers[motor_id][40] = 0
            self.bus.word(motor_id, 42, 3100)
        self.bus.drop_goals = True
        for effector in (False, True):
            with self.subTest(effector=effector), self.client() as client:
                with self.assertRaises(DeviceCommandError):
                    client.enable_effector() if effector else client.enable_arm()
                self.assertTrue(all(self.bus.registers[i][40] == 0 for i in range(1, 7)))
        self.assertFalse(any(address == 40 for _, address, _ in self.bus.writes))

    def test_encoder_speed_is_bounded_and_unrepresentable_speed_rejected(self):
        with self.client() as client:
            with self.assertRaises(DeviceCommandError):
                client.move_arm([0.1] * 5, 0.00001)
            self.assertEqual(self.bus.writes, [])
            client.move_arm([0.1] * 5, 0.123)
        speed_tick_rad_s = 2 * math.pi / 4096
        speeds = [
            int.from_bytes(data[4:6], "little")
            for _, address, data in self.bus.writes
            if address == 42
        ]
        self.assertTrue(speeds)
        self.assertTrue(all(0 < value * speed_tick_rad_s <= 0.123 for value in speeds))

    def test_wrong_model_rejected_before_any_write(self):
        self.bus.word(3, 3, 888)
        result = self.call("inspect")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("model 777", result.stderr)
        self.assertEqual(self.bus.writes, [])

    def test_complete_sample_age_checked_before_writes(self):
        self.plan["device"]["arm"]["maximum_age_s"] = 0.05
        self.save()
        with self.client() as client:
            self.bus.response_delay = 0.015
            with self.assertRaises(DeviceCommandError):
                client.move_arm([0.1] * 5, 0.1)
        self.assertEqual(self.bus.writes, [])

    def test_gripper_offset_evidence_and_session_pin(self):
        self.gripper()
        self.gripper_calibration["homing_offset"] = 10
        self.save()
        result = self.call("inspect")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("homing offset", result.stderr)
        del self.gripper_calibration["homing_offset"]
        self.save()
        with self.client(False) as client:
            self.bus.word(6, 31, 10)
            with self.assertRaises(DeviceCommandError):
                client.state()
        self.assertEqual(self.bus.writes, [])

    def test_calibration_offset_mismatch_rejects_connection_without_writes(self):
        self.bus.word(2, 31, 7)
        result = self.call("inspect")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("calibration differs", result.stderr)
        self.assertEqual(self.bus.writes, [])

    def test_gripper_both_directions_and_explicit_torque(self):
        self.gripper()
        for reverse in (False, True):
            if reverse:
                self.gripper_calibration.update(open_ticks=2031, closed_ticks=3468)
                self.save()
            with self.client() as client:
                for position in (0, 0.5, 1):
                    self.assertEqual(client.move_effector([position])["status"], "succeeded")
                    self.assertAlmostEqual(
                        client.state()["effector_positions"][0], position, delta=0.001
                    )
                self.assertEqual(client.hold_effector()["status"], "succeeded")
                client.disable_effector()
                self.assertFalse(client.state()["effector_enabled"])
                client.enable_effector()
                self.assertTrue(client.state()["effector_enabled"])

    def test_follow_replaces_targets_while_moving_and_stops_on_hold(self):
        self.bus.stall = {
            motor_id: 2048 for motor_id in range(1, 6)
        }  # The arm never reaches a target here.
        with self.client() as client:
            goals = ([0.05] * 5, [0.1] * 5, [0.15] * 5)
            result = client.follow_arm(goals[0], 0.5)
            self.assertEqual((result["status"], result["detail"][:4]), ("succeeded", "sent"))
            self.bus.registers[1][66] = (
                1  # Now reported moving: a later target may replace the goal.
            )
            for goal in goals[1:]:
                self.assertEqual(client.follow_arm(goal, 0.5)["status"], "succeeded")
            sent = [
                data
                for motor_id, address, data in self.bus.writes
                if motor_id == 1 and address == 42
            ]
            self.assertEqual(len(sent), 3)
            self.assertEqual(
                int.from_bytes(sent[-1][:2], "little"),
                round((0.15 + math.pi) * 4095 / (2 * math.pi)),
            )
            self.bus.registers[1][66] = 0
            self.assertEqual(client.hold_arm()["status"], "succeeded")
            goal = bytes(self.bus.registers[1][42:44])
            self.assertEqual(int.from_bytes(goal, "little"), 2048)  # Hold stops where the arm is.
            self.assertEqual(client.state()["fault"], False)

    def test_point_moves_hand_over_while_the_arm_still_moves(self):
        # line-move on a driver without paths: the next waypoint starts before the arm is still.
        with self.client() as client:
            self.assertIn(
                "within_tolerance",
                client.move_arm([0.05] * 5, 0.5, wait_for_arrival=False)["detail"],
            )
            self.bus.registers[1][66] = 1
            self.assertIn(
                "within_tolerance",
                client.move_arm([0.1] * 5, 0.5, wait_for_arrival=False)["detail"],
            )
            self.bus.registers[1][66] = 0
            self.assertIn("target_reached", client.move_arm([0.15] * 5, 0.5)["detail"])

    def test_follow_needs_a_stationary_start_and_valid_target_before_any_write(self):
        self.bus.registers[1][66] = 1
        with self.client() as client:
            with self.assertRaises(DeviceCommandError):
                client.follow_arm([0.05] * 5, 0.5)
            self.bus.registers[1][66] = 0
            with self.assertRaises(DeviceCommandError):
                client.follow_arm([3.0] * 5, 0.5)
            self.bus.registers[1][40] = 0
            with self.assertRaises(DeviceCommandError):
                client.follow_arm([0.05] * 5, 0.5)
        self.assertEqual(self.bus.writes, [])

    def test_lost_follow_target_latches_the_session(self):
        self.bus.drop_goals = True
        with self.client() as client:
            with self.assertRaises(DeviceCommandError) as lost:
                client.follow_arm([0.05] * 5, 0.5)
            self.assertIn(lost.exception.result["status"], ("fault", "stop_unknown"))
            with self.assertRaises(DeviceCommandError):
                client.follow_arm([0.05] * 5, 0.5)

    def test_gripper_follow_reports_grasp_evidence_without_waiting(self):
        self.gripper()
        self.bus.stall[6] = 2600
        self.bus.word(6, 60, 0x400 | 300)
        with self.client() as client:
            result = client.follow_effector([0.0])
            self.assertEqual((result["status"], result["detail"][:4]), ("succeeded", "sent"))
            state = client.state()
            self.assertTrue(state["effector_holding"])
            self.assertAlmostEqual(state["effector_loads"][0], -0.3)

    def test_gripper_grasp_holding_on_load_and_empty_close(self):
        self.gripper()
        with self.client() as client:
            self.assertTrue(client.capabilities()["effector"]["grasp_detection"])
            # Closing on an object: blocked short of the closed position, load above
            # grip_load_threshold.
            self.bus.stall[6] = 2600
            self.bus.word(
                6, 60, 0x400 | 300
            )  # Present_Load 300 in the negative direction (bit 10).
            result = client.move_effector([0])
            self.assertEqual(
                (result["status"], result["detail"], result["physical_grip_verified"]),
                ("succeeded", "effector_grasp_holding", True),
            )
            state = client.state()
            self.assertTrue(state["effector_holding"])
            self.assertAlmostEqual(state["effector_loads"][0], -0.3)
            goals = [write for write in self.bus.writes if write[:2] == (6, 42)]
            self.assertEqual(client.hold_effector()["status"], "succeeded")
            self.assertEqual(
                [write for write in self.bus.writes if write[:2] == (6, 42)],
                goals,
                "a hold released the grasp",
            )
            # Holding long enough trips overload protection (status bit 5): still a grasp, not a
            # fault.
            self.bus.registers[6][65] = 0x20
            self.assertFalse(client.state()["effector_fault"])
            self.bus.registers[6][65] = 0
            # Nothing in the hand: closing reaches the closed position, which is not a grasp.
            del self.bus.stall[6]
            self.bus.word(6, 60, 0)
            self.assertEqual(client.move_effector([1])["detail"], "effector_position_reached")
            result = client.move_effector([0])
            self.assertEqual(
                (result["detail"], result["physical_grip_verified"]),
                ("effector_position_reached", False),
            )
            self.assertFalse(client.state()["effector_holding"])
            self.bus.registers[6][65] = 0x04  # Any other servo error remains a fault.
            self.assertTrue(client.state()["effector_fault"])

    def test_gripper_load_below_threshold_is_not_a_grasp(self):
        self.gripper()
        self.plan["device"]["options"]["grip_load_threshold"] = 400
        self.plan["device"]["effector"]["timeout_s"] = 0.5
        self.save()
        self.bus.stall[6] = 2600
        self.bus.word(6, 60, 300)
        with self.client() as client:
            with self.assertRaises(DeviceCommandError) as raised:
                client.move_effector([0])
            self.assertIn(raised.exception.result["status"], ("timed_out", "stop_unknown"))

    def test_hand_move_reports_device_timeout_after_a_stalled_move(self):
        self.gripper()
        self.plan["device"]["effector"]["timeout_s"] = 10
        self.save()
        self.bus.stall[6] = 2600
        context = SimpleNamespace(
            plan=lambda unused: self.filename,
            binary=lambda unused: CLI,
            describe=lambda unused: json.loads(self.call("describe").stdout),
        )
        args = SimpleNamespace(plan=None, positions=[1.0], duration=0.05)
        with self.assertRaises(DeviceCommandError) as failure:
            operator_cli.hand_move(context, args)
        self.assertIsInstance(failure.exception.result, dict)
        self.assertEqual(failure.exception.result["status"], "timed_out")
        self.assertTrue(self.bus.writes)
        self.assertTrue(
            all((motor_id, address) == (6, 42) for motor_id, address, _ in self.bus.writes)
        )

    def test_gripper_opening_or_unchanged_target_cannot_report_a_grasp(self):
        self.gripper()
        self.plan["device"]["effector"]["timeout_s"] = 0.15
        for closed, opened in ((2031, 3468), (3468, 2031)):
            self.gripper_calibration.update(closed_ticks=closed, open_ticks=opened)
            self.save()
            span = opened - closed
            for opening in (False, True):
                with self.subTest(closed=closed, opening=opening):
                    self.bus.goal_bias.clear()
                    self.bus.word(6, 56, 2750)
                    self.bus.word(6, 60, 300)
                    with self.client() as client:
                        # An opening overshoot, or drift after an unchanged goal, is not closing.
                        # 0.5 rounds to the current encoder tick in either calibration direction.
                        self.bus.goal_bias[6] = 60 if span > 0 else -60
                        with self.assertRaises(DeviceCommandError) as failure:
                            client.move_effector([0.7 if opening else 0.5], duration_s=0.05)
                        self.assertEqual(failure.exception.result["status"], "timed_out")
                        self.assertFalse(failure.exception.result["physical_grip_verified"])
                        self.assertFalse(client.state()["effector_holding"])

    def test_gripper_closing_grip_then_opening_replaces_direction_in_both_calibrations(self):
        self.gripper()
        self.plan["device"]["effector"]["timeout_s"] = 0.15
        for closed, opened in ((2031, 3468), (3468, 2031)):
            with self.subTest(closed=closed):
                self.gripper_calibration.update(closed_ticks=closed, open_ticks=opened)
                self.save()
                span = opened - closed
                self.bus.word(6, 56, 2750)
                self.bus.word(6, 60, 300)
                self.bus.stall[6] = round(closed + 0.3 * span)
                with self.client() as client:
                    result = client.move_effector([0], duration_s=0.05)
                    self.assertEqual(result["detail"], "effector_grasp_holding")
                    self.assertTrue(result["physical_grip_verified"])
                    goals = len(self.bus.writes)
                    self.assertEqual(client.hold_effector()["status"], "succeeded")
                    self.assertEqual(len(self.bus.writes), goals, "holding rewrote the grasp goal")
                    # Opening is blocked at the old position under load: never a closing grip.
                    with self.assertRaises(DeviceCommandError) as failure:
                        client.move_effector([1], duration_s=0.05)
                    self.assertEqual(failure.exception.result["status"], "timed_out")
                    self.assertFalse(client.state()["effector_holding"])
                self.bus.stall.clear()

    def test_gripper_torque_loss_after_submission_faults_before_arrival_or_timeout(self):
        self.gripper()
        for stalled in (False, True):
            with self.subTest(stalled=stalled):
                self.bus.registers[6][40] = 1
                self.bus.word(6, 56, 2750)
                self.bus.stall = {6: 2750} if stalled else {}
                self.bus.disable_on_goal.add(6)
                with self.client() as client:
                    started = time.monotonic()
                    with self.assertRaises(DeviceCommandError) as failure:
                        client.move_effector([0.7], duration_s=0.05)
                    self.assertLess(time.monotonic() - started, 1.0)
                    self.assertEqual(failure.exception.result["status"], "stop_unknown")
                    self.assertIn("disabled", failure.exception.result["detail"])
                    state = client.state()
                    self.assertFalse(state["effector_enabled"])
                    self.assertTrue(state["latched"])

    def test_unconfigured_gripper_protection_refuses_enable_without_writes(self):
        self.gripper()
        self.bus.registers[6][40] = 0
        self.bus.word(6, 16, 1000)  # Factory Max_Torque_Limit: protection was never configured.
        with self.client() as client:
            with self.assertRaises(DeviceCommandError) as raised:
                client.enable_effector()
            self.assertIn("so101-calibrate configure", str(raised.exception))
        self.assertEqual([write for write in self.bus.writes if write[0] == 6], [])

    def test_gripper_missing_calibration_rejected_before_open(self):
        self.gripper()
        del self.plan["device"]["options"]["gripper_calibration"]
        self.save()
        self.assertNotEqual(self.call("inspect").returncode, 0)
        self.assertEqual(self.bus.requests, [])

    def test_faults_and_mode_are_reported_and_prevent_targets(self):
        for address in (33, 65):
            with self.subTest(address=address):
                self.bus.registers[3][address] = 1
                with self.client() as client:
                    with self.assertRaises(DeviceCommandError):
                        client.move_arm([0.1] * 5, 0.1)
                self.bus.registers[3][address] = 0
        self.assertEqual(self.bus.writes, [])

    def test_fragmented_feedback_is_accepted(self):
        self.bus.failure = "fragment"
        self.assertEqual(self.call("inspect").returncode, 0)
        self.assertEqual(self.bus.writes, [])

    def test_transport_errors_fail_bounded_without_writes(self):
        for failure in ("timeout", "partial", "checksum", "id"):
            with self.subTest(failure=failure):
                self.bus.failure = failure
                start = time.monotonic()
                result = self.call("inspect")
                self.assertNotEqual(result.returncode, 0)
                self.assertLess(
                    time.monotonic() - start, 5
                )  # A stalled frame: about 3 s of driver retries.
        self.assertEqual(self.bus.writes, [])

    def test_port_alias_exclusive_even_with_distinct_resource_id(self):
        with self.client(False):
            alias = self.directory / "serial"
            alias.symlink_to(self.bus.port)
            self.plan["device"]["options"]["port"] = "serial"
            self.plan["device"]["arm"]["resource_id"] += "_other"
            self.save()
            result = self.call("inspect")
            self.assertNotEqual(result.returncode, 0)
        self.assertEqual(self.bus.writes, [])


class BusTests(unittest.TestCase):
    """The shared library over the motor driver, as so101-calibrate loads it."""

    def setUp(self):
        self.bus = ServoBus()
        self.addCleanup(self.bus.close)
        for motor_id in self.bus.registers:
            self.bus.registers[motor_id][40] = 0
            self.bus.registers[motor_id][21] = 16

    def tool(self, *arguments, site=None):
        if site is None:
            temporary = tempfile.TemporaryDirectory(prefix="so101-site-")
            self.addCleanup(temporary.cleanup)
            site = temporary.name
        return subprocess.run(
            [
                sys.executable,
                str(CALIBRATE),
                *arguments,
                "--port",
                self.bus.port,
                "--library",
                LIBRARY,
                "--site",
                str(site),
            ],
            text=True,
            capture_output=True,
            timeout=20,
        )

    def test_status_keeps_stdout_machine_readable_and_never_writes(self):
        result = self.tool("status")
        self.assertEqual(result.returncode, 0, result.stderr)
        servos = [json.loads(line) for line in result.stdout.splitlines()]
        self.assertEqual([servo["id"] for servo in servos], list(range(1, 7)))
        self.assertEqual(self.bus.writes, [])

    def test_configure_uses_the_motor_eeprom_lock_and_repeats_without_writes(self):
        self.bus.registers[1][21] = 32
        result = self.tool("configure", "--part", "arm")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(self.bus.registers[1][21], 16)
        written = [
            (address, bytes(data)) for motor_id, address, data in self.bus.writes if motor_id == 1
        ]
        self.assertEqual(written, [(55, b"\x00"), (21, b"\x10"), (55, b"\x01")])
        self.assertFalse(any(address == 40 for _, address, _ in self.bus.writes))
        self.bus.writes.clear()
        self.assertEqual(self.tool("configure", "--part", "arm").returncode, 0)
        self.assertEqual(self.bus.writes, [])

    def test_limits_read_the_site_files_the_device_templates_name(self):
        with tempfile.TemporaryDirectory(prefix="so101-site-") as site:
            missing = self.tool("limits", site=site)
            self.assertEqual(missing.returncode, 1)
            self.assertIn("so101-calibrate capture", missing.stderr)
            arm = {
                name: dict(id=index + 1, homing_offset=0, range_min=1000, range_max=3000)
                for index, name in enumerate(JOINTS)
            }
            (Path(site) / "so101").mkdir()
            (Path(site) / "so101/so101_calibration.json").write_text(json.dumps(arm))
            (Path(site) / "so101/so101_gripper_calibration.json").write_text(
                json.dumps(dict(motor_id=6, open_ticks=3400, closed_ticks=2000, homing_offset=0))
            )
            result = self.tool("limits", site=site)
            self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(
            [(self.bus.registers[i][9:11], self.bus.registers[i][11:13]) for i in (1, 6)],
            [
                ((1000).to_bytes(2, "little"), (3000).to_bytes(2, "little")),
                ((2000).to_bytes(2, "little"), (3400).to_bytes(2, "little")),
            ],
        )

    def test_capture_and_all_keep_an_existing_site_file_without_bus_traffic(self):
        for operation in ("capture", "all"):
            with self.subTest(operation=operation):
                with tempfile.TemporaryDirectory(prefix="so101-site-") as site:
                    (Path(site) / "so101").mkdir()
                    (Path(site) / "so101/so101_gripper_calibration.json").write_text("{}")
                    result = self.tool(operation, site=site)
                    self.assertEqual(result.returncode, 1)
                    self.assertIn("existing calibration kept", result.stderr)
                    self.assertEqual(
                        (Path(site) / "so101/so101_gripper_calibration.json").read_text(), "{}"
                    )
                    self.assertFalse((Path(site) / "so101/so101_calibration.json").exists())
        self.assertEqual(self.bus.requests, [])

    def test_lost_write_is_reported_though_the_servo_acknowledged_it(self):
        self.bus.drop_goals = True
        bus = calibration.RegisterBus(LIBRARY, self.bus.port, [1])
        self.addCleanup(bus.close)
        with self.assertRaisesRegex(OSError, "write not confirmed"):
            bus.write(1, 42, 2, 100)

    def test_second_owner_is_refused_until_the_first_releases(self):
        first = calibration.RegisterBus(LIBRARY, self.bus.port, [1])
        self.assertEqual(first.read(1, 3, 2), 777)
        with self.assertRaises(OSError) as refused:
            calibration.RegisterBus(LIBRARY, self.bus.port, [1])
        self.assertEqual(refused.exception.errno, errno.EBUSY)
        first.close()
        second = calibration.RegisterBus(LIBRARY, self.bus.port, [1])
        self.addCleanup(second.close)
        self.assertEqual(second.read(1, 3, 2), 777)


if __name__ == "__main__":
    unittest.main()
