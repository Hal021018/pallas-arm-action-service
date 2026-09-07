"""Offline tests: execute selected real source definitions with fake ROS/SDK.

No network access, hardware connection or real motion occurs.
"""
import ast
import math
import os
from pathlib import Path
import re
import threading
import types
import typing
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / '01_源码/20260907_严格去使能后断连/dual_arm_motion_actions.py'
BASE = ROOT / '99_历史版本/20260902_disconnect前强制去使能_已修改/dual_arm_motion_actions.py'
TEXT = SOURCE.read_text(encoding='utf-8-sig')
TREE = ast.parse(TEXT)
NS = dict(vars(typing))
CLOCK = types.SimpleNamespace(monotonic=lambda: 100.0, sleep=lambda _: None)
NS.update(math=math, time=CLOCK, threading=threading, Node=object,
          Odometry=object, MotionSnapshot=object, Profile=lambda *args: args,
          rclpy=types.SimpleNamespace(ok=lambda: True),
          extract_error_codes=lambda exc: set(map(int, re.findall(r'-\d+', str(exc)))))

# Evaluate literal/profile constants only. Environment/mode detection is not run.
for stmt in TREE.body:
    if isinstance(stmt, ast.Assign):
        try:
            exec(compile(ast.Module(body=[stmt], type_ignores=[]), str(SOURCE), 'exec'), NS)
        except NameError:
            pass
for name in ('MotionFailure', 'ActionCancelled', 'UnsafeToDisconnect', 'ChassisMotionFailure',
             'Arm', 'RightArmActionLibrary'):
    stmt = next(n for n in TREE.body if isinstance(n, ast.ClassDef) and n.name == name)
    exec(compile(ast.Module(body=[stmt], type_ignores=[]), str(SOURCE), 'exec'), NS)
node = next(n for n in TREE.body if isinstance(n, ast.ClassDef) and n.name == 'DualArmActionNode')
methods = {'_on_odom', 'has_pose', 'current_yaw', '_monitor_handle_release', '_yaw_control_task'}
node.body = [n for n in node.body if isinstance(n, ast.FunctionDef) and n.name in methods]
exec(compile(ast.Module(body=[node], type_ignores=[]), str(SOURCE), 'exec'), NS)
Arm = NS['Arm']
Node = NS['DualArmActionNode']
Library = NS['RightArmActionLibrary']
MODE_NS = {'os': os}
MODE_AST = next(n for n in TREE.body if isinstance(n, ast.FunctionDef) and n.name == 'detect_arm_mode')
exec(compile(ast.Module(body=[MODE_AST], type_ignores=[]), str(SOURCE), 'exec'), MODE_NS)


def odom(degrees):
    angle = math.radians(degrees) / 2
    q = types.SimpleNamespace(x=0.0, y=0.0, z=math.sin(angle), w=math.cos(angle))
    return types.SimpleNamespace(pose=types.SimpleNamespace(pose=types.SimpleNamespace(orientation=q)))


def feedback_node():
    obj = Node()
    obj._chassis_lock = threading.Lock()
    obj._last_pose_update_monotonic = None
    obj._previous_yaw = None
    obj._continuous_yaw = 0.0
    return obj


class FakeController:
    def __init__(self, fail_connect=False, fail_power=False, fail_disconnect=False):
        self.events = []
        self.fail_connect = fail_connect
        self.fail_power = fail_power
        self.fail_disconnect = fail_disconnect

    def connect(self, ip):
        self.events.append(('connect', ip))
        if self.fail_connect:
            raise RuntimeError('-20035')

    def set_power_enable(self, state):
        self.events.append(('power', state))
        if self.fail_power:
            raise RuntimeError('power failed')

    def disconnect(self):
        self.events.append(('disconnect',))
        if self.fail_disconnect:
            raise RuntimeError('disconnect failed')


class Tests(unittest.TestCase):
    def test_mode_single(self):
        with patch.dict(os.environ, {'PALLAS_ARM_MODE': 'single'}, clear=True):
            self.assertEqual(MODE_NS['detect_arm_mode'](), 'single')

    def test_mode_dual(self):
        with patch.dict(os.environ, {'PALLAS_ARM_MODE': 'dual'}, clear=True):
            self.assertEqual(MODE_NS['detect_arm_mode'](), 'dual')

    def test_mode_missing_refuses_start(self):
        with patch.dict(os.environ, {}, clear=True):
            with self.assertRaisesRegex(RuntimeError, 'explicitly configured'):
                MODE_NS['detect_arm_mode']()

    def test_mode_empty_or_invalid_refuses_start(self):
        for value in ('', ' ', 'auto', 'left', '192.168.0.144'):
            with self.subTest(value=value), patch.dict(os.environ, {'PALLAS_ARM_MODE': value}, clear=True):
                with self.assertRaises(RuntimeError):
                    MODE_NS['detect_arm_mode']()

    def test_mode_normalization_preserved(self):
        with patch.dict(os.environ, {'PALLAS_ARM_MODE': ' Dual '}, clear=True):
            self.assertEqual(MODE_NS['detect_arm_mode'](), 'dual')

    def test_obsolete_host_list_cannot_select_mode(self):
        with patch.dict(os.environ, {'PALLAS_DUAL_HOSTS': '192.168.0.144'}, clear=True):
            with self.assertRaises(RuntimeError):
                MODE_NS['detect_arm_mode']()

    def test_no_ip_detection_in_source(self):
        self.assertNotIn('192.168.0.144', TEXT)
        self.assertNotIn('PALLAS_DUAL_HOSTS', TEXT)
        self.assertNotIn('import socket', TEXT)
        self.assertNotIn('gethostbyname', TEXT)

    def test_odom_nested_orientation(self):
        obj = feedback_node()
        obj._on_odom(odom(37))
        self.assertAlmostEqual(obj.current_yaw(), math.radians(37))
        self.assertTrue(obj.has_pose())

    def test_wrap_both_directions(self):
        for first, second, expected in [(179, -179, 181), (-179, 179, -181)]:
            obj = feedback_node()
            obj._on_odom(odom(first))
            obj._on_odom(odom(second))
            self.assertAlmostEqual(math.degrees(obj.current_yaw()), expected)

    def test_full_turn_is_not_zero(self):
        obj = feedback_node()
        for degree in (20, 100, 179, -100, -20, 20):
            obj._on_odom(odom(degree))
        self.assertAlmostEqual(math.degrees(obj.current_yaw()), 380)

    def test_absent_and_stale_feedback(self):
        obj = feedback_node()
        self.assertFalse(obj.has_pose())
        obj._on_odom(odom(20))
        obj._last_pose_update_monotonic = 98.0
        self.assertFalse(obj.has_pose())

    def test_invalid_quaternion_does_not_refresh(self):
        for values in ((0, 0, 0, 0), (0, 0, float('nan'), 1), (0, 0, 0, float('inf'))):
            obj = feedback_node()
            message = odom(0)
            q = message.pose.pose.orientation
            q.x, q.y, q.z, q.w = values
            obj._on_odom(message)
            self.assertFalse(obj.has_pose())

    def test_close_power_off_then_disconnect_and_idempotent(self):
        obj = Arm('test', 'right')
        ctrl = FakeController()
        obj.controller, obj.is_connected = ctrl, True
        self.assertEqual(obj.close(), [])
        self.assertEqual(obj.close(), [])
        self.assertEqual(ctrl.events, [('power', False), ('disconnect',)])
        self.assertIsNone(obj.controller)
        self.assertFalse(obj.is_connected)

    def test_power_disable_failure_is_reported_and_blocks_disconnect(self):
        obj = Arm('test', 'right')
        ctrl = FakeController(fail_power=True, fail_disconnect=True)
        obj.controller, obj.is_connected = ctrl, True
        self.assertEqual(len(obj.close()), 1)
        self.assertEqual(ctrl.events, [('power', False)] * NS['POWER_DISABLE_RETRY_COUNT'])
        self.assertIs(obj.controller, ctrl)
        self.assertTrue(obj.is_connected)

    def test_rejected_connect_never_powers_external_owner(self):
        ctrl = FakeController(fail_connect=True)
        NS['Controller'] = lambda: ctrl
        obj = Arm('test', 'right')
        with self.assertRaisesRegex(RuntimeError, '-20035'):
            obj.connect()
        self.assertEqual(obj.close(), [])
        self.assertEqual(ctrl.events, [('connect', 'test')])

    def test_probe_uses_close_and_only_ready_after_release(self):
        ctrl = FakeController()
        NS['Controller'] = lambda: ctrl
        NS['rclpy'].ok = lambda: True
        obj = Node()
        obj.dual_enabled = False
        obj._state_lock = threading.Lock()
        obj._session = None
        obj._physical_alarm_latched = False
        obj._handle_release_monitor_active = True
        obj.get_logger = lambda: Mock()
        obj._status = Mock()
        obj._monitor_handle_release()
        self.assertEqual(ctrl.events, [('connect', NS['RIGHT_ARM_IP']), ('power', False), ('disconnect',)])
        obj._status.assert_called_once_with('ready')

    def test_probe_busy_never_powers_or_disconnects(self):
        ctrl = FakeController(fail_connect=True)
        NS['Controller'] = lambda: ctrl
        NS['rclpy'].ok = Mock(side_effect=[True, False])
        obj = Node()
        obj.dual_enabled = False
        obj._state_lock = threading.Lock()
        obj._session = None
        obj._physical_alarm_latched = False
        obj._handle_release_monitor_active = True
        obj.get_logger = lambda: Mock()
        obj._status = Mock()
        obj._monitor_handle_release()
        self.assertEqual(ctrl.events, [('connect', NS['RIGHT_ARM_IP'])])
        obj._status.assert_not_called()

    def test_only_close_contains_disconnect(self):
        tree = ast.parse(TEXT)
        places = []
        for cls in (n for n in tree.body if isinstance(n, ast.ClassDef)):
            for method in (n for n in cls.body if isinstance(n, ast.FunctionDef)):
                for call in ast.walk(method):
                    if isinstance(call, ast.Call) and isinstance(call.func, ast.Attribute) and call.func.attr == 'disconnect':
                        places.append((cls.name, method.name))
        self.assertEqual(places, [('Arm', 'close')])
        self.assertNotIn('power_off=', TEXT)
        self.assertNotIn('/base_link_pose', TEXT)
        self.assertIn('Odometry, "/odom", self._on_odom, qos_profile_sensor_data', TEXT)

    def test_motion_poses_unchanged(self):
        def poses(text):
            results = {}
            for item in ast.parse(text).body:
                if isinstance(item, ast.Assign) and isinstance(item.value, ast.Tuple):
                    results[ast.unparse(item.targets[0])] = ast.dump(item.value)
            return results
        self.assertEqual(poses(TEXT), poses(BASE.read_text(encoding='utf-8-sig')))

    def make_dance(self, fail=False, has_pose=True):
        events = []
        chassis = types.SimpleNamespace(yaw=0.4)
        chassis.has_pose = lambda: has_pose
        chassis.current_yaw = lambda: chassis.yaw
        chassis.set_mode = lambda mode: events.append(('mode', mode))
        chassis.start_yaw_control = lambda event: events.append(('start',))
        chassis.stop_yaw_control = lambda: events.append(('stop',))
        def target(value, **kw):
            chassis.yaw = value
            events.append(('target', value, kw))
        chassis.set_target_yaw = target
        chassis.reached = Mock(side_effect=[False] + [True] * 20)
        def check(phase):
            if fail:
                raise RuntimeError('/odom feedback stale')
        chassis.raise_if_yaw_failed = check
        arms = types.SimpleNamespace(cancel_event=threading.Event())
        obj = Library(arms, chassis)
        obj._prepare = lambda *a: None
        obj._set_profile = lambda *a: None
        obj._wait = lambda seconds, phase: events.append(('wait', seconds, phase))
        obj._dance_dispatch = lambda pose, phase: events.append(('pose', pose, phase))
        obj._dance_wait_still = lambda phase: events.append(('still', phase))
        obj._dance_move = lambda pose, phase: events.append(('settled_pose', pose, phase))
        obj._hand = lambda: types.SimpleNamespace(open=lambda: events.append(('hand_open',)), half_heart=lambda: events.append(('half_heart',)))
        obj._recover_dance_arm_after_failure = lambda exc: events.append(('failure_cleanup',))
        return obj, events

    def test_dance_targets_final_hold_and_zero(self):
        obj, events = self.make_dance()
        obj.dance()
        targets = [e for e in events if e[0] == 'target']
        self.assertEqual(len(targets), 14)
        self.assertAlmostEqual(targets[-1][1], 0.4 + math.tau)
        self.assertAlmostEqual(targets[-2][1], 0.4 + math.radians(20) + math.tau)
        self.assertEqual(targets[-2][2]['max_angular_speed'], 0.6)
        self.assertTrue(any(e[0] == 'wait' and e[1] == 2.0 for e in events))
        self.assertEqual([e[1] for e in events if e[0] == 'settled_pose'], [NS['ZERO']])
        self.assertEqual(events[-1], ('stop',))

    def test_dance_failure_stops_chassis_before_arm_cleanup(self):
        obj, events = self.make_dance(fail=True)
        with self.assertRaisesRegex(RuntimeError, '/odom'):
            obj.dance()
        index = events.index(('failure_cleanup',))
        self.assertEqual(events[index - 1], ('stop',))
        self.assertEqual(events[-1], ('stop',))

    def test_dance_rejects_missing_odom_without_motion(self):
        obj, events = self.make_dance(has_pose=False)
        with self.assertRaisesRegex(RuntimeError, 'fresh /odom'):
            obj.dance()
        self.assertEqual(events, [])

    def yaw_worker(self, target=1.0):
        obj = feedback_node()
        obj._chassis_active = True
        obj._chassis_cancel_event = threading.Event()
        obj._chassis_deadline = 200.0
        obj._target_yaw = target
        obj._chassis_kp = 1.3
        obj._chassis_reached = False
        obj._chassis_reached_samples = 0
        obj.get_logger = lambda: Mock()
        obj._publish_chassis_speed = Mock()
        return obj

    def test_stale_odom_stops_rotation(self):
        obj = self.yaw_worker()
        obj._last_pose_update_monotonic = 98.0
        obj._yaw_control_task()
        self.assertIn('/odom feedback stale', obj._chassis_failure_reason)
        self.assertTrue(obj._chassis_cancel_event.is_set())
        self.assertFalse(obj._chassis_active)
        obj._publish_chassis_speed.assert_called_once_with(0.0, 0.0)

    def test_stable_final_pose_retires_old_deadline(self):
        obj = self.yaw_worker(target=0.0)
        obj._chassis_deadline = 90.0
        obj._chassis_reached_samples = 4
        obj._publish_chassis_speed.side_effect = lambda *args: setattr(obj, '_chassis_active', False)
        obj._yaw_control_task()
        self.assertTrue(obj._chassis_reached)
        self.assertIsNone(obj._chassis_deadline)
        self.assertIsNone(obj._chassis_max_commanded_travel_rad)
        self.assertFalse(obj._chassis_cancel_event.is_set())


if __name__ == '__main__':
    unittest.main(verbosity=2)
