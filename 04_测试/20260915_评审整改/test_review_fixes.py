"""Offline regression tests for the 2026-09-15 code-review fixes.

The tests execute selected definitions from the real source with small fakes;
no ROS graph, PallasSDK library, network connection, or robot is required.
"""

import ast
from dataclasses import field
import math
from pathlib import Path
import threading
import time
import types
import typing
import unittest


ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / "01_源码" / "当前版本" / "dual_arm_motion_actions.py"
TEXT = SOURCE.read_text(encoding="utf-8-sig")
TREE = ast.parse(TEXT)


def _assignments(namespace):
    for statement in TREE.body:
        if isinstance(statement, (ast.Assign, ast.AnnAssign)):
            try:
                exec(
                    compile(ast.Module(body=[statement], type_ignores=[]), str(SOURCE), "exec"),
                    namespace,
                )
            except (NameError, TypeError):
                pass


NS = dict(vars(typing))
NS.update(
    math=math,
    threading=threading,
    time=time,
    dataclass=__import__("dataclasses").dataclass,
    Node=object,
    String=lambda: types.SimpleNamespace(data=""),
    Int32=object,
    Odometry=object,
    Twist=object,
    os=types.SimpleNamespace(_exit=lambda code: (_ for _ in ()).throw(SystemExit(code))),
    Callable=typing.Callable,
    Any=typing.Any,
    Dict=typing.Dict,
    Iterable=typing.Iterable,
    List=typing.List,
    Optional=typing.Optional,
    Sequence=typing.Sequence,
    Tuple=typing.Tuple,
    field=field,
)
_assignments(NS)


def _class(name):
    node = next(
        item for item in TREE.body
        if isinstance(item, ast.ClassDef) and item.name == name
    )
    exec(compile(ast.Module(body=[node], type_ignores=[]), str(SOURCE), "exec"), NS)
    return NS[name]


_helper = next(
    item for item in TREE.body
    if isinstance(item, ast.FunctionDef) and item.name == "_require_finite_axes"
)
exec(compile(ast.Module(body=[_helper], type_ignores=[]), str(SOURCE), "exec"), NS)


# Exceptions/helper are needed by Arm and DualArmActions at call time.
for _name in ("MotionFailure", "UnsafeToDisconnect", "ChassisMotionFailure", "ActionCancelled"):
    _class(_name)
for _name in ("MotionSnapshot", "ActionSession", "Arm", "DualArmActions"):
    _class(_name)

Arm = NS["Arm"]
DualArmActions = NS["DualArmActions"]
NodeClass = _class("DualArmActionNode")


class FakePosition:
    def __init__(self, values):
        self.values = list(values)

    def toList(self):
        return list(self.values)


class FakeRobot:
    def __init__(self, position, speed):
        self.position = position
        self.speed = speed
        self.abort_calls = 0

    def get_joint_pos(self, timeout=1000):
        return FakePosition(self.position)

    def get_joint_speed(self, timeout=1000):
        return list(self.speed)

    def abort(self, timeout=5000):
        self.abort_calls += 1


class ReviewFixTests(unittest.TestCase):
    def test_r04_invalid_feedback_never_becomes_zero_motion(self):
        cases = ([], [0.0] * 6, [0.0] * 6 + [float("nan")], [0.0] * 6 + [float("inf")])
        for invalid in cases:
            arm = Arm("test", "right")
            arm.robot = FakeRobot(invalid, invalid)
            with self.subTest(feedback=invalid), self.assertRaises(NS["MotionFailure"]):
                arm.snapshot([0.0] * 7)

    def test_r04_valid_seven_axis_feedback_preserves_values(self):
        arm = Arm("test", "right")
        arm.robot = FakeRobot([1, 2, 3, 4, 5, 6, 7], [0.01] * 7)
        snapshot = arm.snapshot([0.0] * 7)
        self.assertEqual(snapshot.position[:7], [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0])
        self.assertAlmostEqual(snapshot.max_error_deg, 7.0)
        self.assertAlmostEqual(snapshot.max_speed_rad_s, 0.01)

    def test_r01_live_move_j_blocks_diagnostics_and_abort(self):
        original_timeout = NS["MOTION_COMMAND_TIMEOUT_MS"]
        original_grace = NS["DISPATCH_RETURN_GRACE_SEC"]
        original_gate = NS["DISPATCH_GATE_TIMEOUT_SEC"]
        NS["MOTION_COMMAND_TIMEOUT_MS"] = 30
        NS["DISPATCH_RETURN_GRACE_SEC"] = 0.03
        NS["DISPATCH_GATE_TIMEOUT_SEC"] = 0.2
        try:
            entered = threading.Event()
            release = threading.Event()

            class BlockingArm:
                def __init__(self, label):
                    self.label = label
                    self.robot = object()
                    self.controller = types.SimpleNamespace(
                        check_error=lambda timeout=1000: (_ for _ in ()).throw(
                            AssertionError("diagnostics touched a live SDK handle")
                        )
                    )
                    self.is_connected = True

                def move_to(self, pose):
                    entered.set()
                    release.wait(2.0)

            actions = DualArmActions(lambda _: None, lambda _: None, dual_enabled=False)
            actions.right = BlockingArm("right")
            actions.left = BlockingArm("left")
            with self.assertRaises(NS["UnsafeToDisconnect"]):
                actions._dispatch_moves_concurrently(((actions.right, [0.0] * 7),), "test")
            self.assertTrue(entered.is_set())
            self.assertTrue(actions.native_call_in_flight())
            self.assertIn("SDK call in flight", actions._controller_errors(actions.right))
            self.assertFalse(actions._abort_and_confirm_stopped("test"))
            self.assertFalse(actions._safe_to_disconnect)
            release.set()
            for thread in threading.enumerate():
                if thread.name.startswith("test-right-move-j"):
                    thread.join(1.0)
            self.assertFalse(actions.native_call_in_flight())
        finally:
            NS["MOTION_COMMAND_TIMEOUT_MS"] = original_timeout
            NS["DISPATCH_RETURN_GRACE_SEC"] = original_grace
            NS["DISPATCH_GATE_TIMEOUT_SEC"] = original_gate

    def test_r02_linear_stop_cancels_worker_before_final_zero(self):
        node = NodeClass.__new__(NodeClass)
        node._linear_workers_lock = threading.Lock()
        node._linear_workers = {}
        published = []
        node._publish_chassis_speed = lambda linear=0.0, angular=0.0: published.append(
            (linear, angular)
        )
        node.get_logger = lambda: types.SimpleNamespace(warn=lambda _: None)
        cancel = threading.Event()
        worker = node.start_linear_motion(cancel, speed=1.0, distance=2.0)
        time.sleep(0.02)
        self.assertTrue(node.stop_linear_motion(worker))
        self.assertFalse(worker.is_alive())
        self.assertEqual(published[-1], (0.0, 0.0))
        stop_index = len(published) - 1
        self.assertTrue(all(linear == 0.0 for linear, _ in published[stop_index:]))
        self.assertFalse(node._linear_workers)

    def test_r03_shutdown_cancels_and_joins_action_before_ros_destroy(self):
        node = NodeClass.__new__(NodeClass)
        node._state_lock = threading.Lock()
        node._shutdown_event = threading.Event()
        node._shutting_down = False
        node._handle_release_monitor_active = False
        node._handle_release_monitor_thread = None
        node._linear_workers_lock = threading.Lock()
        node._linear_workers = {}
        node.get_logger = lambda: types.SimpleNamespace(error=lambda _: None)
        node.stop_yaw_control = lambda: None
        node.stop_all_linear_motion = lambda: True
        exited = threading.Event()

        def worker_body():
            while not session.cancel_event.is_set():
                time.sleep(0.005)
            exited.set()

        session = types.SimpleNamespace(
            thread=None,
            intent="none",
            cancel_event=threading.Event(),
        )
        session.thread = threading.Thread(target=worker_body, daemon=True)
        session.thread.start()
        node._session = session
        self.assertTrue(node.shutdown(timeout_sec=1.0))
        self.assertTrue(node._shutting_down)
        self.assertTrue(exited.is_set())
        self.assertFalse(session.thread.is_alive())

    def test_r05_status_waits_for_state_gate(self):
        node = NodeClass.__new__(NodeClass)
        node._state_lock = threading.Lock()
        node._status_lock = threading.Lock()
        node._shutting_down = False
        published = []
        node.publisher = types.SimpleNamespace(
            publish=lambda message: published.append(message.data)
        )
        NS["String"] = lambda: types.SimpleNamespace(data="")
        node._state_lock.acquire()
        try:
            worker = threading.Thread(target=node._status, args=("busy",))
            worker.start()
            time.sleep(0.02)
            self.assertEqual(published, [])
        finally:
            node._state_lock.release()
        worker.join(1.0)
        self.assertEqual(published, ["busy"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
