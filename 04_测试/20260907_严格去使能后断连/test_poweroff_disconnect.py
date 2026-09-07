import ast
import sys
import time
import unittest
from pathlib import Path
from typing import List, Optional, Sequence


SOURCE = (
    Path(__file__).parents[2]
    / "01_源码"
    / "20260907_严格去使能后断连"
    / "dual_arm_motion_actions.py"
)


def load_arm_class():
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    arm_node = next(
        node for node in tree.body
        if isinstance(node, ast.ClassDef) and node.name == "Arm"
    )
    module = ast.Module(body=[arm_node], type_ignores=[])
    class MotionSnapshot:
        pass

    namespace = {
        "List": List,
        "Optional": Optional,
        "Sequence": Sequence,
        "Controller": object,
        "MotionSnapshot": MotionSnapshot,
        "time": time,
        "POWER_DISABLE_RETRY_COUNT": 3,
        "POWER_DISABLE_RETRY_INTERVAL_SEC": 0.0,
    }
    exec(compile(module, str(SOURCE), "exec"), namespace)
    return tree, namespace["Arm"]


TREE, Arm = load_arm_class()


class FakeController:
    def __init__(self, power_failures=0, disconnect_failure=False):
        self.power_failures = power_failures
        self.disconnect_failure = disconnect_failure
        self.events = []

    def set_power_enable(self, enabled):
        self.events.append(("power", enabled))
        if self.power_failures:
            self.power_failures -= 1
            raise RuntimeError("power disable failed")

    def disconnect(self):
        self.events.append(("disconnect",))
        if self.disconnect_failure:
            raise RuntimeError("disconnect failed")


def owned_arm(controller):
    arm = Arm("test", "测试臂")
    arm.controller = controller
    arm.robot = object()
    arm.is_connected = True
    return arm


class PowerOffBeforeDisconnectTests(unittest.TestCase):
    def test_successful_close_orders_power_off_before_disconnect(self):
        controller = FakeController()
        arm = owned_arm(controller)

        self.assertEqual(arm.close(), [])
        self.assertEqual(controller.events, [("power", False), ("disconnect",)])
        self.assertFalse(arm.is_connected)
        self.assertIsNone(arm.controller)

    def test_transient_power_failure_retries_before_disconnect(self):
        controller = FakeController(power_failures=2)
        arm = owned_arm(controller)

        self.assertEqual(arm.close(), [])
        self.assertEqual(
            controller.events,
            [("power", False), ("power", False), ("power", False), ("disconnect",)],
        )

    def test_persistent_power_failure_forbids_disconnect(self):
        controller = FakeController(power_failures=3)
        arm = owned_arm(controller)

        errors = arm.close()
        self.assertEqual(
            controller.events,
            [("power", False), ("power", False), ("power", False)],
        )
        self.assertEqual(len(errors), 1)
        self.assertIn("禁止 disconnect", str(errors[0]))
        self.assertTrue(arm.is_connected)
        self.assertIs(arm.controller, controller)

    def test_source_has_no_disconnect_bypass(self):
        disconnect_calls = [
            node for node in ast.walk(TREE)
            if isinstance(node, ast.Call)
            and isinstance(node.func, ast.Attribute)
            and node.func.attr == "disconnect"
        ]
        self.assertEqual(len(disconnect_calls), 1)
        arm_node = next(
            node for node in TREE.body
            if isinstance(node, ast.ClassDef) and node.name == "Arm"
        )
        self.assertIn(disconnect_calls[0], list(ast.walk(arm_node)))


if __name__ == "__main__":
    unittest.main(verbosity=2)
