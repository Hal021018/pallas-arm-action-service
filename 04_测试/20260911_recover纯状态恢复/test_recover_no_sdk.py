"""Verify that recover only clears service-side E-stop latches.

This test parses the real current source.  It does not import ROS/PallasSDK,
open a controller connection, or move hardware.
"""

import ast
import unittest
from pathlib import Path


SOURCE = (
    Path(__file__).resolve().parents[2]
    / "01_源码"
    / "当前版本"
    / "dual_arm_motion_actions.py"
)
TREE = ast.parse(SOURCE.read_text(encoding="utf-8-sig"))


def class_node(name: str) -> ast.ClassDef:
    return next(
        node for node in TREE.body
        if isinstance(node, ast.ClassDef) and node.name == name
    )


def method_node(owner: ast.ClassDef, name: str) -> ast.FunctionDef:
    return next(
        node for node in owner.body
        if isinstance(node, ast.FunctionDef) and node.name == name
    )


def called_attributes(node: ast.AST) -> set[str]:
    return {
        call.func.attr
        for call in ast.walk(node)
        if isinstance(call, ast.Call) and isinstance(call.func, ast.Attribute)
    }


class RecoverTests(unittest.TestCase):
    def test_old_sdk_recover_helpers_are_absent(self) -> None:
        methods = {
            node.name
            for node in class_node("DualArmActions").body
            if isinstance(node, ast.FunctionDef)
        }
        self.assertNotIn("recover", methods)
        self.assertNotIn("connect_for_recover", methods)

    def test_run_recover_branch_only_clears_service_latches(self) -> None:
        run = method_node(class_node("DualArmActionNode"), "_run")
        recover_branch = next(
            node
            for node in ast.walk(run)
            if isinstance(node, ast.If)
            and isinstance(node.test, ast.Compare)
            and isinstance(node.test.left, ast.Name)
            and node.test.left.id == "action"
            and any(
                isinstance(value, ast.Constant) and value.value == "recover"
                for value in node.test.comparators
            )
        )
        calls = called_attributes(ast.Module(body=recover_branch.body, type_ignores=[]))
        self.assertIn("_clear_physical_alarm_latch", calls)
        self.assertIn("_clear_e_stop_recover_requirement", calls)
        self.assertTrue(
            calls.isdisjoint(
                {
                    "connect",
                    "connect_right",
                    "connect_for_recover",
                    "set_power_enable",
                    "check_error",
                    "clear_alarm",
                    "disconnect",
                    "move_j",
                    "move_along",
                }
            ),
            calls,
        )

    def test_recover_still_requires_explicit_estop_release(self) -> None:
        command_handler = method_node(class_node("DualArmActionNode"), "_on_command")
        source = ast.get_source_segment(
            SOURCE.read_text(encoding="utf-8-sig"), command_handler
        )
        self.assertIn('if action == "recover"', source)
        self.assertIn("e_stop_pressed is not False", source)


if __name__ == "__main__":
    unittest.main(verbosity=2)
