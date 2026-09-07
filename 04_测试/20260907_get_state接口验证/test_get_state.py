#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Read and decode Pallas robot.get_state() without changing power state."""

import argparse
import sys
import time

from PallasSDK import Controller


POWER_STATES = {
    0: "已下电",
    1: "已上电",
    2: "上电中",
    3: "下电中",
}
HOME_STATES = {
    0: "未回零",
    1: "已回零",
    2: "回零中",
}
MOTION_STATES = {
    0: "运动停止",
    1: "准备运动",
    2: "运动中",
}
FREEDRIVE_STATES = {
    0: "关闭免驱",
    1: "开启免驱",
}
RECORD_STATES = {
    0: "停止记录",
    1: "开始记录",
}


def label(mapping, value):
    return mapping.get(value, "未知值({})".format(value))


def print_state(robot):
    state = list(robot.get_state())
    stamp = time.strftime("%Y-%m-%d %H:%M:%S")
    print("[{}] raw={}".format(stamp, state), flush=True)

    if len(state) < 5:
        raise RuntimeError(
            "get_state() 仅返回 {} 项，少于文档定义的 5 项".format(len(state))
        )

    print("  state[0] 上电状态     : {}".format(label(POWER_STATES, state[0])))
    print("  state[1] 回零状态     : {}".format(label(HOME_STATES, state[1])))
    print("  state[2] 运动状态     : {}".format(label(MOTION_STATES, state[2])))
    print("  state[3] 免驱状态     : {}".format(label(FREEDRIVE_STATES, state[3])))
    print("  state[4] 轨迹记录状态 : {}".format(label(RECORD_STATES, state[4])))
    if len(state) > 5:
        print("  额外字段              : {}".format(state[5:]))
    print(flush=True)


def main():
    parser = argparse.ArgumentParser(
        description="只读验证 Pallas robot.get_state() 的返回值"
    )
    parser.add_argument("ip", help="机械臂控制器 IP")
    parser.add_argument("--robot-id", type=int, default=1, help="机器人编号，默认 1")
    parser.add_argument(
        "--watch",
        action="store_true",
        help="持续读取；不指定时只读取一次",
    )
    parser.add_argument(
        "--interval",
        type=float,
        default=1.0,
        help="持续读取间隔秒数，默认 1.0",
    )
    args = parser.parse_args()

    if args.interval <= 0:
        parser.error("--interval 必须大于 0")

    controller = Controller()
    connected = False
    try:
        controller.connect(args.ip)
        connected = True
        robot = controller.add_robot(args.robot_id)
        print("已连接 {}，本脚本不会改变机械臂上下电状态。".format(args.ip))

        while True:
            print_state(robot)
            if not args.watch:
                break
            time.sleep(args.interval)
    except KeyboardInterrupt:
        print("\n停止读取。")
    except Exception as exc:
        print("读取失败：{}".format(exc), file=sys.stderr)
        return 1
    finally:
        if connected:
            try:
                controller.disconnect()
                print("测试连接已断开。")
            except Exception as exc:
                print("断开测试连接失败：{}".format(exc), file=sys.stderr)

    return 0


if __name__ == "__main__":
    sys.exit(main())
