# Pallas 统一机械臂动作服务接口文档

版本日期：2026-08-14  
对应脚本：`dual_arm_motion_actions.py`  
脚本 SHA256：`7DB7EE3718FBE8149B03FB5D666B35476BDC2741C76DA49693D347275693E918`

## 1. 服务能力

同一份 Python 脚本支持两种运行模式：

| 模式 | 环境变量 | 能力 |
| --- | --- | --- |
| 单臂 | `PALLAS_ARM_MODE=single` | 执行右臂通用动作；收到双臂专属动作返回 `single_not_support` |
| 双臂 | `PALLAS_ARM_MODE=dual` | 执行右臂通用动作，以及 `fist`、`stretch`、`stretch_ready` 双臂动作 |

控制器地址由脚本固定：

| 对象 | IP |
| --- | --- |
| 右臂 | `192.168.3.100` |
| 左臂 | `10.251.251.100` |

## 2. ROS 2 接口

### 2.1 动作指令

| 项目 | 值 |
| --- | --- |
| Topic | `/dual_arm_xcdl_action` |
| Message Type | `std_msgs/msg/String` |
| QoS | 默认队列深度 10，Volatile |

纯文本示例：

```bash
ros2 topic pub --once /dual_arm_xcdl_action std_msgs/msg/String "{data: wave}"
```

JSON 示例：

```bash
ros2 topic pub --once /dual_arm_xcdl_action std_msgs/msg/String \
  '{data: "{\"command\":\"wave\",\"target\":\"right\"}"}'
```

JSON 字段：

| 字段 | 必填 | 说明 |
| --- | --- | --- |
| `command` | 是 | 动作名或别名 |
| `target` | 否 | 能力筛选；默认 `auto` |

`target` 可用值：

| 值 | 接收节点 |
| --- | --- |
| `auto`、`all`、`right` | 单臂和双臂节点均可接收 |
| `single`、`single_arm` | 仅单臂模式节点接收 |
| `dual`、`dual_arm` | 仅双臂模式节点接收 |

注意：`target` 只筛选能力类型，不能指定某一台具体机器。如果多台机器人处在同一 `ROS_DOMAIN_ID`，纯文本或相同 `target` 的指令可能被多台机器同时接收。需要单机隔离时，应为机器设置不同的 `ROS_DOMAIN_ID`。

### 2.2 状态

| 项目 | 值 |
| --- | --- |
| Topic | `/dual_arm_xcdl_action_status` |
| Message Type | `std_msgs/msg/String` |
| QoS | 深度 1，Transient Local |

读取当前状态：

```bash
ros2 topic echo /dual_arm_xcdl_action_status --once \
  --qos-durability transient_local
```

节点通常每秒重发当前状态。`handle_busy` 除外：它只在确认外部客户端占用时发布，避免客户端产生“状态触发指令、指令再次触发状态”的循环。

### 2.3 急停状态输入

| 项目 | 值 |
| --- | --- |
| Topic | `/e_stop` |
| Message Type | `std_msgs/msg/Int32` |
| QoS | 深度 1，Transient Local |

| `data` | 含义 |
| --- | --- |
| `0` | 急停已松开 |
| `1` | 急停已按下 |

`/e_stop` 是当前急停状态的权威来源。控制器 `check_error()` 中残留的历史 `-5029` 在 `/e_stop=0` 时只记录日志，不再误报当前急停。

## 3. 动作指令表

### 3.1 双臂专属动作

| 标准指令 | 别名 | 说明 |
| --- | --- | --- |
| `fist` | `抱拳` | 双臂抱拳 |
| `stretch` | `伸懒腰` | 双臂伸懒腰完整动作 |
| `stretch_ready` | `伸懒腰准备` | 仅执行伸懒腰准备段 |

单臂模式空闲时收到上述已知动作，返回 `single_not_support`，不连接控制器、不执行运动。单臂正忙时优先返回 `busy`。

### 3.2 右臂通用动作

以下动作在单臂和双臂模式均可使用；双臂模式下只控制右臂。

| 标准指令 | 别名 |
| --- | --- |
| `like` | `点赞` |
| `handshake` | `握手` |
| `forward_wave` | `forward+wave` |
| `dance` | `跳舞` |
| `sway` | `左右摇摆` |
| `heart` | `比心` |
| `forward` | `前进推行` |
| `turn_grip` | `P7`、`P7动作` |
| `doubt` | `疑问` |
| `raise_head` | `举手过头` |
| `shakehand` | `连续握手` |
| `slight_raise` | `微抬` |
| `diagonal_point` | `斜前方指` |
| `chin_rest` | `托腮` |
| `handover` | `前伸递物` |
| `wave` | `挥手` |
| `bnzf` | 无 | 完全复用 `wave` 的点位和实现 |

`dance`、`forward_wave`、`forward` 等动作可能同时使用底盘 Topic/Service；部署环境需要运行对应底盘节点。

### 3.3 系统与优先级指令

| 功能 | 指令/别名 | 行为 |
| --- | --- | --- |
| 回零 | `gozero`、`go zero`、`zero`、`回零`、`复位`、`返回`、`reset` | 可请求抢占普通动作；会产生机械臂运动 |
| 停止 | `stop`、`cancel`、`停止`、`急停`、`emergency_stop`、`emergency stop` | 请求动作线程安全停止；软件停止不等于物理急停 |
| 恢复强电 | `recover`、`power_recover`、`恢复`、`恢复上电` | 仅在明确收到 `/e_stop=0` 后重新上电，不回零、不运动、不操作灵巧手 |

## 4. Status 定义

| Status | 含义 | 客户端建议 |
| --- | --- | --- |
| `ready` | 服务空闲，可接收新指令 | 可以发送下一条指令 |
| `busy` | 动作会话正在连接、初始化、执行或收尾 | 等待状态变化，不重复发送普通动作 |
| `handle_busy` | 控制器连接返回 `-20035`，被手柄或其他外部 SDK 客户端占用 | 不立即循环重发；等待服务确认释放后发布 `ready` |
| `single_not_support` | 单臂节点收到双臂专属动作 | 不重试该动作 |
| `unknown_command` | 指令名称不在动作表中 | 检查拼写与版本 |
| `physical_alarm` | `/e_stop=1`，或存在当前有效的物理报警 | 排除物理问题；急停松开后发送 `recover` |
| `recover_required` | 急停已松开，等待人工发送 `recover`；或尚未明确收到 `/e_stop=0` | 确认急停松开，再发送 `recover` |
| `power_not_ready` | 控制器强电未就绪 | 确认急停状态并发送 `recover` |
| `limit_recovered` | `-5031/-5032` 已通过验证后的低速 Jog 脱离限位；原动作没有自动续做 | 检查机械臂，再重新发送下一动作 |
| `limit_recovery_failed` | 无法安全确认限位轴/方向，或自动脱限失败 | 人工检查，不要反复发送动作 |
| `invalid_target` | 控制器拒绝目标点位，例如 `-5306` | 检查动作点位、标定和控制器限制 |
| `fatal_network` | 控制器网络/端口致命错误，例如 `-20038/-20039` | 检查网络；systemd 会重启服务进程 |
| `unsafe_stop` | 无法确认运动已经安全停止 | 禁止继续发动作，检查设备和日志 |
| `failed` | 未归类的一般失败 | 查看 journal 日志中的错误码 |

## 5. handle_busy 链路

1. 动作服务尝试连接控制器。
2. 控制器返回 `-20035`。
3. 服务发布一次 `handle_busy`，不清警、不上电、不运动。
4. 服务端每 5 秒执行一次纯连接探测。
5. 探测仍返回 `-20035`：保持 `handle_busy`。
6. 探测连接成功：立即断开探测连接，然后发布 `ready`。

探测不执行 `add_robot`、上电、清警、Profile 或运动。释放监测期间不启动动作会话，避免 SDK 并发连接。

## 6. 急停与 recover 链路

1. `/e_stop=1`：发布 `physical_alarm`，活动动作请求安全停止。
2. `/e_stop` 从 `1` 变为 `0`：发布 `recover_required`。
3. 人工确认现场安全后发送 `recover`。
4. 服务连接控制器，但暂不上电。
5. `check_error()` 与 `clear_alarm(1,0,1)` 仅用于维护诊断输出。
6. 即使 `clear_alarm()` 返回 `-5047`、`-5059`，仍继续恢复强电。
7. `set_power_enable(True)` 成功后认定 recover 成功。
8. SDK 断开时保留强电，并发布 `ready`。

recover 不会执行回零、关节运动或灵巧手动作。`check_error()` 中历史 `-5029` 可以继续存在；当 `/e_stop=0` 时，它不再锁定动作。

## 7. 限位恢复概要

- `-5031`：正向越程，只允许向负方向脱限。
- `-5032`：负向越程，只允许向正方向脱限。
- 自动恢复必须同时满足控制器报警与实测关节位置证明。
- 多轴不明确、方向矛盾、无唯一候选等情况会 fail-closed。
- 恢复使用低速、短脉冲 Jog，并逐次读取编码器位置。
- 脱限完成后不自动续做原动作，也不自动回零。

静态目标位于软件范围内不代表轨迹、标定误差或过冲绝对不会触发控制器限制。

## 8. 客户端时序建议

- 仅在 `ready` 时发送普通动作。
- 收到 `busy` 后等待，不重复发布相同动作。
- 收到 `handle_busy` 后等待服务端发布 `ready`，不要由每条 `handle_busy` 立即触发无限重试。
- 收到 `physical_alarm` 时停止自动动作流程。
- 收到 `recover_required` 时必须由人工确认急停已松开，再发送一次 `recover`。
- 收到 `limit_recovered` 后检查设备，再人工决定是否重发动作。

## 9. 日志位置

```bash
sudo journalctl -u pallas_dual_arm_motion.service -n 100 --no-pager
```

实时查看：

```bash
sudo journalctl -u pallas_dual_arm_motion.service -f
```

按 `Ctrl+C` 退出实时日志。
