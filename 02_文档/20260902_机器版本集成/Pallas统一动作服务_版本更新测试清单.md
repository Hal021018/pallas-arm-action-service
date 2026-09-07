# Pallas 统一动作服务：版本更新测试清单

文档日期：2026-09-03  
唯一初始基线：`C:\Users\blond\Desktop\action service\99_历史版本\20260902_disconnect前强制去使能_已修改\dual_arm_motion_actions.py`  
基线 SHA256：`587C524F286CE1D146B0A5D603590C394F1DF78BB9F464E714CE998DAC8AF3F5`  
适用服务：`pallas_dual_arm_motion.service`  
适用程序：`dual_arm_motion_actions.py`

## 1. 测试原则

每次源码更新都必须测试，不能因为只修改一个点位就省略静态检查、服务启动检查和基础接口检查。

测试分为四级：

| 级别 | 何时执行 | 内容 |
| --- | --- | --- |
| T0 | 每次提交 | 静态、语法、接口常量、差异审阅 |
| T1 | 每次部署包 | 安装、启动、自启、进程、Topic、状态、服务解耦 |
| T2 | 每次候选版本 | 单臂/双臂功能、动作、连接生命周期 |
| T3 | 相关逻辑或 SDK 变化时 | 急停、recover、手柄占用、限位恢复、异常断连等安全测试 |

正式发布至少通过 T0、T1、T2。修改连接、错误处理、急停、限位、SDK 或 systemd 时必须通过 T3。

首次项目化版本必须与上述指定文件的 SHA256 完全一致。未来更新的 SHA256 应当改变，并且必须保存相对该基线或上一已验收版本的完整差异；不能用另一个同名 Python 文件代替比较基准。

实机测试前清空机械臂工作区，安排一人观察设备、一人操作指令，并确保能立即按下物理急停。多台设备使用相同 ROS Domain 时必须先隔离，防止一条指令触发多台机器人。

## 2. 测试记录头

```text
版本号：
Git commit：
Python SHA256：
变更文件：
变更类型：点位 / 动作逻辑 / 接口 / 状态机 / SDK连接 / 恢复 / systemd
单臂测试机：
双臂测试机：
PallasSDK / PythonSDK：
ROS_DOMAIN_ID：
测试人：
测试时间：
```

## 3. T0：每次提交必测

### 3.1 语法和文件

- [ ] 首次项目化源码来自指定历史目录，SHA256 为 `587C524F...8AF3F5`。
- [ ] 后续版本已记录“上一已验收版本 → 本版本”的完整差异。
- [ ] `python3 -m py_compile dual_arm_motion_actions.py` 成功。
- [ ] 文件编码为 UTF-8，首行解释器正确。
- [ ] 未提交 `__pycache__`、`.pyc`、`.new`、临时日志或 `.bak_*`。
- [ ] 生成并记录 SHA256。
- [ ] 更新 CHANGELOG，说明动作点位和状态语义是否变化。

### 3.2 差异审阅

- [ ] 只包含本次需求相关修改。
- [ ] 未意外修改右臂 IP `192.168.3.100`。
- [ ] 未意外修改左臂 IP `10.251.251.100`。
- [ ] 指令 Topic 仍为 `/dual_arm_xcdl_action`。
- [ ] 状态 Topic 仍为 `/dual_arm_xcdl_action_status`。
- [ ] 急停 Topic 仍为 `/e_stop`。
- [ ] 单臂双臂仍由 `PALLAS_ARM_MODE=single|dual` 显式选择。
- [ ] `dance` 没有重新引入底盘调用。
- [ ] 每个成功建立的 SDK 连接在退出时先去使能、后 disconnect。
- [ ] `-20035` 拒绝连接时没有错误地去使能外部连接。

### 3.3 点位静态审阅

- [ ] 变更前后逐关节列出差值。
- [ ] 点位维数仍与 PallasSDK `LocationJ` 要求一致。
- [ ] 每个 J1～J7 都在该机型配置限位内，并保留工程余量。
- [ ] 没有把单台机器的临时标定值直接作为所有机器的通用点位。
- [ ] 连续点位之间没有不合理跃变。
- [ ] 双臂动作检查左右臂空间干涉和灵巧手时序。

静态范围内不等于实机百分之百安全；控制器插补、标定误差、惯性和机械过冲仍需实机验证。

## 4. T1：安装与服务验收

### 4.1 文件与配置

- [ ] Python 位于 `/home/aidlux/dual_arm_motion_actions.py`。
- [ ] 启动脚本位于 `/home/aidlux/start_dual_arm_motion.sh` 且权限为 `0755`。
- [ ] 环境配置位于 `/etc/default/pallas-arm-motion`。
- [ ] service 位于 `/etc/systemd/system/pallas_dual_arm_motion.service`。
- [ ] `PALLAS_ARM_MODE` 与物理机型一致。
- [ ] Python 文件 SHA256 与发布清单一致。

### 4.2 服务状态

执行：

```bash
systemctl is-enabled pallas_dual_arm_motion.service
systemctl is-active pallas_dual_arm_motion.service
systemctl show pallas_dual_arm_motion.service \
    -p MainPID -p NRestarts -p ExecMainStatus
```

验收：

- [ ] `enabled`。
- [ ] `active`。
- [ ] `MainPID` 非 0。
- [ ] `NRestarts=0`。
- [ ] 等待 60 秒后 `NRestarts` 仍未增加。
- [ ] 只有一个正式 Python 动作进程。

进程检查：

```bash
ps -ef | grep '[d]ual_arm_motion_actions.py'
```

正常可看到 `flock` 父进程和一个 Python 子进程，不应出现两个 Python 动作节点。

### 4.3 日志和接口

- [ ] 日志没有 Traceback、NameError、ImportError、段错误或循环重启。
- [ ] 日志显示正确的 `mode=single` 或 `mode=dual`。
- [ ] 日志显示 `topic=/dual_arm_xcdl_action`。
- [ ] 节点列表存在且名称唯一。
- [ ] 指令、状态和 `/e_stop` Topic 存在。
- [ ] 状态 Topic 使用 Transient Local，首次读取能获得 `ready`。

```bash
sudo journalctl -u pallas_dual_arm_motion.service -n 100 --no-pager
ros2 node list | grep unified_right_dual_arm_actions
ros2 topic echo /dual_arm_xcdl_action_status --once --qos-durability transient_local
```

### 4.4 开机自启

- [ ] 在允许重启整机的测试环境执行一次重启。
- [ ] 开机约 35～45 秒后服务为 `active`。
- [ ] 开机日志没有先失败再反复拉起。
- [ ] 初始状态为 `ready`。

### 4.5 与 ros_launch 解耦回归

- [ ] `systemctl cat pallas_dual_arm_motion.service` 中不存在 `ros_launch.service`。
- [ ] 启动动作服务不会主动启动 `ros_launch.service`。
- [ ] 停止动作服务不会停止 `ros_launch.service`。
- [ ] 停止 `ros_launch.service` 时，动作服务不会把它重新拉起。

## 5. T2：接口状态测试

### 5.1 未知指令

发送一个版本中不存在的指令：

```bash
ros2 topic pub --once /dual_arm_xcdl_action std_msgs/msg/String "{data: __unknown_test__}"
```

- [ ] Status 返回 `unknown_command`。
- [ ] 不连接、不使能、不运动机械臂。
- [ ] 服务不会永久停留在 `busy`。

### 5.2 单臂能力限制

只在单臂测试机执行：

- [ ] 空闲时发送 `fist`，返回 `single_not_support`。
- [ ] 空闲时发送 `stretch`，返回 `single_not_support`。
- [ ] 空闲时发送 `stretch_ready`，返回 `single_not_support`。
- [ ] 三项都不连接、不使能、不运动。
- [ ] 单臂右臂通用动作仍可执行。

### 5.3 busy

- [ ] 一个动作执行中再发送普通动作，第二条返回 `busy`。
- [ ] 第一条动作完成后最终状态能回到 `ready`。
- [ ] 被 `busy` 拒绝的指令不会在后台延迟执行。
- [ ] 一次 `busy` 不会使后续所有指令永久保持 `busy`。

### 5.4 stop 和 gozero 优先级

- [ ] 普通动作中发送 `stop`，运动安全停止，服务最终退出会话。
- [ ] 普通动作中发送 `gozero`，按设计抢占或排队，且不会丢失。
- [ ] 无法确认静止时返回安全失败状态并退出进程，由 systemd 拉起干净实例。
- [ ] stop/gozero 后没有残留 SDK 连接。

## 6. T2：连接和强电生命周期

对单臂和双臂各执行一次：

- [ ] 空闲 `ready` 时，服务没有长期占用机械臂控制连接。
- [ ] 动作开始后才建立连接和使能。
- [ ] 动作成功后先去使能，再 disconnect。
- [ ] 动作失败但已确认静止时同样先去使能，再 disconnect。
- [ ] 状态回到 `ready` 后，下一条动作能够重新连接并正常执行。
- [ ] 停止 systemd 服务后没有遗留 Python 进程或控制器连接。
- [ ] 正常流程没有 `-5013`、重复 disconnect 或 SDK 句柄异常。

`recover` 的验收标准不是让强电永久保持开启，而是完成恢复验证并发布成功；会话收尾仍会去使能和断连。

## 7. T2：动作回归

### 7.1 通用右臂动作

在单臂代表机和双臂代表机上分别验证：

- [ ] `wave`
- [ ] `bnzf`，动作必须与 `wave` 一致
- [ ] `like`
- [ ] `handshake`
- [ ] `dance`
- [ ] 其余本次有改动或受公共逻辑影响的右臂动作

每项检查：

- [ ] 启动方向、点位顺序、速度和灵巧手时序正确。
- [ ] 完成状态正确，没有提前 `error`。
- [ ] 需要回零的动作最终回到预期位置。
- [ ] 没有碰撞、抖动、越限或异常停滞。
- [ ] 完成后去使能并断连。

### 7.2 dance 专项

`dance` 历史上出现过末段提前回零、底盘误判和概率性错误，发布候选版本应专项测试：

- [ ] 只控制右臂和灵巧手。
- [ ] 不发布底盘运动命令。
- [ ] P1～P8、中间摆动、ending pose 和最终回零顺序完整。
- [ ] 最后一次抬手保持时间符合设计，不会短暂抬手后立即报错回零。
- [ ] 七轴 J6/J7 按点位变化；硬件故障机器不得作为代码验收结论。
- [ ] 连续执行 10 次，无概率性 `error`、卡死或无法结束。
- [ ] 每次结束后进程仍为原服务实例，`NRestarts` 不增长。

### 7.3 双臂动作

只在双臂代表机执行：

- [ ] `fist`：上升、灵巧手、靠近、保持及收尾顺序正确。
- [ ] `stretch_ready`：准备位和双手握紧正确。
- [ ] `stretch`：准备段、第二段、保持、回收和回零正确。
- [ ] 左右臂启动时间差肉眼不可察觉。
- [ ] 左右臂均到达目标，没有一侧静止或只执行一次。
- [ ] 双臂空间无干涉。
- [ ] 每个变更动作连续执行 5 次。

## 8. T3：手柄占用与 handle_busy

当手柄或其他 SDK 客户端持有控制器时：

1. 手柄保持连接并控制机械臂。
2. 向动作服务发布普通动作。
3. 服务连接收到 `-20035`。

验收：

- [ ] Status 发布一次 `handle_busy`。
- [ ] 服务不执行动作，不操作外部连接的强电，不 disconnect 外部连接。
- [ ] `handle_busy` 不被每秒重复发布并触发客户端反馈循环。
- [ ] 服务每 5 秒进行一次纯连接释放探测。
- [ ] 手柄仍连接时保持 `handle_busy`。
- [ ] 手柄断开后，最迟约一个探测周期发布 `ready`。
- [ ] `ready` 后重新发送动作可成功执行。
- [ ] 连续执行 3 轮连接/释放均通过。

非 `-20035` 错误不得一律伪装成 `handle_busy`。

## 9. T3：急停和 recover

在现场安全措施齐备时执行：

1. 服务空闲时按下急停。
2. 验证 `/e_stop=1` 和 Status。
3. 松开急停，验证 `/e_stop=0`。
4. 人工发送一次 `recover`。
5. 再发送代表动作 `wave`。

验收：

- [ ] 急停按下发布 `physical_alarm`。
- [ ] 活动动作收到停止请求，不继续执行后续点位。
- [ ] 松开急停后发布 `recover_required`。
- [ ] 急停仍为 1 或尚未明确收到 0 时，`recover` 被拒绝。
- [ ] `/e_stop=0` 后，历史 `-5029` 不再误判为当前急停。
- [ ] `recover` 中 `clear_alarm` 仅用于诊断，不阻断重新上电。
- [ ] `set_power_enable(True)` 成功后恢复成立。
- [ ] `recover` 本身不回零、不运动、不操作灵巧手。
- [ ] recover 会话结束时去使能并断连。
- [ ] 后续 `wave` 能重新连接、使能并完整执行。
- [ ] 完整链路连续执行 3 次。

## 10. T3：-5031/-5032 自适应脱限

这属于高风险专项测试，不要求每次点位微调都通过人工掰出限位来复测。只有修改限位恢复代码、升级 PallasSDK、改变标定/限位配置或正式安全认证时才执行实机越限测试。

优先完成软件级测试：

- [ ] `-5031` 只生成朝负方向的恢复请求。
- [ ] `-5032` 只生成朝正方向的恢复请求。
- [ ] 无报警、无实测越界/近限位证据时 fail-closed。
- [ ] 多轴或方向信息无法唯一确认时 fail-closed。
- [ ] 错误方向位移、长期无进展、超时或脉冲上限都会停止。
- [ ] 编码器读回达到限位内 3° 安全区才算完成。
- [ ] 实测累计位移达到“计划脱限距离 + 1°”硬限制时停止。
- [ ] `-5047/-5059` 仅作为编码器清警诊断，不阻止安全方向 Jog。

受控实机测试要求：

- [ ] 使用专用测试机，单次只制造一个轴、一个方向的小幅越界。
- [ ] 先记录该机实时关节限位和当前位置。
- [ ] 人员远离运动区域，急停可立即操作。
- [ ] 发送普通动作后收到 `-5031` 或 `-5032`，服务终止原动作并启动恢复。
- [ ] 关节只能朝限位内方向移动。
- [ ] 成功时 Status 为 `limit_recovered`。
- [ ] 原动作不会自动续做，必须人工检查后重新发送。
- [ ] 失败时 Status 为 `limit_recovery_failed`，不得反复自动顶限位。
- [ ] 无论成功或失败，停止和断连顺序正确。

禁止在量产机器上随意人工制造大幅越界作为日常冒烟测试。

## 11. T3：网络和异常收尾

- [ ] 控制器不可达时状态和日志能准确反映错误。
- [ ] `-20038/-20039` 进入 `fatal_network` 或安全退出，不永久 busy。
- [ ] 普通未分类错误返回 `failed`，并记录原始错误码。
- [ ] 所有 `error` 路径在能确认静止时执行去使能和 disconnect。
- [ ] 不能确认静止或 SDK 句柄不安全时进程退出，由 systemd 重启。
- [ ] 重启后状态能够恢复为 `ready`，没有残留锁和重复进程。

## 12. 按变更类型追加测试

| 变更类型 | 除基础测试外必须追加 |
| --- | --- |
| 仅动作点位 | 受影响动作 5 次、相邻动作段、回零、左右干涉、限位余量 |
| 灵巧手时序 | 受影响动作 5 次、夹持碰撞、动作失败后的释放策略 |
| 公共 move/wait/Profile | 所有代表动作、停滞判断、stop、gozero、成功/失败断连 |
| 指令映射或 Topic | 所有客户端联调、未知指令、单臂不支持、QoS/初始状态 |
| 单/双臂判断 | 单臂一台、双臂一台完整执行能力矩阵 |
| `-20035` 处理 | handle_busy 完整链路 3 次 |
| recover/急停 | 急停—松开—recover—wave 完整链路 3 次 |
| 限位恢复 | 软件测试全量 + 受控实机双方向测试 |
| disconnect/去使能 | 成功、失败、recover、handle probe 四条退出路径 |
| dance | 7 轴代表机连续 10 次，确认无底盘命令 |
| systemd/启动脚本 | 冷启动、自启、故障重启、ros_launch 解耦、旧服务冲突 |
| PallasSDK 升级 | 单双臂全量 T2 + 全量 T3 |

## 13. 发布日志检查

每个测试阶段保存以下信息：

```bash
sha256sum /home/aidlux/dual_arm_motion_actions.py
systemctl show pallas_dual_arm_motion.service -p MainPID -p NRestarts -p ExecMainStatus
sudo journalctl -u pallas_dual_arm_motion.service --since "测试开始时间" --no-pager
```

日志验收关键词：

- 不允许存在未解释的 `Traceback`、`NameError`、`Segmentation fault`；
- 不允许出现动作完成后持续 `busy`；
- 不允许出现断连失败后继续复用旧句柄；
- 不允许出现 `dance` 底盘控制日志；
- 所有错误码必须能映射到预期 Status 或明确的失败策略。

## 14. 最终发布判定

- [ ] T0 全部通过。
- [ ] 单臂代表机 T1、T2 通过。
- [ ] 双臂代表机 T1、T2 通过。
- [ ] 本次变更触发的 T3 项全部通过。
- [ ] 连续运行期间 `NRestarts=0`，或每次重启都有明确且符合设计的安全原因。
- [ ] 日志审阅完成，无未解释错误。
- [ ] SHA256、变更记录和回滚版本已归档。
- [ ] 发布负责人和安全审核人签字确认。

任何安全项失败时，当前版本不得进入机器版本；应回滚到上一稳定哈希。
