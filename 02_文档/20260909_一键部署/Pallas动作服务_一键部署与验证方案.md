# Pallas 动作服务一键部署与验证方案

本文用于当前统一单臂／双臂动作服务的首次安装和后续更新。部署由 `deploy.sh` 自动完成，验证分为“安装启动验证”和“实机功能验证”。

当前 Python 基线 SHA-256：

```text
a0a8d0f0b8e4ae07fa15b160428bf15d98ca1b9e8f6e6bd57a2f0fadbfa97725
```

后续更新 Python 后，应使用该次发布的新哈希。

## 1. 部署包

部署只需要两个文件：

```text
deploy.sh
dual_arm_motion_actions.py
```

目标机器应已安装 Python、PallasSDK、ROS 2 Humble、`aid_robot_msgs` 和 Haier_robot_ws 工作空间，并具备 systemd、sudo 和 `aidlux` 用户。部署脚本会检查基础依赖，不负责安装这些环境。

标准依赖路径：

```text
/opt/ros/humble/setup.bash
/home/aidlux/Haier_robot_ws/install/setup.bash
/home/aidlux/Haier_robot_ws/install/share/robot_bringup/param/cyclonedds.xml
/usr/local/lib/PallasSDK
```

## 2. 上传位置

在机器人终端创建上传目录：

```bash
mkdir -p /home/aidlux/action_deploy
```

通过管理后台或文件传输工具将两个文件放到：

```text
/home/aidlux/action_deploy/deploy.sh
/home/aidlux/action_deploy/dual_arm_motion_actions.py
```

检查实际路径：

```bash
ls -l /home/aidlux/action_deploy/deploy.sh
ls -l /home/aidlux/action_deploy/dual_arm_motion_actions.py
sha256sum /home/aidlux/action_deploy/dual_arm_motion_actions.py
```

上传目录不是正式运行目录。部署成功后服务固定运行 `/home/aidlux/dual_arm_motion_actions.py`。

## 3. 一键部署

先确认机械臂、灵巧手和底盘静止，并暂停上层动作指令发送。

单臂机器执行：

```bash
bash /home/aidlux/action_deploy/deploy.sh single
```

双臂机器执行：

```bash
bash /home/aidlux/action_deploy/deploy.sh dual
```

只执行与实际机型对应的一条命令。输入 sudo 密码时终端不会显示字符。

命令使用绝对路径，因此当前终端位于 `/home/aidlux`、`~/.sflare_os_service` 或其他目录都不影响部署，也不需要提前执行 `chmod +x`。

如果 Python 不与 `deploy.sh` 同目录，可显式传入候选文件绝对路径：

```bash
bash /home/aidlux/action_deploy/deploy.sh single \
  /home/aidlux/dual_arm_motion_actions.py.new
```

## 4. 脚本执行内容

脚本自动执行：

1. 校验 `single`／`dual` 参数、基础命令和固定依赖路径。
2. 在不连接机械臂的情况下检查 Python 语法及运行依赖导入。
3. 打印候选 Python 的真实路径、机型和 SHA-256。
4. 备份现有 Python、启动脚本和 systemd Unit。
5. 停止现有动作服务并检查公共 SDK 文件锁。
6. 安装 Python，重新生成启动脚本和 systemd Unit。
7. 执行 `daemon-reload`、启用开机自启并启动服务。
8. 等待本次 systemd invocation 的节点 ready 日志，并确认没有立即重启。

固定安装位置：

| 文件 | 路径 |
| --- | --- |
| Python | `/home/aidlux/dual_arm_motion_actions.py` |
| 启动脚本 | `/home/aidlux/start_dual_arm_motion.sh` |
| systemd Unit | `/etc/systemd/system/pallas_dual_arm_motion.service` |

实际运行链路：

```text
/etc/systemd/system/pallas_dual_arm_motion.service
  -> /home/aidlux/start_dual_arm_motion.sh
    -> /home/aidlux/dual_arm_motion_actions.py
```

生成的配置使用 `ROS_DOMAIN_ID=15` 和标准 Haier_robot_ws 路径。Unit 不拉起 `ros_launch.service`。

## 5. 脚本成功提示

脚本显示以下内容时，其自动启动检查已通过：

```text
部署成功：节点启动日志已确认，开机自启已启用。
```

脚本随后打印正式 Python 哈希、服务路径、运行状态和备份目录。部署脚本不会发送动作。

如果脚本返回非零退出码，则部署未通过。启动检查失败时脚本会停止动作服务并保留备份，不自动回滚。

## 6. 安装启动验证

脚本执行完后，在机器人终端依次检查以下三组内容。

### 6.1 文件、机型和加载路径

```bash
python3 -m py_compile /home/aidlux/dual_arm_motion_actions.py
sha256sum /home/aidlux/dual_arm_motion_actions.py
grep '^export PALLAS_ARM_MODE=' /home/aidlux/start_dual_arm_motion.sh

systemctl show pallas_dual_arm_motion.service \
  -p FragmentPath -p ExecStart -p WorkingDirectory --no-pager
```

通过条件：

- 正式 Python 哈希与本次发布哈希一致。
- 单臂为 `PALLAS_ARM_MODE=single`，双臂为 `PALLAS_ARM_MODE=dual`。
- `FragmentPath=/etc/systemd/system/pallas_dual_arm_motion.service`。
- `ExecStart` 指向 `/home/aidlux/start_dual_arm_motion.sh`。

不要只检查 `/home/aidlux/dual_arm_motion_actions.py.new`；service 不运行 `.new` 文件。

### 6.2 服务和最新日志

```bash
systemctl is-enabled pallas_dual_arm_motion.service
systemctl show pallas_dual_arm_motion.service \
  -p ActiveState -p SubState -p MainPID \
  -p NRestarts -p ExecMainStatus -p Result --no-pager

sudo journalctl -u pallas_dual_arm_motion.service \
  --since "10 minutes ago" --no-pager
```

通过条件：

- `is-enabled` 返回 `enabled`。
- `ActiveState=active`、`SubState=running`、`MainPID` 非零。
- 最新启动日志出现 `Unified arm node ready: mode=single` 或 `mode=dual`。
- 同一行显示 `topic=/dual_arm_xcdl_action`。
- 没有 Traceback、ImportError、NameError 或启动后持续重启。
- 间隔数秒再次读取时 `NRestarts` 没有增长。

启动脚本包含 25 秒等待。等待期间 systemd 也可能显示 active，因此必须同时检查节点 ready 日志。

### 6.3 ROS 节点和状态

```bash
source /opt/ros/humble/setup.bash
source /home/aidlux/Haier_robot_ws/install/setup.bash
export ROS_DOMAIN_ID=15
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///home/aidlux/Haier_robot_ws/install/share/robot_bringup/param/cyclonedds.xml

ros2 node info /unified_right_dual_arm_actions
ros2 topic echo /dual_arm_xcdl_action_status \
  --once --qos-durability transient_local
```

正常空闲时预期：

```text
data: ready
---
```

`ready` 表示动作服务空闲。服务启动时不会主动连接机械臂或上使能。

完成 6.1～6.3，说明候选文件已安装到正确路径、systemd 服务稳定运行、ROS 节点和 Topic 可见。

## 7. 核心功能验证

在一个终端持续观察状态：

```bash
ros2 topic echo /dual_arm_xcdl_action_status \
  --qos-durability transient_local
```

使用另一个终端执行以下核心测试：

| 测试 | 操作 | 通过条件 |
| --- | --- | --- |
| 正常生命周期 | 连续发送两次 `wave` | 两次均完整执行；动作后 `ready`；无永久 busy；服务不重启 |
| 急停恢复 | 按下急停、松开、发送 `recover`、再发送 `wave` | 依次出现 `physical_alarm`、`recover_required`、`ready`；recover 不调用 SDK；wave 成功 |
| 手柄占用 | 手柄控制时发送动作，再断开手柄 | 占用时 `handle_busy`；约每 5 秒探测；释放后 `ready`；下一条动作成功 |
| dance | 标记底盘初始方向后发送 `dance` | 手臂阶段完整；底盘不无限旋转并回到起始方向附近；最终 `ready` |

发布 wave：

```bash
ros2 topic pub --once /dual_arm_xcdl_action \
  std_msgs/msg/String "{data: wave}"
```

发布 recover：

```bash
ros2 topic pub --once /dual_arm_xcdl_action \
  std_msgs/msg/String "{data: recover}"
```

发布 dance：

```bash
ros2 topic pub --once /dual_arm_xcdl_action \
  std_msgs/msg/String "{data: dance}"
```

正常动作收尾应先去使能再断连。`recover` 只清除服务内部急停锁定，不连接控制器、不清警、不上电，因此也没有控制器会话需要关闭。需要验证普通动作结束后的实际强电状态时，在服务回到 `ready` 且没有其他客户端占用后，使用独立的只读 `get_state()` 脚本确认 `state[0] == 0`。

## 8. 最终验收

记录测试起始时间后采集完整日志：

```bash
verify_started_at=$(date '+%Y-%m-%d %H:%M:%S')
```

测试完成后执行：

```bash
sha256sum /home/aidlux/dual_arm_motion_actions.py
systemctl show pallas_dual_arm_motion.service \
  -p MainPID -p NRestarts -p ExecMainStatus -p Result --no-pager
sudo journalctl -u pallas_dual_arm_motion.service \
  --since "$verify_started_at" --no-pager
```

以下任一情况判定部署或验证失败：

- 正式文件哈希、机型或加载路径不符。
- 找不到 ROS 节点或状态 Topic。
- 出现 Traceback，或 `NRestarts` 持续增长。
- 动作后永久 busy／handle_busy。
- 正常动作后没有完成去使能、断连。
- recover 后无法执行下一条动作。
- dance 提前错误结束、底盘持续旋转或未停止。

验收记录：

```text
机器类型：single / dual
Python SHA-256：
PALLAS_ARM_MODE：
服务 enabled / active：
节点 ready：通过 / 失败
两次 wave：通过 / 失败
急停 -> recover -> wave：通过 / 失败
handle_busy -> ready -> wave：通过 / 失败
dance：通过 / 失败
测试前后 NRestarts：
日志保存位置：
结论：允许发布 / 禁止发布
```

## 9. 失败与恢复

常用日志命令：

```bash
sudo journalctl -u pallas_dual_arm_motion.service -n 100 --no-pager
```

每次部署的备份目录由脚本打印，格式类似：

```text
/home/aidlux/action_service_backup_XXXXXX
```

恢复前先确认所选备份包含 Python、启动脚本和 service。恢复操作应在机械臂和底盘静止时进行；恢复 Unit 后执行 `sudo systemctl daemon-reload`，重启服务并重新执行第 6～8 节。

一键部署脚本目前已通过 Bash 语法检查，完整首次部署和升级流程仍需在代表性实机上完成一次验收。
