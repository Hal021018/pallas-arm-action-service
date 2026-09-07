# AidLux Pallas 统一动作服务：小白裸机部署指南

版本日期：2026-08-14  
适用脚本：`dual_arm_motion_actions.py`  
服务名：`pallas_dual_arm_motion.service`

## 1. 这份文档能做什么

只要手里有最新版 `dual_arm_motion_actions.py`，按照本文操作，即可在 AidLux 机器人上现场生成：

- `/home/aidlux/start_dual_arm_motion.sh`
- `/etc/systemd/system/pallas_dual_arm_motion.service`
- 开机自启的统一机械臂动作服务

Python 已经是单文件版本，不需要额外上传 `unified_right_actions.py`。

这里的“裸机部署”是指目标机器人还没有本动作服务，但必须已经具备平台基础环境：

- Ubuntu/AidLux，用户 `aidlux`
- ROS 2 Humble：`/opt/ros/humble/setup.bash`
- 海尔机器人工作空间：`/home/aidlux/Haier_robot_ws/install/setup.bash`
- PallasSDK：`/usr/local/lib/PallasSDK`
- `aid_robot_msgs`、`geometry_msgs`、`std_msgs` 等 ROS 消息包
- 右臂控制器网络可访问 `192.168.3.100`
- 双臂机器还需可访问左臂 `10.251.251.100`

本文不会从零安装 ROS、机器人驱动、PallasSDK 或底盘驱动。如果这些基础环境不存在，需要先完成整机基础镜像部署。

## 2. 部署前必须决定：单臂还是双臂

| 机器类型 | 启动脚本配置 |
| --- | --- |
| 只有右臂 | `export PALLAS_ARM_MODE=single` |
| 同时有右臂和左臂 | `export PALLAS_ARM_MODE=dual` |

选错模式的后果：

- 单臂机器误设为 `dual`：服务会尝试连接不存在的左臂，动作失败。
- 双臂机器误设为 `single`：`fist/stretch/stretch_ready` 会返回 `single_not_support`。

下文默认创建单臂配置，并在双臂步骤中明确告诉你如何改成 `dual`。

## 3. 把 Python 脚本传到机器人

### 3.1 从 Windows 上传

在 Windows PowerShell 中执行，把 `<机器人管理IP>` 替换成真实地址：

```powershell
scp "C:\你的路径\dual_arm_motion_actions.py" aidlux@<机器人管理IP>:/home/aidlux/dual_arm_motion_actions.py
```

示例：

```powershell
scp "C:\Users\你的用户名\Desktop\dual_arm_motion_actions.py" aidlux@172.168.100.85:/home/aidlux/dual_arm_motion_actions.py
```

随后 SSH 登录：

```powershell
ssh aidlux@<机器人管理IP>
```

输入密码时屏幕不会显示星号，这是正常现象。输入完成后按回车。

### 3.2 脚本已经在机器人本地

如果脚本在下载目录，例如 `/home/aidlux/Downloads/dual_arm_motion_actions.py`：

```bash
cp /home/aidlux/Downloads/dual_arm_motion_actions.py \
  /home/aidlux/dual_arm_motion_actions.py
```

### 3.3 确认文件

复制整段执行：

```bash
ls -l /home/aidlux/dual_arm_motion_actions.py
python3 -m py_compile /home/aidlux/dual_arm_motion_actions.py
```

第二条命令没有任何输出，通常表示语法检查通过。如果出现 `SyntaxError`，停止部署并重新取得正确脚本。

## 4. 检查基础环境

复制整段执行：

```bash
test -f /opt/ros/humble/setup.bash \
  && echo "[OK] ROS 2 Humble" \
  || echo "[缺失] /opt/ros/humble/setup.bash"

test -f /home/aidlux/Haier_robot_ws/install/setup.bash \
  && echo "[OK] Haier_robot_ws" \
  || echo "[缺失] Haier_robot_ws/install/setup.bash"

test -f /usr/local/lib/PallasSDK/__init__.py \
  && test -f /usr/local/lib/PallasSDK/libPallasSDK.so \
  && echo "[OK] PallasSDK" \
  || echo "[缺失] /usr/local/lib/PallasSDK"

test -x /usr/bin/flock \
  && echo "[OK] flock" \
  || echo "[缺失] /usr/bin/flock"
```

四项都应看到 `[OK]`。任何一项缺失都不要继续启动服务。

再检查 Python/ROS 导入：

```bash
bash -lc '
source /opt/ros/humble/setup.bash
source /home/aidlux/Haier_robot_ws/install/setup.bash
export PYTHONPATH=/usr/local/lib:${PYTHONPATH:-}
python3 -c "import rclpy; import PallasSDK; from aid_robot_msgs.srv import StatusChange; print(PallasSDK.__file__); print(\"[OK] Python/ROS imports\")"
'
```

预期包含：

```text
/usr/local/lib/PallasSDK/__init__.py
[OK] Python/ROS imports
```

## 5. 生成启动脚本 `.sh`

复制下面整段，粘贴到机器人 SSH 终端并按回车：

```bash
cat > /home/aidlux/start_dual_arm_motion.sh <<'EOF'
#!/bin/bash
set -e

# 等待整机网络和 ROS 基础服务启动。
sleep 25

export ROS_DOMAIN_ID=15
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///home/aidlux/Haier_robot_ws/install/share/robot_bringup/param/cyclonedds.xml

# 单臂机器使用 single；双臂机器必须改为 dual。
export PALLAS_ARM_MODE=single

source /opt/ros/humble/setup.bash
source /home/aidlux/Haier_robot_ws/install/setup.bash

PYTHON_SITE_PACKAGES=$(python3 -c "import site; print(site.getsitepackages()[0])")
export PYTHONPATH=/usr/local/lib:${PYTHON_SITE_PACKAGES}:${PYTHONPATH:-}

# 同一台机器只允许一个 Pallas 动作进程持有 SDK 连接。
exec /usr/bin/flock -n /home/aidlux/.pallas_arm_sdk.lock \
  python3 /home/aidlux/dual_arm_motion_actions.py
EOF

chmod +x /home/aidlux/start_dual_arm_motion.sh
```

### 5.1 单臂机器

默认已经是：

```bash
export PALLAS_ARM_MODE=single
```

不需要修改。

### 5.2 双臂机器

双臂机器执行：

```bash
sed -i 's/^export PALLAS_ARM_MODE=single$/export PALLAS_ARM_MODE=dual/' \
  /home/aidlux/start_dual_arm_motion.sh
```

确认模式：

```bash
grep '^export PALLAS_ARM_MODE=' /home/aidlux/start_dual_arm_motion.sh
```

双臂机器必须看到：

```text
export PALLAS_ARM_MODE=dual
```

### 5.3 ROS_DOMAIN_ID 注意事项

默认使用：

```bash
export ROS_DOMAIN_ID=15
```

如果多台机器人处在同一网络、同一 Domain，并且都订阅 `/dual_arm_xcdl_action`，一条指令可能被多台机器人同时收到。需要物理隔离时，为不同机器人设置不同 `ROS_DOMAIN_ID`，并让发送端使用对应 ID。

## 6. 生成 systemd `.service`

复制下面整段执行：

```bash
sudo tee /etc/systemd/system/pallas_dual_arm_motion.service > /dev/null <<'EOF'
[Unit]
Description=Pallas Unified Single/Dual Arm Motion ROS2 Service
Wants=network-online.target
After=network-online.target
Conflicts=pallas_robot.service pallas_robot_109.service pallas_dual_arm_actions.service
Before=pallas_robot.service pallas_robot_109.service pallas_dual_arm_actions.service

[Service]
Type=simple
User=aidlux
WorkingDirectory=/home/aidlux
Environment="PYTHONUNBUFFERED=1"
ExecStartPre=/usr/bin/test -f /home/aidlux/dual_arm_motion_actions.py
ExecStartPre=/usr/bin/python3 -m py_compile /home/aidlux/dual_arm_motion_actions.py
ExecStart=/bin/bash /home/aidlux/start_dual_arm_motion.sh
Restart=always
RestartSec=5

[Install]
WantedBy=multi-user.target
EOF
```

输入 sudo 密码时不会回显，输入后按回车。

检查生成内容：

```bash
systemctl cat pallas_dual_arm_motion.service
```

## 7. 停用旧服务，避免争抢控制器

先查看可能存在的旧服务：

```bash
systemctl list-unit-files 'pallas*.service' --no-legend
```

停用旧单臂/旧双臂服务。不存在某个服务时出现提示可以忽略：

```bash
sudo systemctl disable --now pallas_robot.service 2>/dev/null || true
sudo systemctl disable --now pallas_robot_109.service 2>/dev/null || true
sudo systemctl disable --now pallas_dual_arm_actions.service 2>/dev/null || true
```

确认没有手工 Python 进程占用机械臂：

```bash
ps -ef | grep -E 'dual_arm_motion_actions.py|ros2_test_actions|doublehandswave|calibration' | grep -v grep
```

首次部署时，这条命令应没有输出。不要在 systemd 服务运行时再手工执行同一个 Python 脚本。

## 8. 启用并启动新服务

复制整段执行：

```bash
sudo systemctl daemon-reload
sudo systemctl enable pallas_dual_arm_motion.service
sudo systemctl restart pallas_dual_arm_motion.service
```

启动脚本会先等待 25 秒。请等待至少 35 秒：

```bash
sleep 35
```

然后检查：

```bash
systemctl is-enabled pallas_dual_arm_motion.service
systemctl is-active pallas_dual_arm_motion.service
systemctl show pallas_dual_arm_motion.service -p MainPID -p NRestarts
```

预期：

```text
enabled
active
MainPID=某个非零数字
NRestarts=0
```

## 9. 查看启动日志

```bash
sudo journalctl -u pallas_dual_arm_motion.service -n 60 --no-pager
```

单臂模式预期包含：

```text
Unified arm node ready: mode=single
统一节点已启动：能力=single
```

双臂模式预期包含：

```text
Unified arm node ready: mode=dual
统一节点已启动：能力=dual
```

Topic 必须显示：

```text
topic=/dual_arm_xcdl_action
```

查看实时日志：

```bash
sudo journalctl -u pallas_dual_arm_motion.service -f
```

按 `Ctrl+C` 退出。`systemctl status` 界面按 `q` 退出。

## 10. 不运动的接口验证

先加载 ROS 环境：

```bash
source /opt/ros/humble/setup.bash
source /home/aidlux/Haier_robot_ws/install/setup.bash
export ROS_DOMAIN_ID=15
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///home/aidlux/Haier_robot_ws/install/share/robot_bringup/param/cyclonedds.xml
```

确认 Topic 存在：

```bash
ros2 topic list | grep -E '^/dual_arm_xcdl_action$|^/dual_arm_xcdl_action_status$|^/e_stop$'
```

读取当前状态：

```bash
ros2 topic echo /dual_arm_xcdl_action_status --once \
  --qos-durability transient_local
```

正常启动后应看到：

```text
data: ready
```

此处不要用 `gozero`、`recover` 或真实动作作为部署健康检查。它们分别可能运动或改变强电状态。

## 11. 开机自启验证

确认服务已经启用：

```bash
systemctl is-enabled pallas_dual_arm_motion.service
```

只有在现场允许重启整机时才执行：

```bash
sudo reboot
```

设备重新上线后等待约 40 秒，再 SSH 登录并检查：

```bash
systemctl is-active pallas_dual_arm_motion.service
sudo journalctl -u pallas_dual_arm_motion.service -n 40 --no-pager
```

## 12. 日常操作命令

| 操作 | 命令 |
| --- | --- |
| 查看状态 | `systemctl status pallas_dual_arm_motion.service` |
| 启动 | `sudo systemctl start pallas_dual_arm_motion.service` |
| 停止 | `sudo systemctl stop pallas_dual_arm_motion.service` |
| 重启 | `sudo systemctl restart pallas_dual_arm_motion.service` |
| 开启自启 | `sudo systemctl enable pallas_dual_arm_motion.service` |
| 关闭自启 | `sudo systemctl disable pallas_dual_arm_motion.service` |
| 最近 100 行日志 | `sudo journalctl -u pallas_dual_arm_motion.service -n 100 --no-pager` |
| 实时日志 | `sudo journalctl -u pallas_dual_arm_motion.service -f` |
| 检查脚本语法 | `python3 -m py_compile /home/aidlux/dual_arm_motion_actions.py` |
| 查看脚本哈希 | `sha256sum /home/aidlux/dual_arm_motion_actions.py` |

## 13. 安全更新 Python 脚本

不要直接覆盖正在运行的脚本。先上传为 `.new`：

```powershell
scp "C:\你的路径\dual_arm_motion_actions.py" \
  aidlux@<机器人管理IP>:/home/aidlux/dual_arm_motion_actions.py.new
```

在机器人 SSH 中执行：

```bash
python3 -m py_compile /home/aidlux/dual_arm_motion_actions.py.new

cp -p /home/aidlux/dual_arm_motion_actions.py \
  /home/aidlux/dual_arm_motion_actions.py.bak_$(date +%Y%m%d_%H%M%S)

mv /home/aidlux/dual_arm_motion_actions.py.new \
  /home/aidlux/dual_arm_motion_actions.py

sudo systemctl restart pallas_dual_arm_motion.service
sleep 35

systemctl is-active pallas_dual_arm_motion.service
sudo journalctl -u pallas_dual_arm_motion.service -n 60 --no-pager
```

只有语法检查成功后才执行 `mv`。

## 14. 回滚

先列出备份：

```bash
ls -lt /home/aidlux/dual_arm_motion_actions.py.bak_*
```

选定一个明确的备份文件，然后执行，例如：

```bash
sudo systemctl stop pallas_dual_arm_motion.service
cp -p /home/aidlux/dual_arm_motion_actions.py.bak_20260814_120000 \
  /home/aidlux/dual_arm_motion_actions.py
python3 -m py_compile /home/aidlux/dual_arm_motion_actions.py
sudo systemctl start pallas_dual_arm_motion.service
sleep 35
systemctl is-active pallas_dual_arm_motion.service
```

不要使用通配符直接覆盖当前脚本，以免选错备份。

## 15. 常见问题

### 15.1 `ModuleNotFoundError: PallasSDK`

检查：

```bash
ls -l /usr/local/lib/PallasSDK
grep '^export PYTHONPATH=' /home/aidlux/start_dual_arm_motion.sh
```

启动脚本必须把 `/usr/local/lib` 放入 `PYTHONPATH`。

### 15.2 `ModuleNotFoundError: aid_robot_msgs`

检查：

```bash
ls -l /home/aidlux/Haier_robot_ws/install/setup.bash
```

确认启动脚本已经 source 该工作空间。

### 15.3 服务一直 activating

启动脚本固定等待 25 秒。刚重启后的前 25～30 秒属于正常等待。

### 15.4 服务反复重启

```bash
systemctl show pallas_dual_arm_motion.service -p NRestarts
sudo journalctl -u pallas_dual_arm_motion.service -n 100 --no-pager
```

常见原因：语法错误、Python 模块缺失、另一个程序持有 `.pallas_arm_sdk.lock`、网络致命错误。

### 15.5 状态为 `handle_busy`

表示连接返回 `-20035`，手柄或其他 SDK 客户端正在占用机械臂。服务每 5 秒做一次纯连接探测，确认释放后自动发布 `ready`。不要手工并发启动另一个 Python 控制程序。

### 15.6 急停松开后仍有历史 `-5029`

这是诊断输出残留，不等于急停仍按下。当前状态以 `/e_stop` 为准：

- `/e_stop=1`：当前急停。
- `/e_stop=0`：历史 `-5029` 不锁定动作。

发送 `recover` 后，服务以 `set_power_enable(True)` 成功作为恢复标准；`clear_alarm()` 失败不会阻止上电。

### 15.7 单臂返回 `single_not_support`

说明收到 `fist`、`stretch` 或 `stretch_ready`。这是预期能力限制。如果机器实际为双臂，检查启动脚本是否设置了：

```bash
export PALLAS_ARM_MODE=dual
```

### 15.8 多台机器人一起执行

多台机器如果共享相同 `ROS_DOMAIN_ID` 和 Topic，会同时收到广播。最直接的隔离方式是为每台机器人配置不同 `ROS_DOMAIN_ID`，发送端同步设置相同 ID。

## 16. 部署完成检查表

- [ ] Python 位于 `/home/aidlux/dual_arm_motion_actions.py`
- [ ] `python3 -m py_compile` 无输出、退出成功
- [ ] ROS 2、工作空间、PallasSDK、flock 四项检查为 `[OK]`
- [ ] 启动脚本已生成且可执行
- [ ] `PALLAS_ARM_MODE` 与机器类型一致
- [ ] service 文件已生成
- [ ] 旧动作服务已停用
- [ ] `systemctl is-enabled` 返回 `enabled`
- [ ] `systemctl is-active` 返回 `active`
- [ ] `NRestarts=0`
- [ ] 日志显示正确的 `mode=single` 或 `mode=dual`
- [ ] 日志显示 `topic=/dual_arm_xcdl_action`
- [ ] Status Topic 能读到 `ready`

完成以上检查后，动作服务裸机部署结束。
