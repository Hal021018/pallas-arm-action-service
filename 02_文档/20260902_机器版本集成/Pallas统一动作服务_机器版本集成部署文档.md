# Pallas 统一动作服务：机器版本集成部署文档

文档日期：2026-09-03  
唯一初始基线：`C:\Users\blond\Desktop\action service\99_历史版本\20260902_disconnect前强制去使能_已修改\dual_arm_motion_actions.py`  
基线目录标识：`20260902_disconnect前强制去使能_已修改`  
基线 SHA256：`587C524F286CE1D146B0A5D603590C394F1DF78BB9F464E714CE998DAC8AF3F5`  
systemd 服务：`pallas_dual_arm_motion.service`

## 1. 目标和边界

本文用于把上述指定版本作为整机版本组件交付，而不是在出厂后临时手工运行 Python。首次项目化必须从该文件复制源码；不能根据“文件名相同”判断版本，也不能擅自改用其他历史目录。

经逐文件 SHA256 比对，指定文件目前与 `01_源码\当前版本\dual_arm_motion_actions.py` 内容相同。但本文仍以用户指定的历史版本文件为基线；以后即使“当前版本”发生变化，也不会自动改变本文的初始基线。

未来更新必须由此基线产生新版本号、新 SHA256 和变更记录。不能继续沿用本文件记录的基线哈希冒充更新版本。

整机版本应同时交付：

- 单文件动作程序 `dual_arm_motion_actions.py`；
- 启动脚本 `start_dual_arm_motion.sh`；
- 单臂/双臂机型配置；
- systemd 服务 `pallas_dual_arm_motion.service`；
- 版本号、源码 SHA256 和变更记录；
- 本文配套的版本更新测试清单。

本组件不负责安装或启动 ROS 2、整机 Bringup、PallasSDK、底盘驱动和灵巧手硬件。上述内容属于整机基础版本。

## 2. 当前接口与硬件参数

以下内容均直接依据指定基线源码核对。

| 项目 | 当前值 |
| --- | --- |
| ROS2 节点 | `/unified_right_dual_arm_actions` |
| 指令 Topic | `/dual_arm_xcdl_action` |
| 状态 Topic | `/dual_arm_xcdl_action_status` |
| 急停输入 Topic | `/e_stop` |
| 右臂控制器 IP | `192.168.3.100` |
| 左臂控制器 IP | `10.251.251.100` |
| 单臂模式 | `PALLAS_ARM_MODE=single` |
| 双臂模式 | `PALLAS_ARM_MODE=dual` |
| 默认 ROS Domain | `ROS_DOMAIN_ID=15` |

单臂和双臂使用同一个 Python 文件及同一组 Topic。单臂收到 `fist`、`stretch`、`stretch_ready` 时返回 `single_not_support`。

## 3. 运行语义

### 3.1 连接和强电

- 空闲 `ready` 表示服务可接收指令，不表示机械臂已连接或已使能。
- 普通动作开始时，服务连接控制器、上使能、加载速度/Profile 后执行动作。
- 会话完成或可安全处理的失败发生后，服务先确认停止，再去使能，最后断开 SDK 连接。
- 所有由本服务成功建立的连接都遵守“去使能后断连”。
- `-20035` 表示连接未归本服务所有，因此不得对该外部连接执行去使能或断连。
- `recover` 会验证急停解除后能够重新上电，但会话结束时仍按统一规则去使能并断连；下一条动作会重新连接并使能。

### 3.2 服务边界

`pallas_dual_arm_motion.service` 不得包含以下依赖：

```ini
Wants=ros_launch.service
After=ros_launch.service
Requires=ros_launch.service
PartOf=ros_launch.service
```

动作服务不得拉起、停止或重启 `ros_launch.service`。整机 Bringup 和动作服务由机器版本分别管理。

当前 `dance` 只调用右机械臂和灵巧手，不调用底盘。`sway`、`heart`、`turn_grip` 仍使用底盘旋转接口；`forward`、`forward_wave` 仍使用底盘直线运动接口。

## 4. 整机版本工程目录建议

建议在机器版本源码仓中建立独立组件：

```text
components/pallas_arm_motion/
├── src/
│   └── dual_arm_motion_actions.py
├── deploy/
│   ├── start_dual_arm_motion.sh
│   ├── pallas_dual_arm_motion.service
│   ├── pallas-arm-motion.single.env
│   └── pallas-arm-motion.dual.env
├── docs/
│   ├── Pallas统一动作服务_机器版本集成部署文档.md
│   └── Pallas统一动作服务_版本更新测试清单.md
├── CHANGELOG.md
└── SHA256SUMS
```

整机中的安装位置统一为：

```text
/home/aidlux/dual_arm_motion_actions.py
/home/aidlux/start_dual_arm_motion.sh
/etc/default/pallas-arm-motion
/etc/systemd/system/pallas_dual_arm_motion.service
/var/lib/pallas-arm-motion/rollback/
```

继续使用 `/home/aidlux` 是为了兼容目前已经验证的 ROS 工作空间和现场升级路径。版本仓内只保留发布文件，不提交 `__pycache__`、临时文件和 `.bak_*`。

## 5. 机器版本依赖

构建镜像前必须确保目标 rootfs 中存在：

```text
/opt/ros/humble/setup.bash
/home/aidlux/Haier_robot_ws/install/setup.bash
/home/aidlux/Haier_robot_ws/install/share/robot_bringup/param/cyclonedds.xml
/usr/local/lib/PallasSDK/__init__.py
/usr/local/lib/PallasSDK/libPallasSDK.so
/usr/bin/python3
/usr/bin/flock
```

ROS 环境必须能够导入：

- `rclpy`
- `std_msgs`
- `geometry_msgs`
- `aid_robot_msgs`
- `PallasSDK`

## 6. 机型配置

机器版本按 SKU 安装且只允许有一个生效配置：

### 6.1 单臂配置

`/etc/default/pallas-arm-motion`：

```bash
PALLAS_ARM_MODE=single
ROS_DOMAIN_ID=15
RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
CYCLONEDDS_URI=file:///home/aidlux/Haier_robot_ws/install/share/robot_bringup/param/cyclonedds.xml
PALLAS_ACTION_STARTUP_DELAY_SEC=25
```

### 6.2 双臂配置

只把第一行改为：

```bash
PALLAS_ARM_MODE=dual
```

不要依赖 Python 中“根据管理 IP 自动识别机型”的兼容逻辑。正式机器版本必须显式配置 `single` 或 `dual`，避免更换网段后识别错误。

同一网络内多台机器如果使用同一个 ROS Domain 和同一 Topic，会同时收到广播。整机部署必须通过网络隔离或为机器分配独立 `ROS_DOMAIN_ID`，并同步配置指令发送端。

## 7. 标准启动脚本

安装为 `/home/aidlux/start_dual_arm_motion.sh`：

```bash
#!/bin/bash
set -eo pipefail

if [ ! -r /etc/default/pallas-arm-motion ]; then
    echo "missing /etc/default/pallas-arm-motion" >&2
    exit 1
fi

set -a
source /etc/default/pallas-arm-motion
set +a

case "${PALLAS_ARM_MODE:-}" in
    single|dual) ;;
    *)
        echo "PALLAS_ARM_MODE must be single or dual" >&2
        exit 1
        ;;
esac

sleep "${PALLAS_ACTION_STARTUP_DELAY_SEC:-25}"

source /opt/ros/humble/setup.bash
source /home/aidlux/Haier_robot_ws/install/setup.bash

PYTHON_SITE_PACKAGES=$(python3 -c "import site; print(site.getsitepackages()[0])")
export PYTHONPATH=/usr/local/lib:${PYTHON_SITE_PACKAGES}:${PYTHONPATH:-}

exec /usr/bin/flock -n /home/aidlux/.pallas_arm_sdk.lock \
    python3 /home/aidlux/dual_arm_motion_actions.py
```

权限：

```bash
chown aidlux:aidlux /home/aidlux/start_dual_arm_motion.sh
chmod 0755 /home/aidlux/start_dual_arm_motion.sh
```

`flock` 保证本服务不会在同机重复启动。它不能阻止未使用同一锁文件的旧脚本，因此旧动作服务仍必须从机器版本中移除或禁用。

## 8. 标准 systemd 服务

安装为 `/etc/systemd/system/pallas_dual_arm_motion.service`：

```ini
[Unit]
Description=Pallas Unified Single/Dual Arm Motion ROS2 Service
Wants=network-online.target
After=network-online.target
Conflicts=pallas_robot.service pallas_dual_arm_actions.service

[Service]
Type=simple
User=aidlux
WorkingDirectory=/home/aidlux
Environment="PYTHONUNBUFFERED=1"
EnvironmentFile=/etc/default/pallas-arm-motion
ExecStartPre=/usr/bin/test -f /home/aidlux/dual_arm_motion_actions.py
ExecStartPre=/usr/bin/python3 -m py_compile /home/aidlux/dual_arm_motion_actions.py
ExecStartPre=/usr/bin/bash -n /home/aidlux/start_dual_arm_motion.sh
ExecStart=/bin/bash /home/aidlux/start_dual_arm_motion.sh
Restart=always
RestartSec=5
KillMode=mixed
TimeoutStopSec=15

[Install]
WantedBy=multi-user.target
```

这里没有 `ros_launch.service`，也没有机器编号专属的 `pallas_robot_109.service`。历史机器如果仍装有该服务，应由一次性迁移步骤显式停用，而不是长期写入通用 Unit。

## 9. 镜像构建阶段

首次封装时，先把用户指定的基线文件复制到组件仓库的 `src/dual_arm_motion_actions.py`，并验证哈希：

```powershell
Get-FileHash -Algorithm SHA256 -LiteralPath \
  "C:\Users\blond\Desktop\action service\99_历史版本\20260902_disconnect前强制去使能_已修改\dual_arm_motion_actions.py"
```

首次期望值为：

```text
587C524F286CE1D146B0A5D603590C394F1DF78BB9F464E714CE998DAC8AF3F5
```

机器版本构建脚本随后完成以下操作，但不得在构建 rootfs 时启动服务：

```bash
install -d -o aidlux -g aidlux -m 0755 "${ROOTFS}/home/aidlux"
install -d -o root -g root -m 0755 "${ROOTFS}/etc/default"
install -d -o root -g root -m 0755 "${ROOTFS}/etc/systemd/system"
install -d -o aidlux -g aidlux -m 0755 "${ROOTFS}/var/lib/pallas-arm-motion/rollback"

install -o aidlux -g aidlux -m 0644 src/dual_arm_motion_actions.py \
    "${ROOTFS}/home/aidlux/dual_arm_motion_actions.py"
install -o aidlux -g aidlux -m 0755 deploy/start_dual_arm_motion.sh \
    "${ROOTFS}/home/aidlux/start_dual_arm_motion.sh"
install -o root -g root -m 0644 deploy/pallas_dual_arm_motion.service \
    "${ROOTFS}/etc/systemd/system/pallas_dual_arm_motion.service"
```

再根据 SKU 安装对应 env 文件，并启用开机自启：

```bash
install -o root -g root -m 0644 deploy/pallas-arm-motion.single.env \
    "${ROOTFS}/etc/default/pallas-arm-motion"

systemctl --root "${ROOTFS}" enable pallas_dual_arm_motion.service
```

双臂 SKU 把 `.single.env` 换成 `.dual.env`。

构建产物必须生成 `SHA256SUMS`，并把 Python 文件哈希写入版本发布记录。

## 10. 从旧 Demo 迁移

升级脚本应在首次安装时执行：

```bash
systemctl disable --now pallas_robot.service 2>/dev/null || true
systemctl disable --now pallas_robot_109.service 2>/dev/null || true
systemctl disable --now pallas_dual_arm_actions.service 2>/dev/null || true
```

不要删除未知 Python 文件。先记录并确认旧进程：

```bash
ps -ef | grep -E 'dual_arm_motion_actions.py|ros2_test_actions|doublehandswave|calibration' | grep -v grep
```

同一时刻只能有一个正式动作服务使用 PallasSDK。

## 11. 首次安装流程

```bash
python3 -m py_compile /home/aidlux/dual_arm_motion_actions.py
bash -n /home/aidlux/start_dual_arm_motion.sh
grep '^PALLAS_ARM_MODE=' /etc/default/pallas-arm-motion

sudo systemctl daemon-reload
sudo systemctl enable pallas_dual_arm_motion.service
sudo systemctl restart pallas_dual_arm_motion.service
sleep 35

systemctl is-enabled pallas_dual_arm_motion.service
systemctl is-active pallas_dual_arm_motion.service
systemctl show pallas_dual_arm_motion.service \
    -p MainPID -p NRestarts -p ExecMainStatus
sudo journalctl -u pallas_dual_arm_motion.service -n 60 --no-pager
```

预期：

- `enabled`；
- `active`；
- `MainPID` 非 0；
- `NRestarts=0`；
- 日志出现正确的 `mode=single` 或 `mode=dual`；
- 日志出现 `topic=/dual_arm_xcdl_action`；
- 没有 Traceback、ImportError、NameError 或重复启动。

## 12. 正式升级流程

### 12.1 发布前

1. 完成本版本测试清单并填写测试记录。
2. 为 Python 生成 SHA256。
3. 记录版本号、Git commit、动作点位变更、接口变更、SDK 版本和回滚版本。
4. 确认设备空闲、机械臂静止，现场无人处于运动范围内。
5. 确认更新是从本基线或已经验收的后继版本产生，而不是从其他历史分支混入。

### 12.2 原子更新

先把新文件上传为 `.new`：

```bash
python3 -m py_compile /home/aidlux/dual_arm_motion_actions.py.new
sha256sum /home/aidlux/dual_arm_motion_actions.py.new
```

备份不得继续堆积在 `/home/aidlux`，统一保存到回滚目录：

```bash
sudo systemctl stop pallas_dual_arm_motion.service

install -d -o aidlux -g aidlux -m 0755 /var/lib/pallas-arm-motion/rollback
cp -p /home/aidlux/dual_arm_motion_actions.py \
    /var/lib/pallas-arm-motion/rollback/dual_arm_motion_actions.py.$(date +%Y%m%d_%H%M%S)

mv /home/aidlux/dual_arm_motion_actions.py.new \
   /home/aidlux/dual_arm_motion_actions.py
chown aidlux:aidlux /home/aidlux/dual_arm_motion_actions.py
chmod 0644 /home/aidlux/dual_arm_motion_actions.py

sudo systemctl start pallas_dual_arm_motion.service
sleep 35
```

保留最近 3 个已验证回滚版本，其余由升级程序按明确文件名清理；不要在运行目录生成大量 `.bak` 文件。

### 12.3 升级后最低检查

```bash
sha256sum /home/aidlux/dual_arm_motion_actions.py
systemctl is-active pallas_dual_arm_motion.service
systemctl show pallas_dual_arm_motion.service -p MainPID -p NRestarts -p ExecMainStatus
sudo journalctl -u pallas_dual_arm_motion.service -n 80 --no-pager
```

加载 ROS 环境后检查：

```bash
ros2 node list | grep '^/unified_right_dual_arm_actions$'
ros2 topic list | grep -E '^/dual_arm_xcdl_action$|^/dual_arm_xcdl_action_status$|^/e_stop$'
ros2 topic echo /dual_arm_xcdl_action_status --once --qos-durability transient_local
```

初始状态应为 `ready`。部署检查阶段不要用动作指令代替服务健康检查。

## 13. 回滚

只有在机械臂静止后执行。先选择一个明确的文件，不使用通配符猜测版本：

```bash
ls -lt /var/lib/pallas-arm-motion/rollback/
sudo systemctl stop pallas_dual_arm_motion.service
cp -p /var/lib/pallas-arm-motion/rollback/dual_arm_motion_actions.py.YYYYMMDD_HHMMSS \
    /home/aidlux/dual_arm_motion_actions.py
python3 -m py_compile /home/aidlux/dual_arm_motion_actions.py
sudo systemctl start pallas_dual_arm_motion.service
sleep 35
systemctl is-active pallas_dual_arm_motion.service
```

回滚后仍要执行启动、接口和一项代表动作测试，不能只看 `active`。

## 14. 发布阻断条件

遇到任一项都不得封装进正式机器版本：

- Python 语法或依赖导入失败；
- service 反复重启或 `NRestarts` 增长；
- 节点/Topic 名称和客户端不一致；
- 单臂/双臂模式识别错误；
- 空闲时服务仍长期占用控制器；
- 断连前未执行去使能；
- `ros_launch.service` 被动作服务拉起或无法独立停止；
- 急停状态、`recover`、`handle_busy`、限位处理中的任一安全链路未通过；
- 动作出现超限、碰撞、无法停止、无法回零或失败后未断连；
- 测试日志存在未解释的 `ERROR`、Traceback 或 PallasSDK 错误码。

## 15. 版本记录模板

```text
动作服务版本：
Git commit：
Python SHA256：
构建时间：
目标 SKU：single / dual
机器管理 IP：
PallasSDK 版本：
PythonSDK 版本：
ROS_DOMAIN_ID：
上一稳定版本：
变更内容：
测试记录路径：
发布人：
审核人：
```
