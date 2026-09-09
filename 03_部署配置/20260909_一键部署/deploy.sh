#!/bin/bash
# Run on the robot: bash deploy.sh single|dual [source.py]
set -Eeuo pipefail

MODE=${1:-}
if [[ "$MODE" != single && "$MODE" != dual ]]; then
    echo '用法：bash deploy.sh single|dual [Python文件路径]' >&2
    exit 2
fi
SCRIPT_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
SOURCE=$(readlink -f -- "${2:-$SCRIPT_DIR/dual_arm_motion_actions.py}")
DEST=/home/aidlux/dual_arm_motion_actions.py
START=/home/aidlux/start_dual_arm_motion.sh
UNIT=/etc/systemd/system/pallas_dual_arm_motion.service
SERVICE=pallas_dual_arm_motion.service
WS=/home/aidlux/Haier_robot_ws/install

[[ -f "$SOURCE" ]] || { echo "缺少源码：$SOURCE" >&2; exit 1; }
if [[ $EUID -ne 0 ]]; then
    exec sudo /bin/bash "$0" "$MODE" "$SOURCE"
fi
for cmd in python3 systemctl journalctl runuser flock sha256sum install; do
    command -v "$cmd" >/dev/null || { echo "缺少命令：$cmd" >&2; exit 1; }
done
id aidlux >/dev/null
for item in /opt/ros/humble/setup.bash "$WS/setup.bash" "$WS/share/robot_bringup/param/cyclonedds.xml"; do
    [[ -f "$item" ]] || { echo "缺少依赖文件：$item" >&2; exit 1; }
done

STAGE=$(mktemp -d /home/aidlux/.pallas-deploy.XXXXXX)
trap 'rm -f -- "$STAGE/source.py" "$STAGE/start.sh" "$STAGE/unit.service"; rmdir -- "$STAGE" 2>/dev/null || true' EXIT
chmod 0755 "$STAGE"
install -m 0644 "$SOURCE" "$STAGE/source.py"
python3 -c 'import ast,sys; ast.parse(open(sys.argv[1], encoding="utf-8-sig").read()); print("Python语法检查通过")' "$STAGE/source.py"

# Import-only preflight does not create the ROS node or connect controllers.
runuser -u aidlux -- env PALLAS_ARM_MODE="$MODE" /bin/bash -c '
set -e
source /opt/ros/humble/setup.bash
source /home/aidlux/Haier_robot_ws/install/setup.bash
PYTHON_SITE_PACKAGES=$(python3 -c "import site; print(site.getsitepackages()[0])")
export PYTHONPATH=/usr/local/lib:${PYTHON_SITE_PACKAGES}:${PYTHONPATH:-}
python3 -c '\''import runpy,sys; runpy.run_path(sys.argv[1], run_name="deployment_import_check"); print("源码及依赖导入通过")'\'' "$1"
' _ "$STAGE/source.py"

echo "源码：$SOURCE"
echo "目标：$DEST"
echo "机型：$MODE"
sha256sum "$STAGE/source.py"
echo '请在机械臂和底盘静止时部署。即将停止动作服务并更新。'

BACKUP=$(mktemp -d /home/aidlux/action_service_backup_XXXXXX)
for item in "$DEST" "$START" "$UNIT"; do
    if [[ -f "$item" ]]; then cp -p -- "$item" "$BACKUP/"; fi
done
systemctl is-enabled "$SERVICE" > "$BACKUP/previous_enabled.txt" 2>&1 || true
echo "旧文件备份：$BACKUP"
systemctl stop "$SERVICE" 2>/dev/null || {
    if systemctl cat "$SERVICE" >/dev/null 2>&1; then
        echo '停止现有服务失败，未替换运行文件。' >&2; exit 1
    fi
}
# The lock only detects cooperating clients. Do not kill unrelated processes.
if ! runuser -u aidlux -- flock -n /home/aidlux/.pallas_arm_sdk.lock true; then
    echo 'SDK锁仍被其他进程持有，请停止该进程后重新部署。' >&2; exit 1
fi

cat > "$STAGE/start.sh" <<'SH'
#!/bin/bash
set -e
sleep 25
SH
printf 'export PALLAS_ARM_MODE=%s\n' "$MODE" >> "$STAGE/start.sh"
cat >> "$STAGE/start.sh" <<'SH'
export ROS_DOMAIN_ID=15
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///home/aidlux/Haier_robot_ws/install/share/robot_bringup/param/cyclonedds.xml
source /opt/ros/humble/setup.bash
source /home/aidlux/Haier_robot_ws/install/setup.bash
PYTHON_SITE_PACKAGES=$(python3 -c "import site; print(site.getsitepackages()[0])")
export PYTHONPATH=/usr/local/lib:${PYTHON_SITE_PACKAGES}:${PYTHONPATH:-}
exec /usr/bin/flock -n /home/aidlux/.pallas_arm_sdk.lock python3 /home/aidlux/dual_arm_motion_actions.py
SH
cat > "$STAGE/unit.service" <<'UNIT'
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
ExecStartPre=/usr/bin/test -f /home/aidlux/dual_arm_motion_actions.py
ExecStartPre=/usr/bin/python3 -m py_compile /home/aidlux/dual_arm_motion_actions.py
ExecStartPre=/bin/bash -n /home/aidlux/start_dual_arm_motion.sh
ExecStart=/bin/bash /home/aidlux/start_dual_arm_motion.sh
Restart=always
RestartSec=5
KillMode=mixed
TimeoutStopSec=15

[Install]
WantedBy=multi-user.target
UNIT
bash -n "$STAGE/start.sh"
install -o aidlux -g "$(id -gn aidlux)" -m 0644 "$STAGE/source.py" "$DEST"
install -o aidlux -g "$(id -gn aidlux)" -m 0755 "$STAGE/start.sh" "$START"
install -o root -g root -m 0644 "$STAGE/unit.service" "$UNIT"
cmp -s "$STAGE/source.py" "$DEST"
systemctl daemon-reload
systemctl enable "$SERVICE"
STARTED=$(date '+%Y-%m-%d %H:%M:%S')
systemctl restart "$SERVICE"
INVOCATION=$(systemctl show "$SERVICE" -p InvocationID --value)
echo '等待节点启动（最长约60秒）……'
OK=0
for ((i=0; i<30; i++)); do
    sleep 2
    CURRENT=$(systemctl show "$SERVICE" -p InvocationID --value)
    if [[ "$CURRENT" != "$INVOCATION" ]]; then break; fi
    if journalctl -u "$SERVICE" "_SYSTEMD_INVOCATION_ID=$INVOCATION" --no-pager -o cat | grep -F "Unified arm node ready: mode=$MODE" >/dev/null; then
        sleep 3
        if systemctl is-active --quiet "$SERVICE" && [[ $(systemctl show "$SERVICE" -p InvocationID --value) == "$INVOCATION" ]]; then OK=1; fi
        break
    fi
done
if [[ "$OK" != 1 ]]; then
    journalctl -u "$SERVICE" --since "$STARTED" --no-pager -n 80
    systemctl stop "$SERVICE" || true
    echo "启动验收失败，服务已停止。备份：$BACKUP" >&2
    exit 1
fi
echo '部署成功：节点启动日志已确认，开机自启已启用。'
sha256sum "$DEST"
systemctl show "$SERVICE" -p FragmentPath -p ExecStart -p ActiveState -p MainPID --no-pager
echo "备份：$BACKUP"
echo '本脚本未发送动作；实机动作验收请按核心测试方案执行。'
