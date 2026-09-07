"""Run documentation shell blocks in an isolated WSL scratch directory.
Only systemctl/sudo/sleep and ROS/SDK payloads are fakes. No real service starts.
"""
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

DOC = Path('/mnt/c/Users/blond/Desktop/action service/02_文档/20260904_odom_显式机型配置/01_部署说明.md')
text = DOC.read_text(encoding='utf-8')
blocks = re.findall(r'^```bash\n(.*?)^```', text, re.M | re.S)
scratch = Path(tempfile.mkdtemp(prefix='pallas-doc-sim-'))
home = scratch / 'home/aidlux'
unit_dir = scratch / 'etc/systemd/system'
bin_dir = scratch / 'mockbin'
for path in (home, unit_dir, bin_dir, scratch / 'usr/local/lib'):
    path.mkdir(parents=True, exist_ok=True)
report = {'scratch': str(scratch), 'checks': [], 'limitations': [
    'No real robot, ROS middleware, PallasSDK or systemd lifecycle is exercised.',
    'Absolute robot paths are rewritten into scratch; sudo/systemctl/sleep are fakes.',
    'Actual bash, Python compiler, cp, mv, sha256sum, flock and systemd-analyze are used.',
]}


def fixture(path, content, executable=False):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(content, encoding='utf-8')
    if executable:
        path.chmod(0o755)


fixture(bin_dir / 'sudo', '#!/bin/bash\nexec "$@"\n', True)
fixture(bin_dir / 'sleep', '#!/bin/bash\nexit 0\n', True)
fixture(bin_dir / 'systemctl', '''#!/bin/bash
printf '%s\\n' "$*" >> "$SIM_ROOT/systemctl.log"
case "$1" in
stop) echo stopped > "$SIM_ROOT/service_state" ;;
start|restart) echo started > "$SIM_ROOT/service_state" ;;
esac
''', True)
env = dict(os.environ, SIM_ROOT=str(scratch), PATH=str(bin_dir) + ':' + os.environ['PATH'])


def rewrite(command):
    for prefix in ('/home/aidlux', '/etc/systemd/system', '/opt/ros', '/usr/local/lib'):
        command = command.replace(prefix, str(scratch) + prefix)
    return command


def run(name, command, rewritten=True):
    result = subprocess.run(['bash', '-c', rewrite(command) if rewritten else command],
                            env=env, text=True, capture_output=True, timeout=20)
    report['checks'].append({'name': name, 'exit': result.returncode,
                             'stdout': result.stdout, 'stderr': result.stderr})
    return result


for i, block in enumerate(blocks, 1):
    result = subprocess.run(['bash', '-n'], input=block, text=True, capture_output=True)
    report['checks'].append({'name': f'bash syntax block {i}', 'exit': result.returncode,
                             'stderr': result.stderr})
    assert result.returncode == 0

# Harmless runtime and import fixtures instead of robot code.
payload = home / 'dual_arm_motion_actions.py'
old_payload = 'print("SIMULATED_OLD_PAYLOAD")\n'
new_payload = 'print("SIMULATED_NEW_PAYLOAD")\n'
fixture(payload, old_payload)
fixture(scratch / 'opt/ros/humble/setup.bash', ':\n')
fixture(home / 'Haier_robot_ws/install/setup.bash', ':\n')
fixture(home / 'Haier_robot_ws/install/share/robot_bringup/param/cyclonedds.xml', '<CycloneDDS/>\n')
for module in ('rclpy', 'PallasSDK', 'nav_msgs/msg', 'geometry_msgs/msg', 'std_msgs/msg', 'aid_robot_msgs/srv'):
    fixture(scratch / 'usr/local/lib' / module / '__init__.py',
            'Controller=ComPort=LocationJ=Profile=Odometry=Twist=String=Int32=StatusChange=object\n')

import_block = next(b for b in blocks if 'imports OK' in b)
assert run('dependency command quoting (mock modules)', import_block).returncode == 0
sh_block = next(b for b in blocks if "cat > /home/aidlux/start_dual_arm_motion.sh" in b)
service_block = next(b for b in blocks if 'sudo tee /etc/systemd/system/' in b)
assert run('create launcher', sh_block).returncode == 0
assert run('create service', service_block).returncode == 0
launcher = home / 'start_dual_arm_motion.sh'
assert launcher.read_bytes().startswith(b'#!/bin/bash\n')
assert run('launcher real bash/flock with harmless Python', f'bash "{launcher}"', False).returncode == 0
assert run('switch mode dual', next(b for b in blocks if b.startswith("sed -i"))).returncode == 0
assert 'export PALLAS_ARM_MODE=dual' in launcher.read_text()
assert run('dual launcher with harmless Python', f'bash "{launcher}"', False).returncode == 0

unit = unit_dir / 'pallas_dual_arm_motion.service'
# Syntax validation only: use the local WSL account in a separate checker copy.
check_unit = scratch / 'verify/pallas_dual_arm_motion.service'
fixture(check_unit, unit.read_text().replace('User=aidlux', 'User=' + os.environ['USER']))
verify = subprocess.run(['systemd-analyze', 'verify', str(check_unit)], text=True, capture_output=True, timeout=20)
report['checks'].append({'name': 'systemd unit verifier (mapped paths/local user)',
                         'exit': verify.returncode, 'stderr': verify.stderr})

upgrade = next(b for b in blocks if "bash -e <<'EOF'" in b)
fixture(home / 'dual_arm_motion_actions.py.new', new_payload)
assert run('normal upgrade', upgrade).returncode == 0
assert payload.read_text() == new_payload
backup = next((home / 'action_service_backups').iterdir())
assert (backup / payload.name).read_text() == old_payload
assert (scratch / 'service_state').read_text().strip() == 'started'

rollback = next(b for b in blocks if 'cp -p /home/aidlux/action_service_backups/YYYYMMDD_HHMMSS/' in b)
assert run('normal rollback', rollback.replace('YYYYMMDD_HHMMSS', backup.name)).returncode == 0
assert payload.read_text() == old_payload

# Missing rollback file: document currently continues after failed cp.
fixture(payload, new_payload)
result = run('FAULT: nonexistent rollback directory', rollback.replace('YYYYMMDD_HHMMSS', 'nonexistent'))
report['checks'][-1].update(payload_unchanged=payload.read_text() == new_payload,
                          service_state=(scratch / 'service_state').read_text().strip())

# Invalid restored Python: document currently proceeds to service start.
fixture(backup / payload.name, 'def broken(:\n')
result = run('FAULT: rollback file has SyntaxError', rollback.replace('YYYYMMDD_HHMMSS', backup.name))
report['checks'][-1].update(service_state=(scratch / 'service_state').read_text().strip())

# First-install validation block has no fail-fast wrapper.
check_block = next(b for b in blocks if b.startswith('ls -l /home/aidlux/dual_arm_motion_actions.py'))
result = run('FAULT: invalid Python in initial checks', check_block)
report['checks'][-1]['syntax_error_seen'] = 'SyntaxError' in result.stderr

# Upgrade fail-fast: force cp failure without touching real system commands.
fixture(payload, old_payload)
fixture(home / 'dual_arm_motion_actions.py.new', new_payload)
fixture(bin_dir / 'cp', '#!/bin/bash\necho SIMULATED_CP_FAILURE >&2\nexit 9\n', True)
# Avoid same-second backup-directory collision while keeping document sequence.
result = run('FAULT: upgrade backup cp fails', upgrade.replace('$(date +%Y%m%d_%H%M%S)', 'fault_cp'))
report['checks'][-1].update(payload_unchanged=payload.read_text() == old_payload,
                          service_state=(scratch / 'service_state').read_text().strip())
assert payload.read_text() == old_payload

print(json.dumps(report, ensure_ascii=False, indent=2))
