# EMI 动作服务：急停松开自动 ready

版本日期：2026-12-10；基于 EMI recover 状态握手修复版，GitHub 同步日期：2026-12-11。

这是模块化 EMI 修复版本，不是旧版单文件 move_j 服务。入口为
`dual_arm_fist_stretch.py`；部署时须保留本目录下运行模块及 `actions/`，
不能只复制入口，也不能直接使用仓库旧版单文件 `deploy.sh`。

入口 SHA-256：`5a1832099ecfc5c91bb1fb4129d177c37dfa7661cd63b5aafcd2d3388552961c`。

## 本次修复

- 空闲时真实 /e_stop 从 1 切换到 0，自动清除本次急停锁定并发布 ready，不依赖上位 recover。
- 若旧会话尚在清理，发布 busy 并登记自动恢复；仍阻止普通动作/回零，安全下电断连且诊断完成后才 ready。
- 不续做被中断动作、不自动回零、不连接控制器、不清警、不上电。
- 独立控制器物理故障不因松开急停而清除；清理失败、诊断未完成、再次急停或服务退出均阻止自动 ready。
- 保留手动 recover 的 busy → ready 握手，兼容已有上位调用；急停仍按下或未知时拒绝 recover。
- recover 不连接控制器、不清警、不上电、不运动；普通动作不绕过急停门禁。
- 保留既有 EMI 轨迹、灵巧手处理、动作结束下电与断连逻辑。

接口仍为 `/dual_arm_xcdl_action`、`/dual_arm_xcdl_action_status`；订阅真实 `/e_stop`。
机型须显式配置 `PALLAS_ARM_MODE=single` 或 `dual`，不按主机 IP 推断。
机械臂、底盘实机测试须由现场确认安全后单独进行，启动验收不等于动作验收。

## 当前部署说明

本版已于 2026-12-10 完成单臂部署和启动验收，现场用户确认其中一台的急停恢复问题已修复；不代表所有动作或所有机器均已验收。
当前使用 `/home/aidlux/RobotGK/EMI Action Service/`，入口为该目录下 `dual_arm_fist_stretch.py`；本版未启用 12 月 3 日的启动 IP 门禁。
启动脚本仍是 `/home/aidlux/start_dual_arm_motion.sh`，服务名仍是 `pallas_dual_arm_motion.service`。
部署保留同一个 SDK 锁；使用 `flock -n --no-fork`，使 Python 成为 systemd 主进程；服务用 `KillSignal=SIGINT`、`KillMode=mixed`、`TimeoutStopSec=30`，让既有退出清理路径有机会完成。
不能将本版入口误替换到旧单文件 move_j 服务，也不要混用旧模块。SDK 不包含在仓库内，升级不覆盖机器 SDK。

## 离线验证

在本目录执行（无需连接机械臂）：

```bash
python3 -m py_compile *.py
python3 -m unittest test_offline test_single_actions test_action_session test_recovery test_hand_clearance -q
```

验证结果见 VALIDATION.json。部分原版源码 AST 对照测试依赖本地历史参考文件，独立检出后可能跳过；以实际输出为准。

`HANDOVER.md` 和 `FULL_ACCEPTANCE.md` 含历史迁移及验收记录，历史日期段落不代表当前机器状态。
SDK、实机日志、CSV 轨迹诊断、缓存和历史诊断工具不随本发布目录上传。
