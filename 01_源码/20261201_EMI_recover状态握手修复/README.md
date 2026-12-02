# EMI 动作服务：recover 状态握手修复版

版本日期：2026-12-01；GitHub 同步日期：2026-12-02。

这是已部署的模块化 EMI 版本，不是旧版单文件 move_j 服务。入口为
`dual_arm_fist_stretch.py`；部署时须保留本目录下运行模块及 `actions/`，
不能只复制入口，也不能直接使用仓库旧版单文件 `deploy.sh`。

入口 SHA-256：`d2775148e3b31b95954879abdcdbbd577f2451731cd419ef278b76ed64d07a33`。

## 本次修复

- 急停明确松开后，接受 recover 时先发布 `busy`，完成后发布 `ready`。
- 若急停中断的旧会话尚在清理，先确认接受 recover，等原安全清理门禁通过后再 `ready`。
- 急停仍按下或状态未知时拒绝恢复；再次急停撤销提前恢复请求。
- recover 不连接控制器、不清警、不上电、不运动；普通动作不绕过急停门禁。
- 保留既有 EMI 轨迹、灵巧手处理、动作结束下电与断连逻辑。

接口仍为 `/dual_arm_xcdl_action`、`/dual_arm_xcdl_action_status`；订阅真实 `/e_stop`。
机型须显式配置 `PALLAS_ARM_MODE=single` 或 `dual`，不按主机 IP 推断。
机械臂、底盘实机测试须由现场确认安全后单独进行，启动验收不等于动作验收。

## 离线验证

在本目录执行（无需连接机械臂）：

```bash
python3 -m py_compile *.py
python3 -m unittest test_offline test_single_actions test_action_session test_recovery test_hand_clearance -q
```

原开发目录已运行 110 项测试通过。部分原版源码 AST 对照测试依赖本地历史参考文件，
独立检出后可能跳过；以实际输出的 skipped 数量为准。

`HANDOVER.md` 和 `FULL_ACCEPTANCE.md` 含历史迁移及验收记录，历史日期段落不代表当前机器状态。
SDK、实机日志、CSV 轨迹诊断、缓存和历史诊断工具不随本发布目录上传。
