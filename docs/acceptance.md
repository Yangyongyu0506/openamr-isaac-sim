# 验收结果与复现

2026-12-01 在 Dell RTX 3090、Isaac Sim 6.0.1.0、Python 3.12.13 上完成。

| 项目 | 结果 | 证据 |
|---|---|---|
| Dell 桌面完整模型渲染 | 通过 | [桌面截图](evidence/desktop.png) |
| 双臂启动、位置控制、停放 | 通过，误差阈值 0.02 rad | [抓放与控制记录](evidence/pick-place.json) |
| 物理抓取、保持、横移、释放 | 抬升 98.16 mm，放置平面误差 1.81 mm | [持物](evidence/grasp.png) / [释放](evidence/placed.png) |
| 升降柱全行程往返 | 350 mm 目标，实际 349.278 mm；回零成功 | [完整采样](evidence/lift.json) / [升高截图](evidence/lift-high.png) |
| 升降速度与受力 | 最大 0.018000 m/s、198.27 N | 上限 0.018 m/s、800 N |
| 在线 SDK、双臂 FK/IK、状态订阅 | 通过 | [接口记录](evidence/api-smoke.json) |
| WebRTC 经 Khadas FRP | 实收 1280×720，短时约 25 FPS、26 ms RTT | [数值](evidence/webrtc.json) / [客户端截图](evidence/webrtc.png) |
| 离线测试 | SDK 18 项、仿真服务 4 项通过 | 包括运动学、碰撞拒绝、协议超时、驱动适配及启停失败处理 |
| 真机硬件 | 未实测 | 当前无 OpenArm2 硬件 |

[下载实际 Dell 窗口录像](evidence/desktop-demo.mp4)（150 秒、5 FPS；[帧时间记录](evidence/desktop-demo.json)）。[USD 转换记录](evidence/usd-import.json)保存模型版本、碰撞映射和驱动参数。

当前 Dell 仿真在 tmux 会话 `openamr-sim` 中运行。可直接看桌面窗口，或通过 [FRP 通道](webrtc-frp.md)连接。需要重启时，先用 `tmux send-keys -t openamr-sim C-c` 结束该实例，再执行下列启动命令；同一端口只运行一个实例。

先在 Dell 桌面启动一个全新场景，避免上一轮操作改变物体或目标姿态：

```bash
cd /home/dell/openamr_isaac/openamr-isaac-sim
./scripts/run_sim.sh --webrtc --stream-ip 183.173.252.226
```

出现 `event: ready` 后，在另一个终端运行：

```bash
cd /home/dell/openamr_isaac/openamr-isaac-sim
../openarm2-tinker-sdk/.venv/bin/python scripts/acceptance.py --pick-place
../openarm2-tinker-sdk/.venv/bin/python scripts/acceptance_lift.py
```

第一项检查双臂启停、两侧关节移动、升降往返、IK 目标与自碰撞路径，并用真实接触／摩擦完成抓取、持续保持、横移和释放。演示针对场景中的固定操作台另外检查几何采样；它不提供自动避障规划。第二项先实际移动回零，再测量升降柱完整 0.350 m 往返行程、PhysX 原始速度和关节轴向力。停稳要求连续 15 次位置变化小于 0.00001 m 且目标误差小于 0.0015 m；TGS 在静态负载下可能保留非零瞬时速度，故到位判断使用位置稳定窗口，原始速度仍用于上限检查。

结果写入 `artifacts/acceptance.json`、`artifacts/lift-acceptance.json`。任一检查失败会退出非零；`passed: true` 才表示整项通过。抓放的关节误差阈值为 0.02 rad，放置平面位置误差阈值为 0.04 m；夹住物体时只检查七个臂关节，因为夹爪闭合目标会被物体阻挡。

抓取使用原转动式夹指，没有固定约束、物体跟随或位置重置。只有仿真场景初始化设置机器人和物体初始状态。

桌面窗口截图与录像：

```bash
DISPLAY=:0 XAUTHORITY=/run/user/1000/gdm/Xauthority .venv/bin/python scripts/capture_desktop.py \
  --png artifacts/desktop.png --video artifacts/desktop.mp4 --seconds 150 --fps 5
```

默认只采集 Isaac Sim 的 X11 窗口区域。录像帧时间写入同名 JSON；播放帧率不是仿真物理频率。仿真物理步长为 1/240 s，渲染目标为 60 Hz，墙钟运行速度取决于 GPU、串流和桌面负载。

真机仅做固定版本驱动的离线适配测试。目前没有真实 OpenArm2，不能据此认定 CAN、标定、负载或硬件启停已验收。
