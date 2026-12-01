# openamr-isaac-sim

在原生 Isaac Sim **6.0.1.0 / Python 3.12** 中运行固定底盘的完整 OpenAMR，包含 OpenArm 2 双臂、转动式夹爪和 PhysX 直线关节升降柱。运行时不需要 ROS 或 Isaac Lab。

已在 Dell RTX 3090 上通过桌面渲染、双臂控制、物理抓放、升降柱全行程和 WebRTC FRP 验证；[验收记录与复现命令](docs/acceptance.md)包含截图、录像和数值证据。真机硬件尚未实测。SDK 位于并列仓库 [openarm2-tinker-sdk](https://github.com/Yangyongyu0506/openarm2-tinker-sdk)。

## 获取与构建

在 Dell 上使用 `/home/dell/openamr_isaac` 作为父目录：

```bash
git clone https://github.com/Yangyongyu0506/openarm2-tinker-sdk.git
git clone --recurse-submodules https://github.com/Yangyongyu0506/openamr-isaac-sim.git
cd openarm2-tinker-sdk
uv sync --frozen
cd ../openamr-isaac-sim
uv sync --frozen
uv run --project ../openarm2-tinker-sdk --with xacro==2.1.1 python scripts/build_models.py
OMNI_KIT_ACCEPT_EULA=YES uv run --frozen python scripts/convert_usd.py
```

仿真仓库通过 uv 的本地可编辑路径使用并列 SDK；两个目录均保持上述名称。模型构建检查三个 submodule 的固定提交和干净状态，将 xacro 展开成无 ROS URDF，再用 Isaac 6 的 URDFImporter 转换 USD。

- `artifacts/model/openamr.urdf`：完整可视/碰撞/惯性模型。
- `artifacts/usd/import_report.json`：生成 USD、驱动力/速度限制与碰撞过滤记录。
- SDK 的 `assets/`：同源运动学与碰撞模型，包含 mesh 哈希、上游提交和许可证。
- 生成的 USD 和日志不提交 Git；首次运行先构建。

## Dell 网络下载恢复方式

如果普通 uv sync 遇到超时或 NVIDIA 占位包下载校验失败，可以使用仓库内的恢复安装器：

```bash
../openarm2-tinker-sdk/.venv/bin/python scripts/setup_env.py --jobs 32 \
  --mirror https://pypi.tuna.tsinghua.edu.cn
```

它使用分段下载、断点恢复和完整 SHA-256 校验；NVIDIA 包优先使用官方中国域名，其他包可从指定镜像获取，但始终校验原始 uv.lock 的哈希。其余依赖仍由 uv sync --frozen 安装，再由 uv pip 安装已验证的本地 wheel 并执行 uv pip check。所有环境和缓存都位于用户目录，不需要 sudo。

启动脚本使用 uv run --no-sync，避免运行时将已验证的本地 wheel 重新替换为网络下载。变更依赖后应重新运行安装流程。模型转换也可使用 uv run --no-sync python scripts/convert_usd.py。

## Dell 桌面运行（首选验收方式）

```bash
./scripts/run_sim.sh
```

默认使用 `DISPLAY=:0` 和当前用户 GDM Xauthority；也可以显式覆盖环境变量。窗口显示机器人、地面、操作台及物理立方体。启动日志出现 JSON `event: ready` 后，其他 Python 进程可通过 SDK 控制。

```bash
./scripts/run_sim.sh --headless --frames 600 --capture artifacts/render.png
```

这用于离屏检查，不能替代 Dell 桌面窗口验收。

## WebRTC

```bash
./scripts/run_sim.sh --headless --webrtc --stream-ip <客户端可达的Dell地址>
```

使用 NVIDIA Isaac Sim WebRTC Streaming Client 连接该地址。官方 6.0.1 说明：
[Livestream Clients](https://docs.isaacsim.omniverse.nvidia.com/6.0.1/installation/manual_livestream_clients.html)。

默认信令 TCP 49100、媒体 UDP 47998；客户端需要实际可达的 UDP 通路。现有 SSH 端口转发只能承载 SDK TCP 通信，不能自行提供 WebRTC 媒体通路。WebRTC 和控制端点均没有应用层鉴权，应使用队伍可信网络；本项目不会自行修改服务器防火墙。服务可启动不等于客户端视频已经验证，验收记录会区分二者。

Dell / Khadas 的独立 FRP 实例、地址和服务管理命令见 [WebRTC FRP 部署说明](docs/webrtc-frp.md)。

## 控制与物理约束

- ZeroMQ JSON 协议版本 1：REQ/REP 5555，PUB/SUB 5556。命令在仿真主线程处理。
- 双臂 8 维接口与 openarm_driver 对齐：7 关节角 + 夹爪电机角，rad。夹爪从属指使用 URDF mimic 关系。
- `config/control.yaml` 沿用 driver 的 `start/stop.moves[].position.<side>_arm` 配置结构；启停轨迹经过限位、自碰撞采样和到位检查。停放后保持位置。
- 升降柱范围 0–0.350 m、目标速度不超过 0.018 m/s、PhysX 驱动力上限 800 N；重力和上部结构质量参与仿真。
- 保留上游视觉、碰撞、惯性和安装关系；底盘轮关节按已确认范围固定。升降柱原始质量参数是上游工程模型参数，未用真机辨识。
- 夹爪抓取必须通过碰撞和摩擦实现，不使用隐藏固定约束把立方体粘到末端。
- SDK 检查自碰撞与采样路径；不提供自动场景避障规划。

## 来源与版本

`third_party/` 中固定提交的 Git submodule 保存上游资产及许可证；`decisions.json` 记录已确认选择。参考 OpenArm Isaac Lab 的迁移思路，但此项目不依赖其 Isaac Lab 工作流，也不替换 OpenAMR 原本的转动式夹爪。
