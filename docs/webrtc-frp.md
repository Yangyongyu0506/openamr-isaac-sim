# Dell / Khadas WebRTC 通道

已确认采用独立 FRP 实例。原有 7000 及 SSH 隧道配置未修改，WebRTC 使用新入口 7001。

| 通道 | Khadas 公网监听 | Dell 目标 |
|---|---|---|
| FRP 控制（TLS + 独立 token） | 183.173.252.226:7001/TCP | frpc 主动连接 |
| WebRTC 信令 | 183.173.252.226:49100/TCP | 127.0.0.1:49100/TCP |
| WebRTC 媒体 | 183.173.252.226:47998/UDP | 127.0.0.1:47998/UDP |

Dell 同时显示桌面窗口并提供串流：

```bash
cd /home/dell/openamr_isaac/openamr-isaac-sim
./scripts/run_sim.sh --webrtc --stream-ip 183.173.252.226
```

NVIDIA Isaac Sim WebRTC Streaming Client 中填写 `183.173.252.226`，使用默认端口。此地址是 Khadas 的转发入口，不是 Dell 的本地地址。无需为客户端转发 7001。若改用直连，应将 `--stream-ip` 和客户端地址一并改为可达的 Dell 公网地址。

## 已部署服务

Dell 是用户级服务（不需要 sudo）：

```bash
systemctl --user status openamr-webrtc-frpc
systemctl --user restart openamr-webrtc-frpc
systemctl --user stop openamr-webrtc-frpc
```

配置位于 `/home/dell/.config/openamr-webrtc-frp/frpc.toml`，日志位于 `/home/dell/.local/state/openamr-webrtc-frp/frpc.log`。

Khadas 是系统服务，以 khadas 用户运行：

```bash
sudo systemctl status openamr-webrtc-frps
sudo systemctl restart openamr-webrtc-frps
sudo systemctl stop openamr-webrtc-frps
```

配置位于 `/home/khadas/.config/openamr-webrtc-frp/frps.toml`，日志位于 `/home/khadas/.local/state/openamr-webrtc-frp/frps.log`。服务只允许转发 49100 和 47998。

两个实例使用独立随机认证 token，配置文件权限 0600；token 不进入仓库。FRP 的认证保护客户端到服务器的隧道，不为公开的 WebRTC 观看端增加用户登录功能。

官方客户端说明：[Isaac Sim 6.0.1 Livestream Clients](https://docs.isaacsim.omniverse.nvidia.com/6.0.1/installation/manual_livestream_clients.html)。

## 本次通道验证

从 Khadas 连接 Dell 的 183.173.24.143:49100 超时，因此当前使用 FRP。已通过 NVIDIA Web Streaming Library 5.6.0 + Chromium 159 接收视频；客户端运行在 Dell，媒体候选实际连接 Khadas 的 183.173.252.226:47998，再经 FRP 返回 Dell。短时采样 1280×720、25 FPS、109 个已解码帧、0 丢包、26 ms RTT；详见 [数值记录](evidence/webrtc.json)。这证明跨主机 FRP 媒体通道工作，不代表任意客户端网络都能获得相同质量。
