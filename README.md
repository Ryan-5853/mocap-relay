# Avatar 动捕转发

在 WSL 中接收 CMAvatar 的 VRPN 刚体姿态，通过网页查看数据，并用固定别名给下游提供 JSON、SSE 和 MAVLink 2 UDP 输出。更换别名绑定的刚体后，下游可以继续使用同一个 URL，已连接的 SSE 客户端也会收到新绑定。

## 访问现有服务

- 局域网页面 [动捕转发](http://192.168.31.23:8080/)
- 服务器本机（Windows 或 WSL）使用 `http://127.0.0.1:8080/`
- VRPN 首选地址为 `192.168.31.23:3883`。无法建立 VRPN 连接时，服务会尝试 `127.0.0.1:3883`，连接同一台 Windows 主机上的 CMAvatar。连接中断后会自动重试。

在「刚体监看」查看 Tracker 名称、传感器编号、XYZ 位置、XYZW 四元数和最近接收时间。在「下游绑定」输入别名（例如 `robot_base`），选中刚体并保存。已有别名可用「编辑绑定」修改。程序在部署目录的 `bindings.json` 保存映射和 UDP 配置，并在重启后加载。

## 把刚体转发给 PX4

展开绑定表单里的「MAVLink / PX4」，启用 UDP 转发，填写飞控 IP 和飞控 MAVLink 实例的 **本地监听端口**，可在 PX4 的 `mavlink status` 中查看。System ID 和 Component ID 默认是 `245` 和 `197`。可设置 1–400 Hz 的 MAVLink 位姿最大频率，默认 400 Hz。服务只发送新的 VRPN 姿态，不重复发送旧帧；如果上游低于设定频率，下游跟随上游。每个 IP 和端口只绑定一个刚体，避免飞控混用多套姿态。

按现场标定选择 Avatar 的长度单位、场地坐标和刚体坐标。当前 Avatar 配置使用毫米。场地坐标选择 `NED` 或 `ENU` 时输出 NED，其余选项输出局部 FRD。刚体坐标转换到机体 FRD。姿态转换假定刚体原点和轴定义已与飞控使用的机体参考点对齐。有额外安装角或偏移时，可在自己的中间件内完成变换后调用下方组件。

UDP 发送由 C++ 的 VRPN 接收线程逐帧触发，并按绑定中设置的最大频率限流。位姿发送频率和上游 VRPN 频率在网页中实时显示，使用最近一秒成功接收或发送的帧计算。发送链路包含 MAVLink 2 `ODOMETRY`、每秒一次 `HEARTBEAT` 和对飞控 `TIMESYNC` 请求的响应。位姿使用转发器接收到帧的 Unix 微秒时间，速度与协方差标为未知。断流后位姿频率会降为 0，只保留链路维护报文。「下游绑定」表显示本机 UDP 发送结果及从配置的飞控 IP、端口收到的有效 MAVLink 回包。三秒内收到 `HEARTBEAT` 显示「PX4 心跳在线」，收到其他有效消息显示「已收到飞控回包」，只发送成功显示「UDP 已发送，等待飞控回包」。发送成功只确认数据已交给本机 UDP 栈，收不到回包时转发器不能确认远端已收到。飞控可在 PX4 控制台使用 `listener vehicle_visual_odometry` 核对位置、轴方向和姿态。EKF2 的融合开关和延时参数由飞控侧设置。

## 在其他 C++ 工程复用

服务提供两个独立的 C++ 接口。可以通过现有 JSON 或 SSE 接口按别名取原始 VRPN 姿态，也可以通过 `mocap::vrpn` 的 `read_vrpn()` 直接订阅 VRPN。中间件完成滤波、坐标对齐或偏移补偿后，使用 `mocap::mavlink` 发送处理好的位姿。只需要发送库时，可在引入子目录前将 CMake 选项 `MOCAP_BUILD_RELAY` 设为 `OFF`。

```cmake
add_subdirectory(path/to/mocap-relay)
target_link_libraries(my_middleware PRIVATE mocap::mavlink)
# 直接订阅 VRPN 时，在 MOCAP_BUILD_RELAY 为 ON 的情况下也链接 mocap::vrpn。
```

```cpp
#include "mavlink_udp.hpp"
#include <chrono>

mocap::MavlinkUdpSender sender("192.168.31.100", 14580);

// 在中间件的循环中持续调用 service()，每次得到有效姿态时发送一次。
sender.service();
auto timestamp_us = std::chrono::duration_cast<std::chrono::microseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
mocap::Px4Pose pose{static_cast<std::uint64_t>(timestamp_us),
                    {1.0, 2.0, -0.3}, {1.0, 0.0, 0.0, 0.0}};
bool sent = sender.send_pose(pose);
```

`Px4Pose` 使用米和机体 FRD 到场地坐标的 WXYZ 四元数，默认场地为局部 FRD。若中间件仍持有 VRPN 原始 XYZ 和 XYZW，可调用 `mocap::to_px4_pose()` 做内置转换。构造 `MavlinkUdpSender` 时可传第五个参数设置最大位姿频率，省略或传 0 表示不限制。`send_pose()` 的返回值表示本地 UDP 发送是否成功。`link_status().odometry_rate_hz` 返回最近一秒的实际成功发送频率。应当为同一飞控选用一个姿态来源。

## 在新环境部署

需要 Ubuntu 22.04 或兼容的 WSL 环境，以及 CMake、C++17 编译器和 Make。以下命令在 WSL 中执行，从已检出的仓库根目录开始。

```bash
sudo apt-get update
sudo apt-get install -y cmake g++ make ca-certificates
bash build-relay.sh
install -m 0755 .build/mocap-relay ./mocap-relay
```

构建脚本首次运行会从 GitHub 下载固定版本的 VRPN、MAVLink 头文件和 HTTP、JSON 依赖。部署程序是单个 C++ 可执行文件，启动时从工作目录读取 `index.html`。

可以先在前台启动，检查 Avatar 连接和网页。

```bash
./mocap-relay --listen 0.0.0.0 --port 8080 \
  --source 192.168.31.23:3883 --source 127.0.0.1:3883
```

`--source` 可重复传入，按出现顺序尝试。用 `--bindings /path/to/bindings.json` 可以指定绑定文件，父目录需要已存在且可写。

要后台运行，先退出前台进程。仓库的 `mocap-relay.service` 对应当前部署，运行用户为 `teleai`，程序目录为 `/home/teleai/mocap-relay`。如部署到其他账户或目录，先调整服务文件中的 `User`、`WorkingDirectory` 和 `ExecStart`。在已启用 systemd 的 WSL 中执行以下命令。

```bash
sudo install -m 0644 mocap-relay.service /etc/systemd/system/mocap-relay.service
sudo systemctl daemon-reload
sudo systemctl enable --now mocap-relay.service
systemctl status mocap-relay
```

## 下游接口

所有接口与网页共用 8080 端口。局域网内能访问服务的客户端可以通过网页或 API 修改绑定。

| 方法与路径 | 用途 |
| --- | --- |
| `GET /api/v1/poses` | 按别名返回全部已绑定刚体的最新姿态 |
| `GET /api/v1/poses/<别名>` | 返回单个别名及其最新姿态。别名不存在时返回 HTTP 404 |
| `GET /api/v1/stream` | SSE 实时推送。每条 `data:` 的 JSON 结构与 `/api/v1/poses` 一致 |
| `GET /api/v1/state` | 返回上游连接、已发现的刚体、绑定状态及按别名组织的 `mavlink` 配置 |
| `PUT /api/v1/bindings/<别名>` | 创建或替换绑定。请求体包含 `tracker` 和 `sensor`，并可附带 `mavlink` 对象。传 `"mavlink": null` 可关闭 UDP，省略则保留既有 UDP 配置 |
| `DELETE /api/v1/bindings/<别名>` | 删除指定别名 |

```bash
curl -fsS 'http://192.168.31.23:8080/api/v1/state'
curl -fsS 'http://192.168.31.23:8080/api/v1/poses/robot_base'
curl -N 'http://192.168.31.23:8080/api/v1/stream'
```

单个别名的正常响应示例，Tracker 和传感器编号以现场数据为准。

```json
{
  "alias": "robot_base",
  "tracker": "MCAvatar",
  "sensor": 0,
  "status": "live",
  "pose": {
    "timestamp_us": 1796112137490871,
    "received_at_us": 1796112137491313,
    "position": [1.25, 2.5, -3.75],
    "quaternion": [0.0, 0.0, 0.0, 1.0]
  }
}
```

- `tracker` 和 `sensor` 共同标识刚体。别名使用 1 至 64 个英文字母、数字、点、下划线或短横线，并以字母或数字开头。
- `position` 为 `[x,y,z]`，`quaternion` 为 `[x,y,z,w]`。转发沿用 Avatar 的坐标系和长度单位。
- `timestamp_us` 是 VRPN 消息时间戳，`received_at_us` 是服务接收时的 Unix 时间戳。两者均以微秒表示。
- `live` 表示当前连接有新鲜数据。尚未收到该刚体的姿态时为 `waiting`，断开连接或超过一秒未更新时为 `stale`。下游接口在这两种状态下返回 `pose: null`，监看页会保留已收到的最后一帧供参考。
- SSE 在收到新的已绑定姿态时推送最新快照，上限为 400 Hz。同一 2.5 毫秒推送间隔内的多帧合并为最新姿态。JSON 接口按请求返回缓存，网页约每 200 毫秒刷新一次。
- `/api/v1/state.bodies[].frequency_hz` 是各刚体上游 VRPN 频率。`/api/v1/state.mavlink_status.<别名>` 提供 `configured_rate_hz`、实际 `odometry_rate_hz`、本地 UDP 发送状态、回包计数和最近回包延时。

## 运维与排查

```bash
systemctl status mocap-relay
journalctl -u mocap-relay -f
sudo systemctl restart mocap-relay
```

- 页面显示「已连接 · 等待姿态」时，VRPN 握手已完成。确认 Avatar 的 `VRPN Streaming` 已启用 `Enable Vrpn` 和 `Bodies`，并且当前场景正在输出刚体。需要原始刚体时，确保 `Retarget` 处于关闭状态。
- 页面显示「正在重连」时，查看 `/api/v1/state` 的 `source.configured` 和 `source.endpoint`，分别确认首选地址和当前尝试或已连接的地址。
- 修改 C++ 后，运行 `bash build-relay.sh`，更新部署目录内的 `mocap-relay` 再重启服务。迁移部署时，备份 `bindings.json` 以保留现场别名和 UDP 路由。
