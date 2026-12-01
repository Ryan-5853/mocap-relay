# Avatar 动捕转发

在 WSL 中接收 CMAvatar 的 VRPN 刚体姿态，通过网页查看数据，并用固定别名给下游提供 JSON 和 SSE 接口。更换别名绑定的刚体后，下游可以继续使用同一个 URL，已连接的 SSE 客户端也会收到新绑定。

## 访问现有服务

- 局域网页面 [动捕转发](http://192.168.31.23:8080/)
- 服务器本机（Windows 或 WSL）使用 `http://127.0.0.1:8080/`
- VRPN 首选地址为 `192.168.31.23:3883`。无法建立 VRPN 连接时，服务会尝试 `127.0.0.1:3883`，连接同一台 Windows 主机上的 CMAvatar。连接中断后会自动重试。

在「刚体监看」查看 Tracker 名称、传感器编号、XYZ 位置、XYZW 四元数和最近接收时间。在「下游绑定」输入别名（例如 `robot_base`），选中刚体并保存。已有别名可用「换绑」修改。程序在部署目录的 `bindings.json` 保存映射，并在重启后加载。

## 在新环境部署

需要 Ubuntu 22.04 或兼容的 WSL 环境，以及 Python 3.10+、Git、CMake、C++17 编译器和 Make。以下命令在 WSL 中执行，从已检出的仓库根目录开始。

```bash
sudo apt-get update
sudo apt-get install -y python3 git cmake g++ make
bash build-reader.sh
```

构建脚本首次运行会从 GitHub 获取固定版本的 VRPN 07.36，并生成本地可执行文件 `vrpn-reader`。Python 网页服务使用标准库。

可以先在前台启动，检查 Avatar 连接和网页。

```bash
python3 relay.py --listen 0.0.0.0 --port 8080 \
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
| `GET /api/v1/state` | 返回上游连接、已发现的刚体和绑定状态 |
| `PUT /api/v1/bindings/<别名>` | 创建或替换绑定。请求体为 `{"tracker":"MCAvatar","sensor":0}`，值来自监看页或 `/state` |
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
- SSE 按变化推送最新快照，上限约为每秒 60 次。

## 运维与排查

```bash
systemctl status mocap-relay
journalctl -u mocap-relay -f
sudo systemctl restart mocap-relay
```

- 页面显示「已连接 · 等待姿态」时，VRPN 握手已完成。确认 Avatar 的 `VRPN Streaming` 已启用 `Enable Vrpn` 和 `Bodies`，并且当前场景正在输出刚体。需要原始刚体时，确保 `Retarget` 处于关闭状态。
- 页面显示「正在重连」时，查看 `/api/v1/state` 的 `source.configured` 和 `source.endpoint`，分别确认首选地址和当前尝试或已连接的地址。
- 修改 C++ 读取器后，运行 `bash build-reader.sh` 再重启服务。迁移部署时，单独备份 `bindings.json` 以保留现场别名。
