# Bench 七轴接口

## 只运行本机模拟器

在仓库根目录执行以下命令。使用现有 Rust / Tauri 构建环境，无需启动 Vite、桌面窗口或串口服务。

```sh
cd src-tauri
cargo build --locked
./target/debug/unitree-r17a-controller --bench-sim 8188
```

进程只监听 IPv4 回环地址。端口设为 0 时由系统分配，启动时打印地址。模拟器只提供 Bench 接口和模型文件，无需令牌。使用右臂 URDF、零关节角初值和可配置的圆柱永磁体中心作为 TCP。模拟状态按单调时钟采样，包含五次时间曲线和租约到期中断，不模拟电机、惯性、碰撞、通信延迟或实际跟踪误差。

## 磁心工具

仿真初值由 [bench-magnet.json](../resources/bench-magnet.json) 提供。示例圆柱直径 30 mm、长 30 mm，按 Link7 网格的 −Y 端面约 −47.736 mm、磁体贴面且同轴的假设，将中心放在 [0, −62.736, 0] mm。磁化正向示例为 TCP 的 +Y。尺寸与偏移独立设置，改变长度不会自动移动磁心。红色端面朝磁化正向，蓝色朝反向。

在仿真空闲时取得写入权后，可向 `POST /v1/bench/magnet` 写入整份工具参数。更新后释放写入权。设置保存在模拟器工作目录的 `bench-magnet.local.json`，也可通过 `UNITREE_SIM_TOOL` 指向其他文件。

```json
{
  "center_link7_m": [0, -0.062736, 0],
  "magnet": {"diameter_m": 0.03, "length_m": 0.03, "axis_tcp": [0, 1, 0]}
}
```

实机从未标定磁心的状态开始。连接后在桌面「设置 TCP」勾选「永磁体中心作为 TCP」，填写 Link7 原点到磁心的实测 XYZ、TCP 相对 Link7 的旋转、直径、长度和 TCP 系磁化方向。负载质量与质心单独设置。每侧保存上一次应用值，重新连接时请检查后应用。实机拒绝模拟器的磁体写入接口。通用工具仍支持无磁体的 TCP。

## 连接桌面控制器

实机使用 `http://127.0.0.1:8177/v1/bench`。所有请求都沿用桌面应用的 `Authorization: Bearer <token>` 和 Origin 检查，令牌见“接口”页。使用当前连接的左右臂模型和工具变换。连接、配置、使能仍由原有控制器负责。原控制端释放控制权后，Bench 客户端才能取得控制权。Bench 不自动连接、使能、断开或改变工具配置。宿主停止仍可打断 Bench 动作。

## 请求与结果

所有路径均相对于 `/v1/bench`，POST 使用 `Content-Type: application/json`。表中写请求必须带非空的 `X-Bench-Client`，每个写客户端选一个唯一值并保持不变。

| 请求 | 写请求 | JSON 请求体 | 成功响应 |
| --- | --- | --- | --- |
| GET /state | 否 | 无 | 几何数据、`side`、`simulation`、`source`、`id`、`moving`、`error` |
| POST /magnet | 是，仅模拟器 | 见磁心工具 | `{}` |
| POST /preview | 否 | 下述单点或分段目标 | 几何数据 |
| POST /control | 是 | `{"action":"acquire"}`、`{"action":"renew"}` 或 `{"action":"release"}` | `{}` |
| POST /move | 是 | `positions` 或 `tcp` 二选一，另加有限正数 `duration_s` | 受理后立即返回 `{"id":"…"}` |
| POST /stop | 是 | `{}` | 确认停止后返回 `{}` |

- 取得控制权后每 2 秒续租一次，包括长动作和等待停止期间。5 秒未续租或主动释放会取消未完成动作，实机走原有减速保持流程。普通桌面租约仍为 2.5 秒。正在执行时再次提交动作会返回 409，不替换原动作。
- `id` 初始为 null，之后保留最近一次受理的 Bench 动作 ID。轮询到 ID 匹配、`moving:false` 且 `error:null` 才表示成功。动作失败、取消或中断有字符串 `error`。停止成功和被取消的原动作分别判定。实机的 `moving` 也反映其他控制端的活动和减速。
- `source` 在模拟器为 `simulator`，实机为 `feedback`。实机只返回七轴完整且不超过 200 ms 的反馈。缺失时返回 503，保留动作 ID 和错误信息。请求错误使用非 2xx JSON，含 `code` 和 `message`。认证失败为 401，控制权冲突为 409。
- 模拟器按请求时长执行。实机把时长当作下限，沿用现有速度、加速度和 jerk 限制。关节动作等待目标误差不超过 0.01 rad，TCP 动作沿用 1 mm 和 1° 到达容差。两者都要求静止发送后的七轴反馈，速度绝对值不超过 0.01 rad/s。规划时长结束后再等 5 秒仍未到达会报告失败。
- 实机停止需要控制器完成减速，在当前控制周期序列中发出静止指令，并收到更新的七轴静止反馈。无法确认、设备故障、状态被替换或等待超过 5 秒时返回错误。停止不解除使能。

## 加载原始模型

模拟器与桌面控制器都提供同一组只读文件，无需运动租约。桌面控制器仍要求每次请求附带 Bearer。文件来自仓库的 [resources/models](../resources/models/README.md)，编译时按固定路径嵌入。两侧分别使用自己的 URDF 和原始网格。

| GET 路径 | 响应类型 |
| --- | --- |
| `/v1/bench/models/manifest.json` | `application/json` |
| `/v1/bench/models/{side}/robot.urdf` | `application/xml` |
| `/v1/bench/models/{side}/meshes/{file}` | `model/stl` |

读取 `state.side`（`left` 或 `right`），再将 `/v1/bench` 加在 `manifest.sides[side].urdf` 前面。例如，右臂文件为 `/v1/bench/models/right/robot.urdf`。URDF 内的 `meshes/…` 由加载器相对该文件解析。代理应保留路径和大小写。可用文件为 `base_link.STL` 和 `Link1.STL` 至 `Link7.STL`，其余文件返回 404。清单中的 `joint_names` 与 `positions` 逐项对应；切换臂侧时重新加载模型。

## 几何数据与同步预览

`positions` 按 J1 至 J7 排列，单位 rad。`tcp.translation` 为基座坐标系的 xyz，单位 m。`tcp.rotation` 为单位四元数 xyzw。`links` 为 9 个基座坐标系的 xyz 米坐标，依次对应基座原点、7 个关节原点和 TCP。第七关节和未偏移的 TCP 可重合。

状态与预览都返回工具在 Link7 中的位姿 `tcp_transform` 和可选的 `magnet`。有磁体时，`tcp.translation` 已是磁心的基座位置，正逆解和笛卡尔轨迹均使用这一点。只改旋转即可绕磁心转动。磁化方向在基座中等于用 `tcp.rotation` 旋转 `magnet.axis_tcp`。无磁体时 `magnet` 为 null。

预览始终返回 `{positions,tcp,links}`，不提交运动。单点传 `{"positions":[0,0,0,0,0,0,0]}` 可求 FK，传 `{"tcp":…}` 可从当前构型求局部 IK。分段预览同时传入两组关节角、路径比例和模式。

```json
{
  "from": [0, 0, 0, 0, 0, 0, 0],
  "positions": [0.1, 0.1, 0, 0.1, 0, 0, 0],
  "fraction": 0.5,
  "mode": "linear"
}
```

`fraction` 属于 [0, 1]，表示几何路径比例，直接使用该比例，不再套时间曲线。0 和 1 精确返回提供的端点关节角。`joint` 对各轴线性插值。`linear` 对两端 FK 所得 TCP 作直线平移和最短弧旋转，再以关节插值为初值求 IK。下发直线段时把预览返回的 `tcp` 与 `duration_s` 交给 move。只发送 `positions` 会执行关节空间运动。

七轴存在冗余，同一 TCP 可对应不同关节构型。局部 IK 可能不收敛，单点可解也不保证整段可执行。预览不检查现场障碍物。不要用固定睡眠时长推断实机动作结束。

## 限位与离线回归

- TCP 规划沿用控制器的 `continuation_bounds`。以动作起始构型和对应臂的 URDF 计算各轴范围，已在标称范围外的关节可以向内返回，不能继续向外越界。模拟器和预览固定使用段起点计算该范围。实机以最近发送的参考为起点，还会执行发送检查。
- 右臂模型的 J2 和 J4 下限均为 0 rad。七轴全零时，一些方向的 TCP 点动受限。直线中间采样先求精确 IK，触及边界无法继续改善时，只有满足控制器参考容差（平移 0.4 mm、旋转 0.4°）才接受有界解，返回该解的实际 FK。单点 IK 与模拟器 TCP 终点仍要求精确收敛。
- 直接关节目标与原控制器一样接受有限角度，不把 URDF 标称零位当成安装后的硬限位。模拟器不验证物理挡块、驱动器范围和负载能力，也不按实机动态限制延长时长。
- 零位回归可令 J1 目标为 0.06 rad，其余为零，求出目标 TCP 后以 0.6 秒提交直线动作。做六个基座轴双向点动回归时，可用模拟起点 `[0.3,0.7,1.1,0.9,-0.4,0.2,-0.3]`，分别作 ±1 mm 平移或 ±0.01 rad 旋转。这些数值供离线测试使用。

## 模拟器调用示例

下例只访问上面启动的无密钥模拟器。将动作响应中的 ID 与后续状态核对。

```sh
base=http://127.0.0.1:8188/v1/bench
curl -sS "$base/state"
curl -sS "$base/preview" --json '{"from":[0,0,0,0,0,0,0],"positions":[0.1,0.1,0,0.1,0,0,0],"mode":"linear","fraction":0.5}'
curl -sS -H 'X-Bench-Client: example' "$base/control" --json '{"action":"acquire"}'
curl -sS -H 'X-Bench-Client: example' "$base/move" --json '{"positions":[0.1,0.1,0,0.1,0,0,0],"duration_s":2}'
curl -sS "$base/state"
curl -sS -H 'X-Bench-Client: example' "$base/stop" --json '{}'
curl -sS -H 'X-Bench-Client: example' "$base/control" --json '{"action":"release"}'
```

离线验证可在 `src-tauri` 运行 `cargo test --locked --lib bench::`。桌面接口测试使用内存中的协议板模拟器或未连接的控制器。
