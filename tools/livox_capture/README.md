# livox_capture

连接 Livox 雷达（目标设备：HAP / TX），按**指定时长**或**指定帧数**累积点云，写成一个 `binary` 格式的 PCD 文件。

只依赖已经编译好的 Livox SDK2，不引入 OpenCV / PCL / 任何第三方库，PCD 由 `std::ofstream` 直接写出。

---

## 1. 目录结构

```
tools/livox_capture/
├── CMakeLists.txt      # C++17，链接 livox_lidar_sdk_static.lib，POST_BUILD 复制 DLL
├── main.cpp            # 参数校验、采集主循环、Ctrl+C、退出码、汇总打印
├── cli.hpp / cli.cpp   # 命令行解析 + --help 文本
├── capture.hpp/.cpp    # SDK 回调（std::mutex 保护）、点云换算/过滤、SDK 配置生成
├── pcd_writer.hpp/.cpp # 26 字节定点记录的 binary PCD 写出
├── README.md
└── build/              # 编译目录（产物只放这里）
```

编译产物：

```
tools/livox_capture/build/Release/livox_capture.exe
tools/livox_capture/build/Release/livox_lidar_sdk_shared.dll   # POST_BUILD 自动复制
```

## 2. 编译

### 2.1 必须使用 CMake 3.x（如 VS 2022 自带 CMake）

Livox SDK2 的 `cmake_minimum_required(VERSION 3.0)` 不兼容 CMake 4.x。请使用 VS 2022 / Build Tools 自带的 CMake 3.x（示例变量 `$cmake`）：

### 2.2 配置 + 构建

在仓库根目录执行：

```powershell
$cmake = "<VS2022>\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe"

# 配置（VS2022 x64 生成器）
& $cmake -S tools/livox_capture -B tools/livox_capture/build -G "Visual Studio 17 2022" -A x64

# 构建 Release
& $cmake --build tools/livox_capture/build --config Release
```

SDK 路径在 `CMakeLists.txt` 里默认指向 `../../sdk/Livox-SDK2`，需要时可用
`-DLIVOX_SDK_ROOT=<SDK 根目录>` 覆盖。配置阶段会检查下面 4 个文件是否存在，缺一个就直接
`FATAL_ERROR`（避免链接期才报一堆莫名其妙的错）：

- `sdk/Livox-SDK2/include/livox_lidar_api.h`
- `sdk/Livox-SDK2/include/livox_lidar_def.h`
- `sdk/Livox-SDK2/build/sdk_core/Release/livox_lidar_sdk_static.lib`
- `sdk/Livox-SDK2/build/sdk_core/Release/livox_lidar_sdk_shared.dll`

链接设置：

- 只链接 `livox_lidar_sdk_static.lib`（与 DLL 是同一套 API，静态链接不必再依赖 DLL）；
- Windows 额外链接 `ws2_32`、`iphlpapi`（SDK 的网络层用 `WSAStartup`/`bind`/`GetAdaptersInfo`）；
- `POST_BUILD` 用 `cmake -E copy_if_different` 把 `livox_lidar_sdk_shared.dll` 复制到 exe 同目录，
  方便日后切换成 shared 版本时直接可用。

## 3. 运行

```
livox_capture.exe --host-ip 192.168.1.50 --duration 2.0 --out cloud.pcd [--lidar-ip 192.168.1.99] [--min-range 0.5] [--verbose]
```

### 3.1 参数

| 参数 | 必填 | 默认 | 说明 |
| --- | --- | --- | --- |
| `--host-ip <ip>` | 是 | – | 本机在雷达所在网段的网卡 IP（点云发到这个地址），例如 `192.168.1.50` |
| `--duration <秒>` | 二选一 | – | 累积这么多秒后写盘退出。**计时从收到第一个点开始**，不含雷达发现耗时 |
| `--frames <n>` | 二选一 | – | 累积 n 帧后退出（`frame_cnt` 变化算新的一帧）；与 `--duration` 同时给出时先到者生效 |
| `--out <路径>` | 是 | – | 输出的 PCD 文件 |
| `--lidar-ip <ip>` | 否 | 不限制 | 只保留该 IP 的雷达数据。SDK 回调里的 `handle` 就是雷达 IP 的 `in_addr`，直接比对 |
| `--min-range <米>` | 否 | `0.5` | 过滤近处点（HAP 近处盲区 0.5 m）；`(0,0,0)` 无效点始终丢弃 |
| `--max-range <米>` | 否 | `0`（关闭） | 过滤远处点 |
| `--config <json>` | 否 | 自动生成 | 用现成的 SDK2 JSON 配置（例如 `sdk/Livox-SDK2/samples/livox_lidar_quick_start/hap_config.json`） |
| `--connect-timeout <秒>` | 否 | `10` | 这么久没发现雷达就报错退出 |
| `--idle-timeout <秒>` | 否 | `5` | 发现雷达后，这么久没有点云包就报错退出 |
| `--verbose` | 否 | 关 | 打印生成的 JSON 配置、每帧点数 |
| `-h`, `--help` | 否 | – | 打印帮助 |

不带 `--config` 时，工具会按 `--host-ip` 在临时目录生成一份配置（格式与 SDK 自带的
`hap_config.json` 一致），初始化完成后立即删除。有一处刻意的区别：**生成的配置不写
`multicast_ip`**，此时 SDK 会用 `kKeyLidarPointDataHostIpCfg` 把「单播到我这个 IP + 57000 端口」
下发给雷达，单机单雷达场景比组播更省事，不需要关心组播组和网卡选路。

### 3.2 退出码

| 退出码 | 含义 |
| --- | --- |
| `0` | 采集并写出 PCD 成功（Ctrl+C 提前结束、已有数据写盘也算 0） |
| `1` | 命令行非法 |
| `2` | `LivoxLidarSdkInit()` 失败（通常是 `--host-ip` 不是本机网卡地址） |
| `3` | `--connect-timeout` 内没发现雷达 |
| `4` | 发现了雷达但没收到点云（`--idle-timeout` 超时 / 一个点都没采到） |
| `5` | PCD 写文件失败 |

按 Ctrl+C 时信号处理函数只置一个 `std::atomic<bool>` 标志位，主循环下一轮（20 ms 内）跳出、
停掉 SDK 线程，然后**照常把已经采到的点写盘**，退出码 0。

### 3.3 典型输出

```
livox_capture: host-ip=192.168.1.50 lidar-ip=192.168.1.99 out=cloud.pcd
  duration=2.000 s  min-range=0.500 m max-range=off
[lidar] online: sn=3WEDJ... ip=192.168.1.99 dev_type=10 handle=0x6301A8C0
[frame] #1: 9600 points (kept)          <- 仅 --verbose 时逐帧打印
...
==== livox_capture summary ====
lidar sn         : 3WEDJ...
lidar ip         : 192.168.1.99
device type      : 10 (Industrial HAP)
lidar time type  : 1
sdk packets      : 200
frames           : 20
points kept      : 192000
points dropped   : 1530 (range) 210 (invalid) 0 (other lidar) 0 (unsupported)
points per frame : min 9500 / avg 9600.0 / max 9700
range            : [0.512, 42.318] m (min-range 0.500 m)
relative time t  : [0.000000, 1.999000] s
output           : cloud.pcd (4992150 bytes, 192000 points)
```

## 4. PCD 格式

`DATA binary`，每条记录 26 字节，字段顺序固定（`pcd_writer.hpp` 里有 `static_assert(sizeof(PcdPoint) == 26)`）：

```
FIELDS x y z intensity tag t
SIZE   4 4 4 4 2 8
TYPE   F F F F U F
COUNT  1 1 1 1 1 1
```

| 字段 | 类型 | 含义 |
| --- | --- | --- |
| `x`, `y`, `z` | float32 | **单位米**。SDK 原始数据是毫米（HAP 的 `kLivoxLidarCartesianCoordinateHighData`，`int32` mm），这里除以 1000 |
| `intensity` | float32 | 反射率 0~255，直接取 SDK 的 `reflectivity`（uint8） |
| `tag` | uint16 | 原始 `tag` 原样透传 |
| `t` | float64 | 该点相对**本次采集起点**的秒数，由 SDK 包时间戳算出，用于后续分帧/对齐 |

坐标系不做任何变换（雷达自身坐标系，不做外参、不做安装角补偿），需要对齐外参时请在读 PCD 之后做。

### 4.1 为什么必须用 SDK 时间戳

- `LivoxLidarEthernetPacket::timestamp[8]` 是雷达给出的**首个点的时间戳（纳秒，little-endian uint64）**，
  `time_interval` 的单位是 0.1 µs，所以包内第 i 个点：

  ```
  point_ns = packet_timestamp + i * time_interval * 100
  t        = (point_ns - 第一个被保留点的 point_ns) / 1e9
  ```

  这是雷达时钟域的绝对时间（时间同步打开时是 UTC 纳秒），才是点云能按时间顺序拼接、
  多帧对齐、和相机等其他传感器做时间对齐的依据。

- 本地 `std::chrono::steady_clock` 只能表示「这个包在我的程序里什么时候被处理」，它受
  UDP 排队、线程调度、网卡中断合并影响，抖动可以到毫秒级甚至更大，拿它当点时间会让
  扫描线错位。本工具里本地时钟**只用来**做两件事：`--duration` 计时和 `--idle-timeout` 看门狗。

- 采集结束时会打印 `lidar time type`：`0` 表示雷达没做时间同步（时间戳是开机后的相对纳秒），
  此时 `t` 仍然是可靠的**相对**时间，但绝对时间无意义；`1` 表示 PPS 同步。

- 若雷达侧开了「时间过滤特殊模式」（`SetLivoxLidarTimeFilterMode(..., kLivoxLidarTimeFilterSpec)`），
  时间戳可能倒退，此时 `t` 可能出现负值或抖动，工具不会篡改它，汇总里打印的是 `[最小值, 最大值]`。

### 4.2 内存

点云在写盘前全部放在内存里（每条 26 字节）。HAP 在 100k 点/秒、`--duration 2` 时约 20 万点 ≈ 5 MB；
长时间采集请按 `点数 × 26 字节` 估算内存（1 小时 ≈ 9.4 GB，请务必缩短时长或分段采集）。

## 5. 连不上雷达时的排查顺序

按这个顺序查，基本能定位到具体是哪一层的问题：

1. **先 ping**

   ```powershell
   ping 192.168.1.99
   ```

   - 不通 → 先解决物理链路/供电/网线/交换机，别急着看软件。
   - 通但丢包 → 网线、水晶头、供电、网卡节能设置（"允许计算机关闭此设备以节约电源"要关掉）。

2. **确认 `--host-ip` 是本机真实地址，且在雷达同一网段**

   ```powershell
   ipconfig
   ```

   雷达所在局域网为 `192.168.1.0/24`，需填入本机在该网段的真实网卡 IP（或留空 `.env` 的 `HOST_IP` 由 Python 端自动探测）。
   这一步经常被忽略：**Livox SDK 会把 UDP socket 绑定到 `--host-ip`，这个地址不在本机网卡上，
   `LivoxLidarSdkInit()` 会直接失败（退出码 2）**，而不是"等一会儿没数据"。

   如果有多张网卡，还要注意**路由劫持**：若存在绑在其它（已断开的）网卡上的
   `192.168.1.99/32` 主机路由，最长前缀匹配会把发往雷达的包塞进那张断开的网卡，
   表现为"上电了但发现不到设备"。用 `Get-NetRoute -DestinationPrefix 192.168.1.99/32`
   查一下，有就 `Remove-NetRoute` 删掉（需要管理员）。

3. **用 LivoxViewer2 验证**

   同一个主机 IP、同一根网线，用官方 LivoxViewer2 连一次：

   - Viewer 也连不上 → 问题在雷达/网络/固件，不在本工具；
   - Viewer 能连上、本工具不行 → 看本工具打印的 `[lidar] online: ... dev_type=N`：
     - 根本没打印 → SDK 没发现雷达（检测包被防火墙拦了，或 `--host-ip` 不在同一网段）；
     - `dev_type` 不是 10 → 见下面第 5 条。

4. **端口 / 防火墙**

   Livox SDK2 侦听 UDP `65000`（设备发现）、`56000`（命令）、`57000`（点云）、`58000`（IMU）、
   `59000`（日志）。Windows 防火墙、杀毒软件、VPN（包括 Tailscale 之类的虚拟网卡）都可能拦掉
   入站广播/单播。临时关掉防火墙试一次，确认后再按端口放行。同一台机器上只能有一个程序占用
   这些端口（LivoxViewer2 开着时本工具可能抢不到端口）。

5. **设备类型 / 固件**

   目标雷达是 HAP（TX），枚举值 `kLivoxLidarTypeHAP = 15`。需要注意：本仓库这份 SDK2（v1.2.5）
   的 JSON 配置解析器只认 `"HAP"` 这个 key，并把它映射成 `kLivoxLidarTypeIndustrialHAP`（**10**），
   而且 SDK 内部只有针对 10 的命令处理器。如果雷达自报 `dev_type=15`，SDK 会因为
   "配置里没有这个设备类型"而不会给这颗雷达建立数据/命令通道（工具这边看得见的现象就是：
   退出码 3/4，且控制台完全看不到点云）。所以：

   - 用 `--verbose` 看 `[lidar] online` 那一行的 `dev_type`；
   - 若确认是 15，需要换用支持 HAP(TX) 的 SDK 版本（或让雷达固件自报 10），这不是本工具能修的；
   - 也可以 `--config` 直接喂 SDK 自带的 `hap_config.json` 做交叉验证，排除"配置生成"这一环。

## 6. 已知限制

- 已在 Livox HAP TX（`dev_type=10` Industrial HAP）实机完成多轮采集验证。
- 只做了单雷达（或同网段多雷达按 `--lidar-ip` 二选一）；没有做多雷达外参合并。
- HAP 双回波模式（`kLivoxLidarDoubleEchoData`）会把一次回波的两个 echo 都写成两个点（`tag` 各自透传），
  不做去重；本工具不会主动切换雷达的回波/点云类型，跟随雷达当前设置。
- 球坐标数据（`kLivoxLidarSphericalCoordinateData`）按 Livox 标准公式转换，HAP 默认不会走这条分支。
- 点云全部缓存在内存，没有做流式写盘；超长时间采集要注意内存。
