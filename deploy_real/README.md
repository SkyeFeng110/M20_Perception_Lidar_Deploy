# M20 真机部署

本目录整理截至 **2026-12-01** 的 1515 真机部署源码：**70395 FlatReach、共同 ROI 配准、总计 2 秒感知宽限、前推满杆 1.5 m/s、R1 趴下/起立/阻尼状态 double 计时修复**。所有补丁已合并到源码，不需要先恢复旧发布目录再逐个打补丁。

AOS 执行策略推理与关节控制；GOS 执行 LiDAR 解码、QoS 适配、LIO、配准和地形提取。NX 在此链路中只作为可选 SSH 跳板。

## 目录与环境

| 目录 | 用途 |
| --- | --- |
| `aos/src/M20_sdk_deploy/` | 当前控制器、手柄、状态机、FlatReach 执行契约与 C++ 检查 |
| `aos/src/drdds/` | DDS 消息源码，在目标 AOS 重新生成 |
| `aos/policy/` | 70395 checkpoint、ONNX、原训练 YAML、自定义动作参考、执行参数头与导出证明 |
| `aos/tools/deploy_cpp/` | 原生 supervisor 与只读硬件预检源码 |
| `gos/runtime/source/` | 当前配准、平地扫描、地形提取与发送源码 |
| `gos/runtime/*.json`、`gos/stage/` | 感知参数、DDS 配置和 LIO 运行依赖 |
| `gos/messages/`、`gos/native_tools/` | GOS 自定义消息和原生 supervisor 源码 |
| `sensors/aos/`、`sensors/gos/` | AOS 原始 UDP 转发；GOS 本地解码与 QoS 适配 |
| `config/boards.json` | 板端串号、MAC、网络接口、LiDAR 地址 |
| `tools/`、`tests/` | 构建、检查、启动与无电机回归测试 |
| `docs/` | 当前行为、已知边界及少量最终版本来源记录 |
| `artifacts/` | 构建/预检/运行记录，自动生成并由 Git 忽略 |

板端环境沿用 **aarch64、Ubuntu 20.04、ROS 2 Foxy、Python 3.8+、C++17、CMake ≥3.16**。需要 `g++`、`aarch64-linux-gnu-g++`、`make`、`tmux`、`iproute2`、`util-linux`、OpenSSL/libxml2，以及 ROS 的 `ament_cmake`、`rclcpp`、`std_msgs`、`sensor_msgs`、`nav_msgs`、`geometry_msgs`、`rosidl_default_generators`、`rmw_fastrtps_cpp` 和 `libeigen3-dev`。

迁移前在 PC 检查源码快照：

```bash
# 在仓库根目录
python3 tools/check_integrity.py
python3 -m pip install -r deploy_real/requirements.txt
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 \
  python3 deploy_real/tools/check_model.py
```

PC 的 Torch/ONNX 检查依赖无需安装到板端；板端运行通过原生 ONNX Runtime。随仓库保留 ARM ONNX Runtime、LiDAR 驱动/时间戳保护库和 LIO 动态库；后两类缺少完整源码，需保持对应系统 ABI，见 [第三方与二进制依赖](../THIRD_PARTY.md)。

## 迁移配置和复制

检查 `config/boards.json`，当前默认是 1515。迁移到另一台机器人时修改**实际串号、MAC、IP 和接口名**，同时核对 `aos/gos_transport.xml`、`gos/runtime/sender_udp_only.xml`、`gos/stage/*.xml` 的网卡白名单，以及 `gos/stage/lio_release/gos_lio.yaml`、传感器配置中的物理外参。资源分配沿用 8 核 RK3588，AOS 控制使用 CPU 6/7，GOS 角色使用 CPU 4–7；不同硬件须核对源码/资源配置。

将**整个 `deploy_real/` 目录**复制到 AOS 和 GOS 的新位置，例如 `/home/user/M20_Perception_Lidar_Deploy/deploy_real`，保持内部结构。两个板端各自从源码构建，不复制另一板的 build/install。可用 Git clone、scp 或 rsync；不要在正在运行的发布目录上覆盖文件。

当前已知 SSH 路径示例（地址在新机器人上应替换）：

```bash
ssh -o HostKeyAlias=10.21.31.103 user@10.21.41.1
ssh -o 'ProxyCommand=ssh -o HostKeyAlias=10.21.31.103 -W %h:%p user@10.21.41.1' user@10.21.31.104
```

## 板端构建

先结束已有自定义控制/感知会话，在维护窗口构建。以下命令均在对应板端的 `deploy_real/` 内执行；串号和 MAC 不匹配会拒绝执行。

```bash
# AOS 板
bash tools/build_aos.sh

# GOS 板
bash tools/build_gos.sh
```

构建脚本依次生成消息库、控制/感知程序与 supervisor，并运行真实生产头文件和禁用硬件工厂的无电机测试。AOS 包括 70395 数值执行、动作历史、2 秒宽限/平地租约、故障恢复、手柄映射和 R1 绝对时间回归；GOS 包括共同 ROI、重叠、移动与恢复回归。编译按单任务、每个编译器 4 GiB 地址空间限制执行，需要足够空闲内存及磁盘。

成功后生成 `aos|gos/RELEASE_SHA256SUMS`、本次构建状态和 `artifacts/*_no_motor/validation.log`。构建不会启动关节控制器。源码变动后重新构建，不手工将构建状态改成成功。

## 启动感知与控制

两个板均先进入板端 root tmux。在当前目录执行 `sudo -H tmux new -s m20_deploy`，进入后仍定位到 `deploy_real/`；下面命令需要在该 root tmux 内执行。已有厂商 SDK 服务保持原配置。

```bash
# 1. AOS：将前激光的原始 UDP 载荷转发给 GOS。
python3 tools/perception.py aos

# 2. GOS：启动本地解码、QoS 适配、LIO、registration、reader 和 sender。
python3 tools/perception.py gos

# 3. AOS：只读实时检查，不发布关节命令。
bash tools/aos.sh aos-preflight

# 4. AOS：现场正式启动，保留原 supervisor 的交互与互斥逻辑。
bash tools/aos.sh aos-run
```

第 1、2 步会生成 `m20_raw`、`m20_front`、`m20_qos`、`m20_gos` 对应后台 tmux 会话，日志保存在 `artifacts/`。用 `tmux attach -t m20_gos` 查看 GOS；`artifacts/perception_session.json` 指向本次感知输出目录。后台会话创建成功仅说明已提交启动，仍须检查日志和 AOS 实时预检。

`aos-run` 要求板端 root 交互终端、tmux、单控制器锁、厂商进程身份、手柄和实时地形检查，并由现场人员输入 `SDK_READY`、`AOS_RUN`。保留这些原程序已有要求。启动后先确认手柄零位；原使能顺序为 **R2 → L1 起立 → 站稳后 L2 运控**，R1 趴下。感知超期故障锁存后，需要恢复新鲜数据并通过显式 R2 复位和使能流程。

被动地形采样示例（在 ROS Foxy 环境中）：

```bash
python3 tools/probe_perception_chain.py --domain 0 --seconds 20 --output /tmp/m20_chain.json
```

## 停止与重新构建

在 AOS 控制程序所在的 tmux 前台按 **Ctrl+C**，等待退出。感知会话分别通过 `tmux attach -t m20_gos`、`m20_front`、`m20_qos`、`m20_raw` 进入并按 Ctrl+C。GOS supervisor 会停止它启动的子进程；不要仅关闭 SSH 窗口或同时运行第二份自定义控制器。

重新启动前检查旧会话确已结束。启动脚本会拒绝已经存在的传感器 helper 或 GOS worker。构建和重新启动不会自动替换机器人既有发布入口。

## 版本行为与验证边界

当前目标为前推满杆 **1.5 m/s**、半杆 **0.75 m/s**，侧移限幅 0.5 m/s，偏航限幅 0.6 rad/s。地形正常新鲜度 **0.3 秒**；短时丢失可用最近真实 6D 地形继续推理，但从该帧原始采集时间起**总计最多 2 秒**，重复/无效包不续期。平地扫描仍独立按 0.3 秒租约失效。配准共同 ROI 覆盖至少 80%，残差 P95 上限 0.5 m。

70395 模型虽与 MuJoCo 默认 50798 同为 63D→16D，但使用专门的 FlatReachPositionAction、执行后动作历史与平地扫描逻辑，不能直接把 ONNX 或 checkpoint 换进旧模型的执行器。

本次完成的是本地复制、源码整合与离线验证。**整理后的目录尚未在 ARM 两板重新构建，也未启动实机或做行走/R1 物理验收。** 原部署记录只是来源证据，不是新目录的运行证明。当前分支仍存在旧关节 Guard 等历史模块未迁入的差异，见 [行为和已知边界](docs/BEHAVIOR.md) 与 [历史修复审计](docs/provenance/HISTORICAL_FIX_AUDIT.md)。
