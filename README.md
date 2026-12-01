# M20 激光感知强化学习部署

> [English](#m20-perception-and-reinforcement-learning-deployment)

从 `mujoco_validation/` 整理的独立迁移仓库，整理日期：2026-12-01。完整运行资源随仓库保存，入口使用相对目录定位，无需原训练工程。

| 目录 | 内容 | 使用说明 |
| --- | --- | --- |
| `deploy_mujoco/` | MuJoCo 验证程序、M20 MJCF/网格、地形、50798 checkpoint 与原始 YAML | [MuJoCo 部署](deploy_mujoco/README.md) |
| `deploy_real/` | 70395 真机控制源码、GOS 感知、LiDAR 数据链、ONNX/训练配置、板端构建及启动工具 | [真机部署](deploy_real/README.md) |
| `tools/` | 整体完整性检查与 PC 离线验证 | 见下文 |
| `SOURCE_MANIFEST.json` | 整理文件的来源、原始哈希和整理后哈希 | 来源追溯 |
| `SHA256SUMS` | 发布快照文件校验清单 | 迁移后核对 |
| `VALIDATION.md` | 本次实际检查结果与验证范围 | [验证记录](VALIDATION.md) |

两套程序的 Actor 均为 **63 输入 → 16 输出**。MuJoCo 保留原程序默认的 **50798**；真机采用截至整理时最新的 **70395 FlatReach + 共同 ROI + 2 秒宽限 + 1.5 m/s + R1 double 计时修复**。70395 的自定义动作处理和平地扫描租约尚未接入本 MuJoCo 运行器，不能将两者描述为同一模型的仿真与真机一致性验收。`native120` 是历史 1.2 m/s 版本名称，不是观测维度。

## 克隆与检查

```bash
git clone https://github.com/SkyeFeng110/M20_Perception_Lidar_Deploy.git
cd M20_Perception_Lidar_Deploy
python3 tools/check_integrity.py
```

完整性检查用于刚克隆/复制的源码快照；自行修改源码或在板端生成新的构建清单后，应以自己提交的新版本为准。两个子目录均可按各自 README 部署。

在 PC 上安装两套 Python 依赖及 MuJoCo 测试依赖后，可执行完整离线检查：

```bash
M20_PYTHON=/path/to/python bash tools/validate_offline.sh
```

该命令检查文件哈希、70395 checkpoint/ONNX 张量及推理、MuJoCo 合约测试，以及使用真实 C++ 头文件的感知/配准/手柄测试。完整 AOS/GOS ROS Foxy 构建在相应 ARM 板上执行。

## 上传 GitHub

此目录作为独立仓库使用，不要把上一层训练仓库一起提交。已提供 `.gitignore` 和 `.gitattributes`，模型、网格、ONNX Runtime ARM 库及缺少源码的传感器/LIO 运行依赖会正常纳入版本控制。没有超过 GitHub 100 MiB 单文件限制的文件，本快照不要求 Git LFS。

```bash
# 本目录已初始化为独立 main 仓库。
git add .
git commit -m "Organize M20 MuJoCo and real robot deployment"
git remote add origin https://github.com/SkyeFeng110/M20_Perception_Lidar_Deploy.git
git push -u origin main
```

未复制历史安装包、旧模型发布、训练日志、运行录像、事故大包、缓存、临时补丁和既有 build/install。原始 `mujoco_validation/` 保留作为追溯副本。当前必需的二进制依赖及其来源见 [第三方资源说明](THIRD_PARTY.md)。

---

# M20 Perception and Reinforcement Learning Deployment

This is a portable deployment repository organized from `mujoco_validation/` on 2026-12-01. Runtime assets are included, and entry points use paths relative to the repository, so the original training workspace is not required.

| Directory | Contents | Guide |
| --- | --- | --- |
| `deploy_mujoco/` | MuJoCo validation program, M20 MJCF and meshes, terrain files, checkpoint 50798 and its original YAML configuration | [MuJoCo deployment](deploy_mujoco/README.md) |
| `deploy_real/` | Real-robot controller source for model 70395, GOS perception, LiDAR data path, ONNX and training configuration, and board build and launch tools | [Real-robot deployment](deploy_real/README.md) |
| `tools/` | Repository integrity check and offline validation entry point | See below |
| `SOURCE_MANIFEST.json` | Source paths and original and organized-file hashes | Source provenance |
| `SHA256SUMS` | Checksums for the organized source snapshot | Verify after transfer |
| `VALIDATION.md` | Checks actually run for this snapshot and their scope | [Validation record](VALIDATION.md) |

Both policies have a **63-input, 16-output** Actor. MuJoCo keeps the original program's default checkpoint, **50798**. The real-robot deployment uses the latest model in the source workspace at the time of organization, **70395 FlatReach**, with common-ROI registration, a total two-second perception grace period, a 1.5 m/s full-forward command, and the R1 timer precision fix. The custom action processing and flat-scan lease for 70395 have not been added to the MuJoCo runner. These two deployments therefore must not be treated as simulation and hardware validation of the same model. `native120` was the historical 1.2 m/s release name; it does not refer to observation dimensions.

## Clone and Verify

```bash
git clone https://github.com/SkyeFeng110/M20_Perception_Lidar_Deploy.git
cd M20_Perception_Lidar_Deploy
python3 tools/check_integrity.py
```

The integrity check is intended for a newly cloned or copied source snapshot. After editing source files or generating a new board build manifest, use the relevant checks for that updated version. Each deployment directory has its own instructions.

To run the full PC-side offline checks, install the Python dependencies for both deployments and the MuJoCo test dependencies, then run:

```bash
M20_PYTHON=/path/to/python bash tools/validate_offline.sh
```

This checks file hashes, the 70395 checkpoint and ONNX Actor tensors and inference, MuJoCo contract tests, and perception, registration, and gamepad tests built against the included C++ headers. Full AOS and GOS ROS Foxy builds must run on their respective ARM boards.

## GitHub Upload

This directory is a standalone repository; do not include the parent training workspace in the commit. `.gitignore` and `.gitattributes` are configured. The models, meshes, ARM ONNX Runtime library, and sensor/LIO runtime dependencies that have no corresponding source are intentionally versioned. No individual file exceeds GitHub's 100 MiB limit, so Git LFS is not required for this snapshot.

```bash
git add .
git commit -m "Organize M20 MuJoCo and real robot deployment"
git remote add origin https://github.com/SkyeFeng110/M20_Perception_Lidar_Deploy.git
git push -u origin main
```

Historical installation archives, superseded model releases, training logs, videos, large incident bundles, caches, temporary patches, and prior build/install trees were excluded. The original `mujoco_validation/` directory remains as a provenance copy. See [Third-party resources](THIRD_PARTY.md) for the included runtime dependencies and their origins.
