# 第三方资源与必要二进制

本仓库用于迁移已有部署环境。保留上游版权声明、依赖许可证和模型来源；未为厂商代码或模型另行授予许可证。

| 资源 | 位置 | 处理与边界 |
| --- | --- | --- |
| M20 MJCF/STL | `deploy_mujoco/assets/m20/` | 保留实际引用资源及来源哈希 |
| DeepRobotics 控制器、DDS 与 gamepad | `deploy_real/aos/src/` | 保留部署源码及文件内版权声明；删除 gamepad APK、文档图片、示例和无关资源 |
| Eigen | `.../third_party/eigen/` | 保留 Eigen 必需头文件与原许可证，移除上游测试/示例/文档 |
| ONNX Runtime 1.22.0 ARM | `.../third_party/onnxruntime/arm/` | 保留头文件、ARM 动态库、LICENSE/ThirdPartyNotices；标准 soname 用相对符号链接，避免三份相同库 |
| nlohmann/json | AOS/GOS 原代码中的 `json.hpp` | 保留文件内 MIT 许可证 |
| Super-LIO | `deploy_real/gos/stage/lio_release/` | 保留现有 aarch64 ELF、动态库和实际 YAML；本源目录没有完整算法源码，不能声称可从本仓库重编所有底层依赖 |
| LiDAR driver / timestamp guard | `deploy_real/sensors/gos/bin/` | 保留现有 aarch64 运行依赖和原哈希校验；缺少完整构建源码，依赖兼容系统及 ROS Foxy ABI |
| checkpoint / ONNX / 原 YAML | 两套部署目录内的模型分类 | 仅保留各自默认版本、来源及执行契约；不包含训练日志和优化器历史目录 |

ROS 2 Foxy、系统动态库及 PC Python 依赖需要在目标环境安装。AOS/GOS 自定义消息、控制器、reader/sender/registration 和 supervisor 提供源码重建。授权及版权声明见各依赖保留的原文件。
