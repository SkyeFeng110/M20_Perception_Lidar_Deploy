# M20 MuJoCo 部署与验证

本目录自包含 MuJoCo 验证程序、机器人资源、三类地形，以及 **50798** 模型与其原始训练配置。50798 是整理前 `run.py` 在本机实际选择的默认模型，现在固定到仓库内，避免迁移后因缺少训练日志而改变默认行为。无需 Isaac Sim、ROS 或训练工程。

## 文件分类

```text
run.sh                     启动入口，可从任意工作目录调用
src/                       物理闭环、策略加载、感知、地形与交互
assets/m20/                机器人 MJCF 和实际引用的 STL 网格
terrains/                  上楼、下楼、平地 XML
models/50798/              model_50798.pt 与 params/{env,agent}.yaml
tests/test_contract.py     策略/感知对照与交互回归测试
requirements*.txt          运行依赖与额外测试依赖
runs/                      运行时生成，Git 忽略
```

## 环境安装

推荐 Linux、Python 3.10/3.11。带窗口运行需可用的 OpenGL 显示环境；无窗口运行需 EGL 或可用的软件渲染后端。

```bash
cd deploy_mujoco
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
```

Torch 根据目标机器安装 CPU 或 CUDA 版本即可，推理默认使用 CPU。本次实际依赖版本见仓库 [VALIDATION.md](../VALIDATION.md)。

## 运行

以下命令在本目录执行。`M20_PYTHON=/path/to/python ./run.sh ...` 可指定解释器。

```bash
# 窗口 + 键盘：先 Z 起立，站稳后 C 进入策略控制。
./run.sh --viewer --keyboard

# 平地验证。
./run.sh --viewer --keyboard --terrain-xml terrains/flat.xml

# 下楼验证。
./run.sh --viewer --keyboard --terrain-xml terrains/stairs_descent_walls.xml

# 固定速度：按 Z 起立，再按 C 执行 0.5 m/s。
./run.sh --viewer --command 0.5 0 0

# 无窗口闭环：自动站立保持 1 秒后接管，到顶退出并检查终点。
./run.sh --headless --duration 30 --require-goal --stop-at-goal

# 只验证 3 秒平地闭环；不要求到达楼梯终点。
./run.sh --headless --duration 3 --terrain-xml terrains/flat.xml

# 可选录像，文件必须尚未存在。
./run.sh --headless --duration 12 --video /tmp/m20_validation.mp4
```

默认场景是上楼。`--stair-height 0.16 --tread-depth 0.26 --wall-alpha 0.25` 可调整台阶与墙体显示；墙体碰撞仍参与物理模拟。所有选项见 `./run.sh --help`。

| 按键 | 行为 |
| --- | --- |
| Z | 从趴卧平滑起立，完成后等待 C |
| C | 起立完成后接管；起立中按 C 会等待起立结束 |
| 8 / 5 | 前进 1.0 m/s / 后退 0.49 m/s |
| 4 / 6 | 左右平移 |
| 7 / 9 | 左右转向 |
| X | 在当前位置平滑趴下 |
| R | 回到最近完成起立的位置与站姿，清空历史后等待 C |
| Backspace | 回到出生位置并趴卧，重新等待 Z |
| Esc / Ctrl+C | 退出 |

同时支持主键盘数字行与开启 NumLock 的数字小键盘。窗口失去焦点时停止键盘运动指令。带窗口默认持续运行，到顶只记录事件；需要到顶退出时传 `--stop-at-goal`。顶部平台有限，继续前进最终会驶出平台。

默认 `--control-profile current` 保留旧 63D 验证程序的直接给速映射，8 键为 **1.0 m/s**。这是此验证程序的设置；整理后的真机 70395 满杆为 **1.5 m/s**。`--control-profile flat-start` 是旧前向渐变候选，仅供实验。不能据此宣称两套控制程序对齐。

## 更换模型与输出

```bash
./run.sh --viewer --keyboard \
  --checkpoint /path/to/model.pt \
  --config-dir /path/to/that_run/params
```

必须提供该 checkpoint 原训练保存的 `env.yaml` 和 `agent.yaml`。相邻 `params/` 存在时可省略 `--config-dir`。当前运行器支持其已实现的 63D MLP/动作契约；真机 **70395 FlatReachPositionAction** 需要额外的动作和租约实现，不能仅替换权重使用。

默认输出到 `runs/<时间>/`：`manifest.json` 记录模型/配置/控制参数，`summary.json` 记录结果，`trajectory.npz` 保存观测、动作、状态和接触。`--output /path/to/new_dir` 可指定新目录，拒绝覆盖已有结果。`--require-goal` 未到顶时返回非零；`timeout` 仅表示运行时长结束。

默认感知从碰撞地形射线得到点阵并提取 B/H/D，保留时间过滤；`--perception noisy` 加入训练配置中的感知噪声。未完整模拟真机 LiDAR/LIO、网络延迟和电机误差，仿真到顶不等同于实机运动验收。

## 测试

```bash
python -m pip install -r requirements-test.txt
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -p no:cacheprovider tests/test_contract.py -q
```

测试通过安装的 RSL-RL Actor 作独立推理对照，检查保存配置、感知几何、复位及控制状态切换。RSL-RL 与 tensordict 仅为测试依赖。
