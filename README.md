# openarm2-tinker-sdk

双 OpenArm 2 的统一 Python SDK。仿真通过 ZeroMQ 连接独立 Isaac Sim 进程；真机复用固定版本的 `openarm_driver` / `openarm_can`。两种后端共用 Pinocchio 运动学、限位和自碰撞检查。

当前验收状态见两个仓库的 `decisions.json`。离线测试通过不代表物理仿真或真机验收通过。

## 安装

```bash
git clone https://github.com/Yangyongyu0506/openarm2-tinker-sdk.git
cd openarm2-tinker-sdk
uv sync --frozen
uv run pytest -q
# 真机可选依赖；本项目当前没有硬件实测：
./scripts/setup_real.sh
```

SDK 不依赖 Isaac Sim 或 ROS。仓库包含从固定上游提交生成的碰撞/运动学资产、来源清单和许可证。重新生成需要并列的 [openamr-isaac-sim](https://github.com/Yangyongyu0506/openamr-isaac-sim)。

## 使用

先启动仿真服务，再运行：

```python
from openarm2_tinker_sdk import Openarm2

with Openarm2(backend="isaac") as robot:
    if not robot.start():
        raise RuntimeError("启动轨迹被拒绝")
    q = robot.left.fetch_position()  # 8 个 rad：7 关节 + 夹爪电机角
    T = robot.left.fk(q[:7])         # 4x4，默认相对左臂安装基座
    result = robot.left.ik(T, seed=q[:7])
    if not result:
        raise RuntimeError(result.reason)
    target = q.copy()
    target[:7] = result.positions
    if not robot.left.smooth_move(target, hz=50, duration=2):
        raise RuntimeError(robot.left.safety_stop_reason)
    assert robot.left.wait_until_reached(target)
    robot.lift.move_to(0.10)         # 米；仅仿真支持
    assert robot.lift.wait_until_reached(0.10)
    robot.stop()
```

真机预先配置环境变量后可以直接切换构造参数：

```bash
export OPENARM2_CONFIG=/absolute/path/to/calibrated_driver.yaml
export OPENARM2_LIFT_HEIGHT=0.10
```

```python
robot = Openarm2(backend="real")
# 也可以显式传入 config=... 和 lift_height=...
```

驱动配置必须适用于实际 CAN 接口、校准零位及关节限位；SDK 不会重复叠加驱动零位偏移。内置碰撞模型对应 OpenAMR 双臂安装结构，真机使用该模型时需要明确给定升降高度。没有实测高度反馈；其他安装结构应提供匹配的 `model_directory`。

## 接口与语义

| 接口 | 行为 |
|---|---|
| `robot.left/right.start()` | 执行可配置启动轨迹，等待完成，返回成功状态 |
| `stop()` | 执行停放轨迹；仿真随后保持，真机由上游驱动禁能 |
| `fetch_position/velocity/torque()` | 8 维测量值，单位 rad、rad/s、N·m |
| `fetch_state()` | 保留 qpos/qvel/qtorque 等驱动字段 |
| `send_position(q8)` | 校验限位和采样自碰撞路径；拒绝时返回 False |
| `smooth_move(q8, hz, duration)` | 线性关节插值，逐段检查；返回表示发送结束 |
| `wait_until_reached(q8)` | 单独确认实际到位 |
| `set_gripper(angle)` | 夹爪电机角；左臂正角打开，右臂负角打开 |
| `open_gripper()/close_gripper()` | 按模型夹爪角度范围打开／闭合 |
| `fk(q7)` | 返回 TCP 4×4 位姿，平移单位 m |
| `ik(T, seed=q7)` | 返回 IKResult：success、positions、误差、迭代数、reason |
| `robot.lift.move_to(height)` | 仿真升降目标 0–0.350 m |
| `robot.lift.stop()` | 升降目标切为当前位置 |
| `robot.states()` | 仿真 50 Hz 状态订阅（实际频率受运行速度影响） |

整机坐标调用必须显式指定高度，例如：

```python
T = robot.left.fk(q[:7], reference="base", lift_height=0.1)
solution = robot.left.ik(T, reference="base", lift_height=0.1)
```

`base` 指 URDF 的 `base_link`，并非地面世界坐标；地面 `base_footprint` 到它有固定变换。TCP 使用上游 `openarm_<side>_grasp_frame`。IK 只求该臂 7 个关节，夹爪、另一臂、升降高度保持给定值。

`RobotModel()` 可脱离后端调用 FK/IK。直接调用碰撞感知 IK 时需提供另一臂的 8 维位置。IK 成功只表示末端误差、限位和目标自碰撞检查通过，执行前仍须做路径检查。

## 验证范围和限制

- 自碰撞使用原始碰撞几何和上游 SRDF 排除对。路径按最大关节步长 0.025 rad 采样，不等于连续碰撞证明。
- 不包含任意场景避障规划；桌面、目标物等环境障碍不属于 SDK 的自碰撞模型。
- `send_position` 的限位策略为拒绝；上游驱动还可能进行速度／单步变化限制。调用者应检查返回值和实际状态。
- SDK 连接及 RobotModel 各自属于创建它的线程；不同线程分别建立实例。
- 命令超时不自动重试，因为服务端可能已经执行；先读取状态确认。
- 默认端口只绑定本机 5555/5556。远程 SDK 可通过 SSH 转发，协议未提供鉴权。
- 退出上下文时真机后端会请求停放已启动的手臂；仿真连接关闭不会停止独立仿真进程。
- 当前无真机；CAN、负载、标定和真实启停行为均未实测。

## 资产来源

见 `src/openarm2_tinker_sdk/assets/manifest.json`、`PROVENANCE.md` 和 `licenses/`。模型来源于 OpenAMR、OpenArm 固定提交；原始资产许可证随包保存。

Linux 上 openarm_can 1.4.1 的源码构建需要 CMake、C++ 编译器和 CLI11。setup_real.sh 将固定提交的 CLI11 安装到仓库 .build-deps/ 内，再通过 uv 安装 real extra；不需要 sudo，不会操作 CAN 或电机。
