# JetAuto Pro 视觉对准与按单分拣

《工业机器人系统》Level 3 课程设计 · ROS 2 Humble · JetAuto Pro

**同一套夹取动作，加入底盘视觉反馈后，能让多少原本抓不到的方块正确入仓？** 我们用一块目标和一块异色干扰物模拟配料。计划让机器人按订单取红块送左仓、取蓝块送右仓，在相同摆位下比较固定底盘和视觉对准两种方式。最终由人核对仓内实物，机械臂返回成功只表示动作执行完毕。

课程要求是在幻尔 JetAuto Pro 实车上实现 ROS 2 运动控制。按单分拣、双摄复核和配对实验是本组的扩展设计。[课程交付与答辩](课程设计/交付与答辩.md) · [设计方案与实验计划](课程设计/智能夹取课程设计.md) · [机器人端部署](ros2_ws/README.md)

## 目前能演示什么

| 环节 | 已有证据 | 尚未验证 |
| --- | --- | --- |
| ROS 2 底盘控制 | 项目记录有低速轮动、编码器计数前进和停车 | 各方向位移精度及视觉闭环停车误差 |
| 双摄与夹取 | 项目记录有一次绿色木块识别、夹紧、抬起并保持 | 红蓝干扰物条件下的选件和投放 |
| 分拣流程 | 设计记录记载模拟目标与模拟机械臂跑通过流程 | 实车连续按单入仓，40 次配对试验尚无记录 |

**当前默认行为**　`/sort/start` 是无订单参数的 Trigger，配置 `enable_motion: false` 时只观察。开启识别的颜色包括红、绿、蓝，检测到的颜色决定仓位。要实现“只取订单指定颜色”，还需增加订单输入和目标筛选。Qt 的「智能视觉夹取」调用独立的 `/sort/grasp`，默认针对绿色，能驱动机械臂，不负责投放。演示时应明确区分这两条路径。

## 从相机到接料盒

```mermaid
flowchart LR
    A[搜索相机彩色流] --> V[视觉检测]
    B[夹爪相机] --> V
    V -->|中心、面积、颜色| T[任务状态机]
    T -->|速度| C[麦克纳姆底盘]
    C -->|改变目标在画面中的位置| A
    T -->|停稳复核后发送轨迹| M[六轴机械臂]
    M -->|帧反馈| T
    M -.投放待实机验证.-> H[人工核对方块与仓位]
    H --> E[配对试验记录]
```

| 课程问题 | 代码入口 | 现场观察 |
| --- | --- | --- |
| 如何排除背景与干扰物 | [视觉检测](ros2_ws/src/jetauto_vision/jetauto_vision) | HSV 分割、轮廓筛选后检查目标中心与颜色。当前使用彩色流，不依赖深度测距 |
| 目标偏左或偏远时怎么走 | [速度策略](ros2_ws/src/jetauto_task/jetauto_task/policy.py) · [底盘驱动](ros2_ws/src/jetauto_chassis_i2c) | 水平像素偏差控制横移，面积相对误差与纵向偏差控制前后移动 |
| 什么时候允许夹取 | [任务调度](ros2_ws/src/jetauto_task/jetauto_task/task_node.py) · [参数](ros2_ws/src/jetauto_task/config/task.yaml) | 检查目标时效、稳定帧数、停车时间和夹爪相机复核结果 |
| 怎么确认机械臂真的动了 | [机械臂节点](ros2_ws/src/jetauto_arm) · [动作接口](ros2_ws/src/jetauto_arm_interfaces) | 对比目标和回读脉冲，观察夹持与抬升。夹紧仍需检查是否夹住实物 |
| 是否改善入仓率 | [实验与统计](experiments/README.md) | 同摆位配对，报告两组正确率、百分点差、成功耗时及失败原因 |

## 运行与复现

1. **离线检查**　在 Windows 项目根目录安装好 uv 后执行下列命令。Qt 检查使用模拟反馈，需要 OpenGL 2.1。实验统计只读取 CSV。
2. **实车准备**　按 [ROS 2 工作区说明](ros2_ws/README.md) 核对设备、节点和控制权。检查本车限位、示教点、车轮路径和现场断电条件。仓库中的点位来自开发设备。
3. **观察与调试**　Windows 配置 OpenSSH 的 `jetson` 别名与可信主机密钥，核对 [SSH 地址](Arm/console/transport.py)，运行 [Start.cmd](Arm/Start.cmd)。先读取姿态、打开双摄并核对画面。3D 视图按实测脉冲更新，未标定角度仅供参考。
4. **动作演示**　清场并核对路径后再执行。预览在参数改变或 60 秒后失效。**点击「执行一次」直接下发动作**，取消无法撤回已发帧。底盘停车不停止机械臂。禁止同时运行手动控制与自主运动。

```powershell
uv run --python 3.12 --with PySide6-Essentials python Arm/check_qt.py
uv run --python 3.12 python 测试/direct-test.py
uv run --python 3.12 python 测试/speeds-test.py
uv run --python 3.12 python experiments/summary.py
```

## 代码分工

- [Arm/console](Arm/console) 负责 Qt 交互、3D、动作校验和 SSH 通信。入口与设备数据保留在 [Arm](Arm)。旧版 [Legacy.cmd](Arm/Legacy.cmd) 用于标定与兼容调试，禁止同时启动两版。
- [ros2_ws/src](ros2_ws/src) 包含视觉、任务、底盘、机械臂和两组接口定义。[scripts](ros2_ws/scripts) 管理板端服务。实时控制由机器人端完成。
- [测试](测试) 存放跨模块检查，节点单测随各包放置。[实验记录](experiments) 单独管理实物验收，不能用模拟结果填充。
- [课程设计](课程设计) 保存方案、验收计划和答辩材料索引。厂商模型、动作库映射与自编代码的边界见[来源说明](课程设计/交付与答辩.md)。
