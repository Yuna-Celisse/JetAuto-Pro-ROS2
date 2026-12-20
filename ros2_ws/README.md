# JetAuto Pro ROS 2 机械臂与自主分拣

该工作区包含机械臂驱动节点、双相机视觉节点和自主分拣任务状态机，均编译到原有 `jetauto` ROS 2 Humble 容器。机械臂节点长期持有 `/dev/ttyTHS1`，3D 上位机不再为每次预览、单步或键控重新启动串口驱动。

## 运行结构

```text
Windows Qt 控制台
    │ SSH
    ▼
jetauto 容器中的 console.arm_session
    ├─ 状态与预设 → jetauto_arm.ros_client → ROS 2 服务 / Action
    └─ 连续键控与腕部调平 → Unix 套接字
                           ↓
                  /arm/arm_node
                           ↓
               UART + GPIO → ID 1、2、3、4、5、7
```

自主分拣链路：

```text
深度相机彩色流 /dev/jetauto-depth ─┐
                            ├─ 采集桥（同设备单次采集）
夹爪 USB 相机 /dev/jetauto-gripper ──┘       ├─ raw 127.0.0.1:8765/8766 → camera_node
                                      └─ JPEG 127.0.0.1:8775/8776 → SSH 本地转发 → 上位机
                                     camera_node → vision_node → /vision[/gripper]/target
                                                         ↓
task_node：搜索 → 对准 → 停车复核 → 夹取 → 转移 → 投放 → 验证
    ├─ /controller/cmd_vel（需要真实底盘驱动订阅）
    └─ /arm/execute_trajectory
```

当前硬件状态与限制：

- 深度相机 `2bc5:050f` 的彩色 UVC 流为 `/dev/jetauto-depth`，默认以 `320×240@15 fps` YUYV 工作；`2bc5:060f` 的深度/IR 接口已枚举，但现有 ROS 2 环境未安装 `orbbec_camera` 包，因此当前只发布彩色流。
- 夹爪相机为 Silicon Motion SM371 USB 相机（`090c:b371`），插上后为 `/dev/jetauto-gripper`。上位机预览关闭且任务不处于停稳复核时它自动待机，不占视频设备；任务进入停稳复核时通过 `/vision/gripper/set_enabled` 启用，退出后释放设备。
- 容器内 NVIDIA GStreamer 插件不可用，因此 `jetauto-sort.service` 同时在宿主机启动两路 `camera_capture_bridge.py`。桥程以 `v4l2src → videorate → nvvidconv → BGRx` 采集，对同一设备只打开一次，同时向 ROS 2 回环端口 `8765/8766` 发送原始帧、向仅监听本机的 JPEG 端口 `8775/8776` 发送带 4 字节长度前缀的 JPEG 帧。上位机通过 SSH `-L` 本地转发读取 JPEG，不需要在局域网暴露端口。ROS 2 图像数组使用 `array.array('B')`，避免 rclpy 对 `bytes` 逐元素转换造成约 100 ms/帧的 CPU 开销。
- 2023 批次底盘使用独立的四路编码电机 I²C 板（`/dev/i2c-1 / 0x34`），不是新版 USB RRC。老版 AutoBot 资料中的 `EncoderMotorController` 与 `MecanumChassis` 已移植为 `jetauto_chassis_i2c`，由 `jetauto-chassis.service` 启动；它订阅 `/controller/cmd_vel` 并可独立驱动四轮。
- `jetauto-sort.service` 默认以 `enable_motion=false`、`arm_backend=ros` 运行。底盘自动分拣和投放仍被禁用；显式调用 `/sort/grasp` 时，任务节点会启用夹爪相机、确认绿色目标稳定居中，再执行原厂夹取并保持物品于高位。成功或失败后夹爪相机都会释放。
- 原有 ROS 1 `start_app_node.service` 会抢占深度相机并反复重启，部署脚本会在安装服务时将其禁用；机械臂和分拣均由 ROS 2 服务管理。

节点直接在原有 `ros:humble` 容器 `jetauto` 中编译和运行，不创建新的运行容器。容器内缺少的 `pyserial` 与 `Jetson.GPIO` 是从同一台 Jetson 宿主机的已验证版本复制进去的纯 Python 包。宿主机启动脚本负责暂停和恢复 `nvgetty`，节点退出时容器内也会释放 GPIO 和串口。

## ROS 2 接口

节点命名空间为 `/arm`。

| 类型 | 名称 | 用途 |
| --- | --- | --- |
| Topic | `/arm/state` | 在线状态、六路位置与绝对限位 |
| Service | `/arm/get_state` | 立即回读六路位置 |
| Service | `/arm/move` | 校验并同步执行一次绝对脉冲移动 |
| Service | `/arm/jog` | 按脉冲速度执行一次相对移动 |
| Service | `/arm/keyboard_step` | 兼容旧版短段请求，当前 Qt 方向键走容器内套接字 |
| Action | `/arm/execute_trajectory` | 顺序执行多帧轨迹，运动期间以约 10 Hz 输出 `live` 实测反馈，并支持完成当前帧后取消 |
| Topic | `/vision/target` | 深度相机彩色流中稳定性过滤后的颜色目标 |
| Topic | `/vision/gripper/target` | 夹爪相机中的颜色目标 |
| Topic | `/sort/status` | 状态机的当前状态、误差、颜色和机械臂帧进度 |
| Service | `/sort/start`、`/sort/stop` | 启动或停止一次自主分拣任务 |
| Service | `/sort/grasp` | 显式启动一次夹爪相机绿色目标识别与夹取，成功后保持夹紧于高位，不执行投放 |
| Service | `/vision/gripper/set_enabled` | 按需打开或释放夹爪相机 |
| Topic | `/chassis/encoders` | 四路编码器累计计数 |
| Topic | `/chassis/battery_mv` | 底盘板电池电压毫伏值 |
| Topic | `/chassis/drive_counts` | 接收一个或四个非零整数目标，以编码器闭环控制直行前进/后退（`±1..±5000` 计数） |
| Topic | `/chassis/drive_forward_counts` | 兼容旧接口，行为与 `/chassis/drive_counts` 相同 |
| Topic | `/chassis/drive_result` | 闭环运动结束或停车后，发布四轮实际前进计数，后退为负 |
| Topic | `/chassis/stop` | 立即清零四轮速度，并中断正在执行的编码器闭环动作 |

`jetauto_arm_interfaces` 定义消息、服务和 Action。位置统一使用舵机原始 `0..1000` 脉冲，顺序为 ID `1, 2, 3, 4, 5, 7`，不使用弧度换算。客户端在发令前验证预览、起点、有效期、帧数和限位。节点端会再次验证每个目标，重复调用驱动层限位检查。

执行语义与现有上位机一致：

- 夹取预设直接使用 `factory-map.json` 中由原厂 `pick.d6a` 映射到实机 ID 1/2/3/4/5/7 的六帧动作，不依赖 `points.json` 的 `open`、`hold`、`pickHigh`、`pickLow`，也不要求先回到 `ready`。首帧从当前实测姿态直接前往原厂高位（张开），随后进入低位、夹持、停顿并抬起。移动帧按所选脉冲速度计算时长，重复姿态保留原厂停顿。原厂夹取使用 ±30 脉冲到位容差，用于容纳舵机死区、反馈误差和机械止位。夹紧检测按每次运动动态计算，不假定固定物体宽度：闭合前读取 ID 1 的张开实测值，命令闭合后，若 ID 1 向闭合方向移动至少 4 脉冲、仍未达到闭合目标且至少少走 2 脉冲，就判定碰到物体并记录接触位置。`allow_gripper_contact` 随后忽略 ID 1 的终点误差并保持该接触位置，停顿和抬升帧不再重复向 500/560 加压，限位与其它五轴检查仍然生效。若当前姿态已经匹配低位且 ID 1 位于张开目标加 4 到闭合目标减 2 之间，规划器返回单帧续接抬升并保持 ID 1 当前值，避免重新张爪。示教动作和原厂准备位仍为 ±3。当前姿态到首帧目标采用直接关节插值，须核对完整预览路径。
- 已下发的一帧无法撤回，取消只阻止后续帧。
- 执行 Action 时，节点在每段运动期间约 10 Hz 调用单样本实时回读并发布 `phase=live` 反馈，最终仍执行完整回读校验。旧版 Panel 收到 `live`、`actual`、`recheck` 或最终 `READBACK` 时直接设置 3D 模型为回读姿态，不在运动过程或结束后用计划轨迹和额外平滑替换实际位置。实时采样采用较短尝试上限，避免串口丢包拖延下一帧。预览播放仍只展示计划姿态。
- 启动时会检查舵机加载状态与输入电压保护上限。实机 ID 1/7 的保护上限曾为 12.0 V，满电 12.1～12.3 V 会使舵机自动卸载而无扭矩。节点会把仍处于卸载/过压且上限低于 14.0 V 的舵机改为与其他四轴一致的 `4500..14000 mV` 并回读确认，同时保持温度逻辑不设软件墙。发送目标前若舵机仍为卸载状态，会先把目标写到当前实测位置，再单独发送加载命令并确认 `state=1`，最后下发实际目标，避免恢复扭矩时跳到旧目标。
- 每帧完成后保留 80 ms 的取消处理窗口，避免取消请求与下一帧下发竞争；可在参数 `cancel_grace_ms` 调整。
- 每帧结束后回读；超出容差会延迟 350 ms 复查一次，仍不通过则报告 `STOP_AXES`、`READBACK`、`NOT_REACHED`。
- 不启用软件或硬件温度墙，也不假定脉冲限位等于机械无碰撞范围。
- 任何新的移动请求在轨迹 Action 运行期间都会被拒绝，避免多个 ROS 2 程序并发推动舵机。

## 机械臂键控

[操作手册](../Arm/使用说明.txt) · [Qt 事件处理](../Arm/console/console_qt.py) · [会话与心跳](../Arm/console/arm_session.py) · [空间解算](../Arm/console/cartesian.py) · [驱动节点](src/jetauto_arm/jetauto_arm/arm_node.py)

Qt 打开会话时将控制代码和 `calibration.json` 传到 Jetson 临时目录。容器内会话先获取反馈，再经 `jetauto.arm.hold.v2` 发送目标、按键状态和心跳。驱动节点统一管理串口和操作锁。Qt 端与节点端必须使用相同版本的报文格式。更换控制代码后要重开 Qt，修改驱动后还要更新并重启节点。

| 操作 | 节点收到的运动目标 | 结束条件 |
| --- | --- | --- |
| 单关节 A/D | 所选轴朝软限位移动 | 松键、到限或保护停止。单条最长 30 秒，低速时按住可接续 |
| 空间 A/D | 仅 ID 5，按底座转向换算脉冲符号 | 同上，不发送车轮速度 |
| W/S、↑/↓ | 首次实测姿态和连续的 ID 2、3、4 目标 | 段间保留操作锁，重新检查按键和反馈；到可达边界、松键或保护触发时停止 |
| 手动 H、自动 Trim | 仅 ID 2 的目标，以及 ID 2、3、4 的起点读数 | 起点读数用于检查姿态变化。只向 ID 2 下发运动和停止指令 |

### 轨迹与调平

W/S 固定高度，↑/↓ 固定伸出半径。解算参考点在夹爪中线上，距夹爪坐标原点 66 mm。界面的 2～10 mm 是候选点间距，求解失败时可逐毫米缩至 1 mm。程序沿关节插值路径采样，选取模型横向偏移不超过 2 mm 且沿指定方向前进的长段。实际偏移受负载、标定和舵机跟随误差影响。

运动中不按水平偏差截断行程。空间方向键正常结束后，Qt 只在收到运动结束标记且仍在线、有焦点时发起一次检查。绝对偏差超过 5° 才触发自动调平。H 由操作者长按触发。换向、Esc、失焦和故障取消自动补偿。

令 θ₂、θ₃、θ₄ 分别为腕、肘、肩相对父连杆的角度，单位为度。以底座平面为水平基准，夹爪朝外时三轴合角为 90°。先将合角与 90° 的差归一到 ±180°，得到偏差 e。若腕部每脉冲变化 g₂ 度，则目标按下式计算。

```text
ID 2 目标脉冲 = 当前脉冲 + round(−e / g₂)
```

未标定时采用名义值 g₂ = −0.24°/脉冲。例如实测 ID 2、3、4 为 46、348、605，模型偏差为 +30.24°，腕部目标为 172。肩和肘没有调平目标。该例用于复核计算，不应用作固定姿态下发。

目标限制在软件与驱动限位的交集内。若限幅后模型偏差仍超过 ±5°，不发指令。正常完成后用停稳回读验收，超差则提示且不自动重试。只调腕部时夹爪会绕腕轴移动，伸缩与升降的 2 mm 规划条件不适用于调平。

### 停止与排查

- [按键心跳](../Arm/console/key_lease.py) 有效期为 220 ms。运动中连续两次回读失败或反馈间隔达到 200 ms 会请求停止。反向偏离、停滞、限位和跟随误差检查仍有效。
- STOP 使用 `SERVO_MOVE_STOP`（12），不卸力。联动时先向各运动轴发停止，再逐轴采样三次。波动不超过 2 脉冲视为稳定，否则最多再发两次停止。位置稳定不能证明硬件收到了停止报文。
- Qt 端先看「运行日志」中的按键、起点、目标、回读及 `REJECT`。板端查 `journalctl -u jetauto-arm`。调平应看到 `仅调腕部 ID 2`，节点对应的 `targets` 只含 2。若仍看到 H 或 Trim 联动三轴，停止使用并核对两端版本。
- 若出现「未确认停止」，先核实实机是否仍在运动，必要时现场断电。串口或驱动失效时，舵机可能继续走到上一个目标。

### 设计参考与历史数据

[MoveIt Servo](https://moveit.picknik.ai/main/doc/examples/realtime_servo/realtime_servo_tutorial.html) 和 [ros2_control Joint Trajectory Controller](https://control.ros.org/rolling/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html) 提供点动与轨迹插值的设计参考，本项目没有直接安装这两个组件。

旧版逐段通信曾在 Jetson 隔离模拟节点上各运行 14 段。动作时长 145 ms，写入、读取、通信模拟延迟分别为 14、40、25 ms，两个版本的控制周期中位数分别为 131 和 98 ms。该对比仅描述旧版调度，当前连续行程和实机停止延迟需另行测量。

## 自动识别抓取

`/sort/grasp` 用于夹爪相机看到目标时的一次完整视觉引导抓取，流程不经过底盘移动，也不进入投放：

1. **视觉检测与抗阴影优化**：启用夹爪相机，订阅 `/vision/gripper/target` 与 `/vision/gripper/image_raw`。`jetauto_vision/detector.py` 对绿色目标补充了暗部高饱和 HSV 阈值（`((36, 100, 8), (88, 255, 45))`），避免近距离机械臂阴影截断方块导致质心左偏；`gripper_vision.yaml` 将 `max_area_fraction` 放宽至 `0.85`，防止近距离大面积目标被过滤。
2. **高位粗对准与多视角 3D 定位**：机械臂在高位完成 `ID5/ID2` 视觉雅可比探测与粗对准，随后分步预下降并采集多视角观测（若目标移出画面边缘但已有足够精度的 3D 视图则提前结束预下降），经三角测量得到方块在机器人基座坐标系下的 3D 位置。
3. **高位 `45 mm` 图像闭环对准与安全门控**：
   - 空间 IK 先将腕部移动至方块正上方 `grasp_spatial_clearance_m = 0.045 m` 的安全高位（`grasp_spatial_deadband_m = 0.0`，每次均走高位闭环）；
   - 高位确认目标可见后，以 `(160.0, 186.0)` 为两爪正中像素基准，沿基座径向/横向执行最多 3 轮图像闭环伺服（`high-servo`），消除手眼标定残差；
   - **安全门控**：若高位看不到目标或闭环结束后仍未收敛到 `|du| <= 10 px, |dv| <= 12 px`，直接中止报错，绝不盲降压块或顶车。
4. **高位 `ID7` 腕部角度对齐**：在高位悬空状态下，通过 `cv2.minAreaRect` 计算正方体朝向并单步旋转 `ID7` 使两爪平行于方块两侧，避免低位转向碰歪物块。
5. **垂直下降、单段闭合与抬起保持**：
   - 保持对齐后的 `ID7` 角度垂直下降至低位抓取点（`grasp_point_gripper = [0.018, 0.0, 0.066]`），允许低位镜头被夹爪遮挡；
   - 从张开位（`225`）单段平滑闭合至 `700`（启用 `allow_gripper_contact=true` 与 ±30 脉冲容差），避免两段式闭合在中间帧因舵机滞后提前锁死；
   - 抬起时保持持续夹紧力并校验可见面积（`grasp_held_min_area = 8000`），成功后进入 `DONE` 并停在高位保持夹紧，夹爪相机恢复待机。

在原有容器内触发并监控状态：

```bash
docker exec jetauto bash -lc '
  source /opt/ros/humble/setup.bash
  source /home/ubuntu/ros2_ws/install/setup.bash
  ros2 service call /sort/grasp std_srvs/srv/Trigger {}
'
docker exec jetauto bash -lc '
  source /opt/ros/humble/setup.bash
  source /home/ubuntu/ros2_ws/install/setup.bash
  ros2 topic echo /sort/status
'
```

2026-12-18 实机验证：高位 `45 mm` 图像闭环收敛到 `du = -3.1 px, dv = -7.8 px`，高位 `ID7` 对齐至 `685` 后垂直下降（误差 `5.06 mm`），闭合读数 `actual = 387`，抬起三步面积保持 `15570 → 17139.5 → 17772.0`，状态进入 `DONE`。

## 启动与停止

### Windows 端部署

在项目根目录运行[部署脚本](../工具/部署机械臂ROS2.ps1)。先停止运动和自主任务，关闭 Qt，确认 Jetson 上的 `jetauto` 容器可用。脚本使用 SSH 别名 `jetson`，默认地址 `192.168.1.122`，以 `192.168.1.120` 作为已信任主机密钥的别名。地址和密钥配置应与 [Qt 连接设置](../Arm/console/transport.py) 一致。

**默认部署会更新多个服务。** 脚本上传源码、构建六个包、更新宿主机脚本和 udev 规则，安装或重启机械臂、分拣和底盘服务，并禁用已启用的旧 ROS 1 相机服务。下列命令会修改实机。

```powershell
.\工具\部署机械臂ROS2.ps1
```

带 `-NoService` 仍会上传、编译并更新宿主机脚本，但跳过服务安装及重启。更新了驱动时需在空闲状态重启对应服务，完成后再启动 [Qt](../Arm/Start.cmd)。

### Jetson 端检查

以下命令只读。检查服务状态和节点日志，确认串口、六轴 ID 及是否为模拟后端。

```bash
systemctl is-active jetauto-arm jetauto-sort jetauto-chassis
sudo journalctl -u jetauto-arm -n 50 --no-pager
sudo journalctl -u jetauto-sort -n 50 --no-pager
sudo journalctl -u jetauto-chassis -n 50 --no-pager
```

仅在实机静止且没有未完成请求时，按需选择以下维护命令之一。

```bash
sudo systemctl restart jetauto-arm
sudo systemctl stop jetauto-arm
```

服务启动时由宿主脚本先停止 `nvgetty`，再在原有 `jetauto` 容器里运行节点；服务停止时节点释放 GPIO/串口并恢复 `nvgetty`。`/home/jetauto/ros2_arm/start_arm_node.sh`、`status_arm_node.sh` 和 `stop_arm_node.sh` 可用于未安装 systemd 服务时的调试。启用服务后应使用 `systemctl` 管理，避免手动脚本与自动重启竞争。不要同时启动其他串口驱动或厂商 `/dev/rrc` 驱动。

在原有容器内运行接口客户端：

```bash
docker exec -it jetauto bash
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
python3 -m jetauto_arm.ros_client state
```

## Qt 上位机

通过 [Arm/Start.cmd](../Arm/Start.cmd) 启动。Qt 自动连接双摄，3D 渲染在相邻回读间插值，节点不可用时结束请求。

节点内可设置 `state_rate_hz` 控制 `/arm/state` 周期发布频率；设为 `0.0` 时只在操作和查询后发布。标定文件调整软限位后，应同步修改 `config/arm.yaml` / 节点参数并重启节点。

## 测试

先在 Windows 项目根目录按[离线检查说明](../README.md#运行与复现)运行测试。`check_cartesian.py` 验证解算和限位，`check_hold.py` 检查模拟串口目标、停止和超时，`check_qt.py` 检查窗口交互。ROS 2 节点启用 `mock` 时不创建键控套接字，下列命令用于检查 ROS 接口，不访问 `/dev/ttyTHS1`。请在与实机隔离的环境运行。

```bash
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
ros2 launch jetauto_arm arm.launch.py mock:=true state_rate_hz:=0.0
```

视觉与任务单元测试已经覆盖颜色检测、速度方向、限幅和停车逻辑；模拟状态机测试覆盖 `SEARCHING → ALIGNING → SETTLING → GRASPING → PLACING → DONE`，并验证无底盘订阅者及只观察模式下不会发出非零速度。`测试/auto-grasp-mock-test.py` 使用隔离的 `ROS_DOMAIN_ID=88` 和 mock 后端覆盖 `/sort/grasp` 的 `VERIFYING → GRASPING → LIFTING → DONE`，不会访问实机串口。

## 视觉采集性能

深度相机的 V4L2 硬件只声明固定 30 fps 档位，采集桥先以 30 fps 取流，再由 `videorate drop-only=true` 降至目标 15 fps。调试标注图默认限制为 2 fps，识别目标仍按 15 fps 更新。目标超时参数为 0.25 秒，控制节点仍以 20 Hz 独立运行。

2026-12-17 在 320×240@15 配置下实测：宿主机采集桥约 12% CPU，容器内相机节点约 5% CPU，视觉识别约 10% CPU，容器总 CPU 从此前的约 194%～218% 降至约 37%；搜索画面内部计数与桥程计数均稳定在约 15 fps。夹爪相机待机时约 0%～2%，启用后才执行同样的 15 fps 采集。

### 双摄像头预览

上位机通过 SSH 隧道接收两路 JPEG，在夹爪画面上使用 OpenCV 标注色块。ROS 识别使用独立的原始帧。

## 底盘运动与闭环控制

在机器人原有容器内，让四个轮子分别相对起点前进 500 个编码器计数：

```bash
docker exec jetauto bash -lc '
  source /opt/ros/humble/setup.bash
  ros2 topic pub --once /chassis/drive_counts \
    std_msgs/msg/Int32MultiArray "{data: [500]}"
'
```

按原厂 `4320 pulse/圈` 和 `96.5 mm` 轮径计算，每轮 500 计数约等于 35 mm。负数表示后退。节点逐轮读取编码器并调整速度，四轮都进入 ±2 计数容差后停车复查，再将实际计数发布到 `/chassis/drive_result`。动作进行期间会忽略新的速度指令；向 `/chassis/stop` 发布 `std_msgs/msg/Empty` 可以随时清零并中断闭环动作。

上位机通过 `jetauto_chassis_i2c.chassis_client teleop` 保持一条 SSH 控制通道。该客户端接收 `vx vy wz` 速度行，以 20 Hz 驱动 `/controller/cmd_vel`，0.4 秒没有新速度时自动清零；同时以 5 Hz 输出 `STATE 编码器1 编码器2 编码器3 编码器4 电池mV`。收到 `stop` 时会同时清零速度并发布 `/chassis/stop`，标准输入断开时也会执行停车。
