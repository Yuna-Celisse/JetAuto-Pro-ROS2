# JetAuto Pro ROS 2 机械臂与自主分拣

该工作区包含机械臂驱动节点、双相机视觉节点和自主分拣任务状态机，均编译到原有 `jetauto` ROS 2 Humble 容器。机械臂节点长期持有 `/dev/ttyTHS1`，3D 上位机不再为每次预览、单步或键控重新启动串口驱动。

## 运行结构

```text
Windows 3D 上位机
    │ SSH + 与原有界面一致的文本指令
    ▼
jetauto_arm.ros_client（原有 jetauto 容器内）
    │ ROS 2 服务 / Action
    ▼
/arm/arm_node（原有 jetauto 容器内）
    │ 持久半双工 UART + GPIO
    ▼
ID 1 / 2 / 3 / 4 / 5 / 7 总线舵机
```

自主分拣链路：

```text
深度相机彩色流 /dev/video0 ─┐
                            ├─ 采集桥（同设备单次采集）
夹爪 USB 相机 /dev/video1 ──┘       ├─ raw 127.0.0.1:8765/8766 → camera_node
                                      └─ JPEG 127.0.0.1:8775/8776 → SSH 本地转发 → 上位机
                                     camera_node → vision_node → /vision[/gripper]/target
                                                         ↓
task_node：搜索 → 对准 → 停车复核 → 夹取 → 转移 → 投放 → 验证
    ├─ /controller/cmd_vel（需要真实底盘驱动订阅）
    └─ /arm/execute_trajectory
```

当前硬件状态与限制：

- 深度相机 `2bc5:050f` 的彩色 UVC 流为 `/dev/video0`，默认以 `320×240@15 fps` YUYV 工作；`2bc5:060f` 的深度/IR 接口已枚举，但现有 ROS 2 环境未安装 `orbbec_camera` 包，因此当前只发布彩色流。
- 夹爪相机为 Silicon Motion SM371 USB 相机，插上后为 `/dev/video1`。上位机预览关闭且任务不处于停稳复核时它自动待机，不占视频设备；任务进入停稳复核时通过 `/vision/gripper/set_enabled` 启用，退出后释放设备。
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

部署脚本会在 Jetson 宿主机安装并启用 `jetauto-arm.service`，机器人启动后节点自动运行。常用管理命令：

```bash
sudo systemctl status jetauto-arm
sudo systemctl restart jetauto-arm
sudo systemctl stop jetauto-arm
sudo journalctl -u jetauto-arm -n 50 --no-pager
sudo systemctl status jetauto-sort
sudo journalctl -u jetauto-sort -n 50 --no-pager
sudo systemctl status jetauto-chassis
sudo journalctl -u jetauto-chassis -n 50 --no-pager
```

服务启动时由宿主脚本先停止 `nvgetty`，再在原有 `jetauto` 容器里运行节点；服务停止时节点释放 GPIO/串口并恢复 `nvgetty`。`/home/jetauto/ros2_arm/start_arm_node.sh`、`status_arm_node.sh` 和 `stop_arm_node.sh` 可用于未安装 systemd 服务时的调试。启用服务后应使用 `systemctl` 管理，避免手动脚本与自动重启竞争。不要同时启动旧的 `ReadUART.py` 直接驱动或厂商 `/dev/rrc` 驱动。

在原有容器内运行接口客户端：

```bash
docker exec -it jetauto bash
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
python3 -m jetauto_arm.ros_client state
```

## Qt 与旧版上位机

当前入口为 [Arm/Start.cmd](../Arm/Start.cmd)。Qt 版按需打开双摄，3D 渲染在相邻回读间插值，节点不可用时结束请求。以下 Panel.ps1 的回退方式和预览性能记录仅适用于旧版。

`Arm/Panel.ps1` 默认优先调用 `jetauto_arm.ros_client`，操作方式、预览、速度档位、按键、标定、示教与日志格式保持原样。客户端最多等待 10 秒完成 ROS 2 服务发现，避免高负载时误判不可用。若 ROS 2 节点确实未运行，会在本次进程内尝试回退到原来的宿主机直连驱动；当 `jetauto-arm.service` 仍占用串口或 GPIO 时，旧驱动会以 `Arm busy` 安全退出，不会再因 `nvgetty` 已停用而抛出异常。设置环境变量 `JETAUTO_ARM_BACKEND=direct` 可强制使用旧驱动，但必须先停止 `jetauto-arm.service`。

节点内可设置 `state_rate_hz` 控制 `/arm/state` 周期发布频率；设为 `0.0` 时只在操作和查询后发布。标定文件调整软限位后，应同步修改 `config/arm.yaml` / 节点参数并重启节点。

## 测试

纯 Python 测试可由 pytest 直接运行。完整 ROS 2 冒烟测试可以使用节点的 `mock` 参数，不访问 `/dev/ttyTHS1`：

```bash
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
ros2 launch jetauto_arm arm.launch.py mock:=true state_rate_hz:=0.0
```

视觉与任务单元测试已经覆盖颜色检测、速度方向、限幅和停车逻辑；模拟状态机测试覆盖 `SEARCHING → ALIGNING → SETTLING → GRASPING → PLACING → DONE`，并验证无底盘订阅者及只观察模式下不会发出非零速度。`测试/auto-grasp-mock-test.py` 使用隔离的 `ROS_DOMAIN_ID=88` 和 mock 后端覆盖 `/sort/grasp` 的 `VERIFYING → GRASPING → LIFTING → DONE`，不会访问实机串口。

## 视觉采集性能

深度相机的 V4L2 硬件只声明固定 30 fps 档位，采集桥先以 30 fps 取流，再由 `videorate drop-only=true` 降至目标 15 fps。调试标注图默认限制为 2 fps，识别目标仍按 15 fps 更新。目标超时参数为 0.25 秒，控制节点仍以 20 Hz 独立运行。

2026-12-17 在 320×240@15 配置下实测：宿主机采集桥约 12% CPU，容器内相机节点约 5% CPU，视觉识别约 10% CPU，容器总 CPU 从此前的约 194%～218% 降至约 37%；搜索画面内部计数与桥程计数均稳定在约 15 fps。夹爪相机待机时约 0%～2%，启用后才执行同样的 15 fps 采集。

### 双摄像头上位机预览负载

旧版 Panel 默认开启右侧双路实时预览，暂停按钮会关闭本地转发和 JPEG 客户端；没有 ROS 相机客户端时，采集桥随即释放对应视频设备。图像在 Jetson 上以质量 `68` 的 JPEG 编码，上位机只接收压缩帧并在本地解码显示。

2026-12-17 实测（路由器局域网 P2P、SSH 本地转发、两路 320×240@15 fps）：

| 项目 | 深度相机 | 夹爪相机 | 合计 |
| --- | ---: | ---: | ---: |
| 上位机实测帧率 | 15.0 fps | 14.9～15.3 fps | — |
| JPEG 协议载荷 | 约 70.9 KiB/s（0.58 Mbps） | 约 146～150 KiB/s（1.20～1.23 Mbps） | 约 216～221 KiB/s（1.77～1.81 Mbps） |
| 原始 BGR 对照 | 3374.8 KiB/s（27.65 Mbps） | 3374.8 KiB/s（27.65 Mbps） | 6749.6 KiB/s（55.30 Mbps） |
| 编码/发送时的桥进程 CPU | 16.0%（单核口径） | 7.4%（单核口径） | 预览额外约 11.4 个百分点 |

- 相比直接经网络传原始 BGR 图像，总链路载荷从约 `55.3 Mbps` 降到约 `1.8 Mbps`，下降约 `96.7%`，约为原来的 `1/31`。JPEG 大小随画面复杂度变化。
- 每帧的 4 字节长度前缀只增加约 `0.12 KiB/s`；SSH、TCP/IP 封装通常再增加约 1%～2%，因此实际物理链路约 `1.8～1.9 Mbps`。
- 开启预览时深度桥同时保持 `raw=15.0 fps` 和 `jpeg=15.0 fps`，ROS 搜索相机仍为 `15 fps`，没有因为 JPEG 编码出现丢帧。
- Jetson Nano 为 4 核；额外约 `11.4%` 的单核占用折合约 `0.11` 个 CPU 核，即整机约 `2.9%`。Windows 上位机使用后台 JPEG 解码和轻量本地绘制，预览期间约占用一个逻辑核的 `6%～8%`（i9-13980HX 共 32 线程，折合整机约 `0.2%～0.3%`）。
- 夹爪相机 ROS 节点可在任务进入停稳复核时同时连接同一采集桥；桥会向 ROS 和上位机并行分发，不重复打开 `/dev/video1`。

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
