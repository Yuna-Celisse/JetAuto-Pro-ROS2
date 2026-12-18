# JetAuto Pro 智能夹取课程设计

双击 [Arm/Start.cmd](Arm/Start.cmd) 启动 Qt 6 控制台。首次运行需要 uv 联网安装 Python 3.12 与 PySide6-Essentials。Qt 版通过系统 OpenSSH 的 jetson 配置连接 ROS 2，节点不可用时停止请求。双摄和底盘按需连接。动作预览表按 ID 1、2、3、4、5、7 显示每帧目标，修改参数或超过 60 秒需重新预览。智能视觉夹取单独确认后直接调用服务。底盘停车仅对已连接的底盘客户端有效。

[Legacy.cmd](Arm/Legacy.cmd) 保留原 3D、标定、连续点动和直连回退功能。请勿同时运行两个控制台。

## Qt 控制台

- Windows 上安装 uv 和 OpenSSH，配置 SSH 别名 `jetson` 和已验证的主机密钥。默认连接地址为 `192.168.1.122`，主机密钥别名为 `192.168.1.120`，见 [transport.py](Arm/transport.py)。
- 3D 视图需要 OpenGL 2.1，使用 STL 和六轴反馈绘制，空闲时显示最后一次回读。未标定角度仅供参考。拖动旋转，滚轮缩放，双击复位。
- **预览后点击执行一次会直接驱动机械臂。** 请先清场并核对整条路径，保持现场可断电。取消只能阻止后续帧。
- 保留设备自己的 points.json 和 calibration.json。仓库内的点位和标定来自开发设备。

## 开发与部署

[机器人端说明](ros2_ws/README.md) 包含 ROS 2 Humble 工作区、服务及运行方式。[课程设计](课程设计/智能夹取课程设计.md) 记录夹取方案。厂商资料、网络工具、构建产物和本机归档未纳入仓库。

在项目根目录执行以下离线检查，无需连接机器人。

```powershell
uv run --python 3.12 --with PySide6-Essentials python Arm/check_qt.py
uv run --python 3.12 python 测试/direct-test.py
uv run --python 3.12 python 测试/speeds-test.py
```
