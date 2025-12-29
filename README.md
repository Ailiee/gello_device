# gello_device

这是一个用于 GELLO 双臂遥操作设备的 ROS 2 驱动包。它能够读取基于 Dynamixel 舵机的关节状态，并将其发布为标准的 ROS `sensor_msgs/JointState` 消息。

## 功能特点

- **双臂支持**：同时支持左臂和右臂的关节状态读取。
- **高度可配置**：通过 YAML 配置文件定义关节 ID、方向、偏移量、话题名称等。
- **夹爪支持**：支持读取夹爪状态并将其映射到 0.0 到 1.0 的范围。
- **自动端口检测**：尝试自动检测 `/dev/gello*` 端口，也支持手动指定。

## 依赖项

- ROS 2 (例如 Humble, Iron 等)
- Python 3
- `rclpy`
- `dynamixel_sdk` (通常包含在 `gello` 的相关依赖中)

```bash
git clone https://github.com/wuphilipp/gello_software.git
cd gello_software
pip install -e .
pip install -e third_party/DynamixelSDK/python
```

## 安装与构建

确保你已经安装了 ROS 2 环境。

```bash
cd ~/ros2_ws/src
# 将此仓库克隆到 src 目录下
git clone <your-repo-url> gello_device

cd ~/ros2_ws
colcon build --packages-select gello_device
source install/setup.bash
```

## 使用方法

使用提供的 launch 文件启动驱动节点：

```bash
ros2 launch gello_device gello.launch.py
```

### 配置

默认配置文件位于 `config/gello_config.yaml`。你可以通过 launch 参数指定不同的配置文件：

```bash
ros2 launch gello_device gello.launch.py config_file:=my_custom_config.yaml
```

### 参数说明 (YAML)

在 `config/gello_config.yaml` 中，你可以配置以下参数：

- `com_port`: 设备串口 (例如 `/dev/ttyUSB0` 或 `/dev/gello`)。
- `publish_rate_hz`: 发布频率 (默认 500Hz)。
- `left_topic` / `right_topic`: 关节状态发布的话题名称。
- `*_joint_ids`: 舵机 ID 列表。
- `*_joint_signs`: 关节方向修正 (1 或 -1)。
- `*_best_offsets`: 关节零位偏移量。
- `*_gripper_range_rad`: 夹爪的物理行程范围 (用于归一化)。

## 硬件设置

确保你的用户有权限访问串口设备 (通常需要加入 `dialout` 组)：

```bash
sudo usermod -aG dialout $USER
```

## 关于 GELLO

GELLO 是一个通用的、低成本的、直观的机器人遥操作框架。本项目提供了其硬件接口的 ROS 2 实现。
