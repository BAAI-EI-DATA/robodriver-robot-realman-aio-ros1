# robodriver-robot-realman-aio-ros1

## 1. Get Start / 快速开始

### 1.1 Clone the repository / 克隆仓库

```bash
git clone --recurse-submodules https://github.com/BAAI-EI-DATA/robodriver-robot-realman-aio-ros1.git
cd robodriver-robot-realman-aio-ros1
```

### 1.2 Install the project to RoboDriver / 安装到 RoboDriver 环境

Make sure you are in the `robodriver` conda env.  
确保你已经进入 `robodriver` 的 conda 环境：

```bash
conda activate robodriver
pip install -e .
```

`pyproject.toml` 中声明的依赖为：

- `numpy`
- `pyzmq`
- `opencv-python`
- `logging_mp`

> ⚠️ ROS1 (`rospy`, `sensor_msgs` 等) 不通过 pip 安装，  
> 需要单独安装 ROS1 并在终端中 `source` 相应的 setup 脚本。

---

## 2. Start Collecting / 开始采集数据

### 2.1 Activate environment / 激活环境

```bash
conda activate robodriver
```

### 2.2 Prepare ROS1 environment / 准备 ROS1 环境

Make sure ROS1 (e.g. `noetic`) is installed and sourced.  
确保已经安装并正确配置 ROS1（例如 `noetic`）：

```bash
source /opt/ros/noetic/setup.bash
```

> 如果你的 ROS 发行版不是 `noetic`，请根据实际安装路径进行修改。

### 2.3 Start dataflow (ROS1 → ZMQ bridge) / 启动 ROS1 → ZMQ 数据流

In this repository directory:  
在本仓库目录中运行：

```bash
cd /path/to/your/robodriver-robot-realman-aio-ros1
python -m robodriver_robot_realman_aio_ros1.ros1_zmq_bridge
```

### 2.4 Launch RoboXStudio / 启动 RoboXStudio

In your RoboDriver project directory:  
在你的 RoboDriver 工程目录中：

```bash
cd /path/to/your/RoboDriver
python robodriver/scripts/run.py   --robot.type=realman_aio_ros1
```


## 3. Configuration / 配置说明

### 3.1 ROS1 Topics (NODE_CONFIG) / ROS1 话题配置

Default ROS1 topic configuration is in:

```text
robodriver_robot_realman_aio_ros1/node.py
```

The `NODE_CONFIG` structure looks like:

```python
NODE_CONFIG = {
    "leader_joint_topics": {
        "leader_left_joints": {
            "topic": "/arm_left/gripper_states",
            "msg": "JointState"
        },
        "leader_right_joints": {
            "topic": "/arm_right/joint_states",
            "msg": "JointState"
        }
    },
    "follower_joint_topics": {
        "left_arm": {
            "topic": "/arm_left/end_effector_pose",
            "msg": "PoseStamped"
        },
        "right_arm": {
            "topic": "/arm_right/end_effector_pose",
            "msg": "PoseStamped"
        },
        "follower_left_joints": {
            "topic": "/arm_left/gripper_states",
            "msg": "JointState"
        },
        "follower_right_joints": {
            "topic": "/arm_right/joint_states",
            "msg": "JointState"
        }
    },
    "camera_topics": {
        "image_top": {
            "topic": "/camera_top/color/image_raw",
            "msg": "Image"
        },
        "image_left": {
            "topic": "/camera_left/color/image_raw",
            "msg": "Image"
        },
        "image_right": {
            "topic": "/camera_right/color/image_raw",
            "msg": "Image"
        }
    }
}
```

- `topic` is the actual ROS1 topic name.  
- `msg` is the ROS1 message type.

`topic` 为实际 ROS1 话题名，`msg` 为对应的 ROS1 消息类型。  
如果你的 Realman 系统使用了不同的 topic，只需要修改这里即可。

---


## 5. Notes / 注意事项

- Make sure the ROS1 bridge (`ros1_zmq_bridge.py`) is running **before** starting RoboDriver.  
  启动 RoboDriver 前，请确保 ROS1 → ZMQ 桥接脚本已经在运行。  

- If you encounter OpenCV `cvShowImage` related errors when launching RoboXStudio,  
  you can comment out `cv2.imshow` / `cv2.waitKey` in `robodriver/scripts/run.py`.  
  如果在启动 RoboXStudio 时遇到 OpenCV `cvShowImage` 的报错，可以在  
  `robodriver/scripts/run.py` 中注释掉 `cv2.imshow` 和 `cv2.waitKey` 调用。