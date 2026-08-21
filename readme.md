# Unitree MuJoCo 课程仿真工程

本项目基于宇树官方 `unitree_mujoco` 开发，课程统一运行环境为 Ubuntu 22.04 和 ROS 2 Humble。当前已增加 R1 26DOF 模型、DDS 桥接和课程用运动控制，可完成站立、前进、后退、横移、转向和停止。

## 已实现功能

- R1 26DOF 模型与关节映射；
- R1 头部俯仰、偏航两个自由度；
- 启动直立保持和仿真重置；
- R1 官方 `sport` 服务兼容；
- 前进、后退、横移、原地转向和停止；
- 支持自定义 DDS domain 和通信网卡的控制客户端；
- 保留宇树官方 Go2、G1、H1、H2 等模型与基础功能。

## 基础环境

| 组件 | 版本或要求 |
| --- | --- |
| 操作系统 | Ubuntu 22.04 LTS，amd64 |
| ROS | ROS 2 Humble |
| MuJoCo | 3.3.6 |
| unitree_sdk2 | 安装到 `/opt/unitree_robotics` |
| 编译环境 | CMake、GCC，支持 C++17 |

检查环境：

```bash
lsb_release -ds
dpkg --print-architecture

source /opt/ros/humble/setup.bash
echo "$ROS_DISTRO"
```

预期输出包含：

```text
Ubuntu 22.04
amd64
humble
```

ROS 2 Humble 是整套课程的统一基础环境。当前 MuJoCo 运动控制通过 `unitree_sdk2` DDS 通信，单独运行本仿真时不需要启动 ROS 2 节点。

## 1. 获取代码

```bash
cd ~
git clone -b r1-mujoco \
  https://github.com/huokumo/-move_simply.git \
  unitree_mujoco
cd ~/unitree_mujoco
```

## 2. 安装系统依赖

```bash
sudo apt update
sudo apt install -y \
  build-essential \
  cmake \
  git \
  libboost-all-dev \
  libglfw3-dev \
  libspdlog-dev \
  libyaml-cpp-dev
```

## 3. 安装 unitree_sdk2

```bash
cd ~
git clone https://github.com/unitreerobotics/unitree_sdk2.git

cmake -S ~/unitree_sdk2 -B ~/unitree_sdk2/build \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX=/opt/unitree_robotics

cmake --build ~/unitree_sdk2/build -j2
sudo cmake --install ~/unitree_sdk2/build
```

检查安装目录：

```bash
ls /opt/unitree_robotics/include/unitree
```

## 4. 安装 MuJoCo 3.3.6

从 [MuJoCo Releases](https://github.com/google-deepmind/mujoco/releases) 下载 Linux x86_64 版本，解压到：

```text
~/.mujoco/mujoco-3.3.6
```

为工程建立软链接：

```bash
cd ~/unitree_mujoco/simulate
ln -s ~/.mujoco/mujoco-3.3.6 mujoco
```

如果 `mujoco` 已存在，不要重复创建。

## 5. 编译工程

```bash
cd ~/unitree_mujoco/simulate

cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j2
```

编译完成后应生成：

```text
simulate/build/unitree_mujoco
simulate/build/r1_loco_client
```

## 6. 启动 R1 仿真

```bash
cd ~/unitree_mujoco/simulate
./build/unitree_mujoco -r r1 -s scene.xml -i 1 -n lo
```

参数说明：

| 参数 | 含义 |
| --- | --- |
| `-r r1` | 加载 R1 模型 |
| `-s scene.xml` | 加载 R1 默认场景 |
| `-i 1` | 使用 DDS domain 1，与真机默认 domain 0 分开 |
| `-n lo` | 使用本地回环网卡 |

启动成功后日志应包含：

```text
server started. name:sport
Initialized R1 26-DOF upright pose
```

R1 会进入直立保持状态。按退格键重置仿真后，机器人会恢复初始站姿。

## 7. 控制 R1

保持 MuJoCo 运行，另开终端：

```bash
cd ~/unitree_mujoco/simulate

# 查看状态
./build/r1_loco_client 1 lo status

# 站立
./build/r1_loco_client 1 lo stand

# 前进 3 秒
./build/r1_loco_client 1 lo move 0.2 0 0 3

# 后退 3 秒
./build/r1_loco_client 1 lo move -0.2 0 0 3

# 向左横移 3 秒
./build/r1_loco_client 1 lo move 0 0.15 0 3

# 原地左转 3 秒
./build/r1_loco_client 1 lo move 0 0 0.5 3

# 持续前进，直到收到停止指令
./build/r1_loco_client 1 lo move 0.2 0 0 0
./build/r1_loco_client 1 lo stop
```

`move` 参数格式：

```text
move <vx> <vy> <yaw_rate> [duration]
```

| 参数 | 含义 |
| --- | --- |
| `vx` | 前后速度，正数前进 |
| `vy` | 横向速度，正数向左 |
| `yaw_rate` | 转向角速度，正数左转 |
| `duration` | 持续时间，单位为秒；`0` 表示持续运动 |

持续运动后必须执行 `stop` 停止。

## 8. 验收结果

| 检查项 | 结果 |
| --- | --- |
| Ubuntu 22.04 + ROS 2 Humble | 通过 |
| R1 26DOF 模型与关节映射 | 通过 |
| 启动直立保持 | 通过 |
| R1 `sport` 服务 | 通过 |
| 前进、后退、横移、转向、停止 | 通过 |
| Release 完整编译 | 通过 |

## 9. 主要目录

| 路径 | 用途 |
| --- | --- |
| `simulate/` | C++ MuJoCo 仿真器和 R1 控制客户端 |
| `simulate_python/` | 宇树官方 Python 仿真器 |
| `unitree_robots/r1/` | R1 模型、网格和场景 |
| `example/` | 宇树官方示例程序 |
| `terrain_tool/` | 地形生成工具 |

R1 相关核心文件：

- `simulate/src/r1_high_level_bridge.h`：R1 课程运动控制与 `sport` 服务；
- `simulate/src/r1_loco_client.cpp`：R1 命令行控制客户端；
- `simulate/src/unitree_sdk2_bridge.h`：R1 DDS 状态与控制桥接；
- `unitree_robots/r1/R1_C++.xml`：R1 26DOF MuJoCo 模型。

## 10. 仿真与真机边界

当前运动层沿用课程旧 G1 工程的稳定演示方式：MuJoCo 中保持浮动基座直立，并根据速度指令更新位姿和步态。该实现用于验证课程流程和上层接口，不属于可部署到真机的动力学步态控制器。

部署 R1 真机时必须：

- 使用宇树官方 R1 运动服务和 SDK；
- 使用真机网卡和真机要求的 DDS domain；
- 按宇树安全流程完成吊装、急停和低速测试；
- 禁止将仿真的浮动基座保持逻辑编译或部署到真机。

## 参考资料

- [宇树 unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco)
- [宇树 unitree_sdk2](https://github.com/unitreerobotics/unitree_sdk2)
- [宇树 R1 开发文档](https://support.unitree.com/home/zh/R1_developer)
- [ROS 2 Humble 文档](https://docs.ros.org/en/humble/)
- [MuJoCo 文档](https://mujoco.readthedocs.io/en/stable/overview.html)
