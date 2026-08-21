# 宇树 R1 26DOF MuJoCo 课程仿真

本分支在宇树官方 `unitree_mujoco` 基础上增加 R1 26DOF 模型、DDS 桥接和课程用高层运动控制，已经实现：

- 启动后保持站立，不再直接倒地；
- 前进、后退、横移、原地转向和停止；
- R1 官方 `sport` 服务调用方式；
- 可指定 DDS domain 和网卡的命令行控制客户端；
- 头部俯仰、偏航两个自由度。

> 当前运动层用于课程仿真的稳定演示：MuJoCo 中保持浮动基座直立，并根据速度指令更新机器人位姿和步态。真机部署必须调用宇树 R1 官方运动服务与安全接口，不能把仿真的基座保持代码部署到真机。

## 环境

| 组件 | 版本或要求 |
| --- | --- |
| Ubuntu | 22.04 LTS |
| MuJoCo | 3.3.6 |
| unitree_sdk2 | 安装到 `/opt/unitree_robotics` |
| 编译器 | GCC，支持 C++17 |

## 获取代码

```bash
git clone -b r1-mujoco https://github.com/huokumo/-move_simply.git unitree_mujoco
cd unitree_mujoco
```

`r1-mujoco` 是本项目的 R1 独立开发分支，仓库原来的 `main` 分支不会被覆盖。

## 安装依赖

```bash
sudo apt update
sudo apt install -y \
  libyaml-cpp-dev \
  libspdlog-dev \
  libboost-all-dev \
  libglfw3-dev
```

安装 `unitree_sdk2`：

```bash
cd ~
git clone https://github.com/unitreerobotics/unitree_sdk2.git
cmake -S unitree_sdk2 -B unitree_sdk2/build \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX=/opt/unitree_robotics
cmake --build unitree_sdk2/build -j2
sudo cmake --install unitree_sdk2/build
```

下载并解压 MuJoCo 3.3.6 后建立软链接：

```bash
cd ~/unitree_mujoco/simulate
ln -s ~/.mujoco/mujoco-3.3.6 mujoco
```

## 编译

```bash
cd ~/unitree_mujoco/simulate
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j2
```

## 启动 R1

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

启动成功后应看到：

```text
server started. name:sport
Initialized R1 26-DOF upright pose
```

## 控制 R1

保持仿真终端运行，另开一个终端：

```bash
cd ~/unitree_mujoco/simulate

# 查看状态
./build/r1_loco_client 1 lo status

# 站立
./build/r1_loco_client 1 lo stand

# 前进 3 秒
./build/r1_loco_client 1 lo move 0.2 0 0 3

# 向左横移 3 秒
./build/r1_loco_client 1 lo move 0 0.15 0 3

# 原地左转 3 秒
./build/r1_loco_client 1 lo move 0 0 0.5 3

# 持续前进，直到收到 stop
./build/r1_loco_client 1 lo move 0.2 0 0 0
./build/r1_loco_client 1 lo stop
```

`move` 参数依次为：

```text
vx  vy  yaw_rate  duration
```

- `vx`：前后速度，正数前进；
- `vy`：左右速度，正数向左；
- `yaw_rate`：转向角速度，正数左转；
- `duration`：持续时间，单位为秒；设为 `0` 时持续运动，直到执行 `stop`。

## 当前验收状态

| 检查项 | 结果 |
| --- | --- |
| R1 26DOF 模型与关节映射 | 通过 |
| 启动直立保持 | 通过 |
| R1 `sport` 服务 | 通过 |
| 前进、横移、转向、停止 | 通过 |
| Release 完整编译 | 通过 |

## 主要改动

```text
bf801c8 Add R1 26DOF head and DDS bridge
9b1b502 Fix R1 upright startup and locomotion bridge
14f5443 Add domain-aware R1 locomotion client
```

主要文件：

- `unitree_robots/r1/`：R1 模型、网格与场景；
- `simulate/src/r1_high_level_bridge.h`：R1 课程运动控制与 `sport` 服务；
- `simulate/src/r1_loco_client.cpp`：R1 命令行控制客户端；
- `simulate/src/unitree_sdk2_bridge.h`：R1 DDS 底层状态桥接。

## 上游项目

- [宇树 unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco)
- [宇树 unitree_sdk2](https://github.com/unitreerobotics/unitree_sdk2)
- [宇树 R1 开发文档](https://support.unitree.com/home/zh/R1_developer)
- [MuJoCo 文档](https://mujoco.readthedocs.io/en/stable/overview.html)
