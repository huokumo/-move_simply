# Unitree G1 MuJoCo 运动控制仿真

本仓库整合了宇树 **G1** 人形机器人的两个部分：

- `unitree_mujoco/` —— 基于 MuJoCo 的 G1 仿真器，以及高层运动控制桥接（`g1_high_level_bridge.h`）
- `unitree_sdk2/` —— Unitree SDK2 源码，以及修改后的 `g1_loco_client` 运动控制客户端

通过 DDS 高层运动控制接口，可以在仿真环境中实现 G1 的站立、前进、后退、横移、原地转向等动作，动作完成后保持当前位置与朝向。

---

## 环境要求

- 操作系统：**Ubuntu 22.04**（64 位，x86_64）
- 编译工具：cmake、g++（下文会自动安装）
- 本仓库的 G1 步态仿真为纯 C++ + DDS 实现，**编译与运行不依赖 ROS 2**；机器上已装 ROS 2 Humble 也完全兼容、无冲突

---

## 第一步：克隆代码

```bash
git clone https://github.com/huokumo/-move_simply.git
cd -move_simply
```

---

## 第二步：安装系统依赖

```bash
sudo apt update
sudo apt install -y cmake g++ build-essential wget \
  libyaml-cpp-dev libeigen3-dev libboost-all-dev libfmt-dev \
  libspdlog-dev libglfw3-dev
```

---

## 第三步：安装 MuJoCo 3.3.6

下载并解压到 `~/.mujoco`：

```bash
mkdir -p ~/.mujoco
cd ~/.mujoco
wget https://github.com/google-deepmind/mujoco/releases/download/3.3.6/mujoco-3.3.6-linux-x86_64.tar.gz
tar -xzf mujoco-3.3.6-linux-x86_64.tar.gz
```

解压后得到 `~/.mujoco/mujoco-3.3.6` 目录。

---

## 第四步：编译并安装 unitree_sdk2

```bash
cd unitree_sdk2
mkdir -p build && cd build
cmake .. -DCMAKE_INSTALL_PREFIX=/opt/unitree_robotics
make -j$(nproc)
sudo make install
```

编译完成后：

- SDK 库与头文件已安装到 `/opt/unitree_robotics`
- `g1_loco_client` 控制客户端位于 `unitree_sdk2/build/bin/`

---

## 第五步：编译 unitree_mujoco 仿真器

```bash
cd ../../unitree_mujoco/simulate
ln -s ~/.mujoco/mujoco-3.3.6 mujoco
mkdir -p build && cd build
cmake ..
make -j$(nproc)
```

编译完成后，仿真器可执行文件为 `./unitree_mujoco`。

---

## 第六步：启动 G1 仿真

```bash
cd unitree_mujoco/simulate/build
./unitree_mujoco
```

仿真器默认加载 **G1** 机器人（`config.yaml` 中 `robot: "g1"`、DDS domain `0`、回环网卡 `lo`）。看到 MuJoCo 窗口中 G1 机器人出现，即表示仿真启动成功。

---

## 第七步：运动控制命令

**另开一个终端**，进入 `unitree_sdk2/build/bin`：

```bash
cd unitree_sdk2/build/bin
```

以下所有命令都需要带 `--network_interface=lo`。

### 命令 → 动作对照表

| 命令 | 动作 |
| --- | --- |
| `./g1_loco_client --stand_up --network_interface=lo` | 站立 |
| `./g1_loco_client --start --network_interface=lo` | 启动站立 / 运动模式 |
| `./g1_loco_client --move="0.3 0 0" --network_interface=lo` | 持续前进 |
| `./g1_loco_client --move="-0.3 0 0" --network_interface=lo` | 持续后退 |
| `./g1_loco_client --move="0 0.2 0" --network_interface=lo` | 持续横移（右） |
| `./g1_loco_client --move="0 -0.2 0" --network_interface=lo` | 持续横移（左） |
| `./g1_loco_client --move="0 0 0.8" --network_interface=lo` | 持续原地左转 |
| `./g1_loco_client --move="0 0 -0.8" --network_interface=lo` | 持续原地右转 |
| `./g1_loco_client --stop_move --network_interface=lo` | 停止运动（保持当前位置与朝向） |
| `./g1_loco_client --set_velocity="0.3 0 0 2" --network_interface=lo` | 定时前进 2 秒 |
| `./g1_loco_client --set_velocity="0 -0.2 0 1" --network_interface=lo` | 定时横移 1 秒 |
| `./g1_loco_client --set_velocity="0 0 0.8 2" --network_interface=lo` | 定时原地左转 2 秒 |
| `./g1_loco_client --squat --network_interface=lo` | 下蹲 |
| `./g1_loco_client --sit --network_interface=lo` | 坐下 |
| `./g1_loco_client --high_stand --network_interface=lo` | 高位站立 |
| `./g1_loco_client --low_stand --network_interface=lo` | 低位站立 |
| `./g1_loco_client --balance_stand --network_interface=lo` | 平衡站立 |
| `./g1_loco_client --damp --network_interface=lo` | 阻尼（卸力） |
| `./g1_loco_client --zero_torque --network_interface=lo` | 零力矩 |
| `./g1_loco_client --get_fsm_id --network_interface=lo` | 查询状态机 ID |
| `./g1_loco_client --get_phase --network_interface=lo` | 查询运动相位 |

### 参数说明

`--move="vx vy yaw"` 中三个数值依次为：

- `vx` —— 前进速度（正值前进，负值后退）
- `vy` —— 横移速度（正负对应左右横移）
- `yaw` —— 原地转向角速度（正负对应左右转向）

`--move` 为**持续运动**，需要 `--stop_move` 停止；
`--set_velocity="vx vy yaw 时长"` 为**定时运动**，比 `--move` 多一个持续秒数。

> 提示：如果横移 / 转向方向与预期相反，对调对应数值的正负号即可。

---

## 常见问题

**Q：仿真窗口打开后机器人不动？**
先确认已执行 `--start` 或 `--stand_up`，再执行 `--move` 命令。

**Q：提示找不到 `unitree_sdk2`？**
说明 SDK 未安装到 `/opt/unitree_robotics`，请回到第四步重新 `make install`。

**Q：编译 unitree_mujoco 时找不到 MuJoCo？**
确认第五步的软链接已创建：`unitree_mujoco/simulate/mujoco` 应指向 `~/.mujoco/mujoco-3.3.6`。

---

## 致谢

本仓库基于 [unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco) 与 [unitree_sdk2](https://github.com/unitreerobotics/unitree_sdk2) 修改。
