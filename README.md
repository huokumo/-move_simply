# Unitree G1 MuJoCo 运动控制仿真

本仓库整合了 Unitree G1 人形机器人的 MuJoCo 仿真器和 SDK2 控制客户端：

- `unitree_mujoco/`：MuJoCo 仿真器及 G1 高层运动控制桥接。
- `unitree_sdk2/`：Unitree SDK2 源码及修改后的 `g1_loco_client`。

项目通过 DDS 高层运动控制接口实现 G1 站立、前后移动、横移和原地转向。编译与运行不依赖 ROS 2；已安装 ROS 2 Humble 的 Ubuntu 22.04 环境也可以使用。

## 已验证环境

- Ubuntu 22.04 x86_64
- CMake 3.22、GCC/G++ 11
- MuJoCo 3.3.6
- GLFW 3
- DDS domain `0`
- 网络接口 `lo`

课程平台镜像中的实测结果：

- `unitree_sdk2` 全部目标编译成功并安装到 `/opt/unitree_robotics`。
- `unitree_mujoco` 的 `jstest` 和 `unitree_mujoco` 目标编译成功。
- 启动后成功加载 `MuJoCo: g1_29dof scene`，G1 模型可正常运行。

## 1. 获取代码

仓库名以连字符开头，建议显式指定本地目录名，避免执行 `cd -move_simply` 时被 shell 当成参数：

```bash
git clone https://github.com/huokumo/-move_simply.git move_simply
cd move_simply
```

## 2. 安装系统依赖

```bash
sudo apt update
sudo apt install -y \
  build-essential cmake g++ wget \
  libyaml-cpp-dev libeigen3-dev libboost-all-dev libfmt-dev \
  libspdlog-dev libglfw3-dev
```

## 3. 安装 MuJoCo 3.3.6

```bash
MUJOCO_VERSION=3.3.6
mkdir -p "$HOME/.mujoco"
cd "$HOME/.mujoco"
wget -c \
  "https://github.com/google-deepmind/mujoco/releases/download/${MUJOCO_VERSION}/mujoco-${MUJOCO_VERSION}-linux-x86_64.tar.gz"
tar -xzf "mujoco-${MUJOCO_VERSION}-linux-x86_64.tar.gz"
cd -
```

安装目录应为 `$HOME/.mujoco/mujoco-3.3.6`。课程平台使用 root 用户运行时，实际目录是 `/root/.mujoco/mujoco-3.3.6`。

## 4. 编译并安装 unitree_sdk2

仓库已包含 SDK 编译需要的 `unitree_sdk2/include/unitree/common/log/` 头文件，不需要再从其他仓库手动复制。

```bash
cmake -S unitree_sdk2 -B unitree_sdk2/build \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX=/opt/unitree_robotics

cmake --build unitree_sdk2/build --parallel 2
sudo cmake --install unitree_sdk2/build
```

SDK 示例较多，完整编译需要一些时间。`--parallel 2` 已在课程平台镜像中验证；内存更小的环境可改成 `--parallel 1`，资源充足时可以调大。

编译完成后：

- SDK 库和头文件位于 `/opt/unitree_robotics`。
- G1 控制客户端位于 `unitree_sdk2/build/bin/g1_loco_client`。

## 5. 编译 unitree_mujoco

仿真器的 CMake 配置通过源码目录中的 `mujoco` 软链接查找 MuJoCo：

```bash
ln -sfn "$HOME/.mujoco/mujoco-3.3.6" \
  unitree_mujoco/simulate/mujoco

cmake -S unitree_mujoco/simulate \
  -B unitree_mujoco/simulate/build \
  -DCMAKE_BUILD_TYPE=Release

cmake --build unitree_mujoco/simulate/build --parallel 2
```

验证运行时动态库：

```bash
cd unitree_mujoco/simulate/build
ldd ./unitree_mujoco | grep "not found" || true
```

正常情况下上面的命令不会输出 `not found`。

## 6. 启动 G1 仿真

必须从构建目录运行，以便程序正确读取相对路径配置和机器人资源：

```bash
cd unitree_mujoco/simulate/build
./unitree_mujoco
```

默认配置位于 `unitree_mujoco/simulate/config.yaml`：

```yaml
robot: "g1"
domain_id: 0
interface: "lo"
```

看到标题为 `MuJoCo: g1_29dof scene` 的窗口和 G1 模型后，点击 MuJoCo 左侧 `Run` 即可开始仿真。

## 7. 发送运动控制命令

保持仿真器运行，另开一个终端：

```bash
cd move_simply/unitree_sdk2/build/bin
```

所有命令使用回环网卡 `lo`。先启动运动模式，再发送移动命令：

```bash
./g1_loco_client --start --network_interface=lo
```

| 命令 | 动作 |
| --- | --- |
| `./g1_loco_client --stand_up --network_interface=lo` | 站立 |
| `./g1_loco_client --start --network_interface=lo` | 启动站立/运动模式 |
| `./g1_loco_client --move="0.3 0 0" --network_interface=lo` | 持续前进 |
| `./g1_loco_client --move="-0.3 0 0" --network_interface=lo` | 持续后退 |
| `./g1_loco_client --move="0 0.2 0" --network_interface=lo` | 持续横移 |
| `./g1_loco_client --move="0 0 0.8" --network_interface=lo` | 持续原地转向 |
| `./g1_loco_client --stop_move --network_interface=lo` | 停止运动 |
| `./g1_loco_client --set_velocity="0.3 0 0 2" --network_interface=lo` | 前进 2 秒 |
| `./g1_loco_client --squat --network_interface=lo` | 下蹲 |
| `./g1_loco_client --sit --network_interface=lo` | 坐下 |
| `./g1_loco_client --high_stand --network_interface=lo` | 高位站立 |
| `./g1_loco_client --low_stand --network_interface=lo` | 低位站立 |
| `./g1_loco_client --balance_stand --network_interface=lo` | 平衡站立 |
| `./g1_loco_client --damp --network_interface=lo` | 阻尼/卸力 |
| `./g1_loco_client --zero_torque --network_interface=lo` | 零力矩 |
| `./g1_loco_client --get_fsm_id --network_interface=lo` | 查询状态机 ID |
| `./g1_loco_client --get_phase --network_interface=lo` | 查询运动相位 |

`--move="vx vy yaw"` 中：

- `vx`：前后速度。
- `vy`：横移速度。
- `yaw`：转向角速度。

`--move` 会持续运动，需要使用 `--stop_move` 停止；`--set_velocity="vx vy yaw 秒数"` 会在指定时间后停止。

## 常见问题

### 找不到 `unitree/common/log/log.hpp`

旧版本仓库缺少 SDK 日志头文件。拉取最新 `main`，确认目录存在后重新构建：

```bash
git pull
ls unitree_sdk2/include/unitree/common/log
cmake --build unitree_sdk2/build --parallel 2
```

### 找不到 `glfw_adapter.h` 或链接器找不到 `-lmujoco`

通常是 MuJoCo 软链接缺失，或者创建软链接后没有重新运行 CMake：

```bash
ln -sfn "$HOME/.mujoco/mujoco-3.3.6" \
  unitree_mujoco/simulate/mujoco
cmake -S unitree_mujoco/simulate -B unitree_mujoco/simulate/build
cmake --build unitree_mujoco/simulate/build --parallel 2
```

### 链接器找不到 `-lglfw`

```bash
sudo apt update
sudo apt install -y libglfw3-dev
```

安装后重新运行仿真器的 CMake 配置和构建命令。

### CMake 找不到 unitree_sdk2

确认 SDK 已安装：

```bash
test -f /opt/unitree_robotics/lib/cmake/unitree_sdk2/unitree_sdk2Config.cmake \
  && echo "unitree_sdk2 installed"
```

如果文件不存在，重新执行第 4 步的 `sudo cmake --install unitree_sdk2/build`。

### 仿真窗口未显示

MuJoCo 是图形程序，需要可用的 X11/桌面会话。在服务器或容器中请通过课程平台远程桌面、VNC 或其他图形显示环境运行。

## 上游项目

本仓库基于以下项目修改：

- [unitreerobotics/unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco)
- [unitreerobotics/unitree_sdk2](https://github.com/unitreerobotics/unitree_sdk2)
