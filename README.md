# Tron2 GUI

**在同一个浏览器工作空间里，为 TRON2 双臂规划路径、接入真机或 Isaac Lab，也可以读取和控制移动版的底盘与升降柱。**

A community GUI for LimX TRON2 fixed and mobile dual arms. Plan offline, connect to a physical robot, or run RoboDojo tasks in Isaac Lab. [English quick start](docs/quickstart.en.md) · [操作手册](docs/studio.md) · [真机接入](docs/studio-sources.md) · [Isaac Lab](docs/isaac.md)

![Tron2 GUI 离线工作空间，黄色夹爪是目标，蓝色手臂是逆解预览，右侧可编辑目标位姿](docs/studio.png)

## 第一次使用

安装 [uv](https://docs.astral.sh/uv/getting-started/installation/) 和 Git。推荐 Python 3.12。Apple Silicon 上建议使用 macOS 15 或更高版本以匹配 OMPL。

```bash
git clone https://github.com/bcTiann/tron2-gui.git
cd tron2-gui
uv run --locked tron2-gui
```

浏览器会打开 [本地工作空间](http://127.0.0.1:8767/)。默认离线，首次运行自动下载并校验[机器人模型](NOTICE.md)。端口占用时加 `--port 8768`。也可以先运行 `uv run --locked tron2-gui --fetch-model`，复制打印出的模型目录，在另一台已装好依赖的机器上用 `--model-dir /path/to/DACH_TRON2A` 指定它。

### 206 / 560 真机点云

Git 源码包含 [206 和 560 的实测三相机标定及 SSH 检查步骤](calibration/README.md)。在仓库根目录将以下两个地址换成实际主控和相机电脑地址，确认 SSH 免密登录后运行。核对完整编号，点击「连接真机」。仅用于相机安装未变的对应设备，其他设备请使用自己的标定。

```bash
uv run --locked --extra camera tron2-gui --detect --read-only \
  --robot-host robot.local --camera-host user@camera.local \
  --profiles calibration/robots.json
```

### 切换机器人

macOS 双击 [Tron2-GUI.command](Tron2-GUI.command)。选 1 或 2 离线预览，选 3 只读，选 4 整机控制，选 5 仅移动平台。连接真机时输入主控地址，设备编号留空即可自动识别。

| 机型 | 离线预览 | 机型差异 |
| --- | --- | --- |
| A · 固定双臂 | `uv run --locked tron2-gui` | 固定基座与桌面模型。真机运动需要匹配的标定包 |
| B · 移动双臂 | `uv run --locked tron2-gui --mobile` | 加载底盘、升降柱和 B 型双臂。默认关闭桌面碰撞模型 |

**同一个地址换机器人**时，先在顶栏断开连接，在启动终端按 Ctrl+C 退出。换好设备后再次运行同一条命令，将 `robot.local` 换成主控地址。

```bash
uv run --locked tron2-gui --detect --robot-host robot.local
```

启动时只查询一次主控的 `/get_robot_info`，根据软件编号选择机型。顶栏显示所选模型，点击「连接真机」才开始接收 SDK 反馈。默认只读。识别失败时可以[手动指定编号或配置两台设备](docs/hardware.md#profiles)。运行中不会跟随 IP 变化自动换机或沿用旧轨迹。

[移动版操作指南](docs/hardware.md)包含底盘、升降和双臂控制。移动版 MoveP / MoveL 需要另装配套预览器。实机只验证了反馈，运动指令使用模拟主控测试。移动 Isaac 实验不在此版本中。固定版仍保留[经典示教器](docs/classic.md)。

### 后台资源

工作空间在第一个浏览器连接后加载网格并开始规划。关闭最后一个页面会暂停自动扫描，重新打开会继续。默认连续 30 分钟没有页面连接时，空闲服务会退出，未保存的目标和路径会丢失。有活动的设备连接、Isaac 仿真、执行任务或已编排的序列时，服务会保留。用 Ctrl+C 主动退出。

- `uv run --locked tron2-gui --idle-timeout 300` 将空闲期限改为 5 分钟。
- `uv run --locked tron2-gui --idle-timeout 0 --no-browser` 让服务常驻，首次连接后允许后台扫描。只加 `--no-browser` 会关闭自动打开浏览器的功能，仍有空闲期限。

如果用进程管理器运行，请避免同时设置空闲退出和无条件重启。端口已被占用时，先检查已有实例。

**需要单独下载 TRON2 主控升级包吗？** 下表这些常用方式都不用。真机使用机器人上已安装的控制器，默认仿真使用仓库提供的驱动。只有选用[外部运动规划库或特定控制器后端](integrations/robodojo/README.md#planner)时，才需要另行提供相应运行库或后端。

| 我想做什么 | 还要准备什么 |
| --- | --- |
| 离线规划、扫描可达空间 | 只需上述安装，初次下载需要网络 |
| 读取真机关节和夹爪反馈 | 可达的主控地址、完整设备编号，使用只读模式 |
| 移动版整机 | B 型主控及完整软件编号，整机用 `--mobile --enable-motion`，仅底盘与升降用 `--enable-mobile` |
| 移动版三路 RGB-D 与点云 | 安装 `camera` 依赖并配置 `camera_host`。支持俯视图、指尖剖面与[外参对比](docs/studio-sources.md#mobile-rgbd)，估算或借用的外参仅供预览 |
| 固定版双臂运动、三路 RGB-D 与点云 | 双臂运动需要匹配的标定目录和标定包。相机还需要 camera 依赖和相机电脑 SSH 权限 |
| 接入 Isaac Lab 仿真 | Linux GPU 主机、SSH、RoboDojo 环境与资产、camera 依赖。自带三路虚拟相机，无需真机或标定包 |

![Tron2 GUI 的真机和仿真数据流，控制指令发给选中的来源，关节反馈与三路 RGB-D 返回工作空间](docs/connections.svg)

## 连接固定版真机

先在同一网络中读取反馈。将两个变量改成设备实际值，主控端口默认是 5000。

```bash
export ROBOT_HOST=robot.local
export ROBOT_ID=DACH_TRON2A_EXAMPLE
uv run --locked tron2-gui --studio-sources --read-only \
  --robot-host "$ROBOT_HOST" --robot-id "$ROBOT_ID"
```

在顶栏选择 **连接真机 / Connect robot**。此命令只读，不需要相机电脑。要看头部和左右腕画面、点云及指尖剖面，请按[标定与完整启动命令](docs/studio-sources.md#runtime)接入相机。在 High Level Dev 下显式启用 `--enable-motion` 后，可操作夹爪、头部、双臂预设和路径执行。直连段使用 MoveJ，多路点绕行使用 ServoJ。

> **执行前请核对顶栏来源和实际环境。** 真机控制模式下，夹爪、头部和预设可以直接下发。点云中的物体、手持物不会自动成为规划障碍。模型允许夹指与桌面沿竖直方向最多重叠 6 cm，这个几何容差不表示真实夹指可压缩的距离。

## 连接 Isaac Lab

先在仿真主机按 [RoboDojo 安装说明](integrations/robodojo/README.md)配置运行环境、导入机器人模型并准备任务资产。已有环境请更新远端 overlay。桌面端将示例主机名和路径换成自己的，运行以下命令。

```bash
uv run --locked --extra camera tron2-gui --studio-sources \
  --isaac-host user@gpu-box --isaac-root /srv/RoboDojo-TRON2 --isaac-task stack_bowls
```

在顶栏选择 **连接仿真 / Connect Isaac Lab**。纯仿真自动使用头部和左右腕虚拟 RGB-D 相机，无需设备编号、主控包或相机标定文件。使用实测参数或同时配置真机时见[仿真相机说明](docs/isaac.md)。

- 可切换叠碗、叠积木、挂杯子、推 T 形块、装箱和插试管，支持换布局与重置。
- 默认手臂驱动使用显式 PD 与重力补偿，夹爪支持开度、速度和力度。接触和滑动由 PhysX 求解，不需要夹爪固件。
- 配置两种来源后，可以在同一页面切换。黄色目标夹爪保留，规划起点、相机画面和点云改用新来源。只切换来源不会发出运动指令。

## 如何看懂可达点

拖动黄色目标夹爪或调整右侧六自由度，观察蓝色手臂的逆解预览。**绿色点的含义取决于判定条件**。A 检查关节限位，B 再检查终点碰撞，C 还要从当前起点找到路径。B 通过的点仍可能找不到路径。

如果抓取位置固定、手腕方向可以调整，打开 **偏航 / Yaw**。保持俯仰和横滚，每隔 15° 检查一个方向。点选色块或球体，查看 24 个方向中哪些有可用终点、哪些能直连或需要绕行。

![偏航扫描示例，色块表示不同位置可用的偏航角数量](docs/yaw.png)

更多操作见[工作空间手册](docs/studio.md)、[限位对比](docs/reach.md)和[移动双臂](docs/hardware.md)。

## 开发

```bash
uv sync --locked --extra camera
.venv/bin/tron2-gui --mobile --fetch-model
.venv/bin/python -m unittest discover -s tests
node --test tests/*.cjs
(cd integrations/robodojo/overlay && ../../../.venv/bin/python -m unittest discover -s tests)
uv build
```

从 [TRON2 Pose Studio](https://github.com/bcTiann/tron2-pose-studio) 升级时，请使用独立虚拟环境。保留了 `tron2_pose_studio` Python 导入名和旧模型缓存位置。

独立社区项目。源代码采用 [MIT 许可](LICENSE)。机器人模型、仿真资产和外部运行库各自遵循上游条款，见 [NOTICE](NOTICE.md)。
