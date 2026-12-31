# 移动双臂 · Mobile platform

固定双臂和移动双臂都使用 `tron2-gui`。固定双臂的标定、真机控制与相机配置见[数据源指南](studio-sources.md)。移动模式面向带底盘和升降柱的设备，使用主控的软件编号。已在 2.8.7 上验证只读反馈。控制流程已用模拟主控测试，尚未实机运动验收。

<a id="profiles"></a>
## 识别机型和匹配本地配置

`tron2-gui --detect --robot-host robot.local` 向指定主控的 8888 端口发送一次只读 HTTP 请求。当前支持的两种配置按 `sn` 前缀选择，`DACH_TRON2A_` 对应固定双臂，`DACH_TRON2B_` 对应移动双臂。编号描述的是控制器配置，无法检测自行改装的底盘。请核对顶栏机型。SDK 仍按完整编号匹配设备。

- 8888 不可达时，去掉 `--detect`，改用 `--studio-sources --read-only --robot-id DACH_TRON2A_EXAMPLE` 或 B 型的完整编号。手动指定不能替代控制模式所需的主控状态核对。
- 可选的本地文件 `~/.config/tron2-gui/robots.json` 按完整编号绑定设备。把示例编号、路径和主机名换成自己的值。B 型未安装预览器时保留空对象 `{}` 即可。不要提交这个文件，也不要使用他人提供的可执行文件路径。

```json
{
  "DACH_TRON2A_EXAMPLE": {
    "calibration_root": "~/calibration",
    "bundle": "~/calibration/calibration_bundle.json",
    "camera_host": "user@camera.local"
  },
  "DACH_TRON2B_EXAMPLE": {
    "planner_exec": "~/.local/share/tron2-limx-arm64-b/studio-plan"
  }
}
```

统一的 macOS 启动器会读取上述文件。命令行显式指定文件，以下命令启用控制界面。

```bash
uv run --locked --extra camera tron2-gui --detect --robot-host robot.local \
  --profiles ~/.config/tron2-gui/robots.json --enable-motion
```

不需要相机时可删除 `camera_host`。配置里没有当前设备时会提示错误。未传 `--profiles` 的命令行仍按原有参数启动。两台机器共用地址时，结束旧工作空间再重新启动。不要在运行中拔换设备。

## 移动版专用启动器

安装 [uv](https://docs.astral.sh/uv/getting-started/installation/) 后在项目目录运行。macOS 可以双击 `Tron2-Mobile.command`。按回车默认离线，选 2 只读，选 3 控制整机，选 4 仅控制底盘和升降柱。双击入口默认页面为 http://127.0.0.1:8836/ 。命令行默认端口为 8767，可用 `--port` 指定。

```bash
uv run --locked tron2-gui --mobile
```

第一次会从逐际官方仓库下载并校验模型。可提前运行 `uv run --locked tron2-gui --mobile --fetch-model` 预热缓存。离线预览显示整机，缺失的反馈显示为横线。「底盘与升降」面板默认展开，点击顶栏同名按钮即可收起或打开。相机上线和展开路径详情都不会收起面板。点击面板顶部的「底盘」或「升降」可切换到对应控件。

### 只读连接

把下面两个示例值换成主控地址和完整软件编号。连接使用主控 SDK，默认端口 5000。无需登录算力盒。首次打开页面处于未连接状态，点击「连接」才建立设备连接。

```bash
export ROBOT_HOST=robot.local
export ROBOT_ID=DACH_TRON2B_EXAMPLE
uv run --locked tron2-gui --mobile --read-only \
  --robot-host "$ROBOT_HOST" --robot-id "$ROBOT_ID"
```

只读连接仅允许关节、夹爪、底盘和升降位置四种查询。设备标识不匹配时拒绝反馈。页面按主控提供的字段展示纵向速度、横摆角速度和高度。主控若提供升降速度、行程和限位，也会一起显示。当前接口没有提供独立轮速、舵角、横移速度或里程计，界面不会用指令积分推算底盘位置。

### 整机控制

先核对设备、场地、净空和实体急停，确保只有一个操作员。关闭上一个只读会话并用同一组变量启动。GUI 不会切换工作模式、上电或自动执行动作。

```bash
uv run --locked tron2-gui --mobile --enable-motion \
  --robot-host "$ROBOT_HOST" --robot-id "$ROBOT_ID"
```

整机模式需要完整的 `DACH_TRON2B_…` 编号。只需要底盘和升降时，将上面的 `--mobile --enable-motion` 换成 `--enable-mobile`，上身将保持只读。

1. 点击「连接真机」，确认反馈来自目标设备。控制还要核对主控端口 8888 的设备编号和上层开发者模式，要求主控 2.8.7 或以上、工作状态 ST_DEVED 或 ST_HOLDING、反馈有效、单个页面。条件满足后对应控制直接可用。连接本身不发运动指令。
2. 底盘按住方向键移动，松开后请求零速。六个方向包括前后、左右横移和左右旋转。滑块是比例，默认 20%。纯横移的默认阈值为 20%。「组合输入」可以直接指定 x、y、yaw 三个比例，各在 −1 到 1 之间，按住发送。组合输入使用自身数值。
3. 切到「升降」，拖动黄色滑块、输入目标高度，或用 ±1、±10 mm 微调。绿色刻度跟随反馈，黄色半透明模型显示保持当前关节角时上身会到达的位置。点击「对齐当前」清除预览。离线预览使用模型行程，真机使用设备反馈。预览只在当前窗口显示，不改变双臂规划起点，也不检查升降过程的碰撞。
   升降位置模式输入绝对高度和到达时间，范围按设备报告的行程校验。0 ms 表示最快到达。速度模式使用带正负号的 mm/s 和大于 0 的整数毫秒。先查看参数，再次点击才下发。主控应答表示已收到，实际结果看高度反馈。
4. 双臂控制要求主控处于 ST_DEVED。待平台停稳、反馈更新后，在关节面板选择左臂、右臂或双臂，从实测角度编辑，核对目标后点击「执行关节」或「执行双臂」。单臂 MoveJ 会保留另一臂实测关节角。头部和夹爪使用原有快捷面板。双臂任务独占 SDK 连接，结束后正常反馈恢复即可继续操作。
5. 离开前松开底盘按钮并从顶栏断开连接。Esc、收起面板、页面失焦或关闭会清除按住状态和待发指令。底盘按住期间需要持续收到浏览器信号，超时会尝试发送零速。连接中断时无法保证零速送达。**断开或底盘停止按钮都不能取消已经下发的升降命令，GUI 不能替代实体急停。**

### 移动版双臂

整机模式的工作空间可选左臂、右臂或双臂。选择「目标关节」可编辑 MoveJ 的关节角。「目标位姿」使用 GUI 原有逆解。使用 MoveP 或 MoveL 时，可以点「取当前位姿」将所选手臂的实测位姿填入编辑器，再按需修改目标。取当前位姿只更新预览。点击「执行 MoveP」或「执行 MoveL」才下发。

- 本地预览使用 B 型模型配套的离线规划器。macOS 启动器的整机模式默认查找 `~/.local/share/tron2-limx-arm64-b/studio-plan`。其他路径可通过环境变量 `TRON2_PLANNER_EXEC` 或命令行选项 `--planner-exec` 指定。预览器需兼容项目中 `station/movep.py` 的标准输入输出协议。仓库不包含私有运行库。未配置时保留 GUI 逆解和关节控制。
- 双臂模式下，预览器从同一起点分别计算左右臂，再按相同时间轴显示。真机使用一次 `request_movep` 或 `request_movel`，`target_group=2`，左臂在前，右臂在后。预览不能保证与主控双臂轨迹一致，MoveP 和 MoveL 不做 GUI 碰撞检查。
- 关节速度抖动只计入诊断。双臂按钮和预设不依赖瞬时静止标记。设备身份、反馈时效、主控模式、平台指令占用和下发时的实测起点仍会核对。

## 停底盘与可选的自动行驶联动

连接移动版后，顶栏「停车接管」和方向面板中央的停止键直接请求主控发送零速。默认独立运行，无需安装 Fast-RUA。其他程序仍可发送新的速度指令。

要同时中断 Fast-RUA，在启动双方前配置相同的随机 `TRON2_STOP_TOKEN`。例如，在启动两者的同一终端运行 `export TRON2_STOP_TOKEN="$(openssl rand -hex 32)"`。不同电脑分别配置同一个密钥，在 GUI 电脑运行 `ssh -N -L 127.0.0.1:48736:127.0.0.1:48736 user@bridge-host`，其中目标是运行真机桥接进程的主机。端口可通过 `TRON2_STOP_PORT` 指定。不要将密钥写入仓库。

联动时零速请求与停发通知并行发送。按住方向键时，收到对应设备的停发确认后才发送新方向，松开即请求零速。若显示「未确认自动控制停止」，请检查自动端，不能根据零速请求判断实车已停。本机双方使用同一份私有 ~/.config/tron2-stop/<设备编号>.token 时自动配对。任务退出后，方向键通过同一设备的文件锁检查控制权，无需切换开关。先确认实车停稳再手动移动。此功能不能替代硬件急停。要重新自动行驶，请从当前姿态启动新的移动任务。

**English.** Stop base requests zero velocity directly. With the optional stop token configured, it also interrupts the matching automation episode. Manual steering waits for that sender to exit. Check physical motion independently.

## 官方接口与模型

参见[逐际 TRON 2 SDK 第 3.6 节](https://www.limxdynamics.com/zh/documents/847884267345285120)。底盘和升降运动由主控完成。软件只校验参数、发送官方请求并显示回执与反馈。

| 功能 | 主控请求 | 参数 |
| --- | --- | --- |
| 关节直达 | `request_movej` | 左 7 + 右 7 个关节角 (rad)、时间 (s) |
| 点到点 | `request_movep` | target_group、pos、time |
| 直线 | `request_movel` | waypoints，每个路点含 target_group、poses、execution_duration |
| 头部与夹爪 | `request_moveh`、`request_set_limx_2fclaw_cmd` | 头部角度和时间，夹爪开度、速度、力度 |
| 底盘运动 | `request_chassis_move` | x、y、yaw 比例 |
| 指定高度 | `request_set_lifter_position` | position (mm)、duration (ms) |
| 指定速度 | `request_set_lifter_velocity` | velocity (mm/s)、duration (ms) |
| 底盘反馈 | `request_chassis_state` | 空对象 |
| 升降反馈 | `request_get_lifter_position` | 空对象 |

### 几何与验收范围

B 型整机使用逐际 DACH_TRON2B 的双臂与活动夹爪，拼接同版本 DAM_TRON2B 的底盘和升降柱碰撞几何。双臂规划按主控上报的行程和高度固定升降柱，以双臂基座为参考。主控返回 `fail_no_data` 时，升降面板显示无数据，升降指令不可用。若开机进入上层开发者模式后持续无数据，请检查升降柱是否完成找零。部分 2.8.7 设备在退出开发模式进入空闲时会向上找零，双臂也可能下滑。请由现场人员按[官方手册](https://www.limxdynamics.com/zh/documents/844648486841487360)确认支撑和净空后操作。GUI 持续读取反馈，不自动切换模式或发起找零。双臂和底盘仍可独立操作。此时模型沿用最近有效的升降高度，未取得过高度时按默认最大伸展显示。请核对实物净空，手臂控制不以升降高度或平台速度为前提。移动版默认关闭桌面碰撞模型，现场的桌面、障碍物和移动过程净空需人工核对。关节控制无需固定版相机标定。

实机只读测试中，空闲状态的主控末端位姿与关节正解曾明显不一致。执行依赖末端位姿的路径前，GUI 检查相应手臂的位置与姿态差异，达到 20 mm 或 10° 时阻止下发。这是 GUI 的一致性检查阈值。关节直达与关节预设沿用实测关节角和碰撞检查。实机运动尚未验收。

## 分享给同事

使用仓库中的启动器、源码、`uv.lock` 和模型校验清单即可。不要把设备编号、标定目录、缓存、现场画面或虚拟环境放到仓库。下载 ZIP 后若启动器没有执行权限，可在解压目录运行 `bash Tron2-Mobile.command`。Linux 和 macOS 都可以直接用上面的 uv 命令。
