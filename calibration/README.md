# 206 / 560 实测相机标定 · Measured camera profiles

仅供原安装状态的 DACH_TRON2A_206（2026-12-09）与 DACH_TRON2B_560（2026-12-30）使用。头部、左腕、右腕分别保存内参、畸变、安装变换和适用的关节补偿。每台设备的 bundle.json 保留标定时的误差指标。更换相机、支架或调整安装位置后需复验。请勿通过改编号套用到其他机器人。

## 从 Git 仓库根目录启动

需要 Git、uv 和到主控与相机电脑的网络连接。将两个示例地址换成实际值。相机端需发布 ROS 2 彩色、深度、CameraInfo 和关节数据。请使用自己的 SSH 凭据。先核实相机主机指纹并配置 SSH 密钥，下面的 SSH 检查应能直接输出 OK。

```bash
export ROBOT_HOST=robot.local
export CAMERA_HOST=user@camera.local
export NO_PROXY="localhost,127.0.0.1,$ROBOT_HOST,${NO_PROXY:-}"
export no_proxy="$NO_PROXY"
ssh -o BatchMode=yes "$CAMERA_HOST" 'echo OK'
uv run --locked --extra camera tron2-gui --detect --read-only \
  --robot-host "$ROBOT_HOST" --camera-host "$CAMERA_HOST" \
  --profiles calibration/robots.json
```

核对完整编号后点击「连接真机」，打开「相机 / RGB-D」，检查顶栏 3D 帧率和点云来源。只有 RGB 时，请检查深度与关节时间同步。若主控识别失败，检查 8888 和 5000 端口。此命令不启用运动控制。直接离线启动不会显示实时点云。

配置路径以仓库根目录为基准。Git 克隆包含此目录，单独安装 wheel 后需要另外取得此目录。已有本地配置的用户仍可沿用自己的文件，请勿重复传入同一选项。没有随附原始采集记录、私有程序、登录信息或独立相机支架网格。

## English

Run the commands above from the repository root with your controller and SSH camera host. Use only the two matching devices with unchanged camera mounts. Confirm the detected ID and click **Connect robot**. Check the **RGB-D** panel and 3D frame rate. This read-only workflow needs working SSH key authentication and live ROS 2 streams. Camera poses use OpenCV axes and metres. Revalidate after hardware changes.

The shared assembly URDF and reduced FK configuration come from [tron2_camera_calibration](https://github.com/zengxiong111/tron2_camera_calibration/tree/6f48486) under the accompanying [MIT license](LICENSE). GUI rendering uses the separately downloaded LimX meshes. Measurements are operator supplied.
