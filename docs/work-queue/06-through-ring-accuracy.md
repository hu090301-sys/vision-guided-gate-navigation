# 06 穿环精度：让整机真正从环内通过

**状态：已完成（2026-12-04）**

## 背景：符号修对了，但还没穿过去

队列 03 用按位姿渲染的相机实测了视觉闭环，并把 `ex→vy`、`ey→vz` 的轴映射缺陷
修好了：对准从 20 s 超时变成 8.21 s 进容差，横向偏差从 1.866 m 降到 0.252 m。

但两次运行**都没有真正穿过环**：

| | 改前 | 改后 |
| :--- | :--- | :--- |
| 距环心 | 1.944 m | 0.756 m |
| 环半径 | 0.5 m | 0.5 m |
| 穿过 | 否 | **否** |

改后纵向偏差反而从 0.545 m 增到 0.712 m。横向的 1.6 m 改善证明符号是对的；
剩下的缺口在这一项里解决。

## 根因（两条，都不是"参数没调好"）

1. **垂直通道一个 PID 吃两种量纲**。`pid_z` 在搜索阶段收 `alt_error`（米）、
   在对准阶段收 `ey`（像素），`kp=0.5` 对像素意味着 10 px 死区外任何误差都饱和到
   ±1.0 m/s。轨迹上表现为高度在 0.39–1.73 m 之间往复，幅度 1.34 m——自激振荡。
   对准判据（连续几帧进 30 px）被振荡扫过就离开，把 1.73 m 的高度带进了穿环段。
2. **穿环段提前放弃视觉**。`PASS_RING` 一律按 `ring_visible=False` 盲飞，而环在
   3 m 外全程在视场内。对准留下的 30 px 残差（3 m 处约 0.16 m）被航向偏差放大，
   前飞 3 m 后变成几十厘米。

对应决策见 ADR-14（拆成 `pid_alt` / `pid_vert`）与 ADR-15（穿环段按可用性使用视觉）。

## 结果

三次冷启动（`--wipe`，每次新 SITL 进程），末状态全 `FINISH`，步数 458/458/459：

| 运行 | 横向偏差 | 纵向偏差 | 距环心 | 单边净空（扣机体 0.15 m） |
| :--- | ---: | ---: | ---: | ---: |
| pass1 | 0.053 m | 0.009 m | 0.054 m | 0.296 m |
| pass2 | 0.043 m | 0.007 m | 0.044 m | 0.306 m |
| pass3 | 0.001 m | 0.013 m | 0.013 m | 0.337 m |

判据扣了机体半径：`clearance = ring_radius − radial_offset − vehicle_radius`，
只有 ≥0 才算整机通过（`scripts/analyze_world_camera.py --vehicle-radius`）。
此前"环心到机体中心 < 环半径"是点机体口径，会把桨盘算在环外。

复现：

```bash
python scripts/run_sitl_trials.py --trials 3 \
    --sitl-bin <ardupilot>/build/sitl/bin/arducopter \
    --defaults <ardupilot>/Tools/autotest/default_params/copter.parm,simulation/gazebo_world/gate_sitl.parm \
    --config config/sitl_world_camera.yaml \
    --out docs/sitl/trials_world_camera.json

python scripts/analyze_world_camera.py docs/sitl/2026-12-04_sitl_world_camera_pass1.tlog \
    --mission-log docs/sitl/2026-12-04_sitl_world_camera_pass1.log \
    --ring-xyz 3.0,1.0,-1.0 --ring-radius 0.5 --vehicle-radius 0.15
```

## 改了什么，没改什么

改动只有两处结构：拆垂直通道、把 `PASS_RING` 的视觉可用性接回来。PID 增益、
`align_tolerance_px`、检测阈值都没动。

画面的边界：`world` 相机是针孔投影，无光照、无纹理、无镜头畸变；环心是理想化轮廓。真机没有
GPS、没有横向定位基准（`docs/architecture.md` §9），也没有量过相机安装位置——这一项已经做成
配置项（`camera_offset_body_xyz`），入库的三次运行按 0 处理。真机飞行本身还没有做。

## 已知残余

横向残差 0.001–0.053 m 主要来自 `PASS_RING` 期间的航向偏差（SITL 初始航向 353°，
即机头偏 −7°，前飞 3 m 在世界 y 上带约 0.37 m 偏斜，被视觉在视场窗口内压回去）。
若后续要进一步提高，可考虑在 `ALIGN_RING` 末尾增加一段偏航对准，而不是继续加大横向增益。
