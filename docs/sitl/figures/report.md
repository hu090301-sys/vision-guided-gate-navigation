# 遥测量化结果

- 来源：`docs/sitl/2026-12-04_sitl_end_to_end.tlog`
- 时间轴时长：**41.51 s**（从任务首个事件与遥测首帧中更早者起算）
- 遥测跨度：**41.05 s**（遥测首帧到末帧），报文 **11391** 条
- 速度设定点：**42** 条
- 解锁尝试：**229** 次（含陀螺稳定期的拒绝重试）
- 相对高度：min **-0.008 m** → max **1.548 m** → 末值 **0.021 m**
- 状态路径：`CONNECT → SET_GUIDED → ARM → TAKEOFF → SEARCH_RING → ALIGN_RING → PASS_RING → LAND → FINISH`

## 指令序列

- t=   0.53s  DO_SET_MODE
- t=   0.64s  COMPONENT_ARM_DISARM  ×229
- t=  27.13s  NAV_TAKEOFF
- t=  35.43s  NAV_LAND

## 图

![altitude](altitude.png)

![velocity](velocity.png)
