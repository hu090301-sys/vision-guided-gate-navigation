# 遥测量化结果

- 来源：`docs/sitl/2026-12-03_sitl_end_to_end.tlog`
- 时间轴时长：**31.91 s**（从任务首个事件与遥测首帧中更早者起算）
- 遥测跨度：**31.67 s**（遥测首帧到末帧），报文 **8872** 条
- 速度设定点：**156** 条
- 解锁尝试：**152** 次（含陀螺稳定期的拒绝重试）
- 相对高度：min **-0.006 m** → max **1.557 m** → 末值 **0.098 m**
- 状态路径：`CONNECT → SET_GUIDED → ARM → TAKEOFF → SEARCH_RING → ALIGN_RING → PASS_RING → LAND → FINISH`

## 指令序列

- t=   0.32s  DO_SET_MODE
- t=   0.42s  COMPONENT_ARM_DISARM  ×152
- t=  15.97s  NAV_TAKEOFF

## 图

![altitude](altitude.png)

![velocity](velocity.png)
