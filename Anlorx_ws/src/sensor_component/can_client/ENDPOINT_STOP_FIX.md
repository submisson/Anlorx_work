# 车辆终点停车与前后向切换修复说明

## 根因

1. 反向段插值点 `direction=0` 被再次解释为前进。
2. 分段终点 `wait` 在同一周期就放行下一段，车辆未停稳。
3. 前后向切换超时会强制提交，即使 CAN 速度/四轮转角不为零。
4. 倒车终点的 `stop` 被改写为 `back`。
5. 滚动局部路径更新误清除到达锁存。
6. 到达位置后自动按终点航向执行原地左/右转。
7. NModel 底盘的平滑和速度保持让旧轮速/转角在停车后残留。

## 已修复

- 反向/同相路径方向在插值和滚动裁剪后保持一致。
- 分段切换先真实发布 WAIT，再等待最短 0.35 s 且连续 8 个零反馈周期。
- 前后向模式切换必须连续 5 个 CAN 零反馈周期；超时只报警。
- STOP/WAIT 原样传到底盘，速度和非原地转向角强制为零。
- 到达锁存绑定终点和方向，不因局部路径前端裁剪而解除。
- 自动起点/终点姿态转向默认关闭；显式 `direction=8` 仍保留。
- NModel 收到 stop/wait/急停后绕过平滑与速度保持，立即清零四轮指令和内部残留状态。

## 关键默认参数

```xml
<param name="finish_posture_adjust" value="false" />
<param name="enable_auto_start_pivot" value="false" />
<param name="enable_auto_end_pivot" value="false" />
<param name="state_switch_min_hold_sec" value="0.35" />
<param name="state_switch_zero_stable_cycles" value="8" />
<param name="mode_switch_zero_stable_cycles" value="5" />
<param name="mode_switch_timeout" value="2.0" />
<param name="zero_speed_eps" value="0.10" />
<param name="zero_angle_eps" value="3.0" />
```

## 验证

已通过源码结构、XML、关键逻辑断言和状态序列模拟。当前环境没有 ROS/catkin、CAN 总线及车辆硬件，因此未做 ROS 全量编译和实车闭环。现场请先做架空轮低速测试，再做空场低速测试。

`can_vehicle.launch` 默认 `vehicle_name=nmodel`，底盘硬停车旁路对应 NModel；若现场使用其他车型，LQR 仍会发送稳定的 stop/wait 零命令，但该车型控制器也应增加同类硬停车旁路。
