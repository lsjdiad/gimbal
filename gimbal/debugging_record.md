# 云台电机调试记录 — 2026-05-26

## 硬件架构

| 轴 | 电机 | CAN 总线 | MCU 引脚 | CAN ID (发送) | 反馈 ID (接收) |
|----|------|---------|----------|--------------|---------------|
| Yaw | DJI GM6020 | FDCAN1 | PD0(RX) / PD1(TX) | 0x1FE (电流命令) | 0x205 |
| Pitch | Damiao DM4310 | FDCAN2 | PB5(RX) / PB6(TX) | 0x01 (MIT 命令) | 0x00 (Master ID) |

## 当前配置

- `GIMBAL_STARTUP_TEST_MODE = 3` (两个电机正弦摆动测试)
- 控制周期：5ms (FreeRTOS 任务)
- CAN 波特率配置：Prescaler=24, TimeSeg1=2, TimeSeg2=2 (需验证 PLLQ 时钟源是否产生 1Mbps)

## Ozone 调试数据 (2026-05-26)

| 变量 | 值 | 含义 |
|------|-----|------|
| `gimbal_debug.mode` | 3 | G_TEST_MODE_BOTH，正确 |
| `gimbal_status.safe_count` | 131 | run_safe_output() 被调用了 131 次 |
| `gimbal_status.track_count` | ? | 未记录，需补充 |
| `gm6020.online` | 0 | GM6020 无反馈 |
| `gm6020.rx_count` | 0 | GM6020 无反馈 |
| `dm4310.online` | 0 | DM4310 无反馈 |
| `dm4310.rx_count` | 0 | DM4310 无反馈 |
| `dm4310.enabled` | 1 | 使能命令已发送 (HAL_OK) |
| `hfdcan1.ErrorCode` | 512 (0x200) | FDCAN1 有错误 |
| `hfdcan2.ErrorCode` | 0 | FDCAN2 无错误 |
| `hfdcan2.Instance->TXFQS` | 1250080 (0x131320) | FIFO 已处理 19 条消息，已空；TFCF=1 (传输冲突) |

## 诊断结论

### GM6020 (Yaw)
- **大概率接线问题** (用户自己判断)
- FDCAN1 ErrorCode=512 (0x200) 表示 CAN 总线有错误
- 可能原因：CAN 收发器未接、24V 供电异常、CAN 线序错误、终端电阻缺失

### DM4310 (Pitch)
- FDCAN2 TX FIFO 已成功发送 19 条消息（使能+MIT控制），但 FLUSH 后全部清空
- 滤波器配置为接收所有标准帧，仍 rx_count=0 → **完全没有反馈帧**
- 未使用过大淼调试助手改过 ID（默认 CAN ID=0x01, Master ID=0x00）
- 可能原因：CAN 收发器未接、24V 供电异常、CAN 线序错误、终端电阻缺失

### safe_count=131 的疑点
- 怀疑 UART1 RX (PA10) 悬空产生噪声，触发 GimbalDebug_ParseByte() 误改了 mode
- 需补充查看：gimbal_status.track_count、gimbal_debug.command_count、gimbal_debug.bad_command_count

## 待排查项

1. [ ] CAN 收发器芯片是否焊接/连接（SN65HVD230 或同类）
2. [ ] 24V 电源是否正常输出
3. [ ] CAN_H / CAN_L 线序是否对应
4. [ ] CAN 总线终端 120Ω 电阻是否接入
5. [ ] HSE 晶振频率确认（8MHz vs 25MHz），验证 CAN 波特率是否 1Mbps
6. [ ] DM4310 上电后手动转转子是否有电磁阻力
7. [ ] UART1 RX (PA10) 是否需要加上拉以避免噪声

## 关键文件

- 配置：[Core/Inc/gimbal_config.h](Core/Inc/gimbal_config.h)
- 主控逻辑：[Core/Src/gimbal_control.c](Core/Src/gimbal_control.c)
- 调试模块：[Core/Src/gimbal_debug.c](Core/Src/gimbal_debug.c)
- GM6020 驱动：[Core/Src/gm6020.c](Core/Src/gm6020.c)
- DM4310 驱动：[Core/Src/dm4310.c](Core/Src/dm4310.c)
- FDCAN 配置：[Core/Src/fdcan.c](Core/Src/fdcan.c)
- FreeRTOS 任务：[Core/Src/freertos.c](Core/Src/freertos.c)
- UART/Jetson 协议：[Core/Src/jetson_protocol.c](Core/Src/jetson_protocol.c)
