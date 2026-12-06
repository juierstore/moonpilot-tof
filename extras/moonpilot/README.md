# extras/moonpilot — MoonPilot H743VI 硬件参考资料

这里放 MoonPilot（STM32H743VI）飞控的硬件资料，**不含代码**：

```
moonpilot_px4_pinmap.md      引脚对照表（UART / SPI / I2C / ADC / PWM）
moonpilot_px4_pinmap.xlsx    同一份表的 Excel 版
```

板级目标和机型已经移出 `extras/`，改成和 PX4 源码树同构的标准路径，
由 `tools/apply_to_px4.py` 直接安装：

| 内容 | 仓库路径 | 安装到 |
|---|---|---|
| 板级目标 `moonpilot/tof` | `boards/moonpilot/tof/` | `<PX4>/boards/moonpilot/tof/` |
| 机型 `MoonPilot TOF DXJ` | `ROMFS/px4fmu_common/init.d/airframes/4002_moonpilot-tof-dxj` | `<PX4>/ROMFS/px4fmu_common/init.d/airframes/` |

```bash
python3 tools/apply_to_px4.py \
    --px4-root ~/px4/PX4-Autopilot \
    --board moonpilot/tof \
    --airframe 4002_moonpilot-tof-dxj
```

## 板级串口（来自 `大小姐px4固件外设表.docx`）

| UART | 设备节点 | 功能 | 逻辑串口 | SENS_TOFMS_CFG |
|---|---|---|---|---|
| USART1 | `/dev/ttyS0` | TEL1 + nsh console + bootloader（TX 接 VTX 控制脚） | TELEM 1 | 101 |
| USART2 | `/dev/ttyS1` | GPS2（PD5/PD6，U11.6） | GPS 2 | 202 |
| USART3 | `/dev/ttyS2` | GPS1（PD8/PD9） | GPS 1 | 201 |
| UART4 | `/dev/ttyS3` | TEL2（PB9/PB8，U11.3/4） | TELEM 2 | 102 |
| USART6 | `/dev/ttyS4` | RC 输入（PC6/PC7，U15） | Radio Controller | 300 |
| UART7 | `/dev/ttyS5` | TEL3（PE8/PE7，带 RTS/CTS） | TELEM 3 | 103 |
| UART8 | `/dev/ttyS6` | TEL4（PE1/PE0） | TELEM/SERIAL 4 | 104 |

TOFSense 只需要 RX（传感器 → 飞控），默认接 USART2 RX（PD6），即 `SENS_TOFMS_CFG = 202`。
