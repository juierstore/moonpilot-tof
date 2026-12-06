# PX4 补丁

`tof_sense_ms.patch` 相对 **PX4 `v1.17.0`（d6f12ad1c4）** 生成，可直接
`git apply`；`corvon_743v2_tof.patch` 仍是相对 `v1.18.0-beta1` 的板级叠加补丁。

| 补丁 | 内容 | 应用位置 |
|---|---|---|
| `tof_sense_ms.patch` | 驱动 `src/drivers/distance_sensor/tof_sense_ms/`（9 个文件）+ `drv_sensor.h` 的 `DRV_DIST_DEVTYPE_TOFMS 0x9D` + 整板 `boards/moonpilot/tof/`（24 个文件）+ 机型 `4002_moonpilot-tof-dxj` 及其 `CMakeLists.txt` 注册 | PX4 源码根目录 |
| `corvon_743v2_tof.patch` | `boards/corvon/743v2/default.px4board` 打开驱动；`init/rc.board_defaults` 预置 TOF + CM5/uXRCE-DDS 参数 | PX4 源码根目录 |

```bash
cd ~/px4/PX4-Autopilot          # 已 checkout v1.17.0

git apply --check /path/to/patches/tof_sense_ms.patch
git apply         /path/to/patches/tof_sense_ms.patch

make moonpilot_tof_default -j"$(nproc)"
```

校验安装（推荐，幂等，按锚点插入，不依赖补丁上下文）：

```bash
python3 tools/apply_to_px4.py --px4-root ~/px4/PX4-Autopilot \
    --board moonpilot/tof --airframe 4002_moonpilot-tof-dxj --check
```

> 如果目标 PX4 版本的 `drv_sensor.h` 已经占用了 `0x9D`，或者板级文件上下文
> 已经变化，补丁可能不适用；此时用 `tools/apply_to_px4.py` 更稳妥。
