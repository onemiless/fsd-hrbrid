# 独立 Black Panda 固件

仅用于 **Black Panda（STM32F413，硬件类型 0x03）**。板型在编译时固定。刷写前用原固件确认硬件类型。Dos（0x06）虽然同为 F4，镜像不可混用。Black 没有 C3 的主机、风扇、红外和相机时钟，监控和录像需要另接主机。

## 独立运行

Black M3.4.5 每次启动开启混控、速度编排、盲区氛围灯和 SL 模式。盲区氛围灯默认白天亮度 40%，夜间亮度 10%。SL 会改变发给辅助驾驶计算机的方向盘握持信号，不能据此判断实际握持情况。驾驶员仍需持续监督。保留原有的 OEM 空闲后才接通继电器的条件。

触摸需要 Bus 1 接入 Vehicle CAN，并收到标准帧 `0x3DF` 的第 4 字节。屏幕松手时按本次触摸的最大指数量切换一次。超过五指不执行，样本间隔超过 1.2 秒会丢弃前一次计数。

| 手势 | 动作 |
| --- | --- |
| 三指 | 切换混控，正在干预时平滑回正 |
| 四指 | 切换速度编排 |
| 五指 | 任意功能开启时全部关闭，全部关闭时全部开启 |

开关和主机下发配置只保留在 RAM 中。若连接了有已保存偏好的监控主机，主机会重新同步这些偏好。

### 混控（M3.4.5 台架版）

- 扭矩超过 0.5 Nm 才进入混控。回落到 0.4–0.5 Nm 时保留混控状态，叠加角逐渐归零。降至 0.4 Nm 或以下时进入回正流程。
- 常规介入恢复 M3.4.0 的扭矩映射和增益。18、30、60、90、120 km/h 的叠加角上限分别约为 14.5°、13.2°、8.8°、5.5°、4.4°。低于 7.2 km/h 时逐渐缩小上限，0.1 m/s 及以下直通。
- 回正时单步收回量最多 1°，临停上限和紧急直通优先。原厂转角快速增大且驾驶员反向施力时，按最近两帧的转角变化估算能否在接近横向加速度上限前回正。余量不足时先收回反向偏差。4.5 Nm 强制接管、制动、故障和 10 秒干预上限保持不变。

**仅供隔离台架验证**。合成回放在 20 m/s 下先施加 −2 Nm，随后原厂指令每 20 ms 增加 0.3°。与 M3.4.0 相比，回交时单帧变化从 6.6° 降至 0.4°。若原厂每帧增加 0.4°，已用满转角变化量，强制直通仍可能从 16.1° 跳到 24°。此时跳变与 M3.4.0 相同，大于 M3.4.2 的 6°。没有实车日志证明 FSD 退出率降低。

### 默认速度编排

| 车辆融合限速 (km/h) | 30 | 40 | 50 | 60 | 70 | 90 |
| --- | --- | --- | --- | --- | --- | --- |
| 巡航目标 (km/h) | 50 | 60 | 70 | 80 | 85 | 100 |

其他有效档位（5–145 km/h，每 5 km/h 一档）按原限速，例如 80 对应 80。在原车右滚轮空闲帧后 20 ms 内，差距达到 5 km/h 时请求滚动 5 格，剩余差距为 1 至不足 5 km/h 时请求滚动 1 格。每步调速前读取 `0x286` 的巡航设定值。已达到或超过目标、差距不足 1 km/h、设定值无效或过期时均不发调速请求。手动干预或反馈异常仍暂停至巡航退出。

这六档目标高于车辆识别限速 10–20 km/h。请在隔离台架或封闭场地验证，遵守实际道路限速。

## 构建与校验

分支附带[已签名应用](../dist/fsd_hybrid_black_f4.bin.signed)，SHA-256 为 `d0b0ce11759791af82b325ebde3e016c1dbb70c309113f021e205597dee71744`。使用预编译文件时跳过构建，刷写命令中的 `firmware/build/` 改为 `dist/`。


在仓库根目录执行。需要 GNU Make、Arm GNU Toolchain（含 newlib）、Python 3 和 `sha256sum`。

```sh
make -C firmware black
sha256sum firmware/build/fsd_hybrid_black_f4.bin.signed
```

`black` 会编译、签名并校验原始镜像、复位入口、版本和签名。只使用 `fsd_hybrid_black_f4.bin.signed` 作为应用镜像，起始地址为 `0x08004000`。它不含 bootstub，不能按整片镜像写入 `0x08000000`。

默认使用仓库公开的调试密钥。需要已有支持该密钥的 `ALLOW_DEBUG` bootstub。仅信任发布密钥的 bootstub 会拒绝该镜像。自有签名使用 `CERT=/path/to/key`，同时提供同路径的 `key.pub`（OpenSSH RSA 格式）。离线验签无法确定设备实际信任的密钥。

## 板级核对

[上游 Black 定义](https://github.com/commaai/panda/blob/998ac9d5d82f10d7dd926ac66800b1efa20ff9b2/board/boards/black.h) 与 Dos 使用相同的 CAN 收发器、SBU（PC0/PC3）和继电器（PC10/PC11）引脚。Black 单独将 PB1 拉低开启 USB 负载开关，将 PC5 和 PC12 拉低关闭 GPS，并按[上游电压采样](https://github.com/commaai/panda/blob/998ac9d5d82f10d7dd926ac66800b1efa20ff9b2/board/boards/white.h)将 PC2 电压乘以 11。

先在与车辆隔离的台架验证 USB 枚举、板型与版本、供电读数、线束正反向路由、继电器断电直通和故障释放。编译和签名检查无法验证这些硬件行为。

## USB 台架刷写

主机需要 libusb。仅连接一台目标设备，保持供电稳定并断开车辆线束。先只读核对板型和 UID。

```sh
python3 -m host.flash_panda firmware/build/fsd_hybrid_black_f4.bin.signed --transport usb --dry-run
```

确认输出为 `hw_type 3` 且 bootstub 信任签名后，以下命令会擦写应用区并检查重启后的版本与状态。

```sh
python3 -m host.flash_panda firmware/build/fsd_hybrid_black_f4.bin.signed --transport usb --expect-version fsd-hybrid-black-
```

若已进入 Panda bootstub，可加 `--skip-bootstub-enter`。多台设备需加 `--uid` 指定 24 位十六进制序列号。详见[主机刷写说明](../host/README.md)。
