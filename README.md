# glofx-firmware-by-lsgd

For the updater software from GLO. — GLO FX 效果器升级器与固件下载入口。

## Latest release / 最新版本

**GLO FX v1.4.1 — Stability & Recovery Update**
https://github.com/zodboy/glofx-firmware-by-lsgd/releases/tag/v1.4.1

| 文件 / File | 用途 / Purpose |
| --- | --- |
| [GLO_Updater_v1.3.0_R3.3.exe](https://github.com/zodboy/glofx-firmware-by-lsgd/releases/download/v1.4.1/GLO_Updater_v1.3.0_R3.3.exe) | Windows 升级器，自带 esptool 5.2.0，无需 Python / Windows updater, bundles esptool 5.2.0, no Python needed |
| [GLO-v1.4.1-R3-update.glo](https://github.com/zodboy/glofx-firmware-by-lsgd/releases/download/v1.4.1/GLO-v1.4.1-R3-update.glo) | 升级包，仅写运行应用分区 / update package, writes the running app partition only |
| [SHA256SUMS.txt](https://github.com/zodboy/glofx-firmware-by-lsgd/releases/download/v1.4.1/SHA256SUMS.txt) | 校验清单 / checksum manifest |
| [CHANGELOG.md](https://github.com/zodboy/glofx-firmware-by-lsgd/releases/download/v1.4.1/CHANGELOG.md) | 中英文更新日志 / bilingual changelog |
| [UPDATING.md](https://github.com/zodboy/glofx-firmware-by-lsgd/releases/download/v1.4.1/UPDATING.md) | 中英文操作说明 / bilingual upgrade guide |

## Quick start / 快速开始

1. 下载 `GLO_Updater_v1.3.0_R3.3.exe` 与 `GLO-v1.4.1-R3-update.glo`。
2. 用 `SHA256SUMS.txt` 核对两个文件的 SHA-256（PowerShell：`Get-FileHash <file> -Algorithm SHA256`）。
3. USB 连接效果器，降低功放/监听音量，运行 EXE，选择串口，加载本地 `.glo` 包后执行「一键升级」。
4. 看到 `UPGRADE SUCCESS version=1.4.1` 才算成功。升级后若设备无历史增益配置，输出为 -20 dB 安全默认，
   需要正常音量时串口发送 `GAINSAFE OUT 65536`，再用 `GLO_INFO2` 复核。

English: download both files, verify the SHA-256 pair, connect the pedal over USB, lower the
amplifier volume, run the updater, pick the serial port, load the local `.glo`, press Upgrade.
Success is reported as `UPGRADE SUCCESS version=1.4.1`. On a device without a stored gain
configuration the output defaults to a conservative -20 dB; send `GAINSAFE OUT 65536` for 0 dB and
confirm with `GLO_INFO2`.

## Important / 重要

- **不要使用旧版 GLO Updater v1.0.0 / Do not use the legacy GLO Updater v1.0.0.** 它只接受 `.bin` 资产并以
  `0x0` 地址烧写；v1.4.0 起发布页已不提供任何 `.bin`，旧升级器会在选择资产阶段报错退出，不会写入。
- 本仓库不发布 `.bin` 固件资产，这也是旧升级器失效的原因，请勿改用 esptool 手动 `write_flash`。
  No `.bin` assets are published here by design; do not fall back to a manual esptool `write_flash`.
- 升级器会在 `GLO_Updater_Data/` 下保存整片备份与逐条日志；出问题时请保留整个目录再反馈。
  The updater keeps a full flash backup and detailed logs under `GLO_Updater_Data/`; keep that folder
  when reporting an issue.
- 恢复（recovery）功能本版本未开放：损坏设备与写入中断电两种场景尚未实机验证（Linear `RYU-54`）。
  Recovery is not enabled in this release: damaged-device and power-loss-during-write paths are not
  yet validated on hardware (Linear `RYU-54`).

## Previous releases / 历史版本

- GLO FX v1.4.0 — Ghost Tape Update: https://github.com/zodboy/glofx-firmware-by-lsgd/releases/tag/v1.4.0
