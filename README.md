# glofx-firmware-by-lsgd

For the updater software from GLO. — GLO FX 效果器升级器与固件下载入口。

## Latest release / 最新版本

**GLO FX v1.4.1 — Stability & Recovery Update**
https://github.com/zodboy/glofx-firmware-by-lsgd/releases/tag/v1.4.1

> **Hotfix 1 (2026-12-11) / 热修复 1：** the assets on this page were replaced on 2026-12-11.
> The factory gain default is now 0 dB; the version stays 1.4.1 and the build is identified as
> `1.4.1-hotfix1`. See `CHANGELOG.md` for the old and new SHA-256 values.
> 本页资产已于 2026-12-11 覆盖更新：出厂默认改为 0 dB，版本号仍为 1.4.1，构建标识
> `1.4.1-hotfix1`，新旧 SHA-256 见 `CHANGELOG.md`。

| 文件 / File | 用途 / Purpose |
| --- | --- |
| [GLO_Updater_v1.3.1.exe](https://github.com/zodboy/glofx-firmware-by-lsgd/releases/download/v1.4.1/GLO_Updater_v1.3.1.exe) | Windows 升级器，自带 esptool 5.2.0，无需 Python / Windows updater, bundles esptool 5.2.0, no Python needed |
| [GLO-v1.4.1-R3-update.glo](https://github.com/zodboy/glofx-firmware-by-lsgd/releases/download/v1.4.1/GLO-v1.4.1-R3-update.glo) | 升级包，仅写运行应用分区 / update package, writes the running app partition only |
| [SHA256SUMS.txt](https://github.com/zodboy/glofx-firmware-by-lsgd/releases/download/v1.4.1/SHA256SUMS.txt) | 校验清单 / checksum manifest |
| [CHANGELOG.md](https://github.com/zodboy/glofx-firmware-by-lsgd/releases/download/v1.4.1/CHANGELOG.md) | 中英文更新日志 / bilingual changelog |
| [UPDATING.md](https://github.com/zodboy/glofx-firmware-by-lsgd/releases/download/v1.4.1/UPDATING.md) | 中英文操作说明 / bilingual upgrade guide |

## Quick start / 快速开始

1. 下载 `GLO_Updater_v1.3.1.exe` 与 `GLO-v1.4.1-R3-update.glo`。
2. 用 `SHA256SUMS.txt` 核对两个文件的 SHA-256（PowerShell：`Get-FileHash <file> -Algorithm SHA256`）。
3. USB 连接效果器，降低功放/监听音量，运行 EXE，选择串口，加载本地 `.glo` 包后执行「一键升级」。
4. 看到 `UPGRADE SUCCESS version=1.4.1` 才算成功。Hotfix 1 起出厂增益默认为 **0 dB**
   （`outgain=65536 / gainsh=1`）；若设备曾被首个构建写入 -20 dB，用升级器「恢复到 0 dB」
   或串口发送 `GAINSAFE DEFAULT`，再用 `GLO_INFO2` 复核（`build=1.4.1-hotfix1` 表示已装热修复构建）。

English: download both files, verify the SHA-256 pair, connect the pedal over USB, lower the
amplifier volume, run the updater, pick the serial port, load the local `.glo`, press Upgrade.
Success is reported as `UPGRADE SUCCESS version=1.4.1`. As of Hotfix 1 the factory gain default is
**0 dB** (`outgain=65536 / gainsh=1`); a device written with -20 dB by the first build can be
corrected with the updater's "restore to 0 dB" option or `GAINSAFE DEFAULT`, then checked with
`GLO_INFO2` (`build=1.4.1-hotfix1` marks this build).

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
