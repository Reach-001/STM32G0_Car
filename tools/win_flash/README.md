# Windows 批量连续烧录工具 (`tools/win_flash`)

面向产线 / 多车批量烧录，支持 **STM32G071（ST-LINK / CMSIS-DAP 自动识别）** 与 **ESP32-S3（USB-Serial/JTAG）** 全自动插拔连续烧录、防重复烧录、成功/失败蜂鸣提示以及 `flash_log.csv` 烧录记录。

## 1. Windows 电脑一次性环境准备

- **烧录 STM32G071（ST-LINK 推荐）**：
  - 安装 ST 官方 **[STM32CubeProgrammer](https://www.st.com/en/development-tools/stm32cubeprog.html)**（一步装齐官方 ST-LINK 驱动 + `STM32_Programmer_CLI.exe`，支持 4 线 SWD 无需接 NRST，脚本会自动搜索安装路径，无需配 PATH）。
  - 如果已安装 **OpenOCD** 或 **STM32CubeCLT**，也可直接支持 ST-LINK（`interface/stlink.cfg`）与 CMSIS-DAP（`interface/cmsis-dap.cfg`）。
- **烧录 ESP32-S3**：
  - 方式 1（免 Python）：下载 `espressif/esptool` Releases 中的 `esptool-*-win64.zip`，把 `esptool.exe` 放到本目录 `bin\esptool.exe` 或加入 `PATH`。
  - 方式 2（Python）：安装 Python 后运行 `pip install esptool`（若本机已装 ESP-IDF 会自动复用）。
  - Win10/11 自带 ESP32-S3 USB-Serial/JTAG 驱动，免装驱动。

> **免安装绿色包技巧**：脚本会优先调用同目录 `tools/win_flash/bin/` 下的 `esptool.exe`、`STM32_Programmer_CLI.exe` 或 `openocd.exe`。

## 2. 固件放置方式（二选一）

- **方式 A（推荐，独立拷贝到任意 Win 电脑）**：在开发机运行 `./pack_firmware.sh`，把最新编译好的 4 个固件打进 `tools/win_flash/firmware/`，然后**只需把整个 `tools/win_flash/` 文件夹拷到 Windows 电脑**即可直接双击烧录：
  - `firmware/Car_Project.elf`
  - `firmware/bootloader.bin`
  - `firmware/partition-table.bin`
  - `firmware/ESP32_UI.bin`
- **方式 B（在完整源码仓库中直接运行）**：如果 `firmware/` 为空，脚本会自动读取 `Car_Project/build/Debug/` 和 `ESP32_UI/build/` 下的最新产物。

## 3. 开始批量连续烧录

直接双击 **`start_batch_flash.bat`**：
- **`[1]` STM32 批量连续烧录**：自动识别 ST-LINK / CMSIS-DAP → 接入目标板自动读取 96 位芯片 `UID` → 烧录校验复位 → 高音双响提示 `PASS` → 拔下换下一台自动续烧（同块板不拔不会重复烧）。
- **`[2]` ESP32-S3 批量连续烧录**：插上 Type-C → 自动识别 Espressif `VID_303A` 动态 COM 口 → 使用 `--after watchdog-reset` 烧录校验并自动重启亮屏 → 记住芯片唯一 USB ID，避免重启重枚举时重复烧录 → 拔下换下一台自动续烧。
- **`[3]` 双窗口并行批量烧录**：同时弹出 STM32 与 ESP32-S3 两个独立连续烧录窗口，双工位同时刷机互不干扰。
- **`[4]` STM32 清空旧参数区并烧录**：翻新旧板子时使用，擦除 Page 63 (`0x0801F800`) 使板子恢复代码默认参数。

## 4. 常用快捷键与进阶参数

- 运行中按 **`R`**：强制重烧当前连接板（失败重试或复刷）。
- 运行中按 **`Q`**：正常结束并汇总成功/失败数量。
- 烧录记录自动追加到当前目录的 **`flash_log.csv`**（包含时间、芯片类型、UID/MAC、PASS/FAIL、耗时）。
- 命令行进阶参数示例：
  - 强制指定探头/后端：`flash_stm32_batch.bat -Probe stlink -Backend cubeprog` 或 `-Probe stlink -Backend openocd` 或 `-Probe cmsis-dap`
  - 手动回车触发模式：`flash_stm32_batch.bat -ManualMode` / `flash_esp32_batch.bat -ManualMode`
  - 提高 ESP32 烧录波特率：`flash_esp32_batch.bat -Baud 921600`
  - 指定固定 COM 口或外接串口芯片：`flash_esp32_batch.bat -Port COM7` 或 `flash_esp32_batch.bat -AllSerial`
  - 关闭提示音：`flash_stm32_batch.bat -NoBeep`
