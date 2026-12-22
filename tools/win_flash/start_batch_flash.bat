@echo off
chcp 65001 >nul
setlocal
set "SCRIPT_DIR=%~dp0"
:menu
cls
echo ============================================================
echo    STM32G0_Car Windows Batch Auto-Flasher Launcher
echo ============================================================
echo.
echo   [1] STM32G071 批量连续烧录 (ST-LINK / CMSIS-DAP 自动识别, 保留校准区)
echo   [2] ESP32-S3  批量连续烧录 (USB 自动识别 COM 口 + 防重启复烧)
echo   [3] 双窗口并行批量烧录     (同时打开 STM32 + ESP32 连续烧录)
echo   [4] STM32G071 批量连续烧录 (清空旧参数区 Page 63 后恢复出厂默认)
echo   [0] 退出
echo.
set /p "CHOICE=请选择 [1/2/3/4/0]: "
if "%CHOICE%"=="1" (
    call "%SCRIPT_DIR%flash_stm32_batch.bat"
    goto menu
)
if "%CHOICE%"=="2" (
    call "%SCRIPT_DIR%flash_esp32_batch.bat"
    goto menu
)
if "%CHOICE%"=="3" (
    start "STM32 Batch Flasher" "%SCRIPT_DIR%flash_stm32_batch.bat"
    start "ESP32-S3 Batch Flasher" "%SCRIPT_DIR%flash_esp32_batch.bat"
    exit /b 0
)
if "%CHOICE%"=="4" (
    powershell -NoProfile -ExecutionPolicy Bypass -File "%SCRIPT_DIR%flash_stm32_batch.ps1" -EraseParams
    pause
    goto menu
)
if "%CHOICE%"=="0" exit /b 0
goto menu
