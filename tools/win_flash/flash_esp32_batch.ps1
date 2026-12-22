﻿param(
    [string]$FirmwareDir = "",
    [string]$Port = "",
    [int]$Baud = 460800,
    [string]$EsptoolCmd = "",
    [switch]$AllSerial,
    [switch]$ManualMode,
    [switch]$NoBeep
)

$ErrorActionPreference = "Continue"
[Console]::OutputEncoding = [System.Text.Encoding]::UTF8
$Host.UI.RawUI.WindowTitle = "ESP32-S3 批量连续烧录 (USB-Serial/JTAG)"

$ScriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$RepoRoot = Resolve-Path (Join-Path $ScriptDir "..\..") -ErrorAction SilentlyContinue
$LogFile = Join-Path $ScriptDir "flash_log.csv"

function Play-Beep {
    param([bool]$Ok)
    if ($NoBeep) { return }
    try {
        if ($Ok) {
            [Console]::Beep(1350, 140)
            [Console]::Beep(1800, 180)
        } else {
            [Console]::Beep(420, 300)
            [Console]::Beep(300, 420)
        }
    } catch {}
}

function Write-FlashLog {
    param([string]$Target, [string]$DeviceId, [string]$Status, [double]$Seconds, [string]$Note)
    if (-not (Test-Path $LogFile)) {
        "Timestamp,Target,DeviceID,Status,Seconds,Note" | Out-File -FilePath $LogFile -Encoding utf8
    }
    $ts = Get-Date -Format "yyyy-MM-dd HH:mm:ss"
    $safeNote = ($Note -replace '[\r\n,"]', ' ').Trim()
    "$ts,$Target,$DeviceId,$Status,$('{0:F2}' -f $Seconds),$safeNote" | Out-File -FilePath $LogFile -Append -Encoding utf8
}

function Find-EsptoolRunner {
    param([string]$Explicit)
    if ($Explicit) {
        return @{ Exe = $Explicit; PrefixArgs = @() }
    }

    $localExe = Join-Path $ScriptDir "bin\esptool.exe"
    if (Test-Path $localExe) { return @{ Exe = (Resolve-Path $localExe).Path; PrefixArgs = @() } }

    $exe = Get-Command "esptool.exe" -ErrorAction SilentlyContinue
    if ($exe) { return @{ Exe = $exe.Source; PrefixArgs = @() } }

    # 优先检查 ESP-IDF Python 虚拟环境
    $idfPyPatterns = @(
        "$env:USERPROFILE\.espressif\python_env\*\Scripts\python.exe",
        "C:\Espressif\python_env\*\Scripts\python.exe",
        "D:\Espressif\python_env\*\Scripts\python.exe"
    )
    foreach ($pat in $idfPyPatterns) {
        $pyFound = Get-ChildItem -Path $pat -ErrorAction SilentlyContinue | Sort-Object FullName -Descending | Select-Object -First 1
        if ($pyFound) {
            $verCheck = & $pyFound.FullName -m esptool version 2>&1
            if ($LASTEXITCODE -eq 0) {
                return @{ Exe = $pyFound.FullName; PrefixArgs = @("-m", "esptool") }
            }
        }
    }

    # 检查系统 Python / py 启动器
    foreach ($pyName in @("python.exe", "python", "py.exe")) {
        $pyCmd = Get-Command $pyName -ErrorAction SilentlyContinue
        if ($pyCmd) {
            $verCheck = & $pyCmd.Source -m esptool version 2>&1
            if ($LASTEXITCODE -eq 0) {
                return @{ Exe = $pyCmd.Source; PrefixArgs = @("-m", "esptool") }
            }
        }
    }
    return $null
}

function Resolve-Esp32Binaries {
    param([string]$ExplicitDir)
    $searchDirs = @()
    if ($ExplicitDir) { $searchDirs += $ExplicitDir }
    $searchDirs += (Join-Path $ScriptDir "firmware")
    if ($RepoRoot) {
        $searchDirs += (Join-Path $RepoRoot.Path "ESP32_UI\build")
    }

    foreach ($dir in $searchDirs) {
        if (-not (Test-Path $dir)) { continue }
        $app = Join-Path $dir "ESP32_UI.bin"
        $boot1 = Join-Path $dir "bootloader.bin"
        $boot2 = Join-Path $dir "bootloader\bootloader.bin"
        $part1 = Join-Path $dir "partition-table.bin"
        $part2 = Join-Path $dir "partition_table\partition-table.bin"

        $boot = if (Test-Path $boot1) { $boot1 } elseif (Test-Path $boot2) { $boot2 } else { $null }
        $part = if (Test-Path $part1) { $part1 } elseif (Test-Path $part2) { $part2 } else { $null }

        if ((Test-Path $app) -and $boot -and $part) {
            return @{
                Bootloader = (Resolve-Path $boot).Path
                Partition  = (Resolve-Path $part).Path
                App        = (Resolve-Path $app).Path
            }
        }
    }
    return $null
}

function Get-Esp32UsbDevices {
    param([string]$FixedPort, [bool]$IncludeAll)
    $items = @()
    try {
        $ports = Get-CimInstance Win32_PnPEntity -Filter "Name LIKE '%(COM%'" -ErrorAction Stop
        foreach ($p in $ports) {
            if (-not $p.Name) { continue }
            if ($p.Name -notmatch '\((COM\d+)\)') { continue }
            $com = $Matches[1]
            $pnp = [string]$p.PNPDeviceID

            if ($FixedPort) {
                if ($com -ieq $FixedPort) {
                    $items += [PSCustomObject]@{ Port = $com; PnpId = $pnp; Name = $p.Name }
                }
                continue
            }

            if ($IncludeAll -or ($pnp -match 'VID_303A')) {
                $items += [PSCustomObject]@{ Port = $com; PnpId = $pnp; Name = $p.Name }
            }
        }
    } catch {}
    return $items
}

function Read-HotKey {
    try {
        if ([Console]::KeyAvailable) {
            return [Console]::ReadKey($true).Key
        }
    } catch {}
    return $null
}

$runner = Find-EsptoolRunner -Explicit $EsptoolCmd
if (-not $runner) {
    Write-Host "[错误] 未找到 esptool！" -ForegroundColor Red
    Write-Host "请在命令行运行以下命令安装后重试：" -ForegroundColor Yellow
    Write-Host "  pip install esptool" -ForegroundColor White
    exit 1
}

$verOut = (& $runner.Exe @($runner.PrefixArgs + @("version")) 2>&1 | Out-String).Trim()
$isEsptoolV5 = ($verOut -match 'esptool(?:\.py)?\s+v([5-9]|\d{2})\.')

$bins = Resolve-Esp32Binaries -ExplicitDir $FirmwareDir
if (-not $bins) {
    Write-Host "[错误] 未找到完整的 ESP32-S3 固件三件套！" -ForegroundColor Red
    Write-Host "需要以下 3 个文件（放在 $(Join-Path $ScriptDir 'firmware') 或 ESP32_UI\build 下）：" -ForegroundColor Yellow
    Write-Host "  - bootloader.bin (0x0)"
    Write-Host "  - partition-table.bin (0x8000)"
    Write-Host "  - ESP32_UI.bin (0x10000)"
    exit 1
}

$passCount = 0
$failCount = 0
$lastDonePnp = $null
$lastFailPnp = $null
$absentTicks = 0
$waitingPromptShown = $false

$filterDesc = if ($Port) { "固定串口 $Port" } elseif ($AllSerial) { "全部串口" } else { "自动识别 Espressif USB (VID_303A)" }
$modeDesc = if ($ManualMode) { "手动回车触发" } else { "全自动插拔检测 (按 R 强制重烧当前板, 按 Q 退出)" }

Clear-Host
Write-Host "============================================================" -ForegroundColor Cyan
Write-Host "   ESP32-S3 批量连续烧录工具 (USB-Serial/JTAG 自动识别 COM)" -ForegroundColor Cyan
Write-Host "============================================================" -ForegroundColor Cyan
Write-Host "  esptool  : $($runner.Exe) $($runner.PrefixArgs -join ' ') ($verOut)"
Write-Host "  波特率   : $Baud | 复位模式: --after watchdog-reset (自动点亮屏幕)"
Write-Host "  0x00000  : $($bins.Bootloader)"
Write-Host "  0x08000  : $($bins.Partition)"
Write-Host "  0x10000  : $($bins.App)"
Write-Host "  设备筛选 : $filterDesc"
Write-Host "  模式     : $modeDesc"
Write-Host "  日志文件 : $LogFile"
Write-Host "============================================================" -ForegroundColor Cyan
Write-Host ""

while ($true) {
    $forceFlash = $false
    $targetDev = $null

    if ($ManualMode) {
        Write-Host -NoNewline "`n[成功:$passCount 失败:$failCount] 接好下一台 ESP32-S3 后按 [Enter] 烧录，输入 Q 退出: " -ForegroundColor Yellow
        $ans = Read-Host
        if ($ans -match '^[qQ]$') { break }
        $devs = @(Get-Esp32UsbDevices -FixedPort $Port -IncludeAll:$AllSerial)
        if ($devs.Count -eq 0) {
            Write-Host "[失败] 未检测到 ESP32-S3 USB 串口，请检查 Type-C 线与供电。" -ForegroundColor Red
            Play-Beep -Ok $false
            $failCount++
            Write-FlashLog -Target "ESP32-S3" -DeviceId "NONE" -Status "FAIL" -Seconds 0 -Note "Port not found"
            continue
        }
        $targetDev = $devs[0]
        $forceFlash = $true
    } else {
        $key = Read-HotKey
        if ($key -eq [ConsoleKey]::Q) { break }
        if ($key -eq [ConsoleKey]::R) {
            $lastDonePnp = $null
            $lastFailPnp = $null
            $forceFlash = $true
            $waitingPromptShown = $false
            Write-Host "`n[手动] 已触发强制重烧当前连接板..." -ForegroundColor Cyan
        }

        $devs = @(Get-Esp32UsbDevices -FixedPort $Port -IncludeAll:$AllSerial)
        if ($devs.Count -eq 0) {
            # 连续离开 >= 2 秒才清除已烧录记录，避免 watchdog-reset 瞬时重枚举导致反复重烧同一块板
            if ($lastDonePnp -or $lastFailPnp) {
                $absentTicks++
                if ($absentTicks -ge 6) {
                    $lastDonePnp = $null
                    $lastFailPnp = $null
                    $absentTicks = 0
                    $waitingPromptShown = $true
                    Write-Host "[成功:$passCount 失败:$failCount] 等待接入下一台 ESP32-S3 (Type-C)..." -ForegroundColor Yellow
                }
            } elseif (-not $waitingPromptShown) {
                $waitingPromptShown = $true
                Write-Host "[成功:$passCount 失败:$failCount] 等待接入下一台 ESP32-S3 (Type-C)..." -ForegroundColor Yellow
            }
            Start-Sleep -Milliseconds 350
            continue
        }

        $absentTicks = 0
        # 优先挑一块还没烧过的板子（支持同时插多块板轮流烧）
        foreach ($d in $devs) {
            if ($forceFlash -or (($d.PnpId -ne $lastDonePnp) -and ($d.PnpId -ne $lastFailPnp))) {
                $targetDev = $d
                break
            }
        }
        if (-not $targetDev) {
            Start-Sleep -Milliseconds 350
            continue
        }

        # 新插 USB 稍等 400ms 让 Windows 串口驱动就绪
        Start-Sleep -Milliseconds 400
    }

    $waitingPromptShown = $false
    $seq = $passCount + $failCount + 1
    Write-Host "`n------------------------------------------------------------" -ForegroundColor DarkGray
    Write-Host "[#$seq] 检测到 ESP32-S3 -> $($targetDev.Port) ($($targetDev.PnpId))，开始烧录..." -ForegroundColor Cyan

    $flashCmd = if ($isEsptoolV5) { "write-flash" } else { "write_flash" }
    $modeFlag = if ($isEsptoolV5) { "--flash-mode" } else { "--flash_mode" }
    $freqFlag = if ($isEsptoolV5) { "--flash-freq" } else { "--flash_freq" }
    $sizeFlag = if ($isEsptoolV5) { "--flash-size" } else { "--flash_size" }

    $argsList = @()
    $argsList += $runner.PrefixArgs
    $argsList += @(
        "--chip", "esp32s3",
        "-p", $targetDev.Port,
        "-b", "$Baud",
        "--before", "default-reset",
        "--after", "watchdog-reset",
        $flashCmd,
        $modeFlag, "dio",
        $freqFlag, "80m",
        $sizeFlag, "16MB",
        "0x0", $bins.Bootloader,
        "0x8000", $bins.Partition,
        "0x10000", $bins.App
    )

    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    $flashOut = & $runner.Exe @argsList 2>&1
    $exitCode = $LASTEXITCODE
    $sw.Stop()
    $elapsed = $sw.Elapsed.TotalSeconds

    $outText = ($flashOut | Out-String)
    $mac = $targetDev.Port
    if ($outText -match "MAC:\s*([0-9a-fA-F:]{17})") {
        $mac = $Matches[1].ToUpper()
    }

    if ($exitCode -eq 0) {
        $passCount++
        $lastDonePnp = $targetDev.PnpId
        $lastFailPnp = $null
        $absentTicks = 0
        Write-Host ("  [PASS] 烧录校验并重启成功！MAC: {0} | 耗时 {1:F2}s | 累计成功: {2}  失败: {3}" -f $mac, $elapsed, $passCount, $failCount) -ForegroundColor Green
        Write-FlashLog -Target "ESP32-S3" -DeviceId $mac -Status "PASS" -Seconds $elapsed -Note $targetDev.Port
        Play-Beep -Ok $true
        if (-not $ManualMode) {
            Write-Host "  >>> 请拔下当前 ESP32-S3，接入下一台即可自动烧录 (按 R 可重烧本板) <<<" -ForegroundColor DarkGreen
        }
    } else {
        $failCount++
        $lastFailPnp = $targetDev.PnpId
        $absentTicks = 0
        $tail = ($flashOut | Select-Object -Last 8 | Out-String).Trim()
        Write-Host ("  [FAIL] 烧录失败 (退出码 $exitCode)！端口: $($targetDev.Port) | 耗时 {0:F2}s | 累计成功: {1}  失败: {2}" -f $elapsed, $passCount, $failCount) -ForegroundColor Red
        if ($tail) {
            Write-Host $tail -ForegroundColor DarkRed
        }
        Write-FlashLog -Target "ESP32-S3" -DeviceId $mac -Status "FAIL" -Seconds $elapsed -Note "$($targetDev.Port) exit=$exitCode"
        Play-Beep -Ok $false
        if (-not $ManualMode) {
            Write-Host "  >>> 请重新插拔或按 [R] 立即重试当前板子 <<<" -ForegroundColor Red
        }
    }
}

Write-Host "`n============================================================" -ForegroundColor Cyan
Write-Host " ESP32-S3 批量烧录结束 | 成功: $passCount  失败: $failCount" -ForegroundColor Cyan
Write-Host " 日志已保存至: $LogFile" -ForegroundColor Cyan
Write-Host "============================================================" -ForegroundColor Cyan
