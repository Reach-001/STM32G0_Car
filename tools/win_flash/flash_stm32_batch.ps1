param(
    [string]$FirmwarePath = "",
    [ValidateSet("auto", "stlink", "cmsis-dap")]
    [string]$Probe = "auto",
    [ValidateSet("auto", "cubeprog", "openocd")]
    [string]$Backend = "auto",
    [string]$OpenOcdPath = "",
    [string]$CubeProgPath = "",
    [string]$TargetCfg = "target/stm32g0x.cfg",
    [switch]$EraseParams,
    [switch]$ManualMode,
    [switch]$NoBeep
)

$ErrorActionPreference = "Continue"
[Console]::OutputEncoding = [System.Text.Encoding]::UTF8
$Host.UI.RawUI.WindowTitle = "STM32G071 批量连续烧录 (ST-LINK / CMSIS-DAP)"

$ScriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$RepoRoot = Resolve-Path (Join-Path $ScriptDir "..\..") -ErrorAction SilentlyContinue
$LogFile = Join-Path $ScriptDir "flash_log.csv"

function Play-Beep {
    param([bool]$Ok)
    if ($NoBeep) { return }
    try {
        if ($Ok) {
            [Console]::Beep(1200, 140)
            [Console]::Beep(1650, 180)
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

function Find-CubeProg {
    param([string]$Explicit)
    if ($Explicit -and (Test-Path $Explicit)) { return (Resolve-Path $Explicit).Path }

    $localBin = Join-Path $ScriptDir "bin\STM32_Programmer_CLI.exe"
    if (Test-Path $localBin) { return (Resolve-Path $localBin).Path }

    $cmd = Get-Command "STM32_Programmer_CLI.exe" -ErrorAction SilentlyContinue
    if ($cmd) { return $cmd.Source }

    $candidates = @(
        "C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe",
        "C:\Program Files (x86)\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe",
        "C:\ST\STM32CubeCLT*\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe",
        "C:\ST\STM32CubeIDE*\STM32CubeIDE\plugins\*cubeprogrammer*\tools\bin\STM32_Programmer_CLI.exe",
        "D:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe",
        "D:\ST\STM32CubeCLT*\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe"
    )
    foreach ($pattern in $candidates) {
        $found = Get-ChildItem -Path $pattern -ErrorAction SilentlyContinue | Sort-Object FullName -Descending | Select-Object -First 1
        if ($found) { return $found.FullName }
    }
    return $null
}

function Find-OpenOcd {
    param([string]$Explicit)
    if ($Explicit -and (Test-Path $Explicit)) { return (Resolve-Path $Explicit).Path }

    $localCandidates = @(
        (Join-Path $ScriptDir "bin\openocd.exe"),
        (Join-Path $ScriptDir "bin\openocd\bin\openocd.exe")
    )
    foreach ($lp in $localCandidates) {
        if (Test-Path $lp) { return (Resolve-Path $lp).Path }
    }

    $cmd = Get-Command "openocd.exe" -ErrorAction SilentlyContinue
    if (-not $cmd) { $cmd = Get-Command "openocd" -ErrorAction SilentlyContinue }
    if ($cmd) { return $cmd.Source }

    $candidates = @(
        "C:\ST\STM32CubeCLT*\openocd\bin\openocd.exe",
        "C:\Program Files\OpenOCD\bin\openocd.exe",
        "C:\Program Files (x86)\OpenOCD\bin\openocd.exe",
        "C:\xpack-openocd*\bin\openocd.exe",
        "$env:USERPROFILE\scoop\shims\openocd.exe",
        "$env:LOCALAPPDATA\xPacks\openocd\*\bin\openocd.exe",
        "C:\msys64\mingw64\bin\openocd.exe",
        "C:\msys64\ucrt64\bin\openocd.exe"
    )
    foreach ($pattern in $candidates) {
        $found = Get-ChildItem -Path $pattern -ErrorAction SilentlyContinue | Sort-Object FullName -Descending | Select-Object -First 1
        if ($found) { return $found.FullName }
    }
    return $null
}

function Detect-UsbProbe {
    try {
        $devs = Get-CimInstance Win32_PnPEntity -Filter "Status = 'OK'" -ErrorAction Stop
        $hasStlink = $false
        $hasDap = $false
        foreach ($d in $devs) {
            $pnp = [string]$d.PNPDeviceID
            $name = [string]$d.Name
            if (($pnp -match 'VID_0483&PID_37(48|4B|4E|4F|52|53|54)') -or ($name -match 'ST-?Link')) {
                $hasStlink = $true
            }
            if (($name -match 'CMSIS-DAP|DAPLink') -or ($pnp -match 'VID_FAED&PID_4874')) {
                $hasDap = $true
            }
        }
        if ($hasStlink -and (-not $hasDap)) { return "stlink" }
        if ($hasDap -and (-not $hasStlink)) { return "cmsis-dap" }
        if ($hasStlink) { return "stlink" }
    } catch {}
    return $null
}

function Find-Stm32Firmware {
    param([string]$Explicit)
    if ($Explicit -and (Test-Path $Explicit)) { return (Resolve-Path $Explicit).Path }

    $candidates = @(
        (Join-Path $ScriptDir "firmware\Car_Project.elf"),
        (Join-Path $ScriptDir "firmware\Car_Project.hex")
    )
    if ($RepoRoot) {
        $candidates += (Join-Path $RepoRoot.Path "Car_Project\build\Debug\Car_Project.elf")
        $candidates += (Join-Path $RepoRoot.Path "Car_Project\build\Release\Car_Project.elf")
        $candidates += (Join-Path $RepoRoot.Path "Car_Project\cmake-build-debug\Car_Project.elf")
    }
    foreach ($p in $candidates) {
        if (Test-Path $p) { return (Resolve-Path $p).Path }
    }
    return $null
}

function Parse-UidFromText {
    param([string]$Text)
    if ($Text -match "0x1fff7590\s*:\s*([0-9a-fA-F]{8})\s+([0-9a-fA-F]{8})\s+([0-9a-fA-F]{8})") {
        return ($Matches[1] + "-" + $Matches[2] + "-" + $Matches[3]).ToUpper()
    }
    return $null
}

function Probe-Stm32Uid {
    param([string]$UseBackend, [string]$UseProbe, [string]$Exe)
    if ($UseBackend -eq "cubeprog") {
        $out = & $Exe -c port=SWD mode=HOTPLUG -r32 0x1FFF7590 12 2>&1
        if ($LASTEXITCODE -ne 0) { return $null }
        $uid = Parse-UidFromText -Text ($out | Out-String)
        if ($uid) { return $uid }
        return "CONNECTED"
    } else {
        $iface = if ($UseProbe -eq "stlink") { "interface/stlink.cfg" } else { "interface/cmsis-dap.cfg" }
        $out = & $Exe -f $iface -f $TargetCfg -c "init" -c "mdw 0x1FFF7590 3" -c "shutdown" 2>&1
        if ($LASTEXITCODE -ne 0) { return $null }
        $uid = Parse-UidFromText -Text ($out | Out-String)
        if ($uid) { return $uid }
        return "CONNECTED"
    }
}

function Invoke-Stm32Flash {
    param([string]$UseBackend, [string]$UseProbe, [string]$Exe, [string]$FwFile, [string]$FwTcl, [bool]$DoEraseParams)
    if ($UseBackend -eq "cubeprog") {
        $argsList = @("-c", "port=SWD", "mode=NORMAL")
        if ($DoEraseParams) {
            $argsList += @("-e", "63")
        }
        $argsList += @("-w", $FwFile, "-v", "-rst")
        $out = & $Exe @argsList 2>&1
        return @{ Code = $LASTEXITCODE; Output = $out }
    } else {
        $iface = if ($UseProbe -eq "stlink") { "interface/stlink.cfg" } else { "interface/cmsis-dap.cfg" }
        $argsList = @("-f", $iface, "-f", $TargetCfg)
        if ($DoEraseParams) {
            $argsList += @("-c", "init", "-c", "reset halt", "-c", "flash erase_address 0x0801F800 0x800")
        }
        $argsList += @("-c", "program {$FwTcl} verify reset exit")
        $out = & $Exe @argsList 2>&1
        return @{ Code = $LASTEXITCODE; Output = $out }
    }
}

function Read-HotKey {
    try {
        if ([Console]::KeyAvailable) {
            return [Console]::ReadKey($true).Key
        }
    } catch {}
    return $null
}

$cubeprog = Find-CubeProg -Explicit $CubeProgPath
$openocd = Find-OpenOcd -Explicit $OpenOcdPath

$detectedProbe = if ($Probe -eq "auto") { Detect-UsbProbe } else { $Probe }
if (-not $detectedProbe) {
    # 默认优先适配 ST-LINK（同事端只有 ST-LINK）；若仅装了 OpenOCD 且插了 DAP，可在运行中或传 -Probe cmsis-dap
    $detectedProbe = "stlink"
}

$activeBackend = $Backend
if ($activeBackend -eq "auto") {
    if ($detectedProbe -eq "stlink") {
        if ($cubeprog) {
            $activeBackend = "cubeprog"
        } elseif ($openocd) {
            $activeBackend = "openocd"
        }
    } else {
        if ($openocd) {
            $activeBackend = "openocd"
        } elseif ($cubeprog) {
            $activeBackend = "cubeprog"
            $detectedProbe = "stlink"
        }
    }
}

$toolExe = if ($activeBackend -eq "cubeprog") { $cubeprog } else { $openocd }
if (-not $toolExe) {
    Write-Host "[错误] 未找到 STM32 烧录工具！" -ForegroundColor Red
    Write-Host "  使用 ST-LINK（推荐）：安装 STM32CubeProgrammer（自带 ST-LINK 驱动和 STM32_Programmer_CLI.exe）" -ForegroundColor Yellow
    Write-Host "  或安装 OpenOCD 解压到 C:\Program Files\OpenOCD\（或放到本目录 bin\openocd.exe）" -ForegroundColor Yellow
    exit 1
}

$fw = Find-Stm32Firmware -Explicit $FirmwarePath
if (-not $fw) {
    Write-Host "[错误] 未找到 STM32 固件 (Car_Project.elf)！" -ForegroundColor Red
    Write-Host "请先编译 Car_Project，或把 Car_Project.elf 放到: $(Join-Path $ScriptDir 'firmware')" -ForegroundColor Yellow
    exit 1
}

$fwTcl = $fw -replace '\\', '/'
$passCount = 0
$failCount = 0
$lastDoneUid = $null
$lastFailUid = $null
$waitingPromptShown = $false
$modeDesc = if ($ManualMode) { "手动回车触发" } else { "全自动插拔检测 (按 R 强制重烧当前板, 按 Q 退出)" }
$probeLabel = if ($detectedProbe -eq "stlink") { "ST-LINK (SWD)" } else { "CMSIS-DAP (SWD)" }
$backendLabel = if ($activeBackend -eq "cubeprog") { "STM32CubeProgrammer CLI" } else { "OpenOCD" }

Clear-Host
Write-Host "============================================================" -ForegroundColor Cyan
Write-Host "   STM32G071 批量连续烧录工具 ($probeLabel)" -ForegroundColor Cyan
Write-Host "============================================================" -ForegroundColor Cyan
Write-Host "  烧录器  : $probeLabel | 后端: $backendLabel"
Write-Host "  工具路径: $toolExe"
Write-Host "  固件路径: $fw"
if ($EraseParams) {
    Write-Host "  参数区  : 清空 Page 63 (0x0801F800) 恢复出厂默认" -ForegroundColor Yellow
} else {
    Write-Host "  参数区  : 保留 Page 63 已保存校准（新芯片自动加载代码默认）" -ForegroundColor Gray
}
Write-Host "  模式    : $modeDesc"
Write-Host "  日志文件: $LogFile"
Write-Host "============================================================" -ForegroundColor Cyan
Write-Host ""

while ($true) {
    $forceFlash = $false
    $uid = $null

    if ($ManualMode) {
        Write-Host -NoNewline "`n[成功:$passCount 失败:$failCount] 接好下一台 STM32 后按 [Enter] 烧录，输入 Q 退出: " -ForegroundColor Yellow
        $ans = Read-Host
        if ($ans -match '^[qQ]$') { break }
        $uid = Probe-Stm32Uid -UseBackend $activeBackend -UseProbe $detectedProbe -Exe $toolExe
        if (-not $uid) {
            Write-Host "[失败] 未检测到 STM32 目标板，请检查 $probeLabel 接线与供电。" -ForegroundColor Red
            Play-Beep -Ok $false
            $failCount++
            Write-FlashLog -Target "STM32G071" -DeviceId "NONE" -Status "FAIL" -Seconds 0 -Note "Target not detected"
            continue
        }
        $forceFlash = $true
    } else {
        $key = Read-HotKey
        if ($key -eq [ConsoleKey]::Q) { break }
        if ($key -eq [ConsoleKey]::R) {
            $lastDoneUid = $null
            $lastFailUid = $null
            $forceFlash = $true
            $waitingPromptShown = $false
            Write-Host "`n[手动] 已触发强制重烧当前连接板..." -ForegroundColor Cyan
        }

        $uid = Probe-Stm32Uid -UseBackend $activeBackend -UseProbe $detectedProbe -Exe $toolExe
        if (-not $uid) {
            if ($lastDoneUid -or $lastFailUid -or (-not $waitingPromptShown)) {
                $lastDoneUid = $null
                $lastFailUid = $null
                $waitingPromptShown = $true
                Write-Host "[成功:$passCount 失败:$failCount] 等待接入下一台 STM32 ($probeLabel)..." -ForegroundColor Yellow
            }
            Start-Sleep -Milliseconds 350
            continue
        }

        if (-not $forceFlash) {
            if ($uid -eq $lastDoneUid) {
                Start-Sleep -Milliseconds 350
                continue
            }
            if ($uid -eq $lastFailUid) {
                Start-Sleep -Milliseconds 350
                continue
            }
        }
    }

    $waitingPromptShown = $false
    $seq = $passCount + $failCount + 1
    Write-Host "`n------------------------------------------------------------" -ForegroundColor DarkGray
    Write-Host "[#$seq] 检测到 STM32G071 (UID: $uid)，开始烧录..." -ForegroundColor Cyan

    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    $res = Invoke-Stm32Flash -UseBackend $activeBackend -UseProbe $detectedProbe -Exe $toolExe -FwFile $fw -FwTcl $fwTcl -DoEraseParams:$EraseParams
    $exitCode = $res.Code
    $flashOut = $res.Output
    $sw.Stop()
    $elapsed = $sw.Elapsed.TotalSeconds

    if ($exitCode -eq 0) {
        $passCount++
        $lastDoneUid = $uid
        $lastFailUid = $null
        Write-Host ("  [PASS] 烧录校验并复位成功！耗时 {0:F2}s | 累计成功: {1}  失败: {2}" -f $elapsed, $passCount, $failCount) -ForegroundColor Green
        Write-FlashLog -Target "STM32G071" -DeviceId $uid -Status "PASS" -Seconds $elapsed -Note "$detectedProbe/$activeBackend"
        Play-Beep -Ok $true
        if (-not $ManualMode) {
            Write-Host "  >>> 请拔下当前板子，接入下一台即可自动烧录 (按 R 可重烧本板) <<<" -ForegroundColor DarkGreen
        }
    } else {
        $failCount++
        $lastFailUid = $uid
        $tail = ($flashOut | Select-Object -Last 8 | Out-String).Trim()
        Write-Host ("  [FAIL] 烧录失败 (退出码 $exitCode)！耗时 {0:F2}s | 累计成功: {1}  失败: {2}" -f $elapsed, $passCount, $failCount) -ForegroundColor Red
        if ($tail) {
            Write-Host $tail -ForegroundColor DarkRed
        }
        Write-FlashLog -Target "STM32G071" -DeviceId $uid -Status "FAIL" -Seconds $elapsed -Note "$detectedProbe/$activeBackend exit=$exitCode"
        Play-Beep -Ok $false
        if (-not $ManualMode) {
            Write-Host "  >>> 请重新插拔或按 [R] 立即重试当前板子 <<<" -ForegroundColor Red
        }
    }
}

Write-Host "`n============================================================" -ForegroundColor Cyan
Write-Host " STM32 批量烧录结束 | 成功: $passCount  失败: $failCount" -ForegroundColor Cyan
Write-Host " 日志已保存至: $LogFile" -ForegroundColor Cyan
Write-Host "============================================================" -ForegroundColor Cyan
