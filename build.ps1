# 硬件随机数生成器一键构建脚本（Windows PowerShell）
#
# 用法：
#   .\build.ps1                 构建固件与 Rust 命令行，产物复制到 dist/
#   .\build.ps1 -SkipFirmware   只构建 Rust 命令行
#   .\build.ps1 -SkipRust       只构建固件
#   .\build.ps1 -Online         cargo 不加 --offline
#
# 固件构建复用 Project/CMake/build_check.sh，需要 Git Bash 提供 bash 命令。
# Keil ARMCLANG 默认在 C:\Keil_v5\ARM\ARMCLANG\bin，可用 ARMCLANG_BIN 环境变量覆盖。

param(
    [switch]$SkipFirmware,
    [switch]$SkipRust,
    [switch]$Online
)

$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $MyInvocation.MyCommand.Path
Set-Location -LiteralPath $root

$armBin = if ($env:ARMCLANG_BIN) { $env:ARMCLANG_BIN } else { "C:\Keil_v5\ARM\ARMCLANG\bin" }
if (-not (Test-Path -LiteralPath (Join-Path $armBin "armclang.exe")) -and (Test-Path -LiteralPath "C:\Keil_v5\ARM\ARMCLANG\bin\armclang.exe")) {
    $armBin = "C:\Keil_v5\ARM\ARMCLANG\bin"
}
$env:ARMCLANG_BIN = $armBin

$dist = Join-Path $root "dist"
New-Item -ItemType Directory -Path $dist -Force | Out-Null
$sumsPath = Join-Path $dist "SHA256SUMS.txt"
if (Test-Path -LiteralPath $sumsPath) { Remove-Item -LiteralPath $sumsPath -Force }

Write-Host "[1/3] 准备构建环境"
if (-not $SkipFirmware) {
    foreach ($tool in @("armclang.exe", "armasm.exe", "armlink.exe")) {
        if (-not (Test-Path -LiteralPath (Join-Path $armBin $tool))) {
            throw "缺少 Keil ARMCLANG 工具 $armBin\$tool，可用 ARMCLANG_BIN 指定目录"
        }
    }
    if (-not (Get-Command bash -ErrorAction SilentlyContinue)) {
        throw "缺少 bash，固件构建需要 Git Bash 提供 bash 命令"
    }
}
if (-not $SkipRust -and -not (Get-Command cargo -ErrorAction SilentlyContinue)) {
    throw "缺少 cargo，请先安装 Rust 工具链"
}

Write-Host "[2/3] 构建产物"
if (-not $SkipFirmware) {
    Write-Host "编译 STM32 固件"
    & bash (Join-Path $root "Project/CMake/build_check.sh")
    if ($LASTEXITCODE -ne 0) { throw "固件构建失败，退出码 $LASTEXITCODE" }

    $elf = Join-Path $root "Project/CMake/obj/firmware.elf"
    if (-not (Test-Path -LiteralPath $elf)) { throw "固件编译未产出 $elf" }
    Copy-Item -LiteralPath $elf -Destination (Join-Path $dist "firmware.elf") -Force

    $fromelf = Join-Path $armBin "fromelf.exe"
    if (Test-Path -LiteralPath $fromelf) {
        & $fromelf --bin -o (Join-Path $dist "firmware.bin") $elf | Out-Null
        if ($LASTEXITCODE -ne 0) { throw "生成 firmware.bin 失败，退出码 $LASTEXITCODE" }
    }
}

if (-not $SkipRust) {
    Write-Host "构建 Rust 命令行"
    $cargoArgs = @()
    if (-not $Online) { $cargoArgs += "--offline" }
    Push-Location (Join-Path $root "RustCLI")
    try {
        & cargo test @cargoArgs
        if ($LASTEXITCODE -ne 0) { throw "Rust 测试失败，退出码 $LASTEXITCODE" }
        & cargo build --release @cargoArgs
        if ($LASTEXITCODE -ne 0) { throw "Rust 构建失败，退出码 $LASTEXITCODE" }
    } finally {
        Pop-Location
    }

    $src = Join-Path $root "RustCLI/target/release/stm32-rng-cli.exe"
    if (-not (Test-Path -LiteralPath $src)) { throw "Rust 构建未产出 $src" }
    Copy-Item -LiteralPath $src -Destination (Join-Path $dist "stm32-rng-cli.exe") -Force
}

Write-Host "[3/3] 校验清单"
$lines = @()
foreach ($name in @("firmware.elf", "firmware.bin", "stm32-rng-cli.exe")) {
    $path = Join-Path $dist $name
    if (Test-Path -LiteralPath $path) {
        $hash = (Get-FileHash -LiteralPath $path -Algorithm SHA256).Hash.ToLowerInvariant()
        $lines += "$hash  $name"
    }
}
if ($lines.Count -gt 0) { Set-Content -LiteralPath $sumsPath -Value $lines -Encoding ascii }

Write-Host "构建完成，产物在 $dist"
Get-ChildItem -LiteralPath $dist | Select-Object Name, Length, LastWriteTime | Format-Table -AutoSize
