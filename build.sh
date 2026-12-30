#!/usr/bin/env bash
# 硬件随机数生成器一键构建脚本
#
# 用法（Git Bash / MSYS2 / Linux / macOS）：
#   bash build.sh                 构建固件与 Rust 命令行，产物复制到 dist/
#   bash build.sh --skip-firmware 只构建 Rust 命令行
#   bash build.sh --skip-rust     只构建固件
#   bash build.sh --online        cargo 不加 --offline
#   bash build.sh --help
#
# 产物（dist/）：
#   firmware.elf          STM32F407VET6 固件，OpenOCD 可直接烧录
#   firmware.bin          裸二进制，(fromelf 可用时生成)
#   stm32-rng-cli[.exe]   Rust 命令行程序
#   SHA256SUMS.txt        以上产物的 SHA-256 校验清单

set -euo pipefail

root=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd) || exit 2
cd "$root" || exit 2

skip_firmware=0
skip_rust=0
online=0
while [ "$#" -gt 0 ]; do
    case "$1" in
    --skip-firmware) skip_firmware=1 ;;
    --skip-rust) skip_rust=1 ;;
    --online) online=1 ;;
    -h | --help)
        awk 'NR > 1 && /^#/ { sub(/^# ?/, ""); print; next } NR > 1 { exit }' "$0"
        exit 0
        ;;
    *)
        echo "未知参数 $1，用 --help 看用法" >&2
        exit 2
        ;;
    esac
    shift
done

have() { command -v "$1" >/dev/null 2>&1; }

arm_bin="${ARMCLANG_BIN:-/c/Keil_v5/ARM/ARMCLANG/bin}"
if [ ! -x "$arm_bin/armclang.exe" ] && [ -x "/c/Keil_v5/ARM/ARMCLANG/bin/armclang.exe" ]; then
    arm_bin="/c/Keil_v5/ARM/ARMCLANG/bin"
fi

cargo_flags=(--offline)
if [ "$online" -eq 1 ]; then
    cargo_flags=()
fi

dist="$root/dist"
mkdir -p "$dist"
rm -f "$dist/SHA256SUMS.txt"

echo "[1/3] 准备构建环境"
if [ "$skip_firmware" -eq 0 ]; then
    for tool in armclang.exe armasm.exe armlink.exe; do
        if [ ! -x "$arm_bin/$tool" ]; then
            echo "缺少 Keil ARMCLANG 工具 $arm_bin/$tool，可用 ARMCLANG_BIN 指定目录" >&2
            exit 1
        fi
    done
fi
if [ "$skip_rust" -eq 0 ] && ! have cargo; then
    echo "缺少 cargo，请先安装 Rust 工具链" >&2
    exit 1
fi

echo "[2/3] 构建产物"
if [ "$skip_firmware" -eq 0 ]; then
    echo "编译 STM32 固件"
    ARMCLANG_BIN="$arm_bin" bash "$root/Project/CMake/build_check.sh"

    elf="$root/Project/CMake/obj/firmware.elf"
    if [ ! -f "$elf" ]; then
        echo "固件编译未产出 $elf" >&2
        exit 1
    fi
    cp -f "$elf" "$dist/firmware.elf"
    if [ -x "$arm_bin/fromelf.exe" ]; then
        "$arm_bin/fromelf.exe" --bin -o "$dist/firmware.bin" "$elf" >/dev/null
    fi
fi

if [ "$skip_rust" -eq 0 ]; then
    echo "构建 Rust 命令行"
    (
        cd "$root/RustCLI"
        cargo test "${cargo_flags[@]}"
        cargo build --release "${cargo_flags[@]}"
    )
    case "$(uname -s 2>/dev/null)" in
    MINGW* | MSYS* | CYGWIN* | Windows_NT)
        src="$root/RustCLI/target/release/stm32-rng-cli.exe"
        dst="$dist/stm32-rng-cli.exe"
        ;;
    *)
        src="$root/RustCLI/target/release/stm32-rng-cli"
        dst="$dist/stm32-rng-cli"
        ;;
    esac
    if [ ! -f "$src" ]; then
        echo "Rust 构建未产出 $src" >&2
        exit 1
    fi
    cp -f "$src" "$dst"
fi

echo "[3/3] 校验清单"
if have sha256sum; then
    : > "$dist/SHA256SUMS.txt"
    for name in firmware.elf firmware.bin stm32-rng-cli.exe stm32-rng-cli; do
        if [ -f "$dist/$name" ]; then
            (cd "$dist" && sha256sum "$name") >> "$dist/SHA256SUMS.txt"
        fi
    done
fi

echo "构建完成，产物在 $dist"
ls -lh "$dist"
