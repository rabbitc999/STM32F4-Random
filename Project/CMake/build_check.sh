#!/usr/bin/env bash
# STM32F407VET6 BSP 完整构建脚本（armclang + armasm + armlink）
# 用法：bash Project/CMake/build_check.sh
# 产物：Project/CMake/obj/firmware.elf

set -e
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
CLANG="/c/Keil_v5/ARM/ARMCLANG/bin/armclang.exe"
ASM="/c/Keil_v5/ARM/ARMCLANG/bin/armasm.exe"
LINK="/c/Keil_v5/ARM/ARMCLANG/bin/armlink.exe"

INC="\
-I$ROOT/Libraries/CMSIS/Core/Include \
-I$ROOT/Libraries/CMSIS/Device/ST/STM32F4xx/Include \
-I$ROOT/Libraries/STM32F4xx_HAL_Driver/Inc \
-I$ROOT/Libraries/STM32_USB_Device_Library/Core/Inc \
-I$ROOT/Libraries/STM32_USB_Device_Library/Class/CDC/Inc \
-I$ROOT/Libraries/STM32_USB_Device_Library/App \
-I$ROOT/Libraries/STM32_USB_Device_Library/Target \
-I$ROOT/Board/System \
-I$ROOT/Board/Hardware \
-I$ROOT/Middleware/Command \
-I$ROOT/Middleware/Allocator \
-I$ROOT/User"

# 优化级别必须与 Keil 工程对齐：Project/MDK-ARM 里 <Optim>2</Optim> 才是 -O1
# （MDK 的 <Optim> 是 1 基计数，写 1 等于 -O0，此处曾出错一次）。
# 侧重可复现性：两侧优化级别保持一致，方便比对尺寸与行为。
# 命令运行时与 HEX 解析器已全部转为 C11，工程不再需要 C++ 编译链。
FLAGS="--target=arm-arm-none-eabi -mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -O1 -std=c11 -Wall -Wno-invalid-source-encoding -DUSE_HAL_DRIVER -DSTM32F407xx"

OBJ="$ROOT/Project/CMake/obj"
mkdir -p "$OBJ/hal" "$OBJ/usb"

fail=0
total=0

# 1. HAL 驱动（跳过 *_template.c 参考模板）
for f in "$ROOT"/Libraries/STM32F4xx_HAL_Driver/Src/*.c; do
  case "$(basename "$f")" in *_template.c) continue ;; esac
  total=$((total+1))
  if ! "$CLANG" $FLAGS $INC -c "$f" -o "$OBJ/hal/$(basename "$f" .c).o"; then
    echo "FAILED HAL: $f"
    fail=$((fail+1))
  fi
done

# 2. BSP 与用户源码（C）
for f in "$ROOT"/Board/System/*.c "$ROOT"/Board/Hardware/*.c "$ROOT"/User/*.c; do
  [ -f "$f" ] || continue
  total=$((total+1))
  name="$(basename "$f" .c)"
  if ! "$CLANG" $FLAGS $INC -c "$f" -o "$OBJ/$name.o"; then
    echo "FAILED: $f"
    fail=$((fail+1))
  else
    echo "OK: $name"
  fi
done

# 3. Middleware（C 部分）
for f in "$ROOT"/Middleware/Command/*.c "$ROOT"/Middleware/Allocator/*.c; do
  [ -f "$f" ] || continue
  total=$((total+1))
  name="$(basename "$f" .c)"
  if ! "$CLANG" $FLAGS $INC -c "$f" -o "$OBJ/$name.o"; then
    echo "FAILED MW: $f"
    fail=$((fail+1))
  else
    echo "OK: $name"
  fi
done

# 4. USB Device 协议栈与 CDC 虚拟串口
for f in "$ROOT"/Libraries/STM32_USB_Device_Library/Core/Src/*.c \
         "$ROOT"/Libraries/STM32_USB_Device_Library/Class/CDC/Src/*.c \
         "$ROOT"/Libraries/STM32_USB_Device_Library/App/*.c \
         "$ROOT"/Libraries/STM32_USB_Device_Library/Target/*.c; do
  [ -f "$f" ] || continue
  total=$((total+1))
  name="$(basename "$f" .c)"
  if ! "$CLANG" $FLAGS $INC -c "$f" -o "$OBJ/usb/$name.o"; then
    echo "FAILED USB: $f"
    fail=$((fail+1))
  else
    echo "OK USB: $name"
  fi
done

# 5. 启动文件（legacy armasm）
"$ASM" --cpu Cortex-M4 \
  -I"$ROOT/Libraries/CMSIS/Device/ST/STM32F4xx/Include" \
  -I"$ROOT/Libraries/CMSIS/Core/Include" \
  -c "$ROOT/Libraries/CMSIS/Startup/startup_stm32f407vet6.s" -o "$OBJ/startup.o"

# 6. 链接（纯 C 工程，armlink 无需 C++ 运行时）
"$LINK" --cpu=Cortex-M4.fp --scatter="$ROOT/Project/CMake/stm32f407vet6.sct" \
  --entry=Reset_Handler --info sizes -o "$OBJ/firmware.elf" \
  "$OBJ"/*.o "$OBJ"/hal/*.o "$OBJ"/usb/*.o
if [ $? -ne 0 ]; then
  echo "LINK FAILED"
  exit 1
fi

echo "Total: $total, Failed: $fail"
echo "ELF: $OBJ/firmware.elf"
exit $fail
