#!/bin/sh
set -eu
mkdir -p build
arm-none-eabi-g++ -std=c++17 -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard \
  -O2 -ffp-contract=off -fno-math-errno -fno-exceptions -fno-rtti -Wall -Wextra -Werror \
  -nostdlib -ffreestanding -T emulation/stm32.ld emulation/main.cpp -o build/tracker.elf
arm-none-eabi-size build/tracker.elf
