#!/bin/bash
# Get the directory of this script
DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" >/dev/null 2>&1 && pwd )"
cd "$DIR/Stmside/Debug" || exit 1

echo "========================================"
echo " Building STM32 Project...              "
echo "========================================"
make -j4 all
if [ $? -ne 0 ]; then
    echo "Error: Compilation failed!"
    exit 1
fi

echo "========================================"
echo " Converting ELF to BIN...               "
echo "========================================"
arm-none-eabi-objcopy -O binary armmm.elf armmm.bin
if [ $? -ne 0 ]; then
    echo "Error: Conversion to BIN failed!"
    exit 1
fi

echo "========================================"
echo " Flashing via ST-Link...                "
echo "========================================"
st-flash write armmm.bin 0x08000000 && st-flash reset
