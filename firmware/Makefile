# make            build/buck60.elf, .bin, .hex
# make test       the same sources on the PC, against the simulated power stage
CC      = arm-none-eabi-gcc
SRC     = src/main.c src/console.c src/supply.c src/control.c src/hw.c src/stubs.c
CPU     = -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
CFLAGS  = $(CPU) -std=gnu11 -O2 -g3 -Wall -Wextra -Werror -Wshadow -ffunction-sections -fdata-sections -fstack-usage \
          -DSTM32G474xx -DUSE_FULL_LL_DRIVER -Isrc -isystem drivers/cmsis -isystem drivers/ll
LDFLAGS = $(CPU) -Tflash.ld -Wl,--gc-sections -Wl,-Map=build/buck60.map -Wl,--print-memory-usage --specs=nano.specs --specs=nosys.specs -Wl,--no-warn-rwx-segments
OBJ     = $(SRC:src/%.c=build/%.o) build/startup.o

all: build/buck60.bin build/buck60.hex
build/%.o: src/%.c $(wildcard src/*.h) Makefile | build
	$(CC) $(CFLAGS) -c $< -o $@
build/startup.o: src/startup.s | build
	$(CC) $(CPU) -c $< -o $@
build/buck60.elf: $(OBJ) flash.ld
	$(CC) $(OBJ) $(LDFLAGS) -o $@
build/%.bin: build/%.elf
	arm-none-eabi-objcopy -O binary $< $@
build/%.hex: build/%.elf
	arm-none-eabi-objcopy -O ihex $< $@
build:
	mkdir -p build
test:
	python3 test/test_firmware.py
clean:
	rm -rf build
.PHONY: all test clean
