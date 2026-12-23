# make test    unit tests and simulations on the PC (a few seconds)
# make qemu    the same controller on emulated Cortex-M4F processors, compared with the PC
# make stm32   firmware for the NUCLEO-F411RE with an X-NUCLEO-IHM07M1
# make plot    draw docs/run.png (needs matplotlib)
CC    ?= gcc
CROSS ?= arm-none-eabi-
PY    ?= python3
B     ?= build
WARN  := -Wall -Wextra -Wshadow
CORE  := core/foc.c core/ident.c
HDR   := core/foc.h core/foc_math.h core/ident.h sim/plant.h tests/check.h

all: test qemu stm32

# ---- PC ---------------------------------------------------------------------
SAN := -fsanitize=address,undefined,float-divide-by-zero -fno-sanitize-recover=all
$(B)/test_foc: tests/test_foc.c $(CORE) sim/plant.c $(HDR)
	@mkdir -p $(B)
	$(CC) -std=gnu11 -O1 -g $(SAN) $(WARN) $< $(CORE) sim/plant.c -lm -o $@
$(B)/campaign: sim/campaign.c $(CORE) sim/plant.c $(HDR)
	@mkdir -p $(B)
	$(CC) -std=gnu11 -O2 $(WARN) $< $(CORE) sim/plant.c -lm -o $@
$(B)/replay: tests/replay.c $(CORE) sim/plant.c $(HDR)
	@mkdir -p $(B)
	$(CC) -std=gnu11 -O2 $(WARN) $< $(CORE) sim/plant.c -lm -o $@

GROUPS := ident start accuracy dynamics trouble
test: unit $(GROUPS:%=sim-%)
unit: $(B)/test_foc
	./$<
sim-%: $(B)/campaign
	./$< $*
plot: $(B)/campaign
	$(PY) tools/plot.py $< docs/run.png

# ---- targets ----------------------------------------------------------------
TFLAGS := -std=gnu11 -mthumb -mcpu=cortex-m4 -mfloat-abi=hard -mfpu=fpv4-sp-d16 -O2 -g \
	-ffunction-sections -fdata-sections $(WARN) -nostartfiles --specs=nano.specs --specs=nosys.specs \
	-Wl,--gc-sections -Wl,--no-warn-rwx-segments -Lport/common
$(B)/replay%.elf: tests/replay.c $(CORE) sim/plant.c $(HDR) $(wildcard port/common/* port/qemu/*)
	@mkdir -p $(B)
	$(CROSS)gcc $(TFLAGS) -DTARGET -DMOTOR=$* $< $(CORE) sim/plant.c port/common/startup.c port/common/syscalls.c \
		port/qemu/port.c -T port/qemu/link.ld -lm -o $@
qemu: $(B)/replay $(B)/replay0.elf $(B)/replay1.elf $(B)/replay2.elf
	$(PY) tests/test_qemu.py $^
$(B)/foc-stm32.elf: port/stm32f411/main.c port/stm32f411/motor.h $(CORE) $(HDR) $(wildcard port/common/*) port/stm32f411/link.ld
	@mkdir -p $(B)
	$(CROSS)gcc $(TFLAGS) $< $(CORE) port/common/startup.c -T port/stm32f411/link.ld -lm -o $@
stm32: $(B)/foc-stm32.elf
	$(CROSS)objcopy -O binary $< $(B)/foc-stm32.bin
	$(CROSS)size $<

clean:
	rm -rf $(B)
.PHONY: all test unit plot qemu stm32 clean
