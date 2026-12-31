# AK ESC: host tests and an object-only size check. There is no board target.
CC ?= cc
CROSS ?= arm-none-eabi-
BUILD ?= build/host
FC := ../src/core/flight

WARN := -Wall -Wextra -Werror -Wpedantic -Wshadow -Wundef -Wconversion \
        -Wsign-conversion -Wdouble-promotion -Wstrict-prototypes \
        -Wmissing-prototypes -Wcast-qual -Wformat=2
CFLAGS ?= -O2 -g
SAN ?=
HOSTFLAGS := -std=c11 $(WARN) $(CFLAGS) $(SAN) -Iinclude -Itests -I$(FC) -I../src/core

CORE := src/ak_esc.c src/ak_esc_dshot.c
# The flight controller's side of the link, compiled unchanged.
FCSRC := $(addprefix $(FC)/,ak_dshot_gcr.c ak_dshot_edt.c ak_dshot_timing.c \
           ak_dshot_capture.c ak_output.c)
HEADERS := $(wildcard include/*.h tests/*.h)
TESTS := test_dshot test_safety test_braking test_motor test_faults

.PHONY: all test test-sanitize size insn-count clean
all: test

$(BUILD)/%: tests/%.c tests/rig.c $(CORE) $(FCSRC) $(HEADERS) Makefile
	@mkdir -p $(@D)
	$(CC) $(HOSTFLAGS) $< tests/rig.c $(CORE) $(FCSRC) -lm -o $@

# The fault matrix is the slow one, so it runs as two halves side by side.
test: $(addprefix $(BUILD)/,$(TESTS))
	@for t in $(filter-out %/test_faults,$^); do ./$$t || exit 1; done
	@./$(BUILD)/test_faults 0/2 & half=$$!; ./$(BUILD)/test_faults 1/2; \
	    other=$$?; wait $$half && exit $$other

test-sanitize:
	$(MAKE) test BUILD=build/sanitize CFLAGS='-O1 -g' \
	    SAN='-fsanitize=address,undefined -fno-sanitize-recover=all'

# The core alone, as objects: proof it builds freestanding and a size figure.
ARMFLAGS := -std=c11 -Os -mthumb -ffreestanding -ffunction-sections \
            -fdata-sections $(WARN) -Iinclude
size:
	@mkdir -p build/m0plus build/m4
	$(CROSS)gcc $(ARMFLAGS) -mcpu=cortex-m0plus -c src/ak_esc.c -o build/m0plus/ak_esc.o
	$(CROSS)gcc $(ARMFLAGS) -mcpu=cortex-m0plus -c src/ak_esc_dshot.c -o build/m0plus/ak_esc_dshot.o
	$(CROSS)gcc $(ARMFLAGS) -mcpu=cortex-m4 -c src/ak_esc.c -o build/m4/ak_esc.o
	$(CROSS)gcc $(ARMFLAGS) -mcpu=cortex-m4 -c src/ak_esc_dshot.c -o build/m4/ak_esc_dshot.o
	$(CROSS)size -t build/m0plus/*.o
	$(CROSS)size -t build/m4/*.o

# Instruction counts per entry point, under QEMU. Not part of CI.
insn-count:
	CROSS=$(CROSS) tools/insn_count.sh

clean:
	rm -rf build
