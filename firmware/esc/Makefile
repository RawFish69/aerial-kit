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

CORE := src/ak_esc.c src/ak_esc_cfg.c src/ak_esc_dshot.c src/ak_esc_mailbox.c \
        src/ak_esc_port.c
# The flight controller's side of the link, compiled unchanged.
FCSRC := $(addprefix $(FC)/,ak_dshot_gcr.c ak_dshot_edt.c ak_dshot_timing.c \
           ak_dshot_capture.c ak_output.c)
HEADERS := $(wildcard include/*.h tests/*.h)
TESTS := test_dshot test_cfg test_safety test_braking test_motor test_faults \
         test_mailbox test_stress
STM32_TESTS := test_stm32_g431 test_stm32_g071 test_stm32_cl_g431 \
               test_stm32_cl_g071 test_stm32_boot_g431 test_stm32_boot_g071

.PHONY: all test test-sanitize size insn-count link-check clean
all: test

$(BUILD)/%: tests/%.c tests/rig.c $(CORE) $(FCSRC) $(HEADERS) Makefile
	@mkdir -p $(@D)
	$(CC) $(HOSTFLAGS) $< tests/rig.c $(CORE) $(FCSRC) -lm -o $@

$(BUILD)/test_stm32_g431: tests/test_stm32_regs.c src/ak_esc_stm32.c $(CORE) $(FCSRC) $(HEADERS) Makefile
	@mkdir -p $(@D)
	$(CC) $(HOSTFLAGS) -DAK_ESC_HOST_REG_MOCK -DAK_ESC_PORT_TARGET_G431 $< src/ak_esc_stm32.c $(CORE) $(FCSRC) -lm -o $@

$(BUILD)/test_stm32_g071: tests/test_stm32_regs.c src/ak_esc_stm32.c $(CORE) $(FCSRC) $(HEADERS) Makefile
	@mkdir -p $(@D)
	$(CC) $(HOSTFLAGS) -DAK_ESC_HOST_REG_MOCK -DAK_ESC_PORT_TARGET_G071 $< src/ak_esc_stm32.c $(CORE) $(FCSRC) -lm -o $@

$(BUILD)/test_stm32_cl_g431: tests/test_stm32_closed_loop.c tests/rig.c src/ak_esc_stm32.c $(CORE) $(FCSRC) $(HEADERS) Makefile
	@mkdir -p $(@D)
	$(CC) $(HOSTFLAGS) -DAK_ESC_HOST_REG_MOCK -DAK_ESC_PORT_TARGET_G431 $< tests/rig.c src/ak_esc_stm32.c $(CORE) $(FCSRC) -lm -o $@

$(BUILD)/test_stm32_cl_g071: tests/test_stm32_closed_loop.c tests/rig.c src/ak_esc_stm32.c $(CORE) $(FCSRC) $(HEADERS) Makefile
	@mkdir -p $(@D)
	$(CC) $(HOSTFLAGS) -DAK_ESC_HOST_REG_MOCK -DAK_ESC_PORT_TARGET_G071 $< tests/rig.c src/ak_esc_stm32.c $(CORE) $(FCSRC) -lm -o $@

$(BUILD)/test_stm32_boot_g431: tests/test_stm32_boot.c src/ak_esc_stm32_boot.c src/ak_esc_stm32.c $(CORE) $(FCSRC) $(HEADERS) Makefile
	@mkdir -p $(@D)
	$(CC) $(HOSTFLAGS) -DAK_ESC_HOST_REG_MOCK -DAK_ESC_PORT_TARGET_G431 $< src/ak_esc_stm32_boot.c src/ak_esc_stm32.c $(CORE) $(FCSRC) -lm -o $@

$(BUILD)/test_stm32_boot_g071: tests/test_stm32_boot.c src/ak_esc_stm32_boot.c src/ak_esc_stm32.c $(CORE) $(FCSRC) $(HEADERS) Makefile
	@mkdir -p $(@D)
	$(CC) $(HOSTFLAGS) -DAK_ESC_HOST_REG_MOCK -DAK_ESC_PORT_TARGET_G071 $< src/ak_esc_stm32_boot.c src/ak_esc_stm32.c $(CORE) $(FCSRC) -lm -o $@

# Each test is its own job, and the fault matrix, the slowest, is two, so that
# `test` keeps two cores busy without being asked to.
# Longest first, so that two jobs finish close together.
RUNS := run-motor run-faults-0 run-faults-1 run-stm32_cl_g431 \
        run-stm32_cl_g071 run-braking run-safety run-dshot run-cfg run-mailbox \
        run-stress run-stm32_g431 run-stm32_g071 run-stm32_boot_g431 \
        run-stm32_boot_g071
.PHONY: run $(RUNS)

test: $(addprefix $(BUILD)/,$(TESTS) $(STM32_TESTS))
	@$(MAKE) --no-print-directory -j2 -Otarget run BUILD=$(BUILD)

run: $(RUNS)

run-faults-0 run-faults-1: run-faults-%: $(BUILD)/test_faults
	@./$< $*/2

run-motor run-braking run-safety run-dshot run-cfg run-mailbox run-stress \
run-stm32_g431 run-stm32_g071 run-stm32_cl_g431 run-stm32_cl_g071 \
run-stm32_boot_g431 run-stm32_boot_g071: run-%: $(BUILD)/test_%
	@./$<

test-sanitize:
	$(MAKE) test BUILD=build/sanitize CFLAGS='-O2 -g' \
	    SAN='-fsanitize=address,undefined -fno-sanitize-recover=all'

# The core alone, as objects: proof it builds freestanding and a size figure.
ARMFLAGS := -std=c11 -Os -mthumb -ffreestanding -ffunction-sections \
            -fdata-sections $(WARN) -Iinclude
size:
	@mkdir -p build/m0plus build/m4
	$(CROSS)gcc $(ARMFLAGS) -mcpu=cortex-m0plus -DAK_ESC_PORT_TARGET_G071 -c src/ak_esc.c -o build/m0plus/ak_esc.o
	$(CROSS)gcc $(ARMFLAGS) -mcpu=cortex-m0plus -DAK_ESC_PORT_TARGET_G071 -c src/ak_esc_cfg.c -o build/m0plus/ak_esc_cfg.o
	$(CROSS)gcc $(ARMFLAGS) -mcpu=cortex-m0plus -DAK_ESC_PORT_TARGET_G071 -c src/ak_esc_dshot.c -o build/m0plus/ak_esc_dshot.o
	$(CROSS)gcc $(ARMFLAGS) -mcpu=cortex-m0plus -DAK_ESC_PORT_TARGET_G071 -c src/ak_esc_mailbox.c -o build/m0plus/ak_esc_mailbox.o
	$(CROSS)gcc $(ARMFLAGS) -mcpu=cortex-m0plus -DAK_ESC_PORT_TARGET_G071 -c src/ak_esc_port.c -o build/m0plus/ak_esc_port.o
	$(CROSS)gcc $(ARMFLAGS) -mcpu=cortex-m0plus -DAK_ESC_PORT_TARGET_G071 -c src/ak_esc_stm32.c -o build/m0plus/ak_esc_stm32.o
	$(CROSS)gcc $(ARMFLAGS) -mcpu=cortex-m4 -DAK_ESC_PORT_TARGET_G431 -c src/ak_esc.c -o build/m4/ak_esc.o
	$(CROSS)gcc $(ARMFLAGS) -mcpu=cortex-m4 -DAK_ESC_PORT_TARGET_G431 -c src/ak_esc_cfg.c -o build/m4/ak_esc_cfg.o
	$(CROSS)gcc $(ARMFLAGS) -mcpu=cortex-m4 -DAK_ESC_PORT_TARGET_G431 -c src/ak_esc_dshot.c -o build/m4/ak_esc_dshot.o
	$(CROSS)gcc $(ARMFLAGS) -mcpu=cortex-m4 -DAK_ESC_PORT_TARGET_G431 -c src/ak_esc_mailbox.c -o build/m4/ak_esc_mailbox.o
	$(CROSS)gcc $(ARMFLAGS) -mcpu=cortex-m4 -DAK_ESC_PORT_TARGET_G431 -c src/ak_esc_port.c -o build/m4/ak_esc_port.o
	$(CROSS)gcc $(ARMFLAGS) -mcpu=cortex-m4 -DAK_ESC_PORT_TARGET_G431 -c src/ak_esc_stm32.c -o build/m4/ak_esc_stm32.o
	$(CROSS)size -t build/m0plus/*.o
	$(CROSS)size -t build/m4/*.o

# Standalone freestanding ELF link check for STM32G071 (M0+) and STM32G431 (M4).
BOOTSRC := src/ak_esc.c src/ak_esc_cfg.c src/ak_esc_dshot.c \
           src/ak_esc_mailbox.c src/ak_esc_port.c src/ak_esc_stm32.c \
           src/ak_esc_stm32_boot.c tools/link_check_main.c
LINKFLAGS := $(ARMFLAGS) -fno-builtin -nostdlib -Wl,--gc-sections \
             -Wl,--no-undefined

link-check:
	@mkdir -p build/link
	$(CROSS)gcc $(LINKFLAGS) -mcpu=cortex-m0plus -DAK_ESC_PORT_TARGET_G071 \
	    -T linker/stm32g071.ld -Wl,-Map=build/link/ak_esc_g071.map \
	    $(BOOTSRC) -lgcc -o build/link/ak_esc_g071.elf
	$(CROSS)gcc $(LINKFLAGS) -mcpu=cortex-m4 -DAK_ESC_PORT_TARGET_G431 \
	    -T linker/stm32g431.ld -Wl,-Map=build/link/ak_esc_g431.map \
	    $(BOOTSRC) -lgcc -o build/link/ak_esc_g431.elf
	@for elf in build/link/ak_esc_g071.elf build/link/ak_esc_g431.elf; do \
	    undef=$$($(CROSS)nm -u "$$elf"); \
	    if [ -n "$$undef" ]; then \
	        echo "ERROR: undefined symbols in $$elf:"; \
	        echo "$$undef"; \
	        exit 1; \
	    fi; \
	    echo "== $$elf (0 undefined symbols)"; \
	    $(CROSS)size -A "$$elf" | awk ' \
	        /^\.(isr_vector|text|rodata|data|bss)[[:space:]]/ { \
	            printf "  %-14s %6d B\n", $$1, $$2; \
	            s[$$1] = $$2; \
	        } \
	        END { \
	            flash = s[".isr_vector"] + s[".text"] + s[".rodata"] + s[".data"]; \
	            ram = s[".data"] + s[".bss"]; \
	            printf "  FLASH total    %6d B (.isr_vector + .text + .rodata + .data)\n", flash; \
	            printf "  RAM total      %6d B (.data + .bss)\n", ram; \
	        }'; \
	done

# Instruction counts per entry point, under QEMU. Not part of CI.
insn-count:
	CROSS=$(CROSS) tools/insn_count.sh

clean:
	rm -rf build
