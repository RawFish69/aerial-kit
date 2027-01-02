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

CORE := src/ak_esc.c src/ak_esc_cfg.c src/ak_esc_diag.c src/ak_esc_dshot.c \
        src/ak_esc_mailbox.c src/ak_esc_port.c
# The flight controller's side of the link, compiled unchanged.
FCSRC := $(addprefix $(FC)/,ak_dshot_gcr.c ak_dshot_edt.c ak_dshot_timing.c \
           ak_dshot_capture.c ak_output.c)
HEADERS := $(wildcard include/*.h tests/*.h)
TESTS := test_dshot test_cfg test_diag test_safety test_braking test_motor \
         test_faults test_mailbox test_stress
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
        run-stm32_cl_g071 run-braking run-safety run-dshot run-cfg run-diag \
        run-mailbox run-stress run-stm32_g431 run-stm32_g071 \
        run-stm32_boot_g431 run-stm32_boot_g071
.PHONY: run $(RUNS)

test: $(addprefix $(BUILD)/,$(TESTS) $(STM32_TESTS))
	@$(MAKE) --no-print-directory -j2 -Otarget run BUILD=$(BUILD)

run: $(RUNS)

run-faults-0 run-faults-1: run-faults-%: $(BUILD)/test_faults
	@./$< $*/2

run-motor run-braking run-safety run-dshot run-cfg run-diag run-mailbox \
run-stress run-stm32_g431 run-stm32_g071 run-stm32_cl_g431 run-stm32_cl_g071 \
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
	$(CROSS)gcc $(ARMFLAGS) -mcpu=cortex-m0plus -DAK_ESC_PORT_TARGET_G071 -c src/ak_esc_diag.c -o build/m0plus/ak_esc_diag.o
	$(CROSS)gcc $(ARMFLAGS) -mcpu=cortex-m0plus -DAK_ESC_PORT_TARGET_G071 -c src/ak_esc_dshot.c -o build/m0plus/ak_esc_dshot.o
	$(CROSS)gcc $(ARMFLAGS) -mcpu=cortex-m0plus -DAK_ESC_PORT_TARGET_G071 -c src/ak_esc_mailbox.c -o build/m0plus/ak_esc_mailbox.o
	$(CROSS)gcc $(ARMFLAGS) -mcpu=cortex-m0plus -DAK_ESC_PORT_TARGET_G071 -c src/ak_esc_port.c -o build/m0plus/ak_esc_port.o
	$(CROSS)gcc $(ARMFLAGS) -mcpu=cortex-m0plus -DAK_ESC_PORT_TARGET_G071 -c src/ak_esc_stm32.c -o build/m0plus/ak_esc_stm32.o
	$(CROSS)gcc $(ARMFLAGS) -mcpu=cortex-m4 -DAK_ESC_PORT_TARGET_G431 -c src/ak_esc.c -o build/m4/ak_esc.o
	$(CROSS)gcc $(ARMFLAGS) -mcpu=cortex-m4 -DAK_ESC_PORT_TARGET_G431 -c src/ak_esc_cfg.c -o build/m4/ak_esc_cfg.o
	$(CROSS)gcc $(ARMFLAGS) -mcpu=cortex-m4 -DAK_ESC_PORT_TARGET_G431 -c src/ak_esc_diag.c -o build/m4/ak_esc_diag.o
	$(CROSS)gcc $(ARMFLAGS) -mcpu=cortex-m4 -DAK_ESC_PORT_TARGET_G431 -c src/ak_esc_dshot.c -o build/m4/ak_esc_dshot.o
	$(CROSS)gcc $(ARMFLAGS) -mcpu=cortex-m4 -DAK_ESC_PORT_TARGET_G431 -c src/ak_esc_mailbox.c -o build/m4/ak_esc_mailbox.o
	$(CROSS)gcc $(ARMFLAGS) -mcpu=cortex-m4 -DAK_ESC_PORT_TARGET_G431 -c src/ak_esc_port.c -o build/m4/ak_esc_port.o
	$(CROSS)gcc $(ARMFLAGS) -mcpu=cortex-m4 -DAK_ESC_PORT_TARGET_G431 -c src/ak_esc_stm32.c -o build/m4/ak_esc_stm32.o
	$(CROSS)size -t build/m0plus/*.o
	$(CROSS)size -t build/m4/*.o

# Standalone freestanding ELF link check + stack/RAM/flash budget enforcement.
BOOTSRC := src/ak_esc.c src/ak_esc_cfg.c src/ak_esc_diag.c src/ak_esc_dshot.c \
           src/ak_esc_mailbox.c src/ak_esc_port.c src/ak_esc_stm32.c \
           src/ak_esc_stm32_boot.c tools/link_check_main.c
LINKFLAGS := $(ARMFLAGS) -fno-builtin -nostdlib -Wl,--gc-sections \
             -Wl,--no-undefined
G071_FLASH_BUDGET ?= 20480
G071_RAM_BUDGET ?= 2048
G071_RAM_LIMIT := 32768
G071_MIN_STACK ?= 2048
G071_STACK_FRAME_BUDGET ?= 512
G431_FLASH_BUDGET ?= 20480
G431_RAM_BUDGET ?= 2048
G431_RAM_LIMIT := 32768
G431_MIN_STACK ?= 2048
G431_STACK_FRAME_BUDGET ?= 512

link-check:
	@rm -rf build/link/g071 build/link/g431
	@mkdir -p build/link/g071 build/link/g431
	@for f in $(BOOTSRC); do \
	    obj=$$(basename "$$f" .c).o; \
	    $(CROSS)gcc $(ARMFLAGS) -fno-builtin -fstack-usage -mcpu=cortex-m0plus \
	        -DAK_ESC_PORT_TARGET_G071 -c "$$f" -o "build/link/g071/$$obj" || exit 1; \
	    $(CROSS)gcc $(ARMFLAGS) -fno-builtin -fstack-usage -mcpu=cortex-m4 \
	        -DAK_ESC_PORT_TARGET_G431 -c "$$f" -o "build/link/g431/$$obj" || exit 1; \
	done
	$(CROSS)gcc $(LINKFLAGS) -mcpu=cortex-m0plus -DAK_ESC_PORT_TARGET_G071 \
	    -T linker/stm32g071.ld -Wl,-Map=build/link/ak_esc_g071.map \
	    build/link/g071/*.o -lgcc -o build/link/ak_esc_g071.elf
	$(CROSS)gcc $(LINKFLAGS) -mcpu=cortex-m4 -DAK_ESC_PORT_TARGET_G431 \
	    -T linker/stm32g431.ld -Wl,-Map=build/link/ak_esc_g431.map \
	    build/link/g431/*.o -lgcc -o build/link/ak_esc_g431.elf
	@for spec in \
	    "g071:$(G071_FLASH_BUDGET):$(G071_RAM_BUDGET):$(G071_RAM_LIMIT):$(G071_MIN_STACK):$(G071_STACK_FRAME_BUDGET)" \
	    "g431:$(G431_FLASH_BUDGET):$(G431_RAM_BUDGET):$(G431_RAM_LIMIT):$(G431_MIN_STACK):$(G431_STACK_FRAME_BUDGET)"; do \
	    oldifs=$$IFS; IFS=:; set -- $$spec; IFS=$$oldifs; \
	    tgt=$$1; fb=$$2; rb=$$3; rl=$$4; ms=$$5; sb=$$6; \
	    elf="build/link/ak_esc_$${tgt}.elf"; \
	    undef=$$($(CROSS)nm -u "$$elf"); \
	    if [ -n "$$undef" ]; then \
	        echo "ERROR: undefined symbols in $$elf:"; \
	        echo "$$undef"; \
	        exit 1; \
	    fi; \
	    echo "== $$elf (0 undefined symbols)"; \
	    $(CROSS)size -A "$$elf" | awk -v fb="$$fb" -v rb="$$rb" -v rl="$$rl" -v ms="$$ms" ' \
	        /^\.(isr_vector|text|rodata|data|bss)[[:space:]]/ { \
	            printf "  %-14s %6d B\n", $$1, $$2; \
	            s[$$1] = $$2; \
	        } \
	        END { \
	            flash = s[".isr_vector"] + s[".text"] + s[".rodata"] + s[".data"]; \
	            ram = s[".data"] + s[".bss"]; \
	            headroom = rl - ram; \
	            printf "  FLASH total    %6d B / %6d B budget\n", flash, fb; \
	            printf "  RAM total      %6d B / %6d B budget (stack headroom %d B >= %d B)\n", ram, rb, headroom, ms; \
	            if (flash > fb) { printf "ERROR: FLASH %d B exceeds budget %d B\n", flash, fb; exit 1; } \
	            if (ram > rb) { printf "ERROR: RAM %d B exceeds budget %d B\n", ram, rb; exit 1; } \
	            if (headroom < ms) { printf "ERROR: stack headroom %d B below %d B\n", headroom, ms; exit 1; } \
	        }' || exit 1; \
	    awk -v sb="$$sb" ' \
	        { \
	            sz = $$2 + 0; kind = $$3; \
	            if (kind != "static") { \
	                printf "ERROR: non-static stack usage in %s: %s\n", FILENAME, $$0; \
	                bad = 1; \
	            } \
	            if (sz > max) { max = sz; fn = $$1; } \
	        } \
	        END { \
	            printf "  Max stack fn   %6d B / %6d B budget (%s)\n", max, sb, fn; \
	            if (bad || max > sb) { \
	                printf "ERROR: stack frame %d B exceeds budget %d B (or non-static)\n", max, sb; \
	                exit 1; \
	            } \
	        }' build/link/"$$tgt"/*.su || exit 1; \
	done

# Instruction counts per entry point, under QEMU. Not part of CI.
insn-count:
	CROSS=$(CROSS) tools/insn_count.sh

clean:
	rm -rf build
