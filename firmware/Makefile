# AK Firmware - the ARM boards. The ESP32 boards use ports/esp32/.
#
#   make [BOARD=FEATHER_F405]
#
# BOARD is enough on its own: the arch, part, image name and output directory
# follow from it. ARCH and PART may still be given, and one that does not belong
# to the board is refused here rather than failing later under another name.
BOARD ?= FEATHER_F405
ifeq ($(BOARD),FEATHER_F405)
BOARD_ARCH := stm32f405
BOARD_PART := stm32f405rg
BOARD_PRODUCT := aerialkit-feather-f405
BOARD_OUT := build/feather
else ifeq ($(BOARD),AERIALKIT_F405)
BOARD_ARCH := stm32f405
BOARD_PART := stm32f405rg
BOARD_PRODUCT := aerialkit-f405
BOARD_OUT := build/f405
else ifeq ($(BOARD),AERIALKIT_GHF435)
BOARD_ARCH := at32f435
BOARD_PART := at32f435rg
BOARD_PRODUCT := aerialkit-ghf435
BOARD_OUT := build/ghf435
else
$(error This Makefile builds BOARD=FEATHER_F405, AERIALKIT_F405 or AERIALKIT_GHF435; the ESP32 boards use ESP-IDF)
endif
ARCH ?= $(BOARD_ARCH)
PART ?= $(BOARD_PART)
PRODUCT ?= $(BOARD_PRODUCT)
OUT ?= $(BOARD_OUT)
CROSS ?= arm-none-eabi-
REV ?= $(shell git -C $(CURDIR) describe --always --dirty 2>/dev/null || echo unknown)
STAMP ?= $(shell date +'%b %d %Y / %H:%M:%S')

ifneq ($(ARCH),$(BOARD_ARCH))
$(error $(BOARD) requires ARCH=$(BOARD_ARCH))
endif
ifneq ($(PART),$(BOARD_PART))
$(error $(BOARD) requires PART=$(BOARD_PART))
endif

CC := $(CROSS)gcc
OBJCOPY := $(CROSS)objcopy
SIZE := $(CROSS)size
LDSCRIPT := linker/$(PART).ld
INCLUDES := src/core src/core/flight src/core/filter src/core/sensors src/arch/$(ARCH) src/arch/arm/cortex-m4 src/boards/$(BOARD)
SRCS := $(wildcard src/core/*.c) $(wildcard src/core/flight/*.c) $(wildcard src/core/filter/*.c) $(wildcard src/core/sensors/*.c) $(wildcard src/arch/arm/cortex-m4/*.c) $(wildcard src/arch/$(ARCH)/*.c) $(wildcard src/boards/$(BOARD)/*.c)
OBJS := $(SRCS:%.c=$(OUT)/%.o)
DEPS := $(OBJS:.o=.d)
CCM_FLAG := $(if $(filter stm32f405,$(BOARD_ARCH)),-DAK_PART_HAS_CCM)
CFLAGS := -std=c11 -O2 -g3 \
          -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16 \
          -ffreestanding -fno-common -ffunction-sections -fdata-sections \
          -fstack-usage -Wall -Wextra -Wshadow -Wundef -Wdouble-promotion -Wconversion \
          $(addprefix -I,$(INCLUDES)) \
          -DAK_BOARD=$(BOARD) -DAK_PRODUCT=$(PRODUCT) -DAK_REV=$(REV) $(CCM_FLAG) $(EXTRA_CFLAGS)
CFLAGS_KEYED := $(CFLAGS)
CFLAGS += -DAK_STAMP_VALUE="$(STAMP)"
LDFLAGS := -T $(LDSCRIPT) -nostdlib -Wl,--gc-sections -Wl,-Map=$(OUT)/$(PRODUCT).map -Wl,--print-memory-usage
LIBS := -lgcc

.DEFAULT_GOAL := all
.PHONY: all check check-estimator check-nav check-imu check-manual check-link-recovery check-config-record check-arming size clean FORCE
all: $(OUT)/$(PRODUCT).bin $(OUT)/$(PRODUCT).hex size
-include $(DEPS)

$(OUT)/$(PRODUCT).elf: $(OBJS) $(LDSCRIPT)
	@mkdir -p $(@D)
	$(CC) $(CFLAGS) $(OBJS) $(LDFLAGS) $(LIBS) -o $@

$(OUT)/%.bin: $(OUT)/%.elf
	$(OBJCOPY) -O binary $< $@
$(OUT)/%.hex: $(OUT)/%.elf
	$(OBJCOPY) -O ihex $< $@
$(OUT)/%.o: %.c $(OUT)/.cflags
	@mkdir -p $(@D)
	$(CC) $(CFLAGS) -MMD -MP -c $< -o $@
$(OUT)/.cflags: FORCE
	@mkdir -p $(@D)
	@printf '%s\n' '$(CFLAGS_KEYED)' | cmp -s - $@ || printf '%s\n' '$(CFLAGS_KEYED)' > $@
FORCE:
size: $(OUT)/$(PRODUCT).elf
	@$(SIZE) $<
check: $(OUT)/$(PRODUCT).bin
	@./scripts/check-image.sh $< scripts/image-facts/$(PART).txt $(OUT)/$(PRODUCT).elf $(if $(findstring AK_BOOT_STAGE=1,$(EXTRA_CFLAGS)),--telltale,) $(if $(findstring AK_USB_TRACE=1,$(EXTRA_CFLAGS)),--usb-trace,)
# Host compiler, not CROSS: the estimator with a biased gyro, plus the flight
# core's own self-test.
HOST_CC ?= cc
HOST_SRCS := $(wildcard src/core/flight/*.c) $(wildcard src/core/filter/*.c) $(wildcard src/core/sensors/*.c) src/core/ak_params.c src/core/ak_ring.c src/core/ak_text.c
check-estimator:
	@mkdir -p build/host
	$(HOST_CC) -std=c11 -O2 -Wall -Wextra -Isrc/core -Isrc/core/flight -Isrc/core/filter -Isrc/core/sensors tools/host/test_estimator_drift.c $(HOST_SRCS) -lm -o build/host/test_estimator_drift
	build/host/test_estimator_drift
# Host compiler: bidirectional DShot, this firmware's side against the ESC core
# in esc/.
DSHOT_BIDIR_SRCS := $(addprefix src/core/flight/,ak_dshot_bidir.c ak_dshot_capture.c ak_dshot_gcr.c ak_dshot_timing.c ak_output.c ak_math.c) esc/src/ak_esc.c esc/src/ak_esc_cfg.c esc/src/ak_esc_diag.c esc/src/ak_esc_dshot.c
.PHONY: check-dshot-bidir
check-dshot-bidir:
	@mkdir -p build/host
	$(HOST_CC) -std=c11 -O2 -Wall -Wextra -Werror -Isrc/core -Isrc/core/flight -Iesc/include -Iesc/tests tools/host/test_dshot_bidir.c $(DSHOT_BIDIR_SRCS) -lm -o build/host/test_dshot_bidir
	build/host/test_dshot_bidir
# Host compiler: the STM32F405's ordinary PWM motor output (dshot_khz 0) and
# every way into and out of it, over registers held in memory.
PWM_SRCS := $(addprefix src/arch/stm32f405/,output.c gpio.c systick.c) $(addprefix src/core/flight/,ak_dshot_bidir.c ak_dshot_capture.c ak_dshot_gcr.c ak_dshot_timing.c ak_math.c ak_output.c)
.PHONY: check-pwm
check-pwm:
	@mkdir -p build/host
	$(HOST_CC) -std=c11 -O2 -Wall -Wextra -Werror -D_GNU_SOURCE -DAK_HOST_TICK -no-pie -fno-pie -Isrc/core -Isrc/core/flight -Isrc/arch/stm32f405 -include tools/host/sim_stm32_regs.h tools/host/test_pwm_output.c $(PWM_SRCS) -lm -o build/host/test_pwm_output
	build/host/test_pwm_output
# The quadrotor's vertical loop against a plant whose hover throttle moves.
check-nav:
	@mkdir -p build/host
	$(HOST_CC) -std=c11 -O2 -Wall -Wextra -Isrc/core -Isrc/core/flight -Isrc/core/filter -Isrc/core/sensors tools/host/test_velocity_hold.c $(HOST_SRCS) -lm -o build/host/test_velocity_hold
	build/host/test_velocity_hold
# The manual switch: sticks straight to the mixer.
check-manual:
	@mkdir -p build/host
	$(HOST_CC) -std=c11 -O2 -Wall -Wextra -Isrc/core -Isrc/core/flight -Isrc/core/filter -Isrc/core/sensors tools/host/test_manual_mode.c $(HOST_SRCS) -lm -o build/host/test_manual_mode
	build/host/test_manual_mode
# When a wing in its lost-link descent goes back to the pilot.
check-link-recovery:
	@mkdir -p build/host
	$(HOST_CC) -std=c11 -O2 -Wall -Wextra -Isrc/core -Isrc/core/flight -Isrc/core/filter -Isrc/core/sensors tools/host/test_link_recovery.c $(HOST_SRCS) -lm -o build/host/test_link_recovery
	build/host/test_link_recovery
# Host tests that compile main.c. The board functions it calls are generated,
# each returning 0. $(1) is the name of a tools/host/test_$(1).c.
define main_host_test
	@mkdir -p build/host
	$(HOST_CC) -std=c11 -O1 -Isrc/core -Isrc/core/flight -Isrc/core/filter -Isrc/core/sensors -DAK_PRODUCT=host -r -nostdlib tools/host/test_$(1).c $(HOST_SRCS) $(2) -o build/host/$(1).o
	nm -u build/host/$(1).o | awk '$$2 ~ /^ak_/ {print "long " $$2 "(void) { return 0; }"}' > build/host/$(1)_stubs.c
	$(HOST_CC) -std=c11 -O1 build/host/$(1).o build/host/$(1)_stubs.c -lm -o build/host/test_$(1)
endef
# The saved configuration at its longest, on the table main.c builds.
check-config-record:
	$(call main_host_test,config_record)
	build/host/test_config_record
	build/host/test_config_record esp32
# Every reason the aircraft would not arm, and the console's list of them.
check-arming:
	$(call main_host_test,arming,src/core/ak_proto.c)
	build/host/test_arming
# Every IMU driver read with a chip's sign, through alignment and the estimator.
check-imu:
	@mkdir -p build/host
	$(HOST_CC) -std=c11 -O2 -Wall -Wextra -Isrc/core -Isrc/core/flight -Isrc/core/filter -Isrc/core/sensors tools/host/test_imu_sign.c $(HOST_SRCS) -lm -o build/host/test_imu_sign
	build/host/test_imu_sign
include sim.mk

clean:
	@python3 -c 'from pathlib import Path; import shutil, sys; p=Path("$(OUT)").resolve(); root=Path.cwd().resolve(); build=root/"build"; home=Path.home().resolve(); (p != root and p not in root.parents and p != p.parent and p != home) or sys.exit(f"refusing to clean unsafe OUT: {p}"); (not p.exists()) or (build in p.parents or (p / ".cflags").is_file()) or sys.exit(f"refusing to clean {p}: not under build/ and no .cflags marker"); shutil.rmtree(p, ignore_errors=True)'
