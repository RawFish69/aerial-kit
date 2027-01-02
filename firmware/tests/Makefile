# Host unit tests for AK Firmware: the real sources, compiled with the host
# compiler and run against modelled registers, buses and IDF drivers.
#
#   make -C firmware/tests -j2          build and run everything
#   make -C firmware/tests flight       one group (see GROUPS)
#   make -C firmware/tests probes       the four standalone programs in oracle/
#   make -C firmware/tests timing       one of them (see PROBES)
#   make -C firmware/tests build -j2    build only

HOST_CC ?= cc
OUT     ?= build
ROOT    := ..

GROUPS := flight filter sensors radio console log dshot registers system esp32 selftest
# Each of these has its own main(): it measures the core against an answer
# worked out independently, or against a policy that needs a clean process.
PROBES := estimator_oracle config_policy config_recycle timing

CFLAGS_COMMON := -std=c11 -O2 -g -Wall -Wextra -Wshadow -Wconversion \
    -Wdouble-promotion -I$(ROOT)/src/core -I$(ROOT)/src/core/flight \
    -I$(ROOT)/src/core/filter -I$(ROOT)/src/core/sensors -I. \
    -DAK_PRODUCT=aerialkit-host -DAK_BOARD=host -DAK_REV=test
# Fixed, so that two builds of the same tree are the same objects.
CFLAGS_COMMON += -DAK_STAMP_VALUE='"host tests"'

# ----------------------------------------------------------------- firmware ---
CORE_SRCS := $(addprefix src/core/,ak_text.c ak_params.c ak_ring.c ak_boot.c \
    ak_cli.c ak_proto.c ak_console_link.c ak_flashlog.c ak_perf.c ak_sched.c \
    ak_crsf_tunnel.c console.c time.c) \
    $(patsubst $(ROOT)/%,%,$(wildcard $(ROOT)/src/core/flight/*.c \
        $(ROOT)/src/core/filter/*.c $(ROOT)/src/core/sensors/*.c))

# The F405 port and its two board files, run against mapped registers.
ARCH_SRCS := $(addprefix src/arch/stm32f405/,clk.c gpio.c usart.c systick.c \
    output.c flash.c spi.c adc.c i2c.c usb.c system.c) \
    src/arch/arm/cortex-m4/fault.c src/arch/arm/cortex-m4/cycles.c \
    src/boards/FEATHER_F405/board.c src/boards/AERIALKIT_F405/board.c

# The AT32F435 port and its board. Its entry points are renamed for the host
# build (AK_HOST_AT32), so that both parts link into one binary.
AT32_SRCS := $(addprefix src/arch/at32f435/,clk.c gpio.c usart.c systick.c \
    output.c flash.c spi.c adc.c i2c.c usb.c system.c) \
    src/boards/AERIALKIT_GHF435/board.c

# The ESP32 port, run against the stand-in IDF headers in idf-stub/.
ESP_SRCS := $(addprefix src/arch/esp32/,output.c spi.c i2c.c uart.c adc.c \
    net.c fault.c led.c system.c) \
    src/boards/ESP32C3DEV/board.c

# ------------------------------------------------------------------- objects ---
TEST_SRCS := $(wildcard *.c)
FW_OBJS   := $(patsubst %.c,$(OUT)/fw/%.o,$(CORE_SRCS) $(ARCH_SRCS) $(AT32_SRCS) $(ESP_SRCS)) \
    $(OUT)/fw/src/arch/esp32/output_14bit.o $(OUT)/fw/src/arch/esp32/adc_curve.o
TEST_OBJS := $(patsubst %.c,$(OUT)/%.o,$(TEST_SRCS))
BIN       := $(OUT)/aerialkit-tests
PROBE_BINS := $(addprefix $(OUT)/probe_,$(PROBES))
PROBE_LIB := $(OUT)/libprobes.a

.PHONY: all test unit probes build clean $(GROUPS) $(PROBES) FORCE
.DEFAULT_GOAL := all
all: test
build: $(BIN) $(PROBE_BINS)
test: unit probes
unit: $(BIN)
	@$(BIN) > $(OUT)/test.log || { grep -E 'FAILED|checks,' $(OUT)/test.log; exit 1; }
	@tail -n 1 $(OUT)/test.log
probes: $(PROBES)
$(GROUPS): $(BIN)
	@$(BIN) $@
$(PROBES): %: $(OUT)/probe_%
	@$< > $<.log || { grep -iE 'fail' $<.log; echo "$@ FAILED"; exit 1; }
	@echo "$@ ok"

$(BIN): $(FW_OBJS) $(TEST_OBJS)
	@echo "link $@"
	@$(HOST_CC) $(CFLAGS_COMMON) $^ -lm -o $@

# A probe takes from the archive only what it calls.
$(PROBE_LIB): $(FW_OBJS) $(filter-out $(OUT)/test_aerialkit.o,$(TEST_OBJS))
	@rm -f $@
	@$(AR) rcs $@ $^
$(PROBE_BINS): $(OUT)/probe_%: $(OUT)/oracle/test_%.o $(PROBE_LIB)
	@echo "link $@"
	@$(HOST_CC) $(CFLAGS_COMMON) $< -Wl,--start-group $(PROBE_LIB) -Wl,--end-group -lm -o $@
$(OUT)/oracle/test_config_recycle.o: EXTRA = $(F405)

# Every object depends on the flags it was built with, so a changed define
# rebuilds it.
$(OUT)/fw/%.o: $(ROOT)/%.c $(OUT)/flags
	@mkdir -p $(@D)
	$(HOST_CC) $(CFLAGS_COMMON) $(EXTRA) -MMD -MP -c $< -o $@
$(OUT)/%.o: %.c $(OUT)/flags
	@mkdir -p $(@D)
	$(HOST_CC) $(CFLAGS_COMMON) $(EXTRA) -MMD -MP -c $< -o $@
$(OUT)/flags: FORCE
	@mkdir -p $(@D)
	@{ printf '%s\n' "$(HOST_CC)" "$(subst ",\",$(CFLAGS_COMMON))"; cat Makefile; } | cmp -s - $@ || \
	  { printf '%s\n' "$(HOST_CC)" "$(subst ",\",$(CFLAGS_COMMON))"; cat Makefile; } > $@
FORCE:

# ---------------------------------------------------------- per-object flags ---
# Only these objects see a port's own headers, so the core cannot reach an MCU
# header by accident. The AK_HOST_* defines are the seams the sources provide.
F405    := -I$(ROOT)/src/arch/stm32f405
FEATHER := $(F405) -I$(ROOT)/src/boards/FEATHER_F405
ESP     := -I$(ROOT)/src/arch/esp32 -Iidf-stub
ESPDEV  := $(ESP) -I$(ROOT)/src/boards/ESP32DEV

fw-obj = $(patsubst %,$(OUT)/fw/src/%.o,$(1))

# -Wno-conversion: the board hands a pointer-sized flash address to a 32-bit
# flash driver, which is exact on the part and not on a 64-bit host.
$(OUT)/fw/src/boards/FEATHER_F405/board.o: EXTRA = $(FEATHER) -Wno-conversion
$(OUT)/test_board_feather.o: EXTRA = $(FEATHER)
$(OUT)/test_custom_radio.o: EXTRA = $(FEATHER)
$(OUT)/test_arch.o: EXTRA = $(F405)
$(OUT)/test_regs.o $(OUT)/test_sched.o $(OUT)/test_i2c.o: EXTRA = $(F405)
$(OUT)/host_flash_model.o $(OUT)/host_i2c_model.o: EXTRA = $(F405)

# Two boards on the F405 cannot both define ak_board_init() in one binary. The
# Feather keeps the plain names; AERIALKIT_F405's board file and its test see
# every ak_board_* name renamed.
F405_BOARD := $(F405) -I$(ROOT)/src/boards/AERIALKIT_F405 $(foreach n,\
    $(shell grep -ohE '\bak_board_[a-z0-9_]+' $(ROOT)/src/core/ak_board.h \
        $(ROOT)/src/boards/AERIALKIT_F405/board.c | sort -u),\
    -D$(n)=$(n:ak_board_%=ak_f405board_%))
$(OUT)/fw/src/boards/AERIALKIT_F405/board.o: EXTRA = $(F405_BOARD) -Wno-conversion
$(OUT)/test_board_f405.o: EXTRA = $(F405_BOARD)

AT32 := -I$(ROOT)/src/arch -I$(ROOT)/src/arch/at32f435 -DAK_HOST_AT32
GHF435 := $(AT32) -I$(ROOT)/src/boards/AERIALKIT_GHF435
$(OUT)/fw/src/boards/AERIALKIT_GHF435/board.o: EXTRA = $(GHF435) -Wno-conversion
$(OUT)/test_arch_at32.o $(OUT)/test_board_ghf435.o: EXTRA = $(GHF435)
$(OUT)/host_flash_model_at32.o $(OUT)/host_i2c_model_at32.o: EXTRA = $(AT32)
$(call fw-obj,arch/at32f435/clk arch/at32f435/gpio arch/at32f435/systick \
    arch/at32f435/usart arch/at32f435/output): EXTRA = $(AT32)
$(call fw-obj,arch/at32f435/flash): EXTRA = $(AT32) -DAK_HOST_FLASH_AT32
$(call fw-obj,arch/at32f435/spi): EXTRA = $(AT32) -DAK_HOST_SPI_AT32
$(call fw-obj,arch/at32f435/adc): EXTRA = $(AT32) -DAK_HOST_ADC_AT32
$(call fw-obj,arch/at32f435/i2c): EXTRA = $(AT32) -DAK_HOST_I2C_AT32
$(call fw-obj,arch/at32f435/usb): EXTRA = $(AT32) -DAK_HOST_USB
$(call fw-obj,arch/at32f435/system): EXTRA = $(AT32) -DAK_HOST_SYSTEM

$(call fw-obj,arch/arm/cortex-m4/fault): EXTRA = $(FEATHER)
$(call fw-obj,arch/arm/cortex-m4/cycles): EXTRA = $(F405) -DAK_HOST_CYCLES
$(call fw-obj,core/time arch/stm32f405/systick): EXTRA = -DAK_HOST_TICK
$(call fw-obj,arch/stm32f405/flash): EXTRA = -DAK_HOST_FLASH
$(call fw-obj,arch/stm32f405/spi): EXTRA = -DAK_HOST_SPI
$(call fw-obj,arch/stm32f405/adc): EXTRA = -DAK_HOST_ADC_F4
$(call fw-obj,arch/stm32f405/i2c): EXTRA = -DAK_HOST_I2C
$(call fw-obj,arch/stm32f405/usb): EXTRA = -DAK_HOST_USB
$(call fw-obj,arch/stm32f405/system): EXTRA = -DAK_HOST_SYSTEM

# -Wno-conversion on three ESP32 objects is for IDF's own bitfields.
$(call fw-obj,arch/esp32/output): EXTRA = $(ESP) -Wno-conversion
$(call fw-obj,arch/esp32/spi): EXTRA = $(ESP) -DAK_HOST_SPI_ESP
$(call fw-obj,arch/esp32/i2c): EXTRA = $(ESP) -DAK_HOST_I2C_ESP
$(call fw-obj,arch/esp32/uart): EXTRA = $(ESP)
$(call fw-obj,arch/esp32/adc): EXTRA = $(ESP) -DAK_HOST_ADC -DCONFIG_IDF_TARGET_ESP32=1
$(call fw-obj,arch/esp32/net): EXTRA = $(ESP) -DCONFIG_AK_NET_WIFI=1 -DAK_HOST_NET -Wno-conversion
$(call fw-obj,arch/esp32/led): EXTRA = $(ESPDEV)
$(call fw-obj,arch/esp32/fault): EXTRA = $(ESPDEV) -Dak_fault=ak_esp_fault \
    -Dak_fault_present=ak_esp_fault_present -Dak_fault_clear=ak_esp_fault_clear
$(call fw-obj,arch/esp32/system): EXTRA = $(ESPDEV) -Dak_arch_reset=ak_esp_arch_reset

$(OUT)/test_arch_esp32_bus.o $(OUT)/test_arch_esp32_uart.o: EXTRA = $(ESP)
$(OUT)/test_arch_esp32_output.o $(OUT)/test_arch_esp32_fault.o: EXTRA = $(ESPDEV)
$(OUT)/test_arch_esp32_adc.o: EXTRA = $(ESPDEV) -DAK_HOST_ADC
$(OUT)/test_arch_esp32_net.o: EXTRA = $(ESP) -DCONFIG_AK_NET_WIFI=1
$(OUT)/host_esp32_%.o: EXTRA = -Iidf-stub

C3_BOARD := $(ESP) -I$(ROOT)/src/boards/ESP32C3DEV -Dak_arch_reset=ak_esp_arch_reset $(foreach n,\
    $(shell grep -ohE '\bak_board_[a-z0-9_]+' $(ROOT)/src/core/ak_board.h \
        $(ROOT)/src/boards/ESP32C3DEV/board.c | sort -u),\
    -D$(n)=$(n:ak_board_%=ak_c3board_%))
$(OUT)/fw/src/boards/ESP32C3DEV/board.o: EXTRA = $(C3_BOARD) -Wno-conversion
$(OUT)/test_board_esp32c3.o: EXTRA = $(C3_BOARD)

# Two ESP32 files are built a second time, renamed, for the other chips' shape:
# a 14-bit LEDC timer, and an ADC without the original ESP32's line fitting.
OUTPUT_14BIT := $(foreach f,ready init set_rate write dshot_hz dshot_period \
    ccr_zero ccr_one frames_sent report,-Dak_esp_output_$(f)=ak_esp_output_14bit_$(f))
ADC_CURVE := $(foreach f,init mv report forget_for_host,-Dak_esp_adc_$(f)=ak_esp_adc_curve_$(f))

$(OUT)/fw/src/arch/esp32/output_14bit.o: $(ROOT)/src/arch/esp32/output.c $(OUT)/flags
	@mkdir -p $(@D)
	$(HOST_CC) $(CFLAGS_COMMON) $(ESP) -Wno-conversion -DSOC_LEDC_TIMER_BIT_WIDTH=14 \
	    $(OUTPUT_14BIT) -MMD -MP -c $< -o $@
$(OUT)/fw/src/arch/esp32/adc_curve.o: $(ROOT)/src/arch/esp32/adc.c $(OUT)/flags
	@mkdir -p $(@D)
	$(HOST_CC) $(CFLAGS_COMMON) $(ESP) -DAK_HOST_ADC -DCONFIG_IDF_TARGET_ESP32=0 \
	    $(ADC_CURVE) -MMD -MP -c $< -o $@

-include $(FW_OBJS:.o=.d) $(TEST_OBJS:.o=.d) $(PROBES:%=$(OUT)/oracle/test_%.d)

clean:
	rm -rf build
