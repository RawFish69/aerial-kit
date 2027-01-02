# The host programs that drive the whole firmware, and the checks built on them.
# Included by the Makefile; the unit tests and their probes are tests/Makefile.
#
#   make test          unit tests, probes, the simulator sessions and the checkers
#   make sil           the simulator sessions alone
#   make proto-test    the protocol clients against the simulated firmware
#   make fuzz          the parsers under bytes nobody sent them
#   make sanitize      the unit tests, sessions, clients and fuzzer under asan/ubsan
#   make ci            every stage, logged, by scripts/ci.sh

HOST_OUT ?= build-host
HOST_SIM_CFLAGS := -std=c11 -O2 -g -Wall -Wextra -Wshadow -Wconversion \
    -Wdouble-promotion -Isrc/core -Isrc/core/flight -Isrc/core/filter \
    -Isrc/core/sensors -Itests -Itools/host \
    -DAK_PRODUCT=$(PRODUCT) -DAK_BOARD=host -DAK_REV=$(REV)
HOST_SIM_KEYED := $(HOST_CC) $(HOST_SIM_CFLAGS)
HOST_SIM_CFLAGS += -DAK_STAMP_VALUE="$(STAMP)"

sim_flight := $(wildcard src/core/flight/*.c) $(wildcard src/core/filter/*.c) \
    $(wildcard src/core/sensors/*.c)
sim_support := $(addprefix src/core/,ak_text.c ak_params.c ak_ring.c ak_boot.c)
sim_core := $(sim_support) $(addprefix src/core/,ak_cli.c ak_proto.c \
    ak_console_link.c ak_crsf_tunnel.c ak_flashlog.c ak_perf.c ak_sched.c)
sim_obj = $(patsubst %.c,$(HOST_OUT)/%.o,$(1))

HOST_BINS := $(addprefix $(HOST_OUT)/aerialkit-,sim fw-sim fuzz replay gen-trace)
CONTROL_LIB := $(HOST_OUT)/libaerialkit-control.so
CONTROL_SRCS := $(sim_flight) $(sim_support) tools/host/ak_control.c
CONTROL_OBJS := $(patsubst %.c,$(HOST_OUT)/pic/%.o,$(CONTROL_SRCS))

# The one arch file the simulator links, with the host's cycle counter behind it.
$(HOST_OUT)/src/arch/arm/cortex-m4/cycles.o: HOST_SIM_CFLAGS += -Isrc/arch/stm32f405 -DAK_HOST_CYCLES

$(HOST_OUT)/.cflags: FORCE
	@mkdir -p $(@D)
	@printf '%s\n' '$(HOST_SIM_KEYED)' | cmp -s - $@ || printf '%s\n' '$(HOST_SIM_KEYED)' > $@

$(HOST_OUT)/%.o: %.c $(HOST_OUT)/.cflags
	@mkdir -p $(@D)
	$(HOST_CC) $(HOST_SIM_CFLAGS) -MMD -MP -c $< -o $@
$(HOST_OUT)/pic/%.o: %.c $(HOST_OUT)/.cflags
	@mkdir -p $(@D)
	$(HOST_CC) $(HOST_SIM_CFLAGS) -fPIC -MMD -MP -c $< -o $@

# The client's other end: the protocol and the real parameter table on a pipe.
$(HOST_OUT)/aerialkit-sim: $(call sim_obj,$(sim_flight) $(sim_support) \
    src/core/ak_proto.c src/core/ak_flashlog.c tools/host/akproto_sim.c)
# The whole firmware against a simulated aircraft. core/time.c is left out: the
# simulator supplies the clock, so time passes only when the firmware waits.
$(HOST_OUT)/aerialkit-fw-sim: $(call sim_obj,$(sim_flight) $(sim_core) \
    src/core/console.c src/core/main.c src/arch/arm/cortex-m4/cycles.c \
    tools/host/fw_sim.c tools/host/attitude_step.c tools/host/host_stubs.c \
    tests/host_cycles_model.c)
$(HOST_OUT)/aerialkit-fuzz: $(call sim_obj,$(sim_flight) $(sim_support) \
    src/core/ak_proto.c src/core/ak_crsf_tunnel.c tools/host/fuzz_parsers.c)
$(HOST_OUT)/aerialkit-replay: $(call sim_obj,$(sim_flight) $(sim_support) tools/host/replay.c)
$(HOST_OUT)/aerialkit-gen-trace: $(call sim_obj,tools/host/gen-trace.c)
$(HOST_BINS):
	$(HOST_CC) $(HOST_SIM_CFLAGS) $^ -lm -o $@
$(CONTROL_LIB): $(CONTROL_OBJS)
	$(HOST_CC) $(HOST_SIM_CFLAGS) -shared $^ -lm -o $@

-include $(shell find $(HOST_OUT) -name '*.d' 2>/dev/null)

.PHONY: host sil test checks proto-test fuzz sanitize attitude-kinematics \
    estimator-oracle config-policy config-recycle timing boards boards-check \
    contract-check records-check image-report image-report-check ci FORCE

host: $(HOST_BINS) $(CONTROL_LIB)

sil: $(HOST_OUT)/aerialkit-fw-sim
	@scripts/sil.sh $< $(HOST_OUT)

# --- the probes: programs that measure the core against an answer worked out
# independently. Four are tests/Makefile's; the fifth measures the simulator.
estimator-oracle config-policy config-recycle timing:
	@$(MAKE) --no-print-directory -C tests $(subst -,_,$@) HOST_CC="$(HOST_CC)" $(if $(TESTS_OUT),OUT=$(TESTS_OUT))
$(HOST_OUT)/attitude-kinematics: tests/oracle/test_attitude_kinematics.c \
    $(call sim_obj,tools/host/attitude_step.c src/core/flight/ak_math.c)
	@mkdir -p $(@D)
	$(HOST_CC) $(HOST_SIM_CFLAGS) $^ -lm -o $@
attitude-kinematics: $(HOST_OUT)/attitude-kinematics
	@$<

# --- the protocol clients against the simulated firmware ---------------------
proto-test: $(HOST_OUT)/aerialkit-sim $(HOST_OUT)/aerialkit-fw-sim
	AK_SIM=$(HOST_OUT)/aerialkit-sim AK_PRODUCT=$(PRODUCT) python3 tools/akproto_check.py
	AK_SIM=$(HOST_OUT)/aerialkit-fw-sim AK_PRODUCT=$(PRODUCT) python3 tools/akproto_firmware_check.py
	python3 tools/akproto_cli_check.py --out $(HOST_OUT)

FUZZ_ITERATIONS ?= 200000
FUZZ_SEED ?= 0x5EED2026
fuzz: $(HOST_OUT)/aerialkit-fuzz
	@$< --iterations $(FUZZ_ITERATIONS) --seed $(FUZZ_SEED)

# --- the checkers ------------------------------------------------------------
boards:
	@python3 tools/board_resources.py $(if $(PINS),--show-pins,)
boards-check:
	@python3 tools/board_resources.py
	@python3 tools/board_resources_check.py
	@python3 tools/board_address_check.py --self-test
	@python3 tools/board_address_check.py
contract-check:
	@python3 tools/contract_check.py
records-check:
	@python3 tools/records_check.py
	@python3 tools/records_check.py --self-test
image-report-check:
	@python3 tools/image_report_check.py
image-report: $(OUT)/$(PRODUCT).elf
	@python3 tools/image_report.py --readelf $(CROSS)readelf --nm $(CROSS)nm \
	    $(PRODUCT)=$<

# time.c is in no simulator link; esp32_sources_check reads its object too.
# A sanitized library loaded into python needs the runtime loaded first.
CONTROL_LIB_ENV :=
ifneq (,$(findstring -fsanitize=address,$(HOST_CC)))
CONTROL_LIB_ENV := LD_PRELOAD=$(shell $(firstword $(HOST_CC)) -print-file-name=libasan.so) \
    LSAN_OPTIONS=suppressions=$(CURDIR)/tools/lsan.supp
endif

checks: $(HOST_OUT)/aerialkit-fw-sim $(HOST_OUT)/src/core/time.o $(CONTROL_LIB) \
    boards-check contract-check \
    records-check image-report-check
	@python3 tools/bench_check.py --sim --sim-binary $(HOST_OUT)/aerialkit-fw-sim \
	    --out $(HOST_OUT)/bench-check.log
	@python3 tools/bench_port_check.py --out $(HOST_OUT)
	@python3 tools/bench_read_check.py
	@AK_SIM=$(HOST_OUT)/aerialkit-fw-sim python3 tools/reference_defaults_check.py
	@python3 tools/docs_check.py $(HOST_OUT)/aerialkit-fw-sim
	@python3 tools/docs_check.py --self-test
	@python3 tools/param_name_check.py --self-test
	@python3 tools/param_name_check.py --board $(HOST_OUT)/aerialkit-fw-sim
	@python3 tools/suite_scope_check.py --self-test
	@python3 tools/suite_scope_check.py
	@python3 tools/command_smoke.py $(HOST_OUT)/aerialkit-fw-sim
	@python3 tools/esp32_sources_check.py --self-test $(HOST_OUT)
	@python3 tools/esp32_sources_check.py $(HOST_OUT)
	@$(CONTROL_LIB_ENV) AK_CONTROL_LIB=$(CONTROL_LIB) AK_REV='$(REV)' python3 tools/akcontrol_check.py

# The hand-written check-* programs the Makefile already has.
HOST_CHECKS := check-estimator check-imu check-manual check-link-recovery \
    check-nav check-config-record check-arming check-dshot-bidir check-pwm

test:
	@$(if $(SKIP_UNIT),:,$(MAKE) --no-print-directory -C tests HOST_CC="$(HOST_CC)")
	@$(MAKE) --no-print-directory $(HOST_CHECKS) attitude-kinematics
	@$(MAKE) --no-print-directory sil fuzz
	@$(MAKE) --no-print-directory checks proto-test

# The unit tests' register and bus checks map fixed addresses, one of them
# inside asan's shadow gap, hence protect_shadow_gap=0 for that run only. The
# check-* programs are left out: several are linked with -nostdlib.
SAN_OUT ?= build-asan
SAN_FLAGS ?= -fsanitize=address,undefined,float-divide-by-zero,float-cast-overflow \
    -fno-omit-frame-pointer -fno-sanitize-recover=all
sanitize:
	@ASAN_OPTIONS=protect_shadow_gap=0 $(MAKE) --no-print-directory -C tests \
	    HOST_CC="$(HOST_CC) $(SAN_FLAGS)" OUT=build-asan
	@$(MAKE) --no-print-directory host test boards-check contract-check \
	    estimator-oracle config-policy \
	    config-recycle timing SKIP_UNIT=1 HOST_CHECKS= HOST_OUT=$(SAN_OUT) \
	    TESTS_OUT=build-asan HOST_CC="$(HOST_CC) $(SAN_FLAGS)"

ci:
	@scripts/ci.sh
