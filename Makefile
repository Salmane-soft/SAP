# ==============================================================================
# Student Project 02: Betaflight TASK_BATTERY Suite (Pure Classical Heptagon SIL)
#
# Targets:
#   make          - Compile Heptagon (.epi/.ept) -> C -> SIL binary
#   make test     - Run all 3 battery scenarios + C reference differential check
#   make metrics  - Report LOC, .text size, state size, copies & ns/tick speed
#   make clean    - Remove build artifacts
#
# ==============================================================================

ifneq ($(wildcard $(HOME)/heptagon-stock/bin/heptc),)
  HEPTC       ?= $(HOME)/heptagon-stock/bin/heptc
  HEPT_STDLIB ?= $(HOME)/heptagon-stock/lib
  STDLIB_FLAG := -stdlib $(HEPT_STDLIB)
  override HEPTLIB := $(HEPT_STDLIB)
  export HEPTLIB
else
  HEPTC       ?= heptc
  STDLIB_FLAG :=
endif
CC          ?= clang

BUILD_DIR := build
BAT_EPT   := heptagon/battery.ept

HEPT_INC  := $(STDLIB_FLAG) -I $(abspath $(BUILD_DIR)) -I $(abspath heptagon)
CFLAGS    := -O2 -Wall -Wextra -Wno-unused-parameter -Wno-unused-variable \
             -Iharness \
             -Iref \
             -I$(BUILD_DIR)/battery_types_c \
             -I$(BUILD_DIR)/battery_c

OBJS := $(BUILD_DIR)/battery_types_types.o \
        $(BUILD_DIR)/battery_types.o \
        $(BUILD_DIR)/battery_local_types.o \
        $(BUILD_DIR)/battery.o \
        $(BUILD_DIR)/ref_battery.o \
        $(BUILD_DIR)/battery_ext_c.o \
        $(BUILD_DIR)/main.o

BIN := $(BUILD_DIR)/battery_sil

.PHONY: all build test metrics bench benchmark clean

all: $(BIN)

build: all

$(BUILD_DIR)/battery_c/battery.c: heptagon/battery_ext.epi heptagon/battery_types.ept $(BAT_EPT)
	@mkdir -p $(BUILD_DIR)
	cd $(BUILD_DIR) && $(HEPTC) $(HEPT_INC) $(abspath heptagon/battery_ext.epi)
	cd $(BUILD_DIR) && $(HEPTC) $(HEPT_INC) -target c $(abspath heptagon/battery_types.ept)
	cd $(BUILD_DIR) && $(HEPTC) $(HEPT_INC) -target c $(abspath $(BAT_EPT))

$(BUILD_DIR)/battery_types_types.o: $(BUILD_DIR)/battery_c/battery.c
	$(CC) $(CFLAGS) -c $(BUILD_DIR)/battery_types_c/battery_types_types.c -o $@

$(BUILD_DIR)/battery_types.o: $(BUILD_DIR)/battery_c/battery.c
	$(CC) $(CFLAGS) -c $(BUILD_DIR)/battery_types_c/battery_types.c -o $@

$(BUILD_DIR)/battery_local_types.o: $(BUILD_DIR)/battery_c/battery.c
	$(CC) $(CFLAGS) -Wno-return-type -c $(BUILD_DIR)/battery_c/battery_types.c -o $@

$(BUILD_DIR)/battery.o: $(BUILD_DIR)/battery_c/battery.c harness/battery_ext.h
	$(CC) $(CFLAGS) -c $(BUILD_DIR)/battery_c/battery.c -o $@

$(BUILD_DIR)/ref_battery.o: ref/ref_battery.c ref/ref_battery.h harness/battery_ext.h
	@mkdir -p $(BUILD_DIR)
	$(CC) $(CFLAGS) -c ref/ref_battery.c -o $@

$(BUILD_DIR)/battery_ext_c.o: harness/battery_ext_c.c harness/battery_ext.h
	@mkdir -p $(BUILD_DIR)
	$(CC) $(CFLAGS) -c harness/battery_ext_c.c -o $@

$(BUILD_DIR)/main.o: harness/main.c $(BUILD_DIR)/battery_c/battery.c ref/ref_battery.h
	$(CC) $(CFLAGS) -c harness/main.c -o $@

$(BIN): $(OBJS)
	$(CC) $(CFLAGS) $^ -lm -o $@

test: $(BIN)
	./$(BIN)

metrics: $(BIN)
	python3 harness/metrics.py $(BUILD_DIR)

bench benchmark: metrics

clean:
	rm -rf build *_c heptagon/*_c \
	       *.epci *.mls *.epo *.log heptagon/*.epci heptagon/*.mls heptagon/*.epo heptagon/*.log \
	       *.o *.dSYM *~ .DS_Store harness/__pycache__
