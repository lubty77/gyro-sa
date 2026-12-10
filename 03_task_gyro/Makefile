# ==============================================================================
# Student Project 03: Betaflight TASK_GYRO (Pure Classical Heptagon SIL)
#
# Targets:
#   make          - Compile Heptagon (.epi/.ept) -> C -> SIL binary
#   make test     - Run all 3 flight scenarios + C reference differential check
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
GYRO_EPT  := heptagon/gyro.ept

HEPT_INC  := $(STDLIB_FLAG) -I $(abspath $(BUILD_DIR)) -I $(abspath heptagon)
CFLAGS    := -O2 -Wall -Wextra -Wno-unused-parameter -Wno-unused-variable \
             -Iharness \
             -Iref \
             -I$(BUILD_DIR)/gyro_types_c \
             -I$(BUILD_DIR)/gyro_c

OBJS := $(BUILD_DIR)/gyro_types_types.o \
        $(BUILD_DIR)/gyro_types.o \
        $(BUILD_DIR)/gyro_local_types.o \
        $(BUILD_DIR)/gyro.o \
        $(BUILD_DIR)/ref_gyro.o \
        $(BUILD_DIR)/gyro_ext_c.o \
        $(BUILD_DIR)/main.o

BIN := $(BUILD_DIR)/gyro_sil

.PHONY: all build test metrics bench benchmark clean

all: $(BIN)

build: all

$(BUILD_DIR)/gyro_c/gyro.c: heptagon/gyro_ext.epi heptagon/gyro_types.ept $(GYRO_EPT)
	@mkdir -p $(BUILD_DIR)
	cd $(BUILD_DIR) && $(HEPTC) $(HEPT_INC) $(abspath heptagon/gyro_ext.epi)
	cd $(BUILD_DIR) && $(HEPTC) $(HEPT_INC) -target c $(abspath heptagon/gyro_types.ept)
	cd $(BUILD_DIR) && $(HEPTC) $(HEPT_INC) -target c $(abspath $(GYRO_EPT))

$(BUILD_DIR)/gyro_types_types.o: $(BUILD_DIR)/gyro_c/gyro.c
	$(CC) $(CFLAGS) -c $(BUILD_DIR)/gyro_types_c/gyro_types_types.c -o $@

$(BUILD_DIR)/gyro_types.o: $(BUILD_DIR)/gyro_c/gyro.c
	$(CC) $(CFLAGS) -c $(BUILD_DIR)/gyro_types_c/gyro_types.c -o $@

$(BUILD_DIR)/gyro_local_types.o: $(BUILD_DIR)/gyro_c/gyro.c
	$(CC) $(CFLAGS) -Wno-return-type -c $(BUILD_DIR)/gyro_c/gyro_types.c -o $@

$(BUILD_DIR)/gyro.o: $(BUILD_DIR)/gyro_c/gyro.c harness/gyro_ext.h
	$(CC) $(CFLAGS) -c $(BUILD_DIR)/gyro_c/gyro.c -o $@

$(BUILD_DIR)/ref_gyro.o: ref/ref_gyro.c ref/ref_gyro.h harness/gyro_ext.h
	@mkdir -p $(BUILD_DIR)
	$(CC) $(CFLAGS) -c ref/ref_gyro.c -o $@

$(BUILD_DIR)/gyro_ext_c.o: harness/gyro_ext_c.c harness/gyro_ext.h
	@mkdir -p $(BUILD_DIR)
	$(CC) $(CFLAGS) -c harness/gyro_ext_c.c -o $@

$(BUILD_DIR)/main.o: harness/main.c $(BUILD_DIR)/gyro_c/gyro.c ref/ref_gyro.h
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
