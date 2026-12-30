# =============================================================
# Makefile — Two-Link Robot Arm Dynamics Library
# =============================================================
# Builds the C shared library (libdynamics) in ./build/
# Supports both Windows (MinGW/WSL) and Linux.
#
# Usage:
#   make              — build the library
#   make debug        — build with AddressSanitizer
#   make clean        — remove build artifacts
#   make test-c       — build and run the C unit test harness
#   make valgrind     — run Valgrind on the test harness
# =============================================================

CC      ?= gcc
CFLAGS  := -Wall -Wextra -Wpedantic -fPIC -g -O0
LDFLAGS := -lm

# Detect OS
UNAME_S := $(shell uname -s 2>/dev/null || echo Windows)
ifeq ($(UNAME_S),Windows)
    TARGET_BUGGY := build/libdynamics_buggy.dll
    TARGET_FIXED := build/libdynamics_fixed.dll
    TARGET_EXE   := build/test_harness.exe
else
    TARGET_BUGGY := build/libdynamics_buggy.so
    TARGET_FIXED := build/libdynamics_fixed.so
    TARGET_EXE   := build/test_harness
endif

# Primary targets symlinked/copied as libdynamics.*
ifeq ($(UNAME_S),Windows)
    TARGET       := build/libdynamics.dll
else
    TARGET       := build/libdynamics.so
endif

.PHONY: all debug clean test-c valgrind asan use-fixed use-buggy test-fixed test-buggy

all: build $(TARGET_BUGGY) $(TARGET_FIXED) $(TARGET)

build:
	mkdir -p build

# Build buggy library (default active)
$(TARGET_BUGGY): src/dynamics.c src/dynamics.h | build
	$(CC) $(CFLAGS) -shared -o $@ $< $(LDFLAGS)
	@echo "Built buggy library: $@"

# Build fixed library
$(TARGET_FIXED): src/dynamics_fixed.c src/dynamics.h | build
	$(CC) $(CFLAGS) -shared -o $@ $< $(LDFLAGS)
	@echo "Built fixed library: $@"

# Default active library = buggy (for diagnosis workflow)
$(TARGET): $(TARGET_BUGGY) | build
	cp $< $@
	@echo "Active library (BUGGY): $@"

# AddressSanitizer build — catches the bug at runtime on Linux/WSL
asan: build
	$(CC) $(CFLAGS) -fsanitize=address,undefined -shared \
	    -o build/libdynamics_asan.so src/dynamics.c $(LDFLAGS)
	@echo "ASAN library: build/libdynamics_asan.so"

# debug target: build with ASAN + full debug info (listed in .PHONY and header)
debug: build
	$(CC) $(CFLAGS) -fsanitize=address,undefined -shared \
	    -o build/libdynamics_debug.so src/dynamics.c $(LDFLAGS)
	@echo "Debug+ASAN library: build/libdynamics_debug.so"

# C-level test harness (source files before -lm)
$(TARGET_EXE): tests/c/test_harness.c src/dynamics.c src/dynamics.h | build
	$(CC) $(CFLAGS) -o $@ tests/c/test_harness.c src/dynamics.c $(LDFLAGS)

test-c: $(TARGET_EXE)
	./$(TARGET_EXE)

valgrind: $(TARGET_EXE)
	valgrind --tool=memcheck \
	         --leak-check=full \
	         --track-origins=yes \
	         --error-exitcode=1 \
	         --show-leak-kinds=all \
	         ./$(TARGET_EXE)

clean:
	rm -rf build/
	@echo "Build directory removed."

# Swap active library to the fixed version
use-fixed: $(TARGET_FIXED) | build
	cp $(TARGET_FIXED) $(TARGET)
	@echo "Active library swapped to FIXED: $(TARGET)"

# Swap active library back to the buggy version
use-buggy: $(TARGET_BUGGY) | build
	cp $(TARGET_BUGGY) $(TARGET)
	@echo "Active library swapped to BUGGY: $(TARGET)"

# Run pytest with the fixed library
test-fixed: use-fixed
	ROBOTDYN_LIB=fixed python3 -m pytest tests/ -v

# Run pytest with the buggy library (skip golden-match test)
test-buggy: use-buggy
	ROBOTDYN_LIB=buggy python3 -m pytest tests/ -v
