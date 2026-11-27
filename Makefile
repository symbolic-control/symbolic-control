# Recipe lines must begin with a tab.
.DEFAULT_GOAL := all
.DELETE_ON_ERROR:

CXX := g++
AR := ar

OPT_LEVEL ?= 2
LTO ?= 0
NATIVE ?= 0
OPENMP ?= 0
AUTOVEC ?= 1
CUDA ?= 0
CUDA_ARCH ?= 80
NVCC ?= nvcc
THREAD_FLAGS ?= -pthread

CPPFLAGS ?=
CXXFLAGS ?= -O$(OPT_LEVEL) -g -Wall -Wextra -Wpedantic
LDFLAGS ?=
LDLIBS ?=

PERFORMANCE_FLAGS := $(if $(filter 1,$(LTO)),-flto) $(if $(filter 1,$(NATIVE)),-march=native)
OPENMP_FLAGS := $(if $(filter 1,$(OPENMP)),-fopenmp)
ifeq ($(AUTOVEC),0)
PERFORMANCE_FLAGS += -fno-tree-loop-vectorize -fno-tree-slp-vectorize
endif
ifeq ($(LTO),1)
AR := $(shell $(CXX) -print-prog-name=gcc-ar)
endif

# Keep configurations in separate output directories for benchmarking.
BUILD_PROFILE := O$(OPT_LEVEL)$(if $(filter 1,$(LTO)),-lto)$(if $(filter 1,$(NATIVE)),-native)$(if $(filter 1,$(OPENMP)),-openmp)$(if $(filter 0,$(AUTOVEC)),-no-autovec)
ifeq ($(CUDA),1)
BUILD_PROFILE := $(BUILD_PROFILE)-cuda-sm$(CUDA_ARCH)
THERMAL_CUDA_CPPFLAGS := -DSYMBOLIC_THERMAL_CUDA
CUDA_HOME ?= $(abspath $(dir $(shell command -v $(NVCC)))/..)
endif
BUILD_DIR := $(if $(filter O2,$(BUILD_PROFILE)),build,build/$(BUILD_PROFILE))
OBJ_DIR := $(BUILD_DIR)/obj
BIN_DIR := $(BUILD_DIR)/bin
LIB_DIR := $(BUILD_DIR)/lib
LIBRARY := $(LIB_DIR)/libsymbolic.a

# Recursively discover sources.
rwildcard = $(wildcard $(1)$(2)) $(foreach d,$(wildcard $(1)*/),$(call rwildcard,$(d),$(2)))

LIB_SOURCES := $(call rwildcard,src/,*.cpp)
LIB_OBJECTS := $(patsubst %.cpp,$(OBJ_DIR)/%.o,$(LIB_SOURCES))

# Each application has apps/<name>/main.cpp.
APPS := $(patsubst apps/%/main.cpp,%,$(wildcard apps/*/main.cpp))
EXECUTABLES := $(addprefix $(BIN_DIR)/,$(APPS))
APP_OBJECTS :=

CHECK_SOURCES := $(call rwildcard,tests/,*_check.cpp)
CHECK_OBJECTS := $(patsubst %.cpp,$(OBJ_DIR)/%.o,$(CHECK_SOURCES))
CHECK_EXECUTABLES := $(patsubst tests/%.cpp,$(BIN_DIR)/checks/%,$(CHECK_SOURCES))

.PHONY: all library apps check clean

all: library apps

library: $(LIBRARY)

apps: $(EXECUTABLES)

check: $(CHECK_EXECUTABLES) | $(BIN_DIR)/thermal
	@test -n "$^" || { printf '%s\n' 'No check programs found' >&2; exit 1; }
	@set -e; for check in $^; do \
		printf 'Running %s\n' "$$check"; \
		"$$check"; \
	done
	@sh tests/integration/thermal_observation_cli.sh "$(BIN_DIR)/thermal"

$(LIBRARY): $(LIB_OBJECTS)
	mkdir -p $(@D)
	rm -f $@
	$(AR) rcs $@ $^

# Compile the explicitly annotated kernels with the vectorizer in scalar ablations.
ifeq ($(OPENMP),1)
$(OBJ_DIR)/src/sets/packed_word_simd.o: private SIMD_KERNEL_FLAGS := -ftree-loop-vectorize
endif
# SIMD-only directives work in the default build without an OpenMP thread runtime.
$(OBJ_DIR)/apps/thermal/stencil_simd.o: private SIMD_KERNEL_FLAGS := -fopenmp-simd -ftree-loop-vectorize

$(OBJ_DIR)/%.o: %.cpp Makefile
	mkdir -p $(@D)
	$(CXX) $(CPPFLAGS) $(THERMAL_CUDA_CPPFLAGS) -Iinclude $(CXXFLAGS) $(PERFORMANCE_FLAGS) $(OPENMP_FLAGS) $(THREAD_FLAGS) $(SIMD_KERNEL_FLAGS) -std=c++20 -MMD -MP -c $< -o $@

# Include each application's helper sources.
define APP_RULE
APP_OBJECTS += $(patsubst %.cpp,$(OBJ_DIR)/%.o,$(call rwildcard,apps/$(1)/,*.cpp))
$(BIN_DIR)/$(1): $(patsubst %.cpp,$(OBJ_DIR)/%.o,$(call rwildcard,apps/$(1)/,*.cpp)) $(LIBRARY)
	mkdir -p $$(@D)
	$(CXX) $(CXXFLAGS) $(PERFORMANCE_FLAGS) $(OPENMP_FLAGS) $(THREAD_FLAGS) $(LDFLAGS) $$^ $$(LDLIBS) -o $$@
endef

$(foreach app,$(APPS),$(eval $(call APP_RULE,$(app))))

ifeq ($(CUDA),1)
CUDA_DEVICE_OBJ := $(OBJ_DIR)/apps/thermal/cuda/device.o
$(CUDA_DEVICE_OBJ): apps/thermal/cuda/device.cu apps/thermal/cuda/device.hpp apps/thermal/cuda/predecessor.hpp Makefile
	mkdir -p $(@D)
	$(NVCC) -std=c++17 -O$(OPT_LEVEL) -arch=sm_$(CUDA_ARCH) --fmad=false --prec-div=true -c $< -o $@

CUDA_TARGETS := $(BIN_DIR)/thermal $(BIN_DIR)/checks/integration/thermal_cuda_check
$(CUDA_TARGETS): $(CUDA_DEVICE_OBJ)
$(CUDA_TARGETS): private LDLIBS += -L$(CUDA_HOME)/lib64 -lcudart

.PHONY: cuda-check
cuda-check: $(BIN_DIR)/checks/integration/thermal_cuda_check $(BIN_DIR)/thermal
	$<
	$(BIN_DIR)/thermal --rooms 3 --solver cuda < /dev/null
endif

$(BIN_DIR)/checks/integration/thermal_factored_check: \
	$(addprefix $(OBJ_DIR)/apps/thermal/,ring_simd.o stencil.o stencil_simd.o)
$(CHECK_EXECUTABLES): $(BIN_DIR)/checks/%: $(OBJ_DIR)/tests/%.o $(LIBRARY)
	mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) $(PERFORMANCE_FLAGS) $(OPENMP_FLAGS) $(THREAD_FLAGS) $(LDFLAGS) $(filter-out $(LIBRARY),$^) $(LIBRARY) $(LDLIBS) -o $@

-include $(LIB_OBJECTS:.o=.d) $(APP_OBJECTS:.o=.d) $(CHECK_OBJECTS:.o=.d)

clean:
	rm -rf build
