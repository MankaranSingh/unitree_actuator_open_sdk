# -----------------------------------------------------------------------------
# Unitree Actuator SDK compatible build driver
#
# - Drives the CMake/Ninja build
# - Optionally builds Python bindings (pybind11)
# - Can build Python wheels via cibuildwheel (pyproject.toml)
# -----------------------------------------------------------------------------

BUILD ?= debug
BUILD_DIR := build
CMAKE ?= cmake
PYTHON ?= python3
.RECIPEPREFIX := >

HAVE_NINJA := $(shell command -v ninja >/dev/null 2>&1 && echo 1 || echo 0)
ifeq ($(HAVE_NINJA),1)
  CMAKE_GENERATOR ?= Ninja
else
  CMAKE_GENERATOR ?= Unix Makefiles
endif

# Set PYTHON_BINDINGS=1 to enable building the local Python module via CMake.
PYTHON_BINDINGS ?= 0

ifdef VERBOSE
  CMAKE_BUILD_FLAGS := --verbose
endif

ifeq ($(BUILD),release)
  # ok
else ifeq ($(BUILD),debug)
  # ok
else
  $(error BUILD must be either 'debug' or 'release')
endif

ifeq ($(OS),Windows_NT)
  HOST_OS := Windows
else
  HOST_OS := $(shell uname)
endif

ifeq ($(HOST_OS),Linux)
  HOST_CPU := $(shell uname -m)
  OUTPUT_TARGET := $(HOST_CPU)-unknown-linux-gnu
else ifeq ($(HOST_OS),Darwin)
  HOST_CPU := $(shell uname -m)
  OUTPUT_TARGET := $(HOST_CPU)-apple-darwin
else
  HOST_CPU := $(shell uname -m)
  OUTPUT_TARGET := $(HOST_CPU)-unknown-$(HOST_OS)
endif

OUTPUT_DIR := $(BUILD_DIR)/$(OUTPUT_TARGET)/$(BUILD)

CMAKE_FLAGS :=

PYTHON_EXE := $(shell $(PYTHON) -c "import sys; print(sys.executable)")
PYBIND11_CMAKEDIR := $(shell $(PYTHON) -m pybind11 --cmakedir 2>/dev/null)

UNITREE_BUILD_PYTHON := OFF
ifeq ($(PYTHON_BINDINGS),1)
  UNITREE_BUILD_PYTHON := ON
endif

CMAKE_FLAGS += -DUNITREE_BUILD_PYTHON=$(UNITREE_BUILD_PYTHON)

ifeq ($(PYTHON_BINDINGS),1)
  CMAKE_FLAGS += -DPython_EXECUTABLE=$(PYTHON_EXE)
  ifneq ($(strip $(PYBIND11_CMAKEDIR)),)
    CMAKE_FLAGS += -Dpybind11_DIR=$(PYBIND11_CMAKEDIR)
  endif
endif

.PHONY: all configure python clean wheels wheel-local

all: configure
>$(CMAKE) --build "$(OUTPUT_DIR)" --parallel $(CMAKE_BUILD_FLAGS)

python:
>@$(MAKE) all PYTHON_BINDINGS=1
>@$(PYTHON) -c "import pathlib, sysconfig; lib_dir = pathlib.Path('python/lib').resolve(); pth = pathlib.Path(sysconfig.get_paths()['purelib']) / 'unitree_actuator_open_sdk_local.pth'; pth.write_text(str(lib_dir) + '\n', encoding='utf-8'); print(f'Wrote {pth} -> {lib_dir}')"

configure:
>@$(CMAKE) -E make_directory $(OUTPUT_DIR)
>@if [ -f "$(OUTPUT_DIR)/CMakeCache.txt" ] && ! grep -q "CMAKE_GENERATOR:INTERNAL=$(CMAKE_GENERATOR)" "$(OUTPUT_DIR)/CMakeCache.txt"; then \
>  echo "Generator changed, resetting $(OUTPUT_DIR)"; \
>  $(CMAKE) -E rm -rf "$(OUTPUT_DIR)"; \
>  $(CMAKE) -E make_directory $(OUTPUT_DIR); \
>fi
>@$(CMAKE) -B "$(OUTPUT_DIR)" -DCMAKE_BUILD_TYPE=$(BUILD) -G "$(CMAKE_GENERATOR)" $(CMAKE_FLAGS)

WHEEL_DIR := $(BUILD_DIR)/wheels

$(WHEEL_DIR): export PATH := $(HOME)/.local/bin:$(PATH)

$(WHEEL_DIR):
>@$(PYTHON) -m pip install --upgrade pip cibuildwheel
>@$(PYTHON) -m cibuildwheel --output-dir $(WHEEL_DIR) .

wheels: $(WHEEL_DIR)

# Local (non-manylinux) wheel build helper.
wheel-local:
>@$(PYTHON) -m pip install --upgrade pip build
>@$(PYTHON) -m build --wheel --outdir $(WHEEL_DIR)

clean:
>@$(CMAKE) -E rm -rf "$(BUILD_DIR)"
