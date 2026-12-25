# Makefile for GearShifterForMargus
# Cross-platform build automation for Linux, macOS, and Windows

SKETCH_DIR  := main_sketch_GearStickForMargus
SKETCH      := $(SKETCH_DIR)/main_sketch_GearStickForMargus.ino
FQBN        := arduino:avr:leonardo
LIB_DIR     := lib
BUILD_DIR   := build
PORT        ?= /dev/ttyACM0
BAUD        ?= 115200
# Memory-optimization build flags applied uniformly to sketch and libraries.
# Optional: append -DMAX_EFFECTS=8 after checking peak simultaneous effect count in your sims.
EXTRA_FLAGS ?= -DMAX_FFB_AXIS_COUNT=1 -DFFB_ENABLE_DEFAULT_EFFECT=0 -DJOYSTICK_ENABLE_SIMULATION_AXES=0 -DJOYSTICK_ENABLE_HAT_SWITCHES=0

# Detect available build tools in PATH
ARDUINO_CLI := $(shell command -v arduino-cli 2>/dev/null)

.PHONY: all build compile upload monitor clean submodules setup help

all: build

help:
	@echo "GearShifterForMargus Build System"
	@echo "=================================="
	@echo "Usage:"
	@echo "  make              - Ensure submodules exist and compile the sketch"
	@echo "  make upload       - Compile and upload to board (PORT=$(PORT))"
	@echo "  make monitor      - Open serial monitor (PORT=$(PORT), BAUD=$(BAUD))"
	@echo "  make submodules   - Initialize and recursively update git submodules"
	@echo "  make setup        - Install Arduino AVR core (for arduino-cli)"
	@echo "  make clean        - Remove build artifacts"

submodules:
	@if [ ! -f "$(LIB_DIR)/Adafruit_ADS1X15/Adafruit_ADS1X15.h" ] || [ ! -f "$(LIB_DIR)/ArduinoJoystickWithFFBLibrary/src/Joystick.h" ]; then \
		echo "==> Initializing and updating submodules..."; \
		git submodule update --init --recursive; \
	fi

setup:
ifdef ARDUINO_CLI
	@echo "==> Updating arduino-cli core index..."
	$(ARDUINO_CLI) core update-index
	@echo "==> Installing arduino:avr core..."
	$(ARDUINO_CLI) core install arduino:avr
else
	@echo "arduino-cli not found in PATH."
	@echo "To install on Linux:"
	@echo "  curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh | BINDIR=~/.local/bin sh"
	@exit 1
endif

build: submodules
ifdef ARDUINO_CLI
	@echo "==> Building with arduino-cli ($(FQBN))..."
	$(ARDUINO_CLI) compile --build-path $(BUILD_DIR) \
		--build-property "compiler.cpp.extra_flags=$(EXTRA_FLAGS)" \
		--build-property "compiler.c.extra_flags=$(EXTRA_FLAGS)" \
		$(SKETCH_DIR)
else
	@echo "Error: 'arduino-cli' was not found in PATH."
	@echo ""
	@echo "Install arduino-cli:"
	@echo "  curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh | BINDIR=~/.local/bin sh"
	@echo "  make setup"
	@exit 1
endif

compile: build

upload: build
	@echo "==> Uploading to $(PORT) using arduino-cli..."
	$(ARDUINO_CLI) upload -p $(PORT) --fqbn $(FQBN) --input-dir $(BUILD_DIR) $(SKETCH_DIR)

monitor:
ifdef ARDUINO_CLI
	$(ARDUINO_CLI) monitor -p $(PORT) -c baudrate=$(BAUD)
else
	@echo "Error: 'arduino-cli' not found to monitor $(PORT)."
	@exit 1
endif

clean:
	rm -rf $(BUILD_DIR)
