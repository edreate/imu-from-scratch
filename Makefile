# imu-from-scratch — build / flash / monitor helpers
#
#   make setup     one-time toolchain install (local .venv + PlatformIO)
#   make build     compile firmware
#   make upload    flash the board
#   make dev       upload + monitor  (the everyday loop)
#   make monitor   serial monitor
#   make plot      live plot of the sensor stream (+ roll/pitch)
#   make clean     drop build artifacts
#
# Override the serial port per-invocation:  make dev PORT=/dev/cu.usbmodem2101

SHELL       := /bin/bash
VENV        := .venv
PIO         := $(VENV)/bin/pio
PY          := $(VENV)/bin/python
PORT        ?= /dev/cu.usbmodem1101
BAUD        ?= 115200
ENVIRONMENT ?= esp32c3-supermini

PIOFLAGS := -e $(ENVIRONMENT)
ifneq ($(strip $(PORT)),)
PORTFLAG := --upload-port $(PORT)
MONFLAG  := --port $(PORT)
endif

.DEFAULT_GOAL := help

## ---------------------------------------------------------------- setup ----

.PHONY: setup
setup: $(PIO) ## Create .venv and install PlatformIO + serial tooling
	@$(PIO) --version
	@echo "==> toolchain ready. Next: make deps"

$(PIO):
	@echo "==> creating $(VENV)"
	@python3 -m venv $(VENV)
	@$(VENV)/bin/pip install --quiet --upgrade pip
	@$(VENV)/bin/pip install --quiet -r requirements.txt

.PHONY: deps
deps: $(PIO) ## Download the ESP32 platform, toolchain and libraries
	@$(PIO) pkg install $(PIOFLAGS)

## ---------------------------------------------------------------- build ----

.PHONY: build
build: $(PIO) ## Compile the firmware
	@$(PIO) run $(PIOFLAGS)

.PHONY: upload
upload: $(PIO) ## Compile and flash the board
	@$(PIO) run $(PIOFLAGS) --target upload $(PORTFLAG)

.PHONY: dev
dev: upload monitor ## Flash, then open the serial monitor

.PHONY: size
size: $(PIO) ## Report flash / RAM usage
	@$(PIO) run $(PIOFLAGS) --target size

.PHONY: check
check: $(PIO) ## Run static analysis (cppcheck)
	@$(PIO) check $(PIOFLAGS)

## --------------------------------------------------------------- serial ----

.PHONY: monitor
monitor: $(PIO) ## Serial monitor (Ctrl-C to quit)
	@$(PIO) device monitor $(MONFLAG) --baud $(BAUD)

.PHONY: log
log: $(PIO) ## Timestamped monitor that also tees to logs/serial-*.log
	@$(PY) tools/serial_monitor.py --port $(PORT) --baud $(BAUD) --log

.PHONY: plot
plot: $(PIO) ## Live plot of the sensor stream; pass flags via ARGS="--port ..."
	@$(PY) tools/serial_plotter.py $(ARGS)

.PHONY: ports
ports: $(PIO) ## List the serial ports currently attached
	@$(PIO) device list

## ---------------------------------------------------------------- flash ----

.PHONY: erase
erase: $(PIO) ## Erase the whole flash (factory reset)
	@$(PIO) run $(PIOFLAGS) --target erase $(PORTFLAG)

.PHONY: reset
reset: $(PIO) ## Pulse the board back into the running firmware
	@$(PY) -c "import serial,sys; s=serial.Serial('$(PORT)'); s.setDTR(False); s.setRTS(True); s.setRTS(False); s.close()"

## ---------------------------------------------------------------- clean ----

.PHONY: clean
clean: ## Remove build artifacts (.pio/build)
	@rm -rf .pio/build
	@echo "==> build artifacts removed"

.PHONY: distclean
distclean: ## Remove everything generated: .pio, .venv, logs
	@rm -rf .pio $(VENV) logs
	@echo "==> project reset to a fresh clone"

## ----------------------------------------------------------------- help ----

.PHONY: help
help: ## Show this help
	@echo "imu-from-scratch — ESP32-C3 SuperMini + BMI160"
	@echo
	@grep -E '^[a-zA-Z_-]+:.*?## .*$$' $(MAKEFILE_LIST) \
		| awk 'BEGIN {FS = ":.*?## "}; {printf "  \033[36m%-10s\033[0m %s\n", $$1, $$2}'
	@echo
	@echo "  PORT=$(PORT)  BAUD=$(BAUD)  ENV=$(ENVIRONMENT)"
