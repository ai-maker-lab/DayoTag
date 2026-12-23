# DayoTag firmware (micband-fw) build pipeline
# Common:
#   dev          Download SDK, toolchain and Python environment only (no compile)
#   build        Build V1 1.15.50 and V2 2.15.50 firmware (default)
#   rebuild      clean, then build
#   firmware-v1  Build V1 1.15.50 main.bin
#   firmware-v2  Build V2 2.15.50 main.bin
#   clean        Remove dist/ and build work trees; keep downloaded dependencies
#
# Requirements: GNU make; on Windows PowerShell 7 (pwsh) and tar/git, on
# Linux/macOS bash, tar, curl (or wget), and git (or patch).
# Dependencies are downloaded on demand to $(FW_DEPS); override with
#   make build FW_DEPS=/path
# Artifacts:
#   dist/V1-1.15.50-NON-OTA/main.bin
#   dist/V2-2.15.50-NON-OTA/main.bin

.DEFAULT_GOAL := build
.PHONY: dev build rebuild firmware-v1 firmware-v2 clean

# ---- platform detection ----
ifeq ($(OS),Windows_NT)
  UNAME_S :=
else
  UNAME_S := $(shell uname -s 2>/dev/null)
endif

ifeq ($(OS),Windows_NT)
  PLATFORM := windows
  PS ?= pwsh
  FW_DEPS ?= $(if $(LOCALAPPDATA),$(LOCALAPPDATA),$(USERPROFILE))/micband-firmware-15.50
  BUILD := $(PS) -NoProfile -ExecutionPolicy Bypass -File scripts/build_firmware.ps1
else ifeq ($(UNAME_S),Darwin)
  PLATFORM := macos
  FW_DEPS ?= $(if $(XDG_CACHE_HOME),$(XDG_CACHE_HOME),$(HOME)/.cache)/micband-firmware-15.50
  BUILD := bash scripts/build_firmware.sh
else ifeq ($(UNAME_S),Linux)
  PLATFORM := linux
  FW_DEPS ?= $(if $(XDG_CACHE_HOME),$(XDG_CACHE_HOME),$(HOME)/.cache)/micband-firmware-15.50
  BUILD := bash scripts/build_firmware.sh
else
  PLATFORM := $(if $(UNAME_S),$(UNAME_S),unix)
  FW_DEPS ?= $(if $(XDG_CACHE_HOME),$(XDG_CACHE_HOME),$(HOME)/.cache)/micband-firmware-15.50
  BUILD := bash scripts/build_firmware.sh
endif

JOBS ?= 1

# ---- lifecycle ----
# Every target goes through the platform script; no shell-specific tools in
# make recipes, so the same Makefile works from cmd.exe, PowerShell, bash and
# zsh. See scripts/build_firmware.{sh,ps1}.
dev:
	@echo detected: platform=$(PLATFORM) deps="$(FW_DEPS)" jobs=$(JOBS)
	@$(BUILD) deps --deps "$(FW_DEPS)" --jobs "$(JOBS)"

build:
	@$(BUILD) build --deps "$(FW_DEPS)" --jobs "$(JOBS)"

rebuild: clean
	@$(MAKE) build

firmware-v1:
	@$(BUILD) v1 --deps "$(FW_DEPS)" --jobs "$(JOBS)"

firmware-v2:
	@$(BUILD) v2 --deps "$(FW_DEPS)" --jobs "$(JOBS)"

# Keep downloaded SDK/toolchain cache; remove only generated artifacts/work trees.
clean:
	@$(BUILD) clean --deps "$(FW_DEPS)" --jobs "$(JOBS)"
