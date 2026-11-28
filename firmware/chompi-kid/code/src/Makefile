# Project Name
TARGET = CHOMPI

DEBUG=0
# OPT=-O0
OPT=-O3

APP_TYPE=BOOT_SRAM
# make program-boot installs CHOMPI's own bootloader, not libDaisy's generic one
BOOT_BIN = ../../../chompi-wave/bin/CHOMPI_Bootloader_V6_2_0.bin
LDSCRIPT = chompi_sram.lds

LDSCRIPT=chompi_sram.lds

# Sources — the KID firmware is one page + one engine, both header-only
# except the entry point and the encoder driver. No coreJSON (no presets),
# no FileStreamingManager (no SD streaming; slots load once at boot).
CPP_SOURCES = chompi_main.cpp \
	encoder.cpp

USE_FATFS = 1

# Libs — shared with WAVE (no duplicate vendored copy in chompi-kid).
# WAVE's libs carry the same upstream libDaisy SD fix (volatile/SdErrorFlag),
# since this branch is based on chompi-linux-and-sd-fixes.
LIBDAISY_DIR = ../../../chompi-wave/code/libs/libDaisy
DAISYSP_DIR = ../../../chompi-wave/code/libs/DaisySP

# Core location, and generic Makefile
SYSTEM_FILES_DIR = $(LIBDAISY_DIR)/core
include $(SYSTEM_FILES_DIR)/Makefile
