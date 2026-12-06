MODEL = M6II
FW_VERSION = 111

TOP_DIR = ../..

AUTOEXEC_BASE = 0x800000
FIR_BASE = 0x800120

#CANON_FIR  = M6200111.FIR
FIRMWARE_ID = 0x00000811
MAIN_FIRMWARE_ADDR = 0xE0040000

# user_mem_start from cstart struct. Align to 0x10 up
RESTARTSTART = 0xb8d20 # 0xb0078 in ROM

# Cortex A9, binaries loaded as Thumb
CFLAGS_PLATFORM = -mthumb -mlong-calls
PLATFORM_ARCH = armv7-a

ML_BOOT_OBJ = boot-d678.o

# USB access for debugging: CHDK-style memory read/write from a PC
CONFIG_PTP = y
CONFIG_PTP_CHDK = y
ML_SRC_EXTRA_OBJS += $(BUILD_DIR)/function_overrides.o
ML_SRC_EXTRA_OBJS += $(BUILD_DIR)/crx_enc.o
ML_SRC_EXTRA_OBJS += $(BUILD_DIR)/full32_core.o
ML_SRC_EXTRA_OBJS += $(BUILD_DIR)/movrec_mem.o
ML_SRC_EXTRA_OBJS += $(BUILD_DIR)/preshoot.o
ML_SRC_EXTRA_OBJS += $(BUILD_DIR)/lv_mode.o
ML_SRC_EXTRA_OBJS += $(BUILD_DIR)/dev_yuv.o
ML_SRC_EXTRA_OBJS += $(BUILD_DIR)/physw.o
# Playback: lv_play.o plays CRX clips through movie LiveView's developer
# for mlv_play; play_dev.o does the same in Canon's PLAY mode; sap16.o is
# the SAP 16-bit conversion they use.
ML_SRC_EXTRA_OBJS += $(BUILD_DIR)/lv_play.o \
	$(BUILD_DIR)/sap16.o \
	$(BUILD_DIR)/play_dev.o

include ../Makefile
.DEFAULT_GOAL := $(BUILD_DIR)/cam_complete
