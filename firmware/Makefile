# fsd-hybrid M2a bare-metal firmware: Comma 3 (Dos, STM32F413) + Comma 3X (Tres, STM32H725)
PREFIX  ?= arm-none-eabi-
CC      := $(PREFIX)gcc
OBJCOPY := $(PREFIX)objcopy
SIZE    := $(PREFIX)size
NM      := $(PREFIX)nm

ROOT    := $(abspath $(CURDIR)/..)
BUILD   := build
# M2a images are strictly pass-through: 0xA5 rejects any config with enabled != 0
FSD_ALLOW_M3_COOP ?= 0
# Bootstub signing key (RSA-1024 PEM). Default: Comma's public debug key, accepted only by
# ALLOW_DEBUG bootstubs (dev bringup). Release builds: make CERT=/path/to/release/key
CERT    ?= tools/certs/debug
SRCS    := app/main.c
DEPS    := $(shell find app bsp ../core -name '*.h') $(SRCS) Makefile

# Panda build flags (unity build: main.c includes every driver), plus the repo root for core/
COMMON  := -std=gnu11 -Os -g -mthumb -mlittle-endian -nostdlib -fno-builtin \
           -fsingle-precision-constant -Wall -Wextra -Wstrict-prototypes -Werror -fmax-errors=1 \
           -I$(ROOT) -DFSD_ALLOW_M3_COOP=$(FSD_ALLOW_M3_COOP)
LIBS    := -lm -lgcc

DOS_FLAGS  := -mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DSTM32F4 -DSTM32F413xx \
              -Ibsp/stm32f4/inc -Tbsp/stm32f4/stm32f4_flash.ld \
              -Wl,--section-start,.isr_vector=0x08004000
TRES_FLAGS := -mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -DSTM32H7 -DSTM32H725xx \
              -Ibsp/stm32h7/inc -Tbsp/stm32h7/stm32h7x5_flash.ld \
              -Wl,--section-start,.isr_vector=0x08020000

DOS_ELF  := $(BUILD)/fsd_hybrid_dos_f4.elf
TRES_ELF := $(BUILD)/fsd_hybrid_tres_h7.elf

.PHONY: all clean
all: $(DOS_ELF:.elf=.bin) $(TRES_ELF:.elf=.bin) $(DOS_ELF:.elf=.bin.signed) $(TRES_ELF:.elf=.bin.signed)

# Fail on any undefined symbol or out-of-line __atomic_* libcall (atomics must lower inline)
define link_and_check
	@mkdir -p $(BUILD)
	$(CC) $(COMMON) $(2) $(3) $(SRCS) -o $(1) $(LIBS)
	@undef="$$($(NM) -u $(1))"; if [ -n "$$undef" ]; then echo "undefined symbols in $(1):"; echo "$$undef"; exit 1; fi
	@if $(NM) $(1) | grep -q '__atomic_'; then echo "external __atomic_* call in $(1)"; exit 1; fi
endef

$(DOS_ELF): $(DEPS) bsp/stm32f4/startup_stm32f413xx.s bsp/stm32f4/stm32f4_flash.ld
	$(call link_and_check,$@,$(DOS_FLAGS),bsp/stm32f4/startup_stm32f413xx.s)

$(TRES_ELF): $(DEPS) bsp/stm32h7/startup_stm32h7x5xx.s bsp/stm32h7/stm32h7x5_flash.ld
	$(call link_and_check,$@,$(TRES_FLAGS),bsp/stm32h7/startup_stm32h7x5xx.s)

$(BUILD)/%.bin: $(BUILD)/%.elf
	$(OBJCOPY) -O binary $< $@
	$(SIZE) $<

# Panda bootstub layout (SETLEN): word 0 = total signed length (replaces the initial SP),
# word 1 = Reset_Handler, "VERS" + u32(2) trailer, then a 128-byte RSA-1024 SHA-1 signature
$(BUILD)/%.bin.signed: $(BUILD)/%.bin tools/sign.py $(CERT)
	SETLEN=1 python3 tools/sign.py $< $@ $(CERT)

clean:
	rm -rf $(BUILD)
