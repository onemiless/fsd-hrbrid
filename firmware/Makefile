# fsd-hybrid M3 hybrid bare-metal firmware: Black Panda / Comma 3 (Dos, STM32F413) + Comma 3X (Tres, STM32H725)
PREFIX  ?= arm-none-eabi-
CC      := $(PREFIX)gcc
OBJCOPY := $(PREFIX)objcopy
SIZE    := $(PREFIX)size
NM      := $(PREFIX)nm

ROOT    := $(abspath $(CURDIR)/..)
BUILD   := build
# Default: M3 hybrid image that boots with coop steering on; the host toggles it via parked-only 0xA4/0xA5.
# M2a pass-through image: make FSD_ALLOW_M3_COOP=0 FSD_DEFAULT_COOP_ENABLED=0 (0xA5 rejects enabled != 0)
FSD_ALLOW_M3_COOP ?= 1
FSD_DEFAULT_COOP_ENABLED ?= 1
FSD_PASSIVE_LISTEN_ONLY ?= 0
# Bootstub signing key (RSA-1024 PEM). Default: Comma's public debug key, accepted only by
# ALLOW_DEBUG bootstubs (dev bringup). Release builds: make CERT=/path/to/release/key
CERT    ?= tools/certs/debug
SRCS    := app/main.c
DEPS    := $(shell find app bsp ../core -name '*.h') $(SRCS) Makefile

# Panda build flags (unity build: main.c includes every driver), plus the repo root for core/
COMMON  := -std=gnu11 -Os -g -mthumb -mlittle-endian -nostdlib -fno-builtin \
           -fsingle-precision-constant -Wall -Wextra -Wstrict-prototypes -Werror -fmax-errors=1 \
           -I$(ROOT) -DFSD_ALLOW_M3_COOP=$(FSD_ALLOW_M3_COOP) \
           -DFSD_PASSIVE_LISTEN_ONLY=$(FSD_PASSIVE_LISTEN_ONLY) \
           -DFSD_DEFAULT_COOP_ENABLED=$(FSD_DEFAULT_COOP_ENABLED)
LIBS    := -lm -lgcc

DOS_FLAGS  := -mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DSTM32F4 -DSTM32F413xx \
              -Ibsp/stm32f4/inc -Tbsp/stm32f4/stm32f4_flash.ld \
              -Wl,--section-start,.isr_vector=0x08004000
TRES_FLAGS := -mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -DSTM32H7 -DSTM32H725xx \
              -Ibsp/stm32h7/inc -Tbsp/stm32h7/stm32h7x5_flash.ld \
              -Wl,--section-start,.isr_vector=0x08020000

BLACK_ELF := $(BUILD)/fsd_hybrid_black_f4.elf
DOS_ELF  := $(BUILD)/fsd_hybrid_dos_f4.elf
TRES_ELF := $(BUILD)/fsd_hybrid_tres_h7.elf

# Track compile-time policy and signing key identity/hash as explicit
# prerequisites so incremental builds (and `make -n`) never retain stale M3/old-key images.
CONFIG_STAMP := $(BUILD)/.config.stamp
CERT_STAMP   := $(BUILD)/.cert.stamp
CERT_ABS     := $(abspath $(CERT))
ifeq ($(filter clean,$(MAKECMDGOALS)),)
_STAMPS := $(shell mkdir -p $(BUILD); \
  printf '%s\n' 'FSD_ALLOW_M3_COOP=$(FSD_ALLOW_M3_COOP)' 'FSD_PASSIVE_LISTEN_ONLY=$(FSD_PASSIVE_LISTEN_ONLY)' 'FSD_DEFAULT_COOP_ENABLED=$(FSD_DEFAULT_COOP_ENABLED)' > $(CONFIG_STAMP).tmp; \
  cmp -s $(CONFIG_STAMP).tmp $(CONFIG_STAMP) 2>/dev/null && rm -f $(CONFIG_STAMP).tmp || mv $(CONFIG_STAMP).tmp $(CONFIG_STAMP); \
  if [ -f '$(CERT_ABS)' ]; then \
    { printf 'CERT=%s\n' '$(CERT_ABS)'; sha256sum '$(CERT_ABS)'; } > $(CERT_STAMP).tmp; \
    cmp -s $(CERT_STAMP).tmp $(CERT_STAMP) 2>/dev/null && rm -f $(CERT_STAMP).tmp || mv $(CERT_STAMP).tmp $(CERT_STAMP); \
  fi)
endif

.PHONY: all black clean
all: black $(DOS_ELF:.elf=.bin) $(TRES_ELF:.elf=.bin) $(DOS_ELF:.elf=.bin.signed) $(TRES_ELF:.elf=.bin.signed)

black: $(BLACK_ELF:.elf=.bin) $(BLACK_ELF:.elf=.bin.signed)
	@test "$$(wc -c < $(BLACK_ELF:.elf=.bin.signed))" -lt 114688 || { echo "Black image would erase settings sector 5"; exit 1; }
	python3 tools/verify_signed.py --pubkey $(CERT).pub --base 0x08004000 --raw $< $(BLACK_ELF:.elf=.bin.signed)

$(CONFIG_STAMP):
	@mkdir -p $(BUILD)
	@printf '%s\n' 'FSD_ALLOW_M3_COOP=$(FSD_ALLOW_M3_COOP)' 'FSD_PASSIVE_LISTEN_ONLY=$(FSD_PASSIVE_LISTEN_ONLY)' 'FSD_DEFAULT_COOP_ENABLED=$(FSD_DEFAULT_COOP_ENABLED)' > $@

$(CERT_STAMP): $(CERT)
	@mkdir -p $(BUILD)
	@{ printf 'CERT=%s\n' '$(CERT_ABS)'; sha256sum '$(CERT_ABS)'; } > $@

# Fail on any undefined symbol or out-of-line __atomic_* libcall (atomics must lower inline)
define link_and_check
	@mkdir -p $(BUILD)
	$(CC) $(COMMON) $(2) $(3) $(SRCS) -o $(1) $(LIBS)
	@undef="$$($(NM) -u $(1))"; if [ -n "$$undef" ]; then echo "undefined symbols in $(1):"; echo "$$undef"; exit 1; fi
	@if $(NM) $(1) | grep -q '__atomic_'; then echo "external __atomic_* call in $(1)"; exit 1; fi
endef

$(BLACK_ELF): $(DEPS) $(CONFIG_STAMP) bsp/stm32f4/startup_stm32f413xx.s bsp/stm32f4/stm32f4_flash.ld
	$(call link_and_check,$@,$(DOS_FLAGS) -DFSD_BLACK_PANDA=1,bsp/stm32f4/startup_stm32f413xx.s)

$(DOS_ELF): $(DEPS) $(CONFIG_STAMP) bsp/stm32f4/startup_stm32f413xx.s bsp/stm32f4/stm32f4_flash.ld
	$(call link_and_check,$@,$(DOS_FLAGS),bsp/stm32f4/startup_stm32f413xx.s)

$(TRES_ELF): $(DEPS) $(CONFIG_STAMP) bsp/stm32h7/startup_stm32h7x5xx.s bsp/stm32h7/stm32h7x5_flash.ld
	$(call link_and_check,$@,$(TRES_FLAGS),bsp/stm32h7/startup_stm32h7x5xx.s)

$(BUILD)/%.bin: $(BUILD)/%.elf
	$(OBJCOPY) -O binary $< $@
	$(SIZE) $<

# Panda bootstub layout (SETLEN): word 0 = total signed length (replaces the initial SP),
# word 1 = Reset_Handler, "VERS" + u32(2) trailer, then a 128-byte RSA-1024 SHA-1 signature
$(BUILD)/%.bin.signed: $(BUILD)/%.bin tools/sign.py $(CERT) $(CERT_STAMP)
	SETLEN=1 python3 tools/sign.py $< $@ $(CERT)

clean:
	rm -rf $(BUILD)
