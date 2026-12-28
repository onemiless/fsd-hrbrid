#pragma once

#include "firmware/bsp/stm32f4/llflash.h"

#define FSD_FLASH_ERRORS (FLASH_SR_SOP | FLASH_SR_WRPERR | FLASH_SR_PGAERR | FLASH_SR_PGPERR | FLASH_SR_PGSERR | FLASH_SR_RDERR)

static bool settings_flash_begin(void) {
  if (flash_is_locked()) { flash_unlock(); }
  if (flash_is_locked()) { return false; }
  FLASH->SR = FSD_FLASH_ERRORS | FLASH_SR_EOP;
  return true;
}

static bool settings_flash_finish(void) {
  FLASH->CR = FLASH_CR_LOCK;
  // Invalidate the blank lines cached while scanning the two sectors.
  const uint32_t acr = FLASH->ACR;
  FLASH->ACR = acr & ~FLASH_ACR_DCEN;
  FLASH->ACR = (acr & ~FLASH_ACR_DCEN) | FLASH_ACR_DCRST;
  FLASH->ACR = acr & ~FLASH_ACR_DCEN;
  FLASH->ACR = acr;
  __DSB();
  return (FLASH->SR & FSD_FLASH_ERRORS) == 0U;
}

static bool settings_flash_write(const uint32_t *address, uint32_t value) {
  if ((uintptr_t)address < 0x08020000U || (uintptr_t)address >= 0x08060000U ||
      *address != UINT32_MAX || !settings_flash_begin()) { return false; }
  flash_write_word((void *)address, value);
  return settings_flash_finish();
}

static bool settings_flash_erase(uint8_t sector) {
  if ((sector != 5U && sector != 6U) || !settings_flash_begin()) { return false; }
  const bool ok = flash_erase_sector(sector, true);
  return settings_flash_finish() && ok;
}

static FsdSettingsStore black_store = {
  .sector = {(const uint32_t *)0x08020000U, (const uint32_t *)0x08040000U},
  .write = settings_flash_write,
  .erase = settings_flash_erase,
};
