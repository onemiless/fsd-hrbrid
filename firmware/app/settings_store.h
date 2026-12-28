#pragma once

#include <string.h>

#include "core/config.h"

#define FSD_SETTINGS_MAGIC 0x31445346U  /* FSD1 */
#define FSD_SETTINGS_COMMIT 0x54494D43U
#define FSD_SETTINGS_WORDS 16U
#define FSD_SETTINGS_SLOTS (128U * 1024U / (FSD_SETTINGS_WORDS * sizeof(uint32_t)))

typedef struct {
  const uint32_t *sector[2];
  bool (*write)(const uint32_t *address, uint32_t value);
  bool (*erase)(uint8_t sector);
  const uint32_t *latest[2];
  uint16_t next[2];
  bool ready;
} FsdSettingsStore;

static inline bool fsd_settings_blank(const uint32_t *words, size_t count) {
  for (size_t i = 0; i < count; ++i) {
    if (words[i] != UINT32_MAX) { return false; }
  }
  return true;
}

static inline unsigned fsd_settings_newest(const FsdSettingsStore *s) {
  return s->latest[1] && (!s->latest[0] || (int32_t)(s->latest[1][1] - s->latest[0][1]) > 0) ? 1U : 0U;
}

static inline bool fsd_settings_load(const FsdSettingsStore *s, uint8_t data[37]) {
  const uint32_t *record = s->latest[fsd_settings_newest(s)];
  if (!record) { return false; }
  memcpy(data, record + 2, 37U);
  return true;
}

/* Word 15 is programmed last. Never reuse a torn slot, even on a retry before reset. */
static inline bool fsd_settings_append(FsdSettingsStore *s, unsigned side, const uint32_t *record) {
  if (s->next[side] == FSD_SETTINGS_SLOTS) { return false; }
  const uint32_t *dst = s->sector[side] + FSD_SETTINGS_WORDS * s->next[side]++;
  for (unsigned i = 0; i < FSD_SETTINGS_WORDS; ++i) {
    if (record[i] != UINT32_MAX && !s->write(dst + i, record[i])) { return false; }
    if (dst[i] != record[i]) { return false; }
  }
  s->latest[side] = dst;
  return true;
}

/* Before watchdog startup only. Validate ownership of both sectors before any erase. */
static inline bool fsd_settings_prepare(FsdSettingsStore *s) {
  s->ready = false;
  bool owned = true;
  for (unsigned side = 0; side < 2U; ++side) {
    s->latest[side] = NULL;
    s->next[side] = 0U;
    for (unsigned i = FSD_SETTINGS_SLOTS; i > 0U; --i) {
      const uint32_t *r = s->sector[side] + (i - 1U) * FSD_SETTINGS_WORDS;
      if (fsd_settings_blank(r, FSD_SETTINGS_WORDS)) { continue; }
      if (!s->next[side]) { s->next[side] = (uint16_t)i; }
      if (r[0] != FSD_SETTINGS_MAGIC || r[12] != UINT32_MAX || r[13] != UINT32_MAX) {
        owned = false;
      } else if (!s->latest[side] && r[15] == FSD_SETTINGS_COMMIT &&
                 r[14] == fsd_crc32((const uint8_t *)r, 14U * sizeof(uint32_t))) {
        s->latest[side] = r;
      }
    }
  }
  if (!owned) { return false; }

  /* Compact or repair the older copy first, preserving the last committed record. */
  const unsigned newest = fsd_settings_newest(s);
  for (unsigned i = 0; i < 2U; ++i) {
    const unsigned side = newest ^ 1U ^ i;
    if (s->next[side] >= FSD_SETTINGS_SLOTS - 32U) {
      if (!s->erase((uint8_t)(side + 5U)) ||
          !fsd_settings_blank(s->sector[side], FSD_SETTINGS_SLOTS * FSD_SETTINGS_WORDS)) { return false; }
      s->next[side] = 0U;
      s->latest[side] = NULL;
    }
    const uint32_t *other = s->latest[side ^ 1U];
    if (other && (!s->latest[side] || s->latest[side][1] != other[1]) &&
        !fsd_settings_append(s, side, other)) { return false; }
  }
  s->ready = true;
  return true;
}

static inline bool fsd_settings_save(FsdSettingsStore *s, const uint8_t data[37]) {
  if (!s->ready) { return false; }
  const unsigned newest = fsd_settings_newest(s);
  const uint32_t *last = s->latest[newest];
  if (last && memcmp(last + 2, data, 37U) == 0) {
    const uint32_t *other = s->latest[newest ^ 1U];
    return (other && other[1] == last[1]) || fsd_settings_append(s, newest ^ 1U, last);
  }
  uint32_t record[FSD_SETTINGS_WORDS];
  memset(record, 0xFF, sizeof(record));
  record[0] = FSD_SETTINGS_MAGIC;
  record[1] = last ? last[1] + 1U : 1U;
  memcpy(record + 2, data, 37U);
  record[14] = fsd_crc32((const uint8_t *)record, 14U * sizeof(uint32_t));
  record[15] = FSD_SETTINGS_COMMIT;
  return fsd_settings_append(s, newest ^ 1U, record) && fsd_settings_append(s, newest, record);
}
