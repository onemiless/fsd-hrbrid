#pragma once

/* FSD1 payload excludes steering calibration, direct arming and all transient state. */
static inline void fsd_black_snapshot(const FsdFw *fw, uint8_t data[37]) {
  data[0] = fw->ctx.cfg.enabled;
  data[1] = fw->ctx.cfg.nag_mode;
  data[2] = fw->assist_flags;
  memcpy(data + 3, fw->offsets, sizeof(fw->offsets));
  memcpy(data + 32, &fw->lamp_style, sizeof(fw->lamp_style));
}

static inline void fsd_black_restore(FsdFw *fw, FsdSettingsStore *store) {
  fw->store = store;
  fw->settings_error = !fsd_settings_prepare(store);
  uint8_t data[37];
  if (!fsd_settings_load(store, data)) { return; }
  if (data[0] > 1U || data[1] > 2U || data[2] > 3U ||
      data[32] > 100U || data[33] > 100U || data[32] % 5U || data[33] % 5U) {
    fw->settings_error = true;
    return;
  }
  for (int i = 0; i < 29; ++i) {
    const int offset = (int8_t)data[i + 3];
    const int target = (i + 1) * 5 + offset;
    if (offset != INT8_MAX && (offset < -30 || offset > 30 || offset % 5 || target < 5 || target > 145)) {
      fw->settings_error = true;
      return;
    }
  }
  fw->ctx.cfg.enabled = data[0];
  fw->ctx.cfg.nag_mode = data[1];
  fsd_config_seal(&fw->ctx.cfg);
  fw->cfg_stage = fw->ctx.cfg;
  fw->assist_flags = data[2];
  memcpy(fw->offsets, data + 3, sizeof(fw->offsets));
  memcpy(&fw->lamp_style, data + 32, sizeof(fw->lamp_style));
}

static inline bool fsd_black_can_save(const FsdFw *fw, uint32_t now_us) {
  const FsdHostGateContext gate = fsd_hybrid_host_gate_ctx(&fw->ctx, now_us);
  return fw->can_ready && !fw->relay_engaged && !fw->hal.relay_driven() &&
         fw->ctx.state == HYBRID_STATE_BOOT_BYPASS && !fw->ctx.ignition_drive &&
         (fw->harness_status == FSD_FW_HARNESS_NC || fsd_host_maintenance_unlocked(&gate) ||
          (gate.lv_power_fresh && fw->ctx.ignition_off_confirmed));
}

static inline uint8_t fsd_black_settings_status(const FsdFw *fw) {
  if (fw->settings_error) { return 2U; }
  uint8_t active[37], stored[37];
  fsd_black_snapshot(fw, active);
  return !fsd_settings_load(fw->store, stored) || memcmp(active, stored, sizeof(active)) != 0;
}

static inline void fsd_black_save(FsdFw *fw, uint32_t now_us) {
  if (fsd_black_can_save(fw, now_us) && fsd_black_settings_status(fw) == 1U) {
    uint8_t data[37];
    fsd_black_snapshot(fw, data);
    fw->settings_error = !fsd_settings_save(fw->store, data);
  }
}
