#pragma once

/* Tesla Model Y (HW4) kinematic bicycle model (standard Tesla lateral safety geometry) */
#define FSD_VM_WHEELBASE_M 2.890f
#define FSD_VM_STEER_RATIO 12.0f
#define FSD_VM_SLIP_FACTOR (-0.000580374383851451f)
#define FSD_VM_RAD_TO_DEG 57.29577951308232f

static inline float fsd_vm_curvature_factor(float speed_mps) {
  const float denom = 1.0f - (FSD_VM_SLIP_FACTOR * (speed_mps * speed_mps));
  return 1.0f / denom / FSD_VM_WHEELBASE_M;
}

static inline float fsd_vm_angle_from_curvature_deg(float curvature, float speed_mps) {
  const float cf = fsd_vm_curvature_factor(speed_mps);
  return (curvature * FSD_VM_STEER_RATIO / cf) * FSD_VM_RAD_TO_DEG;
}

static inline float fsd_vm_angle_from_lat_accel_deg(float lat_accel_mps2, float speed_mps) {
  const float v = (speed_mps > 1.0f) ? speed_mps : 1.0f;
  const float curvature = lat_accel_mps2 / (v * v);
  return fsd_vm_angle_from_curvature_deg(curvature, v);
}
