#include "cable_force.h"

#include <math.h>

namespace exo {
namespace {

constexpr float KG_TO_N = 9.80665f;

struct FsrLookupPoint {
  float resistance_ohm = 0.0f;
  float force_kg = 0.0f;
};

bool buildSortedLookup(const RuntimeParameters& parameters, FsrLookupPoint* points, size_t& count) {
  const FsrLookupParameters& lookup = parameters.fsr_lookup;
  if (lookup.table_count < 2 || lookup.table_count > FSR_LOOKUP_TABLE_SIZE ||
      lookup.fixed_resistor_ohm <= 0.0f || lookup.adc_max <= 0) {
    return false;
  }

  count = lookup.table_count;
  for (size_t i = 0; i < count; ++i) {
    const float resistance_ohm = lookup.resistance_table_kohm[i] * 1000.0f;
    const float force_kg = lookup.force_table_kg[i];
    if (!isfinite(resistance_ohm) || !isfinite(force_kg) || resistance_ohm <= 0.0f || force_kg <= 0.0f) {
      return false;
    }
    points[i].resistance_ohm = resistance_ohm;
    points[i].force_kg = force_kg;
  }

  for (size_t i = 1; i < count; ++i) {
    const FsrLookupPoint point = points[i];
    size_t j = i;
    while (j > 0 && points[j - 1].resistance_ohm > point.resistance_ohm) {
      points[j] = points[j - 1];
      --j;
    }
    points[j] = point;
  }

  for (size_t i = 1; i < count; ++i) {
    if (fabsf(points[i].resistance_ohm - points[i - 1].resistance_ohm) < 1.0e-6f) {
      return false;
    }
  }
  return true;
}

float lookupForceKg(float resistance_ohm, const FsrLookupPoint* points, size_t count) {
  if (resistance_ohm <= points[0].resistance_ohm) {
    return points[0].force_kg;
  }
  if (resistance_ohm >= points[count - 1].resistance_ohm) {
    return 0.0f;
  }

  for (size_t i = 0; i + 1 < count; ++i) {
    const FsrLookupPoint& lo = points[i];
    const FsrLookupPoint& hi = points[i + 1];
    if (resistance_ohm >= lo.resistance_ohm && resistance_ohm <= hi.resistance_ohm) {
      const float log_r = logf(resistance_ohm);
      const float log_r0 = logf(lo.resistance_ohm);
      const float log_r1 = logf(hi.resistance_ohm);
      const float t = (log_r - log_r0) / (log_r1 - log_r0);
      const float log_force = logf(lo.force_kg) + t * (logf(hi.force_kg) - logf(lo.force_kg));
      return expf(log_force);
    }
  }
  return 0.0f;
}

}  // namespace

bool estimateFsrForceN(int raw_adc, const RuntimeParameters& parameters, float& force_N) {
  force_N = 0.0f;

  FsrLookupPoint points[FSR_LOOKUP_TABLE_SIZE];
  size_t point_count = 0;
  if (!buildSortedLookup(parameters, points, point_count)) {
    return false;
  }

  const int adc_max = parameters.fsr_lookup.adc_max;
  if (raw_adc < 0 || raw_adc > adc_max) {
    return false;
  }
  if (raw_adc <= 0) {
    return true;
  }
  if (raw_adc >= adc_max) {
    force_N = points[0].force_kg * KG_TO_N;
    return true;
  }

  const float raw = static_cast<float>(raw_adc);
  const float resistance_ohm = parameters.fsr_lookup.fixed_resistor_ohm *
                               (static_cast<float>(adc_max) / raw - 1.0f);
  if (!isfinite(resistance_ohm) || resistance_ohm < 0.0f) {
    return false;
  }

  force_N = lookupForceKg(resistance_ohm, points, point_count) * KG_TO_N;
  return isfinite(force_N);
}

CableForceOutput updateCableForce(int cable_force_raw_adc, const RuntimeParameters& parameters) {
  CableForceOutput output;

  output.force_valid = estimateFsrForceN(cable_force_raw_adc, parameters, output.cable_force_N);
  if (!output.force_valid) {
    return output;
  }
  output.cable_force_N += parameters.cable_force_offset_N;

  if (output.cable_force_N < parameters.cable_slack_threshold_N) {
    output.cable_tension_limit_error_N = output.cable_force_N - parameters.cable_slack_threshold_N;
  } else if (output.cable_force_N > parameters.cable_overtension_limit_N) {
    output.cable_tension_limit_error_N = output.cable_force_N - parameters.cable_overtension_limit_N;
  } else {
    output.cable_tension_limit_error_N = 0.0f;
  }

  return output;
}

}  // namespace exo
