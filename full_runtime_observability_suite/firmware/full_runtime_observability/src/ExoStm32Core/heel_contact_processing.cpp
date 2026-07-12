#include "heel_contact_processing.h"

#include "cable_force.h"

namespace exo {

HeelContactOutput updateHeelContact(int heel_force_raw_adc, const RuntimeParameters& parameters) {
  HeelContactOutput output;
  if (estimateFsrForceN(heel_force_raw_adc, parameters, output.heel_force_N)) {
    output.heel_contact = output.heel_force_N >= parameters.assist_heel_contact_threshold_N;
  }
  return output;
}

}  // namespace exo
