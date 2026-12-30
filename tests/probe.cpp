// SPDX-License-Identifier: Apache-2.0
#include "AutoSynergeticGimbal.hpp"

// Compile and never run. No reference gimbal headers or mocks on the include path.
void Probe(CMD& cmd, Motor& pitch, Motor& small, Motor& big)
{
  AutoSynergeticGimbal gimbal(cmd, pitch, small, big);
  gimbal.ResetAutoSession(1);
  gimbal.SubmitAuto({}, {});
}
