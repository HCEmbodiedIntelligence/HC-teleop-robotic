#pragma once

#if __has_include("humanoid_motion_server/permit_lease.hpp")
#include "humanoid_motion_server/permit_lease.hpp"
#else
// Compatibility with older standalone Motion SDKs without permit_lease.hpp.
// This adapter has no configurable timeout or peer takeover logic.
namespace hc::motion {
inline bool output_permit_fresh(double now, double received) {
  const double age = now - received;
  return age >= 0.0 && age <= 0.3;
}
}  // namespace hc::motion
#endif
