#pragma once

#include "fc/types.hpp"

namespace fc {

// Spherical local-NED conversion about a fixed origin. Accurate enough for
// a few kilometres. The same pair is used by the firmware and the simulation
// so the round trip is consistent.
Ned llaToNed(const Lla& point, const Lla& origin);
Lla nedToLla(const Ned& point, const Lla& origin);

}  // namespace fc
