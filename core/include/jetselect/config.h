// Compile-time configuration.
#pragma once

#include <cstddef>

// Thruster capacity per ship. Fixed at compile time so that nothing allocates.
// Every translation unit in a program must agree on this value.
#ifndef JETSELECT_MAX_THRUSTERS
#define JETSELECT_MAX_THRUSTERS 128
#endif

// Symbol visibility. Empty by default; a host build system may define it.
#ifndef JETSELECT_API
#define JETSELECT_API
#endif

namespace jetselect {

inline constexpr std::size_t max_thrusters = JETSELECT_MAX_THRUSTERS;
static_assert(max_thrusters > 0);

}  // namespace jetselect
