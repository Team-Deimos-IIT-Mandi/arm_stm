/* Host syntax + static_assert check for the MCU-free config table.
 * RobotConfig.h is constexpr-based (C++ / C23); this compiles it with g++:
 *   g++ -std=c++17 -fsyntax-only -I ../Stmside/Core/Inc test_config_compiles.cpp
 * A bad table (e.g. deg_min >= deg_max) fails the static_asserts at compile time. */
#include "RobotConfig.h"
int main(void) { return (int)joints[0].kind; }
