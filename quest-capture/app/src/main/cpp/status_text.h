// Draws the short status messages shown in the headset.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace rmscan {

constexpr int kStatusWidth = 512;
constexpr int kStatusHeight = 103;

// Three lines of up to 28 characters (A-Z, 0-9 and . , : ! / - %), white on
// translucent black. Premultiplied RGBA, bottom row first as OpenGL expects.
std::vector<uint8_t> drawStatus(const std::string& line1, const std::string& line2, const std::string& line3);

}  // namespace rmscan
