/**
 * @file sha256.hpp
 * What:  SHA-256 hash for calibration fingerprints: a small self-contained implementation, so the
 *        fingerprint needs no crypto library.
 * Core:  sha256Hex
 * Shell: none
 */

#pragma once

#include <string>

namespace ids_core {

/**
 * Purpose:    SHA-256 of a string (FIPS 180-4), used only to fingerprint the robot model and IDS
 *             settings, not for security.
 * Input:      data string.
 * Output:     std::string, 64 lowercase hex characters.
 * Complexity: O(size).
 * Hazards:    None.
 */
std::string sha256Hex(const std::string& data);

}  // namespace ids_core
