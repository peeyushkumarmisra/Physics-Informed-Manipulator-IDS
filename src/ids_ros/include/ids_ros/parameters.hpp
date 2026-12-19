/**
 * @file parameters.hpp
 * What:  ROS parameters to and from the IDS configuration. Every IdsConfig field is one ROS
 *        parameter with the same dotted name (for example detector.debounce). Unknown names and
 *        invalid values are rejected when the node starts, so a typo cannot silently change
 *        detection.
 * Core:  defaultParameters, configFromParameters, validateConfig
 * Shell: none
 */

#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <variant>
#include <vector>

#include "ids_core/config.hpp"

namespace ids_ros {

using ParameterValue = std::variant<bool, std::int64_t, double, std::string, std::vector<double>>;
using ParameterMap = std::map<std::string, ParameterValue>;

/**
 * Purpose:    The parameters the node declares, with defaults taken from IdsConfig itself (one
 *             source of truth).
 * Input:      defaults IdsConfig.
 * Output:     ParameterMap.
 * Complexity: O(parameters).
 * Hazards:    None.
 */
ParameterMap defaultParameters(const ids_core::IdsConfig& defaults = ids_core::IdsConfig{});

/**
 * Purpose:    Builds a configuration from defaults and named overrides, then validates it.
 * Input:      values ParameterMap.
 * Output:     IdsConfig.
 * Complexity: O(parameters).
 * Hazards:    Throws std::invalid_argument on an unknown name, a wrong type or an invalid setting.
 */
ids_core::IdsConfig configFromParameters(const ParameterMap& values);

/**
 * Purpose:    Rejects settings that would make the model or the statistics meaningless.
 * Input:      config IdsConfig.
 * Output:     None.
 * Complexity: O(1).
 * Hazards:    Throws std::invalid_argument naming the first bad setting.
 */
void validateConfig(const ids_core::IdsConfig& config);

}  // namespace ids_ros
