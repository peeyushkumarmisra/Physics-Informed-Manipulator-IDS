/**
 * @file parameter_file.hpp
 * What:  IDS settings from the node's YAML file. Lets ids_replay read config/ids.yaml or
 *        config/ids_thesis.yaml directly, so an offline replay uses exactly the settings of the
 *        live node, and lets single settings be overridden for experiments (for example
 *        input_source=commanded_torque).
 * Core:  parseOverride
 * Shell: parametersFromFile
 */

#pragma once

#include <string>
#include <utility>

#include "ids_ros/parameters.hpp"

namespace ids_ros {

/**
 * Purpose:    Reads ros__parameters (at the top or under a node name), flattens nested keys to
 *             dotted names and keeps only IDS parameters, each converted to the type the node
 *             declares.
 * Input:      path string.
 * Output:     ParameterMap.
 * Complexity: O(file size).
 * Hazards:    Throws std::invalid_argument when the file cannot be read, has no ros__parameters
 *             section or holds a value of the wrong type.
 */
ParameterMap parametersFromFile(const std::string& path);

/**
 * Purpose:    Parses name=value with the parameter's own type; a list value may omit its brackets.
 * Input:      assignment string.
 * Output:     (name, ParameterValue).
 * Complexity: O(size).
 * Hazards:    Throws std::invalid_argument for a missing '=', an unknown name or a bad value.
 */
std::pair<std::string, ParameterValue> parseOverride(const std::string& assignment);

}  // namespace ids_ros
