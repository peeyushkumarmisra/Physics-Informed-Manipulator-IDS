/**
 * @file replay.hpp
 * What:  Runs the IDS offline on recorded arrays. Reads and writes .npy matrices and feeds recorded
 *        trusted references [t, seq, context, mass, q(7), v(7), a(7)] and measurements [t,
 *        reference_seq, halted, q(7), v(7), tau(7)] through the real IdsPipeline, window by window,
 *        as the live node does. A recorded run can be scored again with other settings, compared
 *        with baseline detectors (ids_evaluation) or used to make a calibration, without ROS,
 *        Gazebo or the robot. Output: one row per 10 ms window: t, mode, valid, alarm, latched,
 *        primary joint, onset, NIS, then 7 values each of disturbance, fast statistic, slow
 *        statistic, command statistic, friction estimate, physics alarm flags and command error.
 * Core:  Array2, appendReference, appendMeasurement, ReplayOptions, ReplayResult, replay
 * Shell: readNpy, writeNpy
 */

#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "ids_core/calibration.hpp"
#include "ids_core/config.hpp"
#include "ids_core/ids_pipeline.hpp"
#include "ids_core/params.hpp"

namespace ids_core {

/** A row-major matrix of doubles: the in-memory form of a 2-D float64 .npy file. */
// TYPED
struct Array2 {
    std::size_t rows = 0;
    std::size_t cols = 0;
    std::vector<double> data;

    /**
     * Purpose:    One element.
     * Input:      r, c size_t.
     * Output:     double.
     * Complexity: O(1).
     * Hazards:    No bounds check.
     */
    double at(std::size_t r, std::size_t c) const { return data[r * cols + c]; }

    /**
     * Purpose:    Pointer to the start of a row.
     * Input:      r size_t.
     * Output:     const double pointer.
     * Complexity: O(1).
     * Hazards:    No bounds check.
     */
    const double* row(std::size_t r) const { return data.data() + r * cols; }
};

/**
 * Purpose:    Reads a .npy file: magic string, version, the header dict (descr, fortran_order,
 *             shape), then the raw doubles. Only 2-D little-endian float64 arrays in C order are
 *             accepted; anything else is an error, never a silent conversion.
 * Input:      path string.
 * Output:     Array2.
 * Complexity: O(file size).
 * Hazards:    Throws std::runtime_error on an unreadable, truncated or unsupported file.
 */
Array2 readNpy(const std::string& path);

/**
 * Purpose:    Writes a version 1.0 .npy file that numpy.load reads directly.
 * Input:      path string; array Array2.
 * Output:     None.
 * Complexity: O(rows * cols).
 * Hazards:    Throws std::runtime_error when the file cannot be written; overwrites it.
 */
void writeNpy(const std::string& path, const Array2& array);

constexpr std::size_t kReferenceColumns = testbed::replay_layout::reference_columns;
constexpr std::size_t kMeasurementColumns = testbed::replay_layout::measurement_columns;
constexpr std::size_t kReplayColumns = testbed::replay_layout::replay_columns;

/**
 * Purpose:    Appends one reference sample as a row in the reference layout.
 * Input:      array Array2, updated; sample ReferenceSample.
 * Output:     None.
 * Complexity: O(columns).
 * Hazards:    Allocates.
 */
void appendReference(Array2& array, const iiwa_control_law::ReferenceSample& sample);

/**
 * Purpose:    Appends one measurement as a row in the measurement layout.
 * Input:      array Array2, updated; measurement Measurement.
 * Output:     None.
 * Complexity: O(columns).
 * Hazards:    Allocates.
 */
void appendMeasurement(Array2& array, const Measurement& measurement);

/**
 * warmup: seconds after the first reference before measurements are used, as in the node. Without a
 * calibration the replay calibrates for calibration_duration seconds and stops; with one it arms
 * and detects.
 */
// TYPED
struct ReplayOptions {
    double warmup = params::replay::warmup_s;
    double calibration_duration = params::replay::calibration_duration_s;
    const Calibration* calibration = nullptr;
};

/**
 * The output windows, and the calibration made or the alarm counts. The fingerprint must match a
 * calibration before it can arm, exactly as live.
 */
// TYPED
struct ReplayResult {
    Array2 windows;
    bool calibrated = false;
    Calibration calibration;
    std::string fingerprint;
    long alarm_windows = 0;
    int onsets = 0;
};

/**
 * Purpose:    Mirrors ids_node: every reference whose stamp is not later than the measurement is
 *             added first (the replay assumes references arrive on time), measurements before the
 *             first reference plus the warm-up are skipped, and each remaining measurement is one
 *             window. Model, filter, statistics, limits and decisions are the same code as live, so
 *             a live/replay difference can only come from message timing in the live system. A
 *             calibrating replay stops once it has enough windows.
 * Input:      config IdsConfig; urdf string; references Array2 (25 columns); measurements Array2
 *             (24 columns); options ReplayOptions.
 * Output:     ReplayResult.
 * Complexity: O(windows * window cost).
 * Hazards:    Throws on wrong column counts, a wrong fingerprint, or a calibrating replay that ends
 *             before its duration.
 */
ReplayResult replay(const IdsConfig& config, const std::string& urdf, const Array2& references,
                    const Array2& measurements, const ReplayOptions& options);

}  // namespace ids_core
