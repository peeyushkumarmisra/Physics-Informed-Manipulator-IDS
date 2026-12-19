/**
 * @file reference_track.hpp
 * What:  Recent PLC reference samples: a fixed-size ring buffer (about 5 s at 100 Hz). The model
 *        looks up which sample the controller was following at each tick. Fixed size: no heap
 *        allocation while the IDS runs.
 * Core:  ReferenceTrack
 * Shell: none
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "ids_core/params.hpp"
#include "iiwa_control_law/control_law.hpp"

namespace ids_core {

/** Ring buffer of the newest reference samples. */
class ReferenceTrack {
  public:
    static constexpr std::size_t kCapacity = params::reference_track::capacity;

    /**
     * Purpose:    Empties the buffer.
     * Input:      None.
     * Output:     None.
     * Complexity: O(1).
     * Hazards:    None.
     */
    void clear() {
        head_ = 0;
        size_ = 0;
    }

    /**
     * Purpose:    Adds a sample, dropping the oldest when full.
     * Input:      sample ReferenceSample.
     * Output:     None.
     * Complexity: O(1).
     * Hazards:    None.
     */
    void push(const iiwa_control_law::ReferenceSample& sample) {
        buffer_[head_] = sample;
        head_ = (head_ + 1) % kCapacity;
        if (size_ < kCapacity) {
            ++size_;
        }
    }

    /** Tells whether the buffer is empty. */
    bool empty() const { return size_ == 0; }
    /** Number of stored samples. */
    std::size_t size() const { return size_; }

    /**
     * Purpose:    The newest sample.
     * Input:      None.
     * Output:     ReferenceSample reference.
     * Complexity: O(1).
     * Hazards:    Undefined when empty.
     */
    const iiwa_control_law::ReferenceSample& newest() const { return get(0); }

    /**
     * Purpose:    Newest sample that had arrived by time t (stamp + latency <= t).
     * Input:      t double s; latency double s.
     * Output:     ReferenceSample pointer; the oldest sample when none had arrived, nullptr when
     *             empty.
     * Complexity: O(size).
     * Hazards:    None.
     */
    const iiwa_control_law::ReferenceSample* at(double t, double latency) const {
        for (std::size_t i = 0; i < size_; ++i) {
            const auto& s = get(i);
            if (s.stamp + latency <= t) {
                return &s;
            }
        }
        return size_ > 0 ? &get(size_ - 1) : nullptr;
    }

    /**
     * Purpose:    Sample with a given sequence number (the one the controller reports it used).
     * Input:      seq uint64.
     * Output:     ReferenceSample pointer, nullptr when not stored.
     * Complexity: O(size).
     * Hazards:    Assumes sequence numbers grow with time.
     */
    const iiwa_control_law::ReferenceSample* bySeq(std::uint64_t seq) const {
        for (std::size_t i = 0; i < size_; ++i) {
            const auto& s = get(i);
            if (s.seq == seq) {
                return &s;
            }
            if (s.seq < seq) {
                return nullptr;
            }
        }
        return nullptr;
    }

  private:
    /**
     * Purpose:    Sample by age, 0 being the newest.
     * Input:      age size_t.
     * Output:     ReferenceSample reference.
     * Complexity: O(1).
     * Hazards:    No bounds check.
     */
    const iiwa_control_law::ReferenceSample& get(std::size_t age) const {
        return buffer_[(head_ + kCapacity - 1 - age) % kCapacity];
    }

    std::array<iiwa_control_law::ReferenceSample, kCapacity> buffer_{};
    std::size_t head_ = 0;
    std::size_t size_ = 0;
};

}  // namespace ids_core
