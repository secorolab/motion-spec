// SPDX-License-Identifier: MPL-2.0
// A device too slow for the control loop has its own thread. What the thread and the loop share:
// the handoff of whole readings, and the check that they keep coming.
#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <stop_token>
#include <string>
#include <thread>
#include <type_traits>

namespace motion_spec::devices {

// Thread -> loop. The writer, the reader and the atomic exchange each own one slot: swapping
// ownership publishes a whole reading without making the loop wait for a transaction. Readings
// may be skipped; the loop always has the latest complete one.
template <typename State>
class Sampled {
    static_assert(std::is_trivially_copyable_v<State>, "a reading crosses the handoff by copy");

public:
    struct Snapshot {
        State value{};
        std::uint64_t seq = 0;  // 0: the device has not been read yet
    };

    void publish(const State &value) {
        slot_[write_slot_] = Snapshot{value, ++next_seq_};
        write_slot_ = middle_.exchange(write_slot_ | kFresh, std::memory_order_acq_rel) & 3U;
    }

    Snapshot read() {
        if (middle_.load(std::memory_order_acquire) & kFresh) {
            read_slot_ = middle_.exchange(read_slot_, std::memory_order_acq_rel) & 3U;
        }
        return slot_[read_slot_];
    }

private:
    static constexpr unsigned kFresh = 4U;
    Snapshot slot_[3]{};
    std::atomic<unsigned> middle_{1U};
    unsigned write_slot_ = 2U;
    unsigned read_slot_ = 0U;
    std::uint64_t next_seq_ = 0;
};

// Runs a device's transaction over and over on its own thread. The driver writes through `state`,
// which is the thread's alone from start() to stop(); its `success` says how the last one went.
template <typename State>
class Worker {
public:
    using Milliseconds = std::chrono::duration<double, std::milli>;

    State state{};

    template <typename Transaction>
    void start(Transaction transaction, Milliseconds pause = Milliseconds{0.0}) {
        thread_ = std::jthread([this, transaction, pause](std::stop_token token) mutable {
            while (!token.stop_requested()) {
                transaction(state);
                sample_.publish(state);
                if (pause.count() > 0.0) std::this_thread::sleep_for(pause);
            }
        });
    }

    void stop() {
        thread_.request_stop();
        if (thread_.joinable()) thread_.join();
    }

    typename Sampled<State>::Snapshot read() { return sample_.read(); }

    // Startup only, where waiting is allowed: the first cycle must not run against a device that
    // has never been read. The last reading, valid or not, when the time runs out.
    typename Sampled<State>::Snapshot await_valid(Milliseconds timeout) {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        auto latest = sample_.read();
        while (!(latest.seq && latest.value.success) && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::yield();
            latest = sample_.read();
        }
        return latest;
    }

private:
    Sampled<State> sample_;
    std::jthread thread_;
};

// A thread that stops advancing is as bad as one that fails: its reading keeps the value it last
// had, so the next solve would price a pose nothing stands behind. The loop cannot see a
// transaction in flight, so once a cycle it checks that they still complete.
class Staleness {
public:
    // INVALID_AFTER_MS: how long failed transactions may persist, for a driver that reconnects.
    void configure(double stale_after_ms, double invalid_after_ms, double period_s) {
        limit_ = cycles_in(stale_after_ms, period_s);
        invalid_limit_ = cycles_in(invalid_after_ms, period_s);
    }

    // Whether the loop may go on with the reading SEQ, whose transaction was OK or not.
    bool acceptable(std::uint64_t seq, bool ok, const std::string &device) {
        const bool advanced = seq != last_;
        if (advanced) {
            last_ = seq;
            cycles_ = 0;
            if (!ok) report(device, "reported a failed transaction");
        }
        if (!ok) {
            if (++invalid_cycles_ < invalid_limit_) return true;
            report(device, "had no valid reading for its grace period");
            return false;
        }
        invalid_cycles_ = 0;
        if (advanced || ++cycles_ < limit_) return true;
        report(device, "completed no transaction in time");
        return false;
    }

private:
    static std::uint64_t cycles_in(double ms, double period_s) {
        return 1 + static_cast<std::uint64_t>(ms * 1e-3 / period_s);
    }

    static void report(const std::string &device, const char *what) {
        std::cerr << "[run] device '" << device << "' " << what << std::endl;
    }

    std::uint64_t limit_ = 1;
    std::uint64_t invalid_limit_ = 1;
    std::uint64_t last_ = 0;
    std::uint64_t cycles_ = 0;
    std::uint64_t invalid_cycles_ = 0;
};

}  // namespace motion_spec::devices
