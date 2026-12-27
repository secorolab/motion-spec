// SPDX-License-Identifier: MPL-2.0
// The handoff between a device's thread and the loop, hammered from both sides.

#include "worker.hpp"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <thread>

// Every field derives from the counter, so a mixture of two publications is visible, and the
// counter is the sequence the publication must arrive under.
struct Reading {
    std::uint64_t a = 0;
    std::uint32_t b = 0;
    float c = 0.0f;
    bool ok = false;
};

int main() {
    motion_spec::devices::Sampled<Reading> sampled;
    constexpr std::uint64_t kPublications = 1000;
    // Pace the writer so the hammer runs at the ratio a serial device actually imposes.
    constexpr auto kTransaction = std::chrono::microseconds(100);
    std::atomic<bool> done{false};

    std::jthread writer([&] {
        for (std::uint64_t n = 1; n <= kPublications; ++n) {
            const auto until = std::chrono::steady_clock::now() + kTransaction;
            while (std::chrono::steady_clock::now() < until) {}
            sampled.publish(Reading{n, static_cast<std::uint32_t>(n), static_cast<float>(n),
                                    (n & 1) == 0});
        }
        done.store(true);
    });

    std::uint64_t previous = 0;
    std::uint64_t reads = 0;
    while (!done.load()) {
        const auto snapshot = sampled.read();
        if (snapshot.seq == 0) continue;
        ++reads;
        if (snapshot.seq < previous) { std::puts("sequence went backwards"); return 1; }
        previous = snapshot.seq;
        const Reading &value = snapshot.value;
        if (value.b != static_cast<std::uint32_t>(value.a) ||
            value.c != static_cast<float>(value.a) ||
            value.ok != ((value.a & 1) == 0)) {
            std::puts("torn measurement");
            return 1;
        }
        // The nth publication is the one published under sequence n: a slot indexed the other
        // way round hands back a whole, consistent, wrong reading.
        if (value.a != snapshot.seq) { std::puts("wrong slot"); return 1; }
    }
    writer.join();
    const auto last = sampled.read();
    if (last.seq != kPublications || last.value.a != kPublications) {
        std::puts("lost a publication");
        return 1;
    }
    if (reads == 0) { std::puts("the reader never observed a publication"); return 1; }
    return 0;
}
