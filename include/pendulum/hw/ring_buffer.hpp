/**
 * @file ring_buffer.hpp
 * @brief Lock-free queue from the control loop to the rest of the program.
 */
#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <optional>
#include <type_traits>

namespace pendulum::hw {

/**
 * @brief Queue for exactly one writing and one reading thread.
 *
 * push() never waits, so the control loop cannot be held up by a slow reader. When the queue is
 * full the new item is dropped and counted.
 *
 * @tparam T        Item; must own nothing, so that copying it never allocates memory.
 * @tparam Capacity Number of items plus one.
 */
template <typename T, std::size_t Capacity>
class RingBuffer {
    static_assert(std::is_trivially_destructible_v<T>);

  public:
    /// Adds an item. Returns false and drops it if the queue is full. Writing thread only.
    bool push(const T& item) {
        const std::size_t head = head_.load(std::memory_order_relaxed);
        const std::size_t next = (head + 1) % Capacity;
        if (next == tail_.load(std::memory_order_acquire)) {
            dropped_.fetch_add(1, std::memory_order_relaxed);
            return false;
        }
        items_[head] = item;
        head_.store(next, std::memory_order_release);
        return true;
    }

    /// Removes the oldest item, if there is one. Reading thread only.
    std::optional<T> pop() {
        const std::size_t tail = tail_.load(std::memory_order_relaxed);
        if (tail == head_.load(std::memory_order_acquire)) {
            return std::nullopt;
        }
        T item = items_[tail];
        tail_.store((tail + 1) % Capacity, std::memory_order_release);
        return item;
    }

    /// Items dropped so far.
    std::size_t dropped() const { return dropped_.load(std::memory_order_relaxed); }

  private:
    std::array<T, Capacity> items_{};
    std::atomic<std::size_t> head_{0};
    std::atomic<std::size_t> tail_{0};
    std::atomic<std::size_t> dropped_{0};
};

}  // namespace pendulum::hw
