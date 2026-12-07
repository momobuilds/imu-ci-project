#pragma once

#include <array>
#include <cstddef>
#include <optional>

namespace imu {

/// Fixed-capacity FIFO ring buffer with no dynamic allocation.
///
/// Suitable for buffering sensor samples on embedded targets. Not thread-safe:
/// use one producer and one consumer in the same thread, or add locking.
template <typename T, std::size_t Capacity>
class RingBuffer {
    static_assert(Capacity > 0, "RingBuffer capacity must be greater than zero");

public:
    /// Append an item. Returns false (and drops the item) if the buffer is full.
    bool push(const T& item)
    {
        if (full()) {
            return false;
        }
        buffer_[(head_ + size_) % Capacity] = item;
        ++size_;
        return true;
    }

    /// Append an item, overwriting the oldest one when the buffer is full.
    void push_overwrite(const T& item)
    {
        if (full()) {
            buffer_[head_] = item;
            head_ = (head_ + 1) % Capacity;
            return;
        }
        static_cast<void>(push(item));
    }

    /// Remove and return the oldest item.
    std::optional<T> pop()
    {
        if (empty()) {
            return std::nullopt;
        }
        T item = buffer_[head_];
        head_ = (head_ + 1) % Capacity;
        --size_;
        return item;
    }

    [[nodiscard]] const T* front() const { return empty() ? nullptr : &buffer_[head_]; }

    void clear()
    {
        head_ = 0;
        size_ = 0;
    }

    [[nodiscard]] std::size_t size() const { return size_; }
    [[nodiscard]] bool empty() const { return size_ == 0; }
    [[nodiscard]] bool full() const { return size_ == Capacity; }
    [[nodiscard]] static constexpr std::size_t capacity() { return Capacity; }

private:
    std::array<T, Capacity> buffer_{};
    std::size_t head_{0};
    std::size_t size_{0};
};

}  // namespace imu
