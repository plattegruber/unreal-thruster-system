// A fixed-capacity list. Never allocates, and copies with memcpy when T does.
#pragma once

#include <array>
#include <cstddef>
#include <initializer_list>
#include <type_traits>

#include "jetselect/config.h"

namespace jetselect {

template <class T, std::size_t Capacity = max_thrusters>
class StaticVector {
    static_assert(std::is_trivially_copyable_v<T>);

public:
    constexpr StaticVector() = default;
    constexpr StaticVector(std::initializer_list<T> items) {
        for (const T& item : items) push_back(item);
    }

    // Returns false, and marks the list as overflowed, when there is no room.
    constexpr bool push_back(const T& item) {
        if (size_ == Capacity) {
            overflowed_ = true;
            return false;
        }
        items_[size_++] = item;
        return true;
    }
    // Grows with default values or shrinks. Returns false if `count` does not fit.
    constexpr bool resize(std::size_t count) {
        if (count > Capacity) {
            overflowed_ = true;
            return false;
        }
        for (std::size_t i = size_; i < count; ++i) items_[i] = T{};
        size_ = count;
        return true;
    }
    constexpr void clear() {
        size_ = 0;
        overflowed_ = false;
    }

    // True once an item has been dropped for lack of room. validate() reports it.
    constexpr bool overflowed() const { return overflowed_; }

    constexpr std::size_t size() const { return size_; }
    constexpr bool empty() const { return size_ == 0; }
    static constexpr std::size_t capacity() { return Capacity; }

    constexpr T& operator[](std::size_t i) { return items_[i]; }
    constexpr const T& operator[](std::size_t i) const { return items_[i]; }
    constexpr T* begin() { return items_.data(); }
    constexpr T* end() { return items_.data() + size_; }
    constexpr const T* begin() const { return items_.data(); }
    constexpr const T* end() const { return items_.data() + size_; }

    constexpr bool operator==(const StaticVector& other) const {
        if (size_ != other.size_ || overflowed_ != other.overflowed_) return false;
        for (std::size_t i = 0; i < size_; ++i) {
            if (!(items_[i] == other.items_[i])) return false;
        }
        return true;
    }

private:
    std::array<T, Capacity> items_{};
    std::size_t size_ = 0;
    bool overflowed_ = false;
};

}  // namespace jetselect
