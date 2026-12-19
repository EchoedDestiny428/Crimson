#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

namespace util {

// The last N timestamped values, newest overwriting oldest. N should be a power of two.
template <typename T, std::size_t N>
class History {
public:
    struct Entry {
        std::uint32_t ms;
        T value;
    };

    /** Forgets every entry. */
    void clear() {
        count_ = 0;
    }

    /** Adds the newest entry, dropping the oldest once N are kept. */
    void push(std::uint32_t ms, const T& value) {
        entries_[count_ % N] = {ms, value};
        ++count_;
    }

    /** How many entries are kept. */
    std::size_t size() const {
        return std::min(count_, N);
    }

    /** The newest entry (back 0), or the one `back` steps older than it. */
    const Entry& newest(std::size_t back = 0) const {
        return entries_[(count_ - 1 - back) % N];
    }

    /** The oldest entry kept (i 0), or the one i steps newer than it. */
    const Entry& oldest(std::size_t i = 0) const {
        return entries_[(count_ - size() + i) % N];
    }

    /** The newest entry at least age_ms older than now_ms, or nullptr if none is that old. */
    const Entry* at_least(std::uint32_t now_ms, std::uint32_t age_ms) const {
        for (std::size_t back = 0; back < size(); ++back) {
            const Entry& entry = newest(back);
            if (now_ms - entry.ms >= age_ms) {
                return &entry;
            }
        }
        return nullptr;
    }

private:
    std::array<Entry, N> entries_{};
    std::size_t count_ = 0;
};

}
