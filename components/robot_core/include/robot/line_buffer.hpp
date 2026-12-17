#pragma once

#include <cstddef>
#include <string_view>

namespace robot
{

enum class LineEvent
{
    None,
    Complete,
    Overflow
};

// Fixed storage: a rejected oversized line is discarded through its terminator.
template <std::size_t Capacity = 128> class LineBuffer
{
public:
    static_assert(Capacity >= 2, "A line needs space for text and a terminator");

    LineEvent feed(char value)
    {
        if (skip_lf_ && value == '\n')
        {
            skip_lf_ = false;
            return LineEvent::None;
        }
        skip_lf_ = false;
        if (value == '\r' || value == '\n')
        {
            skip_lf_ = value == '\r';
            const bool overflow = discard_;
            discard_ = false;
            completed_size_ = overflow ? 0 : size_;
            buffer_[completed_size_] = '\0';
            size_ = 0;
            if (overflow)
            {
                return LineEvent::Overflow;
            }
            return completed_size_ == 0 ? LineEvent::None : LineEvent::Complete;
        }
        if (discard_)
        {
            return LineEvent::None;
        }
        if (value == '\b' || value == 127)
        {
            if (size_ > 0)
            {
                --size_;
            }
            return LineEvent::None;
        }
        if ((static_cast<unsigned char>(value) < 32 && value != '\t') ||
            static_cast<unsigned char>(value) > 126)
        {
            return LineEvent::None;
        }
        if (size_ + 1 >= Capacity)
        {
            discard_ = true;
        }
        else
        {
            buffer_[size_++] = value;
        }
        return LineEvent::None;
    }

    // A transport discontinuity invalidates a partial frame. Keep this separate
    // from feed(): bytes before and after an I/O error must never form a command.
    void reset()
    {
        size_ = 0;
        completed_size_ = 0;
        discard_ = false;
        skip_lf_ = false;
        buffer_[0] = '\0';
    }

    std::string_view line() const
    {
        return {buffer_, completed_size_};
    }

private:
    char buffer_[Capacity] = {};
    std::size_t size_ = 0;
    std::size_t completed_size_ = 0;
    bool discard_ = false;
    bool skip_lf_ = false;
};

} // namespace robot
