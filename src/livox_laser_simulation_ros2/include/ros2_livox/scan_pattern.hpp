#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>

namespace ros2_livox
{

class ScanPattern
{
public:
    static std::optional<ScanPattern> create(std::size_t table_size, std::int64_t samples,
                                             std::int64_t downsample)
    {
        if (table_size == 0 || samples <= 0) {
            return std::nullopt;
        }
        const auto step = static_cast<std::uint64_t>(samples);
        // Keep the existing correction for downsample values below one.
        const auto stride = static_cast<std::uint64_t>(std::max<std::int64_t>(1, downsample));
        const auto count = 1 + (step - 1) / stride;
        // Five FLOAT32 fields and two UINT8 fields form each unpadded point.
        constexpr std::uint64_t point_bytes = 5 * sizeof(float) + 2;
        if (count > std::numeric_limits<int>::max() ||
            count > std::numeric_limits<std::uint32_t>::max() / point_bytes ||
            count > std::numeric_limits<std::size_t>::max()) {
            return std::nullopt;
        }
        return ScanPattern{table_size, step, stride, static_cast<std::size_t>(count)};
    }

    std::size_t rayCount() const { return ray_count_; }

    template<typename Rays>
    bool matchesRays(const Rays &rays) const
    {
        return rays.size() == ray_count_ &&
               std::all_of(rays.begin(), rays.end(), [](const auto &ray) { return bool(ray); });
    }

    std::size_t advanceRay(std::size_t phase) const { return advance(phase, stride_); }
    std::size_t advanceFrame(std::size_t phase) const { return advance(phase, step_); }

private:
    ScanPattern(std::size_t table_size, std::uint64_t step, std::uint64_t stride,
                std::size_t ray_count)
        : table_size_(table_size), step_(step), stride_(stride), ray_count_(ray_count) {}

    // Callers start at zero or a phase this function returned. Reduce before
    // adding, and subtract the distance to wrap if the addition would cross it.
    std::size_t advance(std::size_t phase, std::uint64_t delta) const
    {
        const auto remainder = static_cast<std::size_t>(delta % table_size_);
        const auto until_wrap = table_size_ - phase;
        return remainder < until_wrap ? phase + remainder : remainder - until_wrap;
    }

    std::size_t table_size_;
    std::uint64_t step_;
    std::uint64_t stride_;
    std::size_t ray_count_;
};

}  // namespace ros2_livox
