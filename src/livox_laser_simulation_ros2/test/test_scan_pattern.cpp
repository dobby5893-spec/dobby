#include "ros2_livox/csv_reader.hpp"
#include "ros2_livox/scan_pattern.hpp"

#include <array>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>

namespace
{
using ros2_livox::ScanPattern;

void check(bool condition, const char *message)
{
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void originalCrash()
{
    constexpr std::uint64_t absolute_start = 2147480000ULL;
    constexpr std::size_t table = 800000;
    const auto scan = ScanPattern::create(table, 10000, 1).value();
    auto phase = absolute_start % table;
    check(scan.rayCount() == 10000, "MID-360 ray count");
    for (std::size_t ray = 0; ray < scan.rayCount(); ++ray) {
        check(phase < table && phase == (absolute_start + ray) % table, "original-crash index");
        if (ray == 3648) {
            check(phase == 283648, "original point 3649");
        }
        phase = scan.advanceRay(phase);
    }
}

void sequence(std::size_t table, std::size_t start, std::int64_t samples,
              std::int64_t stride, std::size_t expected_count)
{
    const auto scan = ScanPattern::create(table, samples, stride).value();
    check(scan.rayCount() == expected_count, "ceil ray count");
    auto cursor = start;
    const auto effective_stride = std::max<std::int64_t>(1, stride);
    for (std::size_t frame = 0; frame < 57; ++frame) {
        auto index = cursor;
        for (std::size_t ray = 0; ray < scan.rayCount(); ++ray) {
            const auto reference = (start + frame * samples + ray * effective_stride) % table;
            check(index < table && index == reference, "wrapped ray sequence");
            index = scan.advanceRay(index);
        }
        cursor = scan.advanceFrame(cursor);
        check(cursor < table && cursor == (start + (frame + 1) * samples) % table, "frame phase");
    }
}

void largeCounts()
{
    constexpr std::uint64_t step = 10000;
    constexpr std::size_t table = 800000;
    const auto scan = ScanPattern::create(table, step, 1).value();
    std::size_t phase = 0;
    for (std::uint64_t frame = 0; frame < 1000001; ++frame) {
        check(phase < table && phase == frame * step % table, "long phase run");
        phase = scan.advanceFrame(phase);
    }

    constexpr auto high = std::numeric_limits<std::int64_t>::max();
    constexpr auto wide_table = std::numeric_limits<std::size_t>::max();
    const auto wide = ScanPattern::create(wide_table, high, high - 1).value();
    check(wide.rayCount() == 2, "large configuration ray count");
    check(wide.advanceFrame(wide_table - 2) == static_cast<std::size_t>(high) - 2,
          "addition with overflow if unreduced");
    check(wide.advanceRay(wide_table - 2) == static_cast<std::size_t>(high) - 3,
          "large ray stride");
    check(!ScanPattern::create(table, high, 1), "reject unrepresentable ROS frame");
}

class CsvFixture
{
public:
    CsvFixture()
        : directory_(std::filesystem::temp_directory_path() /
                     ("go2-livox-csv-" + std::to_string(
                         std::chrono::steady_clock::now().time_since_epoch().count())))
    {
        check(std::filesystem::create_directory(directory_), "CSV fixture directory");
    }

    ~CsvFixture()
    {
        std::error_code error;
        std::filesystem::remove(directory_ / "scan.csv", error);
        std::filesystem::remove(directory_, error);
    }

    auto path() const { return directory_ / "scan.csv"; }

    void write(const char *text) const
    {
        std::ofstream file(path());
        file << text;
        check(bool(file), "write CSV fixture");
    }

private:
    std::filesystem::path directory_;
};

void invalidInputs()
{
    check(!ScanPattern::create(0, 10, 1), "empty table");
    check(!ScanPattern::create(8, 0, 1), "zero samples");
    check(!ScanPattern::create(8, -1, 1), "negative samples");
    const auto scan = ScanPattern::create(8, 5, 2).value();
    const auto ray = std::make_shared<int>(1);
    check(scan.matchesRays(std::array{ray, ray, ray}), "valid rays");
    check(!scan.matchesRays(std::array{ray, ray}), "missing ray");
    check(!scan.matchesRays(std::array{ray, ray, ray, ray}), "extra ray");
    check(!scan.matchesRays(std::array{ray, std::shared_ptr<int>{}, ray}), "null ray");

    CsvFixture fixture;
    std::vector<std::vector<double>> rows;
    check(!CsvReader::ReadCsvFile(fixture.path().string(), rows), "missing CSV");
    for (const auto *input : {"", "t,a,z\n", "t,a,z\n1,nan,2\n1,2junk,3\n1,2,3,inf\n1,2,3,\n"}) {
        fixture.write(input);
        check(!CsvReader::ReadCsvFile(fixture.path().string(), rows), "invalid CSV");
        check(rows.empty(), "invalid CSV rows retained");
    }
    fixture.write("t,a,z\r\n1,2,3\r\ninvalid,row\n4,5,6");
    check(CsvReader::ReadCsvFile(fixture.path().string(), rows), "valid CSV");
    check(rows == std::vector<std::vector<double>>{{1,2,3},{4,5,6}}, "CSV order and filtering");
}
}  // namespace

int main()
{
    originalCrash();
    sequence(13, 0, 13, 1, 13);
    sequence(13, 12, 5, 1, 5);
    sequence(13, 8, 5, 1, 5);
    sequence(13, 10, 93, 1, 93);
    sequence(13, 12, 12, 3, 4);
    sequence(13, 12, 13, 3, 5);
    sequence(13, 12, 3, 15, 1);
    sequence(13, 12, 5, 0, 5);
    sequence(13, 12, 5, -2, 5);
    largeCounts();
    invalidInputs();
    std::cout << "Livox index, phase, CSV, and ray-array checks passed\n";
}
