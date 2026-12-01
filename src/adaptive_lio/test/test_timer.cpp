#include "common/timer/timer.h"
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <stdexcept>

using zjloc::common::Timer;
void require(bool value) { if (!value) throw std::runtime_error("timer regression"); }

int main() {
    Timer::Clear();
    require(Timer::GetMeanTime("missing") == 0.0);
    const size_t n = Timer::kMaxSamples * 3 + 17;
    for (size_t i = 0; i < n; ++i) Timer::Record("stage", double(i));
    require(std::abs(Timer::GetMeanTime("stage") - (n - 1) / 2.0) < 1e-9);
    Timer::Record("short", 42.0);
    Timer::DumpIntoFile("timer-test.csv");
    std::ifstream input("timer-test.csv");
    std::string row;
    std::getline(input, row);
    require(row == "short, stage, ");
    size_t count = 0;
    while (std::getline(input, row)) {
        const auto comma = row.find(',');
        require(comma != std::string::npos);
        require(std::stod(row.substr(comma + 1)) == double(n - Timer::kMaxSamples + count));
        ++count;
    }
    require(count == Timer::kMaxSamples);
    input.close();
    std::remove("timer-test.csv");
    std::ostringstream printed;
    auto *old = std::cout.rdbuf(printed.rdbuf());
    Timer::PrintAll();
    std::cout.rdbuf(old);
    require(printed.str().find("called times: " + std::to_string(n)) != std::string::npos);
    Timer::Clear();
    require(Timer::GetMeanTime("stage") == 0.0);
    Timer::Record("stage", 7.0);
    require(Timer::GetMeanTime("stage") == 7.0);
    std::cout << "PASS bounded timer history, chronological CSV, lifetime mean/count and clear\n";
}
