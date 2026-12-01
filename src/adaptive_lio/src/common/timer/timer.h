#ifndef FUSION_TIMER_H
#define FUSION_TIMER_H

#include <ctime>
#include <iostream>
#include <chrono>
#include <functional>
#include <map>
#include <string>
#include <vector>
#include <mutex>
#include <cstdlib>
#include <cstdint>
#include "tools/tool_color_printf.hpp"

namespace zjloc::common
{

    /// 统计时间工具
    /// NOTE Timer套在gtest当中貌似有问题
    class Timer
    {
    public:
        // Per-stage CSV history is bounded; count and mean cover the whole run.
        static constexpr size_t kMaxSamples = 4096;
        struct TimerRecord
        {
            TimerRecord() = default;
            TimerRecord(const std::string &name, double time_usage)
            {
                func_name_ = name;
                Add(time_usage);
            }
            void Add(double value)
            {
                ++count_;
                mean_ms_ += (value - mean_ms_) / static_cast<double>(count_);
                if (time_usage_in_ms_.size() < kMaxSamples)
                    time_usage_in_ms_.push_back(value);
                else
                {
                    time_usage_in_ms_[next_sample_] = value;
                    next_sample_ = (next_sample_ + 1) % kMaxSamples;
                }
            }
            std::string func_name_;
            std::vector<double> time_usage_in_ms_; // Most recent kMaxSamples, circular storage.
            uint64_t count_ = 0;
            double mean_ms_ = 0.0;
            size_t next_sample_ = 0; // Oldest sample after the buffer fills.
        };

        /**
         * 评价并记录函数用时
         * @tparam F
         * @param func
         * @param func_name
         */
        template <class F>
        static void Evaluate(F &&func, const std::string &func_name)
        {
            auto t1 = std::chrono::steady_clock::now();
            std::forward<F>(func)();
            auto t2 = std::chrono::steady_clock::now();
            auto time_used = std::chrono::duration_cast<std::chrono::duration<double>>(t2 - t1).count() * 1000;

            Record(func_name,time_used);
        }

        // Accept aggregated stage durations (e.g. all KNN calls in one ICP iteration).
        static void Record(const std::string& func_name,double time_used)
        {
            std::lock_guard<std::mutex> lock(records_mutex_);
            if (records_.find(func_name) != records_.end())
            {
                records_[func_name].Add(time_used);
            }
            else
            {
                records_.insert({func_name, TimerRecord(func_name, time_used)});
            }
        }

        /// 打印记录的所有耗时
        static void PrintAll();

        /// 写入最近 kMaxSamples 个耗时（每列按时间排序），方便作图分析
        static void DumpIntoFile(const std::string &file_name);

        /// 获取某个函数的平均执行时间
        static double GetMeanTime(const std::string &func_name);

        /// 清理记录
        static void Clear() { std::lock_guard<std::mutex> lock(records_mutex_); records_.clear(); }

    private:
        static std::map<std::string, TimerRecord> records_;
        inline static std::mutex records_mutex_;
    };

    class TicToc
    {
    public:
        TicToc()
        {
            tic();
        }

        TicToc(bool _disp)
        {
            disp_ = _disp;
            tic();
        }

        void tic()
        {
            start = std::chrono::system_clock::now();
        }

        void toc(std::string _about_task)
        {
            end = std::chrono::system_clock::now();
            std::chrono::duration<double> elapsed_seconds = end - start;
            double elapsed_ms = elapsed_seconds.count() * 1000;

            if (disp_)
            {
                std::cout.precision(3); // 10 for sec, 3 for ms
                std::cout << _about_task << ": " << elapsed_ms << " msec." << std::endl;
            }
        }
        double toc()
        {
            end = std::chrono::system_clock::now();
            std::chrono::duration<double> elapsed_seconds = end - start;
            double elapsed_ms = elapsed_seconds.count() * 1000;
            return elapsed_ms;
        }

    private:
        std::chrono::time_point<std::chrono::system_clock> start, end;
        bool disp_ = false;
    };

} // namespace zjloc::utils

#endif // FUSION_TIMER_H
