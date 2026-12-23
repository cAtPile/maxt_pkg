#include <t_logger/logger.hpp>
#include "sink.hpp"
#include <atomic>
#include <condition_variable>
#include <deque>
#include <map>
#include <mutex>
#include <string_view>
#include <tuple>
#include <thread>

namespace t_logger {
struct Runtime::Impl {
    const Config config;
    Sinks sinks;
    using Site = std::tuple<std::string, int, Level, std::string, std::string>;
    std::mutex throttle_mutex;
    std::map<Site, std::chrono::steady_clock::time_point, std::less<>> last_output;
    std::mutex mutex;
    std::condition_variable ready, drained;
    std::deque<Record> pending;
    std::size_t accepted = 0, completed = 0;
    std::atomic<std::size_t> dropped{0}, errors{0};
    bool stopping = false;
    std::once_flag stop_once;
    std::thread worker;

    explicit Impl(Config c) : config(std::move(c)), sinks(config), worker([this] { run(); }) {}

    void run() {
        std::deque<Record> batch;
        for (;;) {
            {
                std::unique_lock<std::mutex> lock(mutex);
                ready.wait(lock, [&] { return stopping || !pending.empty(); });
                if (pending.empty()) return;
                pending.swap(batch);
            }
            for (const auto& record : batch) {
                try { sinks.write(record); }
                catch (...) { ++errors; }
            }
            try { sinks.flush(); }
            catch (...) { ++errors; }
            const auto count = batch.size();
            batch.clear();
            {
                std::lock_guard<std::mutex> lock(mutex);
                completed += count;
            }
            drained.notify_all();
        }
    }
};

Runtime::Runtime(Config config) : impl_(std::make_unique<Impl>(std::move(config))) {}
Runtime::~Runtime() { shutdown(); }

bool Runtime::enabled(Level level, const std::string& module) const {
    const auto& config = impl_->config;
    auto it = config.module_levels.find(module);
    return level >= (it == config.module_levels.end() ? config.level : it->second);
}

bool Runtime::allow(ThrottleInterval interval, Level level, const std::string& category,
                    const std::string& module) {
    if (!(interval.seconds > 0)) return true;
    // Borrow the strings for lookup. Only a new site needs an owning key.
    const auto site = std::make_tuple(std::string_view(interval.file), interval.line, level,
                                      std::string_view(category), std::string_view(module));
    std::lock_guard<std::mutex> lock(impl_->throttle_mutex);
    const auto now = std::chrono::steady_clock::now();
    auto& times = impl_->last_output;
    auto it = times.find(site);
    if (it == times.end()) {
        times.emplace(site, now);
    } else {
        if (now - it->second < std::chrono::duration<double>(interval.seconds)) return false;
        it->second = now;
    }
    return true;
}

void Runtime::submit(Level level, const std::string& category, const std::string& module,
                     std::string message) {
    Record record{std::chrono::system_clock::now(), level, category, module, std::move(message)};
    auto& state = *impl_;
    {
        std::lock_guard<std::mutex> lock(state.mutex);
        if (state.stopping || state.accepted - state.completed >= state.config.capacity) {
            ++state.dropped;
            return;
        }
        state.pending.emplace_back(std::move(record));
        ++state.accepted;
    }
    state.ready.notify_one();
}

void Runtime::flush() {
    auto& state = *impl_;
    std::unique_lock<std::mutex> lock(state.mutex);
    const auto target = state.accepted;
    state.drained.wait(lock, [&] { return state.completed >= target; });
}

void Runtime::shutdown() {
    auto& state = *impl_;
    std::call_once(state.stop_once, [&] {
        {
            std::lock_guard<std::mutex> lock(state.mutex);
            state.stopping = true;
        }
        state.ready.notify_one();
        state.worker.join();
    });
}

std::size_t Runtime::dropped() const { return impl_->dropped.load(); }
std::size_t Runtime::output_errors() const { return impl_->errors.load(); }
}
