#pragma once

#include "enterprise_interfaces.hpp"
#include <filesystem>
#include <mutex>
#include <vector>

namespace SurgicalCore::AdminPortal {

class FlightRecorder : public IFlightRecorder {
public:
    explicit FlightRecorder(
        size_t ring_capacity = 60'000,
        std::filesystem::path output_path = {}); // 60 seconds @ 1000 Hz
    ~FlightRecorder() override = default;

    void record_sample(const TelemetrySample& sample) override;
    [[nodiscard]] std::vector<TelemetrySample> dump_last_n_seconds(uint32_t seconds) const override;
    [[nodiscard]] size_t get_total_recorded_samples() const noexcept override;
    void flush_to_disk() override;

    [[nodiscard]] const std::filesystem::path& get_output_path() const noexcept {
        return output_path_;
    }

    [[nodiscard]] static std::vector<TelemetrySample> load_from_disk(
        const std::filesystem::path& path);

private:
    mutable std::mutex mutex_;
    size_t capacity_;
    std::filesystem::path output_path_;
    std::vector<TelemetrySample> ring_buffer_;
    size_t write_index_{0};
    size_t total_samples_{0};
    bool is_full_{false};
};

} // namespace SurgicalCore::AdminPortal
