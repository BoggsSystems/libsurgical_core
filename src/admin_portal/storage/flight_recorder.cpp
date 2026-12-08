#include "flight_recorder.hpp"

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <unistd.h>

namespace SurgicalCore::AdminPortal {

namespace {

struct FlightRecorderFileHeader {
    char magic[4];
    uint32_t version;
    uint64_t sample_count;
    uint64_t total_samples_recorded;
    uint32_t sample_stride;
    uint32_t reserved;
};

constexpr char kMagic[4] = {'S', 'C', 'F', 'R'};
constexpr uint32_t kFormatVersion = 1;

bool write_all(int fd, const void* data, size_t bytes) {
    const auto* ptr = static_cast<const uint8_t*>(data);
    size_t written = 0;
    while (written < bytes) {
        ssize_t n = ::write(fd, ptr + written, bytes - written);
        if (n <= 0) {
            return false;
        }
        written += static_cast<size_t>(n);
    }
    return true;
}

bool read_all(int fd, void* data, size_t bytes) {
    auto* ptr = static_cast<uint8_t*>(data);
    size_t total_read = 0;
    while (total_read < bytes) {
        ssize_t n = ::read(fd, ptr + total_read, bytes - total_read);
        if (n <= 0) {
            return false;
        }
        total_read += static_cast<size_t>(n);
    }
    return true;
}

} // namespace

FlightRecorder::FlightRecorder(size_t ring_capacity, std::filesystem::path output_path)
    : capacity_(ring_capacity),
      output_path_(std::move(output_path)) {
    ring_buffer_.resize(capacity_);

    if (output_path_.empty()) {
        if (const char* env_path = std::getenv("SURGICAL_CORE_FLIGHT_RECORDER_PATH");
            env_path != nullptr && env_path[0] != '\0') {
            output_path_ = env_path;
        } else {
            output_path_ = std::filesystem::temp_directory_path() /
                           ("surgical_core_flight_recorder_" + std::to_string(getpid()) + ".bin");
        }
    }
}

void FlightRecorder::record_sample(const TelemetrySample& sample) {
    std::lock_guard<std::mutex> lock(mutex_);
    ring_buffer_[write_index_] = sample;
    write_index_ = (write_index_ + 1) % capacity_;
    total_samples_++;
    if (write_index_ == 0) {
        is_full_ = true;
    }
}

std::vector<TelemetrySample> FlightRecorder::dump_last_n_seconds(uint32_t seconds) const {
    std::lock_guard<std::mutex> lock(mutex_);
    size_t requested_samples = static_cast<size_t>(seconds) * 1000;
    size_t available_samples = is_full_ ? capacity_ : write_index_;
    size_t count = std::min(requested_samples, available_samples);

    std::vector<TelemetrySample> result;
    result.reserve(count);

    for (size_t i = 0; i < count; ++i) {
        size_t idx = (write_index_ + capacity_ - count + i) % capacity_;
        result.push_back(ring_buffer_[idx]);
    }
    return result;
}

size_t FlightRecorder::get_total_recorded_samples() const noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    return total_samples_;
}

void FlightRecorder::flush_to_disk() {
    std::vector<TelemetrySample> snapshot;
    uint64_t total_recorded = 0;
    std::filesystem::path target_path;

    {
        std::lock_guard<std::mutex> lock(mutex_);
        const size_t available = is_full_ ? capacity_ : write_index_;
        snapshot.reserve(available);
        for (size_t i = 0; i < available; ++i) {
            const size_t idx = is_full_ ? ((write_index_ + i) % capacity_) : i;
            snapshot.push_back(ring_buffer_[idx]);
        }
        total_recorded = static_cast<uint64_t>(total_samples_);
        target_path = output_path_;
    }

    if (target_path.has_parent_path()) {
        std::error_code ec;
        std::filesystem::create_directories(target_path.parent_path(), ec);
    }

    std::filesystem::path tmp_path = target_path;
    tmp_path += ".tmp";

    int fd = ::open(tmp_path.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0600);
    if (fd < 0) {
        return;
    }

    FlightRecorderFileHeader header{};
    std::memcpy(header.magic, kMagic, sizeof(kMagic));
    header.version = kFormatVersion;
    header.sample_count = static_cast<uint64_t>(snapshot.size());
    header.total_samples_recorded = total_recorded;
    header.sample_stride = static_cast<uint32_t>(sizeof(TelemetrySample));
    header.reserved = 0;

    bool ok = write_all(fd, &header, sizeof(header));
    if (ok && !snapshot.empty()) {
        ok = write_all(fd, snapshot.data(), snapshot.size() * sizeof(TelemetrySample));
    }
    if (ok) {
        ::fsync(fd);
    }
    ::close(fd);

    if (ok) {
        std::error_code ec;
        std::filesystem::rename(tmp_path, target_path, ec);
    } else {
        std::error_code ec;
        std::filesystem::remove(tmp_path, ec);
    }
}

std::vector<TelemetrySample> FlightRecorder::load_from_disk(const std::filesystem::path& path) {
    int fd = ::open(path.c_str(), O_RDONLY);
    if (fd < 0) {
        return {};
    }

    FlightRecorderFileHeader header{};
    if (!read_all(fd, &header, sizeof(header))) {
        ::close(fd);
        return {};
    }

    if (std::memcmp(header.magic, kMagic, sizeof(kMagic)) != 0 ||
        header.version != kFormatVersion ||
        header.sample_stride != sizeof(TelemetrySample)) {
        ::close(fd);
        return {};
    }

    std::vector<TelemetrySample> samples(static_cast<size_t>(header.sample_count));
    if (!samples.empty() &&
        !read_all(fd, samples.data(), samples.size() * sizeof(TelemetrySample))) {
        ::close(fd);
        return {};
    }

    ::close(fd);
    return samples;
}

} // namespace SurgicalCore::AdminPortal
