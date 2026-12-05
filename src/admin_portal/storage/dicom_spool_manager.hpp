#pragma once

#include "enterprise_interfaces.hpp"
#include <mutex>
#include <deque>

namespace SurgicalCore::AdminPortal {

class DICOMSpoolManager : public IDICOMSpoolManager {
public:
    explicit DICOMSpoolManager(size_t max_spool_capacity = 100);
    ~DICOMSpoolManager() override = default;

    bool spool_wsi_frame(const DICOMWSIFrame& frame) override;
    [[nodiscard]] size_t get_pending_spool_count() const override;
    bool flush_spool_to_pacs(const DICOMConfig& config) override;
    void clear_spool() override;

    // Simulation inspection utilities
    [[nodiscard]] size_t get_total_successfully_delivered() const noexcept {
        return total_delivered_;
    }
    void set_simulate_network_failure(bool fail) {
        simulate_network_failure_ = fail;
    }

private:
    mutable std::mutex mutex_;
    size_t max_capacity_;
    std::deque<DICOMWSIFrame> spool_queue_;
    size_t total_delivered_{0};
    bool simulate_network_failure_{false};
};

} // namespace SurgicalCore::AdminPortal
