#include "dicom_spool_manager.hpp"

namespace SurgicalCore::AdminPortal {

DICOMSpoolManager::DICOMSpoolManager(size_t max_spool_capacity)
    : max_capacity_(max_spool_capacity) {}

bool DICOMSpoolManager::spool_wsi_frame(const DICOMWSIFrame& frame) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (spool_queue_.size() >= max_capacity_) {
        return false; // Storage full
    }
    DICOMWSIFrame spooled = frame;
    spooled.is_spooled = true;
    spool_queue_.push_back(spooled);
    return true;
}

size_t DICOMSpoolManager::get_pending_spool_count() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return spool_queue_.size();
}

bool DICOMSpoolManager::flush_spool_to_pacs(const DICOMConfig& config) {
    (void)config;
    std::lock_guard<std::mutex> lock(mutex_);
    if (simulate_network_failure_) {
        return false; // PACS connection dropped / timeout
    }

    // Deliver all spooled frames to PACS (emulates C-STORE SCU transaction)
    size_t count = spool_queue_.size();
    total_delivered_ += count;
    spool_queue_.clear();
    return true;
}

void DICOMSpoolManager::clear_spool() {
    std::lock_guard<std::mutex> lock(mutex_);
    spool_queue_.clear();
}

} // namespace SurgicalCore::AdminPortal
