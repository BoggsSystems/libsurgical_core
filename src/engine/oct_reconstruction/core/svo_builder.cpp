#include "svo_builder.hpp"

namespace SurgicalCore::Reconstruction {

SVOBuilder::SVOBuilder(uint32_t width, uint32_t height, uint32_t depth, Vec3f pitch) {
    init_volume(width, height, depth, pitch);
}

void SVOBuilder::init_volume(uint32_t width, uint32_t height, uint32_t depth, Vec3f pitch) {
    width_ = width;
    height_ = height;
    depth_ = depth;
    slices_inserted_ = 0;
    volume_ = std::make_shared<SVOVolume>(width, height, depth, pitch);
}

bool SVOBuilder::insert_slice(uint32_t y_index, const ReconstructedBScanView& slice) {
    if (!volume_ || y_index >= height_ || !slice.db_reflectivity) {
        return false;
    }

    volume_->insert_b_scan(y_index, slice.db_reflectivity, slice.total_voxels);
    slices_inserted_++;
    return true;
}

} // namespace SurgicalCore::Reconstruction
