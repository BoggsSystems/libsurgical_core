#pragma once

#include "registration_types.hpp"
#include <vector>
#include <utility>
#include <cstdint>

namespace SurgicalCore::Registration {

class OpticalMarkerDetector {
public:
    OpticalMarkerDetector() = default;

    // Detects high-contrast circular retro-reflective fiducial markers with sub-pixel moment refinement
    [[nodiscard]] std::vector<Marker2D> detect_circular_markers(
        const uint8_t* image,
        uint32_t width,
        uint32_t height,
        uint8_t threshold = 150,
        uint32_t min_area = 8,
        uint32_t max_area = 3600) const;

    // Detects square 2D fiducial markers (ArUco / ChArUco pattern) with sub-pixel corner extraction
    [[nodiscard]] std::vector<Marker2D> detect_square_markers(
        const uint8_t* image,
        uint32_t width,
        uint32_t height,
        uint8_t threshold = 128) const;

    // Matches left and right detected markers using horizontal epipolar scanline constraints
    [[nodiscard]] std::vector<std::pair<Marker2D, Marker2D>> match_stereo_markers(
        const std::vector<Marker2D>& left_markers,
        const std::vector<Marker2D>& right_markers,
        float max_vertical_drift_px = 3.0f,
        float min_disparity_px = 2.0f,
        float max_disparity_px = 400.0f) const;
};

} // namespace SurgicalCore::Registration
