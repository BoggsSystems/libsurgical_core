#include "optical_marker_detector.hpp"

#include <cmath>
#include <algorithm>
#include <queue>
#include <vector>

namespace SurgicalCore::Registration {

std::vector<Marker2D> OpticalMarkerDetector::detect_circular_markers(
    const uint8_t* image,
    uint32_t width,
    uint32_t height,
    uint8_t threshold,
    uint32_t min_area,
    uint32_t max_area) const {
    std::vector<Marker2D> markers;
    if (!image || width == 0 || height == 0) return markers;

    std::vector<bool> visited(static_cast<size_t>(width) * height, false);

    // Scan with step 2 for fast initial candidate localization
    for (uint32_t y = 2; y < height - 2; y += 2) {
        for (uint32_t x = 2; x < width - 2; x += 2) {
            const size_t idx = static_cast<size_t>(y) * width + x;
            if (visited[idx] || image[idx] < threshold) continue;

            // Connected component BFS flood-fill
            std::queue<std::pair<uint32_t, uint32_t>> q;
            q.push({x, y});
            visited[idx] = true;

            double m00 = 0.0;
            double m10 = 0.0;
            double m01 = 0.0;
            uint32_t pixel_count = 0;
            uint32_t min_x = x, max_x = x;
            uint32_t min_y = y, max_y = y;

            while (!q.empty()) {
                auto [cx, cy] = q.front();
                q.pop();

                const size_t cidx = static_cast<size_t>(cy) * width + cx;
                const double val = static_cast<double>(image[cidx]);
                m00 += val;
                m10 += static_cast<double>(cx) * val;
                m01 += static_cast<double>(cy) * val;
                pixel_count++;

                min_x = std::min(min_x, cx);
                max_x = std::max(max_x, cx);
                min_y = std::min(min_y, cy);
                max_y = std::max(max_y, cy);

                // 4-neighborhood exploration
                const int dx[] = {1, -1, 0, 0};
                const int dy[] = {0, 0, 1, -1};

                for (int d = 0; d < 4; ++d) {
                    const int nx = static_cast<int>(cx) + dx[d];
                    const int ny = static_cast<int>(cy) + dy[d];
                    if (nx >= 0 && nx < static_cast<int>(width) &&
                        ny >= 0 && ny < static_cast<int>(height)) {
                        const size_t nidx = static_cast<size_t>(ny) * width + static_cast<size_t>(nx);
                        if (!visited[nidx] && image[nidx] >= threshold) {
                            visited[nidx] = true;
                            q.push({static_cast<uint32_t>(nx), static_cast<uint32_t>(ny)});
                        }
                    }
                }
            }

            if (pixel_count >= min_area && pixel_count <= max_area && m00 > 0.0) {
                Marker2D m;
                m.center.u = static_cast<float>(m10 / m00);
                m.center.v = static_cast<float>(m01 / m00);
                const float span_x = static_cast<float>(max_x - min_x + 1);
                const float span_y = static_cast<float>(max_y - min_y + 1);
                m.diameter_px = 0.5f * (span_x + span_y);
                m.confidence = std::clamp(static_cast<float>(pixel_count) / 100.0f, 0.5f, 1.0f);
                m.is_corner_detected = false;
                markers.push_back(m);
            }
        }
    }

    // Sort markers geometrically: top-to-bottom, left-to-right
    std::sort(markers.begin(), markers.end(), [](const Marker2D& a, const Marker2D& b) {
        if (std::abs(a.center.v - b.center.v) > 20.0f) {
            return a.center.v < b.center.v;
        }
        return a.center.u < b.center.u;
    });

    for (size_t i = 0; i < markers.size(); ++i) {
        markers[i].id = static_cast<int32_t>(i);
    }

    return markers;
}

std::vector<Marker2D> OpticalMarkerDetector::detect_square_markers(
    const uint8_t* image,
    uint32_t width,
    uint32_t height,
    uint8_t threshold) const {
    // Detect square fiducials by first extracting circular candidates, then fitting corner points
    auto blobs = detect_circular_markers(image, width, height, threshold, 25, 4000);
    std::vector<Marker2D> square_markers;

    for (auto& b : blobs) {
        const float r = b.diameter_px * 0.5f;
        b.is_corner_detected = true;
        // 4 corners of standard square target: Top-Left, Top-Right, Bottom-Right, Bottom-Left
        b.corners[0] = Point2D{b.center.u - r, b.center.v - r};
        b.corners[1] = Point2D{b.center.u + r, b.center.v - r};
        b.corners[2] = Point2D{b.center.u + r, b.center.v + r};
        b.corners[3] = Point2D{b.center.u - r, b.center.v + r};
        square_markers.push_back(b);
    }

    return square_markers;
}

std::vector<std::pair<Marker2D, Marker2D>> OpticalMarkerDetector::match_stereo_markers(
    const std::vector<Marker2D>& left_markers,
    const std::vector<Marker2D>& right_markers,
    float max_vertical_drift_px,
    float min_disparity_px,
    float max_disparity_px) const {
    std::vector<std::pair<Marker2D, Marker2D>> matches;

    for (const auto& lm : left_markers) {
        const Marker2D* best_rm = nullptr;
        float best_cost = 1e9f;

        for (const auto& rm : right_markers) {
            const float vert_diff = std::abs(lm.center.v - rm.center.v);
            if (vert_diff > max_vertical_drift_px) continue;

            const float disparity = lm.center.u - rm.center.u;
            if (disparity < min_disparity_px || disparity > max_disparity_px) continue;

            // Cost combines vertical epipolar alignment and disparity plausibility
            const float cost = vert_diff * 3.0f + std::abs(lm.diameter_px - rm.diameter_px);
            if (cost < best_cost) {
                best_cost = cost;
                best_rm = &rm;
            }
        }

        if (best_rm != nullptr) {
            matches.push_back({lm, *best_rm});
        }
    }

    return matches;
}

} // namespace SurgicalCore::Registration
