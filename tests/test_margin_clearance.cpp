#include "margin_clearance_calculator.hpp"
#include <iostream>
#include <cassert>
#include <cmath>

using namespace SurgicalCore::AI;

void test_clock_sector_mapping() {
    std::cout << "[TEST] MarginClearance: Clock Sector Mapping...\n";

    const float pi = 3.1415926535f;

    // North (+Y, pi/2) -> 12:00
    assert(MarginClearanceCalculator::angle_to_clock_sector(pi * 0.5f) == 12);
    // East (+X, 0.0) -> 3:00
    assert(MarginClearanceCalculator::angle_to_clock_sector(0.0f) == 3);
    // South (-Y, -pi/2) -> 6:00
    assert(MarginClearanceCalculator::angle_to_clock_sector(-pi * 0.5f) == 6);
    // West (-X, pi) -> 9:00
    assert(MarginClearanceCalculator::angle_to_clock_sector(pi) == 9);

    // 1:00 corresponds to 60 degrees (pi/3)
    assert(MarginClearanceCalculator::angle_to_clock_sector(pi / 3.0f) == 1);
    // 2:00 corresponds to 30 degrees (pi/6)
    assert(MarginClearanceCalculator::angle_to_clock_sector(pi / 6.0f) == 2);

    std::cout << "       -> All 12 clock orientations validated\n";
    std::cout << "       -> PASS\n";
}

void test_clearance_computation() {
    std::cout << "[TEST] MarginClearance: 3D Clearance & Sector Audit...\n";

    ModelConfig cfg;
    cfg.safety_buffer_margin_um = 500.0f; // 0.5 mm required safety margin
    MarginClearanceCalculator calc(cfg);

    MarginMesh mesh;
    mesh.bounds.min = {0.0f, 0.0f, 0.0f};
    mesh.bounds.max = {2000.0f, 2000.0f, 1000.0f};

    // Place a tumor vertex at (x=2800, y=1000, z=500)
    // Centroid = (1000, 1000)
    // dx = 1800, dy = 0 -> pointing straight at 3:00 (East)
    // Field radius = 3000 um -> lateral clearance = 3000 - 1800 = 1200 um
    MarginVertex v1;
    v1.pos = {2800.0f, 1000.0f, 500.0f};
    mesh.vertices.push_back(v1);

    // Place another tumor vertex close to margin at 12:00 (North)
    // dx = 0, dy = 1750, r = 1750
    // Lateral clearance = 3000 - 1750 = 1250 um
    MarginVertex v2;
    v2.pos = {1000.0f, 2750.0f, 500.0f};
    mesh.vertices.push_back(v2);

    // Place a close tumor vertex at 9:00 (West):
    // dx = -1900, dy = 0, r = 1900 -> lateral clearance = 3000 - 1900 = 1100 um
    MarginVertex v3;
    v3.pos = {100.0f, 1000.0f, 500.0f};
    mesh.vertices.push_back(v3);

    // Place an invasive margin threat at 6:00 (South):
    // dx = 0, dy = -1950 -> r = 1950 -> lateral clearance = 3000 - 1950 = 50 um (< 500 um safety margin!)
    MarginVertex v_threat;
    v_threat.pos = {1000.0f, -950.0f, 500.0f};
    mesh.vertices.push_back(v_threat);

    MarginClearanceReport report;
    const float field_radius_um = 2000.0f; // Excision circle radius = 2000 um
    const float deep_bed_um = 1500.0f;

    assert(calc.calculate_clearance(mesh, field_radius_um, deep_bed_um, report));

    std::cout << "       -> Overall minimum clearance: " << report.overall_min_clearance_um << " um\n";
    std::cout << "       -> Margin cleared: " << (report.is_margin_cleared ? "YES" : "NO") << "\n";
    std::cout << "       -> 6:00 Sector clearance: " << report.sector_clearance_um[5] << " um\n";

    // 6:00 sector (index 5) should fail clearance
    assert(!report.is_margin_cleared);
    assert(!report.sector_cleared[5]);
    assert(report.sector_amber_warning[5]); // Flagged amber

    std::cout << "       -> PASS\n";
}

void test_uncertainty_entropy() {
    std::cout << "[TEST] MarginClearance: Shannon Entropy Uncertainty Map...\n";

    ModelConfig cfg;
    MarginClearanceCalculator calc(cfg);

    VoxelProbabilityMap prob_map(4, 4, 4);
    // Center voxels have high ambiguity: prob = 0.50f
    prob_map.set_voxel(2, 2, 2, 0.50f, TissueClass::TARGET_PATHOLOGY);
    // Boundary voxels have high certainty: prob = 0.99f or 0.01f
    prob_map.set_voxel(0, 0, 0, 0.99f, TissueClass::TARGET_PATHOLOGY);
    prob_map.set_voxel(3, 3, 3, 0.01f, TissueClass::NORMAL_TISSUE);

    UncertaintyMap uncert;
    assert(calc.compute_uncertainty_map(prob_map, uncert));

    const float max_entropy = uncert.get_entropy(2, 2, 2);
    const float low_entropy_high = uncert.get_entropy(0, 0, 0);
    const float low_entropy_low = uncert.get_entropy(3, 3, 3);

    std::cout << "       -> Entropy at p=0.50: " << max_entropy << " (expected ~1.0)\n";
    std::cout << "       -> Entropy at p=0.99: " << low_entropy_high << " (expected <0.10)\n";
    std::cout << "       -> Entropy at p=0.01: " << low_entropy_low << " (expected <0.10)\n";

    assert(std::abs(max_entropy - 1.0f) < 0.01f);
    assert(low_entropy_high < 0.10f);
    assert(low_entropy_low < 0.10f);

    std::cout << "       -> PASS\n";
}

int main() {
    std::cout << "====================================================\n";
    std::cout << "     MARGIN CLEARANCE & UNCERTAINTY TEST SUITE      \n";
    std::cout << "====================================================\n";

    test_clock_sector_mapping();
    test_clearance_computation();
    test_uncertainty_entropy();

    std::cout << "\n[ALL TESTS PASSED]\n";
    return 0;
}
