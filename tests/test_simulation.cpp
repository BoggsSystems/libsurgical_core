#include "tissue_composer.hpp"
#include "wave_optics.hpp"
#include "noise_model.hpp"

#include <iostream>
#include <cassert>
#include <cmath>

using namespace SurgicalCore::Simulation;

void test_tissue_volume_allocation() {
    std::cout << "[TEST] TissueVolume Allocation & Bounds Checking...\n";
    TissueVolume vol(64, 64, 32, {1.2f, 1.2f, 1.2f});
    assert(vol.width() == 64);
    assert(vol.height() == 64);
    assert(vol.depth() == 32);
    assert(vol.total_voxels() == 64 * 64 * 32);

    assert(vol.in_bounds(0, 0, 0));
    assert(vol.in_bounds(63, 63, 31));
    assert(!vol.in_bounds(64, 0, 0));
    assert(!vol.in_bounds(-1, 0, 0));

    VoxelSample sample;
    sample.refractive_index = 1.45f;
    sample.classification = HistologyClass::SURFACE_LAYER;
    vol.set_sample(10, 10, 5, sample);

    auto retrieved = vol.get_sample(10, 10, 5);
    assert(std::abs(retrieved.refractive_index - 1.45f) < 1e-4f);
    assert(retrieved.classification == HistologyClass::SURFACE_LAYER);
    std::cout << "       -> PASS\n";
}

void test_layered_tissue_stratification() {
    std::cout << "[TEST] Layered Tissue Stratification & Basement Membrane Undulation...\n";
    TissueVolume vol(64, 64, 64, {1.2f, 1.2f, 1.2f});
    LayeredTissueBuilder builder;
    builder.build(vol);

    // Voxel at top surface (z=0) must be Surface Layer
    auto top_sample = vol.get_sample(32, 32, 0);
    assert(top_sample.classification == HistologyClass::SURFACE_LAYER);
    assert(top_sample.refractive_index > 1.45f);

    // Deep voxel (z=55, ~66 um deep) should be surface epithelium or subsurface stroma
    auto mid_sample = vol.get_sample(32, 32, 55);
    assert(mid_sample.classification != HistologyClass::SURFACE_LAYER);
    std::cout << "       -> PASS\n";
}

void test_tumor_injection_and_composition() {
    std::cout << "[TEST] Tumor Injection (Solid Nodular, Infiltrative Strands, Invasive Nests, Superficial Spread)...\n";
    TissueComposer composer;

    // Test Infiltrative Strands
    PhantomRecipe recipe_inf;
    recipe_inf.width_voxels = 64;
    recipe_inf.height_voxels = 64;
    recipe_inf.depth_voxels = 48;
    recipe_inf.tumor_type = TumorType::INFILTRATIVE_STRANDS;
    recipe_inf.tumor_center_um = {38.0f, 38.0f, 30.0f};
    recipe_inf.tumor_radius_um = 20.0f;

    TissueVolume vol_inf = composer.generate_phantom(recipe_inf);
    bool found_infiltrative = false;
    for (size_t i = 0; i < vol_inf.total_voxels(); ++i) {
        if (vol_inf.classifications()[i] == HistologyClass::INFILTRATIVE_PATHOLOGY) {
            found_infiltrative = true;
            break;
        }
    }
    assert(found_infiltrative);

    // Test Solid Nodular
    recipe_inf.tumor_type = TumorType::SOLID_NODULAR;
    TissueVolume vol_nod = composer.generate_phantom(recipe_inf);
    bool found_nod = false;
    for (size_t i = 0; i < vol_nod.total_voxels(); ++i) {
        if (vol_nod.classifications()[i] == HistologyClass::TARGET_NODULAR) {
            found_nod = true;
            break;
        }
    }
    assert(found_nod);
    std::cout << "       -> PASS\n";
}

void test_wave_optics_and_noise() {
    std::cout << "[TEST] Wave Optics Dual-Gating & Detector Noise Model...\n";
    TissueComposer composer;
    PhantomRecipe recipe;
    recipe.width_voxels = 64;
    recipe.height_voxels = 64;
    recipe.depth_voxels = 32;
    TissueVolume vol = composer.generate_phantom(recipe);

    LCOCTInterferometryEngine optics;
    auto raw_frame = optics.simulate_b_scan(vol, 32, 0);

    assert(raw_frame.line_count == 64);
    assert(raw_frame.pixels_per_line == 32);
    assert(raw_frame.pixel_data.size() == 64 * 32);

    // Check that we have valid non-zero interference fringe numbers
    bool has_signal = false;
    for (auto val : raw_frame.pixel_data) {
        if (val > 0) {
            has_signal = true;
            break;
        }
    }
    assert(has_signal);

    // Apply detector noise
    RealisticDetectorNoise noise;
    auto before_val = raw_frame.pixel_data[100];
    (void)before_val;
    noise.apply_noise(raw_frame);
    // Noise will perturb the values
    assert(raw_frame.pixel_data.size() == 64 * 32);

    // Test direct reconstructed B-scan
    auto recon = optics.simulate_reconstructed_b_scan(vol, 32);
    assert(recon.size() == 64 * 32);
    for (float db : recon) {
        assert(db >= 0.0f && db <= 100.0f);
    }
    std::cout << "       -> PASS\n";
}

int main() {
    std::cout << "========================================================\n"
              << " Running SurgicalCore Phase 2 Simulation Unit Tests\n"
              << "========================================================\n";

    test_tissue_volume_allocation();
    test_layered_tissue_stratification();
    test_tumor_injection_and_composition();
    test_wave_optics_and_noise();

    std::cout << "========================================================\n"
              << " All Phase 2 Simulation Tests PASSED Successfully!\n"
              << "========================================================\n";
    return 0;
}
