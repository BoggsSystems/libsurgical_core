#include "tissue_composer.hpp"
#include "wave_optics.hpp"
#include "noise_model.hpp"

#include <iostream>
#include <fstream>
#include <string>
#include <filesystem>
#include <chrono>

namespace fs = std::filesystem;
using namespace SurgicalCore::Simulation;

void print_usage(const char* prog) {
    std::cout << "Usage: " << prog << " [options]\n"
              << "Options:\n"
              << "  --width <N>          Width in voxels (default: 512)\n"
              << "  --height <N>         Height in voxels (default: 512)\n"
              << "  --depth <N>          Depth in voxels (default: 256)\n"
              << "  --tumor <type>       Tumor type: none, nodular, infiltrative, invasive, superficial (default: infiltrative)\n"
              << "  --output <dir>       Output directory for binary files (default: ./sim_output)\n"
              << "  --b_scans <count>    Number of 2D B-scans to simulate (default: 4)\n"
              << "  --help               Display this help message\n";
}

int main(int argc, char* argv[]) {
    PhantomRecipe recipe;
    std::string tumor_str = "infiltrative";
    std::string output_dir = "./sim_output";
    uint32_t b_scan_count = 4;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--help" || arg == "-h") {
            print_usage(argv[0]);
            return 0;
        } else if (arg == "--width" && i + 1 < argc) {
            recipe.width_voxels = std::stoul(argv[++i]);
        } else if (arg == "--height" && i + 1 < argc) {
            recipe.height_voxels = std::stoul(argv[++i]);
        } else if (arg == "--depth" && i + 1 < argc) {
            recipe.depth_voxels = std::stoul(argv[++i]);
        } else if (arg == "--tumor" && i + 1 < argc) {
            tumor_str = argv[++i];
        } else if (arg == "--output" && i + 1 < argc) {
            output_dir = argv[++i];
        } else if (arg == "--b_scans" && i + 1 < argc) {
            b_scan_count = std::stoul(argv[++i]);
        }
    }

    if (tumor_str == "none") recipe.tumor_type = TumorType::NONE;
    else if (tumor_str == "nodular") recipe.tumor_type = TumorType::SOLID_NODULAR;
    else if (tumor_str == "infiltrative") recipe.tumor_type = TumorType::INFILTRATIVE_STRANDS;
    else if (tumor_str == "invasive") recipe.tumor_type = TumorType::INVASIVE_NESTS;
    else if (tumor_str == "superficial") recipe.tumor_type = TumorType::SUPERFICIAL_SPREAD;
    else {
        std::cerr << "Unknown tumor type: " << tumor_str << "\n";
        return 1;
    }

    std::cout << "========================================================\n"
              << " SurgicalCore: Synthetic Optical Tissue Simulator (v0.1)\n"
              << "========================================================\n"
              << " Dimensions: " << recipe.width_voxels << " x " << recipe.height_voxels << " x " << recipe.depth_voxels
              << " (pitch: " << recipe.voxel_pitch_um.x << " um)\n"
              << " Tumor Type: " << tumor_str << "\n"
              << " Output Directory: " << output_dir << "\n\n";

    fs::create_directories(output_dir);

    // 1. Generate 3D tissue volume
    auto t_start = std::chrono::high_resolution_clock::now();
    TissueComposer composer;
    std::cout << "==> Procedurally synthesizing 3D layered tissue anatomy and pathology morphology...\n";
    TissueVolume volume = composer.generate_phantom(recipe);
    auto t_phantom = std::chrono::high_resolution_clock::now();
    double phantom_ms = std::chrono::duration<double, std::milli>(t_phantom - t_start).count();
    std::cout << "    [OK] Tissue generated in " << phantom_ms << " ms ("
              << (volume.total_voxels() / 1e6) << " million voxels)\n";

    // Count tumor vs normal voxels
    size_t tumor_voxels = 0;
    const HistologyClass* labels = volume.classifications();
    for (size_t i = 0; i < volume.total_voxels(); ++i) {
        auto cls = labels[i];
        if (cls == HistologyClass::TARGET_NODULAR ||
            cls == HistologyClass::INFILTRATIVE_PATHOLOGY ||
            cls == HistologyClass::INVASIVE_NESTS ||
            cls == HistologyClass::SUPERFICIAL_PATHOLOGY) {
            tumor_voxels++;
        }
    }
    std::cout << "    Tumor Voxel Count: " << tumor_voxels << " ("
              << (100.0 * tumor_voxels / volume.total_voxels()) << "% of volume)\n";

    // 2. Export 3D ground truth labels
    std::string label_file = output_dir + "/ground_truth_labels.bin";
    std::ofstream lf(label_file, std::ios::binary);
    if (lf) {
        lf.write(reinterpret_cast<const char*>(volume.classifications()),
                 volume.total_voxels() * sizeof(HistologyClass));
        std::cout << "==> Saved 3D ground truth segmentation mask: " << label_file << "\n";
    }

    // 3. Optical Wave Simulation & Noise Pipeline
    LCOCTInterferometryEngine optics;
    RealisticDetectorNoise noise_model;

    std::cout << "==> Simulating LC-OCT dual-gating interferograms (B-scans)...\n";
    const uint32_t y_step = (b_scan_count > 1) ? volume.height() / b_scan_count : volume.height() / 2;

    for (uint32_t b = 0; b < b_scan_count; ++b) {
        const uint32_t y_slice = b * y_step;

        // Raw 4-step phase-modulated interferogram
        auto raw_frame = optics.simulate_b_scan(volume, y_slice, 0);
        noise_model.apply_noise(raw_frame);

        std::string raw_path = output_dir + "/raw_interferogram_bscan_" + std::to_string(b) + ".bin";
        std::ofstream rf(raw_path, std::ios::binary);
        if (rf) {
            rf.write(reinterpret_cast<const char*>(raw_frame.pixel_data.data()),
                     raw_frame.pixel_data.size() * sizeof(uint16_t));
        }

        // Direct envelope reconstructed B-scan (logarithmic dB scale)
        auto reconstructed = optics.simulate_reconstructed_b_scan(volume, y_slice);
        std::string recon_path = output_dir + "/reconstructed_bscan_" + std::to_string(b) + ".bin";
        std::ofstream rcf(recon_path, std::ios::binary);
        if (rcf) {
            rcf.write(reinterpret_cast<const char*>(reconstructed.data()),
                     reconstructed.size() * sizeof(float));
        }
    }

    auto t_end = std::chrono::high_resolution_clock::now();
    double total_ms = std::chrono::duration<double, std::milli>(t_end - t_start).count();

    std::cout << "==> Simulation completed successfully in " << total_ms << " ms.\n"
              << "    Artifacts saved to " << output_dir << "/\n";

    return 0;
}
