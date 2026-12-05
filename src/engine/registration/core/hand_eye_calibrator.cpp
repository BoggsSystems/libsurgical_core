#include "hand_eye_calibrator.hpp"
#include "rigid_matrix_solver.hpp"

#include <cmath>
#include <algorithm>
#include <iostream>

namespace SurgicalCore::Registration {

namespace {

// Extracts rotation vector (angle * axis) from 3x3 rotation matrix (m[0..15] of Matrix4x4f)
Point3D extract_rotation_vector(const Matrix4x4f& mat) {
    const float trace = mat.m[0] + mat.m[5] + mat.m[10];
    const float cos_theta = std::clamp((trace - 1.0f) * 0.5f, -1.0f, 1.0f);
    const float theta = std::acos(cos_theta);

    if (std::abs(theta) < 1e-4f) {
        return Point3D{0.0f, 0.0f, 0.0f};
    }

    const float sin_theta = std::sin(theta);
    if (std::abs(sin_theta) < 1e-4f) {
        // 180 degree rotation edge case
        float rx = std::sqrt(std::max(0.0f, (mat.m[0] + 1.0f) * 0.5f));
        float ry = std::sqrt(std::max(0.0f, (mat.m[5] + 1.0f) * 0.5f));
        float rz = std::sqrt(std::max(0.0f, (mat.m[10] + 1.0f) * 0.5f));
        return Point3D{rx * theta, ry * theta, rz * theta};
    }

    const float s = theta / (2.0f * sin_theta);
    return Point3D{
        (mat.m[9] - mat.m[6]) * s,
        (mat.m[2] - mat.m[8]) * s,
        (mat.m[4] - mat.m[1]) * s
    };
}

// Inverts a 3x3 symmetric matrix
bool invert_3x3(const float A[3][3], float inv[3][3]) {
    const float det = A[0][0] * (A[1][1] * A[2][2] - A[1][2] * A[2][1]) -
                      A[0][1] * (A[1][0] * A[2][2] - A[1][2] * A[2][0]) +
                      A[0][2] * (A[1][0] * A[2][1] - A[1][1] * A[2][0]);

    if (std::abs(det) < 1e-7f) {
        return false;
    }

    const float inv_det = 1.0f / det;
    inv[0][0] = (A[1][1] * A[2][2] - A[1][2] * A[2][1]) * inv_det;
    inv[0][1] = (A[0][2] * A[2][1] - A[0][1] * A[2][2]) * inv_det;
    inv[0][2] = (A[0][1] * A[1][2] - A[0][2] * A[1][1]) * inv_det;

    inv[1][0] = (A[1][2] * A[2][0] - A[1][0] * A[2][2]) * inv_det;
    inv[1][1] = (A[0][0] * A[2][2] - A[0][2] * A[2][0]) * inv_det;
    inv[1][2] = (A[0][2] * A[1][0] - A[0][0] * A[1][2]) * inv_det;

    inv[2][0] = (A[1][0] * A[2][1] - A[1][1] * A[2][0]) * inv_det;
    inv[2][1] = (A[0][1] * A[2][0] - A[0][0] * A[2][1]) * inv_det;
    inv[2][2] = (A[0][0] * A[1][1] - A[0][1] * A[1][0]) * inv_det;
    return true;
}

} // namespace

HandEyeCalibrationResult HandEyeCalibrator::solve_hand_eye(
    const std::vector<Matrix4x4f>& A_motions,
    const std::vector<Matrix4x4f>& B_motions) const {
    HandEyeCalibrationResult result;
    if (A_motions.size() != B_motions.size() || A_motions.size() < 2) {
        return result;
    }

    const size_t N = A_motions.size();

    // 1. Solve Rotation Rx: R_A * Rx = Rx * R_B
    // The rotation vectors of A and B are related by: rot_A = Rx * rot_B
    std::vector<Point3D> src_vecs; // B vectors
    std::vector<Point3D> tgt_vecs; // A vectors

    for (size_t i = 0; i < N; ++i) {
        Point3D rA = extract_rotation_vector(A_motions[i]);
        Point3D rB = extract_rotation_vector(B_motions[i]);
        if (rA.distance_to(Point3D{0, 0, 0}) > 1e-3f && rB.distance_to(Point3D{0, 0, 0}) > 1e-3f) {
            tgt_vecs.push_back(rA);
            src_vecs.push_back(rB);
        }
    }

    if (src_vecs.size() < 2) {
        // Fallback: not enough rotational diversity, assume identity rotation
        result.X = Matrix4x4f::identity();
    } else {
        // Add cross products to enforce 3D chirality
        if (src_vecs.size() >= 2) {
            Point3D cpA{
                tgt_vecs[0].y * tgt_vecs[1].z - tgt_vecs[0].z * tgt_vecs[1].y,
                tgt_vecs[0].z * tgt_vecs[1].x - tgt_vecs[0].x * tgt_vecs[1].z,
                tgt_vecs[0].x * tgt_vecs[1].y - tgt_vecs[0].y * tgt_vecs[1].x
            };
            Point3D cpB{
                src_vecs[0].y * src_vecs[1].z - src_vecs[0].z * src_vecs[1].y,
                src_vecs[0].z * src_vecs[1].x - src_vecs[0].x * src_vecs[1].z,
                src_vecs[0].x * src_vecs[1].y - src_vecs[0].y * src_vecs[1].x
            };
            tgt_vecs.push_back(cpA);
            src_vecs.push_back(cpB);
        }

        RigidMatrixSolver solver;
        RigidTransform rx_fit = solver.solve_rigid_transform(src_vecs, tgt_vecs);
        result.X = rx_fit.matrix;
    }

    // 2. Solve Translation tx: (R_A - I) * tx = Rx * t_B - t_A
    // Set up normal equations: (C^T * C) * tx = C^T * d
    float AtA[3][3] = {{0.0f}};
    float Atb[3] = {0.0f};

    for (size_t i = 0; i < N; ++i) {
        // C_i = R_A - I
        float C[3][3];
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
                C[r][c] = A_motions[i].m[r * 4 + c] - (r == c ? 1.0f : 0.0f);
            }
        }

        // d_i = Rx * t_B - t_A
        Point3D tB{B_motions[i].m[3], B_motions[i].m[7], B_motions[i].m[11]};
        Point3D tA{A_motions[i].m[3], A_motions[i].m[7], A_motions[i].m[11]};

        Point3D Rx_tB{
            result.X.m[0] * tB.x + result.X.m[1] * tB.y + result.X.m[2] * tB.z,
            result.X.m[4] * tB.x + result.X.m[5] * tB.y + result.X.m[6] * tB.z,
            result.X.m[8] * tB.x + result.X.m[9] * tB.y + result.X.m[10] * tB.z
        };

        float d[3] = {Rx_tB.x - tA.x, Rx_tB.y - tA.y, Rx_tB.z - tA.z};

        // Accumulate C^T * C and C^T * d
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
                for (int k = 0; k < 3; ++k) {
                    AtA[r][c] += C[k][r] * C[k][c];
                }
            }
            for (int k = 0; k < 3; ++k) {
                Atb[r] += C[k][r] * d[k];
            }
        }
    }

    float invAtA[3][3];
    if (invert_3x3(AtA, invAtA)) {
        result.X.m[3] = invAtA[0][0] * Atb[0] + invAtA[0][1] * Atb[1] + invAtA[0][2] * Atb[2];
        result.X.m[7] = invAtA[1][0] * Atb[0] + invAtA[1][1] * Atb[1] + invAtA[1][2] * Atb[2];
        result.X.m[11] = invAtA[2][0] * Atb[0] + invAtA[2][1] * Atb[1] + invAtA[2][2] * Atb[2];
        result.converged = true;
    } else {
        // Translation fallback (centroid distance)
        result.X.m[3] = 0.0f;
        result.X.m[7] = 0.0f;
        result.X.m[11] = 0.0f;
        result.converged = false;
    }

    // Compute residual consistency error across all pairs
    float total_err = 0.0f;
    for (size_t i = 0; i < N; ++i) {
        total_err += compute_consistency_error(A_motions[i], B_motions[i], result.X);
    }
    result.translation_error_mm = total_err / static_cast<float>(N);

    return result;
}

float HandEyeCalibrator::compute_consistency_error(
    const Matrix4x4f& A,
    const Matrix4x4f& B,
    const Matrix4x4f& X) const {
    // Frobenius norm of (A * X - X * B)
    Matrix4x4f AX = A * X;
    Matrix4x4f XB = X * B;

    float sum_sq = 0.0f;
    for (size_t i = 0; i < 16; ++i) {
        float diff = AX.m[i] - XB.m[i];
        sum_sq += diff * diff;
    }
    return std::sqrt(sum_sq);
}

} // namespace SurgicalCore::Registration
