#include "rigid_matrix_solver.hpp"

#include <cmath>
#include <algorithm>
#include <iostream>

namespace SurgicalCore::Registration {

RigidTransform RigidMatrixSolver::solve_rigid_transform(
    const std::vector<Point3D>& source_points,
    const std::vector<Point3D>& target_points) {
    RigidTransform result;
    if (source_points.size() != target_points.size() || source_points.size() < 3) {
        return result;
    }

    const size_t N = source_points.size();

    // 1. Centroids
    Point3D mu_src{0.0f, 0.0f, 0.0f};
    Point3D mu_tgt{0.0f, 0.0f, 0.0f};
    for (size_t i = 0; i < N; ++i) {
        mu_src = mu_src + source_points[i];
        mu_tgt = mu_tgt + target_points[i];
    }
    mu_src = mu_src / static_cast<float>(N);
    mu_tgt = mu_tgt / static_cast<float>(N);

    // 2. Cross-covariance matrix M = sum( (source_i - mu_src) * (target_i - mu_tgt)^T )
    float M[3][3] = {{0.0f}};
    for (size_t i = 0; i < N; ++i) {
        Point3D s = source_points[i] - mu_src;
        Point3D t = target_points[i] - mu_tgt;

        M[0][0] += s.x * t.x; M[0][1] += s.x * t.y; M[0][2] += s.x * t.z;
        M[1][0] += s.y * t.x; M[1][1] += s.y * t.y; M[1][2] += s.y * t.z;
        M[2][0] += s.z * t.x; M[2][1] += s.z * t.y; M[2][2] += s.z * t.z;
    }

    // 3. Horn's Method: 4x4 symmetric matrix N
    float A12 = M[0][1] - M[1][0];
    float A23 = M[1][2] - M[2][1];
    float A31 = M[2][0] - M[0][2];
    float trM = M[0][0] + M[1][1] + M[2][2];

    float N_mat[4][4] = {
        {trM,                 A23,                 A31,                 A12},
        {A23,  2.0f * M[0][0] - trM, M[0][1] + M[1][0],   M[2][0] + M[0][2]},
        {A31,  M[0][1] + M[1][0],   2.0f * M[1][1] - trM, M[1][2] + M[2][1]},
        {A12,  M[2][0] + M[0][2],   M[1][2] + M[2][1],   2.0f * M[2][2] - trM}
    };

    // 4. Jacobi Eigenvalue Solver to find maximum eigenvalue and eigenvector of N_mat
    float V[4][4] = {
        {1.0f, 0.0f, 0.0f, 0.0f},
        {0.0f, 1.0f, 0.0f, 0.0f},
        {0.0f, 0.0f, 1.0f, 0.0f},
        {0.0f, 0.0f, 0.0f, 1.0f}
    };
    float A[4][4];
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c)
            A[r][c] = N_mat[r][c];

    for (int sweep = 0; sweep < 20; ++sweep) {
        for (int p = 0; p < 4; ++p) {
            for (int q_idx = p + 1; q_idx < 4; ++q_idx) {
                if (std::abs(A[p][q_idx]) < 1e-7f) continue;
                float th = 0.5f * (A[q_idx][q_idx] - A[p][p]) / A[p][q_idx];
                float t = 1.0f / (std::abs(th) + std::sqrt(1.0f + th * th));
                if (th < 0.0f) t = -t;
                float c = 1.0f / std::sqrt(1.0f + t * t);
                float s = t * c;

                float App = A[p][p];
                float Aqq = A[q_idx][q_idx];
                float Apq = A[p][q_idx];

                A[p][p] = c * c * App - 2.0f * s * c * Apq + s * s * Aqq;
                A[q_idx][q_idx] = s * s * App + 2.0f * s * c * Apq + c * c * Aqq;
                A[p][q_idx] = 0.0f;
                A[q_idx][p] = 0.0f;

                for (int i = 0; i < 4; ++i) {
                    if (i != p && i != q_idx) {
                        float Aip = A[i][p];
                        float Aiq = A[i][q_idx];
                        A[i][p] = c * Aip - s * Aiq;
                        A[p][i] = A[i][p];
                        A[i][q_idx] = s * Aip + c * Aiq;
                        A[q_idx][i] = A[i][q_idx];
                    }
                    float Vip = V[i][p];
                    float Viq = V[i][q_idx];
                    V[i][p] = c * Vip - s * Viq;
                    V[i][q_idx] = s * Vip + c * Viq;
                }
            }
        }
    }

    int max_idx = 0;
    float max_eig = A[0][0];
    for (int i = 1; i < 4; ++i) {
        if (A[i][i] > max_eig) {
            max_eig = A[i][i];
            max_idx = i;
        }
    }

    float qw = V[0][max_idx], qx = V[1][max_idx], qy = V[2][max_idx], qz = V[3][max_idx];

    // 5. Build 3x3 Rotation Matrix R
    float R[3][3];
    R[0][0] = qw * qw + qx * qx - qy * qy - qz * qz;
    R[0][1] = 2.0f * (qx * qy - qw * qz);
    R[0][2] = 2.0f * (qx * qz + qw * qy);

    R[1][0] = 2.0f * (qx * qy + qw * qz);
    R[1][1] = qw * qw - qx * qx + qy * qy - qz * qz;
    R[1][2] = 2.0f * (qy * qz - qw * qx);

    R[2][0] = 2.0f * (qx * qz - qw * qy);
    R[2][1] = 2.0f * (qy * qz + qw * qx);
    R[2][2] = qw * qw - qx * qx - qy * qy + qz * qz;

    // 6. Translation t = mu_tgt - R * mu_src
    float tx = mu_tgt.x - (R[0][0] * mu_src.x + R[0][1] * mu_src.y + R[0][2] * mu_src.z);
    float ty = mu_tgt.y - (R[1][0] * mu_src.x + R[1][1] * mu_src.y + R[1][2] * mu_src.z);
    float tz = mu_tgt.z - (R[2][0] * mu_src.x + R[2][1] * mu_src.y + R[2][2] * mu_src.z);

    // 7. Compose 4x4 matrix
    Matrix4x4f mat;
    mat.m[0] = R[0][0]; mat.m[1] = R[0][1]; mat.m[2] = R[0][2]; mat.m[3] = tx;
    mat.m[4] = R[1][0]; mat.m[5] = R[1][1]; mat.m[6] = R[1][2]; mat.m[7] = ty;
    mat.m[8] = R[2][0]; mat.m[9] = R[2][1]; mat.m[10] = R[2][2]; mat.m[11] = tz;
    mat.m[12] = 0.0f;   mat.m[13] = 0.0f;   mat.m[14] = 0.0f;    mat.m[15] = 1.0f;

    // 8. Compute Residual RMSE in micrometers
    float sum_sq_err = 0.0f;
    for (size_t i = 0; i < N; ++i) {
        Point3D transformed = mat.transform_point(source_points[i]);
        float d = transformed.distance_to(target_points[i]);
        sum_sq_err += d * d;
    }
    float rmse_mm = std::sqrt(sum_sq_err / static_cast<float>(N));
    float rmse_um = rmse_mm * 1000.0f; // mm to um

    result.matrix = mat;
    result.scale = 1.0f;
    result.residual_rmse_um = rmse_um;
    result.valid = (rmse_um < 500.0f);

    return result;
}

} // namespace SurgicalCore::Registration
