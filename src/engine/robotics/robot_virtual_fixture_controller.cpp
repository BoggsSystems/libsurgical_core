#include "surgical_core/robotics/robot_virtual_fixture_controller.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace SurgicalCore::Robotics {

namespace {

SurgicalCore::Registration::Matrix4x4f dh_transform(
    float a_mm,
    float d_mm,
    float alpha_rad,
    float theta_rad) noexcept
{
    const float ct = std::cos(theta_rad);
    const float st = std::sin(theta_rad);
    const float ca = std::cos(alpha_rad);
    const float sa = std::sin(alpha_rad);

    SurgicalCore::Registration::Matrix4x4f T;
    T.m = {
        ct, -st * ca,  st * sa, a_mm * ct,
        st,  ct * ca, -ct * sa, a_mm * st,
        0.0f,    sa,      ca,      d_mm,
        0.0f,   0.0f,    0.0f,     1.0f
    };
    return T;
}

inline SurgicalCore::Registration::Vector3D cross_vec(
    const SurgicalCore::Registration::Vector3D& a,
    const SurgicalCore::Registration::Vector3D& b) noexcept
{
    return {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    };
}

inline float dot_vec(
    const SurgicalCore::Registration::Vector3D& a,
    const SurgicalCore::Registration::Vector3D& b) noexcept
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

/// Cholesky factorization A = L * L^T for 6x6 symmetric positive-definite matrix.
bool cholesky_6x6(const double A[6][6], double L[6][6]) noexcept {
    for (int i = 0; i < 6; ++i) {
        for (int j = 0; j < 6; ++j) {
            L[i][j] = 0.0;
        }
    }
    for (int i = 0; i < 6; ++i) {
        for (int j = 0; j <= i; ++j) {
            double sum = A[i][j];
            for (int k = 0; k < j; ++k) {
                sum -= L[i][k] * L[j][k];
            }
            if (i == j) {
                if (sum <= 1e-18) {
                    return false;
                }
                L[i][j] = std::sqrt(sum);
            } else {
                L[i][j] = sum / L[j][j];
            }
        }
    }
    return true;
}

void solve_cholesky_6x6(const double L[6][6], const double b[6], double x[6]) noexcept {
    double y[6] = {0};
    for (int i = 0; i < 6; ++i) {
        double sum = b[i];
        for (int k = 0; k < i; ++k) {
            sum -= L[i][k] * y[k];
        }
        y[i] = sum / L[i][i];
    }
    for (int i = 5; i >= 0; --i) {
        double sum = y[i];
        for (int k = i + 1; k < 6; ++k) {
            sum -= L[k][i] * x[k];
        }
        x[i] = sum / L[i][i];
    }
}

/// Computes determinant of 6x6 SPD matrix via Cholesky diagonal product squared.
double det_spd_6x6(const double A[6][6]) noexcept {
    double L[6][6];
    if (!cholesky_6x6(A, L)) {
        return 0.0;
    }
    double diag_prod = 1.0;
    for (int i = 0; i < 6; ++i) {
        diag_prod *= L[i][i];
    }
    return diag_prod * diag_prod;
}

} // namespace

// =============================================================================
// SerialRobotModel
// =============================================================================

SerialRobotModel::SerialRobotModel(std::vector<DhLink> links)
    : links_(std::move(links)) {}

SerialRobotModel SerialRobotModel::make_6dof_surgical_arm() {
    constexpr float kHalfPi = 1.57079632679f;
    return SerialRobotModel({
        {   0.0f, 150.0f,  kHalfPi, 0.0f, -3.14f, 3.14f},
        { 260.0f,   0.0f,     0.0f, 0.0f, -2.50f, 2.50f},
        { 220.0f,   0.0f,     0.0f, 0.0f, -2.50f, 2.50f},
        {   0.0f,  90.0f,  kHalfPi, 0.0f, -3.14f, 3.14f},
        {   0.0f,  90.0f, -kHalfPi, 0.0f, -2.80f, 2.80f},
        {   0.0f,  75.0f,     0.0f, 0.0f, -3.14f, 3.14f}
    });
}

SerialRobotModel SerialRobotModel::make_7dof_surgical_arm() {
    constexpr float kHalfPi = 1.57079632679f;
    return SerialRobotModel({
        {   0.0f, 150.0f,  kHalfPi, 0.0f, -3.14f, 3.14f},
        {   0.0f,   0.0f, -kHalfPi, 0.0f, -2.20f, 2.20f},
        {   0.0f, 240.0f,  kHalfPi, 0.0f, -3.14f, 3.14f},
        {   0.0f,   0.0f, -kHalfPi, 0.0f, -2.30f, 2.30f},
        {   0.0f, 220.0f,  kHalfPi, 0.0f, -3.14f, 3.14f},
        {   0.0f,   0.0f, -kHalfPi, 0.0f, -2.40f, 2.40f},
        {   0.0f,  85.0f,     0.0f, 0.0f, -3.14f, 3.14f}
    });
}

SurgicalCore::Registration::Matrix4x4f SerialRobotModel::forward_kinematics(
    const std::vector<float>& q_rad,
    std::vector<SurgicalCore::Registration::Matrix4x4f>* out_joint_frames) const
{
    using SurgicalCore::Registration::Matrix4x4f;
    Matrix4x4f T = Matrix4x4f::identity();
    if (out_joint_frames) {
        out_joint_frames->clear();
        out_joint_frames->reserve(links_.size());
    }

    const size_t n = std::min(links_.size(), q_rad.size());
    for (size_t i = 0; i < n; ++i) {
        if (out_joint_frames) {
            out_joint_frames->push_back(T);
        }
        const auto& l = links_[i];
        T = T * dh_transform(l.a_mm, l.d_mm, l.alpha_rad, q_rad[i] + l.theta_offset_rad);
    }
    return T;
}

std::vector<float> SerialRobotModel::compute_jacobian(const std::vector<float>& q_rad) const {
    const size_t n = links_.size();
    std::vector<float> J(6 * n, 0.0f);
    if (q_rad.size() < n || n == 0) {
        return J;
    }

    std::vector<SurgicalCore::Registration::Matrix4x4f> frames;
    const auto T_ee = forward_kinematics(q_rad, &frames);
    const SurgicalCore::Registration::Point3D p_ee{T_ee.m[3], T_ee.m[7], T_ee.m[11]};

    for (size_t i = 0; i < n; ++i) {
        const auto& Ti = frames[i];
        const SurgicalCore::Registration::Point3D p_i{Ti.m[3], Ti.m[7], Ti.m[11]};
        const SurgicalCore::Registration::Vector3D z_i{Ti.m[2], Ti.m[6], Ti.m[10]};
        const auto v_lin = cross_vec(z_i, p_ee - p_i);

        J[0 * n + i] = v_lin.x;
        J[1 * n + i] = v_lin.y;
        J[2 * n + i] = v_lin.z;
        J[3 * n + i] = z_i.x;
        J[4 * n + i] = z_i.y;
        J[5 * n + i] = z_i.z;
    }
    return J;
}

float SerialRobotModel::compute_manipulability(const std::vector<float>& jacobian_6xn, size_t n) {
    if (n == 0 || jacobian_6xn.size() < 6 * n) {
        return 0.0f;
    }
    // Scale linear rows from mm to meters so linear and angular units are balanced
    double JJT[6][6] = {{0}};
    for (int r = 0; r < 6; ++r) {
        const double sr = (r < 3) ? 0.001 : 1.0;
        for (int c = r; c < 6; ++c) {
            const double sc = (c < 3) ? 0.001 : 1.0;
            double sum = 0.0;
            for (size_t k = 0; k < n; ++k) {
                sum += (static_cast<double>(jacobian_6xn[static_cast<size_t>(r) * n + k]) * sr) *
                       (static_cast<double>(jacobian_6xn[static_cast<size_t>(c) * n + k]) * sc);
            }
            JJT[r][c] = sum;
            JJT[c][r] = sum;
        }
    }
    const double det = det_spd_6x6(JJT);
    return (det > 0.0) ? static_cast<float>(std::sqrt(det)) : 0.0f;
}

// =============================================================================
// SdfGrid3D
// =============================================================================

SdfGrid3D::SdfGrid3D(
    uint32_t dim_x,
    uint32_t dim_y,
    uint32_t dim_z,
    float voxel_spacing_mm,
    SurgicalCore::Registration::Point3D origin_mm,
    std::vector<float> distances_mm)
    : dim_x_(dim_x)
    , dim_y_(dim_y)
    , dim_z_(dim_z)
    , voxel_spacing_mm_(voxel_spacing_mm > 1e-4f ? voxel_spacing_mm : 1.0f)
    , origin_mm_(origin_mm)
    , data_(std::move(distances_mm)) {}

SdfGrid3D SdfGrid3D::make_sphere_obstacle(
    uint32_t dim_x,
    uint32_t dim_y,
    uint32_t dim_z,
    float voxel_spacing_mm,
    SurgicalCore::Registration::Point3D origin_mm,
    SurgicalCore::Registration::Point3D obstacle_center_mm,
    float obstacle_radius_mm)
{
    std::vector<float> vals(static_cast<size_t>(dim_x) * dim_y * dim_z, 0.0f);
    for (uint32_t z = 0; z < dim_z; ++z) {
        for (uint32_t y = 0; y < dim_y; ++y) {
            for (uint32_t x = 0; x < dim_x; ++x) {
                const SurgicalCore::Registration::Point3D p{
                    origin_mm.x + static_cast<float>(x) * voxel_spacing_mm,
                    origin_mm.y + static_cast<float>(y) * voxel_spacing_mm,
                    origin_mm.z + static_cast<float>(z) * voxel_spacing_mm
                };
                const size_t idx = (static_cast<size_t>(z) * dim_y + y) * dim_x + x;
                vals[idx] = p.distance_to(obstacle_center_mm) - obstacle_radius_mm;
            }
        }
    }
    return SdfGrid3D(dim_x, dim_y, dim_z, voxel_spacing_mm, origin_mm, std::move(vals));
}

float SdfGrid3D::sample_trilinear(float x_mm, float y_mm, float z_mm, bool& in_bounds) const noexcept {
    if (dim_x_ < 2 || dim_y_ < 2 || dim_z_ < 2 ||
        data_.size() < static_cast<size_t>(dim_x_) * dim_y_ * dim_z_) {
        in_bounds = false;
        return 100.0f;
    }

    const float gx = (x_mm - origin_mm_.x) / voxel_spacing_mm_;
    const float gy = (y_mm - origin_mm_.y) / voxel_spacing_mm_;
    const float gz = (z_mm - origin_mm_.z) / voxel_spacing_mm_;

    const float max_x = static_cast<float>(dim_x_ - 1);
    const float max_y = static_cast<float>(dim_y_ - 1);
    const float max_z = static_cast<float>(dim_z_ - 1);

    in_bounds = (gx >= 0.0f && gx <= max_x &&
                 gy >= 0.0f && gy <= max_y &&
                 gz >= 0.0f && gz <= max_z);

    const float cx = std::clamp(gx, 0.0f, max_x - 1e-5f);
    const float cy = std::clamp(gy, 0.0f, max_y - 1e-5f);
    const float cz = std::clamp(gz, 0.0f, max_z - 1e-5f);

    const uint32_t x0 = static_cast<uint32_t>(cx);
    const uint32_t y0 = static_cast<uint32_t>(cy);
    const uint32_t z0 = static_cast<uint32_t>(cz);
    const uint32_t x1 = std::min(x0 + 1U, dim_x_ - 1U);
    const uint32_t y1 = std::min(y0 + 1U, dim_y_ - 1U);
    const uint32_t z1 = std::min(z0 + 1U, dim_z_ - 1U);

    const float tx = cx - static_cast<float>(x0);
    const float ty = cy - static_cast<float>(y0);
    const float tz = cz - static_cast<float>(z0);

    auto at = [&](uint32_t x, uint32_t y, uint32_t z) -> float {
        return data_[(static_cast<size_t>(z) * dim_y_ + y) * dim_x_ + x];
    };

    const float c000 = at(x0, y0, z0);
    const float c100 = at(x1, y0, z0);
    const float c010 = at(x0, y1, z0);
    const float c110 = at(x1, y1, z0);
    const float c001 = at(x0, y0, z1);
    const float c101 = at(x1, y0, z1);
    const float c011 = at(x0, y1, z1);
    const float c111 = at(x1, y1, z1);

    const float c00 = c000 + tx * (c100 - c000);
    const float c10 = c010 + tx * (c110 - c010);
    const float c01 = c001 + tx * (c101 - c001);
    const float c11 = c011 + tx * (c111 - c011);

    const float c0 = c00 + ty * (c10 - c00);
    const float c1 = c01 + ty * (c11 - c01);

    return c0 + tz * (c1 - c0);
}

SdfQueryResult SdfGrid3D::query(const SurgicalCore::Registration::Point3D& p_mm) const noexcept {
    SdfQueryResult res;
    res.distance_mm = sample_trilinear(p_mm.x, p_mm.y, p_mm.z, res.in_bounds);

    const float h = 0.5f * voxel_spacing_mm_;
    bool b = false;
    const float gx = (sample_trilinear(p_mm.x + h, p_mm.y, p_mm.z, b) -
                      sample_trilinear(p_mm.x - h, p_mm.y, p_mm.z, b)) / (2.0f * h);
    const float gy = (sample_trilinear(p_mm.x, p_mm.y + h, p_mm.z, b) -
                      sample_trilinear(p_mm.x, p_mm.y - h, p_mm.z, b)) / (2.0f * h);
    const float gz = (sample_trilinear(p_mm.x, p_mm.y, p_mm.z + h, b) -
                      sample_trilinear(p_mm.x, p_mm.y, p_mm.z - h, b)) / (2.0f * h);

    const float norm = std::sqrt(gx * gx + gy * gy + gz * gz);
    if (norm > 1e-6f) {
        res.normal = {gx / norm, gy / norm, gz / norm};
    } else {
        res.normal = {0.0f, 0.0f, 1.0f};
    }
    return res;
}

// =============================================================================
// RobotVirtualFixtureController
// =============================================================================

RobotVirtualFixtureController::RobotVirtualFixtureController(
    SerialRobotModel model,
    SdfGrid3D sdf_grid,
    VirtualFixtureConfig config)
    : model_(std::move(model))
    , sdf_grid_(std::move(sdf_grid))
    , config_(config)
    , q_rest_rad_(model_.dof(), 0.0f)
{
    if (config_.d_stop_mm <= config_.d_saf01_mm) {
        config_.d_stop_mm = config_.d_saf01_mm + 0.5f;
    }
    if (config_.d_warn_mm <= config_.d_stop_mm) {
        config_.d_warn_mm = config_.d_stop_mm + 1.0f;
    }
    if (config_.manipulability_threshold <= 0.0f) {
        config_.manipulability_threshold = 0.02f;
    }
}

void RobotVirtualFixtureController::set_preferred_posture(std::vector<float> q_rest_rad) {
    if (q_rest_rad.size() == model_.dof()) {
        q_rest_rad_ = std::move(q_rest_rad);
    }
}

void RobotVirtualFixtureController::set_sdf_grid(SdfGrid3D sdf_grid) {
    sdf_grid_ = std::move(sdf_grid);
}

std::array<float, 6> RobotVirtualFixtureController::constrain_twist(
    const SurgicalCore::Registration::Point3D& p_mm,
    const std::array<float, 6>& desired_twist,
    SdfQueryResult* out_sdf,
    float* out_alpha) const noexcept
{
    const auto sdf = sdf_grid_.query(p_mm);
    if (out_sdf) {
        *out_sdf = sdf;
    }

    std::array<float, 6> out = desired_twist;
    const SurgicalCore::Registration::Vector3D v_des{
        desired_twist[0], desired_twist[1], desired_twist[2]
    };

    const float vn = dot_vec(v_des, sdf.normal);
    float alpha = 1.0f;

    if (vn < 0.0f) {
        const float span = std::max(config_.d_warn_mm - config_.d_stop_mm, 1e-4f);
        const float t = std::clamp((sdf.distance_mm - config_.d_stop_mm) / span, 0.0f, 1.0f);
        // C^1 cubic smoothstep across [d_stop, d_warn]
        alpha = t * t * (3.0f - 2.0f * t);

        // Attenuate ONLY inward normal component; preserve tangential sliding v_parallel
        const float scale_remove = 1.0f - alpha;
        out[0] = v_des.x - scale_remove * vn * sdf.normal.x;
        out[1] = v_des.y - scale_remove * vn * sdf.normal.y;
        out[2] = v_des.z - scale_remove * vn * sdf.normal.z;
    }

    if (out_alpha) {
        *out_alpha = alpha;
    }
    return out;
}

std::vector<float> RobotVirtualFixtureController::solve_dls_ik(
    const std::vector<float>& q_rad,
    const std::array<float, 6>& constrained_twist,
    float* out_lambda,
    float* out_manipulability) const
{
    const size_t n = model_.dof();
    std::vector<float> q_dot(n, 0.0f);
    if (q_rad.size() < n || n == 0) {
        return q_dot;
    }

    const auto J_mm = model_.compute_jacobian(q_rad);
    const float w = SerialRobotModel::compute_manipulability(J_mm, n);
    if (out_manipulability) {
        *out_manipulability = w;
    }

    // Singularity-adaptive damping factor lambda
    const float w0 = config_.manipulability_threshold;
    float lambda = config_.lambda_min;
    if (w < w0) {
        const float ratio = std::clamp(w / w0, 0.0f, 1.0f);
        const float lam_sq = (config_.lambda_min * config_.lambda_min) +
                             (config_.lambda_max * config_.lambda_max -
                              config_.lambda_min * config_.lambda_min) *
                                 (1.0f - ratio * ratio);
        lambda = std::sqrt(std::max(lam_sq, 1e-8f));
    }
    if (out_lambda) {
        *out_lambda = lambda;
    }

    // Build meter-scaled J_m (6xN) and SI twist v_m = [v_lin*0.001, omega]
    std::vector<double> Jm(6 * n, 0.0);
    for (int r = 0; r < 6; ++r) {
        const double sr = (r < 3) ? 0.001 : 1.0;
        for (size_t c = 0; c < n; ++c) {
            Jm[static_cast<size_t>(r) * n + c] =
                static_cast<double>(J_mm[static_cast<size_t>(r) * n + c]) * sr;
        }
    }

    double A[6][6] = {{0}};
    const double lam2 = static_cast<double>(lambda) * static_cast<double>(lambda);
    for (int r = 0; r < 6; ++r) {
        for (int c = r; c < 6; ++c) {
            double sum = (r == c) ? lam2 : 0.0;
            for (size_t k = 0; k < n; ++k) {
                sum += Jm[static_cast<size_t>(r) * n + k] * Jm[static_cast<size_t>(c) * n + k];
            }
            A[r][c] = sum;
            A[c][r] = sum;
        }
    }

    double L[6][6];
    if (!cholesky_6x6(A, L)) {
        return q_dot;
    }

    double v_si[6] = {
        static_cast<double>(constrained_twist[0]) * 0.001,
        static_cast<double>(constrained_twist[1]) * 0.001,
        static_cast<double>(constrained_twist[2]) * 0.001,
        static_cast<double>(constrained_twist[3]),
        static_cast<double>(constrained_twist[4]),
        static_cast<double>(constrained_twist[5])
    };
    double y[6] = {0};
    solve_cholesky_6x6(L, v_si, y);

    // Primary task joint velocity: J^T * y
    std::vector<double> qd(n, 0.0);
    for (size_t i = 0; i < n; ++i) {
        double sum = 0.0;
        for (int r = 0; r < 6; ++r) {
            sum += Jm[static_cast<size_t>(r) * n + i] * y[r];
        }
        qd[i] = sum;
    }

    // 7-DoF (or redundant) null-space posture regularization: (I_N - J^+ J) q_dot_null
    if (n > 6 && config_.nullspace_gain > 0.0f) {
        std::vector<double> qd_null(n, 0.0);
        for (size_t i = 0; i < n; ++i) {
            const float rest = (i < q_rest_rad_.size()) ? q_rest_rad_[i] : 0.0f;
            qd_null[i] = static_cast<double>(config_.nullspace_gain) *
                         static_cast<double>(rest - q_rad[i]);
        }

        double z[6] = {0};
        for (int r = 0; r < 6; ++r) {
            double sum = 0.0;
            for (size_t i = 0; i < n; ++i) {
                sum += Jm[static_cast<size_t>(r) * n + i] * qd_null[i];
            }
            z[r] = sum;
        }

        double w_vec[6] = {0};
        solve_cholesky_6x6(L, z, w_vec);

        for (size_t i = 0; i < n; ++i) {
            double proj = 0.0;
            for (int r = 0; r < 6; ++r) {
                proj += Jm[static_cast<size_t>(r) * n + i] * w_vec[r];
            }
            qd[i] += (qd_null[i] - proj);
        }
    }

    for (size_t i = 0; i < n; ++i) {
        q_dot[i] = std::clamp(
            static_cast<float>(qd[i]),
            -config_.max_joint_vel_rad_s,
            config_.max_joint_vel_rad_s);
    }
    return q_dot;
}

ControlStepResult RobotVirtualFixtureController::step_control(
    const std::vector<float>& q_rad,
    const std::array<float, 6>& desired_twist,
    float dt_s,
    SurgicalCore::HAL::IFPGABus* fpga) const
{
    ControlStepResult res;
    res.ee_pose = model_.forward_kinematics(q_rad);
    const SurgicalCore::Registration::Point3D p_ee{
        res.ee_pose.m[3], res.ee_pose.m[7], res.ee_pose.m[11]
    };

    SdfQueryResult sdf;
    float alpha = 1.0f;
    res.constrained_twist = constrain_twist(p_ee, desired_twist, &sdf, &alpha);
    res.d_sdf_mm = sdf.distance_mm;
    res.min_sdf_um = static_cast<int32_t>(std::llround(static_cast<double>(sdf.distance_mm) * 1000.0));
    res.surface_normal = sdf.normal;
    res.inward_attenuation_alpha = alpha;

    if (fpga != nullptr) {
        fpga->write_reg32(
            SurgicalCore::HAL::FPGARegisters::REG_MIN_SDF_UM,
            static_cast<uint32_t>(res.min_sdf_um));
    }

    res.q_dot_rad_s = solve_dls_ik(
        q_rad,
        res.constrained_twist,
        &res.adaptive_lambda,
        &res.manipulability);

    const size_t n = model_.dof();
    res.q_next_rad.resize(n, 0.0f);
    const auto& links = model_.links();
    for (size_t i = 0; i < n; ++i) {
        const float q_cur = (i < q_rad.size()) ? q_rad[i] : 0.0f;
        const float q_nxt = q_cur + res.q_dot_rad_s[i] * dt_s;
        res.q_next_rad[i] = std::clamp(q_nxt, links[i].min_q_rad, links[i].max_q_rad);
    }
    return res;
}

} // namespace SurgicalCore::Robotics
