#import <Foundation/Foundation.h>
#import <Metal/Metal.h>

#include "metal_gpu_raymarcher.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <mutex>

namespace SurgicalCore::Renderer::Metal {

namespace {

struct alignas(16) ScRaymarchUniforms {
    float    cam_eye[4];       // xyz = eye_um, w = 1
    float    cam_forward[4];   // xyz = unit forward
    float    cam_right[4];     // xyz = unit right
    float    cam_up[4];        // xyz = unit up

    float    box_max[4];       // xyz = volume physical span (um), w = min_pitch_um
    float    inv_pitch[4];     // xyz = 1.0 / pitch_um, w = grad_eps_um
    float    slice_normal[4];  // xyz = unit slice normal, w = slice_distance_um

    uint32_t width;
    uint32_t height;
    uint32_t vol_w;
    uint32_t vol_h;

    uint32_t vol_d;
    uint32_t slice_enabled;
    uint32_t slice_cross_section_only;
    uint32_t color_mode;

    uint32_t modality_palette;
    uint32_t use_modality_palette;
    uint32_t enable_sdf_shells;
    uint32_t armed_state;

    float    half_w;
    float    half_h;
    float    ray_step_size_um;
    uint32_t max_steps;

    float    early_termination_alpha;
    float    safety_floor_um;
    float    min_sdf_um;
    float    time_phase;

    float    bg_rgba[4];       // normalized 0..1 background color
    uint32_t write_depth;
    uint32_t pad0;
    uint32_t pad1;
    uint32_t pad2;
};
static_assert(sizeof(ScRaymarchUniforms) == 224, "ScRaymarchUniforms must be 224 bytes");

struct alignas(16) ScMprUniforms {
    uint32_t width;
    uint32_t height;
    uint32_t vol_w;
    uint32_t vol_h;

    uint32_t vol_d;
    uint32_t plane_axis;       // 0 = Axial, 1 = Coronal, 2 = Sagittal
    uint32_t modality_palette;
    uint32_t enable_sdf_rings;

    float    slice_norm;
    float    crosshair_u_norm;
    float    crosshair_v_norm;
    float    safety_floor_um;

    float    min_sdf_um;
    uint32_t armed_state;
    float    time_phase;
    float    pad0;

    float    bg_rgba[4];
};
static_assert(sizeof(ScMprUniforms) == 80, "ScMprUniforms must be 80 bytes");

const char* kMetalShaderSource = R"MSL(
#include <metal_stdlib>
using namespace metal;

struct ScRaymarchUniforms {
    float4 cam_eye;
    float4 cam_forward;
    float4 cam_right;
    float4 cam_up;

    float4 box_max;
    float4 inv_pitch;
    float4 slice_normal;

    uint   width;
    uint   height;
    uint   vol_w;
    uint   vol_h;

    uint   vol_d;
    uint   slice_enabled;
    uint   slice_cross_section_only;
    uint   color_mode;

    uint   modality_palette;
    uint   use_modality_palette;
    uint   enable_sdf_shells;
    uint   armed_state;

    float  half_w;
    float  half_h;
    float  ray_step_size_um;
    uint   max_steps;

    float  early_termination_alpha;
    float  safety_floor_um;
    float  min_sdf_um;
    float  time_phase;

    float4 bg_rgba;
    uint   write_depth;
    uint   pad0;
    uint   pad1;
    uint   pad2;
};

struct ScMprUniforms {
    uint   width;
    uint   height;
    uint   vol_w;
    uint   vol_h;

    uint   vol_d;
    uint   plane_axis;
    uint   modality_palette;
    uint   enable_sdf_rings;

    float  slice_norm;
    float  crosshair_u_norm;
    float  crosshair_v_norm;
    float  safety_floor_um;

    float  min_sdf_um;
    uint   armed_state;
    float  time_phase;
    float  pad0;

    float4 bg_rgba;
};

constexpr sampler kScLinear3dPxSampler(coord::pixel, address::clamp_to_edge, filter::linear);

inline float2 sc_sample_vol_sdf_um(
    texture3d<float, access::sample> vol_sdf_tex,
    float3 p_um,
    float3 inv_pitch)
{
    return vol_sdf_tex.sample(kScLinear3dPxSampler, p_um * inv_pitch).xy;
}

inline float2 sc_sample_vol_sdf_uvw(
    texture3d<float, access::sample> vol_sdf_tex,
    float3 uvw,
    uint vol_w,
    uint vol_h,
    uint vol_d)
{
    float3 px_coord = float3(0.5f) + clamp(uvw, float3(0.0f), float3(1.0f)) *
                      float3(float(vol_w - 1u), float(vol_h - 1u), float(vol_d - 1u));
    return vol_sdf_tex.sample(kScLinear3dPxSampler, px_coord).xy;
}

inline float3 sc_sample_sdf_normal_tex(
    texture3d<float, access::sample> vol_sdf_tex,
    float3 p_um,
    float eps_um,
    float3 inv_pitch)
{
    float gx = vol_sdf_tex.sample(kScLinear3dPxSampler, (p_um + float3(eps_um, 0.0f, 0.0f)) * inv_pitch).y
             - vol_sdf_tex.sample(kScLinear3dPxSampler, (p_um - float3(eps_um, 0.0f, 0.0f)) * inv_pitch).y;
    float gy = vol_sdf_tex.sample(kScLinear3dPxSampler, (p_um + float3(0.0f, eps_um, 0.0f)) * inv_pitch).y
             - vol_sdf_tex.sample(kScLinear3dPxSampler, (p_um - float3(0.0f, eps_um, 0.0f)) * inv_pitch).y;
    float gz = vol_sdf_tex.sample(kScLinear3dPxSampler, (p_um + float3(0.0f, 0.0f, eps_um)) * inv_pitch).y
             - vol_sdf_tex.sample(kScLinear3dPxSampler, (p_um - float3(0.0f, 0.0f, eps_um)) * inv_pitch).y;
    float3 g = float3(gx, gy, gz);
    float len = length(g);
    return (len > 1e-5f) ? (g / len) : float3(0.0f, 1.0f, 0.0f);
}

// Modality-specific transfer functions:
//   0: OCT + Laser            -> Digital H&E / high-contrast warm gold-violet scattering
//   1: 3D Ultrasound + HIFU   -> Crisp acoustic B-mode grayscale + thermal focal zone glow
//   2: NIR Fluorescence+Robot -> Anatomical tissue + bright emerald/cyan ICG/5-ALA emission
//   3: IVUS + ECG IRE         -> Vascular lumen cross-section + electric pulsed-field iso-contours
inline float4 sc_transfer_function(float db, uint palette, uint use_modality, uint legacy_mode) {
    float t = clamp((db - 22.0f) / 62.0f, 0.0f, 1.0f);
    if (t <= 0.001f) {
        return float4(0.0f);
    }

    uint sel = (use_modality != 0u) ? palette : legacy_mode;
    float3 rgb = float3(0.0f);
    float alpha = clamp(0.05f + 0.36f * t * t, 0.02f, 0.55f);

    if (sel == 0u) {
        // 0: OCT + Laser (Digital H&E warm gold-eosin & deep violet hematoxylin scattering)
        float3 low_violet  = float3(0.30f, 0.14f, 0.52f);
        float3 mid_eosin   = float3(0.86f, 0.44f, 0.62f);
        float3 high_gold   = float3(0.98f, 0.80f, 0.36f);
        rgb = (t < 0.55f)
            ? mix(low_violet, mid_eosin, t / 0.55f)
            : mix(mid_eosin, high_gold, (t - 0.55f) / 0.45f);
    } else if (sel == 1u) {
        // 1: 3D Ultrasound + HIFU (Crisp B-mode acoustic speckle + warm HIFU focal thermal glow)
        if (!use_modality) {
            // Legacy CONFOCAL_INVERTED compatibility when not using modality palette
            rgb = mix(float3(0.08f, 0.52f, 0.32f), float3(0.82f, 1.0f, 0.90f), t);
        } else {
            float bmode = pow(t, 0.85f);
            float3 gray = float3(bmode * 0.88f, bmode * 0.92f, bmode * 0.97f);
            float focal = smoothstep(0.60f, 0.95f, t);
            float3 thermal = float3(1.0f, 0.52f, 0.14f);
            rgb = mix(gray, thermal, focal * 0.78f);
        }
    } else if (sel == 2u) {
        // 2: NIR Fluorescence + Robot (Anatomical tissue + bright emerald/cyan ICG/5-ALA emission)
        if (!use_modality) {
            // Legacy OPTICAL_ATTENUATION heatmap
            rgb = mix(float3(0.15f, 0.30f, 0.80f), float3(0.98f, 0.42f, 0.15f), t);
        } else {
            float3 tissue = mix(float3(0.26f, 0.17f, 0.22f), float3(0.58f, 0.38f, 0.42f), clamp(t * 1.4f, 0.0f, 1.0f));
            float fluor = smoothstep(0.45f, 0.88f, t);
            float3 emission = float3(0.06f, 0.98f, 0.72f);
            rgb = mix(tissue, emission, fluor * 0.92f);
            alpha = mix(alpha, clamp(alpha * 1.35f, 0.05f, 0.72f), fluor);
        }
    } else {
        // 3: IVUS + ECG IRE (Vascular lumen acoustic cross-section + electric pulsed-field contours)
        if (!use_modality) {
            // Legacy OCT_GRAYSCALE
            rgb = float3(t, t, t);
        } else {
            float3 vessel = mix(float3(0.10f, 0.18f, 0.34f), float3(0.62f, 0.76f, 0.95f), pow(t, 0.9f));
            float iso_band = exp(-pow(fract(t * 5.0f) - 0.5f, 2.0f) * 38.0f) * smoothstep(0.28f, 0.75f, t);
            float3 pfa_cyan = float3(0.22f, 0.88f, 1.0f);
            rgb = clamp(mix(vessel, pfa_cyan, iso_band * 0.65f), float3(0.0f), float3(1.0f));
        }
    }

    return float4(rgb, alpha);
}

inline uchar4 sc_pack_rgba8(float3 rgb, float a = 1.0f) {
    float4 c = clamp(float4(rgb, a) * 255.0f + 0.5f, 0.0f, 255.0f);
    return uchar4(uchar(c.x), uchar(c.y), uchar(c.z), uchar(c.w));
}

// ============================================================================
// KERNEL A: 3D Volume + Translucent Glowing d_SDF Safety-Margin Shell Raymarcher
// ============================================================================
kernel void sc_raymarch_volume_and_sdf_shells(
    texture3d<float, access::sample> vol_sdf_tex [[texture(0)]],
    device uchar4*                   out_rgba    [[buffer(0)]],
    device float*                    out_depth   [[buffer(1)]],
    constant ScRaymarchUniforms&     u           [[buffer(2)]],
    uint2                            gid         [[thread_position_in_grid]])
{
    if (gid.x >= u.width || gid.y >= u.height) {
        return;
    }

    const uint pix_idx = gid.y * u.width + gid.x;

    const float fx_ndc = (2.0f * (float(gid.x) + 0.5f) / float(u.width) - 1.0f);
    const float fy_ndc = (1.0f - 2.0f * (float(gid.y) + 0.5f) / float(u.height));

    float3 bg = u.bg_rgba.xyz;
    if (u.enable_sdf_shells != 0u) {
        float radial = clamp(1.0f - 0.28f * (fx_ndc * fx_ndc + fy_ndc * fy_ndc), 0.65f, 1.05f);
        bg = clamp(bg * radial + float3(0.01f, 0.025f, 0.045f) * radial, 0.0f, 1.0f);
    }

    const float u_cam = fx_ndc * u.half_w;
    const float v_cam = fy_ndc * u.half_h;
    const float3 ray_dir = normalize(u.cam_forward.xyz + u.cam_right.xyz * u_cam + u.cam_up.xyz * v_cam);
    const float3 ray_origin = u.cam_eye.xyz;

    // Fast Slab Ray-AABB Intersection
    const float3 safe_dir = select(ray_dir, copysign(1e-6f, ray_dir), abs(ray_dir) < 1e-6f);
    const float3 inv_dir = 1.0f / safe_dir;
    const float3 t0 = (float3(0.0f) - ray_origin) * inv_dir;
    const float3 t1 = (u.box_max.xyz - ray_origin) * inv_dir;
    const float3 tmin3 = min(t0, t1);
    const float3 tmax3 = max(t0, t1);

    float t_near = max(0.0f, max(tmin3.x, max(tmin3.y, tmin3.z)));
    float t_far  = min(tmax3.x, min(tmax3.y, tmax3.z));

    if (t_near >= t_far) {
        out_rgba[pix_idx] = sc_pack_rgba8(bg, 1.0f);
        if (u.write_depth != 0u) {
            out_depth[pix_idx] = 1e9f;
        }
        return;
    }

    // Optional Slicing Plane (Direct Cross-Section or Half-Space Clip)
    if (u.slice_enabled != 0u) {
        const float denom = dot(u.slice_normal.xyz, ray_dir);
        if (u.slice_cross_section_only != 0u) {
            if (abs(denom) < 1e-6f) {
                out_rgba[pix_idx] = sc_pack_rgba8(bg, 1.0f);
                if (u.write_depth != 0u) out_depth[pix_idx] = 1e9f;
                return;
            }
            const float t_plane = (u.slice_normal.w - dot(u.slice_normal.xyz, ray_origin)) / denom;
            if (t_plane < t_near || t_plane > t_far) {
                out_rgba[pix_idx] = sc_pack_rgba8(bg, 1.0f);
                if (u.write_depth != 0u) out_depth[pix_idx] = 1e9f;
                return;
            }
            const float3 hit_pt = ray_origin + ray_dir * t_plane;
            const float db = sc_sample_vol_sdf_um(vol_sdf_tex, hit_pt, u.inv_pitch.xyz).x;
            float4 col = sc_transfer_function(db, u.modality_palette, u.use_modality_palette, u.color_mode);
            float3 out_rgb = (db > 22.0f) ? col.xyz : bg;
            out_rgba[pix_idx] = sc_pack_rgba8(out_rgb, 1.0f);
            if (u.write_depth != 0u) out_depth[pix_idx] = t_plane;
            return;
        } else {
            if (abs(denom) > 1e-6f) {
                const float t_plane = (u.slice_normal.w - dot(u.slice_normal.xyz, ray_origin)) / denom;
                if (denom > 0.0f) {
                    t_far = min(t_far, t_plane);
                } else {
                    t_near = max(t_near, t_plane);
                }
                if (t_near >= t_far) {
                    out_rgba[pix_idx] = sc_pack_rgba8(bg, 1.0f);
                    if (u.write_depth != 0u) out_depth[pix_idx] = 1e9f;
                    return;
                }
            } else if (dot(u.slice_normal.xyz, ray_origin) > u.slice_normal.w) {
                out_rgba[pix_idx] = sc_pack_rgba8(bg, 1.0f);
                if (u.write_depth != 0u) out_depth[pix_idx] = 1e9f;
                return;
            }
        }
    }

    const float span = t_far - t_near;
    const uint step_cap = min(u.max_steps, 128u);
    const float nyquist_step = max(u.ray_step_size_um, u.box_max.w * 0.65f);
    const float step_um = max(nyquist_step, span / float(max(step_cap, 16u)));

    float3 accum_rgb = float3(0.0f);
    float  accum_a   = 0.0f;
    float  hit_depth = 1e9f;
    bool   hit_recorded = false;

    const bool shells_on = (u.enable_sdf_shells != 0u);
    const float grad_eps = u.inv_pitch.w;
    const float3 V = -ray_dir;
    const float3 L = normalize(V + float3(0.36f, 0.54f, 0.28f));
    const float3 H = normalize(L + V);
    const bool margin_breached = (u.min_sdf_um < u.safety_floor_um) || (u.armed_state == 2u);
    const float pulse_wave = 0.5f + 0.5f * sin(u.time_phase * (margin_breached ? 7.0f : 3.2f));

    float t = t_near;
    float3 p_prev = ray_origin + ray_dir * t;
    float2 vs_prev = sc_sample_vol_sdf_um(vol_sdf_tex, p_prev, u.inv_pitch.xyz);
    float db_prev  = vs_prev.x;
    float sdf_prev = vs_prev.y;

    const float density_scale = shells_on ? 0.24f : 1.0f;

    for (uint s = 0u; s < step_cap && t < t_far; ++s) {
        const float t_next = min(t + step_um, t_far);
        const float3 p_curr = ray_origin + ray_dir * t_next;
        const float2 vs_curr = sc_sample_vol_sdf_um(vol_sdf_tex, p_curr, u.inv_pitch.xyz);
        const float db_curr  = vs_curr.x;
        const float sdf_curr = vs_curr.y;

        // 1. Volumetric Tissue Trilinear Backscatter & Modality Transfer Function
        const float db = 0.5f * (db_prev + db_curr);
        if (db > 22.0f) {
            float4 tf = sc_transfer_function(db, u.modality_palette, u.use_modality_palette, u.color_mode);
            float sample_a = clamp(tf.w * density_scale, 0.0f, 0.95f);
            if (!hit_recorded && sample_a > 0.04f) {
                hit_depth = t;
                hit_recorded = true;
            }
            float w = (1.0f - accum_a) * sample_a;
            accum_rgb += tf.xyz * w;
            accum_a   += w;
        }

        // 2. Translucent Glowing 3D d_SDF Safety-Margin Shells (d_SDF == safety_floor_um & d_SDF == 0)
        if (shells_on) {
            // Outer Hardware SAF-01 Safety-Margin Shell (d_SDF == safety_floor_um)
            const float d_out0 = sdf_prev - u.safety_floor_um;
            const float d_out1 = sdf_curr - u.safety_floor_um;
            if ((d_out0 > 0.0f && d_out1 <= 0.0f) || (d_out0 <= 0.0f && d_out1 > 0.0f)) {
                const bool entering = (d_out0 > 0.0f);
                const float frac = clamp(d_out0 / (d_out0 - d_out1 + (entering ? 1e-6f : -1e-6f)), 0.0f, 1.0f);
                const float3 p_hit = mix(p_prev, p_curr, frac);
                const float3 N = sc_sample_sdf_normal_tex(vol_sdf_tex, p_hit, grad_eps, u.inv_pitch.xyz);
                const float3 Nf = (dot(N, V) >= 0.0f) ? N : -N;
                const float fresnel = pow(1.0f - clamp(abs(dot(N, V)), 0.0f, 1.0f), 2.5f);
                const float diff = 0.42f + 0.58f * max(dot(Nf, L), 0.0f);
                const float spec = pow(max(dot(Nf, H), 0.0f), 42.0f);

                float3 base_shell;
                float  base_alpha;
                float3 rim_tint;
                if (!margin_breached) {
                    // Safe surgical cyan/emerald Fresnel shell: RGBA(20, 235, 210, 0.38)
                    base_shell = float3(20.0f / 255.0f, 235.0f / 255.0f, 210.0f / 255.0f);
                    rim_tint   = float3(0.62f, 1.0f, 0.96f);
                    float arm_boost = (u.armed_state == 1u) ? (0.94f + 0.14f * pulse_wave) : 1.0f;
                    base_shell *= arm_boost;
                    base_alpha = 0.38f;
                } else {
                    // Breached pulsing amber/red alert glow: RGBA(255, 145, 30, 0.52)
                    base_shell = mix(
                        float3(255.0f / 255.0f, 145.0f / 255.0f, 30.0f / 255.0f),
                        float3(255.0f / 255.0f, 72.0f / 255.0f, 28.0f / 255.0f),
                        pulse_wave);
                    rim_tint   = float3(1.0f, 0.86f, 0.55f);
                    base_alpha = 0.52f;
                }

                float3 shell_rgb = clamp(
                    base_shell * (diff * 0.78f + 0.72f * fresnel) + rim_tint * (spec * 0.72f + fresnel * 0.36f),
                    float3(0.0f),
                    float3(1.0f));
                float shell_a = clamp(base_alpha * (0.58f + 1.15f * fresnel) + 0.24f * spec, 0.16f, 0.88f);
                if (!entering) {
                    shell_a *= 0.52f;
                }
                if (!hit_recorded) {
                    hit_depth = mix(t, t_next, frac);
                    hit_recorded = true;
                }
                float w = (1.0f - accum_a) * shell_a;
                accum_rgb += shell_rgb * w;
                accum_a   += w;
            }

            // Inner Pathology Core Iso-Surface (d_SDF == 0 um): RGBA(235, 55, 95, 0.55)
            if ((sdf_prev > 0.0f && sdf_curr <= 0.0f) || (sdf_prev <= 0.0f && sdf_curr > 0.0f)) {
                const bool entering_core = (sdf_prev > 0.0f);
                const float frac = clamp(sdf_prev / (sdf_prev - sdf_curr + (entering_core ? 1e-6f : -1e-6f)), 0.0f, 1.0f);
                const float3 p_hit = mix(p_prev, p_curr, frac);
                const float3 N = sc_sample_sdf_normal_tex(vol_sdf_tex, p_hit, grad_eps, u.inv_pitch.xyz);
                const float3 Nf = (dot(N, V) >= 0.0f) ? N : -N;
                const float fresnel = pow(1.0f - clamp(abs(dot(N, V)), 0.0f, 1.0f), 2.5f);
                const float diff = 0.45f + 0.55f * max(dot(Nf, L), 0.0f);
                const float spec = pow(max(dot(Nf, H), 0.0f), 48.0f);

                const float3 core_base = float3(235.0f / 255.0f, 55.0f / 255.0f, 95.0f / 255.0f);
                const float3 core_rgb = clamp(
                    core_base * (diff * 0.85f + 0.58f * fresnel) + float3(1.0f, 0.72f, 0.85f) * (spec * 0.78f + fresnel * 0.30f),
                    float3(0.0f),
                    float3(1.0f));
                float core_a = clamp(0.55f * (0.78f + 0.65f * fresnel) + 0.22f * spec, 0.40f, 0.92f);
                if (!entering_core) {
                    core_a *= 0.45f;
                }
                if (!hit_recorded) {
                    hit_depth = mix(t, t_next, frac);
                    hit_recorded = true;
                }
                float w = (1.0f - accum_a) * core_a;
                accum_rgb += core_rgb * w;
                accum_a   += w;
            }

            sdf_prev = sdf_curr;
        }

        if (accum_a >= u.early_termination_alpha) {
            accum_a = 1.0f;
            break;
        }

        t = t_next;
        p_prev = p_curr;
        db_prev = db_curr;
    }

    float3 final_rgb = accum_rgb + bg * (1.0f - accum_a);
    out_rgba[pix_idx] = sc_pack_rgba8(final_rgb, 1.0f);
    if (u.write_depth != 0u) {
        out_depth[pix_idx] = hit_depth;
    }
}

// ============================================================================
// KERNEL B: High-Resolution MPR Cross-Section + Glowing d_SDF Contour Rings
// ============================================================================
inline float3 sc_mpr_coords(float2 uv, float slice_norm, uint axis) {
    if (axis == 1u) {
        // Coronal (XZ at Y)
        return float3(uv.x, slice_norm, uv.y);
    }
    if (axis == 2u) {
        // Sagittal (YZ at X)
        return float3(slice_norm, uv.x, uv.y);
    }
    // Axial (XY at Z)
    return float3(uv.x, uv.y, slice_norm);
}

kernel void sc_render_mpr_slice_with_sdf_rings(
    texture3d<float, access::sample> vol_sdf_tex [[texture(0)]],
    device uchar4*                   out_rgba    [[buffer(0)]],
    constant ScMprUniforms&          u           [[buffer(1)]],
    uint2                            gid         [[thread_position_in_grid]])
{
    if (gid.x >= u.width || gid.y >= u.height) {
        return;
    }

    const uint pix_idx = gid.y * u.width + gid.x;
    const float fw = float(u.width);
    const float fh = float(u.height);
    const float short_side = min(fw, fh);

    // Aspect-preserving square framing centered in 16:9 or 1:1 viewport
    const float2 px_center = float2(float(gid.x) + 0.5f - 0.5f * fw,
                                    float(gid.y) + 0.5f - 0.5f * fh);
    const float2 uv = px_center / short_side + float2(0.5f);
    const float  inv_short = 1.0f / max(short_side, 1.0f);

    float3 bg = u.bg_rgba.xyz;
    if (uv.x < 0.0f || uv.x > 1.0f || uv.y < 0.0f || uv.y > 1.0f) {
        // Sleek dark surgical margin grid outside aspect-locked square tissue frame
        uint gx = gid.x % 32u;
        uint gy = gid.y % 32u;
        if (gx == 0u || gy == 0u) {
            bg += float3(0.015f, 0.028f, 0.048f);
        }
        out_rgba[pix_idx] = sc_pack_rgba8(bg, 1.0f);
        return;
    }

    const float3 uvw = sc_mpr_coords(uv, u.slice_norm, u.plane_axis);
    const float2 vs_c = sc_sample_vol_sdf_uvw(vol_sdf_tex, uvw, u.vol_w, u.vol_h, u.vol_d);
    const float db = vs_c.x;
    float4 tf = sc_transfer_function(db, u.modality_palette, 1u, 0u);
    float3 rgb = (db > 22.0f) ? mix(bg, tf.xyz, clamp(0.35f + tf.w * 1.45f, 0.0f, 1.0f)) : bg;

    if (u.enable_sdf_rings != 0u) {
        const float sdf_c  = vs_c.y;
        const float sdf_rx = sc_sample_vol_sdf_uvw(
            vol_sdf_tex, sc_mpr_coords(clamp(uv + float2(inv_short, 0.0f), 0.0f, 1.0f), u.slice_norm, u.plane_axis),
            u.vol_w, u.vol_h, u.vol_d).y;
        const float sdf_lx = sc_sample_vol_sdf_uvw(
            vol_sdf_tex, sc_mpr_coords(clamp(uv - float2(inv_short, 0.0f), 0.0f, 1.0f), u.slice_norm, u.plane_axis),
            u.vol_w, u.vol_h, u.vol_d).y;
        const float sdf_dy = sc_sample_vol_sdf_uvw(
            vol_sdf_tex, sc_mpr_coords(clamp(uv + float2(0.0f, inv_short), 0.0f, 1.0f), u.slice_norm, u.plane_axis),
            u.vol_w, u.vol_h, u.vol_d).y;
        const float sdf_uy = sc_sample_vol_sdf_uvw(
            vol_sdf_tex, sc_mpr_coords(clamp(uv - float2(0.0f, inv_short), 0.0f, 1.0f), u.slice_norm, u.plane_axis),
            u.vol_w, u.vol_h, u.vol_d).y;

        const float2 grad_px_vec = 0.5f * float2(sdf_rx - sdf_lx, sdf_dy - sdf_uy);
        const float grad_px = max(length(grad_px_vec), 0.75f);

        const bool breached = (u.min_sdf_um < u.safety_floor_um) || (u.armed_state == 2u);
        const float pulse = 0.5f + 0.5f * sin(u.time_phase * (breached ? 7.0f : 3.2f));
        const float3 core_col  = float3(235.0f / 255.0f, 55.0f / 255.0f, 95.0f / 255.0f);
        const float3 shell_col = breached
            ? mix(float3(1.0f, 0.57f, 0.12f), float3(1.0f, 0.28f, 0.12f), pulse)
            : float3(20.0f / 255.0f, 235.0f / 255.0f, 210.0f / 255.0f);

        // Translucent tumor interior fill & safety-margin zone wash
        if (sdf_c <= 0.0f) {
            rgb = mix(rgb, core_col, 0.24f);
        } else if (sdf_c <= u.safety_floor_um) {
            rgb = mix(rgb, shell_col, 0.09f);
        }

        // Anti-aliased glowing outer safety-margin ring (d_SDF == safety_floor_um)
        const float dist_shell_px = abs(sdf_c - u.safety_floor_um) / grad_px;
        const float shell_halo = exp(-0.14f * dist_shell_px * dist_shell_px) * 0.48f;
        const float shell_line = 1.0f - smoothstep(0.9f, 2.3f, dist_shell_px);
        rgb = mix(rgb, shell_col, clamp(shell_halo + shell_line * 0.92f, 0.0f, 1.0f));

        // Anti-aliased glowing inner pathology core ring (d_SDF == 0)
        const float dist_core_px = abs(sdf_c) / grad_px;
        const float core_halo = exp(-0.18f * dist_core_px * dist_core_px) * 0.42f;
        const float core_line = 1.0f - smoothstep(0.85f, 2.2f, dist_core_px);
        rgb = mix(rgb, core_col, clamp(core_halo + core_line * 0.95f, 0.0f, 1.0f));
    }

    // Synchronized Dashed MPR Crosshair Guides (with 8px center reticle gap)
    const float cross_px = 0.5f * fw + (u.crosshair_u_norm - 0.5f) * short_side;
    const float cross_py = 0.5f * fh + (u.crosshair_v_norm - 0.5f) * short_side;
    const float dx = abs(float(gid.x) + 0.5f - cross_px);
    const float dy = abs(float(gid.y) + 0.5f - cross_py);
    if ((dx < 0.85f && dy > 9.0f && ((gid.y / 6u) % 2u == 0u)) ||
        (dy < 0.85f && dx > 9.0f && ((gid.x / 6u) % 2u == 0u))) {
        rgb = mix(rgb, float3(0.22f, 0.74f, 0.98f), 0.45f);
    }

    out_rgba[pix_idx] = sc_pack_rgba8(rgb, 1.0f);
}
)MSL";

/**
 * @brief Process-wide compiled Metal device, command queue, and compute pipeline states.
 * Compiles MSL compute shaders once on first hardware instantiation and shares pipelines thread-safely.
 */
class SharedMetalRuntime {
public:
    static SharedMetalRuntime& instance() {
        static SharedMetalRuntime inst;
        return inst;
    }

    bool available{false};
    bool unified_memory{false};
    std::string raw_device_name;
    id<MTLDevice> device{nil};
    id<MTLCommandQueue> command_queue{nil};
    id<MTLComputePipelineState> raymarch_pso{nil};
    id<MTLComputePipelineState> mpr_slice_pso{nil};

private:
    SharedMetalRuntime() {
        @autoreleasepool {
            device = MTLCreateSystemDefaultDevice();
            if (!device) {
                return;
            }
            raw_device_name = device.name ? [device.name UTF8String] : "Apple Metal GPU";
            unified_memory = device.hasUnifiedMemory;

            command_queue = [device newCommandQueue];
            if (!command_queue) {
                return;
            }

            NSError* err = nil;
            MTLCompileOptions* opts = [[MTLCompileOptions alloc] init];
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-declarations"
            opts.fastMathEnabled = YES;
#pragma clang diagnostic pop

            NSString* src = [NSString stringWithUTF8String:kMetalShaderSource];
            id<MTLLibrary> lib = [device newLibraryWithSource:src options:opts error:&err];
            if (!lib) {
                std::cerr << "[MetalGpuRaymarcher] MSL compile failed: "
                          << (err ? [[err localizedDescription] UTF8String] : "unknown error") << "\n";
                return;
            }

            id<MTLFunction> fn_raymarch = [lib newFunctionWithName:@"sc_raymarch_volume_and_sdf_shells"];
            id<MTLFunction> fn_mpr      = [lib newFunctionWithName:@"sc_render_mpr_slice_with_sdf_rings"];
            if (!fn_raymarch || !fn_mpr) {
                std::cerr << "[MetalGpuRaymarcher] Missing Metal kernel entrypoints in compiled library.\n";
                return;
            }

            raymarch_pso = [device newComputePipelineStateWithFunction:fn_raymarch error:&err];
            if (!raymarch_pso) {
                std::cerr << "[MetalGpuRaymarcher] Raymarch PSO creation failed: "
                          << (err ? [[err localizedDescription] UTF8String] : "unknown") << "\n";
                return;
            }

            mpr_slice_pso = [device newComputePipelineStateWithFunction:fn_mpr error:&err];
            if (!mpr_slice_pso) {
                std::cerr << "[MetalGpuRaymarcher] MPR Slice PSO creation failed: "
                          << (err ? [[err localizedDescription] UTF8String] : "unknown") << "\n";
                return;
            }

            available = true;
        }
    }
};

} // namespace

struct MetalGpuRaymarcher::Impl {
    mutable std::mutex mutex;

    id<MTLBuffer> voxel_buffer{nil};
    size_t        voxel_buffer_bytes{0};
    const void*   cached_svo_ptr{nullptr};
    uint64_t      cached_vol_gen{0};
    uint32_t      vol_w{0};
    uint32_t      vol_h{0};
    uint32_t      vol_d{0};
    Vec3f         vol_pitch_um{1.2f, 1.2f, 1.2f};

    id<MTLBuffer> sdf_buffer{nil};
    size_t        sdf_buffer_bytes{0};
    uint64_t      cached_sdf_gen{0};
    uint32_t      sdf_w{0};
    uint32_t      sdf_h{0};
    uint32_t      sdf_d{0};
    bool          has_sdf{false};

    id<MTLBuffer> out_rgba_buffer{nil};
    size_t        out_rgba_bytes{0};

    id<MTLBuffer> out_depth_buffer{nil};
    size_t        out_depth_bytes{0};

    id<MTLBuffer> dummy_buffer{nil};

    id<MTLTexture> vol_sdf_texture{nil};
    id<MTLBuffer>  packed_rg16_buffer{nil};
    size_t         packed_rg16_bytes{0};
    uint32_t       tex_w{0};
    uint32_t       tex_h{0};
    uint32_t       tex_d{0};
    const void*    tex_svo_ptr{nullptr};
    uint64_t       tex_vol_gen{0};
    uint64_t       tex_sdf_gen{0};
    bool           tex_has_sdf{false};

    std::atomic<double>   last_gpu_ms{0.0};
    std::atomic<uint64_t> vol_uploads{0};
    std::atomic<uint64_t> sdf_uploads{0};

    Impl() {
        auto& rt = SharedMetalRuntime::instance();
        if (rt.available) {
            dummy_buffer = [rt.device newBufferWithLength:16 options:MTLResourceStorageModeShared];
            if (dummy_buffer && [dummy_buffer contents]) {
                std::memset([dummy_buffer contents], 0, 16);
            }
        }
    }

    bool ensure_buffer(__strong id<MTLBuffer>& buf, size_t& cur_bytes, size_t needed_bytes) {
        auto& rt = SharedMetalRuntime::instance();
        if (!rt.available || needed_bytes == 0) {
            return false;
        }
        if (!buf || cur_bytes < needed_bytes) {
            buf = [rt.device newBufferWithLength:needed_bytes options:MTLResourceStorageModeShared];
            if (!buf) {
                cur_bytes = 0;
                return false;
            }
            cur_bytes = needed_bytes;
        }
        return true;
    }

    bool sync_volume_sdf_texture(bool use_sdf) {
        auto& rt = SharedMetalRuntime::instance();
        if (!rt.available || !voxel_buffer || vol_w == 0 || vol_h == 0 || vol_d == 0) {
            return false;
        }

        const uint64_t eff_sdf_gen = use_sdf ? cached_sdf_gen : 0ULL;
        if (vol_sdf_texture != nil &&
            tex_w == vol_w && tex_h == vol_h && tex_d == vol_d &&
            tex_svo_ptr == cached_svo_ptr &&
            tex_vol_gen == cached_vol_gen &&
            tex_sdf_gen == eff_sdf_gen &&
            tex_has_sdf == use_sdf) {
            return true;
        }

        if (!vol_sdf_texture || tex_w != vol_w || tex_h != vol_h || tex_d != vol_d) {
            MTLTextureDescriptor* desc = [[MTLTextureDescriptor alloc] init];
            desc.textureType = MTLTextureType3D;
            desc.pixelFormat = MTLPixelFormatRG16Float;
            desc.width       = vol_w;
            desc.height      = vol_h;
            desc.depth       = vol_d;
            desc.mipmapLevelCount = 1;
            desc.usage       = MTLTextureUsageShaderRead;
            if (rt.unified_memory) {
                desc.storageMode = MTLStorageModeShared;
            }
            vol_sdf_texture = [rt.device newTextureWithDescriptor:desc];
            if (!vol_sdf_texture) {
                tex_w = tex_h = tex_d = 0;
                return false;
            }
            tex_w = vol_w;
            tex_h = vol_h;
            tex_d = vol_d;
        }

        struct Rg16Pair {
            __fp16 r;
            __fp16 g;
        };
        static_assert(sizeof(Rg16Pair) == 4, "Rg16Pair must be 4 bytes");

        const size_t total = static_cast<size_t>(vol_w) * vol_h * vol_d;
        const size_t pack_bytes = total * sizeof(Rg16Pair);
        if (!ensure_buffer(packed_rg16_buffer, packed_rg16_bytes, pack_bytes)) {
            return false;
        }

        auto* dst = static_cast<Rg16Pair*>([packed_rg16_buffer contents]);
        const float* v_src = static_cast<const float*>([voxel_buffer contents]);
        if (use_sdf && sdf_buffer != nil) {
            const float* s_src = static_cast<const float*>([sdf_buffer contents]);
            for (size_t i = 0; i < total; ++i) {
                dst[i].r = static_cast<__fp16>(v_src[i]);
                dst[i].g = static_cast<__fp16>(std::clamp(s_src[i], -32000.0f, 32000.0f));
            }
        } else {
            for (size_t i = 0; i < total; ++i) {
                dst[i].r = static_cast<__fp16>(v_src[i]);
                dst[i].g = static_cast<__fp16>(16000.0f);
            }
        }

        [vol_sdf_texture replaceRegion:MTLRegionMake3D(0, 0, 0, vol_w, vol_h, vol_d)
                           mipmapLevel:0
                                 slice:0
                             withBytes:dst
                           bytesPerRow:static_cast<NSUInteger>(vol_w) * sizeof(Rg16Pair)
                         bytesPerImage:static_cast<NSUInteger>(vol_w) * vol_h * sizeof(Rg16Pair)];

        tex_svo_ptr = cached_svo_ptr;
        tex_vol_gen = cached_vol_gen;
        tex_sdf_gen = eff_sdf_gen;
        tex_has_sdf = use_sdf;
        return true;
    }
};

MetalGpuRaymarcher::MetalGpuRaymarcher()
    : impl_(std::make_unique<Impl>()) {}

MetalGpuRaymarcher::~MetalGpuRaymarcher() = default;

bool MetalGpuRaymarcher::is_available() const noexcept {
    return SharedMetalRuntime::instance().available;
}

bool MetalGpuRaymarcher::is_unified_memory() const noexcept {
    return SharedMetalRuntime::instance().unified_memory;
}

std::string MetalGpuRaymarcher::device_name() const {
    return SharedMetalRuntime::instance().raw_device_name;
}

std::string MetalGpuRaymarcher::formatted_backend_label() const {
    const auto& rt = SharedMetalRuntime::instance();
    if (!rt.available) {
        return "Metal Unavailable";
    }
    return rt.raw_device_name + " (Metal Hardware GPU Compute)";
}

double MetalGpuRaymarcher::last_gpu_execution_ms() const noexcept {
    return impl_->last_gpu_ms.load(std::memory_order_acquire);
}

uint64_t MetalGpuRaymarcher::volume_upload_count() const noexcept {
    return impl_->vol_uploads.load(std::memory_order_acquire);
}

uint64_t MetalGpuRaymarcher::sdf_upload_count() const noexcept {
    return impl_->sdf_uploads.load(std::memory_order_acquire);
}

bool MetalGpuRaymarcher::upload_svo_volume(const SurgicalCore::Reconstruction::SVOVolume& volume) {
    if (!is_available()) {
        return false;
    }

    std::lock_guard<std::mutex> lock(impl_->mutex);
    const uint32_t w = volume.width();
    const uint32_t h = volume.height();
    const uint32_t d = volume.depth();
    if (w == 0 || h == 0 || d == 0) {
        return false;
    }

    const auto p = volume.pitch_um();
    impl_->vol_pitch_um = Vec3f{p.x, p.y, p.z};

    if (impl_->cached_svo_ptr == static_cast<const void*>(&volume) &&
        impl_->cached_vol_gen == volume.generation() &&
        impl_->vol_w == w && impl_->vol_h == h && impl_->vol_d == d &&
        impl_->voxel_buffer != nil) {
        return true; // Cached on unified-memory GPU buffer!
    }

    const size_t total = static_cast<size_t>(w) * h * d;
    const size_t bytes = total * sizeof(float);
    if (!impl_->ensure_buffer(impl_->voxel_buffer, impl_->voxel_buffer_bytes, bytes)) {
        return false;
    }

    // SVOVolume stores (y * depth + z) * width + x; reorder once on upload to XYZ (z * height + y) * width + x
    float* dst = static_cast<float*>([impl_->voxel_buffer contents]);
    const float* src = volume.data();
    for (uint32_t z = 0; z < d; ++z) {
        for (uint32_t y = 0; y < h; ++y) {
            const float* src_row = src + (static_cast<size_t>(y) * d + z) * w;
            float* dst_row = dst + (static_cast<size_t>(z) * h + y) * w;
            std::memcpy(dst_row, src_row, static_cast<size_t>(w) * sizeof(float));
        }
    }

    impl_->cached_svo_ptr = static_cast<const void*>(&volume);
    impl_->cached_vol_gen = volume.generation();
    impl_->vol_w = w;
    impl_->vol_h = h;
    impl_->vol_d = d;
    impl_->vol_uploads.fetch_add(1, std::memory_order_acq_rel);
    return true;
}

bool MetalGpuRaymarcher::upload_xyz_volume(
    const float* voxels_xyz,
    uint32_t width,
    uint32_t height,
    uint32_t depth,
    Vec3f pitch_um,
    uint64_t generation_id) {
    if (!is_available() || !voxels_xyz || width == 0 || height == 0 || depth == 0) {
        return false;
    }

    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->vol_pitch_um = pitch_um;

    if (impl_->cached_svo_ptr == nullptr &&
        generation_id != 0 &&
        impl_->cached_vol_gen == generation_id &&
        impl_->vol_w == width && impl_->vol_h == height && impl_->vol_d == depth &&
        impl_->voxel_buffer != nil) {
        return true;
    }

    const size_t bytes = static_cast<size_t>(width) * height * depth * sizeof(float);
    if (!impl_->ensure_buffer(impl_->voxel_buffer, impl_->voxel_buffer_bytes, bytes)) {
        return false;
    }

    std::memcpy([impl_->voxel_buffer contents], voxels_xyz, bytes);
    impl_->cached_svo_ptr = nullptr;
    impl_->cached_vol_gen = generation_id;
    impl_->vol_w = width;
    impl_->vol_h = height;
    impl_->vol_d = depth;
    impl_->vol_uploads.fetch_add(1, std::memory_order_acq_rel);
    return true;
}

bool MetalGpuRaymarcher::upload_sdf_um_volume(
    const float* sdf_um_xyz,
    uint32_t width,
    uint32_t height,
    uint32_t depth,
    uint64_t generation_id) {
    if (!is_available() || !sdf_um_xyz || width == 0 || height == 0 || depth == 0) {
        return false;
    }

    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (generation_id != 0 &&
        impl_->has_sdf &&
        impl_->cached_sdf_gen == generation_id &&
        impl_->sdf_w == width && impl_->sdf_h == height && impl_->sdf_d == depth &&
        impl_->sdf_buffer != nil) {
        return true;
    }

    const size_t bytes = static_cast<size_t>(width) * height * depth * sizeof(float);
    if (!impl_->ensure_buffer(impl_->sdf_buffer, impl_->sdf_buffer_bytes, bytes)) {
        return false;
    }

    std::memcpy([impl_->sdf_buffer contents], sdf_um_xyz, bytes);
    impl_->cached_sdf_gen = generation_id;
    impl_->sdf_w = width;
    impl_->sdf_h = height;
    impl_->sdf_d = depth;
    impl_->has_sdf = true;
    impl_->sdf_uploads.fetch_add(1, std::memory_order_acq_rel);
    return true;
}

void MetalGpuRaymarcher::clear_sdf_volume() noexcept {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->has_sdf = false;
    impl_->cached_sdf_gen = 0;
}

bool MetalGpuRaymarcher::dispatch_raymarch(
    const MetalRaymarchParams& params,
    Framebuffer& out_framebuffer,
    double* out_gpu_ms) {
    const uint32_t w = params.render_config.width;
    const uint32_t h = params.render_config.height;
    if (w == 0 || h == 0) {
        return false;
    }
    if (out_framebuffer.width() != w || out_framebuffer.height() != h) {
        out_framebuffer.resize(w, h);
    }

    // Dispatch via unified-memory buffer and copy RGBA8 (+ depth if requested)
    auto& rt = SharedMetalRuntime::instance();
    if (!rt.available) {
        return false;
    }

    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (!impl_->voxel_buffer || impl_->vol_w == 0 || impl_->vol_h == 0 || impl_->vol_d == 0) {
        return false;
    }

    const size_t pixel_count = static_cast<size_t>(w) * h;
    const size_t rgba_bytes = pixel_count * sizeof(ColorRGBA8);
    if (!impl_->ensure_buffer(impl_->out_rgba_buffer, impl_->out_rgba_bytes, rgba_bytes)) {
        return false;
    }

    const bool write_depth = params.write_depth_buffer;
    if (write_depth) {
        const size_t depth_bytes = pixel_count * sizeof(float);
        if (!impl_->ensure_buffer(impl_->out_depth_buffer, impl_->out_depth_bytes, depth_bytes)) {
            return false;
        }
    }

    const Vec3f forward = (params.camera.target - params.camera.eye).normalized();
    const Vec3f right   = forward.cross(params.camera.up).normalized();
    const Vec3f up      = right.cross(forward).normalized();

    const float fov_rad = params.camera.fov_y_degrees * (3.14159265358979323846f / 180.0f);
    const float half_h  = std::tan(fov_rad * 0.5f);
    const float aspect  = static_cast<float>(w) / static_cast<float>(h);
    const float half_w  = aspect * half_h;

    const float min_pitch = std::min({impl_->vol_pitch_um.x, impl_->vol_pitch_um.y, impl_->vol_pitch_um.z});
    const bool use_sdf = params.enable_sdf_shells && impl_->has_sdf &&
                         impl_->sdf_w == impl_->vol_w &&
                         impl_->sdf_h == impl_->vol_h &&
                         impl_->sdf_d == impl_->vol_d;

    ScRaymarchUniforms u{};
    u.cam_eye[0] = params.camera.eye.x;
    u.cam_eye[1] = params.camera.eye.y;
    u.cam_eye[2] = params.camera.eye.z;
    u.cam_eye[3] = 1.0f;

    u.cam_forward[0] = forward.x;
    u.cam_forward[1] = forward.y;
    u.cam_forward[2] = forward.z;

    u.cam_right[0] = right.x;
    u.cam_right[1] = right.y;
    u.cam_right[2] = right.z;

    u.cam_up[0] = up.x;
    u.cam_up[1] = up.y;
    u.cam_up[2] = up.z;

    u.box_max[0] = static_cast<float>(impl_->vol_w) * impl_->vol_pitch_um.x;
    u.box_max[1] = static_cast<float>(impl_->vol_h) * impl_->vol_pitch_um.y;
    u.box_max[2] = static_cast<float>(impl_->vol_d) * impl_->vol_pitch_um.z;
    u.box_max[3] = min_pitch;

    u.inv_pitch[0] = 1.0f / std::max(impl_->vol_pitch_um.x, 1e-5f);
    u.inv_pitch[1] = 1.0f / std::max(impl_->vol_pitch_um.y, 1e-5f);
    u.inv_pitch[2] = 1.0f / std::max(impl_->vol_pitch_um.z, 1e-5f);
    u.inv_pitch[3] = std::max(min_pitch * 1.15f, 1.0f);

    u.slice_normal[0] = params.slice_plane.normal.x;
    u.slice_normal[1] = params.slice_plane.normal.y;
    u.slice_normal[2] = params.slice_plane.normal.z;
    u.slice_normal[3] = params.slice_plane.distance_um;

    u.width  = w;
    u.height = h;
    u.vol_w  = impl_->vol_w;
    u.vol_h  = impl_->vol_h;
    u.vol_d  = impl_->vol_d;

    u.slice_enabled            = params.slice_plane.enabled ? 1u : 0u;
    u.slice_cross_section_only = params.slice_plane.render_cross_section_only ? 1u : 0u;
    u.color_mode               = static_cast<uint32_t>(params.render_config.color_mode);
    u.modality_palette         = params.modality_palette;
    u.use_modality_palette     = params.use_modality_palette ? 1u : 0u;
    u.enable_sdf_shells        = use_sdf ? 1u : 0u;
    u.armed_state              = params.armed_state;

    u.half_w                   = half_w;
    u.half_h                   = half_h;
    u.ray_step_size_um         = params.render_config.ray_step_size_um;
    u.max_steps                = params.render_config.max_steps_per_ray;
    u.early_termination_alpha  = params.render_config.early_termination_alpha;
    u.safety_floor_um          = params.safety_floor_um;
    u.min_sdf_um               = params.min_sdf_um;
    u.time_phase               = params.time_phase;

    u.bg_rgba[0] = static_cast<float>(params.render_config.background_color.r) / 255.0f;
    u.bg_rgba[1] = static_cast<float>(params.render_config.background_color.g) / 255.0f;
    u.bg_rgba[2] = static_cast<float>(params.render_config.background_color.b) / 255.0f;
    u.bg_rgba[3] = 1.0f;
    u.write_depth = write_depth ? 1u : 0u;

    if (!impl_->sync_volume_sdf_texture(use_sdf)) {
        return false;
    }

    const auto t0 = std::chrono::steady_clock::now();
    @autoreleasepool {
        id<MTLCommandBuffer> cmd = [rt.command_queue commandBuffer];
        id<MTLComputeCommandEncoder> enc = [cmd computeCommandEncoder];
        [enc setComputePipelineState:rt.raymarch_pso];
        [enc setTexture:impl_->vol_sdf_texture atIndex:0];
        [enc setBuffer:impl_->out_rgba_buffer offset:0 atIndex:0];
        [enc setBuffer:(write_depth ? impl_->out_depth_buffer : impl_->dummy_buffer) offset:0 atIndex:1];
        [enc setBytes:&u length:sizeof(u) atIndex:2];

        const MTLSize tg_size  = MTLSizeMake(16, 16, 1);
        const MTLSize tg_count = MTLSizeMake((w + 15) / 16, (h + 15) / 16, 1);
        [enc dispatchThreadgroups:tg_count threadsPerThreadgroup:tg_size];
        [enc endEncoding];

        [cmd commit];
        [cmd waitUntilCompleted];
    }

    std::memcpy(out_framebuffer.data(), [impl_->out_rgba_buffer contents], rgba_bytes);
    if (write_depth) {
        std::memcpy(out_framebuffer.depth_data(), [impl_->out_depth_buffer contents], pixel_count * sizeof(float));
    }

    const auto t1 = std::chrono::steady_clock::now();
    const double elapsed_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    impl_->last_gpu_ms.store(elapsed_ms, std::memory_order_release);
    if (out_gpu_ms) {
        *out_gpu_ms = elapsed_ms;
    }
    return true;
}

bool MetalGpuRaymarcher::dispatch_raymarch_rgba8(
    const MetalRaymarchParams& params,
    uint8_t* out_rgba8,
    double* out_gpu_ms) {
    const uint32_t w = params.render_config.width;
    const uint32_t h = params.render_config.height;
    if (!out_rgba8 || w == 0 || h == 0) {
        return false;
    }

    auto& rt = SharedMetalRuntime::instance();
    if (!rt.available) {
        return false;
    }

    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (!impl_->voxel_buffer || impl_->vol_w == 0 || impl_->vol_h == 0 || impl_->vol_d == 0) {
        return false;
    }

    const size_t rgba_bytes = static_cast<size_t>(w) * h * 4U;
    if (!impl_->ensure_buffer(impl_->out_rgba_buffer, impl_->out_rgba_bytes, rgba_bytes)) {
        return false;
    }

    const Vec3f forward = (params.camera.target - params.camera.eye).normalized();
    const Vec3f right   = forward.cross(params.camera.up).normalized();
    const Vec3f up      = right.cross(forward).normalized();

    const float fov_rad = params.camera.fov_y_degrees * (3.14159265358979323846f / 180.0f);
    const float half_h  = std::tan(fov_rad * 0.5f);
    const float aspect  = static_cast<float>(w) / static_cast<float>(h);
    const float half_w  = aspect * half_h;

    const float min_pitch = std::min({impl_->vol_pitch_um.x, impl_->vol_pitch_um.y, impl_->vol_pitch_um.z});
    const bool use_sdf = params.enable_sdf_shells && impl_->has_sdf &&
                         impl_->sdf_w == impl_->vol_w &&
                         impl_->sdf_h == impl_->vol_h &&
                         impl_->sdf_d == impl_->vol_d;

    ScRaymarchUniforms u{};
    u.cam_eye[0] = params.camera.eye.x;
    u.cam_eye[1] = params.camera.eye.y;
    u.cam_eye[2] = params.camera.eye.z;
    u.cam_eye[3] = 1.0f;

    u.cam_forward[0] = forward.x;
    u.cam_forward[1] = forward.y;
    u.cam_forward[2] = forward.z;

    u.cam_right[0] = right.x;
    u.cam_right[1] = right.y;
    u.cam_right[2] = right.z;

    u.cam_up[0] = up.x;
    u.cam_up[1] = up.y;
    u.cam_up[2] = up.z;

    u.box_max[0] = static_cast<float>(impl_->vol_w) * impl_->vol_pitch_um.x;
    u.box_max[1] = static_cast<float>(impl_->vol_h) * impl_->vol_pitch_um.y;
    u.box_max[2] = static_cast<float>(impl_->vol_d) * impl_->vol_pitch_um.z;
    u.box_max[3] = min_pitch;

    u.inv_pitch[0] = 1.0f / std::max(impl_->vol_pitch_um.x, 1e-5f);
    u.inv_pitch[1] = 1.0f / std::max(impl_->vol_pitch_um.y, 1e-5f);
    u.inv_pitch[2] = 1.0f / std::max(impl_->vol_pitch_um.z, 1e-5f);
    u.inv_pitch[3] = std::max(min_pitch * 1.15f, 1.0f);

    u.slice_normal[0] = params.slice_plane.normal.x;
    u.slice_normal[1] = params.slice_plane.normal.y;
    u.slice_normal[2] = params.slice_plane.normal.z;
    u.slice_normal[3] = params.slice_plane.distance_um;

    u.width  = w;
    u.height = h;
    u.vol_w  = impl_->vol_w;
    u.vol_h  = impl_->vol_h;
    u.vol_d  = impl_->vol_d;

    u.slice_enabled            = params.slice_plane.enabled ? 1u : 0u;
    u.slice_cross_section_only = params.slice_plane.render_cross_section_only ? 1u : 0u;
    u.color_mode               = static_cast<uint32_t>(params.render_config.color_mode);
    u.modality_palette         = params.modality_palette;
    u.use_modality_palette     = params.use_modality_palette ? 1u : 0u;
    u.enable_sdf_shells        = use_sdf ? 1u : 0u;
    u.armed_state              = params.armed_state;

    u.half_w                   = half_w;
    u.half_h                   = half_h;
    u.ray_step_size_um         = params.render_config.ray_step_size_um;
    u.max_steps                = params.render_config.max_steps_per_ray;
    u.early_termination_alpha  = params.render_config.early_termination_alpha;
    u.safety_floor_um          = params.safety_floor_um;
    u.min_sdf_um               = params.min_sdf_um;
    u.time_phase               = params.time_phase;

    u.bg_rgba[0] = static_cast<float>(params.render_config.background_color.r) / 255.0f;
    u.bg_rgba[1] = static_cast<float>(params.render_config.background_color.g) / 255.0f;
    u.bg_rgba[2] = static_cast<float>(params.render_config.background_color.b) / 255.0f;
    u.bg_rgba[3] = 1.0f;
    u.write_depth = 0u;

    if (!impl_->sync_volume_sdf_texture(use_sdf)) {
        return false;
    }

    const auto t0 = std::chrono::steady_clock::now();
    @autoreleasepool {
        id<MTLCommandBuffer> cmd = [rt.command_queue commandBuffer];
        id<MTLComputeCommandEncoder> enc = [cmd computeCommandEncoder];
        [enc setComputePipelineState:rt.raymarch_pso];
        [enc setTexture:impl_->vol_sdf_texture atIndex:0];
        [enc setBuffer:impl_->out_rgba_buffer offset:0 atIndex:0];
        [enc setBuffer:impl_->dummy_buffer offset:0 atIndex:1];
        [enc setBytes:&u length:sizeof(u) atIndex:2];

        const MTLSize tg_size  = MTLSizeMake(16, 16, 1);
        const MTLSize tg_count = MTLSizeMake((w + 15) / 16, (h + 15) / 16, 1);
        [enc dispatchThreadgroups:tg_count threadsPerThreadgroup:tg_size];
        [enc endEncoding];

        [cmd commit];
        [cmd waitUntilCompleted];
    }

    std::memcpy(out_rgba8, [impl_->out_rgba_buffer contents], rgba_bytes);

    const auto t1 = std::chrono::steady_clock::now();
    const double elapsed_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    impl_->last_gpu_ms.store(elapsed_ms, std::memory_order_release);
    if (out_gpu_ms) {
        *out_gpu_ms = elapsed_ms;
    }
    return true;
}

bool MetalGpuRaymarcher::dispatch_mpr_slice_rgba8(
    const MetalMprSliceParams& params,
    uint8_t* out_rgba8,
    double* out_gpu_ms) {
    if (!out_rgba8 || params.width == 0 || params.height == 0) {
        return false;
    }

    auto& rt = SharedMetalRuntime::instance();
    if (!rt.available) {
        return false;
    }

    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (!impl_->voxel_buffer || impl_->vol_w == 0 || impl_->vol_h == 0 || impl_->vol_d == 0) {
        return false;
    }

    const size_t rgba_bytes = static_cast<size_t>(params.width) * params.height * 4U;
    if (!impl_->ensure_buffer(impl_->out_rgba_buffer, impl_->out_rgba_bytes, rgba_bytes)) {
        return false;
    }

    const bool use_sdf = params.enable_sdf_rings && impl_->has_sdf &&
                         impl_->sdf_w == impl_->vol_w &&
                         impl_->sdf_h == impl_->vol_h &&
                         impl_->sdf_d == impl_->vol_d;

    ScMprUniforms u{};
    u.width            = params.width;
    u.height           = params.height;
    u.vol_w            = impl_->vol_w;
    u.vol_h            = impl_->vol_h;
    u.vol_d            = impl_->vol_d;
    u.plane_axis       = params.plane_axis;
    u.modality_palette = params.modality_palette;
    u.enable_sdf_rings = use_sdf ? 1u : 0u;
    u.slice_norm       = std::clamp(params.slice_norm, 0.0f, 1.0f);
    u.crosshair_u_norm = std::clamp(params.crosshair_u_norm, 0.0f, 1.0f);
    u.crosshair_v_norm = std::clamp(params.crosshair_v_norm, 0.0f, 1.0f);
    u.safety_floor_um  = params.safety_floor_um;
    u.min_sdf_um       = params.min_sdf_um;
    u.armed_state      = params.armed_state;
    u.time_phase       = params.time_phase;
    u.bg_rgba[0]       = static_cast<float>(params.background_color.r) / 255.0f;
    u.bg_rgba[1]       = static_cast<float>(params.background_color.g) / 255.0f;
    u.bg_rgba[2]       = static_cast<float>(params.background_color.b) / 255.0f;
    u.bg_rgba[3]       = 1.0f;

    if (!impl_->sync_volume_sdf_texture(use_sdf)) {
        return false;
    }

    const auto t0 = std::chrono::steady_clock::now();
    @autoreleasepool {
        id<MTLCommandBuffer> cmd = [rt.command_queue commandBuffer];
        id<MTLComputeCommandEncoder> enc = [cmd computeCommandEncoder];
        [enc setComputePipelineState:rt.mpr_slice_pso];
        [enc setTexture:impl_->vol_sdf_texture atIndex:0];
        [enc setBuffer:impl_->out_rgba_buffer offset:0 atIndex:0];
        [enc setBytes:&u length:sizeof(u) atIndex:1];

        const MTLSize tg_size  = MTLSizeMake(16, 16, 1);
        const MTLSize tg_count = MTLSizeMake((params.width + 15) / 16, (params.height + 15) / 16, 1);
        [enc dispatchThreadgroups:tg_count threadsPerThreadgroup:tg_size];
        [enc endEncoding];

        [cmd commit];
        [cmd waitUntilCompleted];
    }

    std::memcpy(out_rgba8, [impl_->out_rgba_buffer contents], rgba_bytes);

    const auto t1 = std::chrono::steady_clock::now();
    const double elapsed_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    impl_->last_gpu_ms.store(elapsed_ms, std::memory_order_release);
    if (out_gpu_ms) {
        *out_gpu_ms = elapsed_ms;
    }
    return true;
}

} // namespace SurgicalCore::Renderer::Metal
