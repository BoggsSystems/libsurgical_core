#include "coordinate_transformer.hpp"

namespace SurgicalCore::Registration {

CoordinateTransformer::CoordinateTransformer() {
    set_micro_to_macro_rigid(Matrix4x4f::identity());
}

void CoordinateTransformer::set_micro_to_macro_rigid(const Matrix4x4f& xform) {
    micro_to_macro_ = xform;
    macro_to_micro_ = xform.inverse_rigid();
}

Matrix4x4f CoordinateTransformer::get_micro_to_macro_rigid() const noexcept {
    return micro_to_macro_;
}

Point3D CoordinateTransformer::transform_micro_to_macro(const Point3D& micro_um) const {
    // 1. Scale from micrometers to millimeters
    Point3D micro_mm{micro_um.x * 0.001f, micro_um.y * 0.001f, micro_um.z * 0.001f};

    // 2. Apply rigid handpiece-to-patient docking transform
    return micro_to_macro_.transform_point(micro_mm);
}

Point3D CoordinateTransformer::transform_macro_to_micro(const Point3D& macro_mm) const {
    // 1. Apply inverse docking transform
    Point3D local_mm = macro_to_micro_.transform_point(macro_mm);

    // 2. Scale back to micrometers
    return Point3D{local_mm.x * 1000.0f, local_mm.y * 1000.0f, local_mm.z * 1000.0f};
}

} // namespace SurgicalCore::Registration
