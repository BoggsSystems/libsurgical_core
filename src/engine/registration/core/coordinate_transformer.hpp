#pragma once

#include "registration_interface.hpp"

namespace SurgicalCore::Registration {

// Coordinate transformer linking microscopic LC-OCT space (um) to macroscopic surgical space (mm)
class CoordinateTransformer : public ICoordinateTransformer {
public:
    CoordinateTransformer();
    ~CoordinateTransformer() override = default;

    void set_micro_to_macro_rigid(const Matrix4x4f& xform) override;
    [[nodiscard]] Matrix4x4f get_micro_to_macro_rigid() const noexcept override;

    [[nodiscard]] Point3D transform_micro_to_macro(const Point3D& micro_um) const override;
    [[nodiscard]] Point3D transform_macro_to_micro(const Point3D& macro_mm) const override;

private:
    Matrix4x4f micro_to_macro_{Matrix4x4f::identity()};
    Matrix4x4f macro_to_micro_{Matrix4x4f::identity()};
};

} // namespace SurgicalCore::Registration
