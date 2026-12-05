#pragma once

#include "framegrabber_interface.hpp"
#include "fpga_bus_interface.hpp"
#include "stereo_camera_interface.hpp"
#include <memory>

namespace SurgicalCore::HAL {

struct VirtualHardwareChassis {
    std::shared_ptr<IFrameGrabber> framegrabber;
    std::shared_ptr<IFPGABus> fpga;
    std::shared_ptr<IStereoCameraStreamer> stereo_camera;
};

class VHALFactory {
public:
    static std::shared_ptr<IFrameGrabber> create_framegrabber(const FrameGrabberConfig& config = {});
    static std::shared_ptr<IFPGABus> create_fpga(uint32_t watchdog_timeout_ms = 10);
    static std::shared_ptr<IStereoCameraStreamer> create_stereo_camera(uint32_t width = 1920, uint32_t height = 1080, uint32_t fps = 120);

    static VirtualHardwareChassis create_chassis();
};

} // namespace SurgicalCore::HAL
