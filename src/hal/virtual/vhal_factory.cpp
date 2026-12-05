#include "vhal_factory.hpp"
#include "virtual_framegrabber.hpp"
#include "virtual_fpga_bus.hpp"
#include "virtual_stereo_camera.hpp"

namespace SurgicalCore::HAL {

std::shared_ptr<IFrameGrabber> VHALFactory::create_framegrabber(const FrameGrabberConfig& config) {
    auto fg = std::make_shared<VirtualFrameGrabber>();
    fg->configure(config);
    return fg;
}

std::shared_ptr<IFPGABus> VHALFactory::create_fpga(uint32_t watchdog_timeout_ms) {
    return std::make_shared<VirtualFPGABus>(watchdog_timeout_ms);
}

std::shared_ptr<IStereoCameraStreamer> VHALFactory::create_stereo_camera(uint32_t width, uint32_t height, uint32_t fps) {
    auto cam = std::make_shared<VirtualStereoCamera>();
    cam->configure(width, height, fps);
    return cam;
}

VirtualHardwareChassis VHALFactory::create_chassis() {
    VirtualHardwareChassis chassis;
    chassis.framegrabber = create_framegrabber();
    chassis.fpga = create_fpga();
    chassis.stereo_camera = create_stereo_camera();
    return chassis;
}

} // namespace SurgicalCore::HAL
