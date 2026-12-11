#pragma once

#include "sensor_driver_interface.hpp"
#include "telemetry_sink_interface.hpp"
#include "surgical_core/robotics/robot_arm_driver_interface.hpp"

#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace SurgicalCore::HAL {

/**
 * @brief Lightweight, non-throwing flat JSON key-value parser for driver configs.
 */
class JsonConfigParser {
public:
    explicit JsonConfigParser(std::string_view json_text) noexcept
        : json_(json_text) {}

    [[nodiscard]] std::string get_string(
        std::string_view key,
        const std::string& default_val = {}) const;
    [[nodiscard]] int64_t get_int(
        std::string_view key,
        int64_t default_val = 0) const noexcept;
    [[nodiscard]] uint64_t get_uint(
        std::string_view key,
        uint64_t default_val = 0ULL) const noexcept;
    [[nodiscard]] float get_float(
        std::string_view key,
        float default_val = 0.0f) const noexcept;
    [[nodiscard]] bool get_bool(
        std::string_view key,
        bool default_val = false) const noexcept;

private:
    [[nodiscard]] bool find_value_slice(
        std::string_view key,
        std::string_view& out_raw,
        bool& out_is_string) const noexcept;

    std::string_view json_;
};

/**
 * @brief Thread-safe factory and dynamic `dlopen` plugin registry for lab drivers & sinks.
 */
class HalDriverRegistry {
public:
    using SensorDriverFactory =
        std::function<std::shared_ptr<ISensorDriver>(const std::string& json_config)>;
    using RobotArmDriverFactory =
        std::function<std::shared_ptr<Robotics::IRobotArmDriver>(const std::string& json_config)>;
    using TelemetrySinkFactory =
        std::function<std::shared_ptr<ITelemetrySink>(const std::string& json_config)>;

    using HalPluginRegisterFn = bool (*)(HalDriverRegistry* registry);

    HalDriverRegistry();
    ~HalDriverRegistry();

    HalDriverRegistry(const HalDriverRegistry&) = delete;
    HalDriverRegistry& operator=(const HalDriverRegistry&) = delete;

    [[nodiscard]] static HalDriverRegistry& instance();

    bool register_sensor_driver(std::string driver_id, SensorDriverFactory factory);
    [[nodiscard]] std::shared_ptr<ISensorDriver> create_sensor_driver(
        const std::string& driver_id,
        const std::string& json_config = "{}") const;
    [[nodiscard]] bool has_sensor_driver(const std::string& driver_id) const;
    [[nodiscard]] std::vector<std::string> registered_sensor_ids() const;

    bool register_robot_arm_driver(std::string driver_id, RobotArmDriverFactory factory);
    [[nodiscard]] std::shared_ptr<Robotics::IRobotArmDriver> create_robot_arm_driver(
        const std::string& driver_id,
        const std::string& json_config = "{}") const;
    [[nodiscard]] bool has_robot_arm_driver(const std::string& driver_id) const;
    [[nodiscard]] std::vector<std::string> registered_robot_arm_ids() const;

    bool register_telemetry_sink(std::string sink_id, TelemetrySinkFactory factory);
    [[nodiscard]] std::shared_ptr<ITelemetrySink> create_telemetry_sink(
        const std::string& sink_id,
        const std::string& json_config = "{}") const;
    [[nodiscard]] bool has_telemetry_sink(const std::string& sink_id) const;
    [[nodiscard]] std::vector<std::string> registered_telemetry_sink_ids() const;

    /// Loads a shared library via `dlopen` and invokes `sc_register_hal_plugin(this)`.
    bool load_plugin_library(const std::string& shared_lib_path, std::string& out_error);

private:
    void register_builtin_hal_drivers();

    mutable std::mutex mutex_;
    std::unordered_map<std::string, SensorDriverFactory> sensor_factories_;
    std::unordered_map<std::string, RobotArmDriverFactory> arm_factories_;
    std::unordered_map<std::string, TelemetrySinkFactory> sink_factories_;
    std::vector<void*> loaded_handles_;
};

} // namespace SurgicalCore::HAL
