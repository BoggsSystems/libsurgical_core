#include "hal_driver_registry.hpp"
#include "physical_sensor_drivers.hpp"
#include "multimodal_sensor_twins.hpp"
#include "lab_adapters/openigtlink_driver.hpp"
#include "lab_adapters/thorlabs_oct_driver.hpp"
#include "lab_adapters/verasonics_us_driver.hpp"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <dlfcn.h>

namespace SurgicalCore::HAL {

namespace {

size_t skip_ws(std::string_view s, size_t pos) noexcept {
    while (pos < s.size() && std::isspace(static_cast<unsigned char>(s[pos]))) {
        ++pos;
    }
    return pos;
}

size_t scan_json_string_end(std::string_view s, size_t open_quote) noexcept {
    size_t i = open_quote + 1U;
    while (i < s.size()) {
        if (s[i] == '\\') {
            i += 2U;
            continue;
        }
        if (s[i] == '"') {
            return i;
        }
        ++i;
    }
    return std::string_view::npos;
}

size_t skip_json_value(std::string_view s, size_t pos) noexcept {
    pos = skip_ws(s, pos);
    if (pos >= s.size()) {
        return pos;
    }
    if (s[pos] == '"') {
        const size_t end = scan_json_string_end(s, pos);
        return (end == std::string_view::npos) ? s.size() : (end + 1U);
    }
    if (s[pos] == '{' || s[pos] == '[') {
        int depth = 0;
        size_t i = pos;
        while (i < s.size()) {
            if (s[i] == '"') {
                const size_t end = scan_json_string_end(s, i);
                if (end == std::string_view::npos) {
                    return s.size();
                }
                i = end + 1U;
                continue;
            }
            if (s[i] == '{' || s[i] == '[') {
                ++depth;
            } else if (s[i] == '}' || s[i] == ']') {
                --depth;
                if (depth <= 0) {
                    return i + 1U;
                }
            }
            ++i;
        }
        return s.size();
    }
    size_t i = pos;
    while (i < s.size() && s[i] != ',' && s[i] != '}' && s[i] != ']' &&
           !std::isspace(static_cast<unsigned char>(s[i]))) {
        ++i;
    }
    return i;
}

} // namespace

bool JsonConfigParser::find_value_slice(
    std::string_view key,
    std::string_view& out_raw,
    bool& out_is_string) const noexcept
{
    if (json_.empty() || key.empty()) {
        return false;
    }
    size_t pos = skip_ws(json_, 0U);
    if (pos >= json_.size() || json_[pos] != '{') {
        return false;
    }
    ++pos;

    while (pos < json_.size()) {
        pos = skip_ws(json_, pos);
        if (pos >= json_.size() || json_[pos] == '}') {
            return false;
        }
        if (json_[pos] == ',') {
            ++pos;
            continue;
        }
        if (json_[pos] != '"') {
            return false;
        }
        const size_t key_end = scan_json_string_end(json_, pos);
        if (key_end == std::string_view::npos) {
            return false;
        }
        const std::string_view cur_key = json_.substr(pos + 1U, key_end - pos - 1U);
        pos = skip_ws(json_, key_end + 1U);
        if (pos >= json_.size() || json_[pos] != ':') {
            return false;
        }
        pos = skip_ws(json_, pos + 1U);
        if (pos >= json_.size()) {
            return false;
        }

        const size_t val_end = skip_json_value(json_, pos);
        if (cur_key == key) {
            if (json_[pos] == '"' && val_end >= pos + 2U) {
                out_is_string = true;
                out_raw = json_.substr(pos + 1U, val_end - pos - 2U);
            } else {
                out_is_string = false;
                out_raw = json_.substr(pos, val_end - pos);
            }
            return true;
        }
        pos = val_end;
    }
    return false;
}

std::string JsonConfigParser::get_string(
    std::string_view key,
    const std::string& default_val) const
{
    std::string_view raw{};
    bool is_str = false;
    if (!find_value_slice(key, raw, is_str) || !is_str) {
        return default_val;
    }
    std::string result;
    result.reserve(raw.size());
    for (size_t i = 0; i < raw.size(); ++i) {
        if (raw[i] == '\\' && i + 1U < raw.size()) {
            const char esc = raw[i + 1U];
            if (esc == '"' || esc == '\\' || esc == '/') {
                result.push_back(esc);
                ++i;
                continue;
            }
            if (esc == 'n') {
                result.push_back('\n');
                ++i;
                continue;
            }
            if (esc == 't') {
                result.push_back('\t');
                ++i;
                continue;
            }
        }
        result.push_back(raw[i]);
    }
    return result;
}

int64_t JsonConfigParser::get_int(std::string_view key, int64_t default_val) const noexcept {
    std::string_view raw{};
    bool is_str = false;
    if (!find_value_slice(key, raw, is_str) || is_str || raw.empty()) {
        return default_val;
    }
    char buf[64]{};
    const size_t n = std::min(raw.size(), sizeof(buf) - 1U);
    for (size_t i = 0; i < n; ++i) {
        buf[i] = raw[i];
    }
    char* end_ptr = nullptr;
    const long long parsed = std::strtoll(buf, &end_ptr, 10);
    if (end_ptr == buf || *end_ptr != '\0') {
        return default_val;
    }
    return static_cast<int64_t>(parsed);
}

uint64_t JsonConfigParser::get_uint(std::string_view key, uint64_t default_val) const noexcept {
    std::string_view raw{};
    bool is_str = false;
    if (!find_value_slice(key, raw, is_str) || is_str || raw.empty() || raw[0] == '-') {
        return default_val;
    }
    char buf[64]{};
    const size_t n = std::min(raw.size(), sizeof(buf) - 1U);
    for (size_t i = 0; i < n; ++i) {
        buf[i] = raw[i];
    }
    char* end_ptr = nullptr;
    const unsigned long long parsed = std::strtoull(buf, &end_ptr, 10);
    if (end_ptr == buf || *end_ptr != '\0') {
        return default_val;
    }
    return static_cast<uint64_t>(parsed);
}

float JsonConfigParser::get_float(std::string_view key, float default_val) const noexcept {
    std::string_view raw{};
    bool is_str = false;
    if (!find_value_slice(key, raw, is_str) || is_str || raw.empty()) {
        return default_val;
    }
    char buf[64]{};
    const size_t n = std::min(raw.size(), sizeof(buf) - 1U);
    for (size_t i = 0; i < n; ++i) {
        buf[i] = raw[i];
    }
    char* end_ptr = nullptr;
    const float parsed = std::strtof(buf, &end_ptr);
    if (end_ptr == buf || *end_ptr != '\0') {
        return default_val;
    }
    return parsed;
}

bool JsonConfigParser::get_bool(std::string_view key, bool default_val) const noexcept {
    std::string_view raw{};
    bool is_str = false;
    if (!find_value_slice(key, raw, is_str) || is_str) {
        return default_val;
    }
    if (raw == "true") {
        return true;
    }
    if (raw == "false") {
        return false;
    }
    return default_val;
}

HalDriverRegistry::HalDriverRegistry() {
    register_builtin_hal_drivers();
}

HalDriverRegistry::~HalDriverRegistry() {
    std::lock_guard<std::mutex> lock(mutex_);
    for (void* handle : loaded_handles_) {
        if (handle) {
            (void)::dlclose(handle);
        }
    }
    loaded_handles_.clear();
}

HalDriverRegistry& HalDriverRegistry::instance() {
    static HalDriverRegistry g_instance;
    return g_instance;
}

void HalDriverRegistry::register_builtin_hal_drivers() {
    sensor_factories_.emplace("udp_10gbe_sc10", [](const std::string& json_cfg) -> std::shared_ptr<ISensorDriver> {
        JsonConfigParser p(json_cfg);
        Udp10GbeDriverConfig cfg{};
        cfg.bind_ipv4 = p.get_string("bind_ipv4", cfg.bind_ipv4);
        cfg.bind_port = static_cast<uint16_t>(p.get_uint("bind_port", cfg.bind_port));
        cfg.nominal_rate_hz = static_cast<uint32_t>(p.get_uint("nominal_rate_hz", cfg.nominal_rate_hz));
        cfg.spawn_rx_thread = p.get_bool("spawn_rx_thread", cfg.spawn_rx_thread);
        return std::make_shared<Udp10GbeSensorDriver>(cfg);
    });

    sensor_factories_.emplace("gmsl_camera", [](const std::string& json_cfg) -> std::shared_ptr<ISensorDriver> {
        JsonConfigParser p(json_cfg);
        GmslCameraDriverConfig cfg{};
        cfg.shm_name = p.get_string("shm_name", cfg.shm_name);
        cfg.v4l2_device_path = p.get_string("v4l2_device_path", cfg.v4l2_device_path);
        cfg.nominal_rate_hz = static_cast<uint32_t>(p.get_uint("nominal_rate_hz", cfg.nominal_rate_hz));
        cfg.width = static_cast<uint32_t>(p.get_uint("width", cfg.width));
        cfg.height = static_cast<uint32_t>(p.get_uint("height", cfg.height));
        return std::make_shared<ShmOrV4l2GmslCameraDriver>(cfg);
    });

    sensor_factories_.emplace("udp_tracker_sctb", [](const std::string& json_cfg) -> std::shared_ptr<ISensorDriver> {
        JsonConfigParser p(json_cfg);
        UdpTrackerForceBioConfig cfg{};
        cfg.bind_ipv4 = p.get_string("bind_ipv4", cfg.bind_ipv4);
        cfg.bind_port = static_cast<uint16_t>(p.get_uint("bind_port", cfg.bind_port));
        cfg.nominal_rate_hz = static_cast<uint32_t>(p.get_uint("nominal_rate_hz", cfg.nominal_rate_hz));
        return std::make_shared<UdpTrackerForceBioDriver>(cfg);
    });

    sensor_factories_.emplace("oct_volumetric", [](const std::string&) {
        return std::make_shared<OctVolumetricSensorTwin>();
    });
    sensor_factories_.emplace("ultrasound_3d_pa", [](const std::string&) {
        return std::make_shared<Ultrasound3DSensorTwin>();
    });
    sensor_factories_.emplace("fluorescence_hyper", [](const std::string&) {
        return std::make_shared<FluorescenceRgbdSensorTwin>();
    });
    sensor_factories_.emplace("intraluminal_ivus", [](const std::string&) {
        return std::make_shared<IntraluminalIvusSensorTwin>();
    });
    sensor_factories_.emplace("optical_tracker_6d", [](const std::string&) {
        return std::make_shared<OpticalTracker6DSensorTwin>();
    });
    sensor_factories_.emplace("force_bio_telemetry", [](const std::string&) {
        return std::make_shared<ForceEcgTelemetryTwin>();
    });

    sensor_factories_.emplace("openigtlink_client", [](const std::string& json_cfg) -> std::shared_ptr<ISensorDriver> {
        return create_openigtlink_client_from_json(json_cfg);
    });
    sensor_factories_.emplace("thorlabs_oct", [](const std::string& json_cfg) -> std::shared_ptr<ISensorDriver> {
        return create_thorlabs_oct_from_json(json_cfg);
    });
    sensor_factories_.emplace("verasonics_us", [](const std::string& json_cfg) -> std::shared_ptr<ISensorDriver> {
        return create_verasonics_us_from_json(json_cfg);
    });

    sink_factories_.emplace("openigtlink_server", [](const std::string& json_cfg) -> std::shared_ptr<ITelemetrySink> {
        return create_openigtlink_server_from_json(json_cfg);
    });
}

bool HalDriverRegistry::register_sensor_driver(std::string driver_id, SensorDriverFactory factory) {
    if (driver_id.empty() || !factory) {
        return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    sensor_factories_[std::move(driver_id)] = std::move(factory);
    return true;
}

std::shared_ptr<ISensorDriver> HalDriverRegistry::create_sensor_driver(
    const std::string& driver_id,
    const std::string& json_config) const
{
    SensorDriverFactory fn;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto it = sensor_factories_.find(driver_id);
        if (it == sensor_factories_.end()) {
            return nullptr;
        }
        fn = it->second;
    }
    return fn(json_config);
}

bool HalDriverRegistry::has_sensor_driver(const std::string& driver_id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return sensor_factories_.find(driver_id) != sensor_factories_.end();
}

std::vector<std::string> HalDriverRegistry::registered_sensor_ids() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<std::string> ids;
    ids.reserve(sensor_factories_.size());
    for (const auto& [k, _] : sensor_factories_) {
        ids.push_back(k);
    }
    std::sort(ids.begin(), ids.end());
    return ids;
}

bool HalDriverRegistry::register_robot_arm_driver(
    std::string driver_id,
    RobotArmDriverFactory factory)
{
    if (driver_id.empty() || !factory) {
        return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    arm_factories_[std::move(driver_id)] = std::move(factory);
    return true;
}

std::shared_ptr<Robotics::IRobotArmDriver> HalDriverRegistry::create_robot_arm_driver(
    const std::string& driver_id,
    const std::string& json_config) const
{
    RobotArmDriverFactory fn;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto it = arm_factories_.find(driver_id);
        if (it == arm_factories_.end()) {
            return nullptr;
        }
        fn = it->second;
    }
    return fn(json_config);
}

bool HalDriverRegistry::has_robot_arm_driver(const std::string& driver_id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return arm_factories_.find(driver_id) != arm_factories_.end();
}

std::vector<std::string> HalDriverRegistry::registered_robot_arm_ids() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<std::string> ids;
    ids.reserve(arm_factories_.size());
    for (const auto& [k, _] : arm_factories_) {
        ids.push_back(k);
    }
    std::sort(ids.begin(), ids.end());
    return ids;
}

bool HalDriverRegistry::register_telemetry_sink(
    std::string sink_id,
    TelemetrySinkFactory factory)
{
    if (sink_id.empty() || !factory) {
        return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    sink_factories_[std::move(sink_id)] = std::move(factory);
    return true;
}

std::shared_ptr<ITelemetrySink> HalDriverRegistry::create_telemetry_sink(
    const std::string& sink_id,
    const std::string& json_config) const
{
    TelemetrySinkFactory fn;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto it = sink_factories_.find(sink_id);
        if (it == sink_factories_.end()) {
            return nullptr;
        }
        fn = it->second;
    }
    return fn(json_config);
}

bool HalDriverRegistry::has_telemetry_sink(const std::string& sink_id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return sink_factories_.find(sink_id) != sink_factories_.end();
}

std::vector<std::string> HalDriverRegistry::registered_telemetry_sink_ids() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<std::string> ids;
    ids.reserve(sink_factories_.size());
    for (const auto& [k, _] : sink_factories_) {
        ids.push_back(k);
    }
    std::sort(ids.begin(), ids.end());
    return ids;
}

bool HalDriverRegistry::load_plugin_library(
    const std::string& shared_lib_path,
    std::string& out_error)
{
    out_error.clear();
    if (shared_lib_path.empty()) {
        out_error = "Empty plugin shared library path";
        return false;
    }

    (void)::dlerror();
    void* handle = ::dlopen(shared_lib_path.c_str(), RTLD_NOW | RTLD_LOCAL);
    if (!handle) {
        const char* err = ::dlerror();
        out_error = err ? std::string(err) : ("dlopen failed for " + shared_lib_path);
        return false;
    }

    (void)::dlerror();
    void* sym = ::dlsym(handle, "sc_register_hal_plugin");
    const char* sym_err = ::dlerror();
    if (!sym || sym_err) {
        out_error = sym_err ? std::string(sym_err) : "Missing symbol sc_register_hal_plugin";
        (void)::dlclose(handle);
        return false;
    }

    auto reg_fn = reinterpret_cast<HalPluginRegisterFn>(sym);
    if (!reg_fn(this)) {
        out_error = "sc_register_hal_plugin returned false for " + shared_lib_path;
        (void)::dlclose(handle);
        return false;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    loaded_handles_.push_back(handle);
    return true;
}

} // namespace SurgicalCore::HAL
