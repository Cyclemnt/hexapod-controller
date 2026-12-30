#pragma once
// Parsing of the <param> strings coming from the URDF.
#include <charconv>
#include <cmath>
#include <limits>
#include <string>
#include <type_traits>

#include <rclcpp/logging.hpp>

namespace hexapod::hardware {

template <typename T>
bool parse(std::string text, T& out) {
    if (!text.empty() && text.front() == '+') text.erase(0, 1);
    const char* end = text.data() + text.size();
    const auto result = std::from_chars(text.data(), end, out);
    return result.ec == std::errc{} && result.ptr == end;
}

inline bool parse(const std::string& text, bool& out) {
    out = text == "true" || text == "True" || text == "1";
    return out || text == "false" || text == "False" || text == "0";
}

/// Optional parameter: keeps `value` when absent, returns false when invalid or below `min`.
template <typename Map, typename T>
bool readParam(const Map& map, const char* name, T& value, T min = std::numeric_limits<T>::lowest()) {
    const auto it = map.find(name);
    if (it == map.end()) return true;
    T parsed{};
    bool ok = parse(it->second, parsed) && parsed >= min;
    if constexpr (std::is_floating_point_v<T>) ok = ok && std::isfinite(parsed);
    if (ok) {
        value = parsed;
    } else {
        RCLCPP_ERROR(rclcpp::get_logger("HexapodSystemHardware"), "Invalid parameter '%s'='%s'.", name,
                     it->second.c_str());
    }
    return ok;
}

}  // namespace hexapod::hardware
