#include "indooruav_waypoint_manager/waypoint_post_processor.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <limits>
#include <regex>
#include <sstream>

#include <ros/ros.h>

namespace indooruav_waypoint_manager
{
namespace
{

std::string dbl(double value, int precision = 6)
{
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(precision) << value;
    return oss.str();
}

std::string jsonStr(const std::string& value)
{
    std::string out;
    out.reserve(value.size() + 2);
    out += '"';
    for (char c : value) {
        if (c == '"') out += "\\\"";
        else if (c == '\\') out += "\\\\";
        else out += c;
    }
    out += '"';
    return out;
}

} // namespace

WaypointPostProcessor::WaypointPostProcessor(const std::string& input_path,
                                             const std::string& output_path,
                                             double             min_distance_cm,
                                             double             interp_step_cm)
    : input_path_(input_path)
    , output_path_(output_path)
    , min_distance_m_(std::max(0.0, min_distance_cm) / 100.0)
    , interp_step_m_(std::max(0.0, interp_step_cm) / 100.0)
{}

bool WaypointPostProcessor::run() const
{
    std::vector<Waypoint> raw_waypoints;
    if (!readWaypoints(input_path_, raw_waypoints)) {
        return false;
    }

    const auto filtered_waypoints = filterNearbyWaypoints(raw_waypoints);
    const auto processed_waypoints = interpolateWaypoints(filtered_waypoints);

    if (!writeWaypoints(output_path_, processed_waypoints)) {
        return false;
    }

    ROS_INFO_STREAM("[WaypointPostProcessor] 原始点数=" << raw_waypoints.size()
                    << "  剔近后点数=" << filtered_waypoints.size()
                    << "  处理后点数=" << processed_waypoints.size());
    ROS_INFO_STREAM("[WaypointPostProcessor] 输出文件: " << output_path_);
    return true;
}

bool WaypointPostProcessor::readWaypoints(const std::string& path,
                                          std::vector<Waypoint>& waypoints)
{
    std::ifstream ifs(path);
    if (!ifs.is_open()) {
        ROS_ERROR_STREAM("[WaypointPostProcessor] 无法打开输入文件: " << path);
        return false;
    }

    std::ostringstream buffer;
    buffer << ifs.rdbuf();
    const std::string content = buffer.str();

    const std::size_t waypoints_pos = content.find("\"waypoints\"");
    const std::size_t array_begin = content.find('[', waypoints_pos);
    const std::size_t array_end = content.rfind(']');
    if (waypoints_pos == std::string::npos ||
        array_begin == std::string::npos ||
        array_end == std::string::npos ||
        array_end <= array_begin) {
        ROS_ERROR_STREAM("[WaypointPostProcessor] waypoints.json 格式无效: " << path);
        return false;
    }

    const std::string array_content =
        content.substr(array_begin + 1, array_end - array_begin - 1);
    const std::regex object_pattern(R"(\{[^{}]*\})");

    for (std::sregex_iterator it(array_content.begin(), array_content.end(), object_pattern);
         it != std::sregex_iterator(); ++it) {
        const std::string object_text = it->str();

        Waypoint wp;
        if (!extractDouble(object_text, "x_m", wp.x_m) ||
            !extractDouble(object_text, "y_m", wp.y_m) ||
            !extractDouble(object_text, "z_m", wp.z_m) ||
            !extractDouble(object_text, "q_x", wp.q_x) ||
            !extractDouble(object_text, "q_y", wp.q_y) ||
            !extractDouble(object_text, "q_z", wp.q_z) ||
            !extractDouble(object_text, "q_w", wp.q_w) ||
            !extractString(object_text, "time", wp.time)) {
            ROS_ERROR_STREAM("[WaypointPostProcessor] 解析航点失败: " << object_text);
            return false;
        }

        waypoints.push_back(wp);
    }

    if (waypoints.empty()) {
        ROS_WARN_STREAM("[WaypointPostProcessor] 输入文件未包含航点: " << path);
    }

    return true;
}

bool WaypointPostProcessor::writeWaypoints(const std::string& path,
                                           const std::vector<Waypoint>& waypoints)
{
    std::ofstream ofs(path);
    if (!ofs.is_open()) {
        ROS_ERROR_STREAM("[WaypointPostProcessor] 无法打开输出文件: " << path);
        return false;
    }

    ofs << "{\n";
    ofs << "  \"waypoints\": [\n";

    for (std::size_t i = 0; i < waypoints.size(); ++i) {
        const auto& wp = waypoints[i];
        ofs << "    {\n";
        ofs << "      \"x_m\":       " << dbl(wp.x_m) << ",\n";
        ofs << "      \"y_m\":       " << dbl(wp.y_m) << ",\n";
        ofs << "      \"z_m\":       " << dbl(wp.z_m) << ",\n";
        ofs << "      \"q_x\":       " << dbl(wp.q_x) << ",\n";
        ofs << "      \"q_y\":       " << dbl(wp.q_y) << ",\n";
        ofs << "      \"q_z\":       " << dbl(wp.q_z) << ",\n";
        ofs << "      \"q_w\":       " << dbl(wp.q_w) << ",\n";
        ofs << "      \"time\":      " << jsonStr(wp.time) << "\n";
        ofs << "    }";
        if (i + 1 < waypoints.size()) {
            ofs << ",";
        }
        ofs << "\n";
    }

    ofs << "  ]\n";
    ofs << "}\n";

    return true;
}

std::vector<Waypoint> WaypointPostProcessor::filterNearbyWaypoints(
    const std::vector<Waypoint>& raw_waypoints) const
{
    if (raw_waypoints.empty() || min_distance_m_ <= 0.0) {
        return raw_waypoints;
    }

    std::vector<Waypoint> filtered_waypoints;
    filtered_waypoints.reserve(raw_waypoints.size());
    filtered_waypoints.push_back(raw_waypoints.front());

    for (std::size_t i = 1; i < raw_waypoints.size(); ++i) {
        if (distance3D(raw_waypoints[i], filtered_waypoints.back()) >= min_distance_m_) {
            filtered_waypoints.push_back(raw_waypoints[i]);
        }
    }

    return filtered_waypoints;
}

std::vector<Waypoint> WaypointPostProcessor::interpolateWaypoints(
    const std::vector<Waypoint>& filtered_waypoints) const
{
    if (filtered_waypoints.empty()) {
        return {};
    }

    if (interp_step_m_ <= 0.0 || filtered_waypoints.size() == 1U) {
        return filtered_waypoints;
    }

    std::vector<Waypoint> interpolated_waypoints;
    interpolated_waypoints.reserve(filtered_waypoints.size());
    interpolated_waypoints.push_back(filtered_waypoints.front());

    for (std::size_t i = 0; i + 1 < filtered_waypoints.size(); ++i) {
        const Waypoint& start = filtered_waypoints[i];
        const Waypoint& end = filtered_waypoints[i + 1];
        const double segment_distance = distance3D(start, end);

        if (segment_distance <= interp_step_m_ ||
            segment_distance <= std::numeric_limits<double>::epsilon()) {
            interpolated_waypoints.push_back(end);
            continue;
        }

        const std::size_t segment_count = static_cast<std::size_t>(
            std::ceil(segment_distance / interp_step_m_));

        for (std::size_t step_index = 1; step_index < segment_count; ++step_index) {
            const double t = static_cast<double>(step_index) /
                             static_cast<double>(segment_count);
            interpolated_waypoints.push_back(interpolateWaypoint(start, end, t));
        }

        interpolated_waypoints.push_back(end);
    }

    return interpolated_waypoints;
}

Waypoint WaypointPostProcessor::interpolateWaypoint(const Waypoint& start,
                                                    const Waypoint& end,
                                                    double          t) const
{
    Waypoint waypoint;
    waypoint.x_m = start.x_m + (end.x_m - start.x_m) * t;
    waypoint.y_m = start.y_m + (end.y_m - start.y_m) * t;
    waypoint.z_m = start.z_m + (end.z_m - start.z_m) * t;

    const Quaternion start_q{start.q_x, start.q_y, start.q_z, start.q_w};
    const Quaternion end_q{end.q_x, end.q_y, end.q_z, end.q_w};
    const Quaternion interp_q = slerpQuaternion(start_q, end_q, t);
    waypoint.q_x = interp_q.x;
    waypoint.q_y = interp_q.y;
    waypoint.q_z = interp_q.z;
    waypoint.q_w = interp_q.w;

    waypoint.time = interpolateTimestamp(start.time, end.time, t);
    return waypoint;
}

double WaypointPostProcessor::distance3D(const Waypoint& a, const Waypoint& b)
{
    const double dx = a.x_m - b.x_m;
    const double dy = a.y_m - b.y_m;
    const double dz = a.z_m - b.z_m;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

WaypointPostProcessor::Quaternion
WaypointPostProcessor::normalizeQuaternion(const Quaternion& q)
{
    const double norm = std::sqrt(q.x * q.x + q.y * q.y +
                                  q.z * q.z + q.w * q.w);
    if (norm <= std::numeric_limits<double>::epsilon()) {
        return Quaternion{};
    }

    return Quaternion{q.x / norm, q.y / norm, q.z / norm, q.w / norm};
}

WaypointPostProcessor::Quaternion
WaypointPostProcessor::slerpQuaternion(const Quaternion& start,
                                       const Quaternion& end,
                                       double            t)
{
    Quaternion q1 = normalizeQuaternion(start);
    Quaternion q2 = normalizeQuaternion(end);

    double dot = q1.x * q2.x + q1.y * q2.y + q1.z * q2.z + q1.w * q2.w;
    if (dot < 0.0) {
        dot = -dot;
        q2.x = -q2.x;
        q2.y = -q2.y;
        q2.z = -q2.z;
        q2.w = -q2.w;
    }

    dot = std::max(-1.0, std::min(1.0, dot));

    if (dot > 0.9995) {
        Quaternion result;
        result.x = q1.x + (q2.x - q1.x) * t;
        result.y = q1.y + (q2.y - q1.y) * t;
        result.z = q1.z + (q2.z - q1.z) * t;
        result.w = q1.w + (q2.w - q1.w) * t;
        return normalizeQuaternion(result);
    }

    const double theta_0 = std::acos(dot);
    const double theta = theta_0 * t;
    const double sin_theta_0 = std::sin(theta_0);
    const double sin_theta = std::sin(theta);

    const double s0 = std::cos(theta) - dot * sin_theta / sin_theta_0;
    const double s1 = sin_theta / sin_theta_0;

    Quaternion result;
    result.x = s0 * q1.x + s1 * q2.x;
    result.y = s0 * q1.y + s1 * q2.y;
    result.z = s0 * q1.z + s1 * q2.z;
    result.w = s0 * q1.w + s1 * q2.w;
    return normalizeQuaternion(result);
}

bool WaypointPostProcessor::extractDouble(const std::string& object_text,
                                          const std::string& key,
                                          double&            value)
{
    const std::regex pattern("\\\"" + key + "\\\"\\s*:\\s*([-+]?\\d*\\.?\\d+(?:[eE][-+]?\\d+)?)");
    std::smatch match;
    if (!std::regex_search(object_text, match, pattern)) {
        return false;
    }

    value = std::stod(match[1].str());
    return true;
}

bool WaypointPostProcessor::extractString(const std::string& object_text,
                                          const std::string& key,
                                          std::string&       value)
{
    const std::regex pattern("\\\"" + key + "\\\"\\s*:\\s*\\\"([^\\\"]*)\\\"");
    std::smatch match;
    if (!std::regex_search(object_text, match, pattern)) {
        return false;
    }

    value = match[1].str();
    return true;
}

bool WaypointPostProcessor::parseTimestamp(const std::string& timestamp,
                                           std::int64_t&      millis_utc)
{
    int year = 0;
    int month = 0;
    int day = 0;
    int hour = 0;
    int minute = 0;
    int second = 0;
    int millis = 0;

    const int matched = std::sscanf(timestamp.c_str(),
                                    "%d-%d-%dT%d:%d:%d.%d",
                                    &year,
                                    &month,
                                    &day,
                                    &hour,
                                    &minute,
                                    &second,
                                    &millis);
    if (matched < 6) {
        return false;
    }
    if (matched == 6) {
        millis = 0;
    }

    std::tm tm_info = {};
    tm_info.tm_year = year - 1900;
    tm_info.tm_mon = month - 1;
    tm_info.tm_mday = day;
    tm_info.tm_hour = hour;
    tm_info.tm_min = minute;
    tm_info.tm_sec = second;

#if defined(_WIN32)
    const std::time_t secs_utc = _mkgmtime(&tm_info);
#else
    const std::time_t secs_utc = timegm(&tm_info);
#endif

    if (secs_utc == static_cast<std::time_t>(-1)) {
        return false;
    }

    millis_utc = static_cast<std::int64_t>(secs_utc) * 1000LL + millis;
    return true;
}

std::string WaypointPostProcessor::formatTimestamp(std::int64_t millis_utc)
{
    std::int64_t secs_utc = millis_utc / 1000LL;
    std::int64_t millis = millis_utc % 1000LL;
    if (millis < 0) {
        millis += 1000LL;
        --secs_utc;
    }

    const std::time_t raw_secs = static_cast<std::time_t>(secs_utc);
    std::tm tm_info = {};

#if defined(_WIN32)
    gmtime_s(&tm_info, &raw_secs);
#else
    gmtime_r(&raw_secs, &tm_info);
#endif

    std::ostringstream oss;
    oss << std::put_time(&tm_info, "%Y-%m-%dT%H:%M:%S");
    oss << '.' << std::setw(3) << std::setfill('0') << millis;
    return oss.str();
}

std::string WaypointPostProcessor::interpolateTimestamp(const std::string& start,
                                                        const std::string& end,
                                                        double             t)
{
    if (t <= 0.0) {
        return start;
    }
    if (t >= 1.0) {
        return end;
    }

    std::int64_t start_ms = 0;
    std::int64_t end_ms = 0;
    if (!parseTimestamp(start, start_ms) || !parseTimestamp(end, end_ms)) {
        return start;
    }

    const double interpolated_ms =
        static_cast<double>(start_ms) +
        (static_cast<double>(end_ms) - static_cast<double>(start_ms)) * t;
    return formatTimestamp(static_cast<std::int64_t>(std::llround(interpolated_ms)));
}

} // namespace indooruav_waypoint_manager
