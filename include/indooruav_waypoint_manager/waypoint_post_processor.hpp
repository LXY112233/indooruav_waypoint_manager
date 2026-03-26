#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "indooruav_waypoint_manager/waypoint.hpp"

namespace indooruav_waypoint_manager
{

class WaypointPostProcessor
{
public:
    WaypointPostProcessor(const std::string& input_path,
                          const std::string& output_path,
                          double             min_distance_cm,
                          double             interp_step_cm);

    bool run() const;

private:
    struct Quaternion
    {
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
        double w = 1.0;
    };

    static bool readWaypoints(const std::string& path,
                              std::vector<Waypoint>& waypoints);
    static bool writeWaypoints(const std::string& path,
                               const std::vector<Waypoint>& waypoints);

    std::vector<Waypoint> filterNearbyWaypoints(
        const std::vector<Waypoint>& raw_waypoints) const;
    std::vector<Waypoint> interpolateWaypoints(
        const std::vector<Waypoint>& filtered_waypoints) const;
    Waypoint interpolateWaypoint(const Waypoint& start,
                                 const Waypoint& end,
                                 double          t) const;

    static double distance3D(const Waypoint& a, const Waypoint& b);
    static Quaternion normalizeQuaternion(const Quaternion& q);
    static Quaternion slerpQuaternion(const Quaternion& start,
                                      const Quaternion& end,
                                      double            t);

    static bool extractDouble(const std::string& object_text,
                              const std::string& key,
                              double&            value);
    static bool extractString(const std::string& object_text,
                              const std::string& key,
                              std::string&       value);

    static bool parseTimestamp(const std::string& timestamp,
                               std::int64_t&      millis_utc);
    static std::string formatTimestamp(std::int64_t millis_utc);
    static std::string interpolateTimestamp(const std::string& start,
                                            const std::string& end,
                                            double             t);

    std::string input_path_;
    std::string output_path_;
    double      min_distance_m_;
    double      interp_step_m_;
};

} // namespace indooruav_waypoint_manager
