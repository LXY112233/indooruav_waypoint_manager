#include <clocale>
#include <string>

#include <ros/package.h>
#include <ros/ros.h>

#include "indooruav_waypoint_manager/waypoint_post_processor.hpp"

int main(int argc, char** argv)
{
    ros::init(argc, argv, "indooruav_waypoint_postprocessor");
    setlocale(LC_ALL, "");

    ros::NodeHandle pnh("~");

    const std::string package_path = ros::package::getPath("indooruav_waypoint_manager");
    if (package_path.empty()) {
        ROS_ERROR("[indooruav_waypoint_postprocessor] 无法定位 indooruav_waypoint_manager 包路径");
        return 1;
    }

    std::string input_path = package_path + "/data/waypoints.json";
    std::string output_path = package_path + "/data/waypoints_processed.json";
    double min_distance_cm = 10.0;
    double interp_step_cm = 5.0;

    pnh.param("input_path", input_path, input_path);
    pnh.param("output_path", output_path, output_path);
    pnh.param("min_distance_cm", min_distance_cm, min_distance_cm);
    pnh.param("interp_step_cm", interp_step_cm, interp_step_cm);

    if (!pnh.hasParam("min_distance_cm")) {
        pnh.param("value1_cm", min_distance_cm, min_distance_cm);
    }
    if (!pnh.hasParam("interp_step_cm")) {
        pnh.param("value2_cm", interp_step_cm, interp_step_cm);
    }

    if (min_distance_cm < 0.0) {
        ROS_WARN("[indooruav_waypoint_postprocessor] min_distance_cm < 0，已重置为 0");
        min_distance_cm = 0.0;
    }
    if (interp_step_cm < 0.0) {
        ROS_WARN("[indooruav_waypoint_postprocessor] interp_step_cm < 0，已重置为 0");
        interp_step_cm = 0.0;
    }

    ROS_INFO_STREAM("[indooruav_waypoint_postprocessor] input_path = " << input_path);
    ROS_INFO_STREAM("[indooruav_waypoint_postprocessor] output_path = " << output_path);
    ROS_INFO_STREAM("[indooruav_waypoint_postprocessor] min_distance_cm = " << min_distance_cm);
    ROS_INFO_STREAM("[indooruav_waypoint_postprocessor] interp_step_cm = " << interp_step_cm);

    indooruav_waypoint_manager::WaypointPostProcessor processor(
        input_path, output_path, min_distance_cm, interp_step_cm);

    return processor.run() ? 0 : 1;
}
