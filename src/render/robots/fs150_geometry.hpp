#pragma once
#include <string>
#include <vector>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/Vector3.h>

namespace xgc2_ros_visualizer {

// Frozen together with the corresponding robot description.
struct RotorVisual {
    std::string name;
    geometry_msgs::Vector3 offset;
    std::string mesh;
    double direction;
};

struct Fs150Geometry {
    std::string body;
    geometry_msgs::Point camera;
    std::vector<RotorVisual> rotors;
};
} // namespace xgc2_ros_visualizer
