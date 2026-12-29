#pragma once
#include "runtime/descriptions.hpp"
#include "render/robots/fs150_uav_visualizer.hpp"

namespace xgc2_ros_visualizer {

inline Fs150UavVisualizer::Config fs150Config() {
    RobotProfile profile;
    profile.id = profile.scene_model = "uav1";
    profile.kind = RateKind::Fs150;
    profile.description.package = "fs150_description";
    profile.description.file = "urdf/fs150_visual.urdf";
    Fs150UavVisualizer::Config config;
    config.geometry = Description(profile).geometry();
    return config;
}

template <typename Visualizer>
typename Visualizer::Config testConfig() { return typename Visualizer::Config{}; }

template <>
inline Fs150UavVisualizer::Config testConfig<Fs150UavVisualizer>() { return fs150Config(); }

} // namespace xgc2_ros_visualizer
