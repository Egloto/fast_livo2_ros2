/*
 * camera_loader.h — ROS2 version
 */

#ifndef VIKIT_CAMERA_LOADER_H_
#define VIKIT_CAMERA_LOADER_H_

#include <string>
#include <vikit/abstract_camera.h>
#include <vikit/pinhole_camera.h>
#include <vikit/atan_camera.h>
#include <vikit/omni_camera.h>
#include <vikit/params_helper.h>

namespace vk {
namespace camera_loader {

inline bool loadFromRosNs(rclcpp::Node* node, vk::AbstractCamera*& cam)
{
  bool res = true;
  std::string cam_model = getParam<std::string>(node, "cam_model");
  if(cam_model == "Ocam")
  {
    cam = new vk::OmniCamera(getParam<std::string>(node, "cam_calib_file", ""));
  }
  else if(cam_model == "Pinhole")
  {
    cam = new vk::PinholeCamera(
        getParam<int>(node, "cam_width"),
        getParam<int>(node, "cam_height"),
        getParam<double>(node, "cam_fx"),
        getParam<double>(node, "cam_fy"),
        getParam<double>(node, "cam_cx"),
        getParam<double>(node, "cam_cy"),
        getParam<double>(node, "cam_d0", 0.0),
        getParam<double>(node, "cam_d1", 0.0),
        getParam<double>(node, "cam_d2", 0.0),
        getParam<double>(node, "cam_d3", 0.0));
  }
  else if(cam_model == "ATAN")
  {
    cam = new vk::ATANCamera(
        getParam<int>(node, "cam_width"),
        getParam<int>(node, "cam_height"),
        getParam<double>(node, "cam_fx"),
        getParam<double>(node, "cam_fy"),
        getParam<double>(node, "cam_cx"),
        getParam<double>(node, "cam_cy"),
        getParam<double>(node, "cam_d0"));
  }
  else
  {
    cam = NULL;
    res = false;
  }
  return res;
}

} // namespace camera_loader
} // namespace vk

#endif // VIKIT_CAMERA_LOADER_H_
