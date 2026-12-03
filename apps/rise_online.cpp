#include <memory>
#include <string>

#include <boost/filesystem.hpp>
#include <ros/ros.h>
#include <ros/package.h>

#include "eskf_rise.h"
#include "rise_preprocess.h"

int main(int argc, char** argv) {
  ros::init(argc, argv, "doprio_frontend");
  auto nh = std::make_shared<ros::NodeHandle>("~");

  const std::string pkg_path = ros::package::getPath("doprio");
  std::string config_path = pkg_path + "/config/coloradar_outdoor6_b.yaml";
  std::string output_path = "/tmp/doprio_online";
  std::string gt_path = "/none";
  std::string dataset = "coloradar";
  bool enable_visualization = false;

  nh->param<std::string>("config_path", config_path, config_path);
  nh->param<std::string>("output_path", output_path, output_path);
  nh->param<std::string>("gt_file_path", gt_path, gt_path);
  nh->param<std::string>("dataset", dataset, dataset);
  nh->param("enable_visualization", enable_visualization, enable_visualization);

  if (dataset != "ntu" && dataset != "coloradar") {
    ROS_FATAL("dataset must be 'ntu' or 'coloradar', got %s", dataset.c_str());
    return 2;
  }
  try {
    boost::filesystem::create_directories(output_path);
  } catch (const boost::filesystem::filesystem_error& ex) {
    ROS_FATAL("Cannot create %s: %s", output_path.c_str(), ex.what());
    return 2;
  }

  auto vel = std::make_shared<rise::Estimate_Vel>(output_path);
  auto eskf = std::make_shared<rise::Eskf_Rise>(
      vel, config_path, output_path, gt_path, enable_visualization);
  auto frontend = std::make_shared<rise::RisePreprocess>(nh, eskf, config_path);
  frontend->set_subscriber(dataset);

  ROS_INFO("DopRIO online front end initialized; waiting for synchronized radar and IMU");
  ros::spin();
  eskf->saveRadarMap(output_path);
  return 0;
}
