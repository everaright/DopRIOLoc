#include <string>
#include <fstream>
#include <functional>
#include <deque>
#include <algorithm>
#include <cmath>
#include <iterator>

#include <ros/ros.h>
#include <ros/time.h>
#include <pcl_ros/transforms.h>
#include <pcl_ros/point_cloud.h>
#include <tf/transform_listener.h>
#include <tf/transform_broadcaster.h>

#include <std_msgs/String.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <sensor_msgs/PointCloud.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <pcl_conversions/pcl_conversions.h>
#include <cstdint>

#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/filter.h>
#include <pcl/kdtree/kdtree.h>
#include <pcl/kdtree/kdtree_flann.h>

#include <Eigen/Dense>

#include <opencv2/opencv.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/core/core.hpp>
#include <opencv2/highgui/highgui.hpp>

#include <boost/filesystem.hpp>

#include "eskf_rise.h"

using namespace std;

namespace rise{

class RisePreprocess{

public: 

  RisePreprocess(std::shared_ptr<ros::NodeHandle> nh, std::shared_ptr<Eskf_Rise> risekf, 
              std::string config_path): nh_(nh), state_est(risekf) {

    initializeParams(config_path);

    nh_->param<std::string>("odom_output_topic", odom_output_topic_, "/doprio/odometry");
    nh_->param<std::string>("cloud_output_topic", cloud_output_topic_, "/doprio/points");
    nh_->param<std::string>("path_output_topic", path_output_topic_, "/doprio/path");
    nh_->param<std::string>("world_frame", world_frame_, "camera_init");
    nh_->param<std::string>("radar_frame", radar_frame_, "radar");

    radar_pub = nh_->advertise<sensor_msgs::PointCloud2>(cloud_output_topic_, 32);
    odom_pub = nh_->advertise<nav_msgs::Odometry>(odom_output_topic_, 32);
    path_pub_ = nh_->advertise<nav_msgs::Path>(path_output_topic_, 1, true);
    state_est->setStateOutputCallback(
        [this](double t, const Sophus::SE3d& pose,
               const pcl::PointCloud<RadarPointCloudType>::Ptr& cloud) {
          publishState(t, pose, cloud);
        });
  }

  virtual ~RisePreprocess() {}

  /// Set the callback
  void set_subscriber(const std::string& dataset = "coloradar"){
    if (dataset == "ntu") {
      radar_sub = nh_->subscribe(radarTopic, 20, &RisePreprocess::cloud_callback, this);
    } else {
      radar_sub = nh_->subscribe(radarTopic, 20, &RisePreprocess::cloud2_callback, this);
    }
    imu_sub = nh_->subscribe(imuTopic, 1000, &RisePreprocess::imu_callback, this);
    ROS_INFO("DopRIO subscriptions: %s (%s), %s",
             radarTopic.c_str(), dataset.c_str(), imuTopic.c_str());
  }

  /// IMU Callback function
  void imu_callback(const sensor_msgs::ImuConstPtr& imu_msg);

  /// 4dRadar Callback function
  void cloud_callback(const sensor_msgs::PointCloud::ConstPtr&  eagle_msg);
  void cloud2_callback(const sensor_msgs::PointCloud2::ConstPtr&  rsscan_msg);

  /// 4dRadar filter function
  void RadarRawFilter(const pcl::PointCloud<RadarPointCloudType>::Ptr &raw, pcl::PointCloud<RadarPointCloudType>::Ptr &output){
 
    pcl::PointCloud<RadarPointCloudType>::Ptr radar_cloudf1(new pcl::PointCloud<RadarPointCloudType>);
    pcl::PointCloud<RadarPointCloudType>::Ptr radar_cloudf2(new pcl::PointCloud<RadarPointCloudType>);
    pcl::PointCloud<RadarPointCloudType>::Ptr radar_cloudf3(new pcl::PointCloud<RadarPointCloudType>);
    
    std::cout<<"ori size: "<<raw->size()<<std::endl;
    radar_cloudf1 = RangeFilter(raw);
    std::cout<<"range size: "<<radar_cloudf1->size()<<std::endl;
    radar_cloudf2 = DopplerFilter(radar_cloudf1);
    std::cout<<"doppler size: "<<radar_cloudf2->size()<<std::endl;
    radar_cloudf3 = IntensityFilter(radar_cloudf2);
    std::cout<<"intensity size: "<<radar_cloudf3->size()<<std::endl;
    output = NeighborFilter(radar_cloudf3);
    std::cout<<"neighbor size: "<<output->size()<<std::endl;
            
  }

private:

  void initializeParams(std::string config_path) {

    cv::FileStorage fs(config_path, cv::FileStorage::READ);

    // Check whether the file is successfully opened
    if (!fs.isOpened()) {
        std::cout << "Failed to open config file!" << std::endl;
        std::exit(EXIT_FAILURE);
    }

    // Read topic name
    fs["imu_topic"] >> imuTopic;
    fs["radar_topic"] >> radarTopic;
    printf("Imu topic: %s || Radar topic: %s\n", imuTopic.c_str(), radarTopic.c_str());

    fs["minRange"] >> distance_min_thresh_;
    fs["maxRange"] >> distance_max_thresh_;
    fs["maxDoppler"] >> doppler_max_thresh_;
    fs["minIntensity"] >> intensity_min_thresh_;
    fs["NeighborRange"] >> neighbor_range_;
    fs["NeighborNum"] >> neighbor_num_;
    fs["NeighborStd"] >> neighbor_std_;

    fs.release();
    nh_->param<std::string>("radar_topic", radarTopic, radarTopic);
    nh_->param<std::string>("imu_topic", imuTopic, imuTopic);

  }

  void publishState(double timestamp, const Sophus::SE3d& pose,
                    const pcl::PointCloud<RadarPointCloudType>::Ptr& cloud) {
    nav_msgs::Odometry odom;
    odom.header.stamp.fromSec(timestamp);
    odom.header.frame_id = world_frame_;
    odom.child_frame_id = radar_frame_;  // The estimated pose is T_world_radar.
    const Eigen::Vector3d p = pose.translation();
    const Eigen::Quaterniond q = pose.so3().unit_quaternion();
    odom.pose.pose.position.x = p.x();
    odom.pose.pose.position.y = p.y();
    odom.pose.pose.position.z = p.z();
    odom.pose.pose.orientation.x = q.x();
    odom.pose.pose.orientation.y = q.y();
    odom.pose.pose.orientation.z = q.z();
    odom.pose.pose.orientation.w = q.w();
    odom_pub.publish(odom);

    // Publish the front-end trajectory independently of RaLiLoc2 map loading.
    // Keep the history bounded so long bag playback does not grow indefinitely.
    geometry_msgs::PoseStamped pose_stamped;
    pose_stamped.header = odom.header;
    pose_stamped.pose = odom.pose.pose;
    raw_path_.header = odom.header;
    raw_path_.poses.push_back(pose_stamped);
    if (raw_path_.poses.size() > 3000)
        raw_path_.poses.erase(raw_path_.poses.begin(),
                              raw_path_.poses.begin() + 1000);
    path_pub_.publish(raw_path_);

    // RViz needs the dynamic world->radar TF to display a point cloud in
    // the radar sensor frame when its fixed frame is camera_init.
    tf::Transform radar_tf;
    radar_tf.setOrigin(tf::Vector3(p.x(), p.y(), p.z()));
    radar_tf.setRotation(tf::Quaternion(q.x(), q.y(), q.z(), q.w()));
    tf_broadcaster_.sendTransform(
        tf::StampedTransform(radar_tf, odom.header.stamp, world_frame_, radar_frame_));

    if (!cloud || cloud->empty()) return;
    pcl::PointCloud<RadarPointCloudType> local_cloud = *cloud;
    local_cloud.width = static_cast<std::uint32_t>(local_cloud.points.size());
    local_cloud.height = 1;
    local_cloud.is_dense = false;
    sensor_msgs::PointCloud2 msg;
    pcl::toROSMsg(local_cloud, msg);
    msg.header.stamp = odom.header.stamp;
    msg.header.frame_id = radar_frame_;  // Local radar coordinates, not world!
    radar_pub.publish(msg);
  }

  pcl::PointCloud<RadarPointCloudType>::Ptr RangeFilter(const pcl::PointCloud<RadarPointCloudType>::ConstPtr &raw);
  pcl::PointCloud<RadarPointCloudType>::Ptr DopplerFilter(const pcl::PointCloud<RadarPointCloudType>::ConstPtr &raw);
  pcl::PointCloud<RadarPointCloudType>::Ptr IntensityFilter(const pcl::PointCloud<RadarPointCloudType>::ConstPtr &raw);
  pcl::PointCloud<RadarPointCloudType>::Ptr NeighborFilter(const pcl::PointCloud<RadarPointCloudType>::ConstPtr &raw);

  std::shared_ptr<ros::NodeHandle> nh_;

  ros::Subscriber imu_sub;
  ros::Subscriber radar_sub;

  ros::Publisher radar_pub;
  ros::Publisher odom_pub;
  ros::Publisher path_pub_;
  nav_msgs::Path raw_path_;
  tf::TransformBroadcaster tf_broadcaster_;

  /// Filter parameter
  double distance_min_thresh_, distance_max_thresh_, doppler_max_thresh_, intensity_min_thresh_, neighbor_range_, neighbor_std_;
  int neighbor_num_;

  std::string radarTopic, imuTopic;
  std::string odom_output_topic_, cloud_output_topic_, path_output_topic_,
              world_frame_, radar_frame_;

  std::shared_ptr<Eskf_Rise> state_est;

  float power_threshold = -1;
};

} // namespace rise