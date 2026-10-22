#pragma once
#include <rclcpp/rclcpp.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
using PointType=pcl::PointXYZINormal;
using PointCloudXYZI=pcl::PointCloud<PointType>;
enum LID_TYPE {AVIA=1,VELO16=2,OUST64=3,AIRY=4,MARSIM=5};
enum TIME_UNIT {SEC=0,MS=1,US=2,NS=3};
class Preprocess {
public:
 int lidar_type=AIRY,point_filter_num=2,N_SCANS=96,SCAN_RATE=10,time_unit=SEC;
 double blind=.15;
 bool feature_enabled=false;
 void process(const sensor_msgs::msg::PointCloud2::UniquePtr& msg,PointCloudXYZI::Ptr& out);
};
