#include "lidar_elevation/grid.hpp"
#include "lidar_elevation/spatial_history.hpp"
#include "lidar_elevation/mean_fill.hpp"
#include "lidar_elevation/outlier_filter.hpp"
#include "lidar_elevation/base_yaw_grid.hpp"
#include <chrono>
#include <ctime>
#include <algorithm>
#include <deque>
#include <cstring>
#include <memory>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/string.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2/LinearMath/Transform.h>

using namespace std::chrono_literals;
namespace lidar_elevation {
class Node : public rclcpp::Node {
 public:
  Node():rclcpp::Node("lidar_elevation_node") {
    Config cfg;
    cfg.length=declare_parameter("map_length",11.0);
    spatial_crop_radius_=declare_parameter("spatial_crop_radius",5.2);
    spatial_min_height_=declare_parameter("spatial_min_height",-1.0);
    spatial_max_height_=declare_parameter("spatial_max_height",1.2);
    if(!std::isfinite(spatial_crop_radius_)||spatial_crop_radius_<=0.0||
       !std::isfinite(spatial_min_height_)||!std::isfinite(spatial_max_height_)||
       spatial_max_height_<=spatial_min_height_)
      throw std::invalid_argument("invalid spatial crop parameters");
    spatial_crop_radius_sq_=spatial_crop_radius_*spatial_crop_radius_;
    cfg.resolution=declare_parameter("resolution",0.05);
    cfg.window=declare_parameter("scan_window_seconds",1.0);
    recent_window_=cfg.window;
    cfg.noise_factor=declare_parameter("sensor_noise_factor",0.05);
    cfg.max_confirm_scans=declare_parameter("max_confirm_scans",2);
    grid_=std::make_unique<Grid>(cfg);
    frame_=declare_parameter<std::string>("map_frame","sapphire_odom");
    base_=declare_parameter<std::string>("base_frame","sapphire_base_link");
    output_frame_=declare_parameter<std::string>("output_frame","base_yaw");
    const auto topic=declare_parameter<std::string>("depth_cloud_topic","/stereo/rgb_pointcloud");
    const auto fdm_topic=declare_parameter<std::string>("fdm_height_map_topic","/elevation_mapping_node/height_map");
    debug_topics_enabled_=declare_parameter("debug_topics_enabled",false);
    const auto fdm_obs_topic=declare_parameter<std::string>("fdm_observed_debug_topic","/elevation_mapping_node/height_map/observed");
    const auto fdm_fill_topic=declare_parameter<std::string>("fdm_filled_debug_topic","/elevation_mapping_node/height_map/filled");
    const auto loco_topic=declare_parameter<std::string>("locomotion_height_map_topic","/cloud_height_map");
    loco_output_frame_=declare_parameter<std::string>("locomotion_output_frame","base_link_fix");
    loco_z_offset_=static_cast<float>(declare_parameter("locomotion_z_offset",0.0));
    loco_step_threshold_=declare_parameter("locomotion_step_threshold",0.08);
    loco_base_z_alpha_=declare_parameter("locomotion_base_z_alpha",0.05);
    if(!std::isfinite(loco_base_z_alpha_)||loco_base_z_alpha_<=0.0||loco_base_z_alpha_>1.0)
      throw std::invalid_argument("locomotion_base_z_alpha must be in (0, 1]");
    const auto motion_status_topic=declare_parameter<std::string>("motion_status_topic","/robot_control_server/motion/status");
    locomotion_height_offset_=static_cast<float>(declare_parameter("locomotion_height_offset",0.38));
    timeout_=declare_parameter("odom_wait_seconds",0.3);
    output_resolution_=declare_parameter("height_map_resolution",0.1);
    fdm_spec_={46,60,-0.5,-2.95,0.10};
    loco_spec_={16,11,-0.5,-0.5,0.10};
    validateRectSpec(fdm_spec_);
    validateRectSpec(loco_spec_);
    history_radius_=sweptRadius(fdm_spec_);
    initial_ground_offset_=declare_parameter("initial_ground_offset",static_cast<double>(locomotion_height_offset_));
    if(!std::isfinite(initial_ground_offset_) ||
       std::abs(initial_ground_offset_)>std::numeric_limits<float>::max())
      throw std::invalid_argument("initial_ground_offset must fit a finite float32 height");
    mean_fill_enabled_=declare_parameter("mean_fill_enabled",false);
    mean_fill_radius_=declare_parameter("mean_fill_radius_cells",1);
    mean_fill_min_neighbors_=declare_parameter("mean_fill_min_neighbors",1);
    mean_fill_max_radius_=declare_parameter("mean_fill_max_radius_cells",0);
    const RectGrid empty_fdm{fdm_spec_.nx,fdm_spec_.ny,fdm_spec_.x_min,fdm_spec_.y_min,fdm_spec_.resolution,
      std::vector<Cell>(static_cast<size_t>(fdm_spec_.nx)*fdm_spec_.ny)};
    (void)expandingMeanFillRect(empty_fdm,mean_fill_radius_,mean_fill_min_neighbors_,mean_fill_max_radius_);
    const RectGrid empty_loco{loco_spec_.nx,loco_spec_.ny,loco_spec_.x_min,loco_spec_.y_min,loco_spec_.resolution,
      std::vector<Cell>(static_cast<size_t>(loco_spec_.nx)*loco_spec_.ny)};
    (void)expandingMeanFillRect(empty_loco,mean_fill_radius_,mean_fill_min_neighbors_,mean_fill_max_radius_);
    history_enabled_=declare_parameter("spatial_history_enabled",true);
    history_=std::make_unique<SpatialHistory>(
      declare_parameter("history_max_age_seconds",0.0),
      static_cast<float>(declare_parameter("dynamic_obstacle_height_threshold",0.25)),
      declare_parameter("dynamic_obstacle_min_neighbors",2));
    if(history_enabled_ && cfg.length<2.0*history_radius_)
      throw std::invalid_argument("map_length must cover the swept FDM footprint");
    RCLCPP_INFO(get_logger(),"FDM history radius %.3f m; initial ground %.3f m below startup base",
      history_radius_,initial_ground_offset_);
    stationary_freeze_enabled_=declare_parameter("stationary_freeze_enabled",true);
    stationary_trans_threshold_=declare_parameter("stationary_trans_threshold",0.03);
    stationary_yaw_threshold_=declare_parameter("stationary_yaw_threshold",0.035);
    stationary_settle_seconds_=declare_parameter("stationary_settle_seconds",1.0);
    stationary_height_deadband_=declare_parameter("stationary_height_deadband",0.06);
    if(!std::isfinite(stationary_trans_threshold_)||stationary_trans_threshold_<0.0||
       !std::isfinite(stationary_yaw_threshold_)||stationary_yaw_threshold_<0.0||
       !std::isfinite(stationary_settle_seconds_)||stationary_settle_seconds_<0.0||
       !std::isfinite(stationary_height_deadband_)||stationary_height_deadband_<0.0)
      throw std::invalid_argument("invalid stationary deadband parameters");
    self_filter_x_min_=declare_parameter("self_filter_x_min",-0.48);
    self_filter_x_max_=declare_parameter("self_filter_x_max",0.50);
    self_filter_y_min_=declare_parameter("self_filter_y_min",-0.36);
    self_filter_y_max_=declare_parameter("self_filter_y_max",0.36);
    self_filter_z_min_=declare_parameter("self_filter_z_min",-0.36);
    self_filter_z_max_=declare_parameter("self_filter_z_max",0.45);
    outlier_enabled_=declare_parameter("outlier_filter_enabled",true);
    cloud_filter_.radius=declare_parameter("depth_outlier_radius",0.10);
    cloud_filter_.min_neighbors=declare_parameter("depth_outlier_min_neighbors",3);
    cloud_filter_.validate();
    lidar_cloud_filter_.radius=declare_parameter("lidar_outlier_radius",0.25);
    lidar_cloud_filter_.min_neighbors=declare_parameter("lidar_outlier_min_neighbors",2);
    lidar_cloud_filter_.validate();
    grid_filter_.radius=declare_parameter("grid_outlier_radius",0.25);
    grid_filter_.height_tolerance=declare_parameter("grid_outlier_height_tolerance",0.20);
    grid_filter_.min_neighbors=declare_parameter("grid_outlier_min_neighbors",2);
    grid_filter_.validate();
    height_filter_enabled_=declare_parameter("height_filter_enabled",false);
    lidar_height_filter_enabled_=declare_parameter("lidar_height_filter_enabled",true);
    height_filter_.min_distance=declare_parameter("min_valid_distance",0.1);
    height_filter_.max_height=declare_parameter("max_height_range",1.0);
    height_filter_.ramp_a=declare_parameter("ramped_height_range_a",0.3);
    height_filter_.ramp_b=declare_parameter("ramped_height_range_b",1.0);
    height_filter_.ramp_c=declare_parameter("ramped_height_range_c",0.5);
    height_filter_.validate();
    if(frame_.empty() || base_.empty() || frame_==base_ || output_frame_.empty() ||
       !std::isfinite(timeout_) || timeout_<=0)
      throw std::invalid_argument("invalid odometry frames or wait timeout");
    project_fdm_pose_=declare_parameter("project_fdm_pose",false);
    compact_height_map_=declare_parameter("compact_height_map",false);
    masked_pub_=create_publisher<sensor_msgs::msg::PointCloud2>(fdm_topic+"_masked",rclcpp::QoS(1).reliable());
    pub_=create_publisher<sensor_msgs::msg::PointCloud2>(fdm_topic,rclcpp::QoS(1).reliable());
    fdm_dynamic_pub_=create_publisher<sensor_msgs::msg::PointCloud2>(
      declare_parameter("fdm_dynamic_topic",std::string("/elevation_map_dynamic")),rclcpp::QoS(1).reliable());
    if(debug_topics_enabled_) {
      fdm_observed_pub_=create_publisher<sensor_msgs::msg::PointCloud2>(fdm_obs_topic,rclcpp::QoS(1).reliable());
      fdm_filled_pub_=create_publisher<sensor_msgs::msg::PointCloud2>(fdm_fill_topic,rclcpp::QoS(1).reliable());
    }
    loco_pub_=create_publisher<sensor_msgs::msg::PointCloud2>(loco_topic,rclcpp::QoS(1).reliable());
    if(!motion_status_topic.empty()) {
      motion_status_sub_=create_subscription<std_msgs::msg::String>(motion_status_topic,rclcpp::QoS(10),
        [this](std_msgs::msg::String::ConstSharedPtr m){
          const bool is_walk=(m->data.find("walk")!=std::string::npos);
          if(last_motion_status_!=m->data) {
            last_motion_status_=m->data;
            RCLCPP_INFO(get_logger(),"Locomotion model switched: %s (is_walk=%s)",m->data.c_str(),is_walk?"true":"false");
          } else {
            RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),5000,"Locomotion model: %s (is_walk=%s)",m->data.c_str(),is_walk?"true":"false");
          }
        });
    }
    camera_frame_=declare_parameter<std::string>("camera_frame","stereo_camera");
    const auto odom_topic=declare_parameter<std::string>("odometry_topic","/sapphire/odometry");
    depth_noise_=declare_parameter("depth_noise_multiplier",2.0);
    depth_range_=declare_parameter("depth_max_range",6.0);
    depth_point_stride_=declare_parameter("depth_point_stride",1);
    lidar_cloud_enabled_=declare_parameter("lidar_cloud_enabled",true);
    const auto lidar_topic=declare_parameter<std::string>("lidar_cloud_topic","/sapphire/elevation_cloud");
    lidar_noise_=declare_parameter("lidar_noise_multiplier",1.0);
    lidar_range_=declare_parameter("lidar_max_range",6.0);
    lidar_point_stride_=declare_parameter("lidar_point_stride",1);
    max_odom_gap_=declare_parameter("max_odom_gap_seconds",0.2);
    // S100 stereo driver T_base_camera_front: camera optical coordinates to body.
    const auto ext=declare_parameter<std::vector<double>>("camera_to_base",
      {0.32608982,0.04937172,-0.03761525,0.50564567,-0.49632748,0.50618881,-0.49168525});
    if(camera_frame_.empty() || camera_frame_==base_ || camera_frame_==frame_ ||
       ext.size()!=7 || !std::all_of(ext.begin(),ext.end(),[](double x){return std::isfinite(x);}) ||
       !std::isfinite(depth_noise_) || depth_noise_<=0 || !std::isfinite(depth_range_) || depth_range_<=0 ||
       !std::isfinite(lidar_noise_) || lidar_noise_<=0 || !std::isfinite(lidar_range_) || lidar_range_<=0 ||
       !std::isfinite(max_odom_gap_) || max_odom_gap_<=0 || depth_point_stride_<1 || lidar_point_stride_<1)
      throw std::invalid_argument("invalid stereo/lidar calibration, sampling or odometry parameters");
    tf2::Quaternion rotation(ext[3],ext[4],ext[5],ext[6]);
    if(rotation.length2()<1e-12) throw std::invalid_argument("invalid camera_to_base quaternion");
    rotation.normalize();
    camera_to_base_=tf2::Transform(rotation,tf2::Vector3(ext[0],ext[1],ext[2]));
    // Sapphire owns the base_link identity TF, even when running without elevation.
    if(declare_parameter("publish_camera_tf",camera_frame_!="base_link")) {
      geometry_msgs::msg::TransformStamped mount;
      mount.header.stamp=now();
      mount.header.frame_id=base_;
      mount.child_frame_id=camera_frame_;
      mount.transform.translation.x=ext[0]; mount.transform.translation.y=ext[1]; mount.transform.translation.z=ext[2];
      mount.transform.rotation.x=rotation.x(); mount.transform.rotation.y=rotation.y();
      mount.transform.rotation.z=rotation.z(); mount.transform.rotation.w=rotation.w();
      mount_broadcaster_=std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
      mount_broadcaster_->sendTransform(mount);
    }

    height_trace_=declare_parameter("height_trace",false);
    odom_sub_=create_subscription<nav_msgs::msg::Odometry>(odom_topic,rclcpp::SensorDataQoS().keep_last(100),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg){recordPose(*msg);});
    debug_pub_=create_publisher<sensor_msgs::msg::PointCloud2>("/local_mapping/depth_world",rclcpp::SensorDataQoS());
    lidar_debug_pub_=create_publisher<sensor_msgs::msg::PointCloud2>("/local_mapping/lidar_world",rclcpp::SensorDataQoS());
    sub_=create_subscription<sensor_msgs::msg::PointCloud2>(topic,rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg){enqueueCloud(CloudSource::Depth,std::move(msg));});
    if(lidar_cloud_enabled_ && !lidar_topic.empty()) {
      lidar_sub_=create_subscription<sensor_msgs::msg::PointCloud2>(lidar_topic,rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg){enqueueCloud(CloudSource::Lidar,std::move(msg));});
    }
    RCLCPP_INFO(get_logger(),"Accumulating depth=%s (noise=%.2f) and lidar=%s (enabled=%s, noise=%.2f) using %s: %s -> %s -> %s",
      topic.c_str(),depth_noise_,lidar_topic.c_str(),lidar_cloud_enabled_?"true":"false",lidar_noise_,
      odom_topic.c_str(),frame_.c_str(),base_.c_str(),camera_frame_.c_str());
    RCLCPP_INFO(get_logger(),"Spatial history=%s; recent fusion window=%.2fs; output cell=%.2fm; spatial crop r<=%.2fm z in [%.2f, %.2f]m; stationary_deadband=%.2fm",
      history_enabled_?"enabled":"disabled",recent_window_,output_resolution_,
      spatial_crop_radius_,spatial_min_height_,spatial_max_height_,
      stationary_freeze_enabled_?stationary_height_deadband_:0.0);
    timer_=create_wall_timer(5ms,[this]{tick();});
  }
 private:
  using Steady=std::chrono::steady_clock;
  static double milliseconds(Steady::duration value) {
    return std::chrono::duration<double,std::milli>(value).count();
  }
  static double threadCpuMs() {
    timespec ts{};
    if(clock_gettime(CLOCK_THREAD_CPUTIME_ID,&ts)!=0) return NAN;
    return ts.tv_sec*1000.0+ts.tv_nsec*1e-6;
  }
  enum class CloudSource { Depth, Lidar };
  struct Pending {
    CloudSource source;
    sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud;
    int64_t capture_ns;
    double receipt;
    int64_t receipt_ns;
    Steady::time_point receipt_steady,first_odom_miss;
    unsigned odom_retries;
  };
  struct PoseSample {
    int64_t stamp;
    tf2::Transform pose;
  };

  void enqueueCloud(CloudSource source, sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
    const auto received=now();
    checkClock(received.seconds());
    if(source==CloudSource::Depth) {
      if(msg->header.frame_id!=camera_frame_) {
        RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),3000,"Expected cloud in %s, got %s",
          camera_frame_.c_str(),msg->header.frame_id.c_str());
        return;
      }
    } else if(msg->header.frame_id!=frame_ && msg->header.frame_id!=base_) {
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),3000,"Expected LiDAR cloud in %s or %s, got %s",
        frame_.c_str(),base_.c_str(),msg->header.frame_id.c_str());
      return;
    }
    const auto stamp=rclcpp::Time(msg->header.stamp).nanoseconds();
    int64_t& last_stamp=(source==CloudSource::Depth)?last_depth_stamp_:last_lidar_stamp_;
    if(stamp<=0 || stamp<=last_stamp ||
       stamp>received.nanoseconds()+static_cast<int64_t>(timeout_*1e9)) return;
    last_stamp=stamp;
    if(pending_.size()>=128) pending_.pop_front();
    Pending item{source,std::move(msg),stamp,received.seconds(),received.nanoseconds(),
                 height_trace_?Steady::now():Steady::time_point{},{},0};
    const auto pos=std::upper_bound(pending_.begin(),pending_.end(),stamp,
      [](int64_t ns,const Pending& existing){return ns<existing.capture_ns;});
    pending_.insert(pos,std::move(item));
    tick();
  }

  void checkClock(double t) {
    if(t<last_clock_) {
      pending_.clear(); poses_.clear(); last_depth_stamp_=0; last_lidar_stamp_=0;
      base_pose_stamp_=rclcpp::Time(0,0,RCL_ROS_TIME);
      last_fdm_output_ns_=0;
      has_motion_ref_=false; is_stationary_=false; have_loco_z_=false;
      grid_->reset(); history_->reset();
    }
    last_clock_=t;
  }

  void recordPose(const nav_msgs::msg::Odometry& msg) {
    checkClock(now().seconds());
    if(msg.header.frame_id!=frame_ || msg.child_frame_id!=base_) {
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),3000,"Expected odometry %s -> %s, got %s -> %s",
        frame_.c_str(),base_.c_str(),msg.header.frame_id.c_str(),msg.child_frame_id.c_str());
      return;
    }
    const auto stamp=rclcpp::Time(msg.header.stamp).nanoseconds();
    const auto& p=msg.pose.pose.position;
    const auto& q=msg.pose.pose.orientation;
    tf2::Quaternion rotation(q.x,q.y,q.z,q.w);
    if(stamp<=0 || !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
       !std::isfinite(rotation.length2()) || rotation.length2()<1e-12) return;
    rotation.normalize();
    const PoseSample sample{stamp,tf2::Transform(rotation,tf2::Vector3(p.x,p.y,p.z))};
    const auto it=std::lower_bound(poses_.begin(),poses_.end(),stamp,
      [](const PoseSample& pose,int64_t time){return pose.stamp<time;});
    if(it!=poses_.end() && it->stamp==stamp) *it=sample;
    else poses_.insert(it,sample);
    const auto cutoff=poses_.back().stamp-static_cast<int64_t>((recent_window_+timeout_+max_odom_gap_)*1e9);
    while(poses_.size()>2 && poses_[1].stamp<cutoff) poses_.pop_front();
    if(base_pose_stamp_.nanoseconds()==0) tick();
  }

  std::optional<tf2::Transform> capturePose(int64_t stamp) const {
    const auto hi=std::lower_bound(poses_.begin(),poses_.end(),stamp,
      [](const PoseSample& pose,int64_t time){return pose.stamp<time;});
    if(hi==poses_.end()) return std::nullopt;
    if(hi->stamp==stamp) return hi->pose;
    if(hi==poses_.begin()) return std::nullopt;
    const auto& lo=*std::prev(hi);
    const auto gap=hi->stamp-lo.stamp;
    if(gap>max_odom_gap_*1e9) return std::nullopt;
    const double f=static_cast<double>(stamp-lo.stamp)/gap;
    return tf2::Transform(lo.pose.getRotation().slerp(hi->pose.getRotation(),f),
                          lo.pose.getOrigin().lerp(hi->pose.getOrigin(),f));
  }

  enum class ScanResult { waiting_for_odom, discarded, fused };
  ScanResult ingest(const Pending& p) {
    const auto& msg=*p.cloud;
    const rclcpp::Time captured(msg.header.stamp);
    const int64_t window_ns=static_cast<int64_t>(std::llround(recent_window_*1e9));
    if((now()-captured).nanoseconds()>window_ns) return ScanResult::discarded;
    if(base_pose_stamp_.nanoseconds()>0 &&
       captured.nanoseconds()<=base_pose_stamp_.nanoseconds()-window_ns)
      return ScanResult::discarded;
    const auto world_body=capturePose(captured.nanoseconds());
    if(!world_body) return ScanResult::waiting_for_odom;
    const bool is_lidar=(p.source==CloudSource::Lidar);
    const bool lidar_in_world=is_lidar && (msg.header.frame_id==frame_);
    const tf2::Transform body_world=is_lidar?world_body->inverse():tf2::Transform::getIdentity();
    const auto world_source=is_lidar?*world_body:(*world_body*camera_to_base_);
    const auto& t=world_body->getOrigin();
    const auto& source_origin=world_source.getOrigin();
    const Point filter_origin{static_cast<float>(source_origin.x()),static_cast<float>(source_origin.y()),
                              static_cast<float>(source_origin.z())};
    int offsets[3]={-1,-1,-1}; const char* names[]={"x","y","z"};
    for(const auto& f:msg.fields) for(int k=0;k<3;++k)
      if(f.name==names[k]&&f.datatype==sensor_msgs::msg::PointField::FLOAT32&&f.count==1) offsets[k]=f.offset;
    if(msg.is_bigendian||msg.point_step==0||offsets[0]<0||offsets[1]<0||offsets[2]<0||
       static_cast<uint64_t>(msg.row_step)<static_cast<uint64_t>(msg.width)*msg.point_step||
       static_cast<uint64_t>(msg.row_step)*msg.height>msg.data.size()||
       static_cast<uint64_t>(*std::max_element(offsets,offsets+3))+4>msg.point_step) {
      RCLCPP_ERROR(get_logger(),"Invalid cloud layout: require little-endian float32 xyz"); return ScanResult::discarded;
    }
    const uint32_t step=static_cast<uint32_t>(is_lidar?lidar_point_stride_:depth_point_stride_);
    const double max_range_sq=is_lidar?(lidar_range_*lidar_range_):(depth_range_*depth_range_);
    const bool use_height_filter=is_lidar?lidar_height_filter_enabled_:height_filter_enabled_;
    std::vector<Point> points; points.reserve((static_cast<size_t>(msg.width)*msg.height+step-1)/step);
    for(uint32_t row=0;row<msg.height;++row) for(uint32_t col=0;col<msg.width;++col) {
      if(step>1&&((static_cast<size_t>(row)*msg.width+col)%step)!=0) continue;
      const auto* data=msg.data.data()+static_cast<size_t>(row)*msg.row_step+static_cast<size_t>(col)*msg.point_step;
      float xyz[3]; for(int k=0;k<3;++k) std::memcpy(&xyz[k],data+offsets[k],4);
      if(!std::isfinite(xyz[0])||!std::isfinite(xyz[1])||!std::isfinite(xyz[2])) continue;
      const tf2::Vector3 raw_point(xyz[0],xyz[1],xyz[2]);
      tf2::Vector3 b,w;
      if(is_lidar) {
        w=lidar_in_world?raw_point:(*world_body*raw_point);
        b=lidar_in_world?(body_world*raw_point):raw_point;
        if(b.length2()>max_range_sq || b.length2()<0.01) continue;
      } else {
        if(raw_point.length2()>max_range_sq || raw_point.length2()<0.01) continue;
        b=camera_to_base_*raw_point;
        w=*world_body*b;
      }
      const double hdx=w.x()-t.x();
      const double hdy=w.y()-t.y();
      const double hdz=w.z()-t.z();
      if(hdx*hdx+hdy*hdy>spatial_crop_radius_sq_||
         hdz<spatial_min_height_||hdz>spatial_max_height_) continue;
      if(b.x()>self_filter_x_min_&&b.x()<self_filter_x_max_&&
         b.y()>self_filter_y_min_&&b.y()<self_filter_y_max_&&
         b.z()>self_filter_z_min_&&b.z()<self_filter_z_max_) continue;
      const Point point{static_cast<float>(w.x()),static_cast<float>(w.y()),static_cast<float>(w.z())};
      if(use_height_filter&&!height_filter_.accepts(point,filter_origin)) continue;
      points.push_back(point);
    }
    // Reject isolated 3-D returns before fusion and before persistent history.
    if(outlier_enabled_) {
      points=is_lidar?lidar_cloud_filter_.apply(points):cloud_filter_.apply(points);
    }
    const auto& active_debug_pub=is_lidar?lidar_debug_pub_:debug_pub_;
    if(active_debug_pub->get_subscription_count()>0 ||
       active_debug_pub->get_intra_process_subscription_count()>0) {
      sensor_msgs::msg::PointCloud2 debug;debug.header=msg.header;debug.header.frame_id=frame_;
      sensor_msgs::PointCloud2Modifier dm(debug);dm.setPointCloud2FieldsByString(1,"xyz");dm.resize(points.size());
      sensor_msgs::PointCloud2Iterator<float> dx(debug,"x"),dy(debug,"y"),dz(debug,"z");
      for(const auto& point:points){*dx=point.x;*dy=point.y;*dz=point.z;++dx;++dy;++dz;}
      active_debug_pub->publish(debug);
    }
    if(points.empty()) return ScanResult::discarded;
    const float noise_mult=static_cast<float>(is_lidar?lidar_noise_:depth_noise_);
    grid_->add(captured.seconds(),filter_origin,std::move(points),noise_mult,captured.nanoseconds());
    if(base_pose_stamp_.nanoseconds()==0 || captured>base_pose_stamp_) {
      setOutputPose(captured,*world_body);
    }
    return ScanResult::fused;
  }

  void setOutputPose(const rclcpp::Time& stamp, const tf2::Transform& pose) {
    const auto& t=pose.getOrigin();
    bx_=t.x(); by_=t.y(); bz_=t.z();
    const auto& basis=pose.getBasis();
    byaw_=std::atan2(basis[1][0],basis[0][0]);
    base_pose_stamp_=stamp;
    updateStationarity(stamp.seconds());
  }

  bool advanceWithoutCloud() {
    if(poses_.empty()) return false;
    auto pose=poses_.begin();
    if(base_pose_stamp_.nanoseconds()!=0) {
      // Only advance past capture times that are already too old to accept.
      // Ordinary delayed stereo frames can still arrive and use their exact pose.
      const int64_t watermark=now().nanoseconds()-static_cast<int64_t>(recent_window_*1e9);
      if(watermark-base_pose_stamp_.nanoseconds()<100000000) return false;
      auto after=std::upper_bound(poses_.begin(),poses_.end(),watermark,
        [](int64_t time,const PoseSample& sample){return time<sample.stamp;});
      if(after==poses_.begin()) return false;
      pose=std::prev(after);
      if(pose->stamp-base_pose_stamp_.nanoseconds()<100000000) return false;
    }
    setOutputPose(rclcpp::Time(pose->stamp,RCL_ROS_TIME),pose->pose);
    return true;
  }

  void updateStationarity(double t) {
    if(!has_motion_ref_) {
      last_motion_x_=bx_; last_motion_y_=by_; last_motion_z_=bz_; last_motion_yaw_=byaw_;
      last_motion_time_=t; has_motion_ref_=true; is_stationary_=false;
    } else {
      const double dx=bx_-last_motion_x_, dy=by_-last_motion_y_, dz=bz_-last_motion_z_;
      const double dpos=std::sqrt(dx*dx+dy*dy+dz*dz);
      const double dyaw=std::abs(std::atan2(std::sin(byaw_-last_motion_yaw_),std::cos(byaw_-last_motion_yaw_)));
      if(dpos>=stationary_trans_threshold_||dyaw>=stationary_yaw_threshold_) {
        last_motion_x_=bx_; last_motion_y_=by_; last_motion_z_=bz_; last_motion_yaw_=byaw_;
        last_motion_time_=t; is_stationary_=false;
      } else if(stationary_freeze_enabled_&&(t-last_motion_time_)>=stationary_settle_seconds_) {
        is_stationary_=true;
      }
    }
  }

  MeanFillResult outputFill(const RectGrid& s, std::optional<float> local_ground=std::nullopt) const {
    auto result=mean_fill_enabled_?stepAwareFillRect(s,loco_step_threshold_,mean_fill_radius_,mean_fill_min_neighbors_,mean_fill_max_radius_):
      MeanFillResult{std::vector<float>(s.cells.size(),NAN),std::vector<float>(s.cells.size(),NAN)};
    for(size_t i=0;i<s.cells.size();++i) {
      if(s.cells[i].valid || (!local_ground && s.cells[i].initial_ground)) {
        result.heights[i]=s.cells[i].height;
        result.radius_m[i]=s.cells[i].valid?0.f:NAN;
      } else if(local_ground && !std::isfinite(result.heights[i])) {
        result.heights[i]=*local_ground;
      }
    }
    return result;
  }

  void tick() {
    const double t=now().seconds();
    checkClock(t);
    const auto started=height_trace_?Steady::now():Steady::time_point{};
    const auto cpu_started=height_trace_?threadCpuMs():0.0;
    const size_t queued=pending_.size();
    size_t fused_count=0;
    int64_t source_ns=0;
    double receive_age_ms=0,pre_ingest_ms=0,odom_wait_ms=0,ingest_ms=0;
    unsigned odom_retries=0;
    Steady::time_point last_received{};
    while(!pending_.empty()) {
      auto& p=pending_.front();
      const auto attempted=height_trace_?Steady::now():Steady::time_point{};
      const auto status=ingest(p);
      if(height_trace_) ingest_ms+=milliseconds(Steady::now()-attempted);
      if(status!=ScanResult::waiting_for_odom) {
        if(status==ScanResult::fused) {
          ++fused_count;
          if(height_trace_) {
            source_ns=rclcpp::Time(p.cloud->header.stamp).nanoseconds();
            receive_age_ms=(p.receipt_ns-source_ns)*1e-6;
            last_received=p.receipt_steady;
            pre_ingest_ms=milliseconds(attempted-last_received);
            odom_wait_ms=p.odom_retries?milliseconds(attempted-p.first_odom_miss):0.0;
            odom_retries=p.odom_retries;
          }
        }
        pending_.pop_front();
        continue;
      }
      if(height_trace_) {
        if(!p.odom_retries) p.first_odom_miss=attempted;
        ++p.odom_retries;
      }
      if(t-pending_.front().receipt>timeout_) {
        RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),3000,"Dropping scan: capture-time odometry unavailable (source=%s, target=%s)",pending_.front().cloud->header.frame_id.c_str(),frame_.c_str());
        pending_.pop_front();continue;
      }
      break;
    }
    if(!fused_count && !advanceWithoutCloud()) return;
    const double fusion_time=base_pose_stamp_.seconds();
    const DiskWindow window{bx_,by_,history_radius_};
    auto recent=grid_->snapshot(fusion_time,bx_,by_,base_pose_stamp_.nanoseconds(),history_enabled_?&window:nullptr);
    if(outlier_enabled_) recent=grid_filter_.apply(recent);
    const float deadband=(stationary_freeze_enabled_&&is_stationary_)?static_cast<float>(stationary_height_deadband_):0.0f;
    const auto& fused=history_enabled_?history_->update(fusion_time,recent,deadband,&window,static_cast<float>(bz_-initial_ground_offset_)):recent;
    // History must advance even without consumers; skip only serialization.
    const bool pub_masked=masked_pub_->get_subscription_count() || masked_pub_->get_intra_process_subscription_count();
    const bool pub_fdm=pub_->get_subscription_count()>0||pub_->get_intra_process_subscription_count()>0;
    const bool pub_fdm_obs=debug_topics_enabled_&&fdm_observed_pub_&&(fdm_observed_pub_->get_subscription_count()>0||fdm_observed_pub_->get_intra_process_subscription_count()>0);
    const bool pub_fdm_fill=debug_topics_enabled_&&fdm_filled_pub_&&(fdm_filled_pub_->get_subscription_count()>0||fdm_filled_pub_->get_intra_process_subscription_count()>0);
    const bool pub_loco=(history_enabled_||fused_count>0) &&
      (loco_pub_->get_subscription_count()>0||loco_pub_->get_intra_process_subscription_count()>0);
    const bool pub_dyn=history_enabled_&&fdm_dynamic_pub_&&(fdm_dynamic_pub_->get_subscription_count()>0||fdm_dynamic_pub_->get_intra_process_subscription_count()>0);
    if(!pub_masked&&!pub_fdm&&!pub_fdm_obs&&!pub_fdm_fill&&!pub_loco&&!pub_dyn) return;

    const rclcpp::Time stamp=(base_pose_stamp_.nanoseconds()>0)?base_pose_stamp_:now();
    if(pub_dyn) {
      const auto& mask=history_->dynamicMask();
      std::vector<size_t> dyn_idx;
      if(mask.size()==fused.cells.size()) {
        for(size_t i=0;i<fused.cells.size();++i)
          if(mask[i]&&fused.cells[i].valid&&std::isfinite(fused.cells[i].height)) dyn_idx.push_back(i);
      }
      sensor_msgs::msg::PointCloud2 dyn_msg;
      dyn_msg.header.frame_id=frame_;
      dyn_msg.header.stamp=stamp;
      sensor_msgs::PointCloud2Modifier dmod(dyn_msg);
      dmod.setPointCloud2FieldsByString(2,"xyz","rgb");
      dmod.resize(dyn_idx.size());
      dyn_msg.height=1;dyn_msg.width=static_cast<uint32_t>(dyn_idx.size());dyn_msg.is_dense=true;
      sensor_msgs::PointCloud2Iterator<float> dx(dyn_msg,"x"),dy(dyn_msg,"y"),dz(dyn_msg,"z");
      sensor_msgs::PointCloud2Iterator<uint8_t> dr(dyn_msg,"r"),dg(dyn_msg,"g"),db(dyn_msg,"b");
      const double half=(fused.n-1)*0.5;
      for(size_t i:dyn_idx) {
        const int ix=static_cast<int>(i%static_cast<size_t>(fused.n));
        const int iy=static_cast<int>(i/static_cast<size_t>(fused.n));
        *dx=static_cast<float>(fused.cx+(ix-half)*fused.resolution);
        *dy=static_cast<float>(fused.cy+(iy-half)*fused.resolution);
        *dz=fused.cells[i].height;
        *dr=255;*dg=0;*db=0;
        ++dx;++dy;++dz;++dr;++dg;++db;
      }
      fdm_dynamic_pub_->publish(dyn_msg);
    }
    if(pub_masked||pub_fdm||pub_fdm_obs||pub_fdm_fill) {
      // Project the world grid into a measured later body pose, keeping
      // acquisition time for history, per-cell age and locomotion output.
      auto fdm_stamp=stamp;
      double x0=bx_,y0=by_,z0=bz_,yaw0=byaw_;
      // Only split coincident captures. Projecting every frame toward
      // "now" makes the depth-limited planner pick an older observation.
      // Half a nominal 20 Hz period bounds the displacement and cell age.
      if(project_fdm_pose_ && !poses_.empty() && last_fdm_output_ns_>0 &&
         stamp.nanoseconds()-last_fdm_output_ns_<1000000) {
        const auto until=std::min(now().nanoseconds(),stamp.nanoseconds()+int64_t{25000000});
        const auto after=std::upper_bound(poses_.begin(),poses_.end(),until,
            [](int64_t ns,const PoseSample& p){return ns<p.stamp;});
        if(after!=poses_.begin() && std::prev(after)->stamp>stamp.nanoseconds()) {
          const auto& sample=*std::prev(after);
          const auto& pos=sample.pose.getOrigin();
          const auto& basis=sample.pose.getBasis();
          x0=pos.x(); y0=pos.y(); z0=pos.z();
          yaw0=std::atan2(basis[1][0],basis[0][0]);
          fdm_stamp=rclcpp::Time(sample.stamp,RCL_ROS_TIME);
        }
      }
      last_fdm_output_ns_=fdm_stamp.nanoseconds();
      const auto s=sampleBaseYawGrid(fused,x0,y0,z0,yaw0,fdm_spec_,SampleMode::Mean);
      // Only the published FDM grid gets the body-relative ground fallback.
      const auto completion=outputFill(s,static_cast<float>(-initial_ground_offset_));
      const auto& filled=completion.heights;
      // Parallel FDM input. Keep the original topic and locomotion map unchanged.
      // The age is that of the newest real return in this output cell.
      if(pub_masked) {
        sensor_msgs::msg::PointCloud2 out;
        out.header.frame_id=loco_output_frame_.empty()?output_frame_:loco_output_frame_;
        out.header.stamp=fdm_stamp;
        sensor_msgs::PointCloud2Modifier mod(out);
        using Field=sensor_msgs::msg::PointField;
        mod.setPointCloud2Fields(5,"x",1,Field::FLOAT32,"y",1,Field::FLOAT32,
          "z",1,Field::FLOAT32,"height_valid",1,Field::FLOAT32,"observation_age",1,Field::FLOAT32);
        mod.resize(s.cells.size());
        out.height=s.ny;out.width=s.nx;out.row_step=out.width*out.point_step;out.is_dense=false;
        sensor_msgs::PointCloud2Iterator<float> x(out,"x"), y(out,"y"), z(out,"z"),
          valid(out,"height_valid"), age(out,"observation_age");
        for(int iy=0;iy<s.ny;++iy) for(int ix=0;ix<s.nx;++ix,++x,++y,++z,++valid,++age) {
          const size_t i=static_cast<size_t>(iy)*s.nx+ix;
          const auto& c=s.cells[i];
          *x=static_cast<float>(s.x_min+ix*s.resolution);
          *y=static_cast<float>(s.y_min+iy*s.resolution);
          *z=filled[i];
          *valid=c.valid?1.f:0.f;
          *age=c.valid?std::max(0.,fdm_stamp.seconds()-c.observed_at):NAN;
        }
        masked_pub_->publish(out);
      }
      if(pub_fdm&&compact_height_map_) {
        sensor_msgs::msg::PointCloud2 out;out.header.frame_id=loco_output_frame_.empty()?output_frame_:loco_output_frame_;out.header.stamp=fdm_stamp;
        sensor_msgs::PointCloud2Modifier mod(out);
        mod.setPointCloud2Fields(5,"x",1,sensor_msgs::msg::PointField::FLOAT32,
          "y",1,sensor_msgs::msg::PointField::FLOAT32,"z",1,sensor_msgs::msg::PointField::FLOAT32,
          "height_valid",1,sensor_msgs::msg::PointField::FLOAT32,
          "ground",1,sensor_msgs::msg::PointField::FLOAT32);
        mod.resize(s.cells.size());out.height=static_cast<uint32_t>(s.ny);out.width=static_cast<uint32_t>(s.nx);out.row_step=out.width*out.point_step;out.is_dense=false;
        sensor_msgs::PointCloud2Iterator<float> x(out,"x"),y(out,"y"),z(out,"z"),hv(out,"height_valid"),ground(out,"ground");
        for(int iy=0;iy<s.ny;++iy) for(int ix=0;ix<s.nx;++ix,++x,++y,++z,++hv,++ground) {
          const size_t i=static_cast<size_t>(iy)*s.nx+ix;
          *x=static_cast<float>(s.x_min+ix*s.resolution);
          *y=static_cast<float>(s.y_min+iy*s.resolution);
          *z=filled[i];*hv=1.f;*ground=NAN;
        }
        pub_->publish(out);
      } else if(pub_fdm) {
        sensor_msgs::msg::PointCloud2 out;out.header.frame_id=loco_output_frame_.empty()?output_frame_:loco_output_frame_;out.header.stamp=fdm_stamp;
        sensor_msgs::PointCloud2Modifier mod(out);
        mod.setPointCloud2Fields(13,"x",1,sensor_msgs::msg::PointField::FLOAT32,"y",1,sensor_msgs::msg::PointField::FLOAT32,
          "z",1,sensor_msgs::msg::PointField::FLOAT32,"height_valid",1,sensor_msgs::msg::PointField::FLOAT32,
          "variance",1,sensor_msgs::msg::PointField::FLOAT32,"max_height",1,sensor_msgs::msg::PointField::FLOAT32,
          "ground",1,sensor_msgs::msg::PointField::FLOAT32,"raw_height",1,sensor_msgs::msg::PointField::FLOAT32,
          "observed",1,sensor_msgs::msg::PointField::FLOAT32,"observation_age",1,sensor_msgs::msg::PointField::FLOAT32,
          "recent",1,sensor_msgs::msg::PointField::FLOAT32,"filled",1,sensor_msgs::msg::PointField::FLOAT32,
          "fill_radius",1,sensor_msgs::msg::PointField::FLOAT32);
        mod.resize(s.cells.size());out.height=static_cast<uint32_t>(s.ny);out.width=static_cast<uint32_t>(s.nx);out.row_step=out.width*out.point_step;out.is_dense=false;
        sensor_msgs::PointCloud2Iterator<float> x(out,"x"),y(out,"y"),z(out,"z"),hv(out,"height_valid"),
          v(out,"variance"),m(out,"max_height"),gr(out,"ground"),raw(out,"raw_height"),
          observed(out,"observed"),age(out,"observation_age"),is_recent(out,"recent"),
          is_filled(out,"filled"),fill_radius(out,"fill_radius");
        for(int iy=0;iy<s.ny;++iy) for(int ix=0;ix<s.nx;++ix,++x,++y,++z,++hv,++v,++m,++gr,++raw,++observed,++age,++is_recent,++is_filled,++fill_radius) {
          const size_t i=static_cast<size_t>(iy)*s.nx+ix;const auto& c=s.cells[i];
          *x=static_cast<float>(s.x_min+ix*s.resolution);
          *y=static_cast<float>(s.y_min+iy*s.resolution);
          *raw=c.valid?c.height:NAN;*observed=c.valid?1.f:0.f;
          *z=filled[i];*hv=1.f;
          *is_filled=c.valid?0.f:1.f;
          *fill_radius=c.valid?0.f:completion.radius_m[i];
          *v=c.valid?c.variance:NAN;*m=c.maximum;*gr=NAN;
          *age=c.valid?std::max(0.,fdm_stamp.seconds()-c.observed_at):NAN;
          *is_recent=c.valid&&fdm_stamp.seconds()-c.observed_at<recent_window_?1.f:0.f;
        }
        pub_->publish(out);
      }
      if(height_trace_&&pub_fdm&&fused_count) {
        const auto submitted=Steady::now();
        const auto publish_age_ms=(now().nanoseconds()-fdm_stamp.nanoseconds())*1e-6;
        RCLCPP_INFO(get_logger(),
          "HEIGHT_TRACE source_ns=%lld output_ns=%lld rx_age_ms=%.3f queued=%zu fused=%zu "
          "pre_ingest_ms=%.3f odom_wait_ms=%.3f odom_retries=%u ingest_ms=%.3f "
          "tick_to_pub_ms=%.3f thread_cpu_ms=%.3f callback_to_pub_ms=%.3f publish_age_ms=%.3f",
          static_cast<long long>(source_ns),static_cast<long long>(fdm_stamp.nanoseconds()),receive_age_ms,
          queued,fused_count,pre_ingest_ms,odom_wait_ms,odom_retries,ingest_ms,
          milliseconds(submitted-started),threadCpuMs()-cpu_started,
          milliseconds(submitted-last_received),publish_age_ms);
      }
      if(pub_fdm_obs||pub_fdm_fill) {
        auto publish_subset=[&](const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& pub,bool want_observed) {
          std::vector<Point> pts;
          pts.reserve(s.cells.size());
          for(int iy=0;iy<s.ny;++iy) for(int ix=0;ix<s.nx;++ix) {
            const size_t i=static_cast<size_t>(iy)*s.nx+ix;
            const auto& c=s.cells[i];
            const bool is_obs=c.valid&&std::isfinite(c.height);
            const bool is_fill=!c.valid&&std::isfinite(filled[i]);
            if((want_observed&&is_obs)||(!want_observed&&is_fill)) {
              pts.push_back({static_cast<float>(s.x_min+ix*s.resolution),
                             static_cast<float>(s.y_min+iy*s.resolution),
                             want_observed?c.height:filled[i]});
            }
          }
          sensor_msgs::msg::PointCloud2 dbg;
          dbg.header.frame_id=output_frame_; dbg.header.stamp=fdm_stamp;
          sensor_msgs::PointCloud2Modifier dmod(dbg);
          dmod.setPointCloud2FieldsByString(1,"xyz");
          dmod.resize(pts.size()); dbg.is_dense=true;
          sensor_msgs::PointCloud2Iterator<float> dx(dbg,"x"),dy(dbg,"y"),dz(dbg,"z");
          for(const auto& pt:pts){*dx=pt.x;*dy=pt.y;*dz=pt.z;++dx;++dy;++dz;}
          pub->publish(dbg);
        };
        if(pub_fdm_obs) publish_subset(fdm_observed_pub_,true);
        if(pub_fdm_fill) publish_subset(fdm_filled_pub_,false);
      }
    }

    if(pub_loco) {
      if(!have_loco_z_) { loco_base_z_=bz_; have_loco_z_=true; }
      else { loco_base_z_=loco_base_z_alpha_*bz_+(1.0-loco_base_z_alpha_)*loco_base_z_; }
      const auto s=sampleBaseYawGrid(fused,bx_,by_,loco_base_z_,byaw_,loco_spec_,SampleMode::Mean);
      const auto completion=outputFill(s);
      const auto& filled=completion.heights;
      sensor_msgs::msg::PointCloud2 out;out.header.frame_id=loco_output_frame_.empty()?output_frame_:loco_output_frame_;out.header.stamp=stamp;
      sensor_msgs::PointCloud2Modifier mod(out);
      mod.setPointCloud2Fields(7,"x",1,sensor_msgs::msg::PointField::FLOAT32,"y",1,sensor_msgs::msg::PointField::FLOAT32,
        "z",1,sensor_msgs::msg::PointField::FLOAT32,"height_valid",1,sensor_msgs::msg::PointField::FLOAT32,
        "obs_measured",1,sensor_msgs::msg::PointField::FLOAT32,"observed",1,sensor_msgs::msg::PointField::FLOAT32,
        "filled",1,sensor_msgs::msg::PointField::FLOAT32);
      mod.resize(s.cells.size());out.height=1;out.width=static_cast<uint32_t>(s.cells.size());out.is_dense=false;
      sensor_msgs::PointCloud2Iterator<float> x(out,"x"),y(out,"y"),z(out,"z"),hv(out,"height_valid"),
        obs(out,"obs_measured"),observed(out,"observed"),is_filled(out,"filled");
      // Locomotion contract: x outer (0..15), y inner (0..10).
      for(int ix=0;ix<s.nx;++ix) for(int iy=0;iy<s.ny;++iy,++x,++y,++z,++hv,++obs,++observed,++is_filled) {
        const size_t idx=static_cast<size_t>(iy)*s.nx+ix;const auto& c=s.cells[idx];
        const float raw_h=c.valid?c.height:filled[idx];
        const float h=std::isfinite(raw_h)?(raw_h+loco_z_offset_):raw_h;
        *x=static_cast<float>(s.x_min+ix*s.resolution);
        *y=static_cast<float>(s.y_min+iy*s.resolution);
        *z=h;*hv=std::isfinite(h)?1.f:0.f;
        *obs=computeLocomotionObs(h,locomotion_height_offset_);
        *observed=c.valid?1.f:0.f;
        *is_filled=!c.valid&&std::isfinite(filled[idx])?1.f:0.f;
      }
      loco_pub_->publish(out);
    }

  }
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> mount_broadcaster_;
  std::deque<PoseSample> poses_;
  double max_odom_gap_;
  int64_t last_depth_stamp_=0,last_lidar_stamp_=0;
  std::unique_ptr<Grid> grid_;std::string frame_,base_,camera_frame_,output_frame_,loco_output_frame_;
  double timeout_,spatial_crop_radius_=5.2,spatial_crop_radius_sq_=27.04,spatial_min_height_=-1.0,spatial_max_height_=1.2,bx_=0,by_=0,bz_=0,byaw_=0,last_clock_=-INFINITY;
  double self_filter_x_min_=-0.48,self_filter_x_max_=0.50,self_filter_y_min_=-0.36,self_filter_y_max_=0.36,self_filter_z_min_=-0.36,self_filter_z_max_=0.45;
  rclcpp::Time base_pose_stamp_{0,0,RCL_ROS_TIME};
  RectGridSpec fdm_spec_,loco_spec_;
  float locomotion_height_offset_=0.38f,loco_z_offset_=0.0f;
  std::unique_ptr<SpatialHistory> history_;
  int64_t last_fdm_output_ns_=0;
  bool project_fdm_pose_=false;
  bool history_enabled_=true,compact_height_map_=false;
  bool outlier_enabled_=true;
  RadiusFilter cloud_filter_,lidar_cloud_filter_;
  GridOutlierFilter grid_filter_;
  bool mean_fill_enabled_=false;
  int mean_fill_radius_,mean_fill_min_neighbors_,mean_fill_max_radius_;
  double recent_window_,history_radius_,initial_ground_offset_;
  bool height_trace_=false;
  bool debug_topics_enabled_=false,have_loco_z_=false;
  double loco_base_z_=0.0,loco_base_z_alpha_=0.05,loco_step_threshold_=0.08;
  bool stationary_freeze_enabled_=true,has_motion_ref_=false,is_stationary_=false;
  double stationary_trans_threshold_=0.03,stationary_yaw_threshold_=0.035,stationary_settle_seconds_=1.0,stationary_height_deadband_=0.06;
  double last_motion_x_=0,last_motion_y_=0,last_motion_z_=0,last_motion_yaw_=0,last_motion_time_=0;
  bool height_filter_enabled_=false,lidar_height_filter_enabled_=true,lidar_cloud_enabled_=true;
  double output_resolution_;
  HeightFilter height_filter_;
  double depth_noise_,depth_range_,lidar_noise_=1.0,lidar_range_=6.0;
  int depth_point_stride_,lidar_point_stride_=1;
  tf2::Transform camera_to_base_;
  std::deque<Pending> pending_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_,lidar_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr debug_pub_,lidar_debug_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_,masked_pub_,fdm_observed_pub_,fdm_filled_pub_,fdm_dynamic_pub_,loco_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr motion_status_sub_;
  std::string last_motion_status_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}
int main(int argc,char** argv) {
  rclcpp::init(argc,argv);
  try {rclcpp::spin(std::make_shared<lidar_elevation::Node>());}
  catch(const std::exception& e){fprintf(stderr,"lidar_elevation: %s\n",e.what());rclcpp::shutdown();return 1;}
  rclcpp::shutdown();return 0;
}
