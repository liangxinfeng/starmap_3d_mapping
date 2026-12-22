#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};



// Corresponds to super_lio_slam__msg__CloudPose
/// CloudPose.msg

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct CloudPose {

    // This member is not documented.
    #[allow(missing_docs)]
    pub pose: geometry_msgs::msg::Pose,


    // This member is not documented.
    #[allow(missing_docs)]
    pub cloud: sensor_msgs::msg::PointCloud2,

}



impl Default for CloudPose {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::CloudPose::default())
  }
}

impl rosidl_runtime_rs::Message for CloudPose {
  type RmwMsg = super::msg::rmw::CloudPose;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        pose: geometry_msgs::msg::Pose::into_rmw_message(std::borrow::Cow::Owned(msg.pose)).into_owned(),
        cloud: sensor_msgs::msg::PointCloud2::into_rmw_message(std::borrow::Cow::Owned(msg.cloud)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        pose: geometry_msgs::msg::Pose::into_rmw_message(std::borrow::Cow::Borrowed(&msg.pose)).into_owned(),
        cloud: sensor_msgs::msg::PointCloud2::into_rmw_message(std::borrow::Cow::Borrowed(&msg.cloud)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      pose: geometry_msgs::msg::Pose::from_rmw_message(msg.pose),
      cloud: sensor_msgs::msg::PointCloud2::from_rmw_message(msg.cloud),
    }
  }
}


// Corresponds to super_lio_slam__msg__CloudPose2
/// CloudPose2.msg

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct CloudPose2 {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub pose: Vec<f32>,

    /// dense point cloud
    pub cloud_lidar: Vec<f32>,

}



impl Default for CloudPose2 {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::CloudPose2::default())
  }
}

impl rosidl_runtime_rs::Message for CloudPose2 {
  type RmwMsg = super::msg::rmw::CloudPose2;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        pose: msg.pose.as_slice().into(),
        cloud_lidar: msg.cloud_lidar.as_slice().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
        pose: msg.pose.as_slice().into(),
        cloud_lidar: msg.cloud_lidar.as_slice().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      pose: msg.pose.into(),
      cloud_lidar: msg.cloud_lidar.into(),
    }
  }
}


// Corresponds to super_lio_slam__msg__ObservationCount
/// One sample per ESKF increment computation, after assembling the measurement.
/// The header stamp is the scan end time; frame_id is the frontend world frame.

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ObservationCount {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,

    /// Monotonic within this frontend instance, starting at 1. Empty scans may leave gaps.
    pub scan_id: u64,

    /// One-based iteration within this scan; early convergence reduces the sample count.
    pub iteration: u32,

    /// Number of downsampled scan points supplied to Observe().
    pub input_points: u64,

    /// Scalar point-to-plane residuals actually accumulated into H^T V^-1 H and H^T V^-1 r.
    /// This excludes the IMU prior, rejected points and merely successful KNN queries.
    pub observation_count: u64,

}



impl Default for ObservationCount {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::ObservationCount::default())
  }
}

impl rosidl_runtime_rs::Message for ObservationCount {
  type RmwMsg = super::msg::rmw::ObservationCount;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        scan_id: msg.scan_id,
        iteration: msg.iteration,
        input_points: msg.input_points,
        observation_count: msg.observation_count,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
      scan_id: msg.scan_id,
      iteration: msg.iteration,
      input_points: msg.input_points,
      observation_count: msg.observation_count,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      scan_id: msg.scan_id,
      iteration: msg.iteration,
      input_points: msg.input_points,
      observation_count: msg.observation_count,
    }
  }
}


