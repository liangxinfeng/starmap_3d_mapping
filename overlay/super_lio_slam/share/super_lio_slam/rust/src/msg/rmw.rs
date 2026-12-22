#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};


#[link(name = "super_lio_slam__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__super_lio_slam__msg__CloudPose() -> *const std::ffi::c_void;
}

#[link(name = "super_lio_slam__rosidl_generator_c")]
extern "C" {
    fn super_lio_slam__msg__CloudPose__init(msg: *mut CloudPose) -> bool;
    fn super_lio_slam__msg__CloudPose__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<CloudPose>, size: usize) -> bool;
    fn super_lio_slam__msg__CloudPose__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<CloudPose>);
    fn super_lio_slam__msg__CloudPose__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<CloudPose>, out_seq: *mut rosidl_runtime_rs::Sequence<CloudPose>) -> bool;
}

// Corresponds to super_lio_slam__msg__CloudPose
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// CloudPose.msg

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct CloudPose {

    // This member is not documented.
    #[allow(missing_docs)]
    pub pose: geometry_msgs::msg::rmw::Pose,


    // This member is not documented.
    #[allow(missing_docs)]
    pub cloud: sensor_msgs::msg::rmw::PointCloud2,

}



impl Default for CloudPose {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !super_lio_slam__msg__CloudPose__init(&mut msg as *mut _) {
        panic!("Call to super_lio_slam__msg__CloudPose__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for CloudPose {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { super_lio_slam__msg__CloudPose__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { super_lio_slam__msg__CloudPose__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { super_lio_slam__msg__CloudPose__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for CloudPose {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for CloudPose where Self: Sized {
  const TYPE_NAME: &'static str = "super_lio_slam/msg/CloudPose";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__super_lio_slam__msg__CloudPose() }
  }
}


#[link(name = "super_lio_slam__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__super_lio_slam__msg__CloudPose2() -> *const std::ffi::c_void;
}

#[link(name = "super_lio_slam__rosidl_generator_c")]
extern "C" {
    fn super_lio_slam__msg__CloudPose2__init(msg: *mut CloudPose2) -> bool;
    fn super_lio_slam__msg__CloudPose2__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<CloudPose2>, size: usize) -> bool;
    fn super_lio_slam__msg__CloudPose2__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<CloudPose2>);
    fn super_lio_slam__msg__CloudPose2__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<CloudPose2>, out_seq: *mut rosidl_runtime_rs::Sequence<CloudPose2>) -> bool;
}

// Corresponds to super_lio_slam__msg__CloudPose2
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// CloudPose2.msg

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct CloudPose2 {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub pose: rosidl_runtime_rs::Sequence<f32>,

    /// dense point cloud
    pub cloud_lidar: rosidl_runtime_rs::Sequence<f32>,

}



impl Default for CloudPose2 {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !super_lio_slam__msg__CloudPose2__init(&mut msg as *mut _) {
        panic!("Call to super_lio_slam__msg__CloudPose2__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for CloudPose2 {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { super_lio_slam__msg__CloudPose2__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { super_lio_slam__msg__CloudPose2__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { super_lio_slam__msg__CloudPose2__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for CloudPose2 {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for CloudPose2 where Self: Sized {
  const TYPE_NAME: &'static str = "super_lio_slam/msg/CloudPose2";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__super_lio_slam__msg__CloudPose2() }
  }
}


#[link(name = "super_lio_slam__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__super_lio_slam__msg__ObservationCount() -> *const std::ffi::c_void;
}

#[link(name = "super_lio_slam__rosidl_generator_c")]
extern "C" {
    fn super_lio_slam__msg__ObservationCount__init(msg: *mut ObservationCount) -> bool;
    fn super_lio_slam__msg__ObservationCount__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<ObservationCount>, size: usize) -> bool;
    fn super_lio_slam__msg__ObservationCount__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<ObservationCount>);
    fn super_lio_slam__msg__ObservationCount__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<ObservationCount>, out_seq: *mut rosidl_runtime_rs::Sequence<ObservationCount>) -> bool;
}

// Corresponds to super_lio_slam__msg__ObservationCount
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// One sample per ESKF increment computation, after assembling the measurement.
/// The header stamp is the scan end time; frame_id is the frontend world frame.

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ObservationCount {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,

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
    unsafe {
      let mut msg = std::mem::zeroed();
      if !super_lio_slam__msg__ObservationCount__init(&mut msg as *mut _) {
        panic!("Call to super_lio_slam__msg__ObservationCount__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for ObservationCount {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { super_lio_slam__msg__ObservationCount__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { super_lio_slam__msg__ObservationCount__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { super_lio_slam__msg__ObservationCount__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for ObservationCount {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for ObservationCount where Self: Sized {
  const TYPE_NAME: &'static str = "super_lio_slam/msg/ObservationCount";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__super_lio_slam__msg__ObservationCount() }
  }
}


