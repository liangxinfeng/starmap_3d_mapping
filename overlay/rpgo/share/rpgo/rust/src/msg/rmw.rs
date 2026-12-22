#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};


#[link(name = "rpgo__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__rpgo__msg__KeyFrame() -> *const std::ffi::c_void;
}

#[link(name = "rpgo__rosidl_generator_c")]
extern "C" {
    fn rpgo__msg__KeyFrame__init(msg: *mut KeyFrame) -> bool;
    fn rpgo__msg__KeyFrame__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<KeyFrame>, size: usize) -> bool;
    fn rpgo__msg__KeyFrame__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<KeyFrame>);
    fn rpgo__msg__KeyFrame__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<KeyFrame>, out_seq: *mut rosidl_runtime_rs::Sequence<KeyFrame>) -> bool;
}

// Corresponds to rpgo__msg__KeyFrame
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct KeyFrame {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub id: u64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub odom_pose: geometry_msgs::msg::rmw::Pose,


    // This member is not documented.
    #[allow(missing_docs)]
    pub cloud: sensor_msgs::msg::rmw::PointCloud2,

}



impl Default for KeyFrame {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !rpgo__msg__KeyFrame__init(&mut msg as *mut _) {
        panic!("Call to rpgo__msg__KeyFrame__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for KeyFrame {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { rpgo__msg__KeyFrame__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { rpgo__msg__KeyFrame__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { rpgo__msg__KeyFrame__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for KeyFrame {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for KeyFrame where Self: Sized {
  const TYPE_NAME: &'static str = "rpgo/msg/KeyFrame";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__rpgo__msg__KeyFrame() }
  }
}


