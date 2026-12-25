#ifndef MT_CAN_CONTROL_HPP
#define MT_CAN_CONTROL_HPP

#include <cstdio>
#include <memory>
#include <chrono>
#include <vector>
#include <deque>
#include <stdint.h>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/byte.hpp"
#include "std_msgs/msg/char.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/int8.hpp"
#include "std_msgs/msg/int16.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/int64.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "std_msgs/msg/u_int16.hpp"
#include "std_msgs/msg/u_int32.hpp"
#include "std_msgs/msg/u_int64.hpp"
#include "std_msgs/msg/byte_multi_array.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/int8_multi_array.hpp"
#include "std_msgs/msg/int16_multi_array.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"
#include "std_msgs/msg/int64_multi_array.hpp"
#include "std_msgs/msg/u_int16_multi_array.hpp"
#include "std_msgs/msg/u_int32_multi_array.hpp"
#include "std_msgs/msg/u_int64_multi_array.hpp"

#include "mt_can_ros2/binary.h"
#include "mt_can_ros2/controlcan.h"

#include "mt_can_ros2/msg/drive_fdk_error.hpp"
#include "mt_can_ros2/msg/frame.hpp"

#include "robot_ros2_msgs/msg/ackermann_current.hpp"
#include "robot_ros2_msgs/msg/ackermann_speed.hpp"
#include "robot_ros2_msgs/msg/battery_state.hpp"
#include "robot_ros2_msgs/msg/chassis_state.hpp"
#include "robot_ros2_msgs/msg/chassis_velocity.hpp"
#include "robot_ros2_msgs/msg/remote_control.hpp"

namespace mt_can_control
{

using DriveFdkError = mt_can_ros2::msg::DriveFdkError;
using Frame         = mt_can_ros2::msg::Frame;

using AckermannCurrent = robot_ros2_msgs::msg::AckermannCurrent;
using AckermannSpeed   = robot_ros2_msgs::msg::AckermannSpeed;
using BatteryState     = robot_ros2_msgs::msg::BatteryState;
using ChassisState     = robot_ros2_msgs::msg::ChassisState;
using ChassisVelocity  = robot_ros2_msgs::msg::ChassisVelocity;
using RemoteControl    = robot_ros2_msgs::msg::RemoteControl;

#if 0
#define logs_debug(...)     do{if(param_.log){printf("\033[33m[MT] [DEBUG] "); printf(__VA_ARGS__); printf("\033[0m\n"); fflush(stdout);}}while(0)
#define logs_info(...)      do{if(param_.log){printf(        "[MT] [INFO] ");  printf(__VA_ARGS__); printf("\n");        fflush(stdout);}}while(0)
#define logs_error(...)     do{if(param_.log){printf("\033[31m[MT] [ERROR] "); printf(__VA_ARGS__); printf("\033[0m\n"); fflush(stdout);}}while(0)

#define logs_debug_stream(args)    do{if(param_.log){std::cout << "\033[33m" << "[MT]" << " " << "[DEBUG]" << " " << args << "\033[0m" << std::endl; std::cout.flush();}}while(0)
#define logs_info_stream(args)     do{if(param_.log){std::cout <<               "[MT]" << " " << "[INFO]"  << " " << args              << std::endl; std::cout.flush();}}while(0)
#define logs_error_stream(args)    do{if(param_.log){std::cout << "\033[31m" << "[MT]" << " " << "[ERROR]" << " " << args << "\033[0m" << std::endl; std::cout.flush();}}while(0)
#endif

#if 1
#define logs_debug(...)     do{if(param_.log){RCLCPP_DEBUG(this->get_logger(), "[MT] " __VA_ARGS__);}}while(0)
#define logs_info(...)      do{if(param_.log){RCLCPP_INFO (this->get_logger(), "[MT] " __VA_ARGS__);}}while(0)
#define logs_error(...)     do{if(true      ){RCLCPP_ERROR(this->get_logger(), "[MT] " __VA_ARGS__);}}while(0)

#define logs_debug_stream(args)    do{if(param_.log){RCLCPP_DEBUG_STREAM(this->get_logger(), "[MT] " << args);}}while(0)
#define logs_info_stream(args)     do{if(param_.log){RCLCPP_INFO_STREAM (this->get_logger(), "[MT] " << args);}}while(0)
#define logs_error_stream(args)    do{if(true      ){RCLCPP_ERROR_STREAM(this->get_logger(), "[MT] " << args);}}while(0)
#endif

#define pkgInfoDisplay(name, max_cnt, str) \
do                                         \
{                                          \
  static uint8_t name##_cnt = 0;           \
                                           \
  name##_cnt++;                            \
                                           \
  if(name##_cnt == max_cnt)                \
  {                                        \
    name##_cnt = 0;                        \
    logs_info(str);                        \
  }                                        \
}                                          \
while(0)

#define CAN_DEVICE_TYPE       VCI_USBCAN2
#define CAN_DEVICE_INDEX      0
#define CAN_DEVICE_CHANNEL    0

#define angle_to_rad(angle)    ((float)(((angle) * 3.14159265f) / 180.0f))
#define rad_to_angle(rad)      ((float)(((rad) * 180.0f) / 3.14159265f))

enum class PkgGetCode
{
  send,
  get,
  wait,
  skip,
  timeout,
};

struct Param
{
  bool log = true;
  bool original = false;
  bool skip_find = true;
};

struct Pub
{
  rclcpp::Publisher<Frame>::SharedPtr frame;
  rclcpp::Publisher<DriveFdkError>::SharedPtr drive_fdk_steering_error;
  rclcpp::Publisher<DriveFdkError>::SharedPtr drive_fdk_left_error;
  rclcpp::Publisher<DriveFdkError>::SharedPtr drive_fdk_right_error;

  rclcpp::Publisher<AckermannCurrent>::SharedPtr current;
  rclcpp::Publisher<AckermannSpeed>::SharedPtr speed;
  rclcpp::Publisher<BatteryState>::SharedPtr battery;
  rclcpp::Publisher<ChassisState>::SharedPtr state;
  rclcpp::Publisher<ChassisVelocity>::SharedPtr velocity;
  rclcpp::Publisher<RemoteControl>::SharedPtr remote_ctrl;
};

struct Sub
{
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr velocity;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr lamp_ctrl;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr stop_ctrl;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr collision_clean;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr fault_clean;
};

struct Tim
{
  rclcpp::TimerBase::SharedPtr can_init;
  rclcpp::TimerBase::SharedPtr pkg_loop;
  rclcpp::TimerBase::SharedPtr pkg_receive;
};

struct Msg
{
  Frame frame;
  DriveFdkError drive_fdk_steering_error;
  DriveFdkError drive_fdk_left_error;
  DriveFdkError drive_fdk_right_error;

  AckermannCurrent current;
  AckermannSpeed speed;
  BatteryState battery_state;
  ChassisState chassis_state;
  ChassisVelocity chassis_velocity;
  RemoteControl remote_control;
};

struct CanStep
{
  bool find = false;
  bool open = false;
  bool init = false;
  bool start = false;

  void clean(void)
  {
    find = false; open = false;
    init = false; start = false;
  }

  bool finish(void)
  {
    return ((find && open && init && start) == true) ? true : false;
  }
};

struct PkgFlag
{
  bool once = false;

  bool request = false;
  bool response = false;

  uint32_t timeout_cnt = 0;
};

struct PkgGet
{
  bool do_once = false;
  uint32_t timeout_ms = 0;

  PkgFlag flag;

  void setOnce(bool set) {do_once = set;}
  void setTimeout(uint32_t ms) {timeout_ms = ms;}
  void flagClean(void) {flag = PkgFlag();}

  void setResponse(void) {if(flag.request == true) {flag.response = true;}}
};

struct Pkg
{
  uint32_t cycle = 100;
  uint32_t step = 0;

  const size_t max_num = 0;

  /* get once */

  //

  /* upload */

  //

  /* loop get */

  //

  /* not use */

  PkgGet do_nothing;

};

class MtCanControl : public rclcpp::Node
{

public:

  MtCanControl(void);
  ~MtCanControl(void);

private:

  Param param_;
  Pub pub_;
  Sub sub_;
  Tim tim_;
  Msg msg_;
  CanStep step_;
  Pkg pkg_;

  void canStep(void);
  bool canFindDevice(void);
  bool canOpenDevice(void);
  bool canCloseDevice(void);
  bool canInitDevice(void);
  bool canStartDevice(void);
  bool canResetDevice(void);

  void canTransmit(VCI_CAN_OBJ *tx_buff, uint32_t tx_len);
  void canReceive(void);
  void canProcess(uint32_t id, uint8_t (&data)[8], uint8_t data_len);

  void pkgSetVelocity(double linear, double radian);
  void pkgSetLamp(bool enable);
  void pkgSetStop(bool enable);
  void pkgCollisionClean(void);
  void pkgFaultClean(void);

  void pkgLoopInit(void);
  void pkgLoopReset(void);
  void pkgGetLoop(void);
  PkgGetCode pkgGetCheck(PkgGet &pkg, uint32_t &step);

};

}

#endif