#ifndef PT_CONTROL_HPP
#define PT_CONTROL_HPP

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
#include "serial_driver/serial_driver.hpp"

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

#include "pt_ros2/binary.h"

#include "pt_ros2/msg/drive_fdk_error.hpp"
#include "pt_ros2/msg/frame.hpp"

#include "robot_ros2_msgs/msg/auto_charge.hpp"
#include "robot_ros2_msgs/msg/battery_state.hpp"
#include "robot_ros2_msgs/msg/chassis_date.hpp"
#include "robot_ros2_msgs/msg/chassis_parameter.hpp"
#include "robot_ros2_msgs/msg/chassis_state.hpp"
#include "robot_ros2_msgs/msg/chassis_velocity.hpp"
#include "robot_ros2_msgs/msg/four_wheel_diff_current.hpp"
#include "robot_ros2_msgs/msg/four_wheel_diff_speed.hpp"
#include "robot_ros2_msgs/msg/hardware_version.hpp"
#include "robot_ros2_msgs/msg/remote_control.hpp"
#include "robot_ros2_msgs/msg/software_version.hpp"

namespace pt_control
{

using DriveFdkError = pt_ros2::msg::DriveFdkError;
using Frame         = pt_ros2::msg::Frame;

using AutoCharge           = robot_ros2_msgs::msg::AutoCharge;
using BatteryState         = robot_ros2_msgs::msg::BatteryState;
using ChassisDate          = robot_ros2_msgs::msg::ChassisDate;
using ChassisParameter     = robot_ros2_msgs::msg::ChassisParameter;
using ChassisState         = robot_ros2_msgs::msg::ChassisState;
using ChassisVelocity      = robot_ros2_msgs::msg::ChassisVelocity;
using FourWheelDiffCurrent = robot_ros2_msgs::msg::FourWheelDiffCurrent;
using FourWheelDiffSpeed   = robot_ros2_msgs::msg::FourWheelDiffSpeed;
using HardwareVersion      = robot_ros2_msgs::msg::HardwareVersion;
using RemoteControl        = robot_ros2_msgs::msg::RemoteControl;
using SoftwareVersion      = robot_ros2_msgs::msg::SoftwareVersion;

#define logs_debug(...)     do{if(param_.log){printf("\033[33m[PT] [DEBUG] "); printf(__VA_ARGS__); printf("\033[0m\n"); fflush(stdout);}}while(0)
#define logs_info(...)      do{if(param_.log){printf(        "[PT] [INFO] ");  printf(__VA_ARGS__); printf("\n");        fflush(stdout);}}while(0)
#define logs_error(...)     do{if(param_.log){printf("\033[31m[PT] [ERROR] "); printf(__VA_ARGS__); printf("\033[0m\n"); fflush(stdout);}}while(0)

#define logs_debug_stream(args)    do{if(param_.log){std::cout << "\033[33m" << "[PT]" << " " << "[DEBUG]" << " " << args << "\033[0m" << std::endl; std::cout.flush();}}while(0)
#define logs_info_stream(args)     do{if(param_.log){std::cout <<               "[PT]" << " " << "[INFO]"  << " " << args              << std::endl; std::cout.flush();}}while(0)
#define logs_error_stream(args)    do{if(param_.log){std::cout << "\033[31m" << "[PT]" << " " << "[ERROR]" << " " << args << "\033[0m" << std::endl; std::cout.flush();}}while(0)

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

enum class TransmitCmd
{
  state_upload  = 0x01,
  set_velocity  = 0x02,
  set_stop      = 0x03,
  fault_clean   = 0x05,
  set_charge    = 0x06,
  get_software  = 0x07,
  get_hardware  = 0x08,
  get_param     = 0x09,
  get_date      = 0x0A,
  get_drive     = 0xB0,
  drive_upload  = 0xB1,
  charge_upload = 0xB2,
  remote_upload = 0xB3,
};

enum class ReceiveCmd
{
  state = 0x81,
  drive_full = 0xB0,
  drive_base = 0xB1,
  software = 0x87,
  hardware = 0x88,
  param = 0x89,
  date = 0x8A,
  charge = 0xB2,
  remote = 0xB3,
};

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
  std::string port;
  int baudrate = 0;

  bool odom = true;

  bool log = true;
  bool original = false;

  double sub_interval;
  rclcpp::Time sub_last_time;
};

struct Pub
{
  rclcpp::Publisher<Frame>::SharedPtr frame;
  rclcpp::Publisher<DriveFdkError>::SharedPtr drive_fdk_front_left_error;
  rclcpp::Publisher<DriveFdkError>::SharedPtr drive_fdk_front_right_error;
  rclcpp::Publisher<DriveFdkError>::SharedPtr drive_fdk_rear_left_error;
  rclcpp::Publisher<DriveFdkError>::SharedPtr drive_fdk_rear_right_error;

  rclcpp::Publisher<AutoCharge>::SharedPtr auto_charge;
  rclcpp::Publisher<BatteryState>::SharedPtr battery;
  rclcpp::Publisher<ChassisDate>::SharedPtr date;
  rclcpp::Publisher<ChassisParameter>::SharedPtr parameter;
  rclcpp::Publisher<ChassisState>::SharedPtr state;
  rclcpp::Publisher<ChassisVelocity>::SharedPtr velocity;
  rclcpp::Publisher<FourWheelDiffCurrent>::SharedPtr current;
  rclcpp::Publisher<FourWheelDiffSpeed>::SharedPtr speed;
  rclcpp::Publisher<HardwareVersion>::SharedPtr hardware_version;
  rclcpp::Publisher<RemoteControl>::SharedPtr remote_ctrl;
  rclcpp::Publisher<SoftwareVersion>::SharedPtr software_version;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom;
};

struct Sub
{
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr velocity;
  rclcpp::Subscription<FourWheelDiffSpeed>::SharedPtr speed;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr stop_ctrl;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr fault_clean;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr collision_clean;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr auto_charge_ctrl;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr odom_clean;
};

struct Tim
{
  rclcpp::TimerBase::SharedPtr serial_init;
  rclcpp::TimerBase::SharedPtr pkg_loop;
  rclcpp::TimerBase::SharedPtr pkg_receive;
};

struct Msg
{
  Frame frame;
  DriveFdkError drive_fdk_front_left_error;
  DriveFdkError drive_fdk_front_right_error;
  DriveFdkError drive_fdk_rear_left_error;
  DriveFdkError drive_fdk_rear_right_error;

  AutoCharge auto_charge;
  BatteryState battery_state;
  ChassisDate chassis_date;
  ChassisParameter chassis_parameter;
  ChassisState chassis_state;
  ChassisVelocity chassis_velocity;
  FourWheelDiffCurrent current;
  FourWheelDiffSpeed speed;
  HardwareVersion hardware_version;
  RemoteControl remote_control;
  SoftwareVersion software_version;
};

struct SerialStep
{
  bool create = false;
  bool close = false;
  bool open = false;

  void clean(void)
  {
    create = false;
    close = false;
    open = false;
  }

  bool finish(void)
  {
    return ((create && close && open) == true) ? true : false;
  }
};

struct SerialPort
{
  std::unique_ptr<drivers::common::IoContext> ctx{};
  std::unique_ptr<drivers::serial_driver::SerialDriver> driver;

  std::deque<uint8_t> rx;
  std::deque<std::vector<uint8_t>> tx;
};

struct Odom
{
  double x = 0;
  double y = 0;
  double yaw = 0;
  rclcpp::Time last_time;
  nav_msgs::msg::Odometry value;

  void clean(void)
  {
    x = 0; y = 0; yaw = 0;
    value.pose.pose.position.x = x;
    value.pose.pose.position.y = y;
    last_time = rclcpp::Clock().now();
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

  const size_t max_num = 9;

  /* get once */

  PkgGet get_software_version;
  PkgGet get_hardware_version;
  PkgGet get_parameter;
  PkgGet get_date;

  /* upload */

  PkgGet state_upload;
  PkgGet drive_upload;
  PkgGet auto_charge_upload;
  PkgGet remote_ctrl_upload;

  /* loop get */

  PkgGet get_drive;

  /* not use */

  //

};

class PtControl : public rclcpp::Node
{

public:

  PtControl(void);
  ~PtControl(void);

private:

  Param param_;
  Pub pub_;
  Sub sub_;
  Tim tim_;
  Msg msg_;
  SerialStep step_;
  SerialPort port_;
  Odom odom_;
  Pkg pkg_;

  bool subIntervalCheck(void);

  void serialInit(void);
  void serialReset(void);
  bool serialCreate(void);
  bool serialOpen(void);
  bool serialClose(void);
  void serialRead(const std::vector<uint8_t> &array, const size_t &size);
  void serialWrite(std::vector<uint8_t> &array);

  void pkgReceive(void);
  void pkgProcess(void);

  void pkgOdomCalculation(double linear, double radian);
  void pkgFormatFrame(TransmitCmd cmd, size_t data_len, uint8_t *data_buffe, std::vector<uint8_t> &tx_buffer);

  void pkgSetStateUpload(bool enable);
  void pkgSetDriveUpload(bool enable);
  void pkgSetAutoChargeUpload(bool enable);
  void pkgSetRemoteCtrlUpload(bool enable);

  void pkgSetVelocity(double linear, double radian);
  void pkgSetSpeed(int16_t left_speed, int16_t right_speed);
  void pkgSetStop(bool enable);
  void pkgFaultClean(void);
  void pkgCollisionClean(void);
  void pkgSetAutoCharge(uint8_t charge_type);

  void pkgGetDrive(void);

  void pkgGetParameter(void);
  void pkgGetSoftwareVersion(void);
  void pkgGetHardwareVersion(void);
  void pkgGetDate(void);

  void pkgLoopInit(void);
  void pkgLoopReset(void);
  void pkgGetLoop(void);
  PkgGetCode pkgGetCheck(PkgGet &pkg, uint32_t &step);

};

}

#endif