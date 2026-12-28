
#include <signal.h>
#include <ros/ros.h>

#include "lifting_platform_ros/lifting_platform_ros_pkg.h"

Ctrl ctrl;

int main(int argc, char *argv[])
{
  ros::init(argc, argv, "lifting_platform_ros_node");
  /* ros::init(argc, argv, "lifting_platform_ros_node", ros::init_options::NoSigintHandler); */

  ros::NodeHandle nh;
  ros::NodeHandle n("~");

  n.param<std::string>("lifting_platform_port", ctrl.param.port, "/dev/ttyUSB0");
  n.param<int>("lifting_platform_baudrate", ctrl.param.baudrate, 115200);
  n.param<bool>("lifting_platform_log_display", ctrl.param.logs, true);
  n.param<bool>("lifting_platform_original_display", ctrl.param.original, false);

  ctrl.sub.velocity = nh.subscribe<std_msgs::Int8>("/lifting_platform/velocity_ctrl", 100,
  boost::function<void (const std_msgs::Int8::ConstPtr &)>(
  [&](const std_msgs::Int8::ConstPtr &msg)
  {
    pkgSetVelocity(msg->data);
  }));
  ctrl.sub.position = nh.subscribe<PositionCtrl>("/lifting_platform/position_ctrl", 100,
  boost::function<void (const PositionCtrl::ConstPtr &)>(
  [&](const PositionCtrl::ConstPtr &msg)
  {
    pkgSetPosition(msg->velocity, msg->hight);
  }));

  ctrl.pub.state         = nh.advertise<State>("/lifting_platform/state_info", 100);
  ctrl.pub.motion        = nh.advertise<Motion>("/lifting_platform/motion_info", 100);
  ctrl.pub.drive_error_1 = nh.advertise<std_msgs::UInt16>("/lifting_platform/drive_error_1_info", 100);
  ctrl.pub.drive_error_2 = nh.advertise<std_msgs::UInt16>("/lifting_platform/drive_error_2_info", 100);

  ctrl.pub.frame = nh.advertise<Frame>("/lifting_platform/frame", 100);

  ros::Timer tim_serial_init = nh.createTimer(ros::Duration(1 /* s, double */),
  boost::function<void (const ros::TimerEvent &)>(
  [&](const ros::TimerEvent &event)
  {
    serialInit();
  }), false, true);

  ros::Timer tim_serial_read = nh.createTimer(ros::Duration(0.001 /* s, double */),
  boost::function<void (const ros::TimerEvent &)>(
  [&](const ros::TimerEvent &event)
  {
    serialRead();
  }), false, true);

  ros::Timer tim_serial_write = nh.createTimer(ros::Duration(0.001 /* s, double */),
  boost::function<void (const ros::TimerEvent &)>(
  [&](const ros::TimerEvent &event)
  {
    serialWrite();
  }), false, true);

  ros::Timer tim_pkg_receive = nh.createTimer(ros::Duration(0.001f /* s, double */),
  boost::function<void (const ros::TimerEvent &)>(
  [&](const ros::TimerEvent &event)
  {
    pkgReceive();
  }), false, true);

  ros::Timer tim_pkg_loop = nh.createTimer(ros::Duration(((float)ctrl.pkg.cycle) * 0.001f /* s, double */),
  boost::function<void (const ros::TimerEvent &)>(
  [&](const ros::TimerEvent &event)
  {
    pkgGetLoop();
  }), false, true);

  pkgLoopInit();

  /* signal(SIGINT, node_sigint_handle); */

  ros::Rate rate(cycle_ms_to_freq(1));

  while(ros::ok())
  {
    // do sth

    /* ros::spin(); */
    ros::spinOnce();

    rate.sleep();
  }

  exit(0);
}

void node_sigint_handle(int sig)
{
  ros::shutdown();
}
