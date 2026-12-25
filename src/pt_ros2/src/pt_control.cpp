#include "pt_ros2/pt_control.hpp"

#include <boost/array.hpp>

using namespace pt_control;

using namespace std::chrono_literals;

std::array<double, 36> cov_array = \
{1e-3, 0,    0,   0,   0,   0,
 0,    1e-3, 0,   0,   0,   0,
 0,    0,    1e6, 0,   0,   0,
 0,    0,    0,   1e6, 0,   0,
 0,    0,    0,   0,   1e6, 0,
 0,    0,    0,   0,   0,   1e3};

PtControl::PtControl(void) : Node("pt_ros2_node")
{
  declare_parameter("pt_port", "/dev/ttyUSB0");
  declare_parameter("pt_baudrate", 115200);
  declare_parameter("pt_odom_enable", true);
  declare_parameter("pt_log_display", true);
  declare_parameter("pt_original_display", false);

  param_.port       = get_parameter("pt_port").as_string();
  param_.baudrate   = get_parameter("pt_baudrate").as_int();
  param_.odom       = get_parameter("pt_odom_enable").as_bool();
  param_.log        = get_parameter("pt_log_display").as_bool();
  param_.original   = get_parameter("pt_original_display").as_bool();

  param_.sub_interval = 0.01;  /* (1 / param_.baudrate) * 10.0f; */
  param_.sub_last_time = rclcpp::Clock().now();

  auto qos = rclcpp::QoS(100).transient_local();

  pub_.frame                       = create_publisher<Frame>        ("/pt/frame_info", 100);
  pub_.drive_fdk_front_left_error  = create_publisher<DriveFdkError>("/pt/drive_front_left_error_info", 100);
  pub_.drive_fdk_front_right_error = create_publisher<DriveFdkError>("/pt/drive_front_right_error_info", 100);
  pub_.drive_fdk_rear_left_error   = create_publisher<DriveFdkError>("/pt/drive_rear_left_error_info", 100);
  pub_.drive_fdk_rear_right_error  = create_publisher<DriveFdkError>("/pt/drive_rear_right_error_info", 100);

  pub_.auto_charge      = create_publisher<AutoCharge>             ("/pt/auto_charge_info", 100);
  pub_.battery          = create_publisher<BatteryState>           ("/pt/battery_info", 100);
  pub_.date             = create_publisher<ChassisDate>            ("/pt/date_info", qos);
  pub_.parameter        = create_publisher<ChassisParameter>       ("/pt/parameter_info", qos);
  pub_.state            = create_publisher<ChassisState>           ("/pt/state_info", 100);
  pub_.velocity         = create_publisher<ChassisVelocity>        ("/pt/velocity_info", 100);
  pub_.current          = create_publisher<FourWheelDiffCurrent>   ("/pt/current_info", 100);
  pub_.speed            = create_publisher<FourWheelDiffSpeed>     ("/pt/speed_info", 100);
  pub_.hardware_version = create_publisher<HardwareVersion>        ("/pt/hardware_version_info", qos);
  pub_.remote_ctrl      = create_publisher<RemoteControl>          ("/pt/remote_control_info", 100);
  pub_.software_version = create_publisher<SoftwareVersion>        ("/pt/software_version_info", qos);
  pub_.odom             = create_publisher<nav_msgs::msg::Odometry>("/pt/odom_info", 100);


  sub_.velocity = create_subscription<geometry_msgs::msg::Twist>("/pt/velocity_ctrl", 100,
  [this](const geometry_msgs::msg::Twist::ConstSharedPtr twist)
  {
    if(subIntervalCheck() == false) {return;}
    pkgSetVelocity(twist->linear.x, twist->angular.z);
  });
  sub_.speed = create_subscription<FourWheelDiffSpeed>("/pt/speed_ctrl", 100,
  [this](const FourWheelDiffSpeed::ConstSharedPtr speed)
  {
    if(subIntervalCheck() == false) {return;}
    pkgSetSpeed((speed->front_left + speed->front_right) / 2, (speed->front_right + speed->rear_right) / 2);
  });
  sub_.stop_ctrl = create_subscription<std_msgs::msg::Bool>("/pt/stop_ctrl", 100,
  [this](const std_msgs::msg::Bool::ConstSharedPtr enable)
  {
    if(subIntervalCheck() == false) {return;}
    pkgSetStop(enable->data);
  });
  sub_.fault_clean = create_subscription<std_msgs::msg::Empty>("/pt/fault_clean", 100,
  [this](const std_msgs::msg::Empty::ConstSharedPtr)
  {
    if(subIntervalCheck() == false) {return;}
    pkgFaultClean();
  });
  sub_.collision_clean = create_subscription<std_msgs::msg::Empty>("/pt/collision_clean", 100,
  [this](const std_msgs::msg::Empty::ConstSharedPtr)
  {
    if(subIntervalCheck() == false) {return;}
    pkgCollisionClean();
  });
  sub_.auto_charge_ctrl = create_subscription<std_msgs::msg::UInt8>("/pt/auto_charge_ctrl", 100,
  [this](const std_msgs::msg::UInt8::ConstSharedPtr auto_charge_type)
  {
    if(subIntervalCheck() == false) {return;}
    pkgSetAutoCharge(auto_charge_type->data);
  });
  sub_.odom_clean = create_subscription<std_msgs::msg::Empty>("/pt/odom_clean", 100,
  [this](const std_msgs::msg::Empty::ConstSharedPtr)
  {
    odom_.clean();
  });


  pkgLoopInit();


  tim_.serial_init = create_wall_timer(1s, [this](void)
  {
    serialInit();
  });
  tim_.pkg_loop = create_wall_timer(std::chrono::milliseconds(pkg_.cycle), [this](void)
  {
    pkgGetLoop();
  });
  tim_.pkg_receive = create_wall_timer(1ms, [this](void)
  {
    pkgReceive();
  });

}

PtControl::~PtControl(void)
{
  if(port_.ctx)
    port_.ctx->waitForExit();
}

bool PtControl::subIntervalCheck(void)
{
  if(((rclcpp::Clock().now() - param_.sub_last_time).seconds()) < param_.sub_interval)
  {
    logs_error("Sending failed, the sending interval is too short.");
    logs_error("The data sending cycle should be greater than %.3f seconds, or less than %.3f Hz.", param_.sub_interval, 1 / param_.sub_interval);

    return false;
  }
  else
  {
    param_.sub_last_time = rclcpp::Clock().now();

    return true;
  }

  return false;
}

void PtControl::serialInit(void)
{
  if(step_.finish() == true) {return;}

  step_.create = serialCreate();
  if(step_.create == false) {serialReset(); return;}

  step_.close = serialClose();
  if(step_.close == false) {serialReset(); return;}

  step_.open = serialOpen();
  if(step_.open == false) {serialReset(); return;}
}

void PtControl::serialReset(void)
{
  if(port_.ctx) {port_.ctx->waitForExit();}
  step_.clean();
  port_.rx.clear();
  for(auto &item : port_.tx) {item.clear();}
  port_.tx.clear();
  pkgLoopReset();
}

bool PtControl::serialCreate(void)
{
  try
  {
    logs_info("serial port try create.");

    drivers::serial_driver::SerialPortConfig config(
      static_cast<uint32_t>(param_.baudrate),
      drivers::serial_driver::FlowControl::NONE,
      drivers::serial_driver::Parity::NONE,
      drivers::serial_driver::StopBits::ONE
    );

    port_.ctx = std::make_unique<drivers::common::IoContext>(1);
    port_.driver = std::make_unique<drivers::serial_driver::SerialDriver>(*port_.ctx);

    port_.driver->init_port(param_.port, config);
  }
  catch(const std::exception& e)
  {
    logs_error("serial port create fail.");

    logs_error_stream(e.what());

    return false;
  }

  logs_info("serial port create succeed.");

  return true;
}

bool PtControl::serialOpen(void)
{
  try
  {
    logs_info("serial port try open.");

    if(port_.driver->port()->is_open() == false)
      port_.driver->port()->open();

    port_.driver->port()->async_receive(std::bind(&pt_control::PtControl::serialRead, this, std::placeholders::_1, std::placeholders::_2));

  }
  catch(const std::exception& e)
  {
    logs_error("serial port open fail.");

    logs_error_stream(e.what());

    return false;
  }

  logs_info("serial port open succeed.");

  return true;
}

bool PtControl::serialClose(void)
{
  try
  {
    logs_info("serial port try close.");

    port_.driver->port()->close();
  }
  catch(const std::exception& e)
  {
    logs_error("serial port close fail.");

    logs_error_stream(e.what());

    return false;
  }

  logs_info("serial port close succeed.");

  return true;
}

void PtControl::serialRead(const std::vector<uint8_t> &array, const size_t &size)
{
  if(step_.finish() != true) {return;}

  if(size == 0) {return;}

  for(size_t loop = 0; loop < size; loop++)
    port_.rx.push_back(array.at(loop));
}

void PtControl::serialWrite(std::vector<uint8_t> &array)
{
  if(step_.finish() != true) {return;}

  if(array.size() == 0) {return;}

  try
  {
    /* logs_info("serial port try write."); */

    port_.driver->port()->send(array);
  }
  catch(const std::exception& e)
  {
    logs_error("serial port write fail.");

    logs_error_stream(e.what());

    serialReset();

    return;
  }
}

void PtControl::pkgReceive(void)
{
  if(step_.finish() != true) {return;}

  std::deque<uint8_t> &rx_buffer = port_.rx;

  while(rx_buffer.size() > 6)
  {
    if(rx_buffer.at(0) != 0xED) {rx_buffer.pop_front(); continue;}

    if(rx_buffer.at(1) != 0xDE) {rx_buffer.pop_front(); continue;}

    if(rx_buffer.size() < rx_buffer.at(5)) {return;}

    if(rx_buffer.at(5) < 10) {rx_buffer.pop_front(); continue;}

    uint16_t sum = 0;

    for(int32_t loop = 0; loop < (rx_buffer.at(5) - 4); loop++) {sum = sum + rx_buffer.at(loop);}

    if(rx_buffer.at(rx_buffer.at(5) - 4) != ((sum >> 0) & 0xFF)) {rx_buffer.pop_front(); continue;}

    if(rx_buffer.at(rx_buffer.at(5) - 3) != ((sum >> 8) & 0xFF)) {rx_buffer.pop_front(); continue;}

    if(rx_buffer.at(rx_buffer.at(5) - 2) != 0xBD) {rx_buffer.pop_front(); continue;}

    if(rx_buffer.at(rx_buffer.at(5) - 1) != 0xBC) {rx_buffer.pop_front(); continue;}

    if((param_.log == true) && (param_.original == true))
    {
      printf("rx frame: ");
      for(int32_t loop = 0; loop < rx_buffer.at(5); loop++)
      {
        printf("%02X ", rx_buffer.at(loop));
      }
      printf("\n");
    }

    pkgProcess();

    for(int32_t loop = 0; loop < rx_buffer.at(5); loop++)
    {
      rx_buffer.pop_front();
    }

    /* std::cout << "rx buffe size: " << rx_buffer.size() << std::endl; */
  }
}

void PtControl::pkgProcess(void)
{
  std::deque<uint8_t> &rx_buffer = port_.rx;

  switch((ReceiveCmd)rx_buffer.at(4))
  {
    case ReceiveCmd::state:
    {
      msg_.frame.cmd_81_state.clear();
      for(int32_t loop = 0; loop < rx_buffer.at(5); loop++)
      {msg_.frame.cmd_81_state.push_back(rx_buffer.at(loop));}
      pub_.frame->publish(msg_.frame);

      uint16_t voltage = (uint16_t)((rx_buffer[7] << 8) | (rx_buffer[6] << 0));
      uint16_t state   = (uint16_t)((rx_buffer[9] << 8) | (rx_buffer[8] << 0));
      uint16_t charge  = (uint16_t)((rx_buffer[11] << 8) | (rx_buffer[10] << 0));
      int16_t linear   = (int16_t)((rx_buffer[13] << 8) | (rx_buffer[12] << 0));
      int16_t angular  = (int16_t)((rx_buffer[15] << 8) | (rx_buffer[14] << 0));
      int16_t fl_speed = (int16_t)((rx_buffer[17] << 8) | (rx_buffer[16] << 0));
      int16_t fr_speed = (int16_t)((rx_buffer[19] << 8) | (rx_buffer[18] << 0));
      int16_t bl_speed = (int16_t)((rx_buffer[21] << 8) | (rx_buffer[20] << 0));
      int16_t br_speed = (int16_t)((rx_buffer[23] << 8) | (rx_buffer[22] << 0));

      (void)charge;

      msg_.battery_state.voltage               = ((float)voltage) * 0.1f;
      msg_.chassis_state.stop_button           = (state >> 0) & 0x01;
      msg_.chassis_state.remote_control_stop   = (state >> 1) & 0x01;
      msg_.chassis_state.software_stop         = (state >> 2) & 0x01;
      msg_.chassis_state.remote_control_online = !((state >> 3) & 0x01);
      msg_.chassis_state.motor_drive_online    = !((state >> 4) & B_0000_0011);
      msg_.chassis_state.motor_drive_error     = !!((state >> 6) & B_0000_1111);
      msg_.chassis_state.front_collision       = (state >> 10) & 0x01;
      msg_.chassis_state.rear_collision        = (state >> 11) & 0x01;
      msg_.chassis_state.auto_charge_enable    = (state >> 12) & 0x01;
      msg_.chassis_velocity.linear             = ((float)linear) * 0.001f;
      msg_.chassis_velocity.angular            = ((float)angular) * 0.001f;
      msg_.speed.front_left                    = fl_speed;
      msg_.speed.front_right                   = fr_speed;
      msg_.speed.rear_left                     = bl_speed;
      msg_.speed.rear_right                    = br_speed;

      pub_.state->publish(msg_.chassis_state);
      pub_.battery->publish(msg_.battery_state);
      pub_.velocity->publish(msg_.chassis_velocity);
      pub_.speed->publish(msg_.speed);

      pkgOdomCalculation(msg_.chassis_velocity.linear, msg_.chassis_velocity.angular);

      pkg_.state_upload.setResponse();

      pkgInfoDisplay(state, 50, "get state success.");

      break;
    }
    case ReceiveCmd::drive_full:
    {
      msg_.frame.cmd_b0_drive_full.clear();
      for(int32_t loop = 0; loop < rx_buffer.at(5); loop++)
      {msg_.frame.cmd_b0_drive_full.push_back(rx_buffer.at(loop));}
      pub_.frame->publish(msg_.frame);

      uint16_t fl_error = (uint16_t)((rx_buffer[7] << 8) | (rx_buffer[6] << 0));
      uint16_t fr_error = (uint16_t)((rx_buffer[9] << 8) | (rx_buffer[8] << 0));
      uint16_t bl_error = (uint16_t)((rx_buffer[11] << 8) | (rx_buffer[10] << 0));
      uint16_t br_error = (uint16_t)((rx_buffer[13] << 8) | (rx_buffer[12] << 0));

      uint16_t fl_state = (uint16_t)((rx_buffer[15] << 8) | (rx_buffer[14] << 0));
      uint16_t fr_state = (uint16_t)((rx_buffer[17] << 8) | (rx_buffer[16] << 0));
      uint16_t bl_state = (uint16_t)((rx_buffer[19] << 8) | (rx_buffer[18] << 0));
      uint16_t br_state = (uint16_t)((rx_buffer[21] << 8) | (rx_buffer[20] << 0));

      int16_t fl_current = (int16_t)((rx_buffer[23] << 8) | (rx_buffer[22] << 0));
      int16_t fr_current = (int16_t)((rx_buffer[25] << 8) | (rx_buffer[24] << 0));
      int16_t bl_current = (int16_t)((rx_buffer[27] << 8) | (rx_buffer[26] << 0));
      int16_t br_current = (int16_t)((rx_buffer[29] << 8) | (rx_buffer[28] << 0));

      uint16_t fl_max_current = (uint16_t)((rx_buffer[31] << 8) | (rx_buffer[30] << 0));
      uint16_t fr_max_current = (uint16_t)((rx_buffer[33] << 8) | (rx_buffer[32] << 0));
      uint16_t bl_max_current = (uint16_t)((rx_buffer[35] << 8) | (rx_buffer[34] << 0));
      uint16_t br_max_current = (uint16_t)((rx_buffer[37] << 8) | (rx_buffer[36] << 0));

      uint16_t front_temperature = (uint16_t)((rx_buffer[39] << 8) | (rx_buffer[38] << 0));
      uint16_t back_temperature = (uint16_t)((rx_buffer[41] << 8) | (rx_buffer[40] << 0));

      uint16_t front_voltage = (uint16_t)((rx_buffer[43] << 8) | (rx_buffer[42] << 0));
      uint16_t back_voltage = (uint16_t)((rx_buffer[45] << 8) | (rx_buffer[44] << 0));

      (void)fl_state; (void)fr_state; (void)bl_state; (void)br_state;
      (void)fl_current; (void)fr_current; (void)bl_current; (void)br_current;
      (void)fl_max_current; (void)fr_max_current; (void)bl_max_current; (void)br_max_current;
      (void)front_temperature; (void)back_temperature;
      (void)front_voltage; (void)back_voltage;

      for(int32_t loop = 0; loop < 4; loop++)
      {
        DriveFdkError *drive_error = nullptr;
        uint16_t *error = nullptr;

        switch(loop)
        {
          case 0: {drive_error = &msg_.drive_fdk_front_left_error;  error = &fl_error; break;}
          case 1: {drive_error = &msg_.drive_fdk_front_right_error; error = &fr_error; break;}
          case 2: {drive_error = &msg_.drive_fdk_rear_left_error;   error = &bl_error; break;}
          case 3: {drive_error = &msg_.drive_fdk_rear_right_error;  error = &br_error; break;}
        }

        drive_error->power_low      = (*error >> 0) & 0x01;
        drive_error->position_error = (*error >> 1) & 0x01;
        drive_error->hall_error     = (*error >> 2) & 0x01;
        drive_error->current_over   = (*error >> 3) & 0x01;
        drive_error->drive_over     = (*error >> 4) & 0x01;
        drive_error->eeprom_error   = (*error >> 5) & 0x01;
        drive_error->igbt_error     = (*error >> 6) & 0x01;
        drive_error->drive_hot      = (*error >> 7) & 0x01;
        drive_error->motor_error    = (*error >> 8) & 0x01;
        drive_error->current_error  = (*error >> 9) & 0x01;
        drive_error->speed_error    = (*error >> 10) & 0x01;
        drive_error->motor_hot      = (*error >> 11) & 0x01;
        drive_error->power_hight    = (*error >> 12) & 0x01;
        drive_error->run_error      = (*error >> 13) & 0x01;
        drive_error->hot_warn       = (*error >> 14) & 0x01;
        drive_error->reserved       = (*error >> 15) & 0x01;
      }

      pub_.drive_fdk_front_left_error->publish(msg_.drive_fdk_front_left_error);
      pub_.drive_fdk_front_right_error->publish(msg_.drive_fdk_front_right_error);
      pub_.drive_fdk_rear_left_error->publish(msg_.drive_fdk_rear_left_error);
      pub_.drive_fdk_rear_right_error->publish(msg_.drive_fdk_rear_right_error);

      pkg_.get_drive.setResponse();

      pkgInfoDisplay(drive_full, 10, "get drive full success.");

      break;
    }
    case ReceiveCmd::drive_base:
    {
      msg_.frame.cmd_b1_drive_base.clear();
      for(int32_t loop = 0; loop < rx_buffer.at(5); loop++)
      {msg_.frame.cmd_b1_drive_base.push_back(rx_buffer.at(loop));}
      pub_.frame->publish(msg_.frame);

      int16_t fl_current = (int16_t)((rx_buffer[7] << 8) | (rx_buffer[6] << 0));
      int16_t fr_current = (int16_t)((rx_buffer[9] << 8) | (rx_buffer[8] << 0));
      int16_t bl_current = (int16_t)((rx_buffer[11] << 8) | (rx_buffer[10] << 0));
      int16_t br_current = (int16_t)((rx_buffer[13] << 8) | (rx_buffer[12] << 0));

      uint16_t front_voltage = (uint16_t)((rx_buffer[15] << 8) | (rx_buffer[14] << 0));
      uint16_t back_voltage = (uint16_t)((rx_buffer[17] << 8) | (rx_buffer[16] << 0));

      (void)front_voltage; (void)back_voltage;

      msg_.current.front_left  = ((float)fl_current) * 0.1f;
      msg_.current.front_right = ((float)fr_current) * 0.1f;
      msg_.current.rear_left   = ((float)bl_current) * 0.1f;
      msg_.current.rear_right  = ((float)br_current) * 0.1f;

      pub_.current->publish(msg_.current);

      pkg_.drive_upload.setResponse();

      pkgInfoDisplay(drive_base, 50, "get drive base success.");

      break;
    }
    case ReceiveCmd::charge:
    {
      msg_.frame.cmd_b2_charge.clear();
      for(int32_t loop = 0; loop < rx_buffer.at(5); loop++)
      {msg_.frame.cmd_b2_charge.push_back(rx_buffer.at(loop));}
      pub_.frame->publish(msg_.frame);

      uint8_t offline  = (uint8_t)rx_buffer.at(6);
      uint8_t state    = (uint8_t)rx_buffer.at(7);
      uint8_t button   = (uint8_t)rx_buffer.at(8);
      uint8_t relays   = (uint8_t)rx_buffer.at(9);
      uint8_t infrared = (uint8_t)rx_buffer.at(10);
      uint8_t voltage  = (uint8_t)rx_buffer.at(11);

      msg_.auto_charge.online       = !offline;
      msg_.auto_charge.state        = state;
      msg_.auto_charge.relays       = relays;
      msg_.auto_charge.limit_switch = button;
      msg_.auto_charge.infrared     = infrared;
      msg_.auto_charge.voltage      = voltage;

      pub_.auto_charge->publish(msg_.auto_charge);

      pkg_.auto_charge_upload.setResponse();

      pkgInfoDisplay(charge, 10, "get charge success.");

      break;
    }
    case ReceiveCmd::remote:
    {
      msg_.frame.cmd_b3_remote.clear();
      for(int32_t loop = 0; loop < rx_buffer.at(5); loop++)
      {msg_.frame.cmd_b3_remote.push_back(rx_buffer.at(loop));}
      pub_.frame->publish(msg_.frame);

      int16_t right_x     = (int16_t)((rx_buffer.at(7) << 8) | (rx_buffer.at(6) << 0));
      int16_t right_y     = (int16_t)((rx_buffer.at(9) << 8) | (rx_buffer.at(8) << 0));
      int16_t left_y      = (int16_t)((rx_buffer.at(11) << 8) | (rx_buffer.at(10) << 0));
      int16_t left_x      = (int16_t)((rx_buffer.at(13) << 8) | (rx_buffer.at(12) << 0));
      int16_t left_round  = (int16_t)((rx_buffer.at(15) << 8) | (rx_buffer.at(14) << 0));
      int16_t right_round = (int16_t)((rx_buffer.at(17) << 8) | (rx_buffer.at(16) << 0));
      uint8_t key         = (uint8_t)rx_buffer.at(18);
      uint8_t state       = (uint8_t)rx_buffer.at(19);

      msg_.remote_control.rocker_right_x  = right_x;
      msg_.remote_control.rocker_right_y  = right_y;
      msg_.remote_control.rocker_left_y   = left_y;
      msg_.remote_control.rocker_left_x   = left_x;
      msg_.remote_control.round_left_vra  = left_round;
      msg_.remote_control.round_right_vrb = right_round;

      msg_.remote_control.key_swa = (key >> (0 * 2)) & B_0000_0011;
      msg_.remote_control.key_swb = (key >> (1 * 2)) & B_0000_0011;
      msg_.remote_control.key_swc = (key >> (2 * 2)) & B_0000_0011;
      msg_.remote_control.key_swd = (key >> (3 * 2)) & B_0000_0011;

      msg_.remote_control.online = !(state & 0x01);

      pub_.remote_ctrl->publish(msg_.remote_control);

      pkg_.remote_ctrl_upload.setResponse();

      pkgInfoDisplay(remote_ctrl, 50, "get remote ctrl success.");

      break;
    }
    case ReceiveCmd::software:
    {
      msg_.frame.cmd_87_software.clear();
      for(int32_t loop = 0; loop < rx_buffer.at(5); loop++)
      {msg_.frame.cmd_87_software.push_back(rx_buffer.at(loop));}
      pub_.frame->publish(msg_.frame);

      uint8_t major_version    = (uint8_t)rx_buffer.at(6);
      uint8_t minor_version    = (uint8_t)rx_buffer.at(7);
      uint8_t revision_version = (uint8_t)rx_buffer.at(8);
      uint8_t reserved_version = (uint8_t)rx_buffer.at(9);
      uint8_t year_version     = (uint8_t)rx_buffer.at(10);
      uint8_t month_version    = (uint8_t)rx_buffer.at(11);
      uint8_t day_version      = (uint8_t)rx_buffer.at(12);
      uint8_t other_version    = (uint8_t)rx_buffer.at(13);

      msg_.software_version.version.at(0) = msg_.software_version.major    = major_version;
      msg_.software_version.version.at(1) = msg_.software_version.minor    = minor_version;
      msg_.software_version.version.at(2) = msg_.software_version.revision = revision_version;
      msg_.software_version.version.at(3) = msg_.software_version.reserved = reserved_version;
      msg_.software_version.version.at(4) = msg_.software_version.year     = year_version;
      msg_.software_version.version.at(5) = msg_.software_version.month    = month_version;
      msg_.software_version.version.at(6) = msg_.software_version.day      = day_version;
      msg_.software_version.version.at(7) = msg_.software_version.other    = other_version;

      pub_.software_version->publish(msg_.software_version);

      pkg_.get_software_version.setResponse();

      pkgInfoDisplay(software, 1, "get software version success.");

      break;
    }
    case ReceiveCmd::hardware:
    {
      msg_.frame.cmd_88_hardware.clear();
      for(int32_t loop = 0; loop < rx_buffer.at(5); loop++)
      {msg_.frame.cmd_88_hardware.push_back(rx_buffer.at(loop));}
      pub_.frame->publish(msg_.frame);

      #if 0

      msg_.hardware_version.version.at(0) = (uint8_t)rx_buffer.at(6);
      msg_.hardware_version.version.at(1) = (uint8_t)rx_buffer.at(7);
      msg_.hardware_version.version.at(2) = (uint8_t)rx_buffer.at(8);
      msg_.hardware_version.version.at(3) = (uint8_t)rx_buffer.at(9);
      msg_.hardware_version.version.at(4) = (uint8_t)rx_buffer.at(10);
      msg_.hardware_version.version.at(5) = (uint8_t)rx_buffer.at(11);
      msg_.hardware_version.version.at(6) = (uint8_t)rx_buffer.at(12);
      msg_.hardware_version.version.at(7) = (uint8_t)rx_buffer.at(13);

      pub_.hardware_version->publish(msg_.hardware_version);

      #endif

      pkg_.get_hardware_version.setResponse();

      pkgInfoDisplay(hardware, 1, "get hardware version success.");

      break;
    }
    case ReceiveCmd::param:
    {
      msg_.frame.cmd_89_param.clear();
      for(int32_t loop = 0; loop < rx_buffer.at(5); loop++)
      {msg_.frame.cmd_89_param.push_back(rx_buffer.at(loop));}
      pub_.frame->publish(msg_.frame);

      uint16_t track_width    = (uint16_t)((rx_buffer.at(7) << 8) | (rx_buffer.at(6) << 0));
      uint16_t wheel_base     = (uint16_t)((rx_buffer.at(9) << 8) | (rx_buffer.at(8) << 0));
      uint16_t wheel_diameter = (uint16_t)((rx_buffer.at(11) << 8) | (rx_buffer.at(10) << 0));
      uint16_t gear_ratio     = (uint16_t)((rx_buffer.at(13) << 8) | (rx_buffer.at(12) << 0));
      uint16_t encoder_line   = (uint16_t)((rx_buffer.at(15) << 8) | (rx_buffer.at(14) << 0));

      msg_.chassis_parameter.track_width    = track_width;
      msg_.chassis_parameter.wheel_base     = wheel_base;
      msg_.chassis_parameter.wheel_diameter = wheel_diameter;
      msg_.chassis_parameter.gear_ratio     = gear_ratio;
      msg_.chassis_parameter.encoder_line   = encoder_line;

      pub_.parameter->publish(msg_.chassis_parameter);

      pkg_.get_parameter.setResponse();

      pkgInfoDisplay(param, 1, "get parameter success.");

      break;
    }
    case ReceiveCmd::date:
    {
      msg_.frame.cmd_8a_date.clear();
      for(int32_t loop = 0; loop < rx_buffer.at(5); loop++)
      {msg_.frame.cmd_8a_date.push_back(rx_buffer.at(loop));}
      pub_.frame->publish(msg_.frame);

      msg_.chassis_date.year  = rx_buffer.at(6);
      msg_.chassis_date.month = rx_buffer.at(7);
      msg_.chassis_date.day   = rx_buffer.at(8);

      pub_.date->publish(msg_.chassis_date);

      pkg_.get_date.setResponse();

      pkgInfoDisplay(date, 1, "get date success.");

      break;
    }
    default:
    {
      break;
    }
  }

}

void PtControl::pkgOdomCalculation(double linear, double radian)
{
  if(param_.odom == false) {return;}

  odom_.value.header.stamp = rclcpp::Clock().now();
  odom_.value.header.frame_id = "odom";
  odom_.value.child_frame_id = "base_link";

  double vx = linear;
  double vy = 0;
  double vyaw = radian;
  double dt = (rclcpp::Clock().now() - odom_.last_time).seconds();
  odom_.last_time = rclcpp::Clock().now();

  double dx = (vx * cos(odom_.yaw) - vy * sin(odom_.yaw)) * dt;
  double dy = (vx * sin(odom_.yaw) + vy * cos(odom_.yaw)) * dt;
  double dyaw = vyaw * dt;

  odom_.x += dx;
  odom_.y += dy;
  odom_.yaw += dyaw;

  tf2::Quaternion q;
  q.setRPY(0, 0, odom_.yaw);

  odom_.value.pose.pose.position.x = odom_.x;
  odom_.value.pose.pose.position.y = odom_.y;
  odom_.value.pose.pose.position.z = 0;
  odom_.value.pose.pose.orientation = tf2::toMsg(q);
  odom_.value.twist.twist.linear.x = vx;
  odom_.value.twist.twist.angular.z = vyaw;
  odom_.value.pose.covariance = cov_array;
  odom_.value.twist.covariance = cov_array;

  pub_.odom->publish(odom_.value);
}

void PtControl::pkgFormatFrame(TransmitCmd cmd, size_t data_len, uint8_t *data_buffe, std::vector<uint8_t> &tx_buffer)
{
  size_t loop = 0;
  uint16_t sum_value = 0;

  tx_buffer.clear();

  tx_buffer.push_back(0xED);
  tx_buffer.push_back(0xDE);
  tx_buffer.push_back(0x00);
  tx_buffer.push_back(0x00);
  tx_buffer.push_back((uint8_t)cmd);
  tx_buffer.push_back(10 + data_len);

  for(loop = 0; loop < data_len; loop++)
  {
    tx_buffer.push_back(data_buffe[loop]);
  }

  for(loop = 0; loop < tx_buffer.size(); loop++)
  {
    sum_value = sum_value + tx_buffer.at(loop);
  }

  tx_buffer.push_back((sum_value >> 0) & 0xFF);
  tx_buffer.push_back((sum_value >> 8) & 0xFF);

  tx_buffer.push_back(0xBD);
  tx_buffer.push_back(0xBC);

  #if 0
  printf("tx frame: ");
  for(loop = 0; loop < tx_buffer.size(); loop++)
  {printf("%02X ", tx_buffer.at(loop));}
  printf("\n");
  #endif
}

void PtControl::pkgSetStateUpload(bool enable)
{
  std::vector<uint8_t> tx_buffer;
  uint8_t data_buffer[2] = {0};

  uint16_t *enable_ptr = nullptr;

  enable_ptr = (uint16_t *)&data_buffer[0];

  *enable_ptr = enable;

  pkgFormatFrame(TransmitCmd::state_upload, 2, data_buffer, tx_buffer);
  serialWrite(tx_buffer);
}

void PtControl::pkgSetDriveUpload(bool enable)
{
  std::vector<uint8_t> tx_buffer;
  uint8_t data_buffer[2] = {0};

  uint16_t *enable_ptr = nullptr;

  enable_ptr = (uint16_t *)&data_buffer[0];

  *enable_ptr = enable;

  pkgFormatFrame(TransmitCmd::drive_upload, 2, data_buffer, tx_buffer);
  serialWrite(tx_buffer);
}

void PtControl::pkgSetAutoChargeUpload(bool enable)
{
  std::vector<uint8_t> tx_buffer;
  uint8_t data_buffer[2] = {0};

  uint16_t *enable_ptr = nullptr;

  enable_ptr = (uint16_t *)&data_buffer[0];

  *enable_ptr = enable;

  pkgFormatFrame(TransmitCmd::charge_upload, 2, data_buffer, tx_buffer);
  serialWrite(tx_buffer);
}

void PtControl::pkgSetRemoteCtrlUpload(bool enable)
{
  std::vector<uint8_t> tx_buffer;
  uint8_t data_buffer[2] = {0};

  uint16_t *enable_ptr = nullptr;

  enable_ptr = (uint16_t *)&data_buffer[0];

  *enable_ptr = enable;

  pkgFormatFrame(TransmitCmd::remote_upload, 2, data_buffer, tx_buffer);
  serialWrite(tx_buffer);
}

void PtControl::pkgSetVelocity(double linear, double radian)
{
  std::vector<uint8_t> tx_buffer;
  uint8_t data_buffer[8] = {0};

  uint16_t *mode_ptr = nullptr;
  int16_t *linear_ptr = nullptr;
  float *radian_ptr = nullptr;

  mode_ptr = (uint16_t *)&data_buffer[0];
  linear_ptr = (int16_t *)&data_buffer[2];
  radian_ptr = (float *)&data_buffer[4];

  *mode_ptr = 0x0000;
  *linear_ptr = (int16_t)(linear * 1000);
  *radian_ptr = radian;

  pkgFormatFrame(TransmitCmd::set_velocity, 8, data_buffer, tx_buffer);
  serialWrite(tx_buffer);
}

void PtControl::pkgSetSpeed(int16_t left_speed, int16_t right_speed)
{
  std::vector<uint8_t> tx_buffer;
  uint8_t data_buffer[8] = {0};

  uint16_t *mode_ptr = nullptr;
  int16_t *left_speed_ptr = nullptr;
  int16_t *right_speed_ptr = nullptr;

  mode_ptr = (uint16_t *)&data_buffer[0];
  left_speed_ptr = (int16_t *)&data_buffer[2];
  right_speed_ptr = (int16_t *)&data_buffer[4];

  *mode_ptr = 0x0001;
  *left_speed_ptr = left_speed;
  *right_speed_ptr = right_speed;

  pkgFormatFrame(TransmitCmd::set_velocity, 8, data_buffer, tx_buffer);
  serialWrite(tx_buffer);
}

void PtControl::pkgSetStop(bool enable)
{
  std::vector<uint8_t> tx_buffer;
  uint8_t data_buffer[2] = {0};

  uint16_t *enable_ptr = nullptr;

  enable_ptr = (uint16_t *)&data_buffer[0];

  *enable_ptr = enable;

  pkgFormatFrame(TransmitCmd::set_stop, 2, data_buffer, tx_buffer);
  serialWrite(tx_buffer);
}

void PtControl::pkgFaultClean(void)
{
  std::vector<uint8_t> tx_buffer;
  uint8_t data_buffer[2] = {0};

  uint16_t *type_ptr = nullptr;

  type_ptr = (uint16_t *)&data_buffer[0];

  *type_ptr = B_0000_0001;

  pkgFormatFrame(TransmitCmd::fault_clean, 2, data_buffer, tx_buffer);
  serialWrite(tx_buffer);
}

void PtControl::pkgCollisionClean(void)
{
  std::vector<uint8_t> tx_buffer;
  uint8_t data_buffer[2] = {0};

  uint16_t *type_ptr = nullptr;

  type_ptr = (uint16_t *)&data_buffer[0];

  *type_ptr = B_0000_0110;

  pkgFormatFrame(TransmitCmd::fault_clean, 2, data_buffer, tx_buffer);
  serialWrite(tx_buffer);
}

void PtControl::pkgSetAutoCharge(uint8_t charge_type)
{
  std::vector<uint8_t> tx_buffer;
  uint8_t data_buffer[2] = {0};

  uint16_t *type_ptr = nullptr;

  if((charge_type != 0x00) && (charge_type != 0x01) && (charge_type != 0x02)) {return;}

  type_ptr = (uint16_t *)&data_buffer[0];

  *type_ptr = charge_type;

  pkgFormatFrame(TransmitCmd::set_charge, 2, data_buffer, tx_buffer);
  serialWrite(tx_buffer);
}

void PtControl::pkgGetDrive(void)
{
  std::vector<uint8_t> tx_buffer;
  uint8_t data_buffer[2] = {0};

  uint16_t *enable_ptr = nullptr;

  enable_ptr = (uint16_t *)&data_buffer[0];

  *enable_ptr = 0x0001;

  pkgFormatFrame(TransmitCmd::get_drive, 2, data_buffer, tx_buffer);
  serialWrite(tx_buffer);
}

void PtControl::pkgGetParameter(void)
{
  std::vector<uint8_t> tx_buffer;
  uint8_t data_buffer[2] = {0};

  pkgFormatFrame(TransmitCmd::get_param, 2, data_buffer, tx_buffer);
  serialWrite(tx_buffer);
}

void PtControl::pkgGetSoftwareVersion(void)
{
  std::vector<uint8_t> tx_buffer;
  uint8_t data_buffer[2] = {0};

  pkgFormatFrame(TransmitCmd::get_software, 2, data_buffer, tx_buffer);
  serialWrite(tx_buffer);
}

void PtControl::pkgGetHardwareVersion(void)
{
  std::vector<uint8_t> tx_buffer;
  uint8_t data_buffer[2] = {0};

  pkgFormatFrame(TransmitCmd::get_hardware, 2, data_buffer, tx_buffer);
  serialWrite(tx_buffer);
}

void PtControl::pkgGetDate(void)
{
  std::vector<uint8_t> tx_buffer;
  uint8_t data_buffer[2] = {0};

  pkgFormatFrame(TransmitCmd::get_date, 2, data_buffer, tx_buffer);
  serialWrite(tx_buffer);
}

void PtControl::pkgLoopInit(void)
{
  pkg_.step = 0;

  /* get once */

  pkg_.get_software_version.setOnce(true);
  pkg_.get_software_version.setTimeout(3000);
  pkg_.get_software_version.flagClean();

  pkg_.get_hardware_version.setOnce(true);
  pkg_.get_hardware_version.setTimeout(3000);
  pkg_.get_hardware_version.flagClean();

  pkg_.get_parameter.setOnce(true);
  pkg_.get_parameter.setTimeout(3000);
  pkg_.get_parameter.flagClean();

  pkg_.get_date.setOnce(true);
  pkg_.get_date.setTimeout(3000);
  pkg_.get_date.flagClean();

  /* upload */

  pkg_.state_upload.setOnce(true);
  pkg_.state_upload.setTimeout(1000);
  pkg_.state_upload.flagClean();

  pkg_.drive_upload.setOnce(true);
  pkg_.drive_upload.setTimeout(1000);
  pkg_.drive_upload.flagClean();

  pkg_.auto_charge_upload.setOnce(true);
  pkg_.auto_charge_upload.setTimeout(1000);
  pkg_.auto_charge_upload.flagClean();

  pkg_.remote_ctrl_upload.setOnce(true);
  pkg_.remote_ctrl_upload.setTimeout(1000);
  pkg_.remote_ctrl_upload.flagClean();

  /* loop get */

  pkg_.get_drive.setOnce(false);
  pkg_.get_drive.setTimeout(100);
  pkg_.get_drive.flagClean();

  /* not use */

  //

}

void PtControl::pkgLoopReset(void)
{
  pkg_.step = 0;

  pkg_.get_software_version.flagClean();
  pkg_.get_hardware_version.flagClean();
  pkg_.get_parameter.flagClean();
  pkg_.get_date.flagClean();

  pkg_.state_upload.flagClean();
  pkg_.drive_upload.flagClean();
  pkg_.auto_charge_upload.flagClean();
  pkg_.remote_ctrl_upload.flagClean();

  pkg_.get_drive.flagClean();

  //
}

void PtControl::pkgGetLoop(void)
{
  if(step_.finish() != true) {return;}

  PkgGetCode code = PkgGetCode::wait;

  for(size_t step_loop = 0; step_loop < pkg_.max_num; step_loop++)
  {
    /* get once */

    if(pkg_.step == 0)
    {
      code = pkgGetCheck(pkg_.get_software_version, pkg_.step);
      if(code == PkgGetCode::send)    {pkgGetSoftwareVersion();}
      if(code == PkgGetCode::send)    {logs_info("try get software version."); break;}
      if(code == PkgGetCode::timeout) {logs_error("get software version timeout."); break;}
    }
    else if(pkg_.step == 1)
    {
      code = pkgGetCheck(pkg_.get_hardware_version, pkg_.step);
      if(code == PkgGetCode::send)    {pkgGetHardwareVersion();}
      if(code == PkgGetCode::send)    {logs_info("try get hardware version."); break;}
      if(code == PkgGetCode::timeout) {logs_error("get hardware version timeout."); break;}
    }
    else if(pkg_.step == 2)
    {
      code = pkgGetCheck(pkg_.get_parameter, pkg_.step);
      if(code == PkgGetCode::send)    {pkgGetParameter();}
      if(code == PkgGetCode::send)    {logs_info("try get parameter."); break;}
      if(code == PkgGetCode::timeout) {logs_error("get parameter timeout."); break;}
    }
    else if(pkg_.step == 3)
    {
      code = pkgGetCheck(pkg_.get_date, pkg_.step);
      if(code == PkgGetCode::send)    {pkgGetDate();}
      if(code == PkgGetCode::send)    {logs_info("try get date."); break;}
      if(code == PkgGetCode::timeout) {logs_error("get date timeout."); break;}
    }

    /* upload */

    else if(pkg_.step == 4)
    {
      code = pkgGetCheck(pkg_.state_upload, pkg_.step);
      if(code == PkgGetCode::send)    {pkgSetStateUpload(true);}
      if(code == PkgGetCode::send)    {logs_info("try open state upload."); break;}
      if(code == PkgGetCode::get)     {logs_info("open state upload success."); break;}
      if(code == PkgGetCode::timeout) {logs_error("open state upload timeout."); break;}
    }
    else if(pkg_.step == 5)
    {
      code = pkgGetCheck(pkg_.drive_upload, pkg_.step);
      if(code == PkgGetCode::send)    {pkgSetDriveUpload(true);}
      if(code == PkgGetCode::send)    {logs_info("try open drive upload."); break;}
      if(code == PkgGetCode::get)     {logs_info("open drive upload success."); break;}
      if(code == PkgGetCode::timeout) {logs_error("open drive upload timeout."); break;}
    }
    else if(pkg_.step == 6)
    {
      code = pkgGetCheck(pkg_.auto_charge_upload, pkg_.step);
      if(code == PkgGetCode::send)    {pkgSetAutoChargeUpload(true);}
      if(code == PkgGetCode::send)    {logs_info("try open auto charge upload."); break;}
      if(code == PkgGetCode::get)     {logs_info("open auto charge upload success."); break;}
      if(code == PkgGetCode::timeout) {logs_error("open auto charge upload timeout."); break;}
    }
    else if(pkg_.step == 7)
    {
      code = pkgGetCheck(pkg_.remote_ctrl_upload, pkg_.step);
      if(code == PkgGetCode::send)    {pkgSetRemoteCtrlUpload(true);}
      if(code == PkgGetCode::send)    {logs_info("try open remote ctrl upload."); break;}
      if(code == PkgGetCode::get)     {logs_info("open remote ctrl upload success."); break;}
      if(code == PkgGetCode::timeout) {logs_error("open remote ctrl upload timeout."); break;}
    }

    /* loop get */

    else if(pkg_.step == 8)
    {
      code = pkgGetCheck(pkg_.get_drive, pkg_.step);
      if(code == PkgGetCode::send)    {pkgGetDrive();}
      if(code == PkgGetCode::send)    {/* logs_info("try get drive error info."); */ break;}
      // if(code == PkgGetCode::get)     {logs_info("get drive error info success."); break;}
      if(code == PkgGetCode::timeout) {logs_error("get drive error info timeout."); break;}
    }

    /* not use */

    //

    if(code == PkgGetCode::get) {break;}
    if(code == PkgGetCode::wait) {break;}
    if(code == PkgGetCode::skip) {continue;}
  }

  if(pkg_.step == pkg_.max_num)
  {
    pkg_.step = 0;
  }
}

PkgGetCode PtControl::pkgGetCheck(PkgGet &pkg, uint32_t &step)
{
  if((pkg.do_once == true) && (pkg.flag.once == true))
  {
    step++;
    return PkgGetCode::skip;
  }

  if(pkg.flag.request == false)
  {
    pkg.flag.request = true;
    pkg.flag.response = false;
    pkg.flag.timeout_cnt = 0;
    return PkgGetCode::send;
  }

  if(pkg.flag.request == true)
  {
    pkg.flag.timeout_cnt++;

    if(pkg.flag.response == true)
    {
      step++;
      pkg.flag.once = true;
      pkg.flag.request = false;
      pkg.flag.response = false;
      pkg.flag.timeout_cnt = 0;
      return PkgGetCode::get;
    }

    if(pkg.flag.timeout_cnt > ((pkg.timeout_ms < pkg_.cycle) ? 1 : (pkg.timeout_ms / pkg_.cycle)))
    {
      step++;
      pkg.flag.request = false;
      pkg.flag.response = false;
      pkg.flag.timeout_cnt = 0;
      return PkgGetCode::timeout;
    }

    if(pkg.flag.response == false)
    {
      return PkgGetCode::wait;
    }
  }

  return PkgGetCode::wait;
}
