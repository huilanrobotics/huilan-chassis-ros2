#include "dt_can_ros2/dt_can_control.hpp"

#include <boost/array.hpp>

using namespace dt_can_control;

using namespace std::chrono_literals;

std::array<double, 36> cov_array = \
{1e-3, 0,    0,   0,   0,   0,
 0,    1e-3, 0,   0,   0,   0,
 0,    0,    1e6, 0,   0,   0,
 0,    0,    0,   1e6, 0,   0,
 0,    0,    0,   0,   1e6, 0,
 0,    0,    0,   0,   0,   1e3};

DtCanControl::DtCanControl(void) : Node("dt_can_ros2_node")
{
  declare_parameter("dt_odom_enable", true);
  declare_parameter("dt_drive_type", "SDFZ");
  declare_parameter("dt_log_display", true);
  declare_parameter("dt_original_display", false);
  declare_parameter("dt_skip_find", true);

  param_.odom       = get_parameter("dt_odom_enable").as_bool();
  param_.drive_type = get_parameter("dt_drive_type").as_string();
  param_.log        = get_parameter("dt_log_display").as_bool();
  param_.original   = get_parameter("dt_original_display").as_bool();
  param_.skip_find  = get_parameter("dt_skip_find").as_bool();

  msg_.battery_info.charge = NAN;
  msg_.battery_info.capacity = NAN;
  msg_.battery_info.design_capacity = NAN;
  msg_.battery_info.power_supply_health = sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_UNKNOWN;
  msg_.battery_info.power_supply_technology = sensor_msgs::msg::BatteryState::POWER_SUPPLY_TECHNOLOGY_UNKNOWN;

  auto qos = rclcpp::QoS(100).transient_local();

  pub_.frame = create_publisher<Frame>("/dt/frame_info", 100);

  if(param_.drive_type == "HLS")
  {
    pub_.drive_hollysys_left_error  = create_publisher<DriveHollysysError>("/dt/drive_left_error_info", 100);
    pub_.drive_hollysys_right_error = create_publisher<DriveHollysysError>("/dt/drive_right_error_info", 100);
  }
  else if(param_.drive_type == "SDFZ")
  {
    pub_.drive_sdfz_left_error  = create_publisher<DriveSdfzError>("/dt/drive_left_error_info", 100);
    pub_.drive_sdfz_right_error = create_publisher<DriveSdfzError>("/dt/drive_right_error_info", 100);
  }
  else
  {
    pub_.drive_sdfz_left_error  = create_publisher<DriveSdfzError>("/dt/drive_left_error_info", 100);
    pub_.drive_sdfz_right_error = create_publisher<DriveSdfzError>("/dt/drive_right_error_info", 100);
  }

  pub_.auto_charge      = create_publisher<AutoCharge>                    ("/dt/auto_charge_info", 100);
  pub_.battery          = create_publisher<BatteryState>                  ("/dt/battery_info", 100);
  pub_.bms              = create_publisher<Bms>                           ("/dt/bms_info", 100);
  pub_.date             = create_publisher<ChassisDate>                   ("/dt/date_info", qos);
  pub_.parameter        = create_publisher<ChassisParameter>              ("/dt/parameter_info", qos);
  pub_.state            = create_publisher<ChassisState>                  ("/dt/state_info", 100);
  pub_.velocity         = create_publisher<ChassisVelocity>               ("/dt/velocity_info", 100);
  pub_.hardware_version = create_publisher<HardwareVersion>               ("/dt/hardware_version_info", qos);
  pub_.led_strip_mode   = create_publisher<std_msgs::msg::UInt8>          ("/dt/led_strip_mode_info", 100);
  pub_.led_strip        = create_publisher<LedStrip>                      ("/dt/led_strip_info", 100);
  pub_.remote_ctrl      = create_publisher<RemoteControl>                 ("/dt/remote_control_info", 100);
  pub_.software_version = create_publisher<SoftwareVersion>               ("/dt/software_version_info", qos);
  pub_.current          = create_publisher<TwoWheelDiffCurrent>           ("/dt/current_info", 100);
  pub_.speed            = create_publisher<TwoWheelDiffSpeed>             ("/dt/speed_info", 100);
  pub_.odom             = create_publisher<nav_msgs::msg::Odometry>       ("/dt/odom_info", 100);
  pub_.battery_state    = create_publisher<sensor_msgs::msg::BatteryState>("/dt/battery_state", 100);

  pub_.std_stop_button     = create_publisher<std_msgs::msg::Bool>("/dt/std_stop_button_info", 100);
  pub_.std_software_stop   = create_publisher<std_msgs::msg::Bool>("/dt/std_software_stop_info", 100);
  pub_.std_front_collision = create_publisher<std_msgs::msg::Bool>("/dt/std_front_collision_info", 100);
  pub_.std_rear_collision  = create_publisher<std_msgs::msg::Bool>("/dt/std_rear_collision_info", 100);


  sub_.velocity = create_subscription<geometry_msgs::msg::Twist>("/dt/velocity_ctrl", 100,
  [this](const geometry_msgs::msg::Twist::ConstSharedPtr twist)
  {
    pkgSetVelocity(twist->linear.x, twist->angular.z);
  });
  sub_.speed = create_subscription<TwoWheelDiffSpeed>("/dt/speed_ctrl", 100,
  [this](const TwoWheelDiffSpeed::ConstSharedPtr speed)
  {
    pkgSetSpeed(speed->left, speed->right);
  });
  sub_.stop_ctrl = create_subscription<std_msgs::msg::Bool>("/dt/stop_ctrl", 100,
  [this](const std_msgs::msg::Bool::ConstSharedPtr enable)
  {
    pkgSetStop(enable->data);
  });
  sub_.collision_clean = create_subscription<std_msgs::msg::Empty>("/dt/collision_clean", 100,
  [this](const std_msgs::msg::Empty::ConstSharedPtr)
  {
    pkgCollisionClean();
  });
  sub_.fault_clean = create_subscription<std_msgs::msg::Empty>("/dt/fault_clean", 100,
  [this](const std_msgs::msg::Empty::ConstSharedPtr)
  {
    pkgFaultClean();
  });
  sub_.auto_charge_ctrl = create_subscription<std_msgs::msg::UInt8>("/dt/auto_charge_ctrl", 100,
  [this](const std_msgs::msg::UInt8::ConstSharedPtr auto_charge_type)
  {
    pkgSetAutoCharge(auto_charge_type->data);
  });
  sub_.led_strip_mode = create_subscription<std_msgs::msg::UInt8>("/dt/led_strip_mode_ctrl", 100,
  [this](const std_msgs::msg::UInt8::ConstSharedPtr mode)
  {
    pkgSetLedStripMode(mode->data);
  });
  sub_.led_strip = create_subscription<LedStrip>("/dt/led_strip_ctrl", 100,
  [this](const LedStrip::ConstSharedPtr led_strip)
  {
    pkgSetLedStrip(*led_strip);
  });
  sub_.odom_clean = create_subscription<std_msgs::msg::Empty>("/dt/odom_clean", 100,
  [this](const std_msgs::msg::Empty::ConstSharedPtr)
  {
    odom_.clean(msg_.odometry);
  });

  sub_.std_stop_ctrl = create_subscription<std_msgs::msg::Bool>("/dt/std_stop_ctrl", 100,
  [this](const std_msgs::msg::Bool::ConstSharedPtr enable)
  {
    pkgSetStop(enable->data);
  });
  sub_.std_all_collision_clean = create_subscription<std_msgs::msg::Empty>("/dt/std_all_collision_clean", 100,
  [this](const std_msgs::msg::Empty::ConstSharedPtr)
  {
    pkgCollisionClean();
  });
  sub_.std_front_collision_clean = create_subscription<std_msgs::msg::Empty>("/dt/std_front_collision_clean", 100,
  [this](const std_msgs::msg::Empty::ConstSharedPtr)
  {
    pkgCollisionClean();
  });
  sub_.std_rear_collision_clean = create_subscription<std_msgs::msg::Empty>("/dt/std_rear_collision_clean", 100,
  [this](const std_msgs::msg::Empty::ConstSharedPtr)
  {
    /* do nothing */
  });
  sub_.std_all_lamp_ctrl = create_subscription<std_msgs::msg::Bool>("/dt/std_all_lamp_ctrl", 100,
  [this](const std_msgs::msg::Bool::ConstSharedPtr enable)
  {
    (void)enable;
  });
  sub_.std_front_lamp_ctrl = create_subscription<std_msgs::msg::Bool>("/dt/std_front_lamp_ctrl", 100,
  [this](const std_msgs::msg::Bool::ConstSharedPtr enable)
  {
    (void)enable;
  });
  sub_.std_rear_lamp_ctrl = create_subscription<std_msgs::msg::Bool>("/dt/std_rear_lamp_ctrl", 100,
  [this](const std_msgs::msg::Bool::ConstSharedPtr enable)
  {
    (void)enable;
  });


  pkgLoopInit();


  tim_.can_init = create_wall_timer(1s, [this](void)
  {
    canStep();
  });
  tim_.pkg_loop = create_wall_timer(std::chrono::milliseconds(pkg_.cycle), [this](void)
  {
    pkgGetLoop();
  });
  tim_.pkg_receive = create_wall_timer(1ms, [this](void)
  {
    canReceive();
  });

}

DtCanControl::~DtCanControl(void)
{
  canCloseDevice();
}

void DtCanControl::canStep(void)
{
  if(step_.finish() == true) {return;}

  step_.find = canFindDevice();
  if(step_.find == false) {step_.clean(); return;}

  step_.open = canOpenDevice();
  if(step_.open == false) {step_.clean(); return;}

  step_.init = canInitDevice();
  if(step_.init == false) {step_.clean(); return;}

  step_.start = canStartDevice();
  if(step_.start == false) {step_.clean(); return;}
}

bool DtCanControl::canFindDevice(void)
{
  VCI_BOARD_INFO pInfo[50];
  uint32_t device_num = VCI_FindUsbDevice2(pInfo);    /* struct[] */
  logs_info("found %d CAN device.", device_num);

  if(device_num == 0)
  {
    if(param_.skip_find == true)
    {
      logs_info("CAN device not find.");
      logs_info("CAN device 0 will try open.");
      return true;
    }

    if(param_.skip_find == false)
    {
      logs_error("CAN device not find.");
      return false;
    }
  }

  if(device_num != 0)
  {
    logs_info("CAN device hardware type: %s", pInfo[0].str_hw_Type);
    logs_info("CAN device serial number: %s", pInfo[0].str_Serial_Num);
    logs_info("CAN device %s will be used.", pInfo[0].str_Serial_Num);
    return true;
  }

  return false;
}

bool DtCanControl::canOpenDevice(void)
{
  size_t open_flag = VCI_OpenDevice(CAN_DEVICE_TYPE, CAN_DEVICE_INDEX, 0);    /* DevType, DevIndex, Reserved */

  if(open_flag == UINT32_MAX)
  {
    logs_error("CAN device open fail. device lost.");
    canCloseDevice();
    step_.clean();
    return false;
  }

  logs_info("CAN device open success.");
  return true;
}

bool DtCanControl::canCloseDevice(void)
{
  #if 0

  size_t close_flag = VCI_CloseDevice(CAN_DEVICE_TYPE, CAN_DEVICE_INDEX);    /* DevType, DevIndex */

  if(close_flag == UINT32_MAX)
  {
    logs_error("CAN device close fail. device lost.");
    return false;
  }

  logs_info("CAN device close success.");
  return true;

  #else

  return true;

  #endif
}

bool DtCanControl::canInitDevice(void)
{
  VCI_INIT_CONFIG config;

  config.AccCode = 0x00000000;
	config.AccMask = 0xFFFFFFFF;
	config.Filter  = 1;
	config.Timing0 = 0x00;
	config.Timing1 = 0x1C;
	config.Mode    = 0;

  size_t init_flag = VCI_InitCAN(CAN_DEVICE_TYPE, CAN_DEVICE_INDEX, CAN_DEVICE_CHANNEL, &config);    /* DevType, DevIndex, CANIndex, struct */

  if(init_flag == UINT32_MAX)
  {
    logs_error("CAN device init fail. device lost.");
    canCloseDevice();
    step_.clean();
    return false;
  }

  logs_info("CAN device init success.");
  return true;
}

bool DtCanControl::canStartDevice(void)
{
  size_t start_flag = VCI_StartCAN(CAN_DEVICE_TYPE, CAN_DEVICE_INDEX, CAN_DEVICE_CHANNEL);    /* DevType, DevIndex, CANIndex */

  if(start_flag == UINT32_MAX)
  {
    logs_error("CAN device start fail. device lost.");
    canCloseDevice();
    step_.clean();
    return false;
  }

  logs_info("CAN device start success.");
  return true;
}

bool DtCanControl::canResetDevice(void)
{
  size_t reset_flag = VCI_ResetCAN(CAN_DEVICE_TYPE, CAN_DEVICE_INDEX, CAN_DEVICE_CHANNEL);    /* DevType, DevIndex, CANIndex */

  if(reset_flag == UINT32_MAX)
  {
    logs_error("CAN device reset fail. device lost.");
    return false;
  }

  logs_info("CAN device reset success.");
  return true;
}

void DtCanControl::canTransmit(VCI_CAN_OBJ *tx_buff, uint32_t tx_len)
{
  size_t tx_flag = VCI_Transmit(CAN_DEVICE_TYPE, CAN_DEVICE_INDEX, CAN_DEVICE_CHANNEL, tx_buff, tx_len);    /* DevType, DevIndex, CANIndex, pSend, Length */

  static size_t error_cnt = 0;

  if(tx_flag == UINT32_MAX)
  {
    logs_error("CAN device transmi fail. device lost.");

    error_cnt++;

    if(error_cnt > 3)
    {
      error_cnt = 0;
      canCloseDevice();
      step_.clean();
    }
    return;
  }

  error_cnt = 0;

  //logs_info("CAN transmi %d frame.", tx_flag);

  if((param_.log == true) && (param_.original == true))
  {
    VCI_CAN_OBJ *tx_addr = tx_buff;

    for(size_t loop = 0; loop < tx_flag; loop++)
    {
      logs_info("transmi frame id: %03X    frame data: %02X %02X %02X %02X %02X %02X %02X %02X", tx_addr->ID, \
                                          tx_addr->Data[0], tx_addr->Data[1], tx_addr->Data[2], tx_addr->Data[3], \
                                          tx_addr->Data[4], tx_addr->Data[5], tx_addr->Data[6], tx_addr->Data[7]);

      tx_addr++;
    }
  }
}

void DtCanControl::canReceive(void)
{
  if(step_.finish() != true) {return;}

  static VCI_CAN_OBJ rx_buff[3000];

  size_t rx_cnt = VCI_Receive(CAN_DEVICE_TYPE, CAN_DEVICE_INDEX, CAN_DEVICE_CHANNEL, rx_buff, 3000, 100);    /* DevType, DevIndex, CANIndex, pReceive, Len, WaitTime */

  static size_t error_cnt = 0;

  if(rx_cnt == UINT32_MAX)
  {
    logs_error("CAN device receive fail. device lost.");

    error_cnt++;

    if(error_cnt > 3)
    {
      error_cnt = 0;
      canCloseDevice();
      step_.clean();
    }
    return;
  }

  error_cnt = 0;

  //logs_info("CAN receive %d frame.", rx_cnt);

  if(rx_cnt > 3000) {rx_cnt = 3000;}

  for(size_t loop = 0; loop < rx_cnt; loop++)
  {
    if(rx_buff[loop].ExternFlag != 0x00) {continue;}
    if(rx_buff[loop].RemoteFlag != 0x00) {continue;}

    if((param_.log == true) && (param_.original == true))
    {
      logs_info("receive frame id: %03X    frame data: %02X %02X %02X %02X %02X %02X %02X %02X", \
                                            rx_buff[loop].ID, \
                                            rx_buff[loop].Data[0], rx_buff[loop].Data[1], \
                                            rx_buff[loop].Data[2], rx_buff[loop].Data[3], \
                                            rx_buff[loop].Data[4], rx_buff[loop].Data[5], \
                                            rx_buff[loop].Data[6], rx_buff[loop].Data[7]);
    }

    canProcess(rx_buff[loop].ID, rx_buff[loop].Data, rx_buff[loop].DataLen);
  }
}

void DtCanControl::canProcess(uint32_t id, uint8_t (&data)[8], uint8_t data_len)
{
  (void)data_len;

  switch(id)
  {
    case 0x10:
    {
      msg_.frame.id_10_state.clear();
      for(size_t loop = 0; loop < 8; loop++)
      {msg_.frame.id_10_state.push_back(data[loop]);}
      pub_.frame->publish(msg_.frame);

      msg_.chassis_state.control_mode = data[0];

      msg_.battery_state.percent = data[1];
      msg_.battery_state.voltage = ((uint16_t)((data[3] << 8) | (data[2] << 0))) * 0.1f;

      msg_.chassis_state.stop_button           = (((data[5] << 8) | (data[4] << 0)) >> 0) & 0x01;
      msg_.chassis_state.remote_control_stop   = (((data[5] << 8) | (data[4] << 0)) >> 1) & 0x01;
      msg_.chassis_state.software_stop         = (((data[5] << 8) | (data[4] << 0)) >> 2) & 0x01;
      msg_.chassis_state.remote_control_online = !((((data[5] << 8) | (data[4] << 0)) >> 3) & 0x01);
      msg_.chassis_state.front_collision       = (((data[5] << 8) | (data[4] << 0)) >> 4) & 0x01;
      msg_.chassis_state.rear_collision        = (((data[5] << 8) | (data[4] << 0)) >> 5) & 0x01;
      msg_.chassis_state.auto_charge_enable    = (((data[5] << 8) | (data[4] << 0)) >> 6) & 0x01;

      msg_.chassis_state.motor_drive_online = !((((data[7] << 8) | (data[6] << 0)) >> 0) & 0x01);
      msg_.chassis_state.motor_drive_error  =  (((data[7] << 8) | (data[6] << 0)) >> 1) & 0x01;

      msg_.std_stop_button.data     = msg_.chassis_state.stop_button;
      msg_.std_software_stop.data   = msg_.chassis_state.software_stop;
      msg_.std_front_collision.data = msg_.chassis_state.front_collision;
      msg_.std_rear_collision.data  = msg_.chassis_state.rear_collision;

      pub_.state->publish(msg_.chassis_state);
      pub_.battery->publish(msg_.battery_state);

      pub_.std_stop_button->publish(msg_.std_stop_button);
      pub_.std_software_stop->publish(msg_.std_software_stop);
      pub_.std_front_collision->publish(msg_.std_front_collision);
      pub_.std_rear_collision->publish(msg_.std_rear_collision);

      pkgInfoDisplay(state, 50, "get state package.");

      break;
    }
    case 0x11:
    {
      msg_.frame.id_11_velocity.clear();
      for(size_t loop = 0; loop < 8; loop++)
      {msg_.frame.id_11_velocity.push_back(data[loop]);}
      pub_.frame->publish(msg_.frame);

      msg_.chassis_velocity.linear  = ((int16_t)((data[1] << 8) | (data[0] << 0))) * 0.001f;
      msg_.chassis_velocity.angular = ((int16_t)((data[3] << 8) | (data[2] << 0))) * 0.001f;

      pub_.velocity->publish(msg_.chassis_velocity);

      odomCalculation(msg_.chassis_velocity.linear, msg_.chassis_velocity.angular);

      pkgInfoDisplay(velocity, 50, "get velocity package.");

      break;
    }
    case 0x12:
    {
      msg_.frame.id_12_speed.clear();
      for(size_t loop = 0; loop < 8; loop++)
      {msg_.frame.id_12_speed.push_back(data[loop]);}
      pub_.frame->publish(msg_.frame);

      msg_.two_wheel_diff_speed.left  = (int16_t)((data[1] << 8) | (data[0] << 0));
      msg_.two_wheel_diff_speed.right = (int16_t)((data[3] << 8) | (data[2] << 0));

      pub_.speed->publish(msg_.two_wheel_diff_speed);

      pkgInfoDisplay(speed, 50, "get speed package.");

      break;
    }
    case 0x13:
    {
      msg_.frame.id_13_current.clear();
      for(size_t loop = 0; loop < 8; loop++)
      {msg_.frame.id_13_current.push_back(data[loop]);}
      pub_.frame->publish(msg_.frame);

      msg_.two_wheel_diff_current.left  = ((int16_t)((data[1] << 8) | (data[0] << 0))) * 0.1f;
      msg_.two_wheel_diff_current.right = ((int16_t)((data[3] << 8) | (data[2] << 0))) * 0.1f;

      pub_.current->publish(msg_.two_wheel_diff_current);

      pkgInfoDisplay(current, 50, "get current package.");

      break;
    }
    case 0x14:
    {
      msg_.frame.id_14_rc_rocker.clear();
      for(size_t loop = 0; loop < 8; loop++)
      {msg_.frame.id_14_rc_rocker.push_back(data[loop]);}
      pub_.frame->publish(msg_.frame);

      msg_.remote_control.rocker_right_x = (int16_t)((data[1] << 8) | (data[0] << 0));
      msg_.remote_control.rocker_right_y = (int16_t)((data[3] << 8) | (data[2] << 0));
      msg_.remote_control.rocker_left_y  = (int16_t)((data[5] << 8) | (data[4] << 0));
      msg_.remote_control.rocker_left_x  = (int16_t)((data[7] << 8) | (data[6] << 0));

      pub_.remote_ctrl->publish(msg_.remote_control);

      pkgInfoDisplay(remote_ctrl_rocker, 50, "get remote ctrl rocker package.");

      break;
    }
    case 0x15:
    {
      msg_.frame.id_15_rc_key.clear();
      for(size_t loop = 0; loop < 8; loop++)
      {msg_.frame.id_15_rc_key.push_back(data[loop]);}
      pub_.frame->publish(msg_.frame);

      msg_.remote_control.round_left_vra  = (int16_t)((data[1] << 8) | (data[0] << 0));
      msg_.remote_control.round_right_vrb = (int16_t)((data[3] << 8) | (data[2] << 0));

      msg_.remote_control.key_swa = (data[4] >> (0 * 2)) & B_0000_0011;
      msg_.remote_control.key_swb = (data[4] >> (1 * 2)) & B_0000_0011;
      msg_.remote_control.key_swc = (data[4] >> (2 * 2)) & B_0000_0011;
      msg_.remote_control.key_swd = (data[4] >> (3 * 2)) & B_0000_0011;

      msg_.remote_control.online = !((data[5] >> 0) & 0x01);

      pub_.remote_ctrl->publish(msg_.remote_control);

      pkgInfoDisplay(remote_ctrl_key, 50, "get remote ctrl key package.");

      break;
    }
    case 0x20:
    {
      msg_.frame.id_20_charge.clear();
      for(size_t loop = 0; loop < 8; loop++)
      {msg_.frame.id_20_charge.push_back(data[loop]);}
      pub_.frame->publish(msg_.frame);

      msg_.auto_charge.online       = !data[0];
      msg_.auto_charge.state        = data[1];
      msg_.auto_charge.limit_switch = (data[2] >> 0) & 0x01;
      msg_.auto_charge.relays       = (data[2] >> 1) & 0x01;
      msg_.auto_charge.voltage      = (data[2] >> 2) & 0x01;
      msg_.auto_charge.infrared     = data[3];

      pub_.auto_charge->publish(msg_.auto_charge);

      pkgInfoDisplay(charge, 10, "get charge package.");

      break;
    }
    case 0x30:
    {
      msg_.frame.id_30_drive_error.clear();
      for(size_t loop = 0; loop < 8; loop++)
      {msg_.frame.id_30_drive_error.push_back(data[loop]);}
      pub_.frame->publish(msg_.frame);

      uint16_t left_error  = (uint16_t)((data[1] << 8) | (data[0] << 0));
      uint16_t right_error = (uint16_t)((data[3] << 8) | (data[2] << 0));

      if(param_.drive_type == "HLS")
      {
        msg_.drive_hollysys_left_error = DriveHollysysError();
        msg_.drive_hollysys_right_error = DriveHollysysError();

        switch(left_error)
        {
          case 0x0001: {msg_.drive_hollysys_left_error.encoder_abz_fault_alarm = 1;                              break;}
          case 0x0002: {msg_.drive_hollysys_left_error.encoder_uvw_fault_alarm = 1;                              break;}
          case 0x0003: {msg_.drive_hollysys_left_error.position_error = 1;                                       break;}
          case 0x0004: {msg_.drive_hollysys_left_error.stall = 1;                                                break;}
          case 0x0005: {msg_.drive_hollysys_left_error.current_sampling_midpoint_fault = 1;                      break;}
          case 0x0006: {msg_.drive_hollysys_left_error.overload = 1;                                             break;}
          case 0x0007: {msg_.drive_hollysys_left_error.undervoltage = 1;                                         break;}
          case 0x0008: {msg_.drive_hollysys_left_error.overvoltage = 1;                                          break;}
          case 0x0009: {msg_.drive_hollysys_left_error.overcurrent = 1;                                          break;}
          case 0x000A: {msg_.drive_hollysys_left_error.discharge_alarm_instant_power_high = 1;                   break;}
          case 0x000B: {msg_.drive_hollysys_left_error.discharge_circuit_frequent_action_average_power_high = 1; break;}
          case 0x000C: {msg_.drive_hollysys_left_error.parameter_read_write_error = 1;                           break;}
          case 0x000D: {msg_.drive_hollysys_left_error.input_function_duplicate_definition = 1;                  break;}
          case 0x000E: {msg_.drive_hollysys_left_error.communication_watchdog_triggered = 1;                     break;}
          case 0x000F: {msg_.drive_hollysys_left_error.motor_overtemperature_alarm = 1;                          break;}
          default: {break;}
        }

        switch(right_error)
        {
          case 0x0001: {msg_.drive_hollysys_right_error.encoder_abz_fault_alarm = 1;                              break;}
          case 0x0002: {msg_.drive_hollysys_right_error.encoder_uvw_fault_alarm = 1;                              break;}
          case 0x0003: {msg_.drive_hollysys_right_error.position_error = 1;                                       break;}
          case 0x0004: {msg_.drive_hollysys_right_error.stall = 1;                                                break;}
          case 0x0005: {msg_.drive_hollysys_right_error.current_sampling_midpoint_fault = 1;                      break;}
          case 0x0006: {msg_.drive_hollysys_right_error.overload = 1;                                             break;}
          case 0x0007: {msg_.drive_hollysys_right_error.undervoltage = 1;                                         break;}
          case 0x0008: {msg_.drive_hollysys_right_error.overvoltage = 1;                                          break;}
          case 0x0009: {msg_.drive_hollysys_right_error.overcurrent = 1;                                          break;}
          case 0x000A: {msg_.drive_hollysys_right_error.discharge_alarm_instant_power_high = 1;                   break;}
          case 0x000B: {msg_.drive_hollysys_right_error.discharge_circuit_frequent_action_average_power_high = 1; break;}
          case 0x000C: {msg_.drive_hollysys_right_error.parameter_read_write_error = 1;                           break;}
          case 0x000D: {msg_.drive_hollysys_right_error.input_function_duplicate_definition = 1;                  break;}
          case 0x000E: {msg_.drive_hollysys_right_error.communication_watchdog_triggered = 1;                     break;}
          case 0x000F: {msg_.drive_hollysys_right_error.motor_overtemperature_alarm = 1;                          break;}
          default: {break;}
        }

        pub_.drive_hollysys_left_error->publish(msg_.drive_hollysys_left_error);
        pub_.drive_hollysys_right_error->publish(msg_.drive_hollysys_right_error);
      }

      if(param_.drive_type == "SDFZ")
      {
        msg_.drive_sdfz_left_error = DriveSdfzError();
        msg_.drive_sdfz_right_error = DriveSdfzError();

        msg_.drive_sdfz_left_error.internal               = (left_error >> 0) & 0x01;
        msg_.drive_sdfz_left_error.encoder_abz            = (left_error >> 1) & 0x01;
        msg_.drive_sdfz_left_error.encoder_uvw            = (left_error >> 2) & 0x01;
        msg_.drive_sdfz_left_error.encoder_count          = (left_error >> 3) & 0x01;
        msg_.drive_sdfz_left_error.drive_overtemp         = (left_error >> 4) & 0x01;
        msg_.drive_sdfz_left_error.drive_bus_overvoltage  = (left_error >> 5) & 0x01;
        msg_.drive_sdfz_left_error.drive_bus_undervoltage = (left_error >> 6) & 0x01;
        msg_.drive_sdfz_left_error.drive_short_circuit    = (left_error >> 7) & 0x01;
        msg_.drive_sdfz_left_error.brake_overtemp         = (left_error >> 8) & 0x01;
        msg_.drive_sdfz_left_error.actual_following       = (left_error >> 9) & 0x01;
        msg_.drive_sdfz_left_error.reserved               = (left_error >> 10) & 0x01;
        msg_.drive_sdfz_left_error.i2t                    = (left_error >> 11) & 0x01;
        msg_.drive_sdfz_left_error.speed_following        = (left_error >> 12) & 0x01;
        msg_.drive_sdfz_left_error.motor_overtemp         = (left_error >> 13) & 0x01;
        msg_.drive_sdfz_left_error.encoder_comm           = (left_error >> 14) & 0x01;
        msg_.drive_sdfz_left_error.comm_loss              = (left_error >> 15) & 0x01;

        msg_.drive_sdfz_right_error.internal               = (right_error >> 0) & 0x01;
        msg_.drive_sdfz_right_error.encoder_abz            = (right_error >> 1) & 0x01;
        msg_.drive_sdfz_right_error.encoder_uvw            = (right_error >> 2) & 0x01;
        msg_.drive_sdfz_right_error.encoder_count          = (right_error >> 3) & 0x01;
        msg_.drive_sdfz_right_error.drive_overtemp         = (right_error >> 4) & 0x01;
        msg_.drive_sdfz_right_error.drive_bus_overvoltage  = (right_error >> 5) & 0x01;
        msg_.drive_sdfz_right_error.drive_bus_undervoltage = (right_error >> 6) & 0x01;
        msg_.drive_sdfz_right_error.drive_short_circuit    = (right_error >> 7) & 0x01;
        msg_.drive_sdfz_right_error.brake_overtemp         = (right_error >> 8) & 0x01;
        msg_.drive_sdfz_right_error.actual_following       = (right_error >> 9) & 0x01;
        msg_.drive_sdfz_right_error.reserved               = (right_error >> 10) & 0x01;
        msg_.drive_sdfz_right_error.i2t                    = (right_error >> 11) & 0x01;
        msg_.drive_sdfz_right_error.speed_following        = (right_error >> 12) & 0x01;
        msg_.drive_sdfz_right_error.motor_overtemp         = (right_error >> 13) & 0x01;
        msg_.drive_sdfz_right_error.encoder_comm           = (right_error >> 14) & 0x01;
        msg_.drive_sdfz_right_error.comm_loss              = (right_error >> 15) & 0x01;

        pub_.drive_sdfz_left_error->publish(msg_.drive_sdfz_left_error);
        pub_.drive_sdfz_right_error->publish(msg_.drive_sdfz_right_error);
      }

      pkgInfoDisplay(drive_error, 5, "get drive error package.");

      break;
    }
    case 0x31:
    {
      msg_.frame.id_31_led_strip.clear();
      for(size_t loop = 0; loop < 8; loop++)
      {msg_.frame.id_31_led_strip.push_back(data[loop]);}
      pub_.frame->publish(msg_.frame);

      msg_.led_strip.id = data[0];
      msg_.led_strip_mode.data = data[1];
      msg_.led_strip.mode = data[2];
      msg_.led_strip.brightness = data[3];
      msg_.led_strip.interval = static_cast<float>(data[4] * 0.1f);
      msg_.led_strip.r = data[5];
      msg_.led_strip.g = data[6];
      msg_.led_strip.b = data[7];

      pub_.led_strip_mode->publish(msg_.led_strip_mode);
      pub_.led_strip->publish(msg_.led_strip);

      pkgInfoDisplay(led_strip, 1, "get led strip success.");

      break;
    }
    case 0x32:
    {
      msg_.frame.id_32_battery_state.clear();
      for(size_t loop = 0; loop < 8; loop++)
      {msg_.frame.id_32_battery_state.push_back(data[loop]);}
      pub_.frame->publish(msg_.frame);

      uint8_t state        = (uint8_t)data[0];
      uint8_t charge_state = (uint8_t)data[1];
      uint16_t voltage     = (uint16_t)((data[3] << 8) | (data[2] << 0));
      int16_t current      = (int16_t)((data[5] << 8) | (data[4] << 0));
      uint16_t soc         = (uint16_t)((data[7] << 8) | (data[6] << 0));

      msg_.bms.is_offline            = (state >> 0) & 0x01;
      msg_.bms.is_warning            = (state >> 1) & 0x01;
      msg_.bms.charge_mos_is_open    = (state >> 2) & 0x01;
      msg_.bms.discharge_mos_is_open = (state >> 3) & 0x01;
      msg_.bms.state                 = charge_state;
      msg_.bms.voltage               = ((float)voltage) * 0.1f;
      msg_.bms.current               = ((float)current) * 0.1f;
      msg_.bms.soc                   = ((float)soc) * 0.1f;

      msg_.battery_info.header.stamp = this->now();
      msg_.battery_info.voltage      = msg_.bms.voltage;
      msg_.battery_info.current      = msg_.bms.current;
      msg_.battery_info.percentage   = msg_.bms.soc * 0.01;
      msg_.battery_info.present      = !msg_.bms.is_offline;

      if(msg_.bms.state == 0) {msg_.battery_info.power_supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_NOT_CHARGING;}
      else if(msg_.bms.state == 1) {msg_.battery_info.power_supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_CHARGING;}
      else if(msg_.bms.state == 2) {msg_.battery_info.power_supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_DISCHARGING;}
      else {msg_.battery_info.power_supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_UNKNOWN;}

      pub_.bms->publish(msg_.bms);
      pub_.battery_state->publish(msg_.battery_info);

      pkgInfoDisplay(battery_state, 10, "get battery state success.");

      break;
    }
    case 0x33:
    {
      msg_.frame.id_33_battery_info.clear();
      for(size_t loop = 0; loop < 8; loop++)
      {msg_.frame.id_33_battery_info.push_back(data[loop]);}
      pub_.frame->publish(msg_.frame);

      uint16_t capacity = (uint16_t)((data[1] << 8) | (data[0] << 0));
      int8_t max_temp   = (int8_t)data[2];
      int8_t min_temp   = (int8_t)data[3];

      msg_.bms.remain_capacity           = ((float)capacity) * 0.01f;
      msg_.bms.maximum_temperature_value = max_temp;
      msg_.bms.minimum_temperature_value = min_temp;

      msg_.battery_info.header.stamp = this->now();
      msg_.battery_info.voltage      = msg_.bms.voltage;
      msg_.battery_info.current      = msg_.bms.current;
      msg_.battery_info.percentage   = msg_.bms.soc * 0.01;
      msg_.battery_info.present      = !msg_.bms.is_offline;

      msg_.battery_info.header.stamp = this->now();
      msg_.battery_info.temperature  = msg_.bms.maximum_temperature_value;

      pub_.bms->publish(msg_.bms);
      pub_.battery_state->publish(msg_.battery_info);

      pkgInfoDisplay(battery_info, 1, "get battery info success.");

      break;
    }
    case 0x34:
    {
      msg_.frame.id_34_battery_error.clear();
      for(size_t loop = 0; loop < 8; loop++)
      {msg_.frame.id_34_battery_error.push_back(data[loop]);}
      pub_.frame->publish(msg_.frame);

      msg_.bms.warning.clear();

      for(int32_t warn_loop = 0; warn_loop < 8; warn_loop++)
      {
        msg_.bms.warning.push_back(data[warn_loop]);
      }

      pub_.bms->publish(msg_.bms);

      pkgInfoDisplay(battery_warn, 1, "get battery warning success.");

      break;
    }
    case 0x40:
    {
      msg_.frame.id_40_parameter.clear();
      for(size_t loop = 0; loop < 8; loop++)
      {msg_.frame.id_40_parameter.push_back(data[loop]);}
      pub_.frame->publish(msg_.frame);

      msg_.chassis_parameter.track_width    = (uint16_t)((data[1] << 8) | (data[0] << 0));
      msg_.chassis_parameter.wheel_base     = (uint16_t)((data[3] << 8) | (data[2] << 0));
      msg_.chassis_parameter.wheel_diameter = (uint16_t)((data[5] << 8) | (data[4] << 0));
      msg_.chassis_parameter.gear_ratio     = (uint16_t)data[6];
      msg_.chassis_parameter.encoder_line   = (uint16_t)(data[7] * 100);

      pub_.parameter->publish(msg_.chassis_parameter);

      pkg_.get_parameter.setResponse();

      pkgInfoDisplay(parameter, 1, "get parameter package.");

      break;
    }
    case 0x41:
    {
      msg_.frame.id_41_software_version.clear();
      for(size_t loop = 0; loop < 8; loop++)
      {msg_.frame.id_41_software_version.push_back(data[loop]);}
      pub_.frame->publish(msg_.frame);

      msg_.software_version.major    = msg_.software_version.version[0] = data[0];
      msg_.software_version.minor    = msg_.software_version.version[1] = data[1];
      msg_.software_version.revision = msg_.software_version.version[2] = data[2];
      msg_.software_version.reserved = msg_.software_version.version[3] = data[3];
      msg_.software_version.year     = msg_.software_version.version[4] = data[4];
      msg_.software_version.month    = msg_.software_version.version[5] = data[5];
      msg_.software_version.day      = msg_.software_version.version[6] = data[6];
      msg_.software_version.other    = msg_.software_version.version[7] = data[7];

      pub_.software_version->publish(msg_.software_version);

      pkg_.get_software_version.setResponse();

      pkgInfoDisplay(software_version, 1, "get software version package.");

      break;
    }
    case 0x42:
    {
      msg_.frame.id_42_hardware_version.clear();
      for(size_t loop = 0; loop < 8; loop++)
      {msg_.frame.id_42_hardware_version.push_back(data[loop]);}
      pub_.frame->publish(msg_.frame);

      msg_.hardware_version.version[0] = data[0];
      msg_.hardware_version.version[1] = data[1];
      msg_.hardware_version.version[2] = data[2];
      msg_.hardware_version.version[3] = data[3];
      msg_.hardware_version.version[4] = data[4];
      msg_.hardware_version.version[5] = data[5];
      msg_.hardware_version.version[6] = data[6];
      msg_.hardware_version.version[7] = data[7];

      pub_.hardware_version->publish(msg_.hardware_version);

      pkg_.get_hardware_version.setResponse();

      pkgInfoDisplay(hardware_version, 1, "get hardware version package.");

      break;
    }
    case 0x43:
    {
      msg_.frame.id_43_date.clear();
      for(size_t loop = 0; loop < 8; loop++)
      {msg_.frame.id_43_date.push_back(data[loop]);}
      pub_.frame->publish(msg_.frame);

      msg_.chassis_date.year  = data[0];
      msg_.chassis_date.month = data[1];
      msg_.chassis_date.day   = data[2];

      pub_.date->publish(msg_.chassis_date);

      pkg_.get_date.setResponse();

      pkgInfoDisplay(date, 1, "get date package.");

      break;
    }
    default:
    {
      break;
    }
  }
}

void DtCanControl::odomCalculation(double linear, double radian)
{
  if(param_.odom == false) {return;}

  msg_.odometry.header.stamp = rclcpp::Clock().now();
  msg_.odometry.header.frame_id = "odom";
  msg_.odometry.child_frame_id = "base_link";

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

  msg_.odometry.pose.pose.position.x = odom_.x;
  msg_.odometry.pose.pose.position.y = odom_.y;
  msg_.odometry.pose.pose.position.z = 0;
  msg_.odometry.pose.pose.orientation = tf2::toMsg(q);
  msg_.odometry.twist.twist.linear.x = vx;
  msg_.odometry.twist.twist.angular.z = vyaw;
  msg_.odometry.pose.covariance = cov_array;
  msg_.odometry.twist.covariance = cov_array;

  pub_.odom->publish(msg_.odometry);
}

void DtCanControl::pkgSetVelocity(double linear, double radian)
{
  VCI_CAN_OBJ tx_buff;

  tx_buff.ID = 0x001;
  tx_buff.RemoteFlag = 0;
  tx_buff.ExternFlag = 0;
  tx_buff.SendType = 0;
  tx_buff.DataLen = 8;

  tx_buff.Data[0] = 0x01;
  tx_buff.Data[1] = 0x00;
  tx_buff.Data[2] = (((int16_t)(linear * 1000)) >> 0) & 0x00FF;
  tx_buff.Data[3] = (((int16_t)(linear * 1000)) >> 8) & 0x00FF;
  tx_buff.Data[4] = (((int16_t)(radian * 1000)) >> 0) & 0x00FF;
  tx_buff.Data[5] = (((int16_t)(radian * 1000)) >> 8) & 0x00FF;
  tx_buff.Data[6] = 0x00;
  tx_buff.Data[7] = 0x00;

  canTransmit(&tx_buff, 1);
}

void DtCanControl::pkgSetSpeed(int16_t left_speed, int16_t right_speed)
{
  VCI_CAN_OBJ tx_buff;

  tx_buff.ID = 0x001;
  tx_buff.RemoteFlag = 0;
  tx_buff.ExternFlag = 0;
  tx_buff.SendType = 0;
  tx_buff.DataLen = 8;

  tx_buff.Data[0] = 0x02;
  tx_buff.Data[1] = 0x00;
  tx_buff.Data[2] = (left_speed >> 0) & 0x00FF;
  tx_buff.Data[3] = (left_speed >> 8) & 0x00FF;
  tx_buff.Data[4] = (right_speed >> 0) & 0x00FF;
  tx_buff.Data[5] = (right_speed >> 8) & 0x00FF;
  tx_buff.Data[6] = 0x00;
  tx_buff.Data[7] = 0x00;

  canTransmit(&tx_buff, 1);
}

void DtCanControl::pkgSetStop(bool enable)
{
  VCI_CAN_OBJ tx_buff;

  tx_buff.ID = 0x001;
  tx_buff.RemoteFlag = 0;
  tx_buff.ExternFlag = 0;
  tx_buff.SendType = 0;
  tx_buff.DataLen = 8;

  tx_buff.Data[0] = 0x0F;
  tx_buff.Data[1] = 0x00;
  tx_buff.Data[2] = enable;
  tx_buff.Data[3] = 0x00;
  tx_buff.Data[4] = 0x00;
  tx_buff.Data[5] = 0x00;
  tx_buff.Data[6] = 0x00;
  tx_buff.Data[7] = 0x00;

  canTransmit(&tx_buff, 1);
}

void DtCanControl::pkgSetAutoCharge(uint8_t charge_type)
{
  VCI_CAN_OBJ tx_buff;

  if((charge_type != 0x00) && (charge_type != 0x01) && (charge_type != 0x02)) {return;}

  tx_buff.ID = 0x001;
  tx_buff.RemoteFlag = 0;
  tx_buff.ExternFlag = 0;
  tx_buff.SendType = 0;
  tx_buff.DataLen = 8;

  tx_buff.Data[0] = 0x10;
  tx_buff.Data[1] = 0x00;
  tx_buff.Data[2] = charge_type;
  tx_buff.Data[3] = 0x00;
  tx_buff.Data[4] = 0x00;
  tx_buff.Data[5] = 0x00;
  tx_buff.Data[6] = 0x00;
  tx_buff.Data[7] = 0x00;

  canTransmit(&tx_buff, 1);
}

void DtCanControl::pkgCollisionClean(void)
{
  VCI_CAN_OBJ tx_buff;

  tx_buff.ID = 0x001;
  tx_buff.RemoteFlag = 0;
  tx_buff.ExternFlag = 0;
  tx_buff.SendType = 0;
  tx_buff.DataLen = 8;

  tx_buff.Data[0] = 0x20;
  tx_buff.Data[1] = 0x00;
  tx_buff.Data[2] = 0x01;
  tx_buff.Data[3] = 0x00;
  tx_buff.Data[4] = 0x00;
  tx_buff.Data[5] = 0x00;
  tx_buff.Data[6] = 0x00;
  tx_buff.Data[7] = 0x00;

  canTransmit(&tx_buff, 1);
}

void DtCanControl::pkgFaultClean(void)
{
  VCI_CAN_OBJ tx_buff;

  tx_buff.ID = 0x001;
  tx_buff.RemoteFlag = 0;
  tx_buff.ExternFlag = 0;
  tx_buff.SendType = 0;
  tx_buff.DataLen = 8;

  tx_buff.Data[0] = 0x21;
  tx_buff.Data[1] = 0x00;
  tx_buff.Data[2] = 0x01;
  tx_buff.Data[3] = 0x00;
  tx_buff.Data[4] = 0x00;
  tx_buff.Data[5] = 0x00;
  tx_buff.Data[6] = 0x00;
  tx_buff.Data[7] = 0x00;

  canTransmit(&tx_buff, 1);
}

void DtCanControl::pkgSetLedStripMode(uint8_t mode)
{
  VCI_CAN_OBJ tx_buff;

  if((mode != 0x00) && (mode != 0x01)) {return;}

  tx_buff.ID = 0x001;
  tx_buff.RemoteFlag = 0;
  tx_buff.ExternFlag = 0;
  tx_buff.SendType = 0;
  tx_buff.DataLen = 8;

  tx_buff.Data[0] = 0x22;
  tx_buff.Data[1] = 0x00;
  tx_buff.Data[2] = mode;
  tx_buff.Data[3] = 0x00;
  tx_buff.Data[4] = 0x00;
  tx_buff.Data[5] = 0x00;
  tx_buff.Data[6] = 0x00;
  tx_buff.Data[7] = 0x00;

  canTransmit(&tx_buff, 1);
}

void DtCanControl::pkgSetLedStrip(LedStrip led_strip)
{
  VCI_CAN_OBJ tx_buff;

  tx_buff.ID = 0x001;
  tx_buff.RemoteFlag = 0;
  tx_buff.ExternFlag = 0;
  tx_buff.SendType = 0;
  tx_buff.DataLen = 8;

  tx_buff.Data[0] = 0x23;
  tx_buff.Data[1] = led_strip.id;
  tx_buff.Data[2] = led_strip.mode;
  tx_buff.Data[3] = led_strip.brightness;
  tx_buff.Data[4] = static_cast<uint8_t>(led_strip.interval * 10);
  tx_buff.Data[5] = led_strip.r;
  tx_buff.Data[6] = led_strip.g;
  tx_buff.Data[7] = led_strip.b;

  canTransmit(&tx_buff, 1);
}

void DtCanControl::pkgGetParameter(void)
{
  VCI_CAN_OBJ tx_buff;

  tx_buff.ID = 0x001;
  tx_buff.RemoteFlag = 0;
  tx_buff.ExternFlag = 0;
  tx_buff.SendType = 0;
  tx_buff.DataLen = 8;

  tx_buff.Data[0] = 0x30;
  tx_buff.Data[1] = 0x00;
  tx_buff.Data[2] = 0x00;
  tx_buff.Data[3] = 0x00;
  tx_buff.Data[4] = 0x00;
  tx_buff.Data[5] = 0x00;
  tx_buff.Data[6] = 0x00;
  tx_buff.Data[7] = 0x00;

  canTransmit(&tx_buff, 1);
}

void DtCanControl::pkgGetSoftwareVersion(void)
{
  VCI_CAN_OBJ tx_buff;

  tx_buff.ID = 0x001;
  tx_buff.RemoteFlag = 0;
  tx_buff.ExternFlag = 0;
  tx_buff.SendType = 0;
  tx_buff.DataLen = 8;

  tx_buff.Data[0] = 0x31;
  tx_buff.Data[1] = 0x00;
  tx_buff.Data[2] = 0x00;
  tx_buff.Data[3] = 0x00;
  tx_buff.Data[4] = 0x00;
  tx_buff.Data[5] = 0x00;
  tx_buff.Data[6] = 0x00;
  tx_buff.Data[7] = 0x00;

  canTransmit(&tx_buff, 1);
}

void DtCanControl::pkgGetHardwareVersion(void)
{
  VCI_CAN_OBJ tx_buff;

  tx_buff.ID = 0x001;
  tx_buff.RemoteFlag = 0;
  tx_buff.ExternFlag = 0;
  tx_buff.SendType = 0;
  tx_buff.DataLen = 8;

  tx_buff.Data[0] = 0x32;
  tx_buff.Data[1] = 0x00;
  tx_buff.Data[2] = 0x00;
  tx_buff.Data[3] = 0x00;
  tx_buff.Data[4] = 0x00;
  tx_buff.Data[5] = 0x00;
  tx_buff.Data[6] = 0x00;
  tx_buff.Data[7] = 0x00;

  canTransmit(&tx_buff, 1);
}

void DtCanControl::pkgGetDate(void)
{
  VCI_CAN_OBJ tx_buff;

  tx_buff.ID = 0x001;
  tx_buff.RemoteFlag = 0;
  tx_buff.ExternFlag = 0;
  tx_buff.SendType = 0;
  tx_buff.DataLen = 8;

  tx_buff.Data[0] = 0x33;
  tx_buff.Data[1] = 0x00;
  tx_buff.Data[2] = 0x00;
  tx_buff.Data[3] = 0x00;
  tx_buff.Data[4] = 0x00;
  tx_buff.Data[5] = 0x00;
  tx_buff.Data[6] = 0x00;
  tx_buff.Data[7] = 0x00;

  canTransmit(&tx_buff, 1);
}

void DtCanControl::pkgLoopInit(void)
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

  //

  /* loop get */

  //

  /* not use */

  //

}

void DtCanControl::pkgLoopReset(void)
{
  pkg_.step = 0;

  pkg_.get_software_version.flagClean();
  pkg_.get_hardware_version.flagClean();
  pkg_.get_parameter.flagClean();
  pkg_.get_date.flagClean();
}

void DtCanControl::pkgGetLoop(void)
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

    //

    /* loop get */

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

PkgGetCode DtCanControl::pkgGetCheck(PkgGet &pkg, uint32_t &step)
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
