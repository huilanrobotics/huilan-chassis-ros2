#include "pt_can_ros2/pt_can_control.hpp"

#include <boost/array.hpp>

using namespace pt_can_control;

using namespace std::chrono_literals;

std::array<double, 36> cov_array = \
{1e-3, 0,    0,   0,   0,   0,
 0,    1e-3, 0,   0,   0,   0,
 0,    0,    1e6, 0,   0,   0,
 0,    0,    0,   1e6, 0,   0,
 0,    0,    0,   0,   1e6, 0,
 0,    0,    0,   0,   0,   1e3};

PtCanControl::PtCanControl(void) : Node("pt_can_ros2_node")
{
  declare_parameter("pt_odom_enable", true);
  declare_parameter("pt_log_display", true);
  declare_parameter("pt_original_display", false);
  declare_parameter("pt_skip_find", true);

  param_.odom      = get_parameter("pt_odom_enable").as_bool();
  param_.log       = get_parameter("pt_log_display").as_bool();
  param_.original  = get_parameter("pt_original_display").as_bool();
  param_.skip_find = get_parameter("pt_skip_find").as_bool();

  auto qos = rclcpp::QoS(100).transient_local();

  pub_.frame                       = create_publisher<Frame>("/pt/frame_info", 100);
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

  pub_.std_stop_button     = create_publisher<std_msgs::msg::Bool>("/pt/std_stop_button_info", 100);
  pub_.std_software_stop   = create_publisher<std_msgs::msg::Bool>("/pt/std_software_stop_info", 100);
  pub_.std_front_collision = create_publisher<std_msgs::msg::Bool>("/pt/std_front_collision_info", 100);
  pub_.std_rear_collision  = create_publisher<std_msgs::msg::Bool>("/pt/std_rear_collision_info", 100);


  sub_.velocity = create_subscription<geometry_msgs::msg::Twist>("/pt/velocity_ctrl", 100,
  [this](const geometry_msgs::msg::Twist::ConstSharedPtr twist)
  {
    pkgSetVelocity(twist->linear.x, twist->angular.z);
  });
  sub_.speed = create_subscription<FourWheelDiffSpeed>("/pt/speed_ctrl", 100,
  [this](const FourWheelDiffSpeed::ConstSharedPtr speed)
  {
    pkgSetSpeed((speed->front_left + speed->rear_left) / 2, (speed->front_right + speed->rear_right) / 2);
  });
  #if 0
  sub_.lamp_ctrl = create_subscription<std_msgs::msg::Bool>("/pt/lamp_ctrl", 100,
  [this](const std_msgs::msg::Bool::ConstSharedPtr enable)
  {
    pkgSetLamp(enable->data);
  });
  #endif
  sub_.stop_ctrl = create_subscription<std_msgs::msg::Bool>("/pt/stop_ctrl", 100,
  [this](const std_msgs::msg::Bool::ConstSharedPtr enable)
  {
    pkgSetStop(enable->data);
  });
  sub_.collision_clean = create_subscription<std_msgs::msg::Empty>("/pt/collision_clean", 100,
  [this](const std_msgs::msg::Empty::ConstSharedPtr)
  {
    pkgCollisionClean();
  });
  sub_.fault_clean = create_subscription<std_msgs::msg::Empty>("/pt/fault_clean", 100,
  [this](const std_msgs::msg::Empty::ConstSharedPtr)
  {
    pkgFaultClean();
  });
  sub_.auto_charge_ctrl = create_subscription<std_msgs::msg::UInt8>("/pt/auto_charge_ctrl", 100,
  [this](const std_msgs::msg::UInt8::ConstSharedPtr auto_charge_type)
  {
    pkgSetAutoCharge(auto_charge_type->data);
  });
  sub_.odom_clean = create_subscription<std_msgs::msg::Empty>("/pt/odom_clean", 100,
  [this](const std_msgs::msg::Empty::ConstSharedPtr)
  {
    odom_.clean();
  });

  sub_.std_stop_ctrl = create_subscription<std_msgs::msg::Bool>("/pt/std_stop_ctrl", 100,
  [this](const std_msgs::msg::Bool::ConstSharedPtr enable)
  {
    pkgSetStop(enable->data);
  });
  sub_.std_all_collision_clean = create_subscription<std_msgs::msg::Empty>("/pt/std_all_collision_clean", 100,
  [this](const std_msgs::msg::Empty::ConstSharedPtr)
  {
    pkgCollisionClean();
  });
  sub_.std_front_collision_clean = create_subscription<std_msgs::msg::Empty>("/pt/std_front_collision_clean", 100,
  [this](const std_msgs::msg::Empty::ConstSharedPtr)
  {
    pkgCollisionClean();
  });
  sub_.std_rear_collision_clean = create_subscription<std_msgs::msg::Empty>("/pt/std_rear_collision_clean", 100,
  [this](const std_msgs::msg::Empty::ConstSharedPtr)
  {
    /* do nothing */
  });
  sub_.std_all_lamp_ctrl = create_subscription<std_msgs::msg::Bool>("/pt/std_all_lamp_ctrl", 100,
  [this](const std_msgs::msg::Bool::ConstSharedPtr enable)
  {
    (void)enable;
  });
  sub_.std_front_lamp_ctrl = create_subscription<std_msgs::msg::Bool>("/pt/std_front_lamp_ctrl", 100,
  [this](const std_msgs::msg::Bool::ConstSharedPtr enable)
  {
    (void)enable;
  });
  sub_.std_rear_lamp_ctrl = create_subscription<std_msgs::msg::Bool>("/pt/std_rear_lamp_ctrl", 100,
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

PtCanControl::~PtCanControl(void)
{
  canCloseDevice();
}

void PtCanControl::canStep(void)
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

bool PtCanControl::canFindDevice(void)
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

bool PtCanControl::canOpenDevice(void)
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

bool PtCanControl::canCloseDevice(void)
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

bool PtCanControl::canInitDevice(void)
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

bool PtCanControl::canStartDevice(void)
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

bool PtCanControl::canResetDevice(void)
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

void PtCanControl::canTransmit(VCI_CAN_OBJ *tx_buff, uint32_t tx_len)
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

  /* logs_info("CAN transmi %d frame.", tx_flag); */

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

void PtCanControl::canReceive(void)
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

  /* logs_info("CAN receive %d frame.", rx_cnt); */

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

void PtCanControl::canProcess(uint32_t id, uint8_t (&data)[8], uint8_t data_len)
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
      /* msg_.chassis_state.lamp_enable           = (((data[5] << 8) | (data[4] << 0)) >> 7) & 0x01; */

      msg_.chassis_state.motor_drive_online = (!((((data[7] << 8) | (data[6] << 0)) >> 0) & 0x01)) && (!((((data[7] << 8) | (data[6] << 0)) >> 2) & 0x01));
      msg_.chassis_state.motor_drive_error  = ((((data[7] << 8) | (data[6] << 0)) >> 1) & 0x01) || ((((data[7] << 8) | (data[6] << 0)) >> 3) & 0x01);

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

      msg_.speed.front_left  = (int16_t)((data[1] << 8) | (data[0] << 0));
      msg_.speed.front_right = (int16_t)((data[3] << 8) | (data[2] << 0));
      msg_.speed.rear_left   = (int16_t)((data[5] << 8) | (data[4] << 0));
      msg_.speed.rear_right  = (int16_t)((data[7] << 8) | (data[6] << 0));

      pub_.speed->publish(msg_.speed);

      pkgInfoDisplay(speed, 50, "get speed package.");

      break;
    }
    case 0x13:
    {
      msg_.frame.id_13_current.clear();
      for(size_t loop = 0; loop < 8; loop++)
      {msg_.frame.id_13_current.push_back(data[loop]);}
      pub_.frame->publish(msg_.frame);

      msg_.current.front_left  = ((int16_t)((data[1] << 8) | (data[0] << 0))) * 0.1f;
      msg_.current.front_right = ((int16_t)((data[3] << 8) | (data[2] << 0))) * 0.1f;
      msg_.current.rear_left   = ((int16_t)((data[5] << 8) | (data[4] << 0))) * 0.1f;
      msg_.current.rear_right  = ((int16_t)((data[7] << 8) | (data[6] << 0))) * 0.1f;

      pub_.current->publish(msg_.current);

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

      DriveFdkError *error_ptr = nullptr;
      uint16_t error = 0x0000;

      for(int32_t loop = 0; loop < 4; loop++)
      {
        switch(loop)
        {
          case 0:{error = ((data[1] << 8) | (data[0] << 0)); error_ptr = &msg_.drive_fdk_front_left_error;  break;}
          case 1:{error = ((data[3] << 8) | (data[2] << 0)); error_ptr = &msg_.drive_fdk_front_right_error; break;}
          case 2:{error = ((data[5] << 8) | (data[4] << 0)); error_ptr = &msg_.drive_fdk_rear_left_error;  break;}
          case 3:{error = ((data[7] << 8) | (data[6] << 0)); error_ptr = &msg_.drive_fdk_rear_right_error; break;}
        }

        error_ptr->power_low      = (error >>  0) & 0x01;
        error_ptr->position_error = (error >>  1) & 0x01;
        error_ptr->hall_error     = (error >>  2) & 0x01;
        error_ptr->current_over   = (error >>  3) & 0x01;
        error_ptr->drive_over     = (error >>  4) & 0x01;
        error_ptr->eeprom_error   = (error >>  5) & 0x01;
        error_ptr->igbt_error     = (error >>  6) & 0x01;
        error_ptr->drive_hot      = (error >>  7) & 0x01;
        error_ptr->motor_error    = (error >>  8) & 0x01;
        error_ptr->current_error  = (error >>  9) & 0x01;
        error_ptr->speed_error    = (error >> 10) & 0x01;
        error_ptr->motor_hot      = (error >> 11) & 0x01;
        error_ptr->power_hight    = (error >> 12) & 0x01;
        error_ptr->run_error      = (error >> 13) & 0x01;
        error_ptr->hot_warn       = (error >> 14) & 0x01;
        error_ptr->reserved       = (error >> 15) & 0x01;
      }

      pub_.drive_fdk_front_left_error->publish(msg_.drive_fdk_front_left_error);
      pub_.drive_fdk_front_right_error->publish(msg_.drive_fdk_front_right_error);
      pub_.drive_fdk_rear_left_error->publish(msg_.drive_fdk_rear_left_error);
      pub_.drive_fdk_rear_right_error->publish(msg_.drive_fdk_rear_right_error);

      pkgInfoDisplay(drive_error, 5, "get drive error package.");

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

void PtCanControl::odomCalculation(double linear, double radian)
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

void PtCanControl::pkgSetVelocity(double linear, double radian)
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

void PtCanControl::pkgSetSpeed(int16_t left_speed, int16_t right_speed)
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

void PtCanControl::pkgSetLamp(bool enable)
{
  VCI_CAN_OBJ tx_buff;

  tx_buff.ID = 0x001;
  tx_buff.RemoteFlag = 0;
  tx_buff.ExternFlag = 0;
  tx_buff.SendType = 0;
  tx_buff.DataLen = 8;

  tx_buff.Data[0] = 0x01;
  tx_buff.Data[1] = 0x40;
  tx_buff.Data[2] = enable;
  tx_buff.Data[3] = 0x00;
  tx_buff.Data[4] = 0x00;
  tx_buff.Data[5] = 0x00;
  tx_buff.Data[6] = 0x00;
  tx_buff.Data[7] = 0x00;

  canTransmit(&tx_buff, 1);
}

void PtCanControl::pkgSetStop(bool enable)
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

void PtCanControl::pkgSetAutoCharge(uint8_t charge_type)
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

void PtCanControl::pkgCollisionClean(void)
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

void PtCanControl::pkgFaultClean(void)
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

void PtCanControl::pkgGetParameter(void)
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

void PtCanControl::pkgGetSoftwareVersion(void)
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

void PtCanControl::pkgGetHardwareVersion(void)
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

void PtCanControl::pkgGetDate(void)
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

void PtCanControl::pkgLoopInit(void)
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

void PtCanControl::pkgLoopReset(void)
{
  pkg_.step = 0;

  pkg_.get_software_version.flagClean();
  pkg_.get_hardware_version.flagClean();
  pkg_.get_parameter.flagClean();
  pkg_.get_date.flagClean();
}

void PtCanControl::pkgGetLoop(void)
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

PkgGetCode PtCanControl::pkgGetCheck(PkgGet &pkg, uint32_t &step)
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
