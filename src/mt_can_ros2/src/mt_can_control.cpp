#include "mt_can_ros2/mt_can_control.hpp"

#include <boost/array.hpp>

using namespace mt_can_control;

using namespace std::chrono_literals;

MtCanControl::MtCanControl(void) : Node("mt_can_ros2_node")
{
  declare_parameter("mt_log_display", true);
  declare_parameter("mt_original_display", false);
  declare_parameter("mt_skip_find", true);

  param_.log       = get_parameter("mt_log_display").as_bool();
  param_.original  = get_parameter("mt_original_display").as_bool();
  param_.skip_find = get_parameter("mt_skip_find").as_bool();

  auto qos = rclcpp::QoS(100).transient_local();

  (void)qos;

  pub_.frame                    = create_publisher<Frame>        ("/mt/frame_info", 100);
  pub_.drive_fdk_steering_error = create_publisher<DriveFdkError>("/mt/drive_steering_error_info", 100);
  pub_.drive_fdk_left_error     = create_publisher<DriveFdkError>("/mt/drive_left_error_info", 100);
  pub_.drive_fdk_right_error    = create_publisher<DriveFdkError>("/mt/drive_right_error_info", 100);

  pub_.current     = create_publisher<AckermannCurrent>("/mt/current_info", 100);
  pub_.speed       = create_publisher<AckermannSpeed>  ("/mt/speed_info", 100);
  pub_.battery     = create_publisher<BatteryState>    ("/mt/battery_info", 100);
  pub_.state       = create_publisher<ChassisState>    ("/mt/state_info", 100);
  pub_.velocity    = create_publisher<ChassisVelocity> ("/mt/velocity_info", 100);
  pub_.remote_ctrl = create_publisher<RemoteControl>   ("/mt/remote_control_info", 100);


  sub_.velocity = create_subscription<geometry_msgs::msg::Twist>("/mt/velocity_ctrl", 100,
  [this](const geometry_msgs::msg::Twist::ConstSharedPtr twist)
  {
    pkgSetVelocity(twist->linear.x, twist->angular.z);
  });
  sub_.stop_ctrl = create_subscription<std_msgs::msg::Bool>("/mt/lamp_ctrl", 100,
  [this](const std_msgs::msg::Bool::ConstSharedPtr enable)
  {
    pkgSetLamp(enable->data);
  });
  sub_.stop_ctrl = create_subscription<std_msgs::msg::Bool>("/mt/stop_ctrl", 100,
  [this](const std_msgs::msg::Bool::ConstSharedPtr enable)
  {
    pkgSetStop(enable->data);
  });
  sub_.collision_clean = create_subscription<std_msgs::msg::Empty>("/mt/collision_clean", 100,
  [this](const std_msgs::msg::Empty::ConstSharedPtr)
  {
    pkgCollisionClean();
  });
  sub_.fault_clean = create_subscription<std_msgs::msg::Empty>("/mt/fault_clean", 100,
  [this](const std_msgs::msg::Empty::ConstSharedPtr)
  {
    pkgFaultClean();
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

MtCanControl::~MtCanControl(void)
{
  canCloseDevice();
}

void MtCanControl::canStep(void)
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

bool MtCanControl::canFindDevice(void)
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

bool MtCanControl::canOpenDevice(void)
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

bool MtCanControl::canCloseDevice(void)
{
  size_t close_flag = VCI_CloseDevice(CAN_DEVICE_TYPE, CAN_DEVICE_INDEX);    /* DevType, DevIndex */

  if(close_flag == UINT32_MAX)
  {
    logs_error("CAN device close fail. device lost.");
    return false;
  }

  logs_info("CAN device close success.");
  return true;
}

bool MtCanControl::canInitDevice(void)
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

bool MtCanControl::canStartDevice(void)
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

bool MtCanControl::canResetDevice(void)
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

void MtCanControl::canTransmit(VCI_CAN_OBJ *tx_buff, uint32_t tx_len)
{
  size_t tx_flag = VCI_Transmit(CAN_DEVICE_TYPE, CAN_DEVICE_INDEX, CAN_DEVICE_CHANNEL, tx_buff, tx_len);    /* DevType, DevIndex, CANIndex, pSend, Length */

  if(tx_flag == UINT32_MAX)
  {
    logs_error("CAN device transmi fail. device lost.");
    canCloseDevice();
    step_.clean();
    return;
  }

  //logs_info("CAN transmi %d frame.", tx_flag);

  if((param_.log == true) && (param_.original == true))
  {
    VCI_CAN_OBJ *tx_addr = tx_buff;

    for(size_t loop = 0; loop < tx_len; loop++)
    {
      logs_info("transmi frame id: %03X    frame data: %02X %02X %02X %02X %02X %02X %02X %02X", tx_addr->ID, \
                                          tx_addr->Data[0], tx_addr->Data[1], tx_addr->Data[2], tx_addr->Data[3], \
                                          tx_addr->Data[4], tx_addr->Data[5], tx_addr->Data[6], tx_addr->Data[7]);

      tx_addr++;
    }
  }
}

void MtCanControl::canReceive(void)
{
  if(step_.finish() != true) {return;}

  static VCI_CAN_OBJ rx_buff[3000];

  size_t rx_cnt = VCI_Receive(CAN_DEVICE_TYPE, CAN_DEVICE_INDEX, CAN_DEVICE_CHANNEL, rx_buff, 3000, 100);    /* DevType, DevIndex, CANIndex, pReceive, Len, WaitTime */

  if(rx_cnt == UINT32_MAX)
  {
    logs_error("CAN device receive fail. device lost.");
    canCloseDevice();
    step_.clean();
    return;
  }

  //logs_info("CAN receive %d frame.", rx_cnt);

  for(size_t loop = 0; loop < rx_cnt; loop++)
  {
    if(rx_buff[loop].ExternFlag != 0x00) {return;}
    if(rx_buff[loop].RemoteFlag != 0x00) {return;}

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

void MtCanControl::canProcess(uint32_t id, uint8_t (&data)[8], uint8_t data_len)
{
  (void)data_len;

  switch(id)
  {
    case 0x10:
    {
      msg_.frame.id_10_velocity.clear();
      for(size_t loop = 0; loop < 8; loop++)
      {msg_.frame.id_10_velocity.push_back(data[loop]);}
      pub_.frame->publish(msg_.frame);

      msg_.chassis_velocity.linear         = ((int16_t)((data[3] << 8) | (data[2] << 0))) * 0.001f;
      msg_.speed.steering                  = angle_to_rad(((int16_t)((data[5] << 8) | (data[4] << 0))) * 0.01f);
      msg_.battery_state.percent           = data[6];
      msg_.chassis_state.motor_drive_error = ((data[7] >> 0) & 0x01) && ((data[7] >> 1) & 0x01) && ((data[7] >> 2) & 0x01);
      msg_.chassis_state.stop_button       = ((data[7] >> 3) & 0x01);
      msg_.chassis_state.front_collision   = ((data[7] >> 4) & 0x01);
      msg_.chassis_state.rear_collision    = ((data[7] >> 5) & 0x01);
      msg_.chassis_state.lamp_enable       = ((data[7] >> 6) & 0x01);

      pub_.velocity->publish(msg_.chassis_velocity);
      pub_.battery->publish(msg_.battery_state);
      pub_.state->publish(msg_.chassis_state);
      pub_.speed->publish(msg_.speed);

      pkgInfoDisplay(velocity, 50, "get velocity package.");

      break;
    }
    case 0x11:
    {
      msg_.frame.id_11_speed.clear();
      for(size_t loop = 0; loop < 8; loop++)
      {msg_.frame.id_11_speed.push_back(data[loop]);}
      pub_.frame->publish(msg_.frame);

      msg_.speed.left  = (int16_t)((data[3] << 8) | (data[2] << 0));
      msg_.speed.right = (int16_t)((data[5] << 8) | (data[4] << 0));

      pub_.speed->publish(msg_.speed);

      pkgInfoDisplay(speed, 50, "get speed package.");

      break;
    }
    case 0x12:
    {
      msg_.frame.id_12_current.clear();
      for(size_t loop = 0; loop < 8; loop++)
      {msg_.frame.id_12_current.push_back(data[loop]);}
      pub_.frame->publish(msg_.frame);

      msg_.current.steering = ((int16_t)((data[1] << 8) | (data[0] << 0))) * 0.1f;
      msg_.current.left     = ((int16_t)((data[3] << 8) | (data[2] << 0))) * 0.1f;
      msg_.current.right    = ((int16_t)((data[5] << 8) | (data[4] << 0))) * 0.1f;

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
      msg_.frame.id_20_fault.clear();
      for(size_t loop = 0; loop < 8; loop++)
      {msg_.frame.id_20_fault.push_back(data[loop]);}
      pub_.frame->publish(msg_.frame);

      DriveFdkError *error_ptr = nullptr;
      uint16_t error = 0x0000;

      for(int32_t loop = 0; loop < 3; loop++)
      {
        switch(loop)
        {
          case 0:{error = ((data[1] << 8) | (data[0] << 0)); error_ptr = &msg_.drive_fdk_steering_error; break;}
          case 1:{error = ((data[3] << 8) | (data[2] << 0)); error_ptr = &msg_.drive_fdk_left_error;     break;}
          case 2:{error = ((data[5] << 8) | (data[4] << 0)); error_ptr = &msg_.drive_fdk_right_error;    break;}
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

      msg_.chassis_state.motor_drive_online = (!((data[6] >> 0) & 0x01)) && (!((data[6] >> 1) & 0x01)) && (!((data[6] >> 2) & 0x01));

      pub_.drive_fdk_steering_error->publish(msg_.drive_fdk_steering_error);
      pub_.drive_fdk_left_error->publish(msg_.drive_fdk_left_error);
      pub_.drive_fdk_right_error->publish(msg_.drive_fdk_right_error);

      pub_.state->publish(msg_.chassis_state);

      pkgInfoDisplay(drive_error, 10, "get drive error package.");

      break;
    }
    default:
    {
      break;
    }
  }
}

void MtCanControl::pkgSetVelocity(double linear, double radian)
{
  VCI_CAN_OBJ tx_buff;

  tx_buff.ID = 0x001;
  tx_buff.RemoteFlag = 0;
  tx_buff.ExternFlag = 0;
  tx_buff.SendType = 0;
  tx_buff.DataLen = 8;

  tx_buff.Data[0] = 0x01;
  tx_buff.Data[1] = 0x01;
  tx_buff.Data[2] = (((int16_t)(linear * 1000)) >> 0) & 0x00FF;
  tx_buff.Data[3] = (((int16_t)(linear * 1000)) >> 8) & 0x00FF;
  tx_buff.Data[4] = (((int16_t)(rad_to_angle(radian) * 100)) >> 0) & 0x00FF;
  tx_buff.Data[5] = (((int16_t)(rad_to_angle(radian) * 100)) >> 8) & 0x00FF;
  tx_buff.Data[6] = 0x00;
  tx_buff.Data[7] = 0x00;

  canTransmit(&tx_buff, 1);
}

void MtCanControl::pkgSetLamp(bool enable)
{
  VCI_CAN_OBJ tx_buff;

  tx_buff.ID = 0x001;
  tx_buff.RemoteFlag = 0;
  tx_buff.ExternFlag = 0;
  tx_buff.SendType = 0;
  tx_buff.DataLen = 8;

  tx_buff.Data[0] = 0x01;
  tx_buff.Data[1] = 0x02;
  tx_buff.Data[2] = enable;
  tx_buff.Data[3] = 0x00;
  tx_buff.Data[4] = 0x00;
  tx_buff.Data[5] = 0x00;
  tx_buff.Data[6] = 0x00;
  tx_buff.Data[7] = 0x00;

  canTransmit(&tx_buff, 1);
}

void MtCanControl::pkgSetStop(bool enable)
{
  VCI_CAN_OBJ tx_buff;

  tx_buff.ID = 0x001;
  tx_buff.RemoteFlag = 0;
  tx_buff.ExternFlag = 0;
  tx_buff.SendType = 0;
  tx_buff.DataLen = 8;

  tx_buff.Data[0] = 0x01;
  tx_buff.Data[1] = 0x0F;
  tx_buff.Data[2] = enable;
  tx_buff.Data[3] = 0x00;
  tx_buff.Data[4] = 0x00;
  tx_buff.Data[5] = 0x00;
  tx_buff.Data[6] = 0x00;
  tx_buff.Data[7] = 0x00;

  canTransmit(&tx_buff, 1);
}

void MtCanControl::pkgCollisionClean(void)
{
  VCI_CAN_OBJ tx_buff;

  tx_buff.ID = 0x001;
  tx_buff.RemoteFlag = 0;
  tx_buff.ExternFlag = 0;
  tx_buff.SendType = 0;
  tx_buff.DataLen = 8;

  tx_buff.Data[0] = 0x01;
  tx_buff.Data[1] = 0x20;
  tx_buff.Data[2] = 0x01;
  tx_buff.Data[3] = 0x00;
  tx_buff.Data[4] = 0x00;
  tx_buff.Data[5] = 0x00;
  tx_buff.Data[6] = 0x00;
  tx_buff.Data[7] = 0x00;

  canTransmit(&tx_buff, 1);
}

void MtCanControl::pkgFaultClean(void)
{
  VCI_CAN_OBJ tx_buff;

  tx_buff.ID = 0x001;
  tx_buff.RemoteFlag = 0;
  tx_buff.ExternFlag = 0;
  tx_buff.SendType = 0;
  tx_buff.DataLen = 8;

  tx_buff.Data[0] = 0x01;
  tx_buff.Data[1] = 0x21;
  tx_buff.Data[2] = 0x01;
  tx_buff.Data[3] = 0x00;
  tx_buff.Data[4] = 0x00;
  tx_buff.Data[5] = 0x00;
  tx_buff.Data[6] = 0x00;
  tx_buff.Data[7] = 0x00;

  canTransmit(&tx_buff, 1);
}

void MtCanControl::pkgLoopInit(void)
{
  pkg_.step = 0;

  /* get once */

  //

  /* upload */

  //

  /* loop get */

  //

  /* not use */

  pkg_.do_nothing.setOnce(true);
  pkg_.do_nothing.setTimeout(1000);
  pkg_.do_nothing.flagClean();

}

void MtCanControl::pkgLoopReset(void)
{
  pkg_.step = 0;

  //

  //

  //


  pkg_.do_nothing.flagClean();
}

void MtCanControl::pkgGetLoop(void)
{
  if(step_.finish() != true) {return;}

  PkgGetCode code = PkgGetCode::wait;

  for(size_t step_loop = 0; step_loop < pkg_.max_num; step_loop++)
  {
    /* get once */

    //

    /* upload */

    //

    /* loop get */

    //

    /* not use */

    if(pkg_.step == (pkg_.max_num + 1))
    {
      code = pkgGetCheck(pkg_.do_nothing, pkg_.step);
      if(code == PkgGetCode::send)    {/* do nothing */}
      if(code == PkgGetCode::send)    {/* logs_info("try do sth."); */ break;}
      // if(code == PkgGetCode::get)     {logs_info("get sth success."); break;}
      if(code == PkgGetCode::timeout) {logs_error("get sth timeout."); break;}
    }

    if(code == PkgGetCode::get) {break;}
    if(code == PkgGetCode::wait) {break;}
    if(code == PkgGetCode::skip) {continue;}
  }

  if(pkg_.step == pkg_.max_num)
  {
    pkg_.step = 0;
  }
}

PkgGetCode MtCanControl::pkgGetCheck(PkgGet &pkg, uint32_t &step)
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
