errno_t JAKAZuRobot::get_robot_status(RobotStatus *value)
{
   if (getenv("FAKE_RECURSE")) { int nested{}; get_tool_id(&nested); }
  const int result = behavior(0);
  if (value)
  {
    *value = {};
    value->errcode = -17; value->powered_on = 1; value->enabled = 0; value->on_soft_limit = 2;
  }
  errno = EAGAIN;
  return result;
}

errno_t JAKAZuRobot::get_motion_status(MotionStatus *value)
{
  
  const int result = behavior(1);
  if (value && !(result != 0 && getenv("FAKE_MOTION_NO_WRITE")))
  {
    *value = {};
    fill_motion(value);
  }
  errno = EAGAIN;
  return result;
}

errno_t JAKAZuRobot::get_program_state(ProgramState *value)
{
  
  const int result = behavior(2);
  if (value)
  {
    *value = {};
    
  }
  errno = EAGAIN;
  return result;
}

errno_t JAKAZuRobot::get_tcp_position(CartesianPose *value)
{
  
  const int result = behavior(3);
  if (value)
  {
    *value = {};
    
  }
  errno = EAGAIN;
  return result;
}

errno_t JAKAZuRobot::get_joint_position(JointValue *value)
{
  
  const int result = behavior(4);
  if (value)
  {
    *value = {};
    
  }
  errno = EAGAIN;
  return result;
}

errno_t JAKAZuRobot::get_tool_id(int *value)
{
  
  const int result = behavior(5);
  if (value)
  {
    *value = {};
    
  }
  errno = EAGAIN;
  return result;
}

errno_t JAKAZuRobot::get_tool_data(int id, CartesianPose *value)
{
  if (id != 17) abort();
  const int result = behavior(6);
  if (value)
  {
    *value = {};
    
  }
  errno = EAGAIN;
  return result;
}

errno_t JAKAZuRobot::get_user_frame_id(int *value)
{
  
  const int result = behavior(7);
  if (value)
  {
    *value = {};
    
  }
  errno = EAGAIN;
  return result;
}

errno_t JAKAZuRobot::get_ft_ctrl_mode(BOOL *value)
{
  
  const int result = behavior(8);
  if (value)
  {
    *value = {};
    
  }
  errno = EAGAIN;
  return result;
}

errno_t JAKAZuRobot::is_in_servomove(BOOL *value)
{
  
  const int result = behavior(9);
  if (value)
  {
    *value = {};
    
  }
  errno = EAGAIN;
  return result;
}

errno_t JAKAZuRobot::get_ft_ctrl_frame(FTFrameType *value)
{
  
  const int result = behavior(10);
  if (value)
  {
    *value = {};
    
  }
  errno = EAGAIN;
  return result;
}

errno_t JAKAZuRobot::get_torque_ref_point(int *value)
{
  
  const int result = behavior(11);
  if (value)
  {
    *value = {};
    
  }
  errno = EAGAIN;
  return result;
}

errno_t JAKAZuRobot::get_torque_sensor_data(int type, TorqSensorData *value)
{
  if (type != 3) abort();
  const int result = behavior(12);
  if (value)
  {
    *value = {};
    
  }
  errno = EAGAIN;
  return result;
}

errno_t JAKAZuRobot::servo_p(const CartesianPose *value, MoveMode mode, unsigned int step_num)
{
  
  const int result = behavior(13);
  if (value)
  {
    seen_pose = *value; seen_mode = mode; seen_step = step_num;
    
  }
  errno = EAGAIN;
  return result;
}
