errno_t JAKAZuRobot::get_robot_status(RobotStatus *value)
{
  using Function = errno_t (*)(JAKAZuRobot *, RobotStatus *);
  const auto original = reinterpret_cast<Function>(functions[0]);
  if (!original)
    fail_closed();
  if (inside)
    return original(this, value);
  const int entry_errno = errno;
  Guard guard;
  Record r{};
  r.api = 0;
  r.object = reinterpret_cast<uint64_t>(this);

  enter(r);
  try
  {
    errno = entry_errno;
    const int result = original(this, value);
    const int result_errno = errno;
    r.end = now_ns();
    r.ret = result;
    if (result == 0 && value)
    {
      r.valid = 1;
      r.i[0] = value->errcode;
      r.i[1] = value->powered_on;
      r.i[2] = value->enabled;
      r.i[3] = value->protective_stop;
      r.i[4] = value->emergency_stop;
      r.i[5] = value->on_soft_limit;
      r.i[6] = value->drag_status;
    }
    r.kind = 2;
    publish(r);
    errno = result_errno;
    return result;
  }
  catch (...)
  {
    const int exception_errno = errno;
    r.end = now_ns();
    r.kind = 3;
    publish(r);
    errno = exception_errno;
    throw;
  }
}

errno_t JAKAZuRobot::get_motion_status(MotionStatus *value)
{
  using Function = errno_t (*)(JAKAZuRobot *, MotionStatus *);
  const auto original = reinterpret_cast<Function>(functions[1]);
  if (!original)
    fail_closed();
  if (inside)
    return original(this, value);
  const int entry_errno = errno;
  Guard guard;
  Record r{};
  r.api = 1;
  r.object = reinterpret_cast<uint64_t>(this);

  enter(r);
  try
  {
    errno = entry_errno;
    const int result = original(this, value);
    const int result_errno = errno;
    r.end = now_ns();
    r.ret = result;
    if (result == 0 && value)
    {
      r.valid = 1;
      r.i[0] = value->isOnLimit;
      r.i[1] = value->isInEstop;
      r.i[2] = value->isInCollision;
      r.i[3] = value->paused;
      r.i[4] = value->inpos;
      r.i[5] = value->queue;
      r.i[6] = value->active_queue;
      copy_motion_bytes(r, value);
    }
    r.kind = 2;
    publish(r);
    errno = result_errno;
    return result;
  }
  catch (...)
  {
    const int exception_errno = errno;
    r.end = now_ns();
    r.kind = 3;
    publish(r);
    errno = exception_errno;
    throw;
  }
}

errno_t JAKAZuRobot::get_program_state(ProgramState *value)
{
  using Function = errno_t (*)(JAKAZuRobot *, ProgramState *);
  const auto original = reinterpret_cast<Function>(functions[2]);
  if (!original)
    fail_closed();
  if (inside)
    return original(this, value);
  const int entry_errno = errno;
  Guard guard;
  Record r{};
  r.api = 2;
  r.object = reinterpret_cast<uint64_t>(this);

  enter(r);
  try
  {
    errno = entry_errno;
    const int result = original(this, value);
    const int result_errno = errno;
    r.end = now_ns();
    r.ret = result;
    if (result == 0 && value)
    {
      r.valid = 1;
      r.i[0] = *value;
    }
    r.kind = 2;
    publish(r);
    errno = result_errno;
    return result;
  }
  catch (...)
  {
    const int exception_errno = errno;
    r.end = now_ns();
    r.kind = 3;
    publish(r);
    errno = exception_errno;
    throw;
  }
}

errno_t JAKAZuRobot::get_tcp_position(CartesianPose *value)
{
  using Function = errno_t (*)(JAKAZuRobot *, CartesianPose *);
  const auto original = reinterpret_cast<Function>(functions[3]);
  if (!original)
    fail_closed();
  if (inside)
    return original(this, value);
  const int entry_errno = errno;
  Guard guard;
  Record r{};
  r.api = 3;
  r.object = reinterpret_cast<uint64_t>(this);

  enter(r);
  try
  {
    errno = entry_errno;
    const int result = original(this, value);
    const int result_errno = errno;
    r.end = now_ns();
    r.ret = result;
    if (result == 0 && value)
    {
      r.valid = 1;
      copy_pose(r, value);
    }
    r.kind = 2;
    publish(r);
    errno = result_errno;
    return result;
  }
  catch (...)
  {
    const int exception_errno = errno;
    r.end = now_ns();
    r.kind = 3;
    publish(r);
    errno = exception_errno;
    throw;
  }
}

errno_t JAKAZuRobot::get_joint_position(JointValue *value)
{
  using Function = errno_t (*)(JAKAZuRobot *, JointValue *);
  const auto original = reinterpret_cast<Function>(functions[4]);
  if (!original)
    fail_closed();
  if (inside)
    return original(this, value);
  const int entry_errno = errno;
  Guard guard;
  Record r{};
  r.api = 4;
  r.object = reinterpret_cast<uint64_t>(this);

  enter(r);
  try
  {
    errno = entry_errno;
    const int result = original(this, value);
    const int result_errno = errno;
    r.end = now_ns();
    r.ret = result;
    if (result == 0 && value)
    {
      r.valid = 1;
      memcpy(r.d, value->jVal, sizeof(r.d));
    }
    r.kind = 2;
    publish(r);
    errno = result_errno;
    return result;
  }
  catch (...)
  {
    const int exception_errno = errno;
    r.end = now_ns();
    r.kind = 3;
    publish(r);
    errno = exception_errno;
    throw;
  }
}

errno_t JAKAZuRobot::get_tool_id(int *value)
{
  using Function = errno_t (*)(JAKAZuRobot *, int *);
  const auto original = reinterpret_cast<Function>(functions[5]);
  if (!original)
    fail_closed();
  if (inside)
    return original(this, value);
  const int entry_errno = errno;
  Guard guard;
  Record r{};
  r.api = 5;
  r.object = reinterpret_cast<uint64_t>(this);

  enter(r);
  try
  {
    errno = entry_errno;
    const int result = original(this, value);
    const int result_errno = errno;
    r.end = now_ns();
    r.ret = result;
    if (result == 0 && value)
    {
      r.valid = 1;
      r.i[0] = *value;
    }
    r.kind = 2;
    publish(r);
    errno = result_errno;
    return result;
  }
  catch (...)
  {
    const int exception_errno = errno;
    r.end = now_ns();
    r.kind = 3;
    publish(r);
    errno = exception_errno;
    throw;
  }
}

errno_t JAKAZuRobot::get_tool_data(int id, CartesianPose *value)
{
  using Function = errno_t (*)(JAKAZuRobot *, int, CartesianPose *);
  const auto original = reinterpret_cast<Function>(functions[6]);
  if (!original)
    fail_closed();
  if (inside)
    return original(this, id, value);
  const int entry_errno = errno;
  Guard guard;
  Record r{};
  r.api = 6;
  r.object = reinterpret_cast<uint64_t>(this);
  r.i[8] = id;
  enter(r);
  try
  {
    errno = entry_errno;
    const int result = original(this, id, value);
    const int result_errno = errno;
    r.end = now_ns();
    r.ret = result;
    if (result == 0 && value)
    {
      r.valid = 1;
      copy_pose(r, value);
    }
    r.kind = 2;
    publish(r);
    errno = result_errno;
    return result;
  }
  catch (...)
  {
    const int exception_errno = errno;
    r.end = now_ns();
    r.kind = 3;
    publish(r);
    errno = exception_errno;
    throw;
  }
}

errno_t JAKAZuRobot::get_user_frame_id(int *value)
{
  using Function = errno_t (*)(JAKAZuRobot *, int *);
  const auto original = reinterpret_cast<Function>(functions[7]);
  if (!original)
    fail_closed();
  if (inside)
    return original(this, value);
  const int entry_errno = errno;
  Guard guard;
  Record r{};
  r.api = 7;
  r.object = reinterpret_cast<uint64_t>(this);

  enter(r);
  try
  {
    errno = entry_errno;
    const int result = original(this, value);
    const int result_errno = errno;
    r.end = now_ns();
    r.ret = result;
    if (result == 0 && value)
    {
      r.valid = 1;
      r.i[0] = *value;
    }
    r.kind = 2;
    publish(r);
    errno = result_errno;
    return result;
  }
  catch (...)
  {
    const int exception_errno = errno;
    r.end = now_ns();
    r.kind = 3;
    publish(r);
    errno = exception_errno;
    throw;
  }
}

errno_t JAKAZuRobot::get_ft_ctrl_mode(BOOL *value)
{
  using Function = errno_t (*)(JAKAZuRobot *, BOOL *);
  const auto original = reinterpret_cast<Function>(functions[8]);
  if (!original)
    fail_closed();
  if (inside)
    return original(this, value);
  const int entry_errno = errno;
  Guard guard;
  Record r{};
  r.api = 8;
  r.object = reinterpret_cast<uint64_t>(this);

  enter(r);
  try
  {
    errno = entry_errno;
    const int result = original(this, value);
    const int result_errno = errno;
    r.end = now_ns();
    r.ret = result;
    if (result == 0 && value)
    {
      r.valid = 1;
      r.i[0] = *value;
    }
    r.kind = 2;
    publish(r);
    errno = result_errno;
    return result;
  }
  catch (...)
  {
    const int exception_errno = errno;
    r.end = now_ns();
    r.kind = 3;
    publish(r);
    errno = exception_errno;
    throw;
  }
}

errno_t JAKAZuRobot::is_in_servomove(BOOL *value)
{
  using Function = errno_t (*)(JAKAZuRobot *, BOOL *);
  const auto original = reinterpret_cast<Function>(functions[9]);
  if (!original)
    fail_closed();
  if (inside)
    return original(this, value);
  const int entry_errno = errno;
  Guard guard;
  Record r{};
  r.api = 9;
  r.object = reinterpret_cast<uint64_t>(this);

  enter(r);
  try
  {
    errno = entry_errno;
    const int result = original(this, value);
    const int result_errno = errno;
    r.end = now_ns();
    r.ret = result;
    if (result == 0 && value)
    {
      r.valid = 1;
      r.i[0] = *value;
    }
    r.kind = 2;
    publish(r);
    errno = result_errno;
    return result;
  }
  catch (...)
  {
    const int exception_errno = errno;
    r.end = now_ns();
    r.kind = 3;
    publish(r);
    errno = exception_errno;
    throw;
  }
}

errno_t JAKAZuRobot::get_ft_ctrl_frame(FTFrameType *value)
{
  using Function = errno_t (*)(JAKAZuRobot *, FTFrameType *);
  const auto original = reinterpret_cast<Function>(functions[10]);
  if (!original)
    fail_closed();
  if (inside)
    return original(this, value);
  const int entry_errno = errno;
  Guard guard;
  Record r{};
  r.api = 10;
  r.object = reinterpret_cast<uint64_t>(this);

  enter(r);
  try
  {
    errno = entry_errno;
    const int result = original(this, value);
    const int result_errno = errno;
    r.end = now_ns();
    r.ret = result;
    if (result == 0 && value)
    {
      r.valid = 1;
      r.i[0] = *value;
    }
    r.kind = 2;
    publish(r);
    errno = result_errno;
    return result;
  }
  catch (...)
  {
    const int exception_errno = errno;
    r.end = now_ns();
    r.kind = 3;
    publish(r);
    errno = exception_errno;
    throw;
  }
}

errno_t JAKAZuRobot::get_torque_ref_point(int *value)
{
  using Function = errno_t (*)(JAKAZuRobot *, int *);
  const auto original = reinterpret_cast<Function>(functions[11]);
  if (!original)
    fail_closed();
  if (inside)
    return original(this, value);
  const int entry_errno = errno;
  Guard guard;
  Record r{};
  r.api = 11;
  r.object = reinterpret_cast<uint64_t>(this);

  enter(r);
  try
  {
    errno = entry_errno;
    const int result = original(this, value);
    const int result_errno = errno;
    r.end = now_ns();
    r.ret = result;
    if (result == 0 && value)
    {
      r.valid = 1;
      r.i[0] = *value;
    }
    r.kind = 2;
    publish(r);
    errno = result_errno;
    return result;
  }
  catch (...)
  {
    const int exception_errno = errno;
    r.end = now_ns();
    r.kind = 3;
    publish(r);
    errno = exception_errno;
    throw;
  }
}

errno_t JAKAZuRobot::get_torque_sensor_data(int type, TorqSensorData *value)
{
  using Function = errno_t (*)(JAKAZuRobot *, int, TorqSensorData *);
  const auto original = reinterpret_cast<Function>(functions[12]);
  if (!original)
    fail_closed();
  if (inside)
    return original(this, type, value);
  const int entry_errno = errno;
  Guard guard;
  Record r{};
  r.api = 12;
  r.object = reinterpret_cast<uint64_t>(this);
  r.i[8] = type;
  enter(r);
  try
  {
    errno = entry_errno;
    const int result = original(this, type, value);
    const int result_errno = errno;
    r.end = now_ns();
    r.ret = result;
    if (result == 0 && value)
    {
      r.valid = 1;
      r.i[0] = value->status;
      r.i[1] = value->errorCode;
      memcpy(r.d, &value->data, sizeof(r.d));
    }
    r.kind = 2;
    publish(r);
    errno = result_errno;
    return result;
  }
  catch (...)
  {
    const int exception_errno = errno;
    r.end = now_ns();
    r.kind = 3;
    publish(r);
    errno = exception_errno;
    throw;
  }
}

errno_t JAKAZuRobot::servo_p(const CartesianPose *value, MoveMode mode, unsigned int step_num)
{
  using Function = errno_t (*)(JAKAZuRobot *, const CartesianPose *, MoveMode, unsigned int);
  const auto original = reinterpret_cast<Function>(functions[13]);
  if (!original)
    fail_closed();
  if (inside)
    return original(this, value, mode, step_num);
  const int entry_errno = errno;
  Guard guard;
  Record r{};
  r.api = 13;
  r.object = reinterpret_cast<uint64_t>(this);
  if (value) copy_pose(r, value); r.i[8] = mode; r.i[9] = step_num;
  enter(r);
  try
  {
    errno = entry_errno;
    const int result = original(this, value, mode, step_num);
    const int result_errno = errno;
    r.end = now_ns();
    r.ret = result;
    if (result == 0 && value)
    {
      r.valid = 1;

    }
    r.kind = 2;
    publish(r);
    errno = result_errno;
    return result;
  }
  catch (...)
  {
    const int exception_errno = errno;
    r.end = now_ns();
    r.kind = 3;
    publish(r);
    errno = exception_errno;
    throw;
  }
}
