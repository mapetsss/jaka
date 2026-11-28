{ RobotStatus value{}; int ret = robot->get_robot_status(&value); if (ret != expected) abort(); }
{ MotionStatus value{}; int ret = robot->get_motion_status(&value); if (ret != expected) abort(); }
{ ProgramState value{}; int ret = robot->get_program_state(&value); if (ret != expected) abort(); }
{ CartesianPose value{}; int ret = robot->get_tcp_position(&value); if (ret != expected) abort(); }
{ JointValue value{}; int ret = robot->get_joint_position(&value); if (ret != expected) abort(); }
{ int value{}; int ret = robot->get_tool_id(&value); if (ret != expected) abort(); }
{ CartesianPose value{}; int ret = robot->get_tool_data(17, &value); if (ret != expected) abort(); }
{ int value{}; int ret = robot->get_user_frame_id(&value); if (ret != expected) abort(); }
{ BOOL value{}; int ret = robot->get_ft_ctrl_mode(&value); if (ret != expected) abort(); }
{ BOOL value{}; int ret = robot->is_in_servomove(&value); if (ret != expected) abort(); }
{ FTFrameType value{}; int ret = robot->get_ft_ctrl_frame(&value); if (ret != expected) abort(); }
{ int value{}; int ret = robot->get_torque_ref_point(&value); if (ret != expected) abort(); }
{ TorqSensorData value{}; int ret = robot->get_torque_sensor_data(3, &value); if (ret != expected) abort(); }
{ CartesianPose value{}; int ret = robot->servo_p(&value, MoveMode::ABS, 1); if (ret != expected) abort(); }
