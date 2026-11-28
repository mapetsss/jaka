install(FILES launch/cabinet_system.launch.py launch/real_techniques.launch.py launch/real_ptp_system.launch.py
  launch/real.launch.py launch/move_group_real.launch.py launch/moveit_rviz_real.launch.py
  launch/return_home_real.launch.py DESTINATION share/${PROJECT_NAME}/launch)
install(FILES config/real_ptp.yaml config/driver_feedback.yaml config/cabinet_execution.yaml DESTINATION share/${PROJECT_NAME}/config)
