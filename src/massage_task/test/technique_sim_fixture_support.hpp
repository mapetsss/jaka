#ifndef MASSAGE_TASK__TECHNIQUE_SIM_FIXTURE_SUPPORT_HPP_
#define MASSAGE_TASK__TECHNIQUE_SIM_FIXTURE_SUPPORT_HPP_

// 隔离检查先于 ROS 初始化；inject_suffix 仅在专用后缀夹具中开启。
int run_observed_technique_sim(int argc, char ** argv, bool inject_suffix);

#endif  // MASSAGE_TASK__TECHNIQUE_SIM_FIXTURE_SUPPORT_HPP_
