/**
 * @file plan_reuse.cpp
 * @brief 定义单任务规划缓存及复用判定，比较运动请求和手法路径的规划输入。
 */

#include "massage_task/plan_reuse.hpp"
namespace massage_task {
namespace {
bool same_pose(const geometry_msgs::msg::PoseStamped & a,
  const geometry_msgs::msg::PoseStamped & b) {
  return a.header.frame_id == b.header.frame_id && a.pose == b.pose;
}
}
// 相同几何还包括速度、碰撞策略、周期和保持语义；执行起点/场景由实时检查器核验。
bool same_motion_geometry(const massage_motion::MotionRequest & a,
  const massage_motion::MotionRequest & b) {
  if(a.motion_type!=b.motion_type || a.target.index()!=b.target.index() ||
    a.velocity_scale!=b.velocity_scale || a.acceleration_scale!=b.acceleration_scale ||
    a.avoid_collisions!=b.avoid_collisions) return false;
  using namespace massage_motion;
  if(auto p=std::get_if<JointTarget>(&a.target))
    return p->positions==std::get<JointTarget>(b.target).positions;
  if(auto p=std::get_if<NamedJointTarget>(&a.target))
    return p->name==std::get<NamedJointTarget>(b.target).name;
  if(auto p=std::get_if<PoseTarget>(&a.target))
    return p->linear_hold_duration==std::get<PoseTarget>(b.target).linear_hold_duration &&
      p->linear_cycle_count==std::get<PoseTarget>(b.target).linear_cycle_count &&
      same_pose(p->pose,std::get<PoseTarget>(b.target).pose);
  const auto & x=std::get<CircularTarget>(a.target);
  const auto & y=std::get<CircularTarget>(b.target);
  return x.circle_count == y.circle_count &&
    same_pose(x.goal_pose,y.goal_pose) && same_pose(x.interim_pose,y.interim_pose);
}
bool same_technique_path(const massage_motion::TechniquePath & a,
  const massage_motion::TechniquePath & b) {
  if(a.type!=b.type || a.reference_frame!=b.reference_frame ||
    a.duration!=b.duration || a.nominal_speed!=b.nominal_speed ||
    a.press_hold_duration!=b.press_hold_duration || a.holds.size()!=b.holds.size() ||
    a.points.size()!=b.points.size() || a.knead_circle_points!=b.knead_circle_points ||
    a.knead_profile.has_value()!=b.knead_profile.has_value()) return false;
  if (a.knead_profile && (a.knead_profile->radius_m!=b.knead_profile->radius_m ||
    a.knead_profile->peak_speed_m_s!=b.knead_profile->peak_speed_m_s ||
    a.knead_profile->ramp_duration_s!=b.knead_profile->ramp_duration_s ||
    a.knead_profile->cycles!=b.knead_profile->cycles ||
    a.knead_profile->total_distance_m!=b.knead_profile->total_distance_m ||
    a.knead_profile->total_duration_s!=b.knead_profile->total_duration_s)) return false;
  for(size_t i=0;i<a.holds.size();++i)
    if(a.holds[i].point_index!=b.holds[i].point_index || a.holds[i].duration!=b.holds[i].duration) return false;
  for(size_t i=0;i<a.points.size();++i)
    if(a.points[i].pose!=b.points[i].pose ||
      a.points[i].time_from_start!=b.points[i].time_from_start ||
      a.points[i].tangential_speed_m_s!=b.points[i].tangential_speed_m_s) return false;
  return true;
}
}
