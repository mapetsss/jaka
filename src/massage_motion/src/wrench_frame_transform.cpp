#include "massage_motion/wrench_frame_transform.hpp"
#include "massage_motion/wrench_sample_validation.hpp"

#include <algorithm>
#include <cmath>

#include "Eigen/Geometry"

namespace massage_motion
{

WrenchFrameTransformResult transform_wrench_to_reference(
  const WrenchFrameTransformRequest & request)
{
  WrenchFrameTransformResult result;
  if (auto error = detail::check_wrench_values(request.source_wrench, "source_wrench"); !error.empty()) {
    result.message = error;
    return result;
  }
  const auto & quaternion = request.target_from_source_rotation;
  if (auto error = detail::check_quaternion(quaternion, "target_from_source_rotation"); !error.empty()) {
    result.message = error;
    return result;
  }
  Eigen::Quaterniond rotation(quaternion.w, quaternion.x, quaternion.y, quaternion.z);
  // 公共容差只吸收舍入误差，容差内仍归一化，确保实际应用纯旋转。
  rotation.normalize();
  const Eigen::Vector3d source_origin(
    request.source_origin_in_target.x,
    request.source_origin_in_target.y,
    request.source_origin_in_target.z);
  const Eigen::Vector3d reference_origin(
    request.reference_origin_in_target.x,
    request.reference_origin_in_target.y,
    request.reference_origin_in_target.z);
  if (!source_origin.allFinite() || !reference_origin.allFinite())
  {
    result.message = "源或目标参考点包含非有限数值";
    return result;
  }

  const Eigen::Vector3d source_force(
    request.source_wrench[0], request.source_wrench[1],
    request.source_wrench[2]);
  const Eigen::Vector3d source_torque(
    request.source_wrench[3], request.source_wrench[4],
    request.source_wrench[5]);
  const Eigen::Vector3d target_force = rotation * source_force;
  const Eigen::Vector3d lever_arm = source_origin - reference_origin;
  const Eigen::Vector3d target_torque =
    rotation * source_torque + lever_arm.cross(target_force);
  if (!target_force.allFinite() || !target_torque.allFinite())
  {
    result.message = "六维力变换结果不是有限数值";
    return result;
  }
  result.wrench = {
    target_force.x(), target_force.y(), target_force.z(),
    target_torque.x(), target_torque.y(), target_torque.z()};
  result.valid = true;
  result.message = "六维力已变换到目标坐标轴和参考点";
  return result;
}

}  // namespace massage_motion
