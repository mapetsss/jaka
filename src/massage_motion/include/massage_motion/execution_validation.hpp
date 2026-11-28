#ifndef EXECUTION_VALIDATION_HPP_
#define EXECUTION_VALIDATION_HPP_


#include "massage_motion/execution_types.hpp"

namespace massage_motion
{

// 静态检查关节名、维度、有限数及非负非递减时间；允许零时长静止轨迹。
// 不访问 ROS，也不代替后端的实时起点、运动语义和硬件门禁。
ExecutionValidationResult validate_execution_request(
    const ExecutionRequest & request);

} // namespace massage_motion
#endif // EXECUTION_VALIDATION_HPP_
