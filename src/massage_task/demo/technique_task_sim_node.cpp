/** @file technique_task_sim_node.cpp
 * @brief 正式仿真入口；执行观测和失效注入在 BUILD_TESTING 夹具中装配。
 */
#include "technique_task_sim_runtime.hpp"

int main(int argc, char ** argv)
{
  return massage_task::run_technique_sim_node(argc, argv);
}
