#include <gtest/gtest.h>
#include <srdfdom/model.h>
#include <urdf_parser/urdf_parser.h>
#include "massage_task/real_technique_model_frame.hpp"

namespace
{
std::shared_ptr<moveit::core::RobotModel> model(
    const std::string &xyz="0 0 0",const std::string &rpy="0 0 0",
    const std::string &kind="fixed",const std::string &base="Link_00")
{
  const auto xml="<robot name='frame_test'><link name='world'/><link name='"+base+
    "'/><joint name='base' type='"+kind+"'><parent link='world'/><child link='"+base+
    "'/><origin xyz='"+xyz+"' rpy='"+rpy+"'/><axis xyz='0 0 1'/></joint></robot>";
  const auto urdf=urdf::parseURDF(xml);
  if(!urdf)throw std::runtime_error("invalid test URDF");
  auto srdf=std::make_shared<srdf::Model>();
  if(!srdf->initString(*urdf,"<robot name='frame_test'/>"))
    throw std::runtime_error("invalid test SRDF");
  return std::make_shared<moveit::core::RobotModel>(urdf,srdf);
}
}
TEST(RealTechniqueModelFrame, FixedIdentityWorldBaseIsDerivedWithoutAnOperatorFlag)
{EXPECT_TRUE(massage_task::realtech::base_frame_model_error(*model()).empty());}
TEST(RealTechniqueModelFrame, ShiftedBaseCannotUseWorldCoordinatesAsRobotBase)
{EXPECT_FALSE(massage_task::realtech::base_frame_model_error(*model("0.1 0 0")).empty());}
TEST(RealTechniqueModelFrame, RotatedBaseCannotUseWorldDirectionsAsRobotAxes)
{EXPECT_FALSE(massage_task::realtech::base_frame_model_error(*model("0 0 0","0 0 1.5707963267948966")).empty());}
TEST(RealTechniqueModelFrame, MovableBaseIsRejectedEvenAtItsIdentityPose)
{EXPECT_FALSE(massage_task::realtech::base_frame_model_error(*model("0 0 0","0 0 0","continuous")).empty());}
TEST(RealTechniqueModelFrame, MissingRobotBaseCannotBeAssumedConfirmed)
{EXPECT_FALSE(massage_task::realtech::base_frame_model_error(*model("0 0 0","0 0 0","fixed","other_base")).empty());}
