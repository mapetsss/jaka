#include <gtest/gtest.h>
#include <limits>

#include "massage_motion/compliance_validation.hpp"

namespace massage_motion
{
namespace
{

ComplianceRequest valid_request()
{
    ComplianceRequest request;
    request.request_id = "compliance_validation";
    request.enabled_axes[2] = true;
    request.max_absolute_wrench[2] = 5.0;
    request.max_joint_displacement = 0.05;
    request.max_linear_displacement = 0.02;
    request.timeout = 3.0;
    return request;
}

TEST(ComplianceValidation, AcceptsBoundedSingleAxisRequest)
{
    const auto result = validate_compliance_request(valid_request());
    EXPECT_TRUE(result.valid);
    EXPECT_EQ(result.error, ComplianceError::kNone);
}

TEST(ComplianceValidation, RejectsRequestWithoutEnabledAxis)
{
    auto request = valid_request();
    request.enabled_axes.fill(false);

    const auto result = validate_compliance_request(request);
    EXPECT_FALSE(result.valid);
    EXPECT_EQ(result.error, ComplianceError::kInvalidRequest);
}

TEST(ComplianceValidation, RejectsMissingEnabledAxisWrenchLimit)
{
    auto request = valid_request();
    request.max_absolute_wrench[2] = 0.0;

    const auto result = validate_compliance_request(request);
    EXPECT_FALSE(result.valid);
    EXPECT_EQ(result.error, ComplianceError::kInvalidRequest);
}

TEST(ComplianceValidation, RejectsTargetAboveLimit)
{
    auto request = valid_request();
    request.target_wrench[2] = 6.0;

    const auto result = validate_compliance_request(request);
    EXPECT_FALSE(result.valid);
    EXPECT_EQ(result.error, ComplianceError::kInvalidRequest);
}

TEST(ComplianceValidation, RejectsNonPositiveMotionLimitsAndTimeout)
{
    auto request = valid_request();
    request.max_joint_displacement = 0.0;
    EXPECT_FALSE(validate_compliance_request(request).valid);

    request = valid_request();
    request.max_linear_displacement = 0.0;
    EXPECT_FALSE(validate_compliance_request(request).valid);

    request = valid_request();
    request.timeout = 0.0;
    EXPECT_FALSE(validate_compliance_request(request).valid);
}

}  // namespace
}  // namespace massage_motion

namespace
{
massage_motion::ComplianceRequest strict_request()
{
  massage_motion::ComplianceRequest request;
  request.request_id = "strict_release";
  request.enabled_axes[2] = true;
  request.target_wrench[2] = -2.0;
  request.max_absolute_wrench.fill(5.0);
  request.max_joint_displacement = 0.05;
  request.max_linear_displacement = 0.02;
  request.timeout = 10.0;
  request.require_release_confirmation = true;
  request.mode_switch_confirmed = request.sensor_frame_confirmed = true;
  request.expected_tool_id = 0;
  request.surface_uncertainty = 0.001;
  request.minimum_release_clearance = 0.005;
  request.maximum_press_depth = 0.002;
  request.maximum_lateral_displacement = 0.005;
  request.maximum_release_distance = 0.012;
  request.release_speed = 0.008;
  request.release_acceleration = 0.06;
  request.release_force_threshold = 0.5;
  request.release_torque_threshold = 0.1;
  request.release_confirmation_duration = 0.2;
  request.release_timeout = 5.0;
  request.feedback_timeout = 0.15;
  request.compressive_force_sign = 1;
  request.maximum_sensor_wrench.fill(10.0);
  return request;
}
}

TEST(ComplianceValidation, StrictBoundsAndOrdinaryRequestAreDistinct)
{
  auto request = strict_request();
  EXPECT_TRUE(massage_motion::validate_compliance_request(request).valid);
  request.release_speed = 0.0;
  EXPECT_NE(massage_motion::validate_compliance_request(request).message.find("release_speed"), std::string::npos);
  request.require_release_confirmation = false;
  EXPECT_TRUE(massage_motion::validate_compliance_request(request).valid);
}

TEST(ComplianceValidation, StrictGeometryTimingAndConfirmationFailuresAreSpecific)
{
  auto request = strict_request();
  request.minimum_release_clearance = request.surface_uncertainty;
  EXPECT_NE(massage_motion::validate_compliance_request(request).message.find("required>surface_uncertainty"), std::string::npos);
  request = strict_request();
  request.release_confirmation_duration = request.release_timeout;
  EXPECT_NE(massage_motion::validate_compliance_request(request).message.find("required<release_timeout"), std::string::npos);
  request = strict_request();
  request.mode_switch_confirmed = false;
  EXPECT_NE(massage_motion::validate_compliance_request(request).message.find("mode_switch_confirmed"), std::string::npos);
  request = strict_request();
  request.compressive_force_sign = 0;
  EXPECT_FALSE(massage_motion::validate_compliance_request(request).valid);
}

TEST(ComplianceValidation, EveryStrictNumericFieldRejectsNanAndZero)
{
  using Request = massage_motion::ComplianceRequest;
  for (auto field : {&Request::minimum_release_clearance, &Request::maximum_press_depth,
      &Request::maximum_lateral_displacement, &Request::maximum_release_distance,
      &Request::release_speed, &Request::release_acceleration, &Request::release_force_threshold,
      &Request::release_torque_threshold, &Request::release_confirmation_duration,
      &Request::release_timeout, &Request::feedback_timeout}) {
    auto request = strict_request();
    request.*field = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(massage_motion::validate_compliance_request(request).valid);
    request.*field = 0;
    EXPECT_FALSE(massage_motion::validate_compliance_request(request).valid);
  }
  auto request = strict_request();
  request.surface_position[1] = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(massage_motion::validate_compliance_request(request).valid);
  request = strict_request();
  request.maximum_sensor_wrench[4] = 0;
  EXPECT_FALSE(massage_motion::validate_compliance_request(request).valid);
}

TEST(ComplianceValidation, CommissioningRetainsCombinedSurfaceAndTcpBudgetWithoutBusinessEvidence)
{
  auto r=strict_request();r.mode_switch_confirmed=false;
  r.max_joint_displacement=.04;r.max_linear_displacement=.01;
  r.maximum_lateral_displacement=.001;r.release_confirmation_duration=.3;
  r.surface_uncertainty=.001+.0002;
  r.feedback_timeout=.200;
  for(std::size_t i=0;i<6;++i)
    r.max_absolute_wrench[i]=r.maximum_sensor_wrench[i]=i<3?5:1;
  EXPECT_TRUE(massage_motion::validate_force_commissioning_request(r).valid);
  EXPECT_FALSE(r.mode_switch_confirmed);
  r.feedback_timeout=.200000001;
  EXPECT_FALSE(massage_motion::validate_force_commissioning_request(r).valid);
  r.feedback_timeout=.200;
  EXPECT_FALSE(massage_motion::validate_compliance_request(r).valid);
  r.surface_uncertainty=.00121;
  EXPECT_FALSE(massage_motion::validate_force_commissioning_request(r).valid);
}
