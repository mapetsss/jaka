#include "gtest/gtest.h"
#include "jaka_driver/sdk_diagnostic.hpp"

TEST(SdkDiagnostic, OfficialCodesUseBundledSdkDefinitions)
{
  EXPECT_STREQ(jaka_driver::official_sdk_error(ERR_INVALID_PARAMETER).symbol, "ERR_INVALID_PARAMETER");
  EXPECT_STREQ(jaka_driver::official_sdk_error(ERR_INVALID_PARAMETER).meaning, "invalid parameter");
  EXPECT_STREQ(jaka_driver::official_sdk_error(ERR_PROTECTIVE_STOP).symbol, "ERR_PROTECTIVE_STOP");
  EXPECT_STREQ(jaka_driver::official_sdk_error(10004).symbol, "GRPC_DEADLINE_EXCEEDED");
  EXPECT_STREQ(jaka_driver::official_sdk_error(10016).symbol, "GRPC_UNAUTHENTICATED");
  EXPECT_STREQ(jaka_driver::official_sdk_error(987654).symbol, "UNMAPPED");
}

TEST(SdkDiagnostic, DiagnosticWrapperPreservesReturnValueAndSingleEvaluation)
{
  int calls = 0;
  auto invoke = [&] {++calls; return ERR_INVALID_PARAMETER;};
  EXPECT_EQ(JAKA_SDK_CALL(rclcpp::get_logger("sdk_diagnostic_test"), "request_1", invoke()), ERR_INVALID_PARAMETER);
  EXPECT_EQ(calls, 1);
}
