#include "current_technique_test_support.hpp"
#include "massage_task/current_native_backend.hpp"
#include <gtest/gtest.h>

namespace
{
class Force final : public massage_motion::IComplianceController
{
public:
  massage_motion::ComplianceCapabilities capabilities() const override
  {
    return {false, true};
  }
  massage_motion::ComplianceOperationResult
  start(const massage_motion::ComplianceRequest &) override
  {
    ++starts;
    return {};
  }
  massage_motion::ComplianceOperationResult stop() override
  {
    ++stops;
    return {};
  }
  massage_motion::ComplianceFeedback feedback() const override
  {
    return massage_motion::ComplianceFeedback();
  }
  massage_motion::ComplianceStatus status() const override
  {
    return massage_motion::ComplianceStatus::kIdle;
  }
  int starts{0}, stops{0};
};
class Contact final : public massage_task::IContactMotionExecutor
{
public:
  massage_task::ContactMotionResult
  execute(const massage_motion::PlanResult &,
          const std::function<massage_task::ContactMotionDecision()> &,
          std::shared_ptr<massage_task::ContactMotionContinuation>) override
  {
    ++calls;
    return {};
  }
  massage_motion::ExecutionResponsibility execution_responsibility() const override
  {
    return massage_motion::ExecutionResponsibility::None;
  }
  void cancel() override {}
  int calls{0};
};
class Scene final : public massage_task::IContactSceneManager
{
public:
  bool prepare() override
  {
    return true;
  }
  bool allow_tool_contact(bool) override
  {
    return true;
  }
  bool restore() override
  {
    return true;
  }
};
} // namespace

TEST(NativeCurrentBackend, ValidNativeDependenciesDoNotUnconditionallyRejectAllTechniques)
{
  flow_test::Rig rig;
  auto force = std::make_shared<Force>();
  auto contact = std::make_shared<Contact>();
  massage_task::NativeCurrentTechniqueBackend backend(
      force, std::make_shared<flow_test::Rig::Planner>(rig), contact,
      std::make_shared<flow_test::Rig::Executor>(rig), std::make_shared<Scene>(),
      [&] { return rig.observe(); });
  for (auto type :
       {massage_motion::TechniquePathType::kPush,
        massage_motion::TechniquePathType::kKnead})
    EXPECT_TRUE(backend
                    .preflight(current_test::request(type), current_test::config(),
                               massage_task::CurrentTechniquePlan())
                    .empty());
  EXPECT_EQ(force->starts, 0);
  EXPECT_EQ(contact->calls, 0); // 预检无SDK/运动/力模式副作用。
}

TEST(NativeCurrentBackend, MissingDependenciesAndUnsupportedForceAxisAreSpecific)
{
  massage_task::NativeCurrentTechniqueBackend missing(nullptr, nullptr, nullptr, nullptr, nullptr,
                                                      {});
  EXPECT_NE(missing
                .preflight(current_test::request(massage_motion::TechniquePathType::kPush),
                           current_test::config(), massage_task::CurrentTechniquePlan())
                .find("依赖"),
            std::string::npos);
  flow_test::Rig rig;
  auto force = std::make_shared<Force>();
  massage_task::NativeCurrentTechniqueBackend backend(
      force, std::make_shared<flow_test::Rig::Planner>(rig), std::make_shared<Contact>(),
      std::make_shared<flow_test::Rig::Executor>(rig), std::make_shared<Scene>(),
      [&] { return rig.observe(); });
  auto config = current_test::config();
  config.normal = {1.0, 0.0, 0.0};
  EXPECT_NE(backend
                .preflight(current_test::request(massage_motion::TechniquePathType::kPush), config,
                           massage_task::CurrentTechniquePlan())
                .find("world +Z"),
            std::string::npos);
  EXPECT_EQ(force->starts, 0);
}

TEST(CurrentTechniqueDefaults, OmittedForceUsesConfiguredValueAndExplicitOverrideIsPreserved)
{
  flow_test::Rig rig;
  current_test::identify(rig);
  auto config = current_test::config();
  config.default_force_n = 1.0; // 离线替身；生产值只从contact_defaults.yaml装配。
  auto backend = std::make_shared<current_test::Backend>(rig);
  massage_task::CurrentTechniqueRunner runner(rig.flow(), config, backend);
  auto request = current_test::request(massage_motion::TechniquePathType::kPress);
  request.force_n = 0.0;
  EXPECT_DOUBLE_EQ(runner.resolve_request(request).force_n, 1.0);
  request.force_n = 2.0;
  EXPECT_DOUBLE_EQ(runner.resolve_request(request).force_n, 2.0);
  request.force_n = -1.0;
  EXPECT_DOUBLE_EQ(runner.resolve_request(request).force_n, -1.0);
}
