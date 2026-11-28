#include <gtest/gtest.h>
#include <memory>
#include <limits>
#include "massage_motion/planning_budget.hpp"

namespace
{
struct PendingClient
{
  int removed{0};
  template<typename Future> void remove_pending_request(Future &) {++removed;}
};
}

TEST(PlanningBudget, TimeoutRemovesLocalPendingRequest)
{
  auto client = std::make_shared<PendingClient>();
  std::promise<int> promise;
  auto future = promise.get_future();
  massage_motion::PlanningBudget budget(0.001);
  EXPECT_FALSE(budget.wait_for_response(client, future));
  EXPECT_EQ(client->removed, 1);
}

TEST(PlanningBudget, CancellationRemovesPendingAndReadyResponseSurvives)
{
  auto client = std::make_shared<PendingClient>();
  std::promise<int> promise;
  auto future = promise.get_future();
  {
    massage_motion::PlanningReuseScope scope([] {return true;});
    massage_motion::PlanningBudget budget(1.0);
    EXPECT_FALSE(budget.wait_for_response(client, future));
    EXPECT_EQ(client->removed, 1);
  }
  promise.set_value(42);
  massage_motion::PlanningBudget budget(1.0);
  EXPECT_TRUE(budget.wait_for_response(client, future));
  EXPECT_EQ(future.get(), 42);
  EXPECT_EQ(client->removed, 1);
}

TEST(PlanningBudget, ExceptionalWaitAlsoRemovesPending)
{
  auto client = std::make_shared<PendingClient>();
  std::future<int> invalid_future;
  massage_motion::PlanningBudget budget(1.0);
  EXPECT_THROW(budget.wait_for_response(client, invalid_future), std::future_error);
  EXPECT_EQ(client->removed, 1);
}

TEST(PlanningBudget, NestedDeadlineKeepsReuseGenerationAndRestoresParent)
{
  massage_motion::PlanningReuseScope reuse([] {return false;});
  const auto generation = massage_motion::PlanningReuseScope::generation();
  const auto outside = massage_motion::PlanningDeadlineScope::remaining();
  {
    massage_motion::PlanningDeadlineScope outer(1.0);
    EXPECT_LE(massage_motion::PlanningBudget(10.0).remaining(), 1.0);
    {
      massage_motion::PlanningDeadlineScope inner(0.01);
      EXPECT_LE(massage_motion::PlanningBudget(10.0).remaining(), 0.01);
      EXPECT_EQ(massage_motion::PlanningReuseScope::generation(), generation);
    }
    EXPECT_GT(massage_motion::PlanningDeadlineScope::remaining(), 0.1);
    EXPECT_LE(massage_motion::PlanningDeadlineScope::remaining(), 1.0);
  }
  EXPECT_GE(massage_motion::PlanningDeadlineScope::remaining(), outside - 1.0);
}

TEST(PlanningBudget, HugeFiniteDeadlineSaturatesWithoutOverflow)
{
  const auto deadline = massage_motion::detail::steady_deadline(std::numeric_limits<double>::max());
  EXPECT_EQ(deadline, std::chrono::steady_clock::time_point::max());
}
