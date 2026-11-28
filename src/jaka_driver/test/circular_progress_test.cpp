#include <gtest/gtest.h>
#include <cmath>
#include "jaka_driver/circular_progress.hpp"
using jaka_driver::CircularProgress;
namespace
{
constexpr double pi=3.14159265358979323846;
using Point=std::array<double,3>;
Point clockwise(double radius,double angle)
{return {radius*std::cos(angle),-radius*std::sin(angle),0};}
CircularProgress circle(double radius=1,double count=1)
{return {clockwise(radius,0),clockwise(radius,2*pi/3),clockwise(radius,4*pi/3),count,1,.5,.001};}
}
TEST(CircularProgress, StationaryQueueActivityCannotProveFullCircle)
{
  auto c=circle();
  for(int i=1;i<20;++i)EXPECT_TRUE(c.observe(clockwise(1,0),i*.01).empty());
  EXPECT_FALSE(c.complete());
}
TEST(CircularProgress, ClockwiseObservedPathCompletesExactRequestedCircleCount)
{
  auto c=circle(1,2);
  for(int i=1;i<=32;++i)
  {EXPECT_TRUE(c.observe(clockwise(1,2*pi*i/16),i*.01).empty());if(i<32)EXPECT_FALSE(c.complete());}
  EXPECT_TRUE(c.complete());EXPECT_NEAR(c.angle_rad(),4*pi,1e-12);
}
TEST(CircularProgress, PartialPathReturningToStartDoesNotComplete)
{
  auto c=circle();
  EXPECT_TRUE(c.observe(clockwise(1,pi/3),.01).empty());
  EXPECT_TRUE(c.observe(clockwise(1,2*pi/3),.02).empty());
  EXPECT_FALSE(c.observe(clockwise(1,pi/3),.03).empty());
  EXPECT_FALSE(c.observe(clockwise(1,0),.04).empty());
  EXPECT_FALSE(c.complete());
}
TEST(CircularProgress, UnobservableSampleGapCannotInventARevolution)
{
  auto c=circle();
  EXPECT_FALSE(c.observe(clockwise(1,0),4).empty());EXPECT_FALSE(c.complete());
}
TEST(CircularProgress, TinyRadiusRetainsObservedDirectionWithoutAnArbitraryRadiusFloor)
{
  auto c=circle(.01);
  for(int i=1;i<=16;++i)EXPECT_TRUE(c.observe(clockwise(.01,2*pi*i/16),i*.001).empty());
  EXPECT_TRUE(c.complete());
}
TEST(CircularProgress, DegenerateCircleIsRejectedBeforeSubmission)
{
  EXPECT_THROW((CircularProgress({0,0,0},{1,0,0},{2,0,0},1,1,.5,.001)),std::invalid_argument);
}
TEST(CircularProgress, FullWindingAllowsSmallFinalResidualOnEitherSideOfStart)
{
  for(double residual:{-.0001,.0001})
  {
    auto c=circle();
    for(int i=1;i<16;++i)ASSERT_TRUE(c.observe(clockwise(1,2*pi*i/16),i*.01).empty());
    ASSERT_TRUE(c.observe(clockwise(1,2*pi+residual),.16).empty());
    EXPECT_TRUE(c.complete())<<"residual="<<residual;
  }
}
TEST(CircularProgress, WideEndpointToleranceCannotHideAnIncompleteLastQuadrant)
{
  CircularProgress c(clockwise(1,0),clockwise(1,2*pi/3),clockwise(1,4*pi/3),1,1,500,1.4);
  for(int i=1;i<=12;++i)ASSERT_TRUE(c.observe(clockwise(1,2*pi*i/16),i*.01).empty());
  ASSERT_TRUE(c.observe(clockwise(1,3*pi/2+.001),.13).empty());
  EXPECT_FALSE(c.complete());
}
TEST(CircularProgress, UnresolvedClosureIsRejectedBeforeSubmission)
{
  EXPECT_THROW((CircularProgress(clockwise(1,0),clockwise(1,2*pi/3),clockwise(1,4*pi/3),1,1,500,1.5)),std::invalid_argument);
}
