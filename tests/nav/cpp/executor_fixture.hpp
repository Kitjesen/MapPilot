#pragma once

#include "navigation/executor.hpp"

namespace lingtu::nav::test {

// Test-only call builders keep behavior-focused cases compact while exercising
// Executor's single Route value and ExecutionInput API.
class ExecutorHarness : public navigation::Executor {
 public:
  using navigation::Executor::Executor;
  using navigation::Executor::setRoute;
  using navigation::Executor::tick;

  void setRoute(const std::vector<nav_kernel::Vec3> &points,
                std::optional<double> = std::nullopt,
                std::optional<double> goal_tolerance_m = std::nullopt,
                std::optional<double> = std::nullopt) {
    navigation::Executor::setRoute(navigation::Route{points, goal_tolerance_m});
  }

  void clearRoute() { clear(); }

  navigation::ExecutionOutput tick(
      const nav_kernel::Pose &body, const float *, int, double timestamp_s,
      navigation::ExecutionObservation observation = {}) {
    return navigation::Executor::tick(navigation::ExecutionInput{
        navigation::ExecutionMode::Route, body, timestamp_s, observation, {}});
  }

  navigation::ExecutionOutput tickIntent(
      const nav_kernel::Pose &body, const nav_kernel::Twist &intent,
      const float *, int, double timestamp_s,
      navigation::ExecutionObservation observation = {}) {
    return navigation::Executor::tick(navigation::ExecutionInput{
        navigation::ExecutionMode::MotionIntent, body, timestamp_s, observation, intent});
  }
};

}  // namespace lingtu::nav::test
