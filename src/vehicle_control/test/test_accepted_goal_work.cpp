// Copyright 2026 DroneSwarming maintainers.
#include <gtest/gtest.h>

#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "accepted_goal_work.hpp"

namespace vehicle_control
{
namespace
{

enum class GoalState {Executing, Canceling, Aborted, Succeeded};
enum class Effect {Run, Withdraw, Abort, Succeed, ReportFailure, Finish};

struct WorkerResult
{
  bool success{true};
  std::string message;
};

/// Models the ROS action state transition before terminal result publication.
struct Goal
{
  std::vector<Effect> & effects;
  GoalState state{GoalState::Executing};
  bool should_fail_publication{false};
  std::optional<WorkerResult> attempted_result{};

  bool is_active() const
  {
    return state == GoalState::Executing || state == GoalState::Canceling;
  }

  void abort(const std::shared_ptr<WorkerResult> & result)
  {
    attempted_result = *result;
    publish_terminal(GoalState::Aborted, Effect::Abort);
  }

  void succeed()
  {
    publish_terminal(GoalState::Succeeded, Effect::Succeed);
  }

  void publish_terminal(const GoalState next_state, const Effect effect)
  {
    effects.push_back(effect);
    if (!is_active()) {
      throw std::logic_error("Second terminal transition");
    }
    state = next_state;
    if (should_fail_publication) {
      throw std::runtime_error("Test terminal publication failed");
    }
  }
};

class AcceptedGoalWork : public ::testing::Test
{
protected:
  void run(const std::function<void()> & job)
  {
    run_accepted_goal<WorkerResult>(
      goal, [this, &job]() {effects.push_back(Effect::Run); job();},
      [this]() {
        if (should_fail_before_body) {
          throw std::runtime_error("Test pre-execution exception");
        }
        return is_stopping;
      },
      [this]() {return is_context_available;},
      [this]() {effects.push_back(Effect::Withdraw);},
      [this](const char * const message) {
        effects.push_back(Effect::ReportFailure);
        reported_failure = message ? message : "Nonstandard publication exception";
      },
      [this]() {effects.push_back(Effect::Finish);});
  }

  std::vector<Effect> effects;
  Goal goal{effects};
  std::string reported_failure;
  bool is_stopping{false};
  bool is_context_available{true};
  bool should_fail_before_body{false};
};

TEST_F(AcceptedGoalWork, UnexpectedReturnAbortsAndReleasesOnce)
{
  run([]() {});
  EXPECT_EQ(goal.state, GoalState::Aborted);
  ASSERT_TRUE(goal.attempted_result);
  EXPECT_FALSE(goal.attempted_result->success);
  EXPECT_EQ(goal.attempted_result->message, "Vehicle worker returned without completing the goal");
  EXPECT_EQ(effects, (std::vector<Effect>{Effect::Run, Effect::Withdraw, Effect::Abort, Effect::Finish}));
}

TEST_F(AcceptedGoalWork, StoppingAbortsBeforeRunningTheAcceptedJob)
{
  is_stopping = true;
  run([]() {});
  EXPECT_EQ(goal.state, GoalState::Aborted);
  ASSERT_TRUE(goal.attempted_result);
  EXPECT_FALSE(goal.attempted_result->success);
  EXPECT_EQ(goal.attempted_result->message, "Vehicle controller is stopping");
  EXPECT_EQ(effects, (std::vector<Effect>{Effect::Withdraw, Effect::Abort, Effect::Finish}));
}

TEST_F(AcceptedGoalWork, BodyExceptionAbortsEvenWhenCanceling)
{
  goal.state = GoalState::Canceling;
  run([]() {throw std::runtime_error("Test worker exception");});
  EXPECT_EQ(goal.state, GoalState::Aborted);
  ASSERT_TRUE(goal.attempted_result);
  EXPECT_FALSE(goal.attempted_result->success);
  EXPECT_EQ(goal.attempted_result->message, "Test worker exception");
  EXPECT_EQ(effects, (std::vector<Effect>{Effect::Run, Effect::Withdraw, Effect::Abort, Effect::Finish}));
}

TEST_F(AcceptedGoalWork, PreExecutionExceptionAbortsBeforeRunningTheAcceptedJob)
{
  should_fail_before_body = true;
  run([]() {});
  EXPECT_EQ(goal.state, GoalState::Aborted);
  ASSERT_TRUE(goal.attempted_result);
  EXPECT_FALSE(goal.attempted_result->success);
  EXPECT_EQ(goal.attempted_result->message, "Test pre-execution exception");
  EXPECT_EQ(effects, (std::vector<Effect>{Effect::Withdraw, Effect::Abort, Effect::Finish}));
}

TEST_F(AcceptedGoalWork, FailedFallbackPublicationLeavesOneLegalAbortedState)
{
  goal.should_fail_publication = true;
  run([]() {});
  EXPECT_EQ(goal.state, GoalState::Aborted);
  ASSERT_TRUE(goal.attempted_result);
  EXPECT_FALSE(goal.attempted_result->success);
  EXPECT_EQ(reported_failure, "Test terminal publication failed");
  EXPECT_EQ(effects, (std::vector<Effect>{
    Effect::Run, Effect::Withdraw, Effect::Abort, Effect::ReportFailure, Effect::Finish}));
}

TEST_F(AcceptedGoalWork, FailedBodyPublicationDoesNotRetryAnAlreadyTerminalGoal)
{
  goal.should_fail_publication = true;
  run([this]() {goal.succeed();});
  EXPECT_EQ(goal.state, GoalState::Succeeded);
  EXPECT_FALSE(goal.attempted_result);
  EXPECT_EQ(effects, (std::vector<Effect>{Effect::Run, Effect::Succeed, Effect::Withdraw, Effect::Finish}));
}

TEST_F(AcceptedGoalWork, CompletedBodyLeavesItsHandoffAndReleasesOnce)
{
  run([this]() {goal.succeed();});
  EXPECT_EQ(goal.state, GoalState::Succeeded);
  EXPECT_FALSE(goal.attempted_result);
  EXPECT_EQ(effects, (std::vector<Effect>{Effect::Run, Effect::Succeed, Effect::Finish}));
}

TEST_F(AcceptedGoalWork, UnavailableContextWithdrawsWithoutAttemptingTerminalPublication)
{
  is_context_available = false;
  run([]() {throw std::runtime_error("Test worker exception");});
  EXPECT_EQ(goal.state, GoalState::Executing);
  EXPECT_FALSE(goal.attempted_result);
  EXPECT_EQ(effects, (std::vector<Effect>{Effect::Run, Effect::Withdraw, Effect::Finish}));
}

}  // namespace
}  // namespace vehicle_control
