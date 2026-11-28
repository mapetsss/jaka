#ifndef MASSAGE_JAKA__NATIVE_ACTION_LIFECYCLE_HPP_
#define MASSAGE_JAKA__NATIVE_ACTION_LIFECYCLE_HPP_
#include "massage_motion/action_execution_lifecycle.hpp"
namespace massage_jaka
{
template<typename Action>
class NativeActionLifecycle : public massage_motion::ActionExecutionLifecycle<Action>
{
  using Base = massage_motion::ActionExecutionLifecycle<Action>;
public:
  using typename Base::OperationPtr;
  using typename Base::Client;
  using typename Base::Handle;
  using typename Base::Result;
  using typename Base::Error;
  using typename Base::Status;
  static Result run(const OperationPtr & operation, const std::shared_ptr<Client> & client,
    const typename Action::Goal & goal, double response_timeout, double grace)
  {
    return Base::run(operation, client, goal, response_timeout, grace, goal.timeout,
      [](const typename Handle::WrappedResult & wrapped) {
        Result result{false, Error::kExecutionFailed,
          wrapped.result ? wrapped.result->sdk_error_code : 0,
          wrapped.result ? wrapped.result->message : "native motion result missing",
          Status::kFailed, {massage_motion::MotionSubmission::Submitted,
            wrapped.result && wrapped.result->stop_confirmed ?
            massage_motion::StopEvidence::Confirmed : massage_motion::StopEvidence::Unconfirmed},
          wrapped.result && wrapped.result->stop_confirmed ? massage_motion::ExecutionResponsibility::None :
          massage_motion::ExecutionResponsibility::Pending};
        if (wrapped.result && wrapped.code == rclcpp_action::ResultCode::SUCCEEDED &&
          wrapped.result->success && wrapped.result->stop_confirmed)
        {
          result.success = true;
          result.error = Error::kNone;
          result.status = Status::kSucceeded;
          result.evidence.stop = massage_motion::StopEvidence::Confirmed;
        } else if (wrapped.result && wrapped.code == rclcpp_action::ResultCode::CANCELED &&
          wrapped.result->sdk_error_code == 0 && wrapped.result->stop_confirmed)
        {
          result.error = Error::kCanceled;
          result.status = Status::kCanceled;
          result.evidence.stop = massage_motion::StopEvidence::Confirmed;
        }
        return result;
      });
  }
};
}  // namespace massage_jaka
#endif
