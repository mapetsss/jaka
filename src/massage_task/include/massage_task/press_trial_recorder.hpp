#ifndef MASSAGE_TASK__PRESS_TRIAL_RECORDER_HPP_
#define MASSAGE_TASK__PRESS_TRIAL_RECORDER_HPP_

#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <cstddef>
#include <sys/types.h>
#include "massage_motion/compliance_types.hpp"
#include "massage_msgs/msg/press_contact_state.hpp"
#include "massage_motion/compliance_operation_evidence.hpp"
#include "geometry_msgs/msg/wrench_stamped.hpp"

namespace massage_task
{
struct MassageTaskRequest;
struct MassageTaskResult;
struct PressRecordingConfig
{
  bool required{false};
  std::string root;
  std::string context_file;
  std::size_t queue_capacity{512};
  double finalize_timeout_s{5};
  std::string session_id;
  // These describe independent observations of one FT sensor, not controllers.
  std::vector<std::string> wrench_topics{
    "/jaka_driver/wrench", "/jaka_driver/wrench_world_tcp"};
  std::vector<std::string> wrench_processing{
    "sdk_selected_output_type_unknown", "coordinate_transform_world_tcp"};
  std::vector<std::string> wrench_parents{"", "/jaka_driver/wrench"};
  double selected_force_min_N{-30};
  double selected_force_max_N{30};
};
struct PressRecordingResult
{
  bool complete{false};
  std::string directory;
  std::string error;
};
// Narrow syscall boundary also permits deterministic disk-failure checks.
class PressRecordingIo
{
public:
  virtual ~PressRecordingIo()=default;
  virtual ssize_t write(int fd,const void *data,std::size_t size);
  virtual int sync(int fd);
};
// One preparation invocation: an optional real CONFIGURE return and either its
// actual aggregate result or an exception/unreturned explanation.
struct PressPreparationRecord
{
  std::optional<massage_motion::ComplianceOperationResult> configuration;
  std::optional<massage_motion::ComplianceResult> summary;
  std::string exception;
};
// All disk operations belong to one worker. Command/preparation values are
// copied into one bounded entry and encoded by that existing writer.
class PressTrialRecorder
{
public:
  explicit PressTrialRecorder(PressRecordingConfig config,
    std::shared_ptr<PressRecordingIo> io = std::make_shared<PressRecordingIo>());
  ~PressTrialRecorder();
  PressTrialRecorder(const PressTrialRecorder &)=delete;
  PressTrialRecorder &operator=(const PressTrialRecorder &)=delete;
  bool begin(const MassageTaskRequest &request, const std::string &parent = {});
  bool healthy() const;
  std::string error() const;
  void observe(const massage_motion::ComplianceFeedback &sample,
    const massage_msgs::msg::PressContactState &contact,
    const std::string &check, const std::string &decision);
  void command(const std::string &name,
    const massage_motion::ComplianceOperationResult &receipt);
  // CONFIGURE and PREPARE_FORCE are encoded by the writer in one queue entry.
  void preparation(const PressPreparationRecord &record);
  void event(const std::string &name, const std::string &detail);
  void phase(const massage_msgs::msg::PressContactState &contact);
  void observe_wrench(const std::string &source, const std::string &processing,
    const std::string &parent_source, const geometry_msgs::msg::WrenchStamped &message,
    int64_t receive_monotonic_ns, int64_t receive_unix_ns);
  PressRecordingResult finalize(const MassageTaskResult &result);
private:
  struct State;
  std::shared_ptr<State> state_;
  bool append(const std::string &file, std::string object);
};
} // namespace massage_task
#endif
