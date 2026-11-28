#ifndef LIKON_NATIVE_FORCE__TEST_SUPPORT_HPP_
#define LIKON_NATIVE_FORCE__TEST_SUPPORT_HPP_

#include "likon_native_force/control.hpp"

#include <gtest/gtest.h>

namespace likon_native_force::test
{
// Synthetic interface fixtures. No robot, tissue or controller dynamics model.
inline Request request()
{
  Request value;
  value.task_id = "offline_fixture";
  value.revision = 1U;
  value.session_id = "offline_fixture/1";
  value.clock_domain = "synthetic_monotonic";
  value.force_reference = "synthetic_compensated_world_tcp";
  value.inward_normal = {0.0, 0.0, -1.0};
  value.target = {4.0, 4.0, 0.0, 0.0, 0.0, 20.0};
  value.speed_m_s = 0.01;
  value.massage_duration_s = 0.30;
  value.wall_timeout_s = 20.0;
  value.stage_timeout_s = 2.0;
  value.feedback_timeout_s = 0.1;
  value.contact_tolerance_n = 0.1;
  value.contact_dwell_s = 0.04;
  value.loss_force_n = 1.0;
  value.regain_force_n = 2.0;
  value.loss_dwell_s = 0.06;
  value.deviation_n = 2.0;
  value.deviation_dwell_s = 0.2;
  value.reverse_n = 9.0;
  value.reverse_hysteresis_n = 0.2;
  value.reverse_dwell_s = 0.04;
  value.maximum_wrench = {100.0, 100.0, 100.0, 10.0, 10.0, 10.0};
  value.release_force_n = 0.1;
  value.release_clearance_m = 0.001;
  value.release_distance_m = 0.01;
  value.release_dwell_s = 0.04;
  return value;
}

inline Capabilities capabilities()
{
  return {true, true, true, true, true, true, true, true, true, true};
}

struct Fixture
{
  Request config{request()};
  Supervisor control;
  Observation observation;
  double now_s{10.0};
  std::optional<Command> command;
  std::vector<CommandKind> commands;

  Fixture()
  {
    observation.session_id = config.session_id;
    observation.clock_domain = config.clock_domain;
    observation.force_reference = config.force_reference;
    observation.reader_epoch = "fake_backend_epoch_1";
    observation.acquisition_verified = true;
    observation.valid = true;
    observation.mode_valid = true;
    observation.velocity_valid = true;
    observation.fixed_frame_confirmed = true;
    observation.motion_stopped = true;
    observation.unloaded = true;
    observation.separated = true;
    stamp();
  }

  void stamp()
  {
    ++observation.batch_id;
    observation.acquisition_s = now_s - 0.001;
    observation.read_started_s = now_s - 0.0008;
    observation.read_finished_s = now_s - 0.0004;
    observation.host_received_s = now_s - 0.0001;
  }

  void dispatch(bool acknowledge = true)
  {
    if (auto next = control.take_command())
    {
      command = next;
      commands.push_back(next->kind);
      if (acknowledge)
      {
        Receipt receipt;
        receipt.command = *next;
        receipt.outcome = Outcome::kAccepted;
        receipt.submitted_s = next->issued_s;
        receipt.returned_s = next->issued_s;
        control.ack(receipt);
      }
    }
  }

  void start()
  {
    ASSERT_TRUE(control.start(config, capabilities(), observation, now_s).success);
    dispatch();
  }

  void tick(double force_n, double dt_s = 0.02, bool acknowledge = true)
  {
    now_s += dt_s;
    stamp();
    observation.compensated_world_wrench[2] = force_n;
    observation.phase_sequence = command ? command->sequence : 0U;
    observation.phase_complete = true;
    control.step(observation, now_s);
    dispatch(acknowledge);
  }

  void massage()
  {
    start();
    observation.force_enabled = true;
    observation.unloaded = false;
    observation.separated = false;
    for (int i = 0; i < 20 && control.snapshot().stage != Stage::kMassage; ++i)
      tick(config.target.contact_n);
    ASSERT_EQ(control.snapshot().stage, Stage::kMassage);
    tick(config.target.massage_n);  // First confirmed endpoint; no pre-command time credited.
  }

  void finish_release()
  {
    observation.motion_stopped = true;
    tick(4.0);  // STOP_MOTION -> UNLOAD, or abnormal STOP -> UNLOAD.
    observation.unloaded = true;
    tick(0.0);  // UNLOAD -> STOP_NATIVE.
    observation.force_enabled = false;
    tick(0.0);  // STOP_NATIVE -> BEGIN_RELEASE.
    tick(0.0);  // BEGIN_RELEASE -> RETREAT.
    observation.tcp_m[2] += 0.002;
    tick(0.0);  // RETREAT -> SEPARATION_CONFIRMATION.
    observation.separated = true;
    for (int i = 0; i < 4; ++i)
      tick(0.0);
    observation.configuration_restored = true;
    observation.control_released = true;
    tick(0.0);
  }
};
} // namespace likon_native_force::test
#endif // LIKON_NATIVE_FORCE__TEST_SUPPORT_HPP_
