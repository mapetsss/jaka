#ifndef MASSAGE_TASK__CONTACT_SCENE_SESSION_HPP_
#define MASSAGE_TASK__CONTACT_SCENE_SESSION_HPP_

#include "massage_task/contact_scene_manager.hpp"
#include <exception>
#include <array>
#include <optional>
#include <string>
#include <utility>

namespace massage_task
{
struct ContactFixture
{
  std::string object_id;
  std::string frame;
  std::array<double, 3> center_m;
  std::array<double, 3> size_m;
};

enum class FixtureObservation { Absent, Owned, Foreign, Unknown };

// The backend must read back an ownership marker, not infer ownership from id.
// False writes may have taken effect. Checkpoints are set before calling them
// and exceptions leave recovery responsibility with the synchronous task owner.
template <typename Backend> class ContactSceneSession
{
public:
  ContactSceneSession(Backend &backend, ContactFixture fixture, std::string tool,
                      bool scene_confirmed)
      : backend_(backend), fixture_(std::move(fixture)), tool_(std::move(tool)),
        scene_confirmed_(scene_confirmed)
  {
  }
  ContactSceneSession(const ContactSceneSession &) = delete;
  ContactSceneSession &operator=(const ContactSceneSession &) = delete;

  SceneOperationResult last_operation_result() const { return last_result_; }

  bool prepare()
  {
    return perform("prepare", [&] {
      last_result_.step = "observe fixture";
      if (fixture_state_ == FixtureState::Owned)
        return require(backend_.observe_fixture(fixture_.object_id) == FixtureObservation::Owned,
                       "owned fixture could not be confirmed", SceneOperationOutcome::kUnknown);
      if (fixture_state_ != FixtureState::Clean || !scene_confirmed_)
        return reject("scene unconfirmed or previous fixture operation still pending");
      const auto observed = backend_.observe_fixture(fixture_.object_id);
      if (observed != FixtureObservation::Absent)
        return require(false, "fixture is foreign or observation unavailable",
                       observed == FixtureObservation::Unknown ? SceneOperationOutcome::kUnknown
                                                               : SceneOperationOutcome::kRejected);
      fixture_state_ = FixtureState::AddPending;
      last_result_.step = "add fixture";
      if (!backend_.add_fixture(fixture_))
        return unknown("ADD outcome unconfirmed; ownership must be read back");
      last_result_.step = "confirm added fixture";
      if (backend_.observe_fixture(fixture_.object_id) != FixtureObservation::Owned)
        return unknown("ADD ownership unconfirmed");
      fixture_state_ = FixtureState::Owned;
      return true;
    });
  }

  bool allow_tool_contact(bool allowed)
  {
    return perform(allowed ? "allow contact" : "restore permission",
                   [&] { return update_permission(allowed); });
  }

  bool restore()
  {
    return perform("restore scene", [&] {
      if (fixture_state_ == FixtureState::Clean)
        return true;
      last_result_.step = "observe fixture for restore";
      const auto observed = backend_.observe_fixture(fixture_.object_id);
      if (observed == FixtureObservation::Absent && fixture_state_ == FixtureState::RemovePending)
      {
        finish_restore();
        return true;
      }
      // An absent object after an unknown ADD cannot exclude a late ADD.
      if (observed != FixtureObservation::Owned)
        return require(false, "fixture ownership not confirmed; restore responsibility retained",
                       observed == FixtureObservation::Foreign ? SceneOperationOutcome::kRejected
                                                               : SceneOperationOutcome::kUnknown);
      fixture_state_ = FixtureState::Owned;
      if (!update_permission(false))
        return false;
      fixture_state_ = FixtureState::RemovePending;
      last_result_.step = "remove fixture";
      if (!backend_.remove_fixture(fixture_.object_id))
        return unknown("REMOVE outcome unconfirmed");
      last_result_.step = "confirm removal";
      if (backend_.observe_fixture(fixture_.object_id) != FixtureObservation::Absent)
        return unknown("fixture absence unconfirmed");
      finish_restore();
      return true;
    });
  }

private:
  template <typename Operation> bool perform(const char *operation, Operation execute)
  {
    last_result_ = {};
    last_result_.operation = operation;
    last_result_.step = "initial check";
    try
    {
      last_result_.success = execute();
      if (last_result_.success)
        last_result_.outcome = SceneOperationOutcome::kConfirmed;
    }
    catch (const std::exception &error)
    {
      unknown(error.what());
    }
    catch (...)
    {
      unknown("backend threw a non-standard exception");
    }
    last_result_.recovery_required = fixture_state_ != FixtureState::Clean || permission_dirty_;
    return last_result_.success;
  }
  bool require(bool accepted, const char *reason, SceneOperationOutcome outcome)
  {
    if (!accepted)
    {
      last_result_.outcome = outcome;
      last_result_.message = reason;
    }
    return accepted;
  }
  bool reject(const char *reason) { return require(false, reason, SceneOperationOutcome::kRejected); }
  bool unknown(const char *reason) { return require(false, reason, SceneOperationOutcome::kUnknown); }
  bool update_permission(bool allowed)
  {
    last_result_.step = "confirm permission ownership";
    if (fixture_state_ != FixtureState::Owned)
      return reject("fixture is not owned by this scene session");
    if (backend_.observe_fixture(fixture_.object_id) != FixtureObservation::Owned)
      return unknown("fixture ownership readback unavailable or changed");
    if (!allowed && !permission_dirty_)
      return true;
    last_result_.step = "read permissions";
    auto permissions = backend_.read_permissions();
    if (!permissions)
      return unknown("permission snapshot unavailable");
    if (!original_permission_)
    {
      original_permission_ = backend_.explicit_permission(*permissions, tool_, fixture_.object_id);
      if (!original_permission_)
        return reject("permission snapshot cannot round-trip through backend adapter");
    }
    permission_dirty_ = true;
    last_result_.step = allowed ? "write contact permission" : "restore original permission";
    const bool written = allowed
        ? backend_.apply_permission(*permissions, tool_, fixture_.object_id, true)
        : backend_.restore_permission(*permissions, tool_, fixture_.object_id, *original_permission_);
    if (!written)
      return unknown("permission write outcome unconfirmed; saved original retained");
    if (!allowed)
      permission_dirty_ = false;
    return true;
  }
  enum class FixtureState { Clean, AddPending, Owned, RemovePending };
  void finish_restore()
  {
    fixture_state_ = FixtureState::Clean;
    original_permission_.reset();
    permission_dirty_ = false;
  }

  Backend &backend_;
  ContactFixture fixture_;
  std::string tool_;
  bool scene_confirmed_;
  FixtureState fixture_state_{FixtureState::Clean};
  std::optional<typename Backend::Permission> original_permission_;
  bool permission_dirty_{false};
  SceneOperationResult last_result_;
};
} // namespace massage_task
#endif
