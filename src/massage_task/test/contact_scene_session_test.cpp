#include "massage_task/contact_scene_session.hpp"

#include <gtest/gtest.h>
#include <map>
#include <stdexcept>
#include <vector>

namespace
{
using Observation = massage_task::FixtureObservation;
using Permissions = std::map<std::pair<std::string, std::string>, bool>;
const std::pair<std::string, std::string> kContact{"head", "pad"};
const std::pair<std::string, std::string> kUnrelated{"arm", "table"};
const massage_task::ContactFixture kFixture{"pad", "world", {1, 2, 3}, {0.1, 0.2, 0.3}};

struct SceneBackend
{
  using Permission = bool;
  Permissions permissions{{kContact, false}, {kUnrelated, true}};
  std::vector<std::string> writes;
  Observation object{Observation::Absent};
  bool observable{true}, add_success{true}, add_applied{true};
  bool read_success{true}, apply_success{true}, remove_success{true}, remove_applied{true};
  std::string throwing_operation;

  void maybe_throw(const std::string &operation)
  {
    if (throwing_operation == operation)
      throw std::runtime_error(operation);
  }
  Observation observe_fixture(const std::string &)
  {
    maybe_throw("observe");
    return observable ? object : Observation::Unknown;
  }
  bool add_fixture(const massage_task::ContactFixture &fixture)
  {
    EXPECT_EQ(fixture.center_m, kFixture.center_m);
    EXPECT_EQ(fixture.size_m, kFixture.size_m);
    writes.emplace_back("add");
    if (add_applied)
      object = Observation::Owned;
    maybe_throw("add");
    return add_success;
  }
  std::optional<Permissions> read_permissions()
  {
    maybe_throw("read");
    return read_success ? std::optional<Permissions>{permissions} : std::nullopt;
  }
  std::optional<bool> explicit_permission(const Permissions &matrix, const std::string &tool,
                                         const std::string &id)
  {
    const auto entry = matrix.find({tool, id});
    return entry == matrix.end() ? std::nullopt : std::optional<bool>{entry->second};
  }
  bool apply_permission(Permissions matrix, const std::string &tool, const std::string &id,
                        bool allowed)
  {
    writes.emplace_back(allowed ? "allow" : "deny");
    matrix[{tool, id}] = allowed;
    permissions = std::move(matrix);
    maybe_throw("apply");
    return apply_success;
  }
  bool remove_fixture(const std::string &)
  {
    writes.emplace_back("remove");
    if (remove_applied)
      object = Observation::Absent;
    maybe_throw("remove");
    return remove_success;
  }
  bool restore_permission(Permissions matrix, const std::string &tool, const std::string &id,
                          Permission original)
  {
    return apply_permission(std::move(matrix), tool, id, original);
  }
};
using Session = massage_task::ContactSceneSession<SceneBackend>;

TEST(ContactSceneSession, RejectsUnconfirmedForeignAndUnknownWithoutWriting)
{
  SceneBackend backend;
  Session unconfirmed(backend, kFixture, "head", false);
  EXPECT_FALSE(unconfirmed.prepare());
  for (const auto observed : {Observation::Foreign, Observation::Unknown})
  {
    backend.object = observed;
    Session session(backend, kFixture, "head", true);
    EXPECT_FALSE(session.prepare());
    EXPECT_FALSE(session.allow_tool_contact(true));
    EXPECT_TRUE(session.restore());
  }
  EXPECT_TRUE(backend.writes.empty());
}

TEST(ContactSceneSession, UntouchedTrueOrAbsentPermissionIsNeverWrittenDuringRecovery)
{
  for (const bool absent : {false, true})
  {
    SceneBackend backend;
    backend.permissions[kContact] = true;
    if (absent)
      backend.permissions.erase(kContact);
    const auto original = backend.permissions;
    Session session(backend, kFixture, "head", true);
    ASSERT_TRUE(session.prepare());
    ASSERT_TRUE(session.allow_tool_contact(false));
    ASSERT_TRUE(session.restore());
    EXPECT_EQ(backend.permissions, original);
    EXPECT_EQ(backend.writes, (std::vector<std::string>{"add", "remove"}));
  }
}

TEST(ContactSceneSession, UnsupportedPermissionRefusedBeforeWrite)
{
  SceneBackend backend;
  backend.permissions.erase(kContact); // models absent/default/unsupported snapshot
  Session session(backend, kFixture, "head", true);
  ASSERT_TRUE(session.prepare());
  EXPECT_FALSE(session.allow_tool_contact(true));
  EXPECT_TRUE(session.restore());
  EXPECT_EQ(backend.writes, (std::vector<std::string>{"add", "remove"}));
  EXPECT_EQ(backend.permissions.count(kContact), 0U);
}

TEST(ContactSceneSession, SparsePermissionSnapshotRestoresAbsenceAndPreservesUnrelatedUpdate)
{
  struct SparseBackend : SceneBackend
  {
    struct Permission {std::optional<bool> value;};
    std::optional<Permission> explicit_permission(const Permissions &matrix,
        const std::string &tool, const std::string &id)
    {
      const auto entry = matrix.find({tool, id});
      return Permission{entry == matrix.end() ? std::nullopt : std::optional<bool>{entry->second}};
    }
    bool restore_permission(Permissions matrix, const std::string &tool,
        const std::string &id, const Permission &original)
    {
      if(original.value) matrix[{tool,id}] = *original.value;
      else matrix.erase({tool,id});
      permissions = std::move(matrix);
      return true;
    }
  } backend;
  backend.permissions.erase(kContact);
  massage_task::ContactSceneSession<SparseBackend> session(backend,kFixture,"head",true);
  ASSERT_TRUE(session.prepare());
  ASSERT_TRUE(session.allow_tool_contact(true));
  EXPECT_TRUE(backend.permissions.at(kContact));
  backend.permissions[kUnrelated] = false;
  ASSERT_TRUE(session.restore());
  EXPECT_EQ(backend.permissions.count(kContact),0U);
  EXPECT_FALSE(backend.permissions.at(kUnrelated));
  EXPECT_EQ(backend.object,Observation::Absent);
}

TEST(ContactSceneSession, AddsOnceRestoresBothBooleanValuesAndPreservesUnrelatedUpdate)
{
  for (const bool original : {false, true})
  {
    SceneBackend backend;
    backend.permissions[kContact] = original;
    Session session(backend, kFixture, "head", true);
    ASSERT_TRUE(session.prepare());
    ASSERT_TRUE(session.prepare());
    ASSERT_TRUE(session.allow_tool_contact(true));
    backend.permissions[kUnrelated] = false;
    ASSERT_TRUE(session.allow_tool_contact(false));
    ASSERT_TRUE(session.allow_tool_contact(true));
    ASSERT_TRUE(session.restore());
    EXPECT_EQ(backend.permissions[kContact], original);
    EXPECT_FALSE(backend.permissions[kUnrelated]);
    const auto writes = backend.writes;
    EXPECT_TRUE(session.restore());
    EXPECT_EQ(backend.writes, writes);
    backend.permissions[kContact] = !original;
    ASSERT_TRUE(session.prepare());
    ASSERT_TRUE(session.allow_tool_contact(true));
    ASSERT_TRUE(session.restore());
    EXPECT_EQ(backend.permissions[kContact], !original);
  }
}

TEST(ContactSceneSession, UnknownAddRetainsResponsibilityUntilOwnershipProven)
{
  SceneBackend backend;
  backend.add_success = false;
  backend.add_applied = false;
  Session session(backend, kFixture, "head", true);
  EXPECT_FALSE(session.prepare());
  EXPECT_FALSE(session.restore()); // absence cannot exclude a late ADD
  EXPECT_FALSE(session.prepare()); // no second ADD
  backend.object = Observation::Foreign;
  EXPECT_FALSE(session.restore());
  EXPECT_EQ(backend.writes, (std::vector<std::string>{"add"}));
  backend.object = Observation::Owned; // late ADD with this session's marker
  EXPECT_TRUE(session.restore());
  EXPECT_EQ(backend.writes, (std::vector<std::string>{"add", "remove"}));
}

TEST(ContactSceneSession, UnknownAppliedAddCanBeRecovered)
{
  SceneBackend backend;
  backend.add_success = false;
  Session session(backend, kFixture, "head", true);
  EXPECT_FALSE(session.prepare());
  EXPECT_TRUE(session.restore());
  EXPECT_EQ(backend.object, Observation::Absent);
}

TEST(ContactSceneSession, PermissionReadFailureDoesNotInventCleanupWrite)
{
  SceneBackend backend;
  Session session(backend, kFixture, "head", true);
  ASSERT_TRUE(session.prepare());
  backend.read_success = false;
  EXPECT_FALSE(session.allow_tool_contact(true));
  EXPECT_TRUE(session.restore());
  EXPECT_EQ(backend.writes, (std::vector<std::string>{"add", "remove"}));
}

TEST(ContactSceneSession, UnknownPermissionWriteAndRestoreKeepOriginalUntilConfirmed)
{
  SceneBackend backend;
  Session session(backend, kFixture, "head", true);
  ASSERT_TRUE(session.prepare());
  backend.apply_success = false;
  EXPECT_FALSE(session.allow_tool_contact(true));
  EXPECT_TRUE(backend.permissions[kContact]);
  EXPECT_FALSE(session.restore());
  EXPECT_EQ(backend.writes.back(), "deny");
  EXPECT_EQ(backend.object, Observation::Owned);
  backend.apply_success = true;
  EXPECT_TRUE(session.restore());
  EXPECT_FALSE(backend.permissions[kContact]);
}

TEST(ContactSceneSession, UnknownRemoveRetainsCheckpointAndDoesNotRepeatPermissionWrite)
{
  for (const bool applied : {false, true})
  {
    SceneBackend backend;
    Session session(backend, kFixture, "head", true);
    ASSERT_TRUE(session.prepare());
    ASSERT_TRUE(session.allow_tool_contact(true));
    backend.remove_success = false;
    backend.remove_applied = applied;
    EXPECT_FALSE(session.restore());
    const auto writes = backend.writes;
    backend.remove_success = true;
    backend.remove_applied = true;
    EXPECT_FALSE(session.prepare());
    EXPECT_TRUE(session.restore());
    EXPECT_EQ(backend.writes.size(), writes.size() + (applied ? 0U : 1U));
    EXPECT_FALSE(backend.permissions[kContact]);
  }
}

TEST(ContactSceneSession, LostOwnershipBlocksPermissionWritesAndRemoval)
{
  SceneBackend backend;
  Session session(backend, kFixture, "head", true);
  ASSERT_TRUE(session.prepare());
  ASSERT_TRUE(session.allow_tool_contact(true));
  for (const auto observed : {Observation::Foreign, Observation::Unknown, Observation::Absent})
  {
    backend.object = observed;
    EXPECT_FALSE(session.allow_tool_contact(false));
    EXPECT_FALSE(session.restore());
  }
  EXPECT_EQ(backend.writes, (std::vector<std::string>{"add", "allow"}));
  backend.object = Observation::Owned;
  EXPECT_TRUE(session.restore());
}

TEST(ContactSceneSession, ExceptionsAfterWritesRetainRecoveryCheckpoints)
{
  for (const auto operation : {"add", "apply", "remove"})
  {
    SceneBackend backend;
    Session session(backend, kFixture, "head", true);
    if (std::string(operation) == "add")
    {
      backend.throwing_operation = operation;
      EXPECT_FALSE(session.prepare());
    }
    else
    {
      ASSERT_TRUE(session.prepare());
      if (std::string(operation) == "apply")
      {
        backend.throwing_operation = operation;
        EXPECT_FALSE(session.allow_tool_contact(true));
      }
      else
      {
        ASSERT_TRUE(session.allow_tool_contact(true));
        backend.throwing_operation = operation;
        EXPECT_FALSE(session.restore());
      }
    }
    backend.throwing_operation.clear();
    EXPECT_TRUE(session.restore());
    EXPECT_FALSE(backend.permissions[kContact]);
    EXPECT_EQ(backend.object, Observation::Absent);
  }
}
} // namespace

TEST(ContactSceneSessionEvidence, DistinguishesRejectedUnknownAndStandardException)
{
  SceneBackend backend;
  Session unconfirmed(backend, kFixture, "head", false);
  EXPECT_FALSE(unconfirmed.prepare());
  EXPECT_EQ(unconfirmed.last_operation_result().outcome, massage_task::SceneOperationOutcome::kRejected);
  EXPECT_FALSE(unconfirmed.last_operation_result().recovery_required);
  Session session(backend, kFixture, "head", true);
  backend.throwing_operation = "add";
  EXPECT_FALSE(session.prepare());
  const auto evidence = session.last_operation_result();
  EXPECT_EQ(evidence.step, "add fixture");
  EXPECT_EQ(evidence.message, "add");
  EXPECT_EQ(evidence.outcome, massage_task::SceneOperationOutcome::kUnknown);
  EXPECT_TRUE(evidence.recovery_required);
  backend.throwing_operation.clear();
  EXPECT_TRUE(session.restore());
  EXPECT_FALSE(session.last_operation_result().recovery_required);
}

TEST(ContactSceneSessionEvidence, NonStandardExceptionRetainsStepAndRecoveryResponsibility)
{
  struct NonStandardBackend : SceneBackend
  {
    bool add_fixture(const massage_task::ContactFixture &fixture)
    {
      SceneBackend::add_fixture(fixture);
      throw 42;
    }
  } backend;
  massage_task::ContactSceneSession<NonStandardBackend> session(backend, kFixture, "head", true);
  EXPECT_FALSE(session.prepare());
  const auto evidence = session.last_operation_result();
  EXPECT_EQ(evidence.step, "add fixture");
  EXPECT_NE(evidence.message.find("non-standard"), std::string::npos);
  EXPECT_TRUE(evidence.recovery_required);
  EXPECT_TRUE(session.restore());
}
