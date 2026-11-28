#ifndef MASSAGE_TASK__CONTACT_SCENE_MANAGER_HPP_
#define MASSAGE_TASK__CONTACT_SCENE_MANAGER_HPP_

#include <string>

namespace massage_task
{
enum class SceneOperationOutcome { kNotAttempted, kConfirmed, kRejected, kUnknown };
struct SceneOperationResult
{
  bool success{false};
  SceneOperationOutcome outcome{SceneOperationOutcome::kUnknown};
  std::string operation;
  std::string step;
  std::string message;
  bool recovery_required{false};
};
// 管理任务临时场景和工具接触权限；接口独立于旧按压示例状态机。
class IContactSceneManager
{
public:
  virtual ~IContactSceneManager() = default;
  virtual bool prepare() = 0;
  // false restores the saved permission; it is not an unconditional deny.
  virtual bool allow_tool_contact(bool allowed) = 0;
  // Restore both permissions and owned objects, including partial prepare failures.
  // Failure retains recovery responsibility; callers must not bypass this operation.
  virtual bool restore() = 0;
  // Optional diagnostic channel preserves the existing bool operation interface.
  // Legacy backends may provide no evidence; false is never inferred as no write.
  virtual SceneOperationResult last_operation_result() const { return {}; }
};
}  // 命名空间 massage_task
#endif
