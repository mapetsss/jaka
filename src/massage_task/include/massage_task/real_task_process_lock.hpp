#ifndef MASSAGE_TASK__REAL_TASK_PROCESS_LOCK_HPP_
#define MASSAGE_TASK__REAL_TASK_PROCESS_LOCK_HPP_

#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

#include <cstddef>
#include <stdexcept>
#include <string>

namespace massage_task::real
{
// Held by the task process, including while recovery or result delivery is pending.
// Never unlink a flock file: another process may already have opened that inode.
class RealTaskProcessLock
{
public:
  explicit RealTaskProcessLock(std::size_t domain)
  {
    const auto path = "/tmp/jaka-real-task-" + std::to_string(domain) + ".lock";
    fd_ = ::open(path.c_str(), O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0600);
    if (fd_ < 0)
      throw std::runtime_error("cannot open task-node instance lock: " + path);
    if (::flock(fd_, LOCK_EX | LOCK_NB) != 0)
    {
      ::close(fd_);
      fd_ = -1;
      throw std::runtime_error("task node already running in this ROS domain; refusing reuse");
    }
  }

  ~RealTaskProcessLock()
  {
    if (fd_ >= 0)
      ::close(fd_);
  }

  RealTaskProcessLock(const RealTaskProcessLock &) = delete;
  RealTaskProcessLock &operator=(const RealTaskProcessLock &) = delete;

private:
  int fd_{-1};
};
}  // namespace massage_task::real
#endif  // MASSAGE_TASK__REAL_TASK_PROCESS_LOCK_HPP_
