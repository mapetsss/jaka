#ifndef MASSAGE_TASK_CLIENT_MANUAL_EVENT_LOG_HPP_
#define MASSAGE_TASK_CLIENT_MANUAL_EVENT_LOG_HPP_

#include <cerrno>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <unistd.h>
#include <chrono>
#include <iomanip>
#include <initializer_list>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>

namespace manual_events
{
inline std::string value(const std::string & text)
{
  std::ostringstream out;
  out << '"';
  for (const unsigned char c : text) {
    if (c == '"' || c == '\\') out << '\\' << c;
    else if (c < 0x20) out << "\\u" << std::hex << std::setw(4) << std::setfill('0') << int(c);
    else out << c;
  }
  out << '"';
  return out.str();
}
inline std::string value(const char * text) {return value(std::string(text));}
inline std::string value(bool flag) {return flag ? "true" : "false";}
template<typename T> std::string number(T n) {return std::to_string(n);}

class Journal
{
public:
  explicit Journal(const std::string & path)
  {
    fd_ = ::open(path.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0600);
    if (fd_ < 0) throw std::runtime_error("cannot create event log: " + std::string(std::strerror(errno)));
  }
  ~Journal() {if (fd_ >= 0) ::close(fd_);}
  bool failed() const {return failed_;}
  void context(std::string task, std::uint64_t revision)
  {
    task_ = std::move(task); revision_ = revision;
  }
  void emit(const char * event,
    std::initializer_list<std::pair<std::string, std::string>> fields = {})
  {
    if (failed_) return;
    const auto stamp = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
    std::string row = "{\"event\":" + value(event) + ",\"unix_ns\":" + number(stamp) +
      ",\"task_id\":" + value(task_) + ",\"revision\":" + number(revision_);
    for (const auto & field : fields) row += "," + value(field.first) + ":" + field.second;
    row += "}\n";
    std::size_t offset = 0;
    while (offset < row.size()) {
      const auto n = ::write(fd_, row.data() + offset, row.size() - offset);
      if (n < 0 && errno == EINTR) continue;
      if (n <= 0) {failure(); return;}
      offset += static_cast<std::size_t>(n);
    }
    if (::fsync(fd_) != 0) failure();
  }
private:
  void failure()
  {
    failed_ = true;
    std::cerr << "event log write failed: " << std::strerror(errno)
              << "; cancel requested; diagnostic session retained\n" << std::flush;
  }
  int fd_{-1};
  bool failed_{false};
  std::string task_;
  std::uint64_t revision_{0};
};
}  // namespace manual_events
#endif
