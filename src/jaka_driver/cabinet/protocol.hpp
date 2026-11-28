#ifndef JAKA_DRIVER__CABINET_PROTOCOL_HPP_
#define JAKA_DRIVER__CABINET_PROTOCOL_HPP_

#include <json/json.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <netinet/tcp.h>
#include <unistd.h>
#include <array>
#include <memory>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>

namespace jaka_driver::cabinet
{
constexpr std::int64_t kPeriodNs = 8000000;
constexpr std::size_t kMaximumPoints = 1000000;
constexpr std::size_t kMaximumPacket = 256 * 1024 * 1024;
inline void transfer(int fd, void *data, std::size_t size, bool sending)
{
  auto *p = static_cast<char *>(data);
  while (size)
  {
    const auto n = sending ? ::send(fd, p, size, MSG_NOSIGNAL) : ::recv(fd, p, size, 0);
    if (n < 0 && errno == EINTR)
      continue;
    if (n <= 0)
      throw std::runtime_error("cabinet connection closed or timed out");
    p += n;
    size -= static_cast<std::size_t>(n);
  }
}
inline void send_json(int fd, const Json::Value &value)
{
  Json::StreamWriterBuilder writer;
  writer["indentation"] = "";
  auto data = Json::writeString(writer, value);
  if (data.size() > kMaximumPacket)
    throw std::runtime_error("cabinet packet too large");
  auto length = htonl(static_cast<std::uint32_t>(data.size()));
  transfer(fd, &length, sizeof(length), true);
  transfer(fd, data.data(), data.size(), true);
}
inline Json::Value receive_json(int fd)
{
  std::uint32_t length{};
  transfer(fd, &length, sizeof(length), false);
  length = ntohl(length);
  if (!length || length > kMaximumPacket)
    throw std::runtime_error("invalid cabinet packet size");
  std::string data(length, '\0');
  transfer(fd, data.data(), data.size(), false);
  Json::CharReaderBuilder reader;
  Json::Value value;
  std::string error;
  const std::unique_ptr<Json::CharReader> parser(reader.newCharReader());
  if (!parser->parse(data.data(), data.data() + data.size(), &value, &error) || !value.isObject())
    throw std::runtime_error("invalid cabinet JSON: " + error);
  return value;
}
inline Json::Value array(const std::array<double, 6> &values)
{
  Json::Value result(Json::arrayValue);
  for (const auto v : values)
    result.append(v);
  return result;
}
inline std::array<double, 6> six(const Json::Value &value)
{
  if (!value.isArray() || value.size() != 6)
    throw std::runtime_error("expected six numeric values");
  std::array<double, 6> result{};
  for (unsigned i = 0; i < 6; ++i)
  {
    if (!value[i].isNumeric() || !std::isfinite(value[i].asDouble()))
      throw std::runtime_error("non-finite or missing Cartesian/configuration value");
    result[i] = value[i].asDouble();
  }
  return result;
}
inline double positive(const Json::Value &value, const char *name)
{
  if (!value[name].isNumeric() || !std::isfinite(value[name].asDouble()) || value[name].asDouble() <= 0)
    throw std::runtime_error(std::string("explicit positive configuration required: ") + name);
  return value[name].asDouble();
}
}  // namespace jaka_driver::cabinet
#endif
