#ifndef JAKA_DRIVER__SENSOR_HEALTH_HPP_
#define JAKA_DRIVER__SENSOR_HEALTH_HPP_
#include <algorithm>
#include <cstdint>
#include <string>
#include <vector>
namespace jaka_driver {
// The SDK header supplies raw fields but no status enum. Only an explicit
// installation policy may identify healthy status values. Host batch freshness
// is independent of this health evidence and of the unknown sensor clock.
struct SensorHealth {
  bool available{false};
  bool healthy{false};
  int status{0};
  int error_code{0};
  std::string reason{"sensor_read_not_attempted"};
};
inline SensorHealth sensor_health(int sdk_return, int status, int error_code,
  const std::vector<int64_t> & healthy_status_codes)
{
  SensorHealth h;h.status=status;h.error_code=error_code;
  if(sdk_return) {h.reason="sensor_sdk_read_failed="+std::to_string(sdk_return);return h;}
  if(error_code) {h.available=true;h.reason="sensor_internal_error="+std::to_string(error_code);return h;}
  if(healthy_status_codes.empty()) {h.reason="healthy_status_codes_not_configured";return h;}
  h.available=true;
  h.healthy=std::find(healthy_status_codes.begin(),healthy_status_codes.end(),status)!=healthy_status_codes.end();
  h.reason=h.healthy?"explicit_healthy_status":"sensor_status_not_allowlisted="+std::to_string(status);
  return h;
}
template<class Batch> void set_sensor_health(Batch & batch,const SensorHealth & h) {
  batch.sensor_health_available=h.available;batch.sensor_healthy=h.healthy;
  batch.sensor_status=h.status;batch.sensor_error_code=h.error_code;batch.sensor_health_reason=h.reason;
}
}
#endif
