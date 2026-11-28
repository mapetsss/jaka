#pragma once
// Test-only cold evidence comparison; never called inside measured Regions.
#include <jsoncpp/json/json.h>
#include <string>

namespace a1_bench::cold_compare {
inline bool nonnegative_integer(const Json::Value & value)
{
  return (value.type() == Json::intValue || value.type() == Json::uintValue) && value.isUInt64();
}
inline bool count_field_equal(const Json::Value & left, const Json::Value & right, const char * key)
{
  if (!left.isObject() || !right.isObject() || !left.isMember(key) || !right.isMember(key)) return false;
  const auto & a = left[key]; const auto & b = right[key];
  return nonnegative_integer(a) && nonnegative_integer(b) && a.asUInt64() == b.asUInt64();
}
inline bool row_count_equal(const Json::Value & result, const Json::Value & observer,
  Json::ArrayIndex i, const char * key)
{
  return count_field_equal(result["side_specific_evidence"][i], observer["side_specific_evidence"][i], key);
}
inline bool route_count_equal(const Json::Value & result, const Json::Value & observer,
  const std::string & route_name, const char * key)
{
  return count_field_equal(result["route_metrics"][route_name], observer["route_metrics"][route_name], key);
}
}  // namespace a1_bench::cold_compare
