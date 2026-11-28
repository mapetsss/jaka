#ifndef MASSAGE_MSGS__DEVICE_MOTION_CAPABILITIES_HPP_
#define MASSAGE_MSGS__DEVICE_MOTION_CAPABILITIES_HPP_
namespace massage_msgs::device
{
// JAKA S5 V09 manual p44 table5-1; catalogue peaks, not technique-frequency claims.
// https://www.jaka.com/profile/upload/2026/04/13/20260413154947A068.pdf
inline constexpr double s5_tcp_maximum_mm_s=3000.0;
// Acceleration is intentionally absent: it requires current device evidence.
}
#endif
