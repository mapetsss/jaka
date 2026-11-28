#ifndef JAKA_DRIVER__FEEDBACK_DIAGNOSTICS_HPP_
#define JAKA_DRIVER__FEEDBACK_DIAGNOSTICS_HPP_

#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <string>
#include <vector>
#include "jaka_driver/JAKAZuRobot.h"

namespace jaka_driver
{
using FeedbackClock = std::chrono::steady_clock;
struct FeedbackRead
{
    JointValue joints{};
    FeedbackClock::time_point started, finished;
    int code{0};
    bool valid() const
    {
        if (code != 0) return false;
        for (double value : joints.jVal) if (!std::isfinite(value)) return false;
        return true;
    }
};
struct FeedbackPair
{
    FeedbackRead ordinary, servo;
    bool valid() const { return ordinary.valid() && servo.valid(); }
};

// Caller owns the session mutex across BOTH reads. No second SDK session.
// Even on SDK error, retain the return code and never substitute another source.
template<class Read, class Now>
FeedbackRead timed_feedback_read(Read read, Now now)
{
    FeedbackRead result;
    for (double & value : result.joints.jVal)
        value = std::numeric_limits<double>::quiet_NaN();
    result.started = now();
    result.code = read(&result.joints);
    result.finished = now();
    return result;
}
template<class Robot, class Now>
FeedbackPair read_feedback_pair_locked(Robot & robot, Now now)
{
    FeedbackPair pair;
    pair.ordinary = timed_feedback_read(
        [&](JointValue * value) { return robot.get_joint_position(value); }, now);
    pair.servo = timed_feedback_read(
        [&](JointValue * value) { return robot.get_actual_joint_position(value); }, now);
    return pair;
}
struct FeedbackDiagnosticRow
{
    std::string operation;
    std::string phase;
    std::size_t sample_index;
    FeedbackRead reading;
    int queue_depth{-1};
    std::uint64_t source_timestamp_ns{0};
};
inline bool write_feedback_diagnostics(
    const std::string & path, const std::vector<FeedbackDiagnosticRow> & rows)
{
    std::ofstream out(path);
    out << "operation,phase,sample_index,started_steady_ns,finished_steady_ns,duration_s,return_code,valid";
    out << ",controller_queue_depth";
    for (int joint = 1; joint <= 6; ++joint) out << ",joint_" << joint << "_raw";
    out << ",source_timestamp_ns\n" << std::setprecision(17);
    for (const auto & row : rows)
    {
        const auto & r = row.reading;
        out << row.operation << ',' << row.phase << ',' << row.sample_index << ','
            << std::chrono::duration_cast<std::chrono::nanoseconds>(r.started.time_since_epoch()).count() << ','
            << std::chrono::duration_cast<std::chrono::nanoseconds>(r.finished.time_since_epoch()).count() << ','
            << std::chrono::duration<double>(r.finished-r.started).count() << ','
            << r.code << ',' << r.valid() << ',' << row.queue_depth;
        for (double value : r.joints.jVal)
            out << ',' << (r.valid() ? value : std::numeric_limits<double>::quiet_NaN());
        out << ',' << row.source_timestamp_ns << '\n';
    }
    out.close();
    return !out.fail();
}
inline void append_feedback_pair(
    std::vector<FeedbackDiagnosticRow> & rows, const FeedbackPair & pair,
    const std::string & phase, std::size_t index)
{
    rows.push_back({"get_joint_position", phase, index, pair.ordinary});
    rows.push_back({"get_actual_joint_position", phase, index, pair.servo});
}
}  // namespace jaka_driver
#endif
