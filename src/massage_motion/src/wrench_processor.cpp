#include "massage_motion/wrench_processor.hpp"
#include "massage_motion/wrench_sample_validation.hpp"

#include <cmath>
#include <stdexcept>

namespace massage_motion
{

namespace
{

WrenchProcessingResult make_error(
    WrenchProcessingError error,
    const std::string & message)
{
    WrenchProcessingResult result;
    result.error = error;
    result.message = message;
    return result;
}

}  // namespace

WrenchProcessor::WrenchProcessor(
    const WrenchProcessorParameters & parameters)
    : parameters_(parameters)
{
    if (parameters_.expected_frame_id.empty())
    {
        throw std::invalid_argument("期望的力传感器 frame_id 不能为空");
    }

    if (parameters_.calibration_sample_count == 0)
    {
        throw std::invalid_argument("基线标定样本数量必须大于零");
    }

    if (!std::isfinite(parameters_.filter_alpha) ||
        parameters_.filter_alpha <= 0.0 ||
        parameters_.filter_alpha > 1.0)
    {
        throw std::invalid_argument("低通滤波 alpha 必须位于 (0, 1]");
    }

    for (const double limit : parameters_.max_absolute_raw_wrench)
    {
        if (!std::isfinite(limit) || limit <= 0.0)
        {
            throw std::invalid_argument("六维力绝对值限制必须是有限正数");
        }
    }
}

WrenchProcessingResult WrenchProcessor::add_calibration_sample(
    const WrenchSample & sample)
{
    if (calibrated_)
    {
        return make_error(
            WrenchProcessingError::kInvalidSample,
            "基线标定已经完成；如需重新标定，请先调用 reset()");
    }

    auto validation = validate_sample(sample);
    if (!validation.valid)
    {
        return validation;
    }

    const auto sample_count = calibration_samples_received_ + 1U;
    const double count = static_cast<double>(sample_count);
    WrenchVector candidate_mean{};
    // 加权在线均值避免先累加导致溢出；仍检查派生结果，再一次提交状态。
    for (std::size_t axis = 0; axis < kCartesianDof; ++axis)
        candidate_mean[axis] = calibration_mean_[axis] * ((count - 1.0) / count) + sample.values[axis] / count;
    if (auto error = detail::check_wrench_values(candidate_mean, "calibration_mean"); !error.empty())
        return make_error(WrenchProcessingError::kInvalidSample, error);
    calibration_mean_ = candidate_mean;
    calibration_samples_received_ = sample_count;
    last_stamp_nanoseconds_ = sample.stamp_nanoseconds;
    has_last_stamp_ = true;
    if (sample_count == parameters_.calibration_sample_count) {
        baseline_ = candidate_mean;
        calibrated_ = true;
    }

    WrenchProcessingResult result;
    result.valid = true;
    result.message = calibrated_ ? "基线标定完成" : "已接收基线样本";
    result.raw = sample.values;
    result.compensated = sample.values;
    result.filtered = sample.values;
    return result;
}

WrenchProcessingResult WrenchProcessor::process(const WrenchSample & sample)
{
    if (!calibrated_)
    {
        return make_error(
            WrenchProcessingError::kNotCalibrated,
            "处理六维力前必须先完成基线标定");
    }

    auto validation = validate_sample(sample);
    if (!validation.valid)
    {
        return validation;
    }

    WrenchProcessingResult result;
    result.raw = sample.values;

    for (std::size_t index = 0; index < kCartesianDof; ++index)
    {
        result.compensated[index] = sample.values[index] - baseline_[index];
    }

    if (auto error = detail::check_wrench_values(result.compensated, "compensated_wrench"); !error.empty())
        return make_error(WrenchProcessingError::kInvalidSample, error);
    WrenchVector candidate_filtered = result.compensated;
    if (filter_initialized_) {
        for (std::size_t axis = 0; axis < kCartesianDof; ++axis)
            candidate_filtered[axis] = parameters_.filter_alpha * result.compensated[axis] +
                (1.0 - parameters_.filter_alpha) * filtered_[axis];
    }
    if (auto error = detail::check_wrench_values(candidate_filtered, "filtered_wrench"); !error.empty())
        return make_error(WrenchProcessingError::kInvalidSample, error);
    filtered_ = candidate_filtered;
    filter_initialized_ = true;

    last_stamp_nanoseconds_ = sample.stamp_nanoseconds;
    has_last_stamp_ = true;

    result.valid = true;
    result.message = "六维力处理成功";
    result.filtered = filtered_;
    return result;
}

void WrenchProcessor::reset()
{
    calibration_mean_ = {};
    baseline_ = {};
    filtered_ = {};
    calibration_samples_received_ = 0;
    last_stamp_nanoseconds_ = 0;
    has_last_stamp_ = false;
    calibrated_ = false;
    filter_initialized_ = false;
}

bool WrenchProcessor::calibrated() const
{
    return calibrated_;
}

std::size_t WrenchProcessor::calibration_samples_received() const
{
    return calibration_samples_received_;
}

const WrenchVector & WrenchProcessor::baseline() const
{
    return baseline_;
}

WrenchProcessingResult WrenchProcessor::validate_sample(
    const WrenchSample & sample) const
{
    if (sample.frame_id != parameters_.expected_frame_id)
    {
        return make_error(
            WrenchProcessingError::kFrameMismatch,
            "frame_id=" + sample.frame_id + " required=" + parameters_.expected_frame_id);
    }

    if (sample.stamp_nanoseconds < 0)
    {
        return make_error(
            WrenchProcessingError::kInvalidSample,
            "source_stamp=" + std::to_string(sample.stamp_nanoseconds) + " ns required >=0");
    }

    if (has_last_stamp_ &&
        sample.stamp_nanoseconds <= last_stamp_nanoseconds_)
    {
        return make_error(
            WrenchProcessingError::kNonMonotonicTimestamp,
            "source_stamp=" + std::to_string(sample.stamp_nanoseconds) + " ns required > " + std::to_string(last_stamp_nanoseconds_) + " ns");
    }

    for (std::size_t index = 0; index < kCartesianDof; ++index)
    {
        const double value = sample.values[index];
        if (!std::isfinite(value))
        {
            return make_error(
                WrenchProcessingError::kInvalidSample,
                "raw_wrench axis=" + std::string(detail::wrench_axis_name(index)) + " value=" + detail::number(value) + detail::wrench_axis_unit(index) + " required finite");
        }

        if (std::abs(value) > parameters_.max_absolute_raw_wrench[index])
        {
            return make_error(
                WrenchProcessingError::kLimitExceeded,
                "raw_wrench axis=" + std::string(detail::wrench_axis_name(index)) + " value=" + detail::number(value) + " limit=" + detail::number(parameters_.max_absolute_raw_wrench[index]) + detail::wrench_axis_unit(index));
        }
    }

    WrenchProcessingResult result;
    result.valid = true;
    return result;
}

}  // namespace massage_motion
