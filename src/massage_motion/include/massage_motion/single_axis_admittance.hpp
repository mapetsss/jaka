#ifndef MASSAGE_MOTION__SINGLE_AXIS_ADMITTANCE_HPP_
#define MASSAGE_MOTION__SINGLE_AXIS_ADMITTANCE_HPP_

#include <string>

namespace massage_motion
{

// 单轴导纳模型：
//   mass * acceleration + damping * velocity + stiffness * position
//       = external_force
struct SingleAxisAdmittanceParameters
{
    double mass{1.0};  // kg，有限正数。
    double damping{0.0};  // N·s/m，有限非负，0 表示无阻尼。
    double stiffness{0.0};  // N/m，有限非负，0 表示无弹簧。
};

struct SingleAxisAdmittanceState
{
    double position{0.0};  // 相对名义参考的位移，m。
    double velocity{0.0};  // m/s。
    double acceleration{0.0};  // m/s²。
};

struct SingleAxisAdmittanceUpdate
{
    bool valid{false};
    std::string message;
    SingleAxisAdmittanceState state;
};

// 这是纯算法类，不读取传感器，也不向机器人发送命令。
// 调用者串行使用，external_force 单位 N，dt 单位 s 且为有限正数。
// 有限数检查不保证离散积分稳定；质量/阻尼/刚度与采样周期需共同整定。
// 位移、速度限幅和真实机器人保护由外层适配器负责。
class SingleAxisAdmittance
{
public:
    explicit SingleAxisAdmittance(
        const SingleAxisAdmittanceParameters & parameters);

    SingleAxisAdmittanceUpdate update(
        double external_force,
        double dt);

    void reset();

    const SingleAxisAdmittanceState & state() const;

private:
    SingleAxisAdmittanceParameters parameters_;
    SingleAxisAdmittanceState state_;
};

}  // namespace massage_motion

#endif  // MASSAGE_MOTION__SINGLE_AXIS_ADMITTANCE_HPP_
