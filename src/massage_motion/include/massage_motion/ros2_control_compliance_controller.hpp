#ifndef MASSAGE_MOTION__ROS2_CONTROL_COMPLIANCE_CONTROLLER_HPP_
#define MASSAGE_MOTION__ROS2_CONTROL_COMPLIANCE_CONTROLLER_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "controller_manager_msgs/srv/list_controllers.hpp"
#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "geometry_msgs/msg/wrench_stamped.hpp"
#include "rcl_interfaces/srv/get_parameters.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

#include "massage_motion/compliance_controller.hpp"
#include "massage_motion/execution_callback_executor.hpp"

namespace massage_motion
{

// 参数在构造时固定；时间单位 s，超时/周期须为有限正数。
struct Ros2ControlComplianceConfig
{
    std::vector<std::string> joint_names;
    std::string trajectory_controller{"jaka_s5_controller"};
    std::string admittance_controller{"massage_admittance_controller"};
    std::string controller_manager{"/controller_manager"};
    std::string joint_state_topic{"/joint_states"};
    std::string wrench_topic{"/massage_ft_broadcaster/wrench"};
    std::string reference_topic{"/massage_admittance_controller/joint_references"};
    std::string cartesian_reference_frame{"world"};
    std::string cartesian_tool_frame{"massage_tool_tip"};
    // 输入必须在传感器坐标系表达；监控前转换到控制坐标系和 TCP 取矩点。
    std::string wrench_sensor_frame{"massage_head_link"};
    // 只使用下层预加载的选轴，启动时通过参数读回核对，不动态修改控制器。
    std::array<bool, kCartesianDof> selected_axes{{false, false, true, false, false, false}};
    double service_timeout{3.0};
    double feedback_timeout{0.5};
    double transform_timeout{0.05};  // 等待消息时间点 TF 的最长时间，须 <= feedback_timeout。
    double monitor_period{0.01};
    // 接管期间硬上限与请求限值取较大值；单位分别为 N 和 N·m。
    double wrench_limit_arming_delay{1.0};  // 有限非负，0 表示立即使用请求限值。
    double startup_max_absolute_wrench{5.0};
    // 固定姿态启动偏置；不是随姿态变化的重力补偿。
    bool subtract_startup_wrench_bias{false};
};

// ros2_control 导纳适配器：管理控制权、即时关节参考和反馈保护。
// 不管理非零目标力，不提供严格接触释放或物理停稳确认。
// start/stop/reset 会阻塞至有界服务等待结束。回复/反馈由专用回调线程驱动。
class Ros2ControlComplianceController final : public IComplianceController
{
public:
    Ros2ControlComplianceController(
        rclcpp::Node::SharedPtr node, Ros2ControlComplianceConfig config);
    ~Ros2ControlComplianceController() override;

    ComplianceCapabilities capabilities() const override;
    ComplianceOperationResult start(const ComplianceRequest & request) override;
    ComplianceOperationResult stop() override;
    bool update_reference(const ComplianceReference & reference) override;
    ComplianceOperationResult update_reference_with_result(const ComplianceReference & reference) override;
    ComplianceFeedback feedback() const override;
    bool reset() override;
    ComplianceOperationResult reset_with_result() override;
    ComplianceStatus status() const override;
    ComplianceResult last_result() const;
    std::vector<double> current_joint_positions() const;

private:
    using SwitchController = controller_manager_msgs::srv::SwitchController;
    using ListControllers = controller_manager_msgs::srv::ListControllers;
    using GetParameters = rcl_interfaces::srv::GetParameters;
    enum class ControlOwner {kUnverified, kTrajectory, kAdmittance, kUnknown};
    enum class SwitchOutcome {kNotSent, kRejected, kConfirmed, kUnknown};
    struct SwitchResult
    {
        SwitchOutcome outcome{SwitchOutcome::kUnknown};
        std::string message;
        CommandDelivery delivery{CommandDelivery::kUnknown};
    };

    void receive_joint_state(const sensor_msgs::msg::JointState & message);
    void receive_wrench(const geometry_msgs::msg::WrenchStamped & message);
    void reject_feedback(const std::string & channel, const std::string & error);
    bool feedback_ready_locked(std::string & error) const;
    bool wait_for_initial_feedback(std::string & error);
    bool lookup_cartesian_position(
        std::array<double, 3> & position, std::string & error) const;
    std::string validate_source_time(const builtin_interfaces::msg::Time & stamp) const;
    ComplianceValidationResult validate_backend_contract(const ComplianceRequest & request);
    bool publish_reference_locked(
        const std::vector<double> & positions, const std::vector<double> & velocities,
        std::string & error);
    SwitchResult switch_controllers(bool activate_admittance);
    bool settle_pending_switch(std::string & error);
    ControlOwner read_control_owner(std::string & error);
    void monitor_loop();
    ComplianceOperationResult finish_stop(ComplianceResult result,
        ComplianceOperationEvidence evidence, bool stopping_command = true, bool monitor_completion = false);
    ComplianceOperationResult record_result(ComplianceResult result, ComplianceOperationEvidence evidence,
        bool monitor_completion = false);
    // Caller already owns data_mutex_; no TF/query/second lock is used for the DTO.
    ComplianceOperationResult operation_result_locked(
        ComplianceResult result, ComplianceOperationEvidence evidence) const;
    ComplianceOperationResult capture_result(ComplianceOperationEvidence evidence, bool consume_monitor_completion);
    static void apply_switch_evidence(ComplianceOperationEvidence & evidence, const SwitchResult & switched);

    rclcpp::Node::SharedPtr node_;
    Ros2ControlComplianceConfig config_;
    rclcpp::Logger logger_;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
    std::unique_ptr<ExecutionCallbackExecutor> callback_executor_;
    rclcpp::Client<SwitchController>::SharedPtr switch_client_;
    rclcpp::Client<ListControllers>::SharedPtr list_client_;
    rclcpp::Client<GetParameters>::SharedPtr parameter_client_;
    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectoryPoint>::SharedPtr reference_publisher_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_subscription_;
    rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_subscription_;

    // data_mutex_ 保护回调快照、有效性诊断、基准、请求身份和结果；监控只读快照。
    mutable std::mutex data_mutex_;
    std::condition_variable feedback_condition_;
    std::vector<double> latest_joint_positions_;
    std::array<double, kCartesianDof> latest_wrench_{};
    std::int64_t latest_joint_stamp_{-1};
    std::int64_t latest_wrench_stamp_{-1};
    std::chrono::steady_clock::time_point joint_receive_time_{};
    std::chrono::steady_clock::time_point wrench_receive_time_{};
    std::string joint_error_{"joint feedback not received"};
    std::string wrench_error_{"wrench feedback not received"};
    std::string feedback_fault_;  // active 期间首个无效反馈锁存，后续好样本不抹去故障。
    std::vector<double> baseline_joints_;
    std::array<double, 3> baseline_cartesian_{};
    std::array<double, kCartesianDof> baseline_wrench_{};
    ComplianceRequest active_request_;
    ComplianceResult last_result_;
    // Only this monitor run's terminal receipt; published under the existing
    // record_result data lock, consumed once by the STOP that joins that run.
    // No public last-evidence getter or cross-operation cache is provided.
    std::optional<ComplianceOperationResult> monitor_completion_;

    // operation_mutex_ 串行公共操作；监控不取此锁，避免 stop 持锁 join 死锁。
    mutable std::mutex operation_mutex_;
    // Sole business-association phase, owned by operation_mutex_. The original
    // active_request_ remains available to monitor/diagnostics after completion;
    // historical storage alone never associates a new operation with that ID.
    enum class RequestAssociation {kCurrent, kHistorical};
    RequestAssociation request_association_{RequestAssociation::kHistorical};
    // command_mutex_ 串行参考发布与切换；pending 仅由切换/显式恢复路径访问。
    std::mutex command_mutex_;
    rclcpp::Client<SwitchController>::SharedFuture pending_switch_;
    std::int64_t pending_switch_id_{0};
    std::thread monitor_thread_;
    std::atomic_bool stop_requested_{false};
    std::atomic<ControlOwner> owner_{ControlOwner::kUnverified};
    std::atomic<ComplianceStatus> status_{ComplianceStatus::kIdle};
};

}  // namespace massage_motion
#endif  // MASSAGE_MOTION__ROS2_CONTROL_COMPLIANCE_CONTROLLER_HPP_
