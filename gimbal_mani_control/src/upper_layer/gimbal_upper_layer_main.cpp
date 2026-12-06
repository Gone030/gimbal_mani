#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>
#include <std_msgs/msg/string.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "gimbal_mani_interfaces/msg/target_bearing_range.hpp"
#include "gimbal_mani_interfaces/msg/gimbal_manual_cmd.hpp"

class GimbalUpperLayerMain : public rclcpp::Node
{
public:
    GimbalUpperLayerMain() : Node("gimbal_upper_layer_main")
    {
        traj_pub_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
            "/joint_trajectory_in/gimbal", 10);

        tracker_cmd_sub_ = create_subscription<std_msgs::msg::String>(
            "/gimbal/tracker", 10,
            [this](const std_msgs::msg::String &msg)
            {
                tracker_cmd_ = msg.data; // "NONE" / "RED" / "GREEN" / "BLUE"
            });

        manual_cmd_sub_ = create_subscription<gimbal_mani_interfaces::msg::GimbalManualCmd>(
            "/gimbal/manual", 10,
            [this](const gimbal_mani_interfaces::msg::GimbalManualCmd &msg)
            {
                manual_pitch_ = msg.pitch;
                manual_yaw_ = msg.yaw;
            });

        tbr_sub_ = create_subscription<gimbal_mani_interfaces::msg::TargetBearingRange>(
            "/target", 10,
            [this](const gimbal_mani_interfaces::msg::TargetBearingRange &msg)
            {
                vision_yaw_delta_ = msg.yaw;
                vision_pitch_delta_ = msg.pitch;
                has_new_vision_cmd_ = true;
            });

        demo_controls_ = declare_parameter<bool>("demo_controls", false);
        if (demo_controls_)
        {
            create_demo_services();
        }

        timer_ = create_wall_timer(
            std::chrono::milliseconds(50),
            [this]()
            { main_loop(); });
    }

private:
    using Trigger = std_srvs::srv::Trigger;
    static constexpr const char *kYawJoint = "gimbal_yaw_servo_joint";
    static constexpr const char *kPitchJoint = "gimbal_pitch_servo_joint";
    static constexpr double kYawLimit = 3.1416;
    static constexpr double kPitchLimit = 1.5708;
    static constexpr double kJogStep = 0.02;

    void create_demo_services()
    {
        tracker_pub_ = create_publisher<std_msgs::msg::String>("/gimbal/tracker", 10);
        joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states", rclcpp::SensorDataQoS(),
            [this](const sensor_msgs::msg::JointState &state)
            {
                for (std::size_t i = 0; i < std::min(state.name.size(), state.position.size()); ++i)
                {
                    if (!std::isfinite(state.position[i]))
                        continue;
                    if (state.name[i] == kYawJoint)
                        measured_yaw_ = state.position[i];
                    else if (state.name[i] == kPitchJoint)
                        measured_pitch_ = state.position[i];
                }
            });
        demo_services_.push_back(create_service<Trigger>(
            "/gimbal/demo/reset",
            [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response)
            {
                set_manual_target(0.0, 0.0);
                response->success = true;
                response->message = "카메라 중앙 복귀를 시작했습니다.";
            }));
        const auto add_jog = [this](const std::string &direction, double yaw_delta, double pitch_delta)
        {
            demo_services_.push_back(create_service<Trigger>(
                "/gimbal/demo/" + direction,
                [this, yaw_delta, pitch_delta](const Trigger::Request::SharedPtr,
                                             Trigger::Response::SharedPtr response)
                {
                    if (!measured_yaw_ || !measured_pitch_)
                    {
                        response->message = "짐벌 관절 상태를 기다리는 중입니다.";
                        return;
                    }
                    // 추적 중 수동 조작을 시작하면 현재 화면에서 이어서 움직인다.
                    const double yaw = is_manual_mode() ? manual_yaw_ : *measured_yaw_;
                    const double pitch = is_manual_mode() ? manual_pitch_ : *measured_pitch_;
                    set_manual_target(yaw + yaw_delta, pitch + pitch_delta);
                    response->success = true;
                }));
        };
        add_jog("up", 0.0, -kJogStep);
        add_jog("down", 0.0, kJogStep);
        add_jog("left", kJogStep, 0.0);
        add_jog("right", -kJogStep, 0.0);
    }

    void set_manual_target(double yaw, double pitch)
    {
        if (!is_manual_mode())
        {
            tracker_cmd_ = "NONE";
            std_msgs::msg::String command;
            command.data = "NONE";
            tracker_pub_->publish(command);
        }
        has_new_vision_cmd_ = false;
        manual_yaw_ = std::clamp(yaw, -kYawLimit, kYawLimit);
        manual_pitch_ = std::clamp(pitch, -kPitchLimit, kPitchLimit);
    }

    bool is_manual_mode() const
    {
        return tracker_cmd_ == "NONE";
    }

    void main_loop()
    {
        const bool manual = is_manual_mode();

        if (manual)
        {
            commanded_yaw_ = manual_yaw_;
            commanded_pitch_ = manual_pitch_;
            has_new_vision_cmd_ = false;
        }
        else
        {
            if (has_new_vision_cmd_)
            {
                commanded_yaw_ += vision_yaw_delta_;
                commanded_pitch_ += vision_pitch_delta_;
                if (demo_controls_)
                {
                    commanded_yaw_ = std::clamp(commanded_yaw_, -kYawLimit, kYawLimit);
                    commanded_pitch_ = std::clamp(commanded_pitch_, -kPitchLimit, kPitchLimit);
                }
                has_new_vision_cmd_ = false;
            }
        }
        publish_traj(commanded_yaw_, commanded_pitch_);
    }

    void publish_traj(double yaw, double pitch)
    {
        trajectory_msgs::msg::JointTrajectory traj;

        traj.joint_names = {kYawJoint, kPitchJoint};

        trajectory_msgs::msg::JointTrajectoryPoint p;
        p.positions = {yaw, pitch};
        p.time_from_start.sec = 0;
        p.time_from_start.nanosec = 100000000; // temp

        traj.points.push_back(p);
        traj_pub_->publish(traj);
    }

    std::string tracker_cmd_ = "NONE";
    double vision_yaw_delta_ = 0.0;
    double vision_pitch_delta_ = 0.0;
    bool has_new_vision_cmd_ = false;

    double manual_yaw_ = 0.0;
    double manual_pitch_ = 0.0;
    double commanded_yaw_ = 0.0;
    double commanded_pitch_ = 0.0;
    bool demo_controls_ = false;
    std::optional<double> measured_yaw_;
    std::optional<double> measured_pitch_;

    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr traj_pub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr tracker_cmd_sub_;
    rclcpp::Subscription<gimbal_mani_interfaces::msg::GimbalManualCmd>::SharedPtr manual_cmd_sub_;
    rclcpp::Subscription<gimbal_mani_interfaces::msg::TargetBearingRange>::SharedPtr tbr_sub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr tracker_pub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
    std::vector<rclcpp::Service<Trigger>::SharedPtr> demo_services_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<GimbalUpperLayerMain>());
    rclcpp::shutdown();
    return 0;
}
