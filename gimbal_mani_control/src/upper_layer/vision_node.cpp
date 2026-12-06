#include <rclcpp/rclcpp.hpp>

#include <cmath>
#include <iomanip>
#include <optional>
#include <sstream>
#include <vector>

#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/image_encodings.hpp>
#include <std_msgs/msg/string.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <builtin_interfaces/msg/time.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>

#include <opencv2/opencv.hpp>
#include "gimbal_mani_interfaces/msg/arm_auto_debug.hpp"
#include "gimbal_mani_interfaces/msg/target_bearing_range.hpp"

class VisionNode : public rclcpp::Node
{
public:
    VisionNode() : Node("vision_node")
    {

        // 영상 입력을 시뮬레이션 또는 실기체 모드로 선택한다.
        input_mode_ = declare_parameter<std::string>("input_mode", "sim");

        // 시뮬레이션 영상 토픽을 지정한다.
        sim_image_topic_ = declare_parameter<std::string>("sim_image_topic", "/gimbal/camera/image_raw");
        const auto tracking_preview = declare_parameter<bool>("tracking_preview", false);

        // 실기체 카메라 장치를 지정한다.
        device_ = declare_parameter<std::string>("device", "/dev/video0");

        // 카메라 획득 주기와 타이머 주기를 지정한다.
        fps_ = declare_parameter<double>("fps", 30.0);
        target_frame_id_ = declare_parameter<std::string>("target_frame_id", "tof_link");
        target_center_offset_x_px_ = declare_parameter<int>("target_center_offset_x_px", -30);
        target_center_offset_y_px_ = declare_parameter<int>("target_center_offset_y_px", 0);
        param_cb_handle_ = add_on_set_parameters_callback(
            [this](const std::vector<rclcpp::Parameter> &params)
            {
                rcl_interfaces::msg::SetParametersResult result;
                result.successful = true;
                result.reason = "ok";

                for (const auto &param : params)
                {
                    if (param.get_name() == "target_center_offset_x_px")
                    {
                        target_center_offset_x_px_ = static_cast<int>(param.as_int());
                    }
                    else if (param.get_name() == "target_center_offset_y_px")
                    {
                        target_center_offset_y_px_ = static_cast<int>(param.as_int());
                    }
                }

                return result;
            });

        // 타겟과 거리 센서 토픽을 연결한다.
        tbr_pub_ = create_publisher<gimbal_mani_interfaces::msg::TargetBearingRange>(
            "/target", 10);

        tof_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
            "/gimbal/tof_distance", rclcpp::SensorDataQoS(),
            [this](const sensor_msgs::msg::LaserScan &msg)
            { on_tof_scan(msg); });

        command_sub_ = create_subscription<std_msgs::msg::String>(
            "/gimbal/tracker", 10,
            [this](const std_msgs::msg::String &msg)
            {
                target_color_ = msg.data;
            });

        // 입력 모드에 맞는 영상 경로를 시작한다.
        if (input_mode_ == "sim")
        {
            if (tracking_preview)
            {
                preview_pub_ = create_publisher<sensor_msgs::msg::Image>(
                    "/gimbal/camera/tracking_debug", rclcpp::SensorDataQoS());
                arm_debug_sub_ = create_subscription<gimbal_mani_interfaces::msg::ArmAutoDebug>(
                    "/arm/auto_debug", rclcpp::SensorDataQoS(),
                    [this](const gimbal_mani_interfaces::msg::ArmAutoDebug &msg)
                    {
                        arm_locked_ = msg.auto_enabled && msg.has_locked_object_point;
                        arm_status_at_ = now().seconds();
                    });
            }
            image_sub_ = create_subscription<sensor_msgs::msg::Image>(
                sim_image_topic_, rclcpp::SensorDataQoS(),
                [this](const sensor_msgs::msg::Image &msg)
                { on_sim_image(msg); });
            RCLCPP_INFO(get_logger(), "VISION_SIM ACTIVATE");
        }
        else if (input_mode_ == "real")
        {
            start_real_capture();
        }
        else
        {
            RCLCPP_FATAL(get_logger(), "Invalid input_mode: %s", input_mode_.c_str());
            throw std::runtime_error("invalid input_mode");
        }
    }

private:
    void on_sim_image(const sensor_msgs::msg::Image &msg)
    {
        cv_bridge::CvImagePtr cv_ptr;
        try
        {
            cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
        }
        catch (const cv_bridge::Exception &e)
        {
            RCLCPP_ERROR(get_logger(), "cv_bridge error: %s", e.what());
            return;
        }

        const cv::Point center(
            static_cast<int>(msg.width) / 2 + target_center_offset_x_px_,
            static_cast<int>(msg.height) / 2 + target_center_offset_y_px_);
        cv::Mat hsv_img, mask;
        if (target_color_ == "NONE")
        {
            publish_preview(*cv_ptr, center, mask);
            return;
        }

        cv::cvtColor(cv_ptr->image, hsv_img, cv::COLOR_BGR2HSV);

        if (target_color_ == "BLUE")
        {
            cv::inRange(hsv_img, cv::Scalar(100, 120, 70), cv::Scalar(140, 255, 255), mask);
        }
        else if (target_color_ == "GREEN")
        {
            cv::inRange(hsv_img, cv::Scalar(40, 120, 70), cv::Scalar(80, 255, 255), mask);
        }
        else
        { // RED
            cv::Mat mask1, mask2;
            cv::inRange(hsv_img, cv::Scalar(0, 120, 70), cv::Scalar(10, 255, 255), mask1);
            cv::inRange(hsv_img, cv::Scalar(170, 120, 70), cv::Scalar(180, 255, 255), mask2);
            mask = mask1 | mask2;
        }

        cv::Moments m = cv::moments(mask);
        if (m.m00 <= 1000)
        {
            publish_preview(*cv_ptr, center, mask);
            return;
        }

        const cv::Point detected(static_cast<int>(m.m10 / m.m00), static_cast<int>(m.m01 / m.m00));

        int error_x = center.x - detected.x;
        int error_y = center.y - detected.y;

        const int deadzone = 15;
        if (std::abs(error_x) < deadzone)
            error_x = 0;
        if (std::abs(error_y) < deadzone)
            error_y = 0;

        const double gain_yaw = 0.0005;
        const double gain_pitch = 0.00025;

        const double target_yaw = error_x * gain_yaw;
        const double target_pitch = -(error_y * gain_pitch);

        publish_target(target_yaw, target_pitch, tof_range_m_, 0.0);
        publish_preview(*cv_ptr, center, mask, detected);
    }

    void publish_preview(cv_bridge::CvImage &preview, const cv::Point &center, const cv::Mat &mask,
                         std::optional<cv::Point> detected = std::nullopt)
    {
        if (!preview_pub_ || preview_pub_->get_subscription_count() == 0)
            return;

        // 제어에서 사용한 색 영역과 중심을 복사 영상에만 표시한다.
        const cv::Scalar accent(110, 230, 180);
        if (detected)
        {
            std::vector<std::vector<cv::Point>> contours;
            cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
            cv::drawContours(preview.image, contours, -1, accent, 1, cv::LINE_AA);
            cv::circle(preview.image, *detected, 5, accent, 2, cv::LINE_AA);
        }
        cv::drawMarker(preview.image, center, cv::Scalar(0, 0, 0), cv::MARKER_CROSS, 18, 4, cv::LINE_AA);
        cv::drawMarker(preview.image, center, cv::Scalar(255, 255, 255), cv::MARKER_CROSS, 18, 1, cv::LINE_AA);

        const auto now_sec = now().seconds();
        const double arm_age = now_sec - arm_status_at_;
        const std::string arm = arm_age >= 0.0 && arm_age <= 0.5
            ? (arm_locked_ ? "LOCKED" : "UNLOCKED") : "--";
        const std::string tracking = target_color_ == "NONE" ? "MANUAL" : target_color_ +
            (detected ? " TRACKING" : " SEARCHING");
        std::ostringstream status;
        status << tracking << "   |   ARM " << arm << "   |   ToF ";
        const double tof_delta = (rclcpp::Time(preview.header.stamp) - rclcpp::Time(last_tof_stamp_)).seconds();
        if (has_tof_stamp_ && std::abs(tof_delta) <= 0.5)
            status << std::fixed << std::setprecision(2) << tof_range_m_ << " m";
        else
            status << "--";
        const auto text = status.str();
        const cv::Point text_start(10, 24);
        cv::putText(preview.image, text, text_start, cv::FONT_HERSHEY_SIMPLEX, 0.5,
                    cv::Scalar(0, 0, 0), 3, cv::LINE_AA);
        cv::putText(preview.image, text, text_start, cv::FONT_HERSHEY_SIMPLEX, 0.5,
                    cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
        preview_pub_->publish(*preview.toImageMsg());
    }

    void on_tof_scan(const sensor_msgs::msg::LaserScan &msg)
    {
        if (msg.ranges.empty())
            return;

        const float r0 = msg.ranges[0];
        if (!std::isfinite(r0))
            return;

        if (std::isfinite(msg.range_min) && r0 < msg.range_min)
            return;
        if (std::isfinite(msg.range_max) && r0 > msg.range_max)
            return;

        tof_range_m_ = static_cast<double>(r0);
        last_tof_stamp_ = msg.header.stamp;
        has_tof_stamp_ = true;
    }

    void start_real_capture()
    {
        cap_.open(device_, cv::CAP_V4L2);
        if (!cap_.isOpened())
        {
            RCLCPP_FATAL(get_logger(), "Failed to open device: %s", device_.c_str());
            throw std::runtime_error("failed to open video device");
        }

        const auto period_ms = static_cast<int>(1000.0 / std::max(1.0, fps_));
        timer_ = create_wall_timer(
            std::chrono::milliseconds(period_ms),
            [this]()
            { poll_real_frame(); });
    }

    void poll_real_frame()
    {
        cv::Mat frame;
        if (!cap_.read(frame) || frame.empty())
        {
            RCLCPP_WARN(get_logger(), "Failed to read frame");
            return;
        }

        // TODO:
        // - frame에서 타겟 검출/추정
        // - TargetBearingRange 채우기
        // publish_target(...)

    }

    void publish_target(double yaw, double pitch, double range, double object_yaw)
    {
        gimbal_mani_interfaces::msg::TargetBearingRange out;
        builtin_interfaces::msg::Time now_msg;
        const int64_t now_ns = this->get_clock()->now().nanoseconds();
        now_msg.sec = static_cast<int32_t>(now_ns / 1000000000LL);
        now_msg.nanosec = static_cast<uint32_t>(now_ns % 1000000000LL);
        out.header.stamp = has_tof_stamp_ ? last_tof_stamp_ : now_msg;
        out.header.frame_id = target_frame_id_;
        out.yaw = yaw;
        out.pitch = pitch;
        out.range = range;
        out.object_yaw = object_yaw;
        tbr_pub_->publish(out);
    }

private:
    // 노드 파라미터
    std::string input_mode_;
    std::string sim_image_topic_;
    std::string device_;
    std::string target_frame_id_;
    double fps_ = 30.0;
    int target_center_offset_x_px_ = 0;
    int target_center_offset_y_px_ = 0;

    std::string target_color_ = "NONE";
    double tof_range_m_ = std::numeric_limits<double>::quiet_NaN();
    builtin_interfaces::msg::Time last_tof_stamp_{};
    bool has_tof_stamp_{false};
    bool arm_locked_{false};
    double arm_status_at_{-1.0};


    // ROS 입출력 객체
    rclcpp::Publisher<gimbal_mani_interfaces::msg::TargetBearingRange>::SharedPtr tbr_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr preview_pub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Subscription<gimbal_mani_interfaces::msg::ArmAutoDebug>::SharedPtr arm_debug_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr command_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr tof_sub_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;

    // 실기체 영상 획득 객체
    cv::VideoCapture cap_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<VisionNode>());
    rclcpp::shutdown();
    return 0;
}
