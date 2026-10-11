#include <gtest/gtest.h>
#include <array>
#include <atomic>
#include <chrono>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>
#include <poll.h>
#include <pty.h>
#include <unistd.h>
#include "gimbal_mani/hardware/sts3215_hardware.hpp"

namespace
{
using gimbal_mani::hardware::Sts3215Hardware;
using Callback = hardware_interface::CallbackReturn;

// 실제 USB 대신 가상 직렬 포트에서 레지스터 응답을 제공한다.
class ServoEmulator
{
public:
    ServoEmulator()
    {
        char name[128]{};
        if (openpty(&master_, &slave_, name, nullptr, nullptr) != 0)
            throw std::runtime_error("가상 직렬 포트 생성 실패");
        path = name;
        for (auto &r : registers_)
        {
            r[56] = 0;
            r[57] = 8;
        }
        worker_ = std::thread([this] { run(); });
    }
    ~ServoEmulator()
    {
        running_ = false;
        worker_.join();
        close(master_);
        close(slave_);
    }
    void position(int id, int tick)
    {
        std::lock_guard<std::mutex> guard(mutex_);
        registers_[id - 1][56] = tick & 255;
        registers_[id - 1][57] = tick >> 8;
    }
    int reg(int id, int address)
    {
        std::lock_guard<std::mutex> guard(mutex_);
        return registers_[id - 1][address];
    }
    std::string path;
    std::atomic<bool> reject_goal{false};
    // 1: 이전 ID+쓰기 ACK, 2: 다른 ID만, 3: 오류 플래그, 4: 체크섬 손상.
    std::atomic<int> response_mode{0};
private:
    void run()
    {
        std::vector<unsigned char> packet;
        while (running_)
        {
            pollfd descriptor{master_, POLLIN, 0};
            if (poll(&descriptor, 1, 10) <= 0) continue;
            unsigned char byte;
            if (::read(master_, &byte, 1) != 1) continue;
            packet.push_back(byte);
            if (packet.size() < 4 || packet.size() < static_cast<size_t>(packet[3]) + 4)
                continue;
            const int id = packet[2], instruction = packet[4];
            if (id >= 1 && id <= 6 && packet.size() >= 8)
            {
                std::lock_guard<std::mutex> guard(mutex_);
                auto &r = registers_[id - 1];
                const int address = packet[5];
                if (instruction == 3 && !(reject_goal && address == 42))
                    for (size_t i = 6; i + 1 < packet.size(); ++i)
                        r[address + i - 6] = packet[i];
                if (instruction == 2)
                {
                    const int count = packet[6];
                    const auto emit = [&](int response_id, int flag,
                                          const std::vector<unsigned char> &values, bool corrupt)
                    {
                        std::vector<unsigned char> output{255, 255,
                            static_cast<unsigned char>(response_id),
                            static_cast<unsigned char>(values.size() + 2),
                            static_cast<unsigned char>(flag)};
                        output.insert(output.end(), values.begin(), values.end());
                        unsigned sum = 0;
                        for (size_t i = 2; i < output.size(); ++i) sum += output[i];
                        output.push_back(static_cast<unsigned char>(~sum) ^ (corrupt ? 1 : 0));
                        ::write(master_, output.data(), output.size());
                    };
                    const int mode = response_mode;
                    if (mode == 1 || mode == 2)
                        emit(id == 6 ? 5 : 6, 0, {0, 8}, false);
                    if (mode == 2)
                    {
                        packet.clear();
                        continue;
                    }
                    if (mode == 1) emit(id, 0, {}, false);
                    std::vector<unsigned char> values;
                    for (int i = 0; i < count; ++i) values.push_back(r[address + i]);
                    emit(id, mode == 3 ? 32 : 0, values, mode == 4);
                }
            }
            packet.clear();
        }
    }
    int master_{-1}, slave_{-1};
    std::atomic<bool> running_{true};
    std::thread worker_;
    std::mutex mutex_;
    std::array<std::array<unsigned char, 80>, 6> registers_{};
};

hardware_interface::HardwareInfo info(const std::string &port)
{
    hardware_interface::HardwareInfo result;
    result.name = "mock_arm";
    result.type = "system";
    result.hardware_parameters = {{"port", port}, {"baudrate", "1000000"},
        {"timeout_ms", "100"}, {"calibrated", "true"}};
    for (int id = 1; id <= 6; ++id)
    {
        hardware_interface::ComponentInfo joint;
        joint.name = "joint_" + std::to_string(id);
        joint.type = "joint";
        joint.parameters = {{"id", std::to_string(id)}, {"home_tick", "2048"},
            {"direction", "1"}, {"min_tick", "1000"}, {"max_tick", "3000"}, {"ros_home", "0"}};
        hardware_interface::InterfaceInfo p, v;
        p.name = "position";
        v.name = "velocity";
        joint.command_interfaces = {p};
        joint.state_interfaces = {p, v};
        result.joints.push_back(joint);
    }
    return result;
}

TEST(Sts3215Lifecycle, InitialPositionAndShutdown)
{
    ServoEmulator mock;
    mock.position(6, 23);
    Sts3215Hardware hardware;
    rclcpp_lifecycle::State state;
    auto config = info(mock.path);
    config.joints[5].parameters["home_tick"] = "4080";
    config.joints[5].parameters["min_tick"] = "4000";
    config.joints[5].parameters["max_tick"] = "300";
    ASSERT_EQ(hardware.on_init(config), Callback::SUCCESS);
    ASSERT_EQ(hardware.on_configure(state), Callback::SUCCESS);
    ASSERT_EQ(hardware.on_activate(state), Callback::SUCCESS);
    for (int id = 1; id <= 6; ++id)
    {
        EXPECT_EQ(mock.reg(id, 42) + 256 * mock.reg(id, 43), id == 6 ? 23 : 2048);
        EXPECT_EQ(mock.reg(id, 40), 1);
    }
    ASSERT_EQ(hardware.on_shutdown(state), Callback::SUCCESS);
    for (int id = 1; id <= 6; ++id) EXPECT_EQ(mock.reg(id, 40), 0);
}

TEST(Sts3215Lifecycle, FeedbackMarginOnlyAllowsInitialInwardReturn)
{
    ServoEmulator mock;
    mock.position(3, 2110);
    auto config = info(mock.path);
    config.joints[2].parameters["home_tick"] = "2097";
    config.joints[2].parameters["max_tick"] = "2107";
    config.joints[2].parameters["feedback_max_tick"] = "2112";
    Sts3215Hardware hardware;
    rclcpp_lifecycle::State state;
    ASSERT_EQ(hardware.on_init(config), Callback::SUCCESS);
    ASSERT_EQ(hardware.on_configure(state), Callback::SUCCESS);
    ASSERT_EQ(hardware.on_activate(state), Callback::SUCCESS);
    auto commands = hardware.export_command_interfaces();
    const auto write = [&] {
        return hardware.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.02));
    };
    EXPECT_EQ(write(), hardware_interface::return_type::OK);
    const double radians_per_tick = gimbal_mani::hardware::kTwoPi / 4096.0;
    commands[2].set_value(11 * radians_per_tick);
    EXPECT_EQ(write(), hardware_interface::return_type::OK);
    commands[2].set_value(10 * radians_per_tick);
    EXPECT_EQ(write(), hardware_interface::return_type::OK);
    // 범위 진입 뒤에는 측정 여유를 목표 명령으로 사용할 수 없다.
    commands[2].set_value(11 * radians_per_tick);
    EXPECT_EQ(write(), hardware_interface::return_type::ERROR);
    for (int id = 1; id <= 6; ++id) EXPECT_EQ(mock.reg(id, 40), 0);
}

TEST(Sts3215Lifecycle, BoundedHoldFromFeedbackMarginKeepsTorque)
{
    ServoEmulator mock;
    mock.position(3, 2097);
    auto config = info(mock.path);
    config.joints[2].parameters["home_tick"] = "2097";
    config.joints[2].parameters["max_tick"] = "2107";
    config.joints[2].parameters["feedback_max_tick"] = "2112";
    Sts3215Hardware hardware;
    rclcpp_lifecycle::State state;
    ASSERT_EQ(hardware.on_init(config), Callback::SUCCESS);
    ASSERT_EQ(hardware.on_configure(state), Callback::SUCCESS);
    ASSERT_EQ(hardware.on_activate(state), Callback::SUCCESS);
    mock.position(3, 2108);
    EXPECT_EQ(hardware.read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.02)),
              hardware_interface::return_type::OK);
    auto commands = hardware.export_command_interfaces();
    // 정지 제한 계산과 같은 작은 안쪽 여유로 2107틱 명령을 검증한다.
    commands[2].set_value((10.0 - 1e-6) * gimbal_mani::hardware::kTwoPi / 4096.0);
    EXPECT_EQ(hardware.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.02)),
              hardware_interface::return_type::OK);
    for (int id = 1; id <= 6; ++id) EXPECT_EQ(mock.reg(id, 40), 1);
    EXPECT_EQ(hardware.on_shutdown(state), Callback::SUCCESS);
}

TEST(Sts3215Lifecycle, FeedbackAboveMarginIsRejected)
{
    ServoEmulator mock;
    mock.position(3, 2113);
    auto config = info(mock.path);
    config.joints[2].parameters["home_tick"] = "2097";
    config.joints[2].parameters["max_tick"] = "2107";
    config.joints[2].parameters["feedback_max_tick"] = "2112";
    Sts3215Hardware hardware;
    rclcpp_lifecycle::State state;
    ASSERT_EQ(hardware.on_init(config), Callback::SUCCESS);
    EXPECT_EQ(hardware.on_configure(state), Callback::FAILURE);
    for (int id = 1; id <= 6; ++id) EXPECT_EQ(mock.reg(id, 40), 0);
}

TEST(Sts3215Lifecycle, FailedInitialGoalNeverEnablesTorque)
{
    ServoEmulator mock;
    mock.reject_goal = true;
    Sts3215Hardware hardware;
    rclcpp_lifecycle::State state;
    ASSERT_EQ(hardware.on_init(info(mock.path)), Callback::SUCCESS);
    ASSERT_EQ(hardware.on_configure(state), Callback::SUCCESS);
    EXPECT_EQ(hardware.on_activate(state), Callback::FAILURE);
    for (int id = 1; id <= 6; ++id) EXPECT_EQ(mock.reg(id, 40), 0);
}

TEST(Sts3215Lifecycle, ReadErrorDisablesEveryServo)
{
    ServoEmulator mock;
    Sts3215Hardware hardware;
    rclcpp_lifecycle::State state;
    ASSERT_EQ(hardware.on_init(info(mock.path)), Callback::SUCCESS);
    ASSERT_EQ(hardware.on_configure(state), Callback::SUCCESS);
    ASSERT_EQ(hardware.on_activate(state), Callback::SUCCESS);
    mock.position(6, 999);
    EXPECT_EQ(hardware.read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.02)),
        hardware_interface::return_type::ERROR);
    for (int id = 1; id <= 6; ++id) EXPECT_EQ(mock.reg(id, 40), 0);
    mock.position(6, 2048);
    EXPECT_EQ(hardware.read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.02)),
        hardware_interface::return_type::ERROR);
    EXPECT_EQ(hardware.on_activate(state), Callback::FAILURE);
}

TEST(Sts3215Lifecycle, InvalidCommandDisablesEveryServo)
{
    ServoEmulator mock;
    Sts3215Hardware hardware;
    rclcpp_lifecycle::State state;
    ASSERT_EQ(hardware.on_init(info(mock.path)), Callback::SUCCESS);
    ASSERT_EQ(hardware.on_configure(state), Callback::SUCCESS);
    ASSERT_EQ(hardware.on_activate(state), Callback::SUCCESS);
    auto commands = hardware.export_command_interfaces();
    commands[5].set_value(10.0);
    EXPECT_EQ(hardware.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.02)),
        hardware_interface::return_type::ERROR);
    for (int id = 1; id <= 6; ++id) EXPECT_EQ(mock.reg(id, 40), 0);
}

TEST(Sts3215Lifecycle, DestructionDisablesEveryServo)
{
    ServoEmulator mock;
    {
        Sts3215Hardware hardware;
        rclcpp_lifecycle::State state;
        ASSERT_EQ(hardware.on_init(info(mock.path)), Callback::SUCCESS);
        ASSERT_EQ(hardware.on_configure(state), Callback::SUCCESS);
        ASSERT_EQ(hardware.on_activate(state), Callback::SUCCESS);
    }
    for (int id = 1; id <= 6; ++id) EXPECT_EQ(mock.reg(id, 40), 0);
}

TEST(Sts3215Bus, ForeignPacketAndWriteAckAreConsumed)
{
    ServoEmulator mock;
    mock.response_mode = 1;
    gimbal_mani::hardware::Sts3215Bus bus;
    std::string error;
    ASSERT_TRUE(bus.open(mock.path, 1000000, 100, error));
    std::uint16_t position = 0;
    ASSERT_TRUE(bus.read_position(5, position, error)) << error;
    EXPECT_EQ(position, 2048);
    EXPECT_TRUE(bus.write_goal_position_verified(5, 23, error)) << error;
    EXPECT_TRUE(bus.write_torque(5, false, error)) << error;
}

TEST(Sts3215Bus, ForeignPacketsCannotSatisfyRead)
{
    ServoEmulator mock;
    mock.response_mode = 2;
    gimbal_mani::hardware::Sts3215Bus bus;
    std::string error;
    ASSERT_TRUE(bus.open(mock.path, 1000000, 40, error));
    std::uint16_t position = 123;
    const auto start = std::chrono::steady_clock::now();
    EXPECT_FALSE(bus.read_position(5, position, error));
    EXPECT_EQ(position, 123);
    EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::milliseconds(200));
}

TEST(Sts3215Bus, ServoErrorAndBadChecksumRemainFailures)
{
    ServoEmulator mock;
    gimbal_mani::hardware::Sts3215Bus bus;
    std::string error;
    ASSERT_TRUE(bus.open(mock.path, 1000000, 100, error));
    std::uint16_t position = 123;
    mock.response_mode = 3;
    EXPECT_FALSE(bus.read_position(5, position, error));
    EXPECT_NE(error.find("오류 플래그"), std::string::npos);
    mock.response_mode = 4;
    EXPECT_FALSE(bus.read_position(5, position, error));
    EXPECT_NE(error.find("체크섬"), std::string::npos);
    EXPECT_EQ(position, 123);
}
}
