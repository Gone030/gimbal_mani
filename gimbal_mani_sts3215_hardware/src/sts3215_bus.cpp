#include "gimbal_mani/hardware/sts3215_bus.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <sys/file.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <thread>

namespace gimbal_mani::hardware
{
namespace
{

constexpr std::uint8_t kHeader = 0xFF;
constexpr std::uint8_t kBroadcastId = 0xFE;
constexpr std::uint8_t kInstructionRead = 0x02;
constexpr std::uint8_t kInstructionWrite = 0x03;
constexpr std::uint8_t kInstructionSyncWrite = 0x83;
constexpr std::uint8_t kAddressTorqueEnable = 40;
constexpr std::uint8_t kAddressAcceleration = 41;
constexpr std::uint8_t kAddressGoalPosition = 42;
constexpr std::uint8_t kAddressPresentPosition = 56;

speed_t baudrate_to_termios(int baudrate)
{
    switch (baudrate)
    {
        case 9600:
            return B9600;
        case 19200:
            return B19200;
        case 38400:
            return B38400;
        case 57600:
            return B57600;
        case 115200:
            return B115200;
        case 500000:
            return B500000;
        case 1000000:
            return B1000000;
        default:
            return static_cast<speed_t>(0);
    }
}

std::string errno_message(const std::string &prefix)
{
    return prefix + ": " + std::strerror(errno);
}

}

Sts3215Bus::~Sts3215Bus()
{
    close();
}

bool Sts3215Bus::open(
    const std::string &port,
    int baudrate,
    int timeout_ms,
    std::string &error)
{
    close();

    const speed_t speed = baudrate_to_termios(baudrate);
    if (speed == static_cast<speed_t>(0))
    {
        error = "지원하지 않는 통신 속도: " + std::to_string(baudrate);
        return false;
    }

    fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0)
    {
        error = errno_message("시리얼 포트를 열 수 없음: " + port);
        return false;
    }
    if (::flock(fd_, LOCK_EX | LOCK_NB) != 0)
    {
        error = "다른 UI·복구 도구·ROS 실행이 시리얼 포트를 사용 중임";
        close();
        return false;
    }

    termios tty{};
    if (tcgetattr(fd_, &tty) != 0)
    {
        error = errno_message("시리얼 설정을 읽을 수 없음");
        close();
        return false;
    }

    cfmakeraw(&tty);
    cfsetispeed(&tty, speed);
    cfsetospeed(&tty, speed);
    tty.c_cflag |= CLOCAL | CREAD;
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CRTSCTS;
    tty.c_cflag &= ~PARENB;
    tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;

    if (tcsetattr(fd_, TCSANOW, &tty) != 0)
    {
        error = errno_message("시리얼 설정을 적용할 수 없음");
        close();
        return false;
    }

    timeout_ms_ = std::max(1, timeout_ms);
    tcflush(fd_, TCIOFLUSH);
    return true;
}

void Sts3215Bus::close()
{
    if (fd_ >= 0)
    {
        ::close(fd_);
        fd_ = -1;
    }
}

bool Sts3215Bus::is_open() const
{
    return fd_ >= 0;
}

std::uint8_t Sts3215Bus::checksum(const std::vector<std::uint8_t> &body)
{
    unsigned int sum = 0;
    for (const auto value : body)
    {
        sum += value;
    }
    return static_cast<std::uint8_t>(~sum & 0xFFU);
}

bool Sts3215Bus::write_all(
    const std::uint8_t *data,
    std::size_t size,
    std::string &error)
{
    std::size_t offset = 0;
    while (offset < size)
    {
        pollfd descriptor{fd_, POLLOUT, 0};
        const int ready = ::poll(&descriptor, 1, timeout_ms_);
        if (ready <= 0)
        {
            error = ready == 0 ? "시리얼 쓰기 시간 초과" : errno_message("시리얼 쓰기 대기 실패");
            return false;
        }

        const ssize_t written = ::write(fd_, data + offset, size - offset);
        if (written < 0)
        {
            if (errno == EAGAIN || errno == EINTR)
            {
                continue;
            }
            error = errno_message("시리얼 쓰기 실패");
            return false;
        }
        offset += static_cast<std::size_t>(written);
    }
    return true;
}

bool Sts3215Bus::write_packet(
    std::uint8_t id,
    std::uint8_t instruction,
    const std::vector<std::uint8_t> &parameters,
    std::string &error)
{
    if (!is_open())
    {
        error = "시리얼 포트가 열려 있지 않음";
        return false;
    }

    const std::uint8_t length = static_cast<std::uint8_t>(parameters.size() + 2U);
    std::vector<std::uint8_t> body{id, length, instruction};
    body.insert(body.end(), parameters.begin(), parameters.end());

    std::vector<std::uint8_t> packet{kHeader, kHeader};
    packet.insert(packet.end(), body.begin(), body.end());
    packet.push_back(checksum(body));

    tcflush(fd_, TCIFLUSH);
    if (!write_all(packet.data(), packet.size(), error))
    {
        return false;
    }
    if (tcdrain(fd_) != 0)
    {
        error = errno_message("시리얼 전송 완료 대기 실패");
        return false;
    }
    return true;
}

bool Sts3215Bus::read_byte(std::uint8_t &value, int timeout_ms, std::string &error)
{
    pollfd descriptor{fd_, POLLIN, 0};
    const int ready = ::poll(&descriptor, 1, timeout_ms);
    if (ready <= 0)
    {
        error = ready == 0 ? "서보 응답 시간 초과" : errno_message("시리얼 읽기 대기 실패");
        return false;
    }

    const ssize_t count = ::read(fd_, &value, 1);
    if (count != 1)
    {
        error = count < 0 ? errno_message("시리얼 읽기 실패") : "서보 응답이 중간에 끊김";
        return false;
    }
    return true;
}

bool Sts3215Bus::read_status(
    std::uint8_t expected_id,
    std::size_t expected_parameters,
    StatusPacket &status,
    std::string &error)
{
    const auto deadline = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(timeout_ms_);
    const auto next_byte = [&](std::uint8_t &value)
    {
        const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
            deadline - std::chrono::steady_clock::now()).count();
        if (remaining <= 0)
        {
            error = "기대 ID/길이의 서보 응답 시간 초과";
            return false;
        }
        return read_byte(value, static_cast<int>(remaining), error);
    };
    // 다른 ID 응답도 끝까지 소비해야 남은 바이트를 새 헤더로 오인하지 않는다.
    for (int packets = 0; packets < 32; ++packets)
    {
        bool first_header = false;
        bool found = false;
        std::uint8_t value = 0;
        for (int scanned = 0; scanned < 128; ++scanned)
        {
            if (!next_byte(value)) return false;
            if (first_header && value == kHeader)
            {
                found = true;
                break;
            }
            first_header = value == kHeader;
        }
        if (!found)
        {
            error = "STS3215 상태 패킷 헤더를 찾지 못함";
            return false;
        }
        std::uint8_t id = 0, length = 0, servo_error = 0;
        if (!next_byte(id) || !next_byte(length)) return false;
        if (length < 2)
        {
            error = "STS3215 상태 패킷 길이 오류";
            return false;
        }
        if (!next_byte(servo_error)) return false;
        std::vector<std::uint8_t> parameters(length - 2U);
        for (auto &parameter : parameters)
            if (!next_byte(parameter)) return false;
        std::uint8_t received_checksum = 0;
        if (!next_byte(received_checksum)) return false;
        std::vector<std::uint8_t> body{id, length, servo_error};
        body.insert(body.end(), parameters.begin(), parameters.end());
        if (checksum(body) != received_checksum)
        {
            error = "STS3215 상태 패킷 체크섬 불일치";
            return false;
        }
        if (id != expected_id) continue;
        // 기대 서보의 오류 플래그는 길이가 달라도 숨기지 않는다.
        if (servo_error != 0)
        {
            error = "STS3215 오류 플래그: " + std::to_string(servo_error);
            return false;
        }
        // 목표 레지스터 읽기 전에 남은 쓰기 ACK(파라미터 없음)는 건너뛴다.
        if (parameters.size() != expected_parameters) continue;
        status.id = id;
        status.error = servo_error;
        status.parameters = std::move(parameters);
        return true;
    }
    error = "기대 서보 응답 없이 패킷 수 제한 초과";
    return false;
}

bool Sts3215Bus::request(
    std::uint8_t id,
    std::uint8_t instruction,
    const std::vector<std::uint8_t> &parameters,
    StatusPacket &status,
    std::string &error)
{
    return write_packet(id, instruction, parameters, error) &&
           read_status(id,
               instruction == kInstructionRead && parameters.size() >= 2 ? parameters[1] : 0,
               status, error);
}

bool Sts3215Bus::read_position(
    std::uint8_t servo_id,
    std::uint16_t &position,
    std::string &error)
{
    StatusPacket status;
    if (!request(
            servo_id,
            kInstructionRead,
            {kAddressPresentPosition, 2},
            status,
            error))
    {
        return false;
    }
    if (status.parameters.size() != 2)
    {
        error = "현재 위치 응답 길이가 2바이트가 아님";
        return false;
    }
    position = static_cast<std::uint16_t>(status.parameters[0]) |
               static_cast<std::uint16_t>(status.parameters[1] << 8U);
    return true;
}

bool Sts3215Bus::write_torque(
    std::uint8_t servo_id,
    bool enabled,
    std::string &error)
{
    if (!write_packet(
        servo_id,
        kInstructionWrite,
        {kAddressTorqueEnable, static_cast<std::uint8_t>(enabled ? 1 : 0)},
        error))
        return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    bool actual = false;
    if (!read_torque(servo_id, actual, error))
        return false;
    if (actual != enabled)
    {
        error = "토크 기록 확인 실패";
        return false;
    }
    return true;
}

bool Sts3215Bus::read_torque(std::uint8_t servo_id, bool &enabled, std::string &error)
{
    StatusPacket status;
    if (!request(servo_id, kInstructionRead, {kAddressTorqueEnable, 1}, status, error))
        return false;
    if (status.parameters[0] > 1)
    {
        error = "토크 상태 응답이 올바르지 않음";
        return false;
    }
    enabled = status.parameters[0] == 1;
    return true;
}

bool Sts3215Bus::read_goal_and_torque(
    std::uint8_t servo_id, std::uint16_t &goal, bool &enabled, std::string &error)
{
    // 토크 레지스터부터 목표 위치까지 한 번에 읽는다.
    StatusPacket status;
    if (!request(servo_id, kInstructionRead, {kAddressTorqueEnable, 4}, status, error))
        return false;
    if (status.parameters[0] > 1)
    {
        error = "토크 상태 응답이 올바르지 않음";
        return false;
    }
    enabled = status.parameters[0] == 1;
    goal = static_cast<std::uint16_t>(status.parameters[2] | (status.parameters[3] << 8U));
    return true;
}

bool Sts3215Bus::read_drive_feedback(
    std::uint8_t servo_id, DriveFeedback &feedback, std::string &error)
{
    // 현재 위치(56)부터 모터 전류(69~70)까지 같은 응답으로 읽는다.
    StatusPacket status;
    if (!request(servo_id, kInstructionRead, {kAddressPresentPosition, 15}, status, error))
        return false;
    const auto word = [&status](std::size_t offset) {
        return static_cast<std::uint16_t>(
            status.parameters[offset] | (status.parameters[offset + 1] << 8U));
    };
    const auto signed_value = [](std::uint16_t value, int sign_bit) {
        const int sign = 1 << sign_bit;
        const int magnitude = value & (sign - 1);
        return value & sign ? -magnitude : magnitude;
    };
    feedback.position = word(0);
    feedback.speed = signed_value(word(2), 15);
    feedback.output_pwm = signed_value(word(4), 10);
    feedback.voltage = status.parameters[6];
    feedback.status = status.parameters[9];
    feedback.moving = status.parameters[10] != 0;
    feedback.internal_target = word(11);
    feedback.current = signed_value(word(13), 15);
    return true;
}

bool Sts3215Bus::write_goal_position_verified(
    std::uint8_t servo_id, std::uint16_t position, std::string &error)
{
    if (position > 4095)
    {
        error = "초기 위치가 원시 tick 범위 밖임";
        return false;
    }
    const std::vector<std::uint8_t> registers{kAddressGoalPosition,
        static_cast<std::uint8_t>(position & 0xFFU),
        static_cast<std::uint8_t>(position >> 8U)};
    return write_position_registers_verified(servo_id, registers, error);
}

bool Sts3215Bus::write_position_profile_verified(
    std::uint8_t servo_id, std::uint16_t position, std::uint16_t speed,
    std::uint8_t acceleration, std::string &error)
{
    if (position > 4095 || speed == 0 || speed > 3400 || acceleration == 0 || acceleration == 255)
    {
        error = "시작 위치·속도·가속도가 명령 범위 밖임";
        return false;
    }
    // 가속도부터 위치·시간·속도까지 한 명령으로 기록한다.
    const std::vector<std::uint8_t> registers{kAddressAcceleration, acceleration,
        static_cast<std::uint8_t>(position & 0xFFU),
        static_cast<std::uint8_t>(position >> 8U), 0, 0,
        static_cast<std::uint8_t>(speed & 0xFFU),
        static_cast<std::uint8_t>(speed >> 8U)};
    return write_position_registers_verified(servo_id, registers, error);
}

bool Sts3215Bus::write_position_registers_verified(
    std::uint8_t servo_id, const std::vector<std::uint8_t> &registers, std::string &error)
{
    if (!write_packet(servo_id, kInstructionWrite, registers, error))
        return false;
    // 쓰기 응답이 꺼진 서보도 있으므로 목표 레지스터를 다시 읽어 확인한다.
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    StatusPacket status;
    if (!request(servo_id, kInstructionRead,
            {registers.front(), static_cast<std::uint8_t>(registers.size() - 1)}, status, error))
        return false;
    if (!std::equal(status.parameters.begin(), status.parameters.end(), registers.begin() + 1))
    {
        error = "초기 위치 명령의 레지스터 기록 확인 실패";
        return false;
    }
    return true;
}

bool Sts3215Bus::sync_write_positions(
    const std::vector<std::pair<std::uint8_t, std::uint16_t>> &positions,
    std::string &error)
{
    if (positions.empty())
    {
        error = "동기 위치 명령에 서보가 없음";
        return false;
    }

    std::vector<std::uint8_t> parameters{kAddressGoalPosition, 2};
    parameters.reserve(2U + positions.size() * 3U);
    for (const auto &[id, position] : positions)
    {
        parameters.push_back(id);
        parameters.push_back(static_cast<std::uint8_t>(position & 0xFFU));
        parameters.push_back(static_cast<std::uint8_t>((position >> 8U) & 0xFFU));
    }
    return write_packet(kBroadcastId, kInstructionSyncWrite, parameters, error);
}

}
