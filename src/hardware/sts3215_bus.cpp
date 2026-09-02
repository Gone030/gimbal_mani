#include "gimbal_mani/hardware/sts3215_bus.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <sstream>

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
    StatusPacket &status,
    std::string &error)
{
    bool first_header = false;
    std::uint8_t value = 0;

    // 전송 에코나 잡음이 있더라도 다음 0xFF 0xFF 헤더까지 건너뛴다.
    for (int scanned = 0; scanned < 128; ++scanned)
    {
        if (!read_byte(value, timeout_ms_, error))
        {
            return false;
        }
        if (first_header && value == kHeader)
        {
            break;
        }
        first_header = value == kHeader;
        if (scanned == 127)
        {
            error = "STS3215 상태 패킷 헤더를 찾지 못함";
            return false;
        }
    }

    std::uint8_t id = 0;
    std::uint8_t length = 0;
    std::uint8_t servo_error = 0;
    if (!read_byte(id, timeout_ms_, error) ||
        !read_byte(length, timeout_ms_, error) ||
        !read_byte(servo_error, timeout_ms_, error))
    {
        return false;
    }

    if (id != expected_id || length < 2)
    {
        std::ostringstream stream;
        stream << "예상하지 않은 상태 패킷: id=" << static_cast<int>(id)
               << ", length=" << static_cast<int>(length);
        error = stream.str();
        return false;
    }

    const std::size_t parameter_count = static_cast<std::size_t>(length - 2U);
    std::vector<std::uint8_t> parameters(parameter_count);
    for (auto &parameter : parameters)
    {
        if (!read_byte(parameter, timeout_ms_, error))
        {
            return false;
        }
    }

    std::uint8_t received_checksum = 0;
    if (!read_byte(received_checksum, timeout_ms_, error))
    {
        return false;
    }

    std::vector<std::uint8_t> body{id, length, servo_error};
    body.insert(body.end(), parameters.begin(), parameters.end());
    if (checksum(body) != received_checksum)
    {
        error = "STS3215 상태 패킷 체크섬 불일치";
        return false;
    }

    status.id = id;
    status.error = servo_error;
    status.parameters = std::move(parameters);
    if (servo_error != 0)
    {
        error = "STS3215 오류 플래그: " + std::to_string(servo_error);
        return false;
    }
    return true;
}

bool Sts3215Bus::request(
    std::uint8_t id,
    std::uint8_t instruction,
    const std::vector<std::uint8_t> &parameters,
    StatusPacket &status,
    std::string &error)
{
    return write_packet(id, instruction, parameters, error) &&
           read_status(id, status, error);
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
    return write_packet(
        servo_id,
        kInstructionWrite,
        {kAddressTorqueEnable, static_cast<std::uint8_t>(enabled ? 1 : 0)},
        error);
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
