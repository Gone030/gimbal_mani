#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace gimbal_mani::hardware
{

class Sts3215Bus
{
public:
    Sts3215Bus() = default;
    ~Sts3215Bus();

    Sts3215Bus(const Sts3215Bus &) = delete;
    Sts3215Bus &operator=(const Sts3215Bus &) = delete;

    bool open(const std::string &port, int baudrate, int timeout_ms, std::string &error);
    void close();
    bool is_open() const;

    bool read_position(std::uint8_t servo_id, std::uint16_t &position, std::string &error);
    bool write_torque(std::uint8_t servo_id, bool enabled, std::string &error);
    bool write_goal_position_verified(
        std::uint8_t servo_id, std::uint16_t position, std::string &error);
    bool sync_write_positions(
        const std::vector<std::pair<std::uint8_t, std::uint16_t>> &positions,
        std::string &error);

private:
    struct StatusPacket
    {
        std::uint8_t id{0};
        std::uint8_t error{0};
        std::vector<std::uint8_t> parameters;
    };

    static std::uint8_t checksum(const std::vector<std::uint8_t> &body);
    bool write_packet(
        std::uint8_t id,
        std::uint8_t instruction,
        const std::vector<std::uint8_t> &parameters,
        std::string &error);
    bool request(
        std::uint8_t id,
        std::uint8_t instruction,
        const std::vector<std::uint8_t> &parameters,
        StatusPacket &status,
        std::string &error);
    bool read_status(
        std::uint8_t expected_id, std::size_t expected_parameters,
        StatusPacket &status, std::string &error);
    bool write_all(const std::uint8_t *data, std::size_t size, std::string &error);
    bool read_byte(std::uint8_t &value, int timeout_ms, std::string &error);

    int fd_{-1};
    int timeout_ms_{100};
};

}
