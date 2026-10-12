#include "socketcan.h"

#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <stdexcept>

SocketCan::SocketCan(const std::string &channel)
{
    const unsigned index = if_nametoindex(channel.c_str());
    if (index == 0) {
        throw std::runtime_error("no CAN interface " + channel);
    }
    fd_ = socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK, CAN_RAW);
    if (fd_ < 0) {
        throw std::runtime_error(std::string("socket: ") + std::strerror(errno));
    }
    sockaddr_can addr{};
    addr.can_family = AF_CAN;
    addr.can_ifindex = static_cast<int>(index);
    if (bind(fd_, reinterpret_cast<sockaddr *>(&addr), sizeof addr) < 0) {
        const std::string why = std::strerror(errno);
        close(fd_);
        throw std::runtime_error("bind " + channel + ": " + why);
    }
}

SocketCan::~SocketCan()
{
    close(fd_);
}

bool SocketCan::receive(uint32_t &id, uint8_t &len, uint8_t data[8])
{
    can_frame f{};
    for (;;) {
        const ssize_t n = read(fd_, &f, sizeof f);
        if (n != static_cast<ssize_t>(sizeof f)) {
            return false;
        }
        if ((f.can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG)) != 0 || f.len > 8) {
            continue;
        }
        id = f.can_id & CAN_SFF_MASK;
        len = f.len;
        std::memcpy(data, f.data, len);
        return true;
    }
}

int SocketCan::send(uint32_t id, uint8_t len, const uint8_t data[8])
{
    can_frame f{};
    f.can_id = id & CAN_SFF_MASK;
    f.len = len;
    std::memcpy(f.data, data, len);
    return write(fd_, &f, sizeof f) == static_cast<ssize_t>(sizeof f) ? 0 : -1;
}
