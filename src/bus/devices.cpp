#include "devices.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <linux/can/error.h>
#include <linux/can/raw.h>
#include <linux/gpio.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <linux/serial.h>
#include <linux/spi/spidev.h>
#include <net/if.h>
#include <poll.h>
#include <stdexcept>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

namespace esca::bus {
namespace {

[[noreturn]] void fail(const std::string &what)
{
    throw std::runtime_error(what + ": " + std::strerror(errno));
}

speed_t speedFor(unsigned baud)
{
    switch (baud) {
    case 1200: return B1200;
    case 2400: return B2400;
    case 4800: return B4800;
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    }
    throw std::invalid_argument("unsupported baud rate " + std::to_string(baud));
}

} // namespace

Serial::Serial(const std::string &node, Options o) : opt_(o)
{
    fd_ = ::open(node.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0)
        fail("open " + node);
    termios t {};
    if (tcgetattr(fd_, &t) < 0)
        fail("tcgetattr " + node);
    cfmakeraw(&t);
    cfsetispeed(&t, speedFor(o.baud));
    cfsetospeed(&t, speedFor(o.baud));
    t.c_cflag |= CLOCAL | CREAD;
    t.c_cflag &= ~(PARENB | PARODD | CSTOPB | CRTSCTS);
    if (o.parity == 'E')
        t.c_cflag |= PARENB;
    else if (o.parity == 'O')
        t.c_cflag |= PARENB | PARODD;
    if (o.stopBits == 2)
        t.c_cflag |= CSTOPB;
    t.c_cc[VMIN] = 0;
    t.c_cc[VTIME] = 0;
    if (tcsetattr(fd_, TCSANOW, &t) < 0)
        fail("tcsetattr " + node);
    if (o.rs485) {
        serial_rs485 r {};
        r.flags = SER_RS485_ENABLED | SER_RS485_RTS_ON_SEND;
        if (ioctl(fd_, TIOCSRS485, &r) < 0)
            fail("RS-485 mode on " + node + " (wired with a GPIO instead?)");
    }
}

Serial::~Serial()
{
    if (fd_ >= 0)
        ::close(fd_);
}

void Serial::write(const std::vector<uint8_t> &data)
{
    std::size_t off = 0;
    while (off < data.size()) {
        const ssize_t n = ::write(fd_, data.data() + off, data.size() - off);
        if (n < 0) {
            if (errno == EAGAIN) {
                pollfd p { fd_, POLLOUT, 0 };
                ::poll(&p, 1, 100);
                continue;
            }
            fail("serial write");
        }
        off += static_cast<std::size_t>(n);
    }
    tcdrain(fd_);
}

std::vector<uint8_t> Serial::read(std::size_t max, int timeoutMs)
{
    std::vector<uint8_t> out(max);
    pollfd p { fd_, POLLIN, 0 };
    if (::poll(&p, 1, timeoutMs) <= 0)
        return {};
    const ssize_t n = ::read(fd_, out.data(), max);
    out.resize(n > 0 ? static_cast<std::size_t>(n) : 0);
    return out;
}

Can::Can(const std::string &interface)
{
    fd_ = ::socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
    if (fd_ < 0)
        fail("CAN socket");
    ifreq ifr {};
    std::strncpy(ifr.ifr_name, interface.c_str(), IFNAMSIZ - 1);
    if (ioctl(fd_, SIOCGIFINDEX, &ifr) < 0)
        fail("no CAN interface " + interface);
    const can_err_mask_t mask = CAN_ERR_BUSOFF | CAN_ERR_CRTL | CAN_ERR_RESTARTED | CAN_ERR_BUSERROR;
    setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_ERR_FILTER, &mask, sizeof mask);
    const int on = 1;
    setsockopt(fd_, SOL_SOCKET, SO_TIMESTAMP, &on, sizeof on);
    sockaddr_can addr {};
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (::bind(fd_, reinterpret_cast<sockaddr *>(&addr), sizeof addr) < 0)
        fail("bind " + interface);
}

Can::~Can()
{
    if (fd_ >= 0)
        ::close(fd_);
}

void Can::send(uint32_t id, const std::vector<uint8_t> &data)
{
    if (data.size() > 8)
        throw std::invalid_argument("a classic CAN frame carries at most 8 bytes");
    can_frame f {};
    f.can_id = id > 0x7FF ? (id | CAN_EFF_FLAG) : id;
    f.can_dlc = static_cast<uint8_t>(data.size());
    std::memcpy(f.data, data.data(), data.size());
    if (::write(fd_, &f, sizeof f) != sizeof f)
        fail("CAN send");
}

bool Can::receive(can_frame &frame, uint64_t &tsNs)
{
    char control[CMSG_SPACE(sizeof(timeval))];
    iovec iov { &frame, sizeof frame };
    msghdr msg {};
    msg.msg_iov = &iov;
    msg.msg_iovlen = 1;
    msg.msg_control = control;
    msg.msg_controllen = sizeof control;
    const ssize_t n = ::recvmsg(fd_, &msg, 0);
    if (n < static_cast<ssize_t>(sizeof frame))
        return false;
    tsNs = 0;
    for (cmsghdr *c = CMSG_FIRSTHDR(&msg); c; c = CMSG_NXTHDR(&msg, c))
        if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SO_TIMESTAMP) {
            timeval tv;
            std::memcpy(&tv, CMSG_DATA(c), sizeof tv);
            tsNs = uint64_t(tv.tv_sec) * 1'000'000'000ull + uint64_t(tv.tv_usec) * 1000ull;
        }
    if (frame.can_id & CAN_ERR_FLAG) {
        ++errors_;
        if (frame.can_id & CAN_ERR_BUSOFF)
            busOff_ = true;
        if (frame.can_id & CAN_ERR_RESTARTED)
            busOff_ = false;
        return receive(frame, tsNs); // error frames are counted, not delivered
    }
    return true;
}

GpioLine::GpioLine(const std::string &chip, unsigned offset, Direction dir, bool initial, const std::string &edge,
                   unsigned debounceMs, const std::string &consumer)
{
    const std::string node = chip.rfind("/dev/", 0) == 0 ? chip : "/dev/" + chip;
    const int cfd = ::open(node.c_str(), O_RDWR | O_CLOEXEC);
    if (cfd < 0)
        fail("open " + node);
    gpio_v2_line_request req {};
    req.offsets[0] = offset;
    req.num_lines = 1;
    std::strncpy(req.consumer, consumer.c_str(), sizeof req.consumer - 1);
    if (dir == Direction::Output) {
        req.config.flags = GPIO_V2_LINE_FLAG_OUTPUT;
        req.config.num_attrs = 1;
        req.config.attrs[0].attr.id = GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES;
        req.config.attrs[0].attr.values = initial ? 1 : 0;
        req.config.attrs[0].mask = 1;
    } else {
        req.config.flags = GPIO_V2_LINE_FLAG_INPUT;
        if (edge == "rising" || edge == "both")
            req.config.flags |= GPIO_V2_LINE_FLAG_EDGE_RISING;
        if (edge == "falling" || edge == "both")
            req.config.flags |= GPIO_V2_LINE_FLAG_EDGE_FALLING;
        if (debounceMs) {
            req.config.num_attrs = 1;
            req.config.attrs[0].attr.id = GPIO_V2_LINE_ATTR_ID_DEBOUNCE;
            req.config.attrs[0].attr.debounce_period_us = debounceMs * 1000;
            req.config.attrs[0].mask = 1;
        }
    }
    const int r = ioctl(cfd, GPIO_V2_GET_LINE_IOCTL, &req);
    ::close(cfd);
    if (r < 0)
        fail("request line " + std::to_string(offset) + " on " + node);
    fd_ = req.fd;
}

GpioLine::~GpioLine()
{
    if (fd_ >= 0)
        ::close(fd_);
}

void GpioLine::set(bool value)
{
    gpio_v2_line_values v {};
    v.mask = 1;
    v.bits = value ? 1 : 0;
    if (ioctl(fd_, GPIO_V2_LINE_SET_VALUES_IOCTL, &v) < 0)
        fail("set line");
}

bool GpioLine::get()
{
    gpio_v2_line_values v {};
    v.mask = 1;
    if (ioctl(fd_, GPIO_V2_LINE_GET_VALUES_IOCTL, &v) < 0)
        fail("get line");
    return v.bits & 1;
}

bool GpioLine::readEdge(bool &rising, uint64_t &tsNs)
{
    gpio_v2_line_event e {};
    if (::read(fd_, &e, sizeof e) != sizeof e)
        return false;
    rising = e.id == GPIO_V2_LINE_EVENT_RISING_EDGE;
    tsNs = e.timestamp_ns;
    return true;
}

std::vector<uint8_t> i2cTransfer(const std::string &node, uint16_t addr, const std::vector<uint8_t> &write,
                                 std::size_t readLen)
{
    const int fd = ::open(node.c_str(), O_RDWR | O_CLOEXEC);
    if (fd < 0)
        fail("open " + node);
    std::vector<uint8_t> in(readLen);
    std::vector<uint8_t> out(write);
    i2c_msg msgs[2];
    int n = 0;
    if (!out.empty())
        msgs[n++] = { addr, 0, static_cast<uint16_t>(out.size()), out.data() };
    if (readLen)
        msgs[n++] = { addr, I2C_M_RD, static_cast<uint16_t>(readLen), in.data() };
    i2c_rdwr_ioctl_data data { msgs, static_cast<uint32_t>(n) };
    const int r = n ? ioctl(fd, I2C_RDWR, &data) : 0;
    ::close(fd);
    if (r < 0)
        fail("I2C transfer to 0x" + std::to_string(addr));
    return in;
}

std::vector<uint8_t> spiTransfer(const std::string &node, uint32_t speedHz, uint8_t mode, const std::vector<uint8_t> &write)
{
    const int fd = ::open(node.c_str(), O_RDWR | O_CLOEXEC);
    if (fd < 0)
        fail("open " + node);
    ioctl(fd, SPI_IOC_WR_MODE, &mode);
    std::vector<uint8_t> in(write.size());
    spi_ioc_transfer t {};
    t.tx_buf = reinterpret_cast<uintptr_t>(write.data());
    t.rx_buf = reinterpret_cast<uintptr_t>(in.data());
    t.len = static_cast<uint32_t>(write.size());
    t.speed_hz = speedHz;
    t.bits_per_word = 8;
    const int r = ioctl(fd, SPI_IOC_MESSAGE(1), &t);
    ::close(fd);
    if (r < 0)
        fail("SPI transfer on " + node);
    return in;
}

} // namespace esca::bus
