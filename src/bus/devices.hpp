// The kernel interfaces esca-busd owns (SDD-61): serial ports (termios,
// RS-485 direction by the UART), SocketCAN, GPIO through the v2 character
// device uAPI, i2c-dev and spidev. Each class opens its node once and is the
// only user of it on the board.

#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include <linux/can.h>

namespace esca::bus {

class Serial {
public:
    struct Options {
        unsigned baud = 9600;
        char parity = 'N'; ///< N, E or O
        int stopBits = 1;
        bool rs485 = false; ///< drive the transceiver direction with RTS
    };
    Serial(const std::string &node, Options o);
    ~Serial();
    int fd() const { return fd_; }
    unsigned baud() const { return opt_.baud; }
    void write(const std::vector<uint8_t> &data);
    std::vector<uint8_t> read(std::size_t max, int timeoutMs);

private:
    int fd_ = -1;
    Options opt_;
};

class Can {
public:
    explicit Can(const std::string &interface);
    ~Can();
    int fd() const { return fd_; }
    void send(uint32_t id, const std::vector<uint8_t> &data);
    /// Reads one frame if one is waiting; false when none.
    bool receive(can_frame &frame, uint64_t &tsNs);
    /// Error counters from the last error frames.
    uint64_t errors() const { return errors_; }
    bool busOff() const { return busOff_; }

private:
    int fd_ = -1;
    uint64_t errors_ = 0;
    bool busOff_ = false;
};

/// One GPIO line requested through /dev/gpiochipN (uAPI v2).
class GpioLine {
public:
    enum class Direction { Input, Output };
    GpioLine(const std::string &chip, unsigned offset, Direction dir, bool initial, const std::string &edge,
             unsigned debounceMs, const std::string &consumer);
    ~GpioLine();
    void set(bool value);
    bool get();
    /// fd that becomes readable on edges (inputs with an edge only).
    int eventFd() const { return fd_; }
    /// Reads one edge event; returns false when none.
    bool readEdge(bool &rising, uint64_t &tsNs);

private:
    int fd_ = -1;
};

std::vector<uint8_t> i2cTransfer(const std::string &node, uint16_t addr, const std::vector<uint8_t> &write,
                                 std::size_t readLen);
std::vector<uint8_t> spiTransfer(const std::string &node, uint32_t speedHz, uint8_t mode,
                                 const std::vector<uint8_t> &write);

} // namespace esca::bus
