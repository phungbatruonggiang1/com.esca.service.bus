// Modbus RTU master, written out rather than taken from libmodbus so the
// frames can be tested byte for byte and the port stays owned by esca-busd.
//
// Function codes: 1 coils, 2 discrete inputs, 3 holding registers, 4 input
// registers (read); 5 single coil, 6 single register, 15 coils, 16 registers
// (write). Frames are address, function, data, CRC-16 (0xA001, low byte first).

#pragma once

#include <chrono>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace esca::bus::modbus {

enum class Table { Coil, Discrete, Holding, Input };
Table tableFrom(const std::string &name); ///< "coil", "discrete", "holding", "input"; throws

uint16_t crc16(const uint8_t *data, std::size_t n);

/// A Modbus exception reply or a malformed one.
struct Error : std::runtime_error {
    using std::runtime_error::runtime_error;
};

std::vector<uint8_t> readRequest(uint8_t unit, Table table, uint16_t addr, uint16_t count);
std::vector<uint8_t> writeRequest(uint8_t unit, Table table, uint16_t addr, const std::vector<uint16_t> &values);

/// Bytes the reply to `request` has when it is not an exception.
std::size_t expectedReplySize(const std::vector<uint8_t> &request);

/// Checks address, function, CRC and exception; returns the values read
/// (one per coil/register) for read requests, nothing for writes.
std::vector<uint16_t> parseReply(const std::vector<uint8_t> &request, const std::vector<uint8_t> &reply);

/// Time for one character at `baud` with 11 bits per character, and the
/// 3.5-character silence that ends a frame (fixed 1.75 ms above 19200 baud).
std::chrono::microseconds charTime(unsigned baud);
std::chrono::microseconds frameGap(unsigned baud);

/// One transaction on an open serial fd: waits the gap, writes the request,
/// reads the reply within `timeout`. Throws Error on timeout or bad reply.
std::vector<uint16_t> transact(int fd, unsigned baud, const std::vector<uint8_t> &request,
                               std::chrono::milliseconds timeout);

} // namespace esca::bus::modbus
