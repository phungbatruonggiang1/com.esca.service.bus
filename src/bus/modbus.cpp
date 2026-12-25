#include "modbus.hpp"

#include <poll.h>
#include <thread>
#include <unistd.h>

namespace esca::bus::modbus {

Table tableFrom(const std::string &name)
{
    if (name == "coil") return Table::Coil;
    if (name == "discrete") return Table::Discrete;
    if (name == "holding") return Table::Holding;
    if (name == "input") return Table::Input;
    throw std::invalid_argument("table must be coil, discrete, holding or input");
}

uint16_t crc16(const uint8_t *data, std::size_t n)
{
    uint16_t crc = 0xFFFF;
    for (std::size_t i = 0; i < n; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b)
            crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
    }
    return crc;
}

namespace {

void appendCrc(std::vector<uint8_t> &f)
{
    const uint16_t c = crc16(f.data(), f.size());
    f.push_back(static_cast<uint8_t>(c & 0xFF));
    f.push_back(static_cast<uint8_t>(c >> 8));
}

void put16(std::vector<uint8_t> &f, uint16_t v)
{
    f.push_back(static_cast<uint8_t>(v >> 8));
    f.push_back(static_cast<uint8_t>(v & 0xFF));
}

uint8_t readFunction(Table t)
{
    switch (t) {
    case Table::Coil: return 1;
    case Table::Discrete: return 2;
    case Table::Holding: return 3;
    case Table::Input: return 4;
    }
    return 0;
}

} // namespace

std::vector<uint8_t> readRequest(uint8_t unit, Table table, uint16_t addr, uint16_t count)
{
    const bool bits = table == Table::Coil || table == Table::Discrete;
    if (count == 0 || count > (bits ? 2000 : 125))
        throw std::invalid_argument("count out of range for this table");
    std::vector<uint8_t> f { unit, readFunction(table) };
    put16(f, addr);
    put16(f, count);
    appendCrc(f);
    return f;
}

std::vector<uint8_t> writeRequest(uint8_t unit, Table table, uint16_t addr, const std::vector<uint16_t> &values)
{
    if (table == Table::Discrete || table == Table::Input)
        throw std::invalid_argument("discrete inputs and input registers cannot be written");
    if (values.empty())
        throw std::invalid_argument("nothing to write");
    std::vector<uint8_t> f { unit };
    if (values.size() == 1) {
        f.push_back(table == Table::Coil ? 5 : 6);
        put16(f, addr);
        put16(f, table == Table::Coil ? (values[0] ? 0xFF00 : 0x0000) : values[0]);
    } else if (table == Table::Coil) {
        if (values.size() > 1968)
            throw std::invalid_argument("too many coils");
        f.push_back(15);
        put16(f, addr);
        put16(f, static_cast<uint16_t>(values.size()));
        const std::size_t bytes = (values.size() + 7) / 8;
        f.push_back(static_cast<uint8_t>(bytes));
        std::vector<uint8_t> packed(bytes, 0);
        for (std::size_t i = 0; i < values.size(); ++i)
            if (values[i])
                packed[i / 8] |= static_cast<uint8_t>(1u << (i % 8));
        f.insert(f.end(), packed.begin(), packed.end());
    } else {
        if (values.size() > 123)
            throw std::invalid_argument("too many registers");
        f.push_back(16);
        put16(f, addr);
        put16(f, static_cast<uint16_t>(values.size()));
        f.push_back(static_cast<uint8_t>(values.size() * 2));
        for (uint16_t v : values)
            put16(f, v);
    }
    appendCrc(f);
    return f;
}

std::size_t expectedReplySize(const std::vector<uint8_t> &req)
{
    const uint8_t fn = req.at(1);
    const uint16_t count = static_cast<uint16_t>(req.at(4) << 8 | req.at(5));
    switch (fn) {
    case 1:
    case 2: return 5 + (count + 7) / 8;
    case 3:
    case 4: return 5 + count * 2u;
    default: return 8; // 5, 6, 15, 16 echo address and value/count
    }
}

std::vector<uint16_t> parseReply(const std::vector<uint8_t> &req, const std::vector<uint8_t> &rep)
{
    if (rep.size() < 5)
        throw Error("short reply");
    if (crc16(rep.data(), rep.size() - 2) != static_cast<uint16_t>(rep[rep.size() - 2] | rep[rep.size() - 1] << 8))
        throw Error("bad CRC");
    if (rep[0] != req[0])
        throw Error("reply from another unit");
    if (rep[1] == (req[1] | 0x80))
        throw Error("exception " + std::to_string(rep[2]) +
                    (rep[2] == 1 ? " (illegal function)" : rep[2] == 2 ? " (illegal address)"
                     : rep[2] == 3 ? " (illegal value)" : rep[2] == 4 ? " (device failure)" : ""));
    if (rep[1] != req[1])
        throw Error("reply to another function");
    const uint8_t fn = req[1];
    const uint16_t count = static_cast<uint16_t>(req[4] << 8 | req[5]);
    std::vector<uint16_t> out;
    if (fn == 1 || fn == 2) {
        for (uint16_t i = 0; i < count; ++i)
            out.push_back((rep.at(3 + i / 8) >> (i % 8)) & 1);
    } else if (fn == 3 || fn == 4) {
        if (rep[2] != count * 2)
            throw Error("wrong byte count");
        for (uint16_t i = 0; i < count; ++i)
            out.push_back(static_cast<uint16_t>(rep[3 + 2 * i] << 8 | rep[4 + 2 * i]));
    }
    return out;
}

std::chrono::microseconds charTime(unsigned baud) { return std::chrono::microseconds(11'000'000 / baud); }

std::chrono::microseconds frameGap(unsigned baud)
{
    return baud > 19200 ? std::chrono::microseconds(1750) : std::chrono::microseconds(charTime(baud).count() * 7 / 2);
}

std::vector<uint16_t> transact(int fd, unsigned baud, const std::vector<uint8_t> &request,
                               std::chrono::milliseconds timeout)
{
    std::this_thread::sleep_for(frameGap(baud));
    // Drop anything left from a late reply to an earlier request.
    uint8_t junk[256];
    while (::read(fd, junk, sizeof junk) > 0) {
    }
    std::size_t off = 0;
    while (off < request.size()) {
        const ssize_t n = ::write(fd, request.data() + off, request.size() - off);
        if (n < 0)
            throw Error("write failed");
        off += static_cast<std::size_t>(n);
    }
    std::vector<uint8_t> reply;
    const std::size_t want = expectedReplySize(request);
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (reply.size() < want) {
        // An exception reply is 5 bytes: stop as soon as one is complete.
        if (reply.size() >= 5 && (reply[1] & 0x80))
            break;
        const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now());
        if (left.count() <= 0)
            throw Error("timeout");
        pollfd p { fd, POLLIN, 0 };
        if (::poll(&p, 1, static_cast<int>(left.count())) <= 0)
            throw Error("timeout");
        uint8_t buf[256];
        const ssize_t n = ::read(fd, buf, sizeof buf);
        if (n > 0)
            reply.insert(reply.end(), buf, buf + n);
    }
    return parseReply(request, reply);
}

} // namespace esca::bus::modbus
