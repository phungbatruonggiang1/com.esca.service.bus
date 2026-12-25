#include "dbc.hpp"

#include <fstream>
#include <regex>
#include <sstream>
#include <stdexcept>

namespace esca::vehicle {

namespace {
// BO_ 2364540158 EEC1: 8 Engine
const std::regex kMessage(R"(^\s*BO_\s+(\d+)\s+(\w+)\s*:\s*(\d+)\s+\S+)");
// SG_ EngineSpeed : 24|16@1+ (0.125,0) [0|8031.875] "rpm" Vector__XXX
// SG_ Mode m1 : 8|8@1+ (1,0) [0|255] "" ECU
const std::regex kSignal(
    R"re(^\s*SG_\s+(\w+)\s*(M|m\d+)?\s*:\s*(\d+)\|(\d+)@([01])([+-])\s*\(\s*([-+0-9.eE]+)\s*,\s*([-+0-9.eE]+)\s*\)\s*\[\s*([-+0-9.eE]+)\s*\|\s*([-+0-9.eE]+)\s*\]\s*"([^"]*)")re");
} // namespace

Dbc Dbc::parse(const std::string &text)
{
    Dbc dbc;
    std::istringstream in(text);
    std::string line;
    DbcMessage *current = nullptr;
    unsigned n = 0;
    while (std::getline(in, line)) {
        ++n;
        std::smatch m;
        if (std::regex_search(line, m, kMessage)) {
            const uint64_t raw = std::stoull(m[1]);
            DbcMessage msg;
            msg.extended = raw & 0x80000000u;
            msg.id = static_cast<uint32_t>(raw & 0x1FFFFFFFu);
            msg.name = m[2];
            msg.dlc = static_cast<unsigned>(std::stoul(m[3]));
            if (msg.dlc > 8)
                throw std::invalid_argument("line " + std::to_string(n) + ": only classic CAN (8 bytes) is decoded");
            current = &(dbc.messages_[msg.id] = msg);
        } else if (std::regex_search(line, m, kSignal)) {
            if (!current)
                throw std::invalid_argument("line " + std::to_string(n) + ": SG_ outside a BO_");
            DbcSignal s;
            s.name = m[1];
            s.multiplexed = m[2].matched && m[2].str() != "M";
            s.startBit = static_cast<unsigned>(std::stoul(m[3]));
            s.length = static_cast<unsigned>(std::stoul(m[4]));
            s.littleEndian = m[5] == "1";
            s.isSigned = m[6] == "-";
            s.scale = std::stod(m[7]);
            s.offset = std::stod(m[8]);
            s.min = std::stod(m[9]);
            s.max = std::stod(m[10]);
            s.unit = m[11];
            if (s.length == 0 || s.length > 64)
                throw std::invalid_argument("line " + std::to_string(n) + ": signal " + s.name + " has a bad length");
            current->signals.push_back(s);
        } else if (line.find_first_not_of(" \t\r") != std::string::npos && line.find_first_of(" \t") != 0) {
            current = nullptr; // a new top-level keyword ends the message
        }
    }
    return dbc;
}

Dbc Dbc::load(const std::string &path)
{
    std::ifstream in(path);
    if (!in)
        throw std::invalid_argument("cannot read " + path);
    std::stringstream ss;
    ss << in.rdbuf();
    return parse(ss.str());
}

const DbcSignal *Dbc::find(const std::string &signal, uint32_t *id) const
{
    for (const auto &[mid, msg] : messages_)
        for (const auto &s : msg.signals)
            if (s.name == signal) {
                if (id)
                    *id = mid;
                return &s;
            }
    return nullptr;
}

int64_t extractRaw(const DbcSignal &s, const uint8_t *data, unsigned dlc)
{
    uint64_t v = 0;
    if (s.littleEndian) {
        // Bit k of the signal is bit (start + k) counting from byte 0 bit 0.
        for (unsigned k = 0; k < s.length; ++k) {
            const unsigned bit = s.startBit + k;
            if (bit / 8 < dlc && (data[bit / 8] >> (bit % 8) & 1))
                v |= uint64_t(1) << k;
        }
    } else {
        // Motorola: the start bit is the most significant bit; walk down
        // within a byte, then to bit 7 of the next byte.
        unsigned bit = s.startBit;
        for (unsigned k = 0; k < s.length; ++k) {
            v <<= 1;
            if (bit / 8 < dlc && (data[bit / 8] >> (bit % 8) & 1))
                v |= 1;
            bit = (bit % 8 == 0) ? bit + 15 : bit - 1;
        }
    }
    if (s.isSigned && s.length < 64 && (v >> (s.length - 1) & 1))
        v |= ~uint64_t(0) << s.length;
    return static_cast<int64_t>(v);
}

std::optional<double> decode(const DbcSignal &s, const uint8_t *data, unsigned dlc)
{
    if (s.multiplexed)
        return std::nullopt;
    // Last byte the signal touches.
    unsigned last;
    if (s.littleEndian) {
        last = (s.startBit + s.length - 1) / 8;
    } else {
        unsigned bit = s.startBit;
        for (unsigned k = 1; k < s.length; ++k)
            bit = (bit % 8 == 0) ? bit + 15 : bit - 1;
        last = bit / 8;
    }
    if (last >= dlc)
        return std::nullopt;
    const int64_t raw = extractRaw(s, data, dlc);
    const double value = s.isSigned ? double(raw) : double(static_cast<uint64_t>(raw));
    return value * s.scale + s.offset;
}

} // namespace esca::vehicle
