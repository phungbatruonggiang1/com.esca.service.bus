// The part of the DBC format esca-vehicled needs (SDD-62): BO_ messages and
// their SG_ signals, with Intel (@1) and Motorola (@0) bit order, signed or
// unsigned raw values, scale, offset, range and unit. Multiplexed signals,
// value tables and attributes are read past, not used.

#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace esca::vehicle {

struct DbcSignal {
    std::string name;
    unsigned startBit = 0; ///< as written in the DBC
    unsigned length = 0;
    bool littleEndian = true; ///< @1 Intel, @0 Motorola
    bool isSigned = false;
    double scale = 1, offset = 0, min = 0, max = 0;
    std::string unit;
    bool multiplexed = false; ///< "m<n>" signals are skipped by decode
};

struct DbcMessage {
    uint32_t id = 0; ///< without the extended flag
    bool extended = false;
    std::string name;
    unsigned dlc = 8;
    std::vector<DbcSignal> signals;
};

class Dbc {
public:
    static Dbc parse(const std::string &text); ///< throws std::invalid_argument with the line
    static Dbc load(const std::string &path);

    const std::map<uint32_t, DbcMessage> &messages() const { return messages_; }
    /// The message and signal with that signal name, or nullptr.
    const DbcSignal *find(const std::string &signal, uint32_t *id = nullptr) const;

private:
    std::map<uint32_t, DbcMessage> messages_;
};

/// Raw bits of `s` in `data` (at most 8 bytes), sign-extended if signed.
int64_t extractRaw(const DbcSignal &s, const uint8_t *data, unsigned dlc);
/// Physical value, or nothing when the frame is too short for the signal.
std::optional<double> decode(const DbcSignal &s, const uint8_t *data, unsigned dlc);

} // namespace esca::vehicle
