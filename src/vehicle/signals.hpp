// Named vehicle signals (SDD-62): the mapping file chooses which DBC signals
// and DIO lines the platform sees, under which names, and how often each is
// expected. A signal not refreshed within 3 periods is stale.

#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "dbc.hpp"

namespace esca::vehicle {

struct SignalValue {
    double value = 0;
    uint64_t tsNs = 0; ///< frame or edge time
    bool known = false;
    bool stale = true;
};

struct Mapped {
    std::string name;
    std::string unit;
    std::string line;        ///< "dio.in2" for a DIO signal, empty for CAN
    uint32_t canId = 0;
    DbcSignal signal;        ///< for CAN signals
    uint64_t periodNs = 0;   ///< 0: never stale (DIO lines, event messages)
    double deadband = 0;     ///< smaller changes are not published
    SignalValue v;
    double published = 0;
    bool everPublished = false;
};

struct Change {
    std::string name;
    double value;
    uint64_t tsNs;
};

class SignalTable {
public:
    /// Throws std::invalid_argument for a mapping that names an unknown DBC signal.
    SignalTable(const nlohmann::json &mapping, const Dbc &dbc);

    const std::string &port() const { return port_; }
    std::vector<uint32_t> canIds() const;
    std::vector<std::string> lines() const;
    const std::map<std::string, Mapped> &signals() const { return signals_; }
    const Mapped *get(const std::string &name) const;

    /// A frame arrived; returns the signals whose published value moved.
    /// `nowNs` is the monotonic receive time used for staleness.
    std::vector<Change> onFrame(uint32_t id, const uint8_t *data, unsigned dlc, uint64_t tsNs, uint64_t nowNs);
    std::vector<Change> onLine(const std::string &line, bool value, uint64_t tsNs, uint64_t nowNs);
    /// Signals whose stale flag flipped since the last call.
    std::vector<std::pair<std::string, bool>> checkStale(uint64_t nowNs);

private:
    std::optional<Change> update(Mapped &m, double value, uint64_t tsNs, uint64_t nowNs);
    std::string port_;
    std::map<std::string, Mapped> signals_;
    std::map<std::string, uint64_t> lastSeen_; ///< monotonic receive time per name
};

} // namespace esca::vehicle
