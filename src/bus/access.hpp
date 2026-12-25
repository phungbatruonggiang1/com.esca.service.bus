// Ports, grants and rate limits of esca-busd (SDD-61).
//
// ports.d/*.json, one object per file:
//   {"name": "rs485-0", "kind": "serial", "node": "/dev/ttyTHS1",
//    "params": {"baud": 9600, "parity": "N", "stop": 1, "rs485": true}}
//   {"name": "can0", "kind": "can", "node": "can0", "vehicle": true}
//   {"name": "dio", "kind": "gpio", "node": "gpiochip0",
//    "lines": [{"name": "out1", "offset": 0, "dir": "out", "safe": 0, "class": "actuator"},
//              {"name": "in1", "offset": 1, "dir": "in", "edge": "both", "debounce_ms": 20}]}
//   {"name": "i2c-1", "kind": "i2c", "node": "/dev/i2c-1"}
//   {"name": "spi-0", "kind": "spi", "node": "/dev/spidev0.0", "params": {"speed_hz": 1000000, "mode": 0}}
//
// grants.json: user → {port or "port.line": "r" | "w" | "rw"}; "*" matches any port.

#pragma once

#include <chrono>
#include <deque>
#include <map>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

namespace esca::bus {

struct LineConfig {
    std::string name;
    unsigned offset = 0;
    bool output = false;
    int safe = 0;
    std::string cls = "actuator";
    std::string edge; ///< "", rising, falling, both
    unsigned debounceMs = 0;
};

struct PortConfig {
    std::string name, kind, node;
    bool vehicle = false;
    std::string cls; ///< guard class of writes: actuator by default, vehicle for vehicle ports
    nlohmann::json params = nlohmann::json::object();
    std::vector<LineConfig> lines;
};

/// Reads every *.json in `dirs` (later directories replace same-named ports).
std::vector<PortConfig> loadPorts(const std::vector<std::string> &dirs);
PortConfig parsePort(const nlohmann::json &j);

class Grants {
public:
    Grants() = default;
    explicit Grants(const nlohmann::json &j);
    /// `target` is a port ("rs485-0") or a line ("dio.out1"); a grant on the
    /// port covers its lines. root may do anything.
    bool allowed(const std::string &user, const std::string &target, bool write) const;

private:
    std::map<std::string, std::map<std::string, std::string>> grants_;
};

/// Writes per (user, port) per second.
class RateLimit {
public:
    explicit RateLimit(unsigned perSecond) : perSecond_(perSecond) {}
    bool take(const std::string &key, std::chrono::steady_clock::time_point now);

private:
    unsigned perSecond_;
    std::map<std::string, std::deque<std::chrono::steady_clock::time_point>> recent_;
};

} // namespace esca::bus
