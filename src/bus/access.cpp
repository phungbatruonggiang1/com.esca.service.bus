#include "access.hpp"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <stdexcept>

namespace fs = std::filesystem;
using nlohmann::json;

namespace esca::bus {

PortConfig parsePort(const json &j)
{
    PortConfig p;
    p.name = j.at("name").get<std::string>();
    p.kind = j.at("kind").get<std::string>();
    p.node = j.at("node").get<std::string>();
    if (p.kind != "serial" && p.kind != "can" && p.kind != "gpio" && p.kind != "i2c" && p.kind != "spi")
        throw std::invalid_argument("port " + p.name + ": kind must be serial, can, gpio, i2c or spi");
    p.vehicle = j.value("vehicle", false);
    p.cls = j.value("class", p.vehicle ? "vehicle" : "actuator");
    if (j.contains("params"))
        p.params = j["params"];
    if (j.contains("lines"))
        for (const auto &l : j["lines"]) {
            LineConfig c;
            c.name = l.at("name").get<std::string>();
            c.offset = l.at("offset").get<unsigned>();
            c.output = l.value("dir", "in") == "out";
            c.safe = l.value("safe", 0);
            c.cls = l.value("class", c.output ? "actuator" : "sensor");
            c.edge = l.value("edge", "");
            c.debounceMs = l.value("debounce_ms", 0u);
            p.lines.push_back(c);
        }
    return p;
}

std::vector<PortConfig> loadPorts(const std::vector<std::string> &dirs)
{
    std::map<std::string, PortConfig> byName;
    for (const auto &d : dirs) {
        std::error_code ec;
        std::vector<fs::path> files;
        for (const auto &e : fs::directory_iterator(d, ec))
            if (e.path().extension() == ".json")
                files.push_back(e.path());
        std::sort(files.begin(), files.end());
        for (const auto &f : files) {
            std::ifstream in(f);
            const PortConfig p = parsePort(json::parse(in));
            byName[p.name] = p;
        }
    }
    std::vector<PortConfig> out;
    for (auto &[n, p] : byName)
        out.push_back(std::move(p));
    return out;
}

Grants::Grants(const json &j)
{
    for (const auto &[user, targets] : j.items())
        for (const auto &[target, mode] : targets.items())
            grants_[user][target] = mode.get<std::string>();
}

bool Grants::allowed(const std::string &user, const std::string &target, bool write) const
{
    if (user == "root")
        return true;
    const auto u = grants_.find(user);
    if (u == grants_.end())
        return false;
    const std::string port = target.substr(0, target.find('.'));
    for (const std::string &key : { target, port, std::string("*") }) {
        const auto g = u->second.find(key);
        if (g == u->second.end())
            continue;
        return g->second.find(write ? 'w' : 'r') != std::string::npos;
    }
    return false;
}

bool RateLimit::take(const std::string &key, std::chrono::steady_clock::time_point now)
{
    auto &q = recent_[key];
    while (!q.empty() && now - q.front() >= std::chrono::seconds(1))
        q.pop_front();
    if (q.size() >= perSecond_)
        return false;
    q.push_back(now);
    return true;
}

} // namespace esca::bus
