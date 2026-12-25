#include "signals.hpp"

#include <cmath>
#include <stdexcept>

using nlohmann::json;

namespace esca::vehicle {

SignalTable::SignalTable(const json &mapping, const Dbc &dbc)
{
    port_ = mapping.value("port", "can0");
    for (const auto &[name, j] : mapping.at("signals").items()) {
        Mapped m;
        m.name = name;
        m.deadband = j.value("deadband", 0.0);
        if (j.contains("line")) {
            m.line = j["line"].get<std::string>();
            m.unit = "bool";
            m.v.stale = false;
        } else {
            const std::string dbcName = j.at("dbc").get<std::string>();
            const DbcSignal *s = dbc.find(dbcName, &m.canId);
            if (!s)
                throw std::invalid_argument("signal " + name + ": " + dbcName + " is not in the DBC");
            m.signal = *s;
            m.unit = j.value("unit", s->unit);
            m.periodNs = j.value("period_ms", 0ull) * 1'000'000ull;
        }
        signals_[name] = m;
    }
}

std::vector<uint32_t> SignalTable::canIds() const
{
    std::set<uint32_t> ids;
    for (const auto &[n, m] : signals_)
        if (m.line.empty())
            ids.insert(m.canId);
    return { ids.begin(), ids.end() };
}

std::vector<std::string> SignalTable::lines() const
{
    std::vector<std::string> out;
    for (const auto &[n, m] : signals_)
        if (!m.line.empty())
            out.push_back(m.line);
    return out;
}

const Mapped *SignalTable::get(const std::string &name) const
{
    const auto it = signals_.find(name);
    return it == signals_.end() ? nullptr : &it->second;
}

std::optional<Change> SignalTable::update(Mapped &m, double value, uint64_t tsNs, uint64_t nowNs)
{
    m.v.value = value;
    m.v.tsNs = tsNs;
    m.v.known = true;
    lastSeen_[m.name] = nowNs;
    if (m.everPublished && std::fabs(value - m.published) <= m.deadband)
        return std::nullopt;
    m.published = value;
    m.everPublished = true;
    return Change { m.name, value, tsNs };
}

std::vector<Change> SignalTable::onFrame(uint32_t id, const uint8_t *data, unsigned dlc, uint64_t tsNs, uint64_t nowNs)
{
    std::vector<Change> out;
    for (auto &[n, m] : signals_) {
        if (!m.line.empty() || m.canId != id)
            continue;
        const auto v = decode(m.signal, data, dlc);
        if (!v)
            continue;
        if (auto c = update(m, *v, tsNs, nowNs))
            out.push_back(*c);
    }
    return out;
}

std::vector<Change> SignalTable::onLine(const std::string &line, bool value, uint64_t tsNs, uint64_t nowNs)
{
    std::vector<Change> out;
    for (auto &[n, m] : signals_)
        if (m.line == line)
            if (auto c = update(m, value ? 1 : 0, tsNs, nowNs))
                out.push_back(*c);
    return out;
}

std::vector<std::pair<std::string, bool>> SignalTable::checkStale(uint64_t nowNs)
{
    std::vector<std::pair<std::string, bool>> out;
    for (auto &[n, m] : signals_) {
        if (!m.periodNs)
            continue;
        const auto seen = lastSeen_.find(n);
        const bool stale = seen == lastSeen_.end() || nowNs - seen->second > 3 * m.periodNs;
        if (stale != m.v.stale) {
            m.v.stale = stale;
            out.emplace_back(n, stale);
        }
    }
    return out;
}

} // namespace esca::vehicle
