// esca-busd: the one owner of CAN, RS-485/232, UART, I2C, SPI, GPIO and DIO
// (SDD-61). D-Bus: vn.sparc.esca.Bus1.

#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <pwd.h>
#include <sys/epoll.h>
#include <thread>
#include <unistd.h>

#include <nlohmann/json.hpp>

#include <esca/core/core.hpp>

#include <esca/bus/can_ring.hpp>
#include "access.hpp"
#include "devices.hpp"
#include "modbus.hpp"

using namespace esca;
using namespace esca::bus;
using nlohmann::json;

namespace {

/// Runs jobs for one serial port in order, off the D-Bus thread.
class Worker {
public:
    Worker() : thread_([this] { run(); }) {}
    ~Worker()
    {
        {
            std::lock_guard<std::mutex> l(m_);
            stop_ = true;
        }
        cv_.notify_one();
        thread_.join();
    }
    void post(std::function<void()> job)
    {
        {
            std::lock_guard<std::mutex> l(m_);
            jobs_.push_back(std::move(job));
        }
        cv_.notify_one();
    }

private:
    void run()
    {
        for (;;) {
            std::function<void()> job;
            {
                std::unique_lock<std::mutex> l(m_);
                cv_.wait(l, [this] { return stop_ || !jobs_.empty(); });
                if (stop_ && jobs_.empty())
                    return;
                job = std::move(jobs_.front());
                jobs_.pop_front();
            }
            job();
        }
    }
    std::mutex m_;
    std::condition_variable cv_;
    std::deque<std::function<void()>> jobs_;
    bool stop_ = false;
    std::thread thread_;
};

struct SerialPort {
    PortConfig cfg;
    std::unique_ptr<Serial> dev;
    std::unique_ptr<Worker> worker;
    std::mutex mutex;
    uint64_t errors = 0;
    std::string state = "absent";
};

struct CanSubscriber {
    std::string owner; ///< unique bus name
    std::vector<std::pair<uint32_t, uint32_t>> filters;
    std::unique_ptr<CanRing> ring;
};

struct CanPort {
    PortConfig cfg;
    std::unique_ptr<Can> dev;
    std::vector<CanSubscriber> subs;
    std::vector<uint32_t> signalIds;
    std::string state = "absent";
    bool busOff = false;
};

struct Line {
    std::string port;
    LineConfig cfg;
    std::unique_ptr<GpioLine> dev;
    bool watched = false;
};

/// A slave that never answered is a timeout; a bad or exception reply is not.
const char *modbusError(const std::exception &e)
{
    return std::string(e.what()) == "timeout" ? error::Timeout : error::Unavailable;
}

std::string userOf(uid_t uid)
{
    if (const passwd *pw = getpwuid(uid))
        return pw->pw_name;
    return std::to_string(uid);
}

json readJson(const std::string &path, json fallback)
{
    std::ifstream in(path);
    if (!in)
        return fallback;
    return json::parse(in);
}

} // namespace

int main(int argc, char **argv)
try {
    Service svc({ "bus", "vn.sparc.esca.Bus1" }, argc, argv);
    const auto &cfg = svc.config();
    auto &bus = svc.bus();

    std::vector<std::string> portDirs { "/usr/share/esca/bus/ports.d", "/etc/esca/bus/ports.d" };
    if (auto d = cfg.find("bus.ports_dir"))
        portDirs = { *d };
    const auto ports = loadPorts(portDirs);
    std::string grantsPath = cfg.get("bus.grants");
    if (grantsPath.empty())
        grantsPath = access("/etc/esca/bus/grants.json", R_OK) == 0 ? "/etc/esca/bus/grants.json"
                                                                    : "/usr/share/esca/bus/grants.json";
    Grants grants(readJson(grantsPath, json::object()));
    RateLimit rate(static_cast<unsigned>(cfg.getInt("bus.writes_per_second", 20)));
    const bool guarded = cfg.getBool("bus.guard", true);
    const auto modbusTimeout = std::chrono::milliseconds(cfg.getInt("modbus.timeout_ms", 200));

    std::map<std::string, std::unique_ptr<SerialPort>> serials;
    std::map<std::string, std::unique_ptr<CanPort>> cans;
    std::map<std::string, PortConfig> others; // i2c, spi
    std::map<std::string, Line> lines;        // "port.line"

    auto object = sdbus::createObject(bus, svc.objectPath());
    const auto iface = svc.interfaceName();
    GuardClient guard(bus);
    auto logd = sdbus::createProxy(bus, sdbus::ServiceName { "vn.sparc.esca.Log1" }, sdbus::ObjectPath { "/vn/sparc/esca/Log1" });
    int degradedPorts = 0;

    auto portError = [&](const std::string &port, const std::string &error) {
        ESCA_EVENT(log::Level::Warning, "port-error", "%s: %s", port.c_str(), error.c_str());
        object->emitSignal("PortError").onInterface(iface).withArguments(port, error);
    };
    auto record = [&](const std::string &user, const std::string &target, const json &what, const std::string &decision) {
        try {
            logd->callMethod("Append").onInterface("vn.sparc.esca.Log1")
                .withArguments(std::string("bus"), std::string("write"),
                               json({ { "user", user }, { "target", target }, { "what", what }, { "decision", decision } }).dump())
                .dontExpectReply();
        } catch (const sdbus::Error &) {
        }
    };
    /// Every write passes here: grant, rate, guard, log (SDD-61 §5.2).
    auto gate = [&](const std::string &user, const std::string &target, const std::string &cls, const json &what) {
        if (!grants.allowed(user, target, true)) {
            record(user, target, what, "no grant");
            error::raise(error::Denied, user + " may not write " + target);
        }
        if (!rate.take(user + "/" + target, std::chrono::steady_clock::now())) {
            record(user, target, what, "rate");
            error::raise(error::Throttled, "too many writes to " + target);
        }
        if (guarded) {
            const Decision d = guard.check(user, cls == "vehicle" ? "can.send" : "bus.write", target,
                                           { { "class", sdbus::Variant(cls) } });
            if (!d.allowed()) {
                record(user, target, what, "guard: " + d.reason);
                error::raise(error::Denied, d.reason.empty() ? "refused by the guard" : d.reason);
            }
        }
        record(user, target, what, "allow");
    };
    auto reader = [&](const std::string &user, const std::string &target) {
        if (!grants.allowed(user, target, false))
            error::raise(error::Denied, user + " may not read " + target);
    };
    auto caller = [&] { return userOf(object->getCurrentlyProcessedMessage().getCredsUid()); };

    auto safeState = [&](const char *why) {
        for (auto &[name, l] : lines)
            if (l.cfg.output && l.dev) {
                try {
                    l.dev->set(l.cfg.safe != 0);
                } catch (const std::exception &e) {
                    ESCA_ERROR("cannot put %s in its safe state: %s", name.c_str(), e.what());
                }
            }
        ESCA_EVENT(log::Level::Warning, "safe-state", "outputs in safe state (%s)", why);
    };

    // --- open the ports -------------------------------------------------------
    for (const auto &p : ports) {
        try {
            if (p.kind == "serial") {
                auto sp = std::make_unique<SerialPort>();
                sp->cfg = p;
                Serial::Options o;
                o.baud = p.params.value("baud", 9600u);
                o.parity = p.params.value("parity", std::string("N"))[0];
                o.stopBits = p.params.value("stop", 1);
                o.rs485 = p.params.value("rs485", false);
                sp->dev = std::make_unique<Serial>(p.node, o);
                sp->worker = std::make_unique<Worker>();
                sp->state = "open";
                serials[p.name] = std::move(sp);
            } else if (p.kind == "can") {
                auto cp = std::make_unique<CanPort>();
                cp->cfg = p;
                if (p.params.contains("signal_ids"))
                    cp->signalIds = p.params["signal_ids"].get<std::vector<uint32_t>>();
                cp->dev = std::make_unique<Can>(p.node);
                cp->state = "open";
                CanPort *raw = cp.get();
                svc.watchFd(raw->dev->fd(), EPOLLIN, [&, raw](uint32_t) {
                    can_frame f;
                    uint64_t ts;
                    while (raw->dev->receive(f, ts)) {
                        const uint32_t id = f.can_id & CAN_EFF_MASK;
                        for (auto &s : raw->subs)
                            for (const auto &[fid, mask] : s.filters)
                                if ((id & mask) == (fid & mask)) {
                                    s.ring->push(id, f.data, f.can_dlc, ts);
                                    break;
                                }
                        if (std::find(raw->signalIds.begin(), raw->signalIds.end(), id) != raw->signalIds.end())
                            object->emitSignal("CanFrame").onInterface(iface).withArguments(
                                raw->cfg.name, id, std::vector<uint8_t>(f.data, f.data + f.can_dlc), ts);
                    }
                    if (raw->dev->busOff() != raw->busOff) {
                        raw->busOff = raw->dev->busOff();
                        raw->state = raw->busOff ? "bus-off" : "open";
                        if (raw->busOff)
                            portError(raw->cfg.name, "bus-off");
                    }
                });
                cans[p.name] = std::move(cp);
            } else if (p.kind == "gpio") {
                for (const auto &lc : p.lines) {
                    Line l;
                    l.port = p.name;
                    l.cfg = lc;
                    l.dev = std::make_unique<GpioLine>(p.node, lc.offset,
                                                       lc.output ? GpioLine::Direction::Output : GpioLine::Direction::Input,
                                                       lc.safe != 0, lc.edge, lc.debounceMs, "esca-busd");
                    const std::string key = p.name + "." + lc.name;
                    if (!lc.output && !lc.edge.empty()) {
                        GpioLine *dev = l.dev.get();
                        svc.watchFd(dev->eventFd(), EPOLLIN, [&, dev, key](uint32_t) {
                            bool rising;
                            uint64_t ts;
                            while (dev->readEdge(rising, ts))
                                if (lines[key].watched)
                                    object->emitSignal("GpioEdge").onInterface(iface).withArguments(key, rising, ts);
                        });
                    }
                    lines[key] = std::move(l);
                }
            } else {
                others[p.name] = p;
            }
        } catch (const std::exception &e) {
            ++degradedPorts;
            ESCA_WARN("port %s unavailable: %s", p.name.c_str(), e.what());
        }
    }

    auto serialPort = [&](const std::string &name) -> SerialPort & {
        const auto it = serials.find(name);
        if (it == serials.end())
            error::raise(error::NotFound, "no serial port " + name);
        return *it->second;
    };
    auto otherPort = [&](const std::string &name, const char *kind) -> PortConfig & {
        const auto it = others.find(name);
        if (it == others.end() || it->second.kind != kind)
            error::raise(error::NotFound, std::string("no ") + kind + " port " + name);
        return it->second;
    };
    auto line = [&](const std::string &name) -> Line & {
        const auto it = lines.find(name);
        if (it == lines.end())
            error::raise(error::NotFound, "no line " + name);
        return it->second;
    };

    auto busDaemon = sdbus::createProxy(bus, sdbus::ServiceName { "org.freedesktop.DBus" }, sdbus::ObjectPath { "/org/freedesktop/DBus" });
    // A subscriber that leaves the bus loses its rings.
    busDaemon->uponSignal("NameOwnerChanged").onInterface("org.freedesktop.DBus")
        .call([&](const std::string &name, const std::string &, const std::string &owner) {
            if (!owner.empty())
                return;
            for (auto &[n, cp] : cans)
                cp->subs.erase(std::remove_if(cp->subs.begin(), cp->subs.end(),
                                              [&](const CanSubscriber &s) { return s.owner == name; }),
                               cp->subs.end());
        });

    using PortInfo = sdbus::Struct<std::string, std::string, std::string, std::map<std::string, sdbus::Variant>>;
    object->addVTable(
        sdbus::registerMethod("ListPorts").implementedAs([&] {
            std::vector<PortInfo> out;
            for (const auto &p : ports) {
                std::map<std::string, sdbus::Variant> info;
                std::string state = "absent";
                if (serials.count(p.name)) {
                    state = serials[p.name]->state;
                    info["errors"] = sdbus::Variant(serials[p.name]->errors);
                } else if (cans.count(p.name)) {
                    state = cans[p.name]->state;
                    info["errors"] = sdbus::Variant(cans[p.name]->dev->errors());
                    info["subscribers"] = sdbus::Variant(static_cast<uint32_t>(cans[p.name]->subs.size()));
                } else if (others.count(p.name)) {
                    state = "available";
                } else if (p.kind == "gpio") {
                    std::vector<std::string> names;
                    for (const auto &l : p.lines)
                        if (lines.count(p.name + "." + l.name))
                            names.push_back(l.name);
                    state = names.empty() ? "absent" : "open";
                    info["lines"] = sdbus::Variant(names);
                }
                info["state"] = sdbus::Variant(state);
                info["vehicle"] = sdbus::Variant(p.vehicle);
                out.emplace_back(p.name, p.kind, p.node, info);
            }
            return out;
        }),
        sdbus::registerMethod("I2cTransfer")
            .implementedAs([&](const std::string &port, uint16_t addr, const std::vector<uint8_t> &write, uint32_t readLen) {
                PortConfig &p = otherPort(port, "i2c");
                const std::string user = caller();
                if (!write.empty())
                    gate(user, port, p.cls, { { "addr", addr }, { "bytes", write.size() } });
                else
                    reader(user, port);
                try {
                    return i2cTransfer(p.node, addr, write, readLen);
                } catch (const std::exception &e) {
                    portError(port, e.what());
                    error::raise(error::Unavailable, e.what());
                }
            }),
        sdbus::registerMethod("SpiTransfer").implementedAs([&](const std::string &port, const std::vector<uint8_t> &write) {
            PortConfig &p = otherPort(port, "spi");
            gate(caller(), port, p.cls, { { "bytes", write.size() } });
            try {
                return spiTransfer(p.node, p.params.value("speed_hz", 1000000u),
                                   static_cast<uint8_t>(p.params.value("mode", 0)), write);
            } catch (const std::exception &e) {
                portError(port, e.what());
                error::raise(error::Unavailable, e.what());
            }
        }),
        sdbus::registerMethod("SerialWrite").implementedAs([&](sdbus::Result<> &&result, const std::string &port,
                                                                const std::vector<uint8_t> &data) {
            SerialPort &sp = serialPort(port);
            gate(caller(), port, sp.cfg.cls, { { "bytes", data.size() } });
            sp.worker->post([&sp, data, r = std::make_shared<std::decay_t<decltype(result)>>(std::move(result))]() mutable {
                try {
                    std::lock_guard<std::mutex> l(sp.mutex);
                    sp.dev->write(data);
                    r->returnResults();
                } catch (const std::exception &e) {
                    r->returnError(sdbus::Error(sdbus::Error::Name { error::Unavailable }, e.what()));
                }
            });
        }),
        sdbus::registerMethod("SerialRead").implementedAs([&](sdbus::Result<std::vector<uint8_t>> &&result,
                                                               const std::string &port, uint32_t max, uint32_t timeoutMs) {
            SerialPort &sp = serialPort(port);
            reader(caller(), port);
            sp.worker->post([&sp, max, timeoutMs, r = std::make_shared<std::decay_t<decltype(result)>>(std::move(result))]() mutable {
                std::lock_guard<std::mutex> l(sp.mutex);
                r->returnResults(sp.dev->read(std::min<uint32_t>(max, 4096), static_cast<int>(std::min<uint32_t>(timeoutMs, 5000))));
            });
        }),
        sdbus::registerMethod("ModbusRead").implementedAs([&](sdbus::Result<std::vector<uint16_t>> &&result,
                                                               const std::string &port, uint8_t unit, const std::string &table,
                                                               uint16_t addr, uint16_t count) {
            SerialPort &sp = serialPort(port);
            reader(caller(), port);
            std::vector<uint8_t> req;
            try {
                req = modbus::readRequest(unit, modbus::tableFrom(table), addr, count);
            } catch (const std::invalid_argument &e) {
                error::raise(error::InvalidArgument, e.what());
            }
            sp.worker->post([&, &sp = sp, req, r = std::make_shared<std::decay_t<decltype(result)>>(std::move(result))]() mutable {
                try {
                    std::lock_guard<std::mutex> l(sp.mutex);
                    r->returnResults(modbus::transact(sp.dev->fd(), sp.dev->baud(), req, modbusTimeout));
                } catch (const std::exception &e) {
                    ++sp.errors;
                    r->returnError(sdbus::Error(sdbus::Error::Name { modbusError(e) }, e.what()));
                }
            });
        }),
        sdbus::registerMethod("ModbusWrite").implementedAs([&](sdbus::Result<> &&result, const std::string &port, uint8_t unit,
                                                                const std::string &table, uint16_t addr,
                                                                const std::vector<uint16_t> &values) {
            SerialPort &sp = serialPort(port);
            std::vector<uint8_t> req;
            try {
                req = modbus::writeRequest(unit, modbus::tableFrom(table), addr, values);
            } catch (const std::invalid_argument &e) {
                error::raise(error::InvalidArgument, e.what());
            }
            gate(caller(), port, sp.cfg.cls, { { "unit", unit }, { "table", table }, { "addr", addr }, { "values", values } });
            sp.worker->post([&, &sp = sp, req, r = std::make_shared<std::decay_t<decltype(result)>>(std::move(result))]() mutable {
                try {
                    std::lock_guard<std::mutex> l(sp.mutex);
                    modbus::transact(sp.dev->fd(), sp.dev->baud(), req, modbusTimeout);
                    r->returnResults();
                } catch (const std::exception &e) {
                    ++sp.errors;
                    r->returnError(sdbus::Error(sdbus::Error::Name { modbusError(e) }, e.what()));
                }
            });
        }),
        sdbus::registerMethod("CanSend").implementedAs([&](const std::string &port, uint32_t id, const std::vector<uint8_t> &data) {
            const auto it = cans.find(port);
            if (it == cans.end())
                error::raise(error::NotFound, "no CAN port " + port);
            // ESCA reads the vehicle bus and never writes it (SDD-61 BC02).
            if (it->second->cfg.vehicle) {
                record(caller(), port, { { "id", id } }, "vehicle port is read-only");
                error::raise(error::Denied, "ESCA never sends on the vehicle bus");
            }
            gate(caller(), port, it->second->cfg.cls, { { "id", id }, { "bytes", data.size() } });
            try {
                it->second->dev->send(id, data);
            } catch (const std::exception &e) {
                error::raise(error::InvalidArgument, e.what());
            }
        }),
        sdbus::registerMethod("CanSubscribe").implementedAs([&](const std::string &port,
                                                                 const std::vector<sdbus::Struct<uint32_t, uint32_t>> &filters) {
            const auto it = cans.find(port);
            if (it == cans.end())
                error::raise(error::NotFound, "no CAN port " + port);
            reader(caller(), port);
            if (it->second->subs.size() >= 16)
                error::raise(error::Busy, "too many subscribers on " + port);
            CanSubscriber s;
            s.owner = object->getCurrentlyProcessedMessage().getSender();
            for (const auto &f : filters)
                s.filters.emplace_back(std::get<0>(f), std::get<1>(f));
            if (s.filters.empty())
                s.filters.emplace_back(0, 0); // everything
            s.ring = std::make_unique<CanRing>(CanRing::create(static_cast<uint32_t>(cfg.getInt("can.ring_slots", 4096))));
            const sdbus::UnixFd mem(s.ring->memfd()), ev(s.ring->eventFd());
            it->second->subs.push_back(std::move(s));
            return std::make_tuple(mem, ev);
        }),
        sdbus::registerMethod("GpioSet").implementedAs([&](const std::string &name, bool value) {
            Line &l = line(name);
            if (!l.cfg.output)
                error::raise(error::InvalidArgument, name + " is an input");
            gate(caller(), name, l.cfg.cls, { { "value", value } });
            l.dev->set(value);
        }),
        sdbus::registerMethod("GpioGet").implementedAs([&](const std::string &name) {
            Line &l = line(name);
            reader(caller(), name);
            return l.dev->get();
        }),
        sdbus::registerMethod("GpioWatch").implementedAs([&](const std::string &name, const std::string &) {
            Line &l = line(name);
            reader(caller(), name);
            if (l.cfg.output || l.cfg.edge.empty())
                error::raise(error::InvalidArgument, name + " has no edge configured");
            l.watched = true;
        }),
        sdbus::registerSignal("CanFrame").withParameters<std::string, uint32_t, std::vector<uint8_t>, uint64_t>(),
        sdbus::registerSignal("GpioEdge").withParameters<std::string, bool, uint64_t>(),
        sdbus::registerSignal("PortError").withParameters<std::string, std::string>())
        .forInterface(iface);

    LevelWatcher levels(bus, [&](int level, int, const std::vector<std::string> &) {
        if (level >= 3)
            safeState("level L3");
    });
    if (degradedPorts)
        svc.setState(ServiceState::Degraded, std::to_string(degradedPorts) + " port(s) unavailable");
    const int r = svc.run();
    safeState("stopping");
    return r;
} catch (const std::exception &e) {
    std::fprintf(stderr, "esca-busd: fatal: %s\n", e.what());
    return 1;
}
