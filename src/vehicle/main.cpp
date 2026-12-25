// esca-vehicled: named vehicle signals decoded from CAN by a DBC, plus mapped
// DIO lines, with staleness (SDD-62). D-Bus: vn.sparc.esca.Vehicle1.
// Reads only: frames come from esca-busd's ring for the DBC ids.

#include <cstdio>
#include <ctime>
#include <fstream>
#include <map>
#include <memory>
#include <set>
#include <sys/epoll.h>
#include <unistd.h>

#include <nlohmann/json.hpp>

#include <esca/core/core.hpp>

#include <esca/bus/can_ring.hpp>
#include "dbc.hpp"
#include "signals.hpp"

using namespace esca;
using namespace esca::vehicle;
using esca::bus::CanRing;
using esca::bus::CanSlot;

namespace {
uint64_t monoNs()
{
    timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return uint64_t(t.tv_sec) * 1'000'000'000ull + uint64_t(t.tv_nsec);
}
} // namespace

int main(int argc, char **argv)
try {
    Service svc({ "vehicle", "vn.sparc.esca.Vehicle1" }, argc, argv);
    const auto &cfg = svc.config();
    auto &bus = svc.bus();

    // Until the vehicle's own DBC is installed the example one is used and
    // the service says so (SDD-62 BC02).
    bool example = false;
    auto pick = [&](const char *key, const char *site, const char *shipped) {
        std::string p = cfg.get(key, site);
        if (::access(p.c_str(), R_OK) != 0 && p == site) {
            p = shipped;
            example = true;
        }
        return p;
    };
    const std::string dbcPath = pick("vehicle.dbc", "/etc/esca/vehicle/vehicle.dbc", "/usr/share/esca/vehicle/example.dbc");
    const std::string mapPath = pick("vehicle.signals", "/etc/esca/vehicle/signals.json", "/usr/share/esca/vehicle/signals.json");
    std::ifstream mapIn(mapPath);
    if (!mapIn)
        throw std::runtime_error("cannot read " + mapPath);
    SignalTable table(nlohmann::json::parse(mapIn), Dbc::load(dbcPath));
    ESCA_INFO("%zu signals on %s from %s", table.signals().size(), table.port().c_str(), dbcPath.c_str());

    auto object = sdbus::createObject(bus, svc.objectPath());
    const auto iface = svc.interfaceName();
    const sdbus::ServiceName busName { "vn.sparc.esca.Bus1" };
    auto busd = sdbus::createProxy(bus, busName, sdbus::ObjectPath { "/vn/sparc/esca/Bus1" });
    const sdbus::InterfaceName busIface { "vn.sparc.esca.Bus1" };

    std::map<std::string, std::set<std::string>> subscribers; // name → unique bus names
    std::unique_ptr<CanRing> ring;
    bool connected = false;

    auto publish = [&](const std::vector<Change> &changes) {
        for (const auto &c : changes)
            if (subscribers.count(c.name) && !subscribers[c.name].empty())
                object->emitSignal("Changed").onInterface(iface).withArguments(c.name, sdbus::Variant(c.value), c.tsNs);
    };

    auto connectBus = [&] {
        if (connected)
            return;
        try {
            std::vector<sdbus::Struct<uint32_t, uint32_t>> filters;
            for (uint32_t id : table.canIds())
                filters.emplace_back(id, 0x1FFFFFFFu);
            if (!filters.empty()) {
                sdbus::UnixFd mem, ev;
                busd->callMethod("CanSubscribe").onInterface(busIface).withArguments(table.port(), filters).storeResultsTo(mem, ev);
                ring = std::make_unique<CanRing>(CanRing::attach(mem.release(), ev.release()));
                svc.watchFd(ring->eventFd(), EPOLLIN, [&](uint32_t) {
                    if (!ring)
                        return;
                    ring->drainEvent();
                    CanSlot s;
                    uint64_t lost;
                    const uint64_t now = monoNs();
                    while (ring->next(s, lost)) {
                        if (lost)
                            ESCA_WARN("%llu CAN frames lost", static_cast<unsigned long long>(lost));
                        publish(table.onFrame(s.id, s.data, s.dlc, s.tsNs, now));
                    }
                });
            }
            for (const auto &line : table.lines()) {
                busd->callMethod("GpioWatch").onInterface(busIface).withArguments(line, std::string("both"));
                bool v = false;
                busd->callMethod("GpioGet").onInterface(busIface).withArguments(line).storeResultsTo(v);
                publish(table.onLine(line, v, 0, monoNs()));
            }
            connected = true;
            if (example)
                svc.setState(ServiceState::Degraded, "example DBC: install the vehicle's DBC");
            else
                svc.setState(ServiceState::Ok);
            ESCA_EVENT(log::Level::Info, "connected", "reading %s through esca-busd", table.port().c_str());
        } catch (const std::exception &e) {
            svc.setState(ServiceState::Degraded, std::string("bus unavailable: ") + e.what());
        }
    };

    busd->uponSignal("GpioEdge").onInterface(busIface).call([&](const std::string &line, bool value, uint64_t ts) {
        publish(table.onLine(line, value, ts, monoNs()));
    });

    auto busDaemon = sdbus::createProxy(bus, sdbus::ServiceName { "org.freedesktop.DBus" }, sdbus::ObjectPath { "/org/freedesktop/DBus" });
    busDaemon->uponSignal("NameOwnerChanged").onInterface("org.freedesktop.DBus")
        .call([&](const std::string &name, const std::string &, const std::string &owner) {
            if (name == busName) {
                // busd restarted: the old ring is dead; subscribe again.
                connected = false;
                if (!owner.empty())
                    connectBus();
                return;
            }
            if (owner.empty())
                for (auto &[n, subs] : subscribers)
                    subs.erase(name);
        });

    object->addVTable(
        sdbus::registerMethod("ListSignals").implementedAs([&] {
            std::vector<sdbus::Struct<std::string, std::string, std::string>> out;
            for (const auto &[n, m] : table.signals())
                out.emplace_back(n, m.unit, !m.v.known ? "unknown" : m.v.stale ? "stale" : "fresh");
            return out;
        }),
        sdbus::registerMethod("Get").implementedAs([&](const std::string &name) {
            const Mapped *m = table.get(name);
            if (!m)
                error::raise(error::NotFound, "no signal " + name);
            if (!m->v.known)
                error::raise(error::Unavailable, name + " has not been received yet");
            return std::make_tuple(sdbus::Variant(m->v.value), m->v.tsNs, m->v.stale);
        }),
        sdbus::registerMethod("Subscribe").implementedAs([&](const std::vector<std::string> &names) {
            const std::string sender = object->getCurrentlyProcessedMessage().getSender();
            for (const auto &n : names) {
                if (!table.get(n))
                    error::raise(error::NotFound, "no signal " + n);
                subscribers[n].insert(sender);
            }
        }),
        sdbus::registerSignal("Changed").withParameters<std::string, sdbus::Variant, uint64_t>(),
        sdbus::registerSignal("StaleChanged").withParameters<std::string, bool>())
        .forInterface(iface);

    svc.every(std::chrono::milliseconds(cfg.getInt("vehicle.stale_check_ms", 20)), [&] {
        for (const auto &[name, stale] : table.checkStale(monoNs())) {
            object->emitSignal("StaleChanged").onInterface(iface).withArguments(name, stale);
            ESCA_EVENT(stale ? log::Level::Warning : log::Level::Info, "stale", "%s %s", name.c_str(),
                       stale ? "stale" : "fresh again");
        }
    });
    svc.every(std::chrono::seconds(5), [&] { connectBus(); });
    svc.after(std::chrono::milliseconds(0), [&] { connectBus(); });
    return svc.run();
} catch (const std::exception &e) {
    std::fprintf(stderr, "esca-vehicled: fatal: %s\n", e.what());
    return 1;
}
