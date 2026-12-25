// Clients of esca-busd (vn.sparc.esca.Bus1) and esca-vehicled
// (vn.sparc.esca.Vehicle1), SDD-61 and SDD-62. Header-only over sdbus-c++;
// errors arrive as sdbus::Error with the vn.sparc.esca.Error.* names.

#pragma once

#include <memory>
#include <string>
#include <tuple>
#include <vector>

#include <sdbus-c++/sdbus-c++.h>

#include <esca/bus/can_ring.hpp>

namespace esca::bus {

class BusClient {
public:
    explicit BusClient(sdbus::IConnection &bus)
        : proxy_(sdbus::createProxy(bus, sdbus::ServiceName { "vn.sparc.esca.Bus1" },
                                    sdbus::ObjectPath { "/vn/sparc/esca/Bus1" }))
    {
    }

    std::vector<uint16_t> modbusRead(const std::string &port, uint8_t unit, const std::string &table, uint16_t addr,
                                     uint16_t count)
    {
        std::vector<uint16_t> v;
        proxy_->callMethod("ModbusRead").onInterface(kIface).withTimeout(std::chrono::seconds(2))
            .withArguments(port, unit, table, addr, count).storeResultsTo(v);
        return v;
    }
    void modbusWrite(const std::string &port, uint8_t unit, const std::string &table, uint16_t addr,
                     const std::vector<uint16_t> &values)
    {
        proxy_->callMethod("ModbusWrite").onInterface(kIface).withTimeout(std::chrono::seconds(2))
            .withArguments(port, unit, table, addr, values);
    }
    void serialWrite(const std::string &port, const std::vector<uint8_t> &data)
    {
        proxy_->callMethod("SerialWrite").onInterface(kIface).withArguments(port, data);
    }
    std::vector<uint8_t> serialRead(const std::string &port, uint32_t max, uint32_t timeoutMs)
    {
        std::vector<uint8_t> v;
        proxy_->callMethod("SerialRead").onInterface(kIface).withArguments(port, max, timeoutMs).storeResultsTo(v);
        return v;
    }
    std::vector<uint8_t> i2cTransfer(const std::string &port, uint16_t addr, const std::vector<uint8_t> &write,
                                     uint32_t readLen)
    {
        std::vector<uint8_t> v;
        proxy_->callMethod("I2cTransfer").onInterface(kIface).withArguments(port, addr, write, readLen).storeResultsTo(v);
        return v;
    }
    void gpioSet(const std::string &line, bool value)
    {
        proxy_->callMethod("GpioSet").onInterface(kIface).withArguments(line, value);
    }
    bool gpioGet(const std::string &line)
    {
        bool v = false;
        proxy_->callMethod("GpioGet").onInterface(kIface).withArguments(line).storeResultsTo(v);
        return v;
    }
    /// A ring of the frames matching (id, mask) filters; poll its eventFd().
    CanRing canSubscribe(const std::string &port, const std::vector<std::pair<uint32_t, uint32_t>> &filters)
    {
        std::vector<sdbus::Struct<uint32_t, uint32_t>> f;
        for (const auto &[id, mask] : filters)
            f.emplace_back(id, mask);
        sdbus::UnixFd mem, ev;
        proxy_->callMethod("CanSubscribe").onInterface(kIface).withArguments(port, f).storeResultsTo(mem, ev);
        return CanRing::attach(mem.release(), ev.release());
    }
    sdbus::IProxy &proxy() { return *proxy_; }

private:
    static inline const sdbus::InterfaceName kIface { "vn.sparc.esca.Bus1" };
    std::unique_ptr<sdbus::IProxy> proxy_;
};

class VehicleClient {
public:
    struct Value {
        double value = 0;
        uint64_t tsNs = 0;
        bool stale = true;
    };

    explicit VehicleClient(sdbus::IConnection &bus)
        : proxy_(sdbus::createProxy(bus, sdbus::ServiceName { "vn.sparc.esca.Vehicle1" },
                                    sdbus::ObjectPath { "/vn/sparc/esca/Vehicle1" }))
    {
    }

    Value get(const std::string &name)
    {
        sdbus::Variant v;
        Value out;
        proxy_->callMethod("Get").onInterface(kIface).withArguments(name).storeResultsTo(v, out.tsNs, out.stale);
        out.value = v.get<double>();
        return out;
    }
    /// `changed(name, value, ts)` and `stale(name, stale)` run on the
    /// connection's event loop.
    void subscribe(const std::vector<std::string> &names,
                   std::function<void(const std::string &, double, uint64_t)> changed,
                   std::function<void(const std::string &, bool)> stale = {})
    {
        proxy_->uponSignal("Changed").onInterface(kIface).call(
            [changed](const std::string &n, const sdbus::Variant &v, uint64_t ts) { changed(n, v.get<double>(), ts); });
        if (stale)
            proxy_->uponSignal("StaleChanged").onInterface(kIface).call(stale);
        proxy_->callMethod("Subscribe").onInterface(kIface).withArguments(names);
    }

private:
    static inline const sdbus::InterfaceName kIface { "vn.sparc.esca.Vehicle1" };
    std::unique_ptr<sdbus::IProxy> proxy_;
};

} // namespace esca::bus
