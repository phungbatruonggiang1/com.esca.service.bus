// Tests of the M6 logic that needs neither a bus nor hardware.

#include <filesystem>
#include <fstream>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>

#include "access.hpp"
#include <esca/bus/can_ring.hpp>
#include "check.hpp"
#include "dbc.hpp"
#include "modbus.hpp"
#include "signals.hpp"

namespace fs = std::filesystem;
using namespace esca::bus;
using namespace esca::vehicle;
using nlohmann::json;

namespace {
std::vector<uint8_t> withCrc(std::vector<uint8_t> f)
{
    const uint16_t c = modbus::crc16(f.data(), f.size());
    f.push_back(c & 0xFF);
    f.push_back(c >> 8);
    return f;
}

const char *kDbc = R"(VERSION ""

NS_ :
    NS_DESC_

BS_:

BU_: Engine Body

BO_ 2364540158 EEC1: 8 Engine
 SG_ EngineSpeed : 24|16@1+ (0.125,0) [0|8031.875] "rpm" Vector__XXX
 SG_ Torque : 16|8@1- (1,0) [-125|125] "%" Vector__XXX

BO_ 256 Speed: 8 Body
 SG_ VehicleSpeed : 7|16@0+ (0.01,0) [0|655.35] "km/h" Vector__XXX
 SG_ Odd : 4|8@0+ (1,0) [0|255] "" Vector__XXX
 SG_ Mux M : 56|8@1+ (1,0) [0|255] "" Vector__XXX
 SG_ Muxed m1 : 48|8@1+ (1,0) [0|255] "" Vector__XXX

BO_ 512 Battery: 2 Body
 SG_ BatteryVoltage : 0|16@1+ (0.001,0) [0|65.535] "V" Vector__XXX

CM_ SG_ 256 VehicleSpeed "Wheel-based speed";
VAL_ 256 Mux 0 "A" 1 "B" ;
)";
} // namespace

TEST("modbus frames match the specification byte for byte")
{
    // Read 10 holding registers from unit 1 at 0: the textbook frame.
    const auto r = modbus::readRequest(1, modbus::Table::Holding, 0, 10);
    CHECK((r == std::vector<uint8_t> { 0x01, 0x03, 0x00, 0x00, 0x00, 0x0A, 0xC5, 0xCD }));
    CHECK(modbus::expectedReplySize(r) == 5 + 20);
    const auto w = modbus::writeRequest(17, modbus::Table::Holding, 1, { 3 });
    CHECK(w[1] == 6 && w.size() == 8);
    const auto many = modbus::writeRequest(17, modbus::Table::Holding, 1, { 0x000A, 0x0102 });
    CHECK(many[1] == 16 && many[6] == 4 && many.size() == 9 + 4);
    const auto coil = modbus::writeRequest(1, modbus::Table::Coil, 5, { 1 });
    CHECK(coil[1] == 5 && coil[4] == 0xFF && coil[5] == 0x00);
    const auto coils = modbus::readRequest(1, modbus::Table::Coil, 0, 10);
    CHECK(modbus::expectedReplySize(coils) == 5 + 2);
    CHECK_THROWS(modbus::readRequest(1, modbus::Table::Holding, 0, 126));
    CHECK_THROWS(modbus::writeRequest(1, modbus::Table::Input, 0, { 1 }));
    CHECK_THROWS(modbus::tableFrom("bogus"));
}

TEST("modbus replies are checked")
{
    const auto req = modbus::readRequest(1, modbus::Table::Holding, 0, 2);
    const auto ok = withCrc({ 0x01, 0x03, 0x04, 0x00, 0x0A, 0x01, 0x02 });
    const auto v = modbus::parseReply(req, ok);
    CHECK((v == std::vector<uint16_t> { 0x000A, 0x0102 }));
    auto bad = ok;
    bad[4] ^= 1;
    CHECK_THROWS(modbus::parseReply(req, bad));
    CHECK_THROWS(modbus::parseReply(req, withCrc({ 0x01, 0x83, 0x02 }))); // illegal address
    CHECK_THROWS(modbus::parseReply(req, withCrc({ 0x02, 0x03, 0x04, 0, 0, 0, 0 }))); // wrong unit
    const auto creq = modbus::readRequest(1, modbus::Table::Coil, 0, 10);
    const auto c = modbus::parseReply(creq, withCrc({ 0x01, 0x01, 0x02, 0x05, 0x02 }));
    CHECK(c.size() == 10 && c[0] == 1 && c[1] == 0 && c[2] == 1 && c[9] == 1);
}

TEST("modbus timing follows the character time")
{
    CHECK(modbus::charTime(9600).count() == 1145);       // 11 bits at 9600 baud
    CHECK(modbus::frameGap(9600).count() >= 4000);       // 3.5 characters
    CHECK(modbus::frameGap(115200).count() == 1750);     // fixed above 19200
}

TEST("a modbus transaction over a stream")
{
    int sv[2];
    CHECK(socketpair(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK, 0, sv) == 0);
    std::thread slave([&] {
        uint8_t buf[64];
        std::size_t got = 0;
        while (got < 8) {
            const ssize_t n = ::read(sv[1], buf + got, sizeof buf - got);
            if (n > 0)
                got += static_cast<std::size_t>(n);
            else
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        const auto reply = withCrc({ buf[0], 0x03, 0x02, 0x12, 0x34 });
        // Split the reply to check reassembly.
        (void)!::write(sv[1], reply.data(), 3);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        (void)!::write(sv[1], reply.data() + 3, reply.size() - 3);
    });
    const auto v = modbus::transact(sv[0], 115200, modbus::readRequest(7, modbus::Table::Holding, 100, 1),
                                    std::chrono::milliseconds(500));
    slave.join();
    CHECK(v.size() == 1 && v[0] == 0x1234);
    CHECK_THROWS(modbus::transact(sv[0], 115200, modbus::readRequest(7, modbus::Table::Holding, 100, 1),
                                  std::chrono::milliseconds(30)));
    ::close(sv[0]);
    ::close(sv[1]);
}

TEST("ports parse and later directories win")
{
    const fs::path d = fs::temp_directory_path() / "esca-bus-ports";
    fs::remove_all(d);
    fs::create_directories(d / "a");
    fs::create_directories(d / "b");
    std::ofstream(d / "a/10-can.json") << R"({"name": "can0", "kind": "can", "node": "can0", "vehicle": true})";
    std::ofstream(d / "a/20-dio.json") << R"({"name": "dio", "kind": "gpio", "node": "gpiochip0",
        "lines": [{"name": "out1", "offset": 0, "dir": "out", "safe": 0},
                  {"name": "in1", "offset": 1, "edge": "both", "debounce_ms": 20}]})";
    std::ofstream(d / "b/10-can.json") << R"({"name": "can0", "kind": "can", "node": "can1"})";
    const auto ports = loadPorts({ (d / "a").string(), (d / "b").string(), (d / "missing").string() });
    CHECK(ports.size() == 2);
    CHECK(ports[0].name == "can0" && ports[0].node == "can1" && !ports[0].vehicle && ports[0].cls == "actuator");
    CHECK(ports[1].lines.size() == 2 && ports[1].lines[0].output && !ports[1].lines[1].output);
    CHECK(ports[1].lines[1].edge == "both" && ports[1].lines[1].debounceMs == 20 && ports[1].lines[1].cls == "sensor");
    CHECK_THROWS(parsePort(json::parse(R"({"name": "x", "kind": "usb", "node": "/dev/x"})")));
    CHECK(parsePort(json::parse(R"({"name": "v", "kind": "can", "node": "can0", "vehicle": true})")).cls == "vehicle");
}

TEST("grants: port covers lines, writes need w, root may do anything")
{
    const Grants g(json::parse(R"({
        "esca-iot": {"rs485-0": "rw", "dio.out1": "w", "dio": "r"},
        "esca-vehicle": {"*": "r"}})"));
    CHECK(g.allowed("esca-iot", "rs485-0", true));
    CHECK(g.allowed("esca-iot", "dio.out1", true));
    CHECK(!g.allowed("esca-iot", "dio.out2", true));
    CHECK(g.allowed("esca-iot", "dio.out2", false));
    CHECK(!g.allowed("esca-iot", "can0", false));
    CHECK(g.allowed("esca-vehicle", "can0", false));
    CHECK(!g.allowed("esca-vehicle", "can0", true));
    CHECK(!g.allowed("nobody", "can0", false));
    CHECK(g.allowed("root", "can0", true));
}

TEST("rate limit per key per second")
{
    RateLimit r(3);
    const auto t0 = std::chrono::steady_clock::now();
    CHECK(r.take("a", t0) && r.take("a", t0) && r.take("a", t0));
    CHECK(!r.take("a", t0 + std::chrono::milliseconds(500)));
    CHECK(r.take("b", t0));
    CHECK(r.take("a", t0 + std::chrono::milliseconds(1000)));
}

TEST("the CAN ring keeps order and counts what a slow reader lost")
{
    auto w = CanRing::create(8);
    auto r = CanRing::attach(dup(w.memfd()), dup(w.eventFd()));
    const uint8_t d[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };
    CanSlot s;
    uint64_t lost;
    CHECK(!r.next(s, lost));
    w.push(0x100, d, 8, 11);
    w.push(0x101, d, 3, 12);
    CHECK(r.next(s, lost) && s.id == 0x100 && s.dlc == 8 && s.tsNs == 11 && lost == 0 && s.seq == 1);
    CHECK(r.next(s, lost) && s.id == 0x101 && s.dlc == 3 && s.data[2] == 3);
    CHECK(!r.next(s, lost));
    for (uint32_t i = 0; i < 20; ++i)
        w.push(0x200 + i, d, 1, i);
    CHECK(r.next(s, lost) && lost == 12 && s.id == 0x200 + 12);
    r.drainEvent();
    // Readers may not resize the ring.
    CHECK(ftruncate(r.memfd(), 1) != 0);
    CHECK_THROWS(CanRing::attach(memfd_create("x", 0), -1));
}

TEST("DBC messages and signals parse")
{
    const Dbc dbc = Dbc::parse(kDbc);
    CHECK(dbc.messages().size() == 3);
    const auto &eec1 = dbc.messages().at(2364540158u & 0x1FFFFFFFu);
    CHECK(eec1.extended && eec1.name == "EEC1" && eec1.signals.size() == 2);
    CHECK(eec1.signals[0].unit == "rpm" && eec1.signals[0].scale == 0.125);
    uint32_t id = 0;
    const DbcSignal *s = dbc.find("VehicleSpeed", &id);
    CHECK(s && id == 256 && !s->littleEndian && s->length == 16);
    CHECK(dbc.find("Muxed")->multiplexed && !dbc.find("Mux")->multiplexed);
    CHECK(!dbc.find("Nope"));
    CHECK_THROWS(Dbc::parse(" SG_ X : 0|8@1+ (1,0) [0|1] \"\" N\n"));
    CHECK_THROWS(Dbc::parse("BO_ 1 Big: 64 N\n"));
}

TEST("Intel, Motorola and signed decoding")
{
    const Dbc dbc = Dbc::parse(kDbc);
    // EngineSpeed: bytes 3-4 little-endian; 0x1A40 * 0.125 = 840 rpm.
    const uint8_t eec[8] = { 0, 0, 0xF6, 0x40, 0x1A, 0, 0, 0 };
    CHECK(*decode(*dbc.find("EngineSpeed"), eec, 8) == 840.0);
    CHECK(*decode(*dbc.find("Torque"), eec, 8) == -10.0); // 0xF6 signed
    // VehicleSpeed: bytes 0-1 big-endian; 0x2710 * 0.01 = 100 km/h.
    const uint8_t sp[8] = { 0x27, 0x10, 0, 0, 0, 0, 0, 0 };
    const auto v = decode(*dbc.find("VehicleSpeed"), sp, 8);
    CHECK(v && *v > 99.999 && *v < 100.001);
    // Odd: start 4, 8 bits Motorola: bits 4..0 of byte 0, then 7..5 of byte 1.
    const uint8_t odd[8] = { 0x15, 0xA0, 0, 0, 0, 0, 0, 0 };
    CHECK(*decode(*dbc.find("Odd"), odd, 8) == double(((0x15 & 0x1F) << 3) | (0xA0 >> 5)));
    // Too short a frame decodes nothing; multiplexed signals are skipped.
    CHECK(!decode(*dbc.find("VehicleSpeed"), sp, 1));
    CHECK(!decode(*dbc.find("Muxed"), sp, 8));
}

TEST("signal table: mapping, deadband, staleness, lines")
{
    const Dbc dbc = Dbc::parse(kDbc);
    SignalTable t(json::parse(R"({"port": "can0", "signals": {
        "speed_kmh": {"dbc": "VehicleSpeed", "period_ms": 20, "deadband": 0.5},
        "battery_v": {"dbc": "BatteryVoltage", "period_ms": 100},
        "ignition": {"line": "dio.in2"}}})"), dbc);
    CHECK((t.canIds() == std::vector<uint32_t> { 256, 512 }));
    CHECK((t.lines() == std::vector<std::string> { "dio.in2" }));
    CHECK(t.get("speed_kmh")->unit == "km/h");
    const uint64_t ms = 1'000'000;
    uint8_t sp[8] = { 0x27, 0x10, 0, 0, 0, 0, 0, 0 };
    auto c = t.onFrame(256, sp, 8, 5, 1000 * ms);
    CHECK(c.size() == 1 && c[0].name == "speed_kmh");
    sp[1] = 0x20; // +0.16 km/h, inside the deadband
    CHECK(t.onFrame(256, sp, 8, 6, 1010 * ms).empty());
    sp[0] = 0x28; // +2.56 km/h
    CHECK(t.onFrame(256, sp, 8, 7, 1020 * ms).size() == 1);
    // battery has never been seen, speed is fresh.
    auto st = t.checkStale(1030 * ms);
    CHECK(st.size() == 1 && st[0].first == "speed_kmh" && !st[0].second);
    CHECK(t.checkStale(1070 * ms).empty());          // 50 ms < 3 periods
    st = t.checkStale(1081 * ms);                    // 61 ms > 60 ms
    CHECK(st.size() == 1 && st[0].first == "speed_kmh" && st[0].second);
    CHECK(t.onLine("dio.in2", true, 9, 1100 * ms).size() == 1);
    CHECK(t.get("ignition")->v.value == 1 && !t.get("ignition")->v.stale);
    CHECK_THROWS(SignalTable(json::parse(R"({"signals": {"x": {"dbc": "Missing"}}})"), dbc));
}

int main() { return check::run_all(); }
