# com.esca.service.bus

The M6 services of the ESCA platform.

| Service | D-Bus | Design |
|---|---|---|
| `esca-busd` | `vn.sparc.esca.Bus1` | SDD-61: single owner of CAN, RS-485/232, I2C, SPI and DIO |
| `esca-vehicled` | `vn.sparc.esca.Vehicle1` | SDD-62: DBC-decoded vehicle signals with staleness |

## esca-busd

- Ports come from `ports.d/*.json` (`/usr/share/esca/bus/ports.d`, then
  `/etc/esca/bus/ports.d`; a file with the same port name replaces it).
  A port that cannot be opened is logged and the service reports Degraded.
- Every write goes through: grant (`grants.json`, user → port or `port.line`,
  `r`/`w`/`rw`) → rate limit (per user and port) → `Guard1.Check` (fails
  closed in 200 ms) → `Log1.Append`. Reads need an `r` grant.
- `CanSend` is always refused on a port marked `"vehicle": true`.
- Serial and Modbus calls run on one worker thread per port and reply
  asynchronously; Modbus RTU is implemented here (functions 1–6, 15, 16).
- `CanSubscribe` returns a sealed memfd ring and an eventfd
  (`include/esca/bus/can_ring.hpp`), so frames do not cross D-Bus one by one.
- On level L3 and on stop, every output line is set to its `safe` value.

## esca-vehicled

- `/etc/esca/vehicle/vehicle.dbc` and `/etc/esca/vehicle/signals.json`; until
  those exist the shipped example DBC is used and the service reports Degraded.
- Intel and Motorola bit order, signed values, scale and offset; multiplexed
  signals are skipped.
- A signal with `period_ms` is stale after 3 periods without a frame
  (`StaleChanged`). `deadband` suppresses small changes in `Changed`.

## Client

`esca-bus-client` (header-only, `include/esca/bus/client.hpp`): `BusClient`
and `VehicleClient`.

## Build and test

```
cmake -S . -B build && cmake --build build
build/bus-test                 # Modbus frames, grants, rate, ring, DBC decoding
test/integration.sh build      # both services on a session bus, Modbus over a pty
```
