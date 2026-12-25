#!/bin/bash
# Runs esca-busd and esca-vehicled on a private session bus. A pseudo
# terminal stands in for the RS-485 port with a Modbus slave on the other
# end; busctl prints error messages, not names. There is no CAN or GPIO on the host, so those ports are absent.
#   test/integration.sh <build dir>
set -u
BUILD=$(cd "${1:?build dir}" && pwd)
SRC=$(cd "$(dirname "$0")/.." && pwd)
if [ -z "${DBUS_SESSION_BUS_ADDRESS:-}" ] || [ -z "${ESCA_IN_SESSION:-}" ]; then
    ESCA_IN_SESSION=1 exec dbus-run-session -- "$0" "$@"
fi
T=$(mktemp -d)
trap 'kill $(jobs -p) 2>/dev/null; wait 2>/dev/null; rm -rf "$T"' EXIT
mkdir -p "$T/etc/esca/bus/ports.d" "$T/etc/esca/vehicle"
export ESCA_CONFIG_ROOT=$T ESCA_LOG_STDERR=1
ME=$(id -un)
pass=0 fail=0
ok() { echo "PASS $1"; pass=$((pass + 1)); }
ko() { echo "FAIL $1"; fail=$((fail + 1)); }
check() { if eval "$2"; then ok "$1"; else ko "$1"; fi; }

# Modbus slave on a pty: unit 3, holding registers 0.. = 100, 101, ...
python3 -u "$SRC/test/modbus_slave.py" "$T/tty" > "$T/slave.out" 2>&1 &
for _ in $(seq 50); do [ -e "$T/tty" ] && break; sleep 0.1; done

cat > "$T/etc/esca/bus/ports.d/20-rs485-0.json" <<J
{"name": "rs485-0", "kind": "serial", "node": "$T/tty", "params": {"baud": 115200}}
J
cat > "$T/etc/esca/bus/ports.d/10-can0.json" <<J
{"name": "can0", "kind": "can", "node": "vcan-absent", "vehicle": true}
J
cat > "$T/etc/esca/bus/grants.json" <<J
{"$ME": {"rs485-0": "rw", "can0": "r"}}
J
cat > "$T/etc/esca/bus.conf" <<J
[bus]
ports_dir = $T/etc/esca/bus/ports.d
grants = $T/etc/esca/bus/grants.json
guard = false
writes_per_second = 3
J
cp "$SRC/data/defaults/vehicle/example.dbc" "$T/etc/esca/vehicle/vehicle.dbc"
cp "$SRC/data/defaults/vehicle/signals.json" "$T/etc/esca/vehicle/signals.json"
cat > "$T/etc/esca/vehicle.conf" <<J
[vehicle]
dbc = $T/etc/esca/vehicle/vehicle.dbc
signals = $T/etc/esca/vehicle/signals.json
J

"$BUILD/esca-busd" --session > "$T/bus.out" 2>&1 &
"$BUILD/esca-vehicled" --session > "$T/vehicle.out" 2>&1 &
sleep 1.5
B="busctl --user"
call() { $B call vn.sparc.esca.Bus1 /vn/sparc/esca/Bus1 vn.sparc.esca.Bus1 "$@" 2>&1; }

check "ListPorts shows both ports" '[[ "$(call ListPorts)" == *rs485-0*open* && "$(call ListPorts)" == *can0* ]]'
check "absent CAN port is reported" 'grep -q "port can0 unavailable" "$T/bus.out"'
check "ModbusRead returns the slave registers" '[ "$(call ModbusRead sysqq rs485-0 3 holding 0 4)" = "aq 4 100 101 102 103" ]'
check "ModbusWrite then read back" '[ -z "$(call ModbusWrite sysqaq rs485-0 3 holding 2 1 555)" ] && [ "$(call ModbusRead sysqq rs485-0 3 holding 2 1)" = "aq 1 555" ]'
check "Modbus exception is an error" '[[ "$(call ModbusRead sysqq rs485-0 3 holding 900 1)" == *Timeout* || "$(call ModbusRead sysqq rs485-0 3 holding 900 1)" == *exception* ]]'
check "Modbus to a silent unit times out" '[[ "$(call ModbusRead sysqq rs485-0 9 holding 0 1)" == *imeout* ]]'
check "bad table is InvalidArgument" '[[ "$(call ModbusRead sysqq rs485-0 3 bogus 0 1)" == *"table must be"* ]]'
sleep 1.1
r=""; for i in 1 2 3 4; do r="$r$(call ModbusWrite sysqaq rs485-0 3 holding 2 1 7 | tr -d '\n')|"; done
check "writes are rate limited" '[[ "$r" == *"too many writes"* ]]'
check "CAN on an absent port is NotFound" '[[ "$(call CanSend suay can0 256 1 0)" == *"no CAN port"* ]]'
check "unknown line is NotFound" '[[ "$(call GpioSet sb dio.out1 true)" == *"no line"* ]]'

sed -i "s/\"$ME\"/\"someone-else\"/" "$T/etc/esca/bus/grants.json"
kill %2 2>/dev/null; wait %2 2>/dev/null
"$BUILD/esca-busd" --session > "$T/bus2.out" 2>&1 &
sleep 1
check "no grant is Denied" '[[ "$(call ModbusRead sysqq rs485-0 3 holding 0 1)" == *"may not read"* ]]'

V="busctl --user call vn.sparc.esca.Vehicle1 /vn/sparc/esca/Vehicle1 vn.sparc.esca.Vehicle1"
check "ListSignals lists the mapping" '[[ "$($V ListSignals 2>&1)" == *speed_kmh*km/h*unknown* ]]'
check "Get before any frame is Unavailable" '[[ "$($V Get s speed_kmh 2>&1)" == *"not been received"* ]]'
check "Get of an unknown name is NotFound" '[[ "$($V Get s nope 2>&1)" == *"no signal"* ]]'
check "Subscribe to known names" '[ -z "$($V Subscribe as 1 speed_kmh 2>&1)" ]'
check "vehicled keeps running without the CAN port" 'kill -0 %3'

echo "$pass passed, $fail failed"
[ $fail -eq 0 ] || { echo "--- bus.out"; cat "$T/bus.out"; echo "--- vehicle.out"; cat "$T/vehicle.out"; echo "--- slave"; cat "$T/slave.out"; }
[ $fail -eq 0 ]
