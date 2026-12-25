#!/usr/bin/env python3
"""A Modbus RTU slave on a pseudo terminal, for test/integration.sh.

Unit 3 answers functions 3, 6 and 16 for holding registers 0..99
(initially 100, 101, ...); other addresses get exception 2. Other units
stay silent. The slave end's name is linked at argv[1].
"""
import os, pty, sys, termios, tty, time

def crc16(data):
    c = 0xFFFF
    for b in data:
        c ^= b
        for _ in range(8):
            c = (c >> 1) ^ 0xA001 if c & 1 else c >> 1
    return bytes([c & 0xFF, c >> 8])

master, slave = pty.openpty()
tty.setraw(master)
link = sys.argv[1]
os.symlink(os.ttyname(slave), link)
regs = [100 + i for i in range(100)]
buf = b""
while True:
    chunk = os.read(master, 256)
    buf += chunk
    time.sleep(0.003)  # let the rest of the frame arrive
    try:
        while True:
            import select
            r, _, _ = select.select([master], [], [], 0)
            if not r:
                break
            buf += os.read(master, 256)
    except OSError:
        pass
    frame, buf = buf, b""
    if len(frame) < 8 or crc16(frame[:-2]) != frame[-2:]:
        print("bad frame", frame.hex(), flush=True)
        continue
    unit, fn = frame[0], frame[1]
    if unit != 3:
        continue
    addr = int.from_bytes(frame[2:4], "big")
    def reply(body):
        out = bytes([unit]) + body
        os.write(master, out + crc16(out))
    if fn == 3:
        n = int.from_bytes(frame[4:6], "big")
        if addr + n > len(regs):
            reply(bytes([0x83, 2])); continue
        reply(bytes([3, 2 * n]) + b"".join(v.to_bytes(2, "big") for v in regs[addr:addr + n]))
    elif fn == 6:
        if addr >= len(regs):
            reply(bytes([0x86, 2])); continue
        regs[addr] = int.from_bytes(frame[4:6], "big")
        reply(frame[1:6])
    elif fn == 16:
        n = int.from_bytes(frame[4:6], "big")
        if addr + n > len(regs):
            reply(bytes([0x90, 2])); continue
        for i in range(n):
            regs[addr + i] = int.from_bytes(frame[7 + 2 * i:9 + 2 * i], "big")
        reply(frame[1:6])
    else:
        reply(bytes([fn | 0x80, 1]))
    print("served", fn, addr, flush=True)
