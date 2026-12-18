#!/usr/bin/env python3
"""Capture a few EB200 IF datagrams from an R&S EB500 over a TCP data path and print the header.

Usage: eb500_capture.py <receiver-ip> [npackets] [SHORT|LONG]
Sets the IF mode, registers a PRIV TCP path, reads packets, then deletes the path and restores the IF mode.
Frequency, bandwidth and gain are left unchanged.
"""
import socket, struct, sys, time

RX = sys.argv[1]
NPK = int(sys.argv[2]) if len(sys.argv) > 2 else 200
MODE = sys.argv[3] if len(sys.argv) > 3 else "SHORT"

ctl = socket.create_connection((RX, 5555), timeout=5)
cf = ctl.makefile("rwb")
def cmd(c, q=False):
    cf.write((c + "\n").encode()); cf.flush()
    return cf.readline().decode().strip() if q else None

data = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
data.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 << 20)
data.settimeout(5)
data.connect((RX, 5565))
me, port = data.getsockname()
data.sendall(b"\0")  # manual 6.3: one byte starts keep-alive; ignored by the device

orig = cmd("SYST:IF:REM:MODE?", True)
cmd(f"SYST:IF:REM:MODE {MODE}")
cmd(f'TRAC:TCP:TAG "{me}",{port},IF')
cmd(f'TRAC:TCP:FLAG "{me}",{port},"OPT","PRIV"')

buf = bytearray()
def need(n):
    while len(buf) < n:
        chunk = data.recv(1 << 20)
        if not chunk: raise EOFError("data socket closed")
        buf.extend(chunk)

pk = []
try:
    t0 = time.time()
    while len(pk) < NPK and time.time() - t0 < 10:
        need(16)
        magic, = struct.unpack(">I", buf[:4])
        if magic != 0x000EB200:  # resync
            i = buf.find(b"\x00\x0e\xb2\x00", 1)
            del buf[: i if i > 0 else len(buf) - 3]
            continue
        size, = struct.unpack(">I", buf[12:16])
        need(size)
        pk.append((time.time(), bytes(buf[:size]))); del buf[:size]
finally:
    cmd(f'TRAC:TCP:DEL "{me}",{port}')
    cmd(f"SYST:IF:REM:MODE {orig}")
    print("restored IF mode:", cmd("SYST:IF:REM:MODE?", True), "| errors:", cmd("SYST:ERR:ALL?", True))

print(f"data path {me}:{port} -> {RX}:5565, packets: {len(pk)}")
if not pk: sys.exit(1)
seqs, counts = [], []
for i, (t, d) in enumerate(pk):
    magic, vmin, vmaj, slo, shi, size = struct.unpack(">IHHHHI", d[:16])
    seqs.append(slo | (shi << 16))
    tag, length = struct.unpack(">HH", d[16:20])
    n, ch, ohl, sel = struct.unpack(">hBBI", d[20:28])
    oh = d[28:28 + ohl]
    mode, fl, sr, flo, bw, dem, att, flags, kf = struct.unpack(">hhIIIHhHh", oh[:24])
    sc, = struct.unpack(">Q", oh[32:40]); counts.append((sc, n))
    if i < 2:
        fhi, gain = struct.unpack(">Ih", oh[40:46]); ts, = struct.unpack(">Q", oh[48:56]); src, = struct.unpack(">h", oh[56:58])
        print(f"magic={magic:#x} version={vmaj:#x}.{vmin:#x} seq={seqs[-1]} size={size}")
        print(f" tag={tag} attrlen={length} items={n} channel={ch} optheaderlen={ohl} selector={sel:#x}")
        print(f" ifmode={mode} framelen={fl} samplerate={sr} freq={flo + (fhi << 32)} bw={bw} demod={dem} {oh[24:32]!r}")
        print(f" att={att} flags={flags:#x} kfactor={kf} samplecount={sc} rxgain={gain / 10} dB src={src}")
        print(f" timestamp={ts} ({time.strftime('%Y-%m-%d %H:%M:%S', time.gmtime(ts / 1e9))} UTC)")
        if ohl > 58:
            print(" extra header bytes:", oh[58:].hex())
            if ohl >= 74:
                base, dec, itp = struct.unpack(">QII", oh[58:74]); print(f" base={base} decim={dec} interp={itp}")
        k = min(n, 4); w = 4 if mode == 2 else 2
        iq = struct.unpack(f">{2 * k}{'i' if w == 4 else 'h'}", d[28 + ohl: 28 + ohl + 2 * w * k]); print(" first IQ:", iq)
gaps = sum(1 for a, b in zip(seqs, seqs[1:]) if b != (a + 1) & 0xFFFFFFFF)
cgaps = sum(1 for (a, na), (b, _) in zip(counts, counts[1:]) if b != a + na)
dt = pk[-1][0] - pk[0][0]; tot = sum(n for _, n in counts[1:])
print(f"sequence gaps={gaps}, samplecount gaps={cgaps}, {len(pk)} packets in {dt:.2f} s, ~{tot / dt if dt else 0:.0f} samples/s")
