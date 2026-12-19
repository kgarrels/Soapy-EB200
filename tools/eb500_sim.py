#!/usr/bin/env python3
"""Minimal R&S EB500 simulator for testing SoapyEB200 without hardware.

SCPI control on TCP <port> (default 5555) and EB200 I/Q data on TCP <port>+10.
Implements only the commands the driver uses. The I/Q stream is a tone at
+rate/16 from the centre, amplitude 0.5 of full scale.

Usage: eb500_sim.py [--host 127.0.0.1] [--port 15555]
"""
import argparse
import math
import select
import socket
import struct
import threading
import time

BANDWIDTHS = [  # (bandwidth Hz, I/Q sample rate Hz) from manual table 6-45
    (100, 1e3), (150, 1e3), (300, 2e3), (600, 4e3), (1000, 4e3), (1500, 4e3),
    (2100, 8e3), (2400, 8e3), (2700, 8e3), (3100, 8e3), (4000, 16e3), (4800, 16e3),
    (6000, 16e3), (8333, 32e3), (9000, 32e3), (12000, 32e3), (15000, 32e3),
    (25000, 64e3), (30000, 64e3), (50000, 128e3), (75000, 128e3), (120000, 320e3),
    (150000, 320e3), (250000, 320e3), (300000, 640e3), (500000, 640e3),
    (800000, 1280e3), (1000000, 1280e3), (1250000, 3200e3), (1500000, 3200e3),
    (2000000, 3200e3), (5000000, 6400e3), (8000000, 12800e3), (10000000, 12800e3),
    (12500000, 0), (15000000, 0), (20000000, 0),
]
DEMODS = ["FM", "AM", "PULS", "PM", "IQ", "ISB", "CW", "USB", "LSB"]
FRAME_SAMPLES = 4096


class State:
    def __init__(self):
        self.lock = threading.Lock()
        self.freq = 98_500_000
        self.band = 12000
        self.demod = "FM"
        self.att = 0
        self.att_auto = 1
        self.att_mode = "NORM"
        self.mgc = 50
        self.gcon_mode = "AUTO"
        self.gcon_time = "DEF"
        self.if_mode = "OFF"
        self.rout_auto = 1
        self.hf_input = 0  # 0 = X13, 1 = X14
        self.hf_limit = 30_000_000
        self.paths = {}  # (ip, port) -> {"tags": set, "flags": set, "owner": id}
        self.start_ns = time.time_ns()
        self.sample_count = 0

    def rate(self):
        return dict(BANDWIDTHS)[self.band]


def snap_bandwidth(v):
    for bw, _ in BANDWIDTHS:
        if bw >= v * 0.999:
            return bw
    return BANDWIDTHS[-1][0]


def parse_path(args):
    parts = [p.strip() for p in args.split(",")]
    return (parts[0].strip('"'), int(parts[1])), [p.strip('"').upper() for p in parts[2:]]


def num(arg, lo, hi, cur):
    a = arg.strip().upper()
    if a.startswith("MIN"):
        return lo
    if a.startswith("MAX"):
        return hi
    if a == "UP":
        return cur + 1
    if a == "DOWN":
        return cur - 1
    return float(a.split()[0])


class ScpiSession(threading.Thread):
    def __init__(self, state, conn, sid):
        super().__init__(daemon=True)
        self.s, self.conn, self.sid, self.errors = state, conn, sid, []

    def err(self, code, text):
        self.errors.append(f'{code},"{text}"')

    def handle(self, line):
        s = self.s
        line = line.strip()
        if not line:
            return None
        head, _, arg = line.partition(" ")
        h = head.upper()
        if h.startswith(":"):
            h = h[1:]
        q = h.endswith("?")
        if h.startswith("SENS:") and not h.startswith("SENS:DATA"):
            h = h[5:]
        with s.lock:
            if h == "*CLS":
                self.errors.clear()
            elif h == "*IDN?":
                return "ROHDE&SCHWARZ,EB500,999.999/001,V04.70-SIMULATOR"
            elif h == "*OPT?":
                return "PS,0,0,0,0,0,0,0,0,0,HF,0,0"
            elif h == "*OPC?":
                return "1"
            elif h in ("SYST:ERR?", "SYST:ERR:ALL?"):
                if not self.errors:
                    return '0,"No error"'
                if h == "SYST:ERR?":
                    return self.errors.pop(0)
                out = ",".join(self.errors)
                self.errors.clear()
                return out
            elif h in ("FREQ", "FREQ?"):
                if q:
                    a = arg.upper()
                    return "8000" if a.startswith("MIN") else "3600000000" if a.startswith("MAX") else str(int(s.freq))
                f = num(arg, 8000, 3.6e9, s.freq)
                if not 8000 <= f <= 3.6e9:
                    self.err(-222, "Data out of range")
                else:
                    s.freq = int(f)
            elif h in ("BAND", "BAND?"):
                if q:
                    a = arg.upper()
                    return "100" if a.startswith("MIN") else "20000000" if a.startswith("MAX") else str(s.band)
                s.band = snap_bandwidth(num(arg, 100, 20e6, s.band))
            elif h in ("DEM", "DEM?"):
                if q:
                    return s.demod
                d = arg.strip().upper()
                d = "PULS" if d.startswith("PULS") else d
                if d not in DEMODS:
                    self.err(-224, "Illegal parameter value")
                else:
                    s.demod = d
            elif h in ("INP:ATT", "INP:ATT?"):
                if q:
                    return str(s.att)
                v = int(num(arg, 0, 40, s.att))
                if not 0 <= v <= 40:
                    self.err(-222, "Data out of range")
                else:
                    s.att, s.att_auto = v, 0
            elif h in ("INP:ATT:AUTO", "INP:ATT:AUTO?"):
                if q:
                    return str(s.att_auto)
                s.att_auto = 1 if arg.strip().upper() in ("ON", "1") else 0
            elif h in ("INP:ATT:MODE", "INP:ATT:MODE?"):
                if q:
                    return s.att_mode
                s.att_mode = "LOWD" if arg.strip().upper().startswith("LOWD") else "NORM"
            elif h in ("GCON", "GCON?"):
                if q:
                    a = arg.upper()
                    return "-30" if a.startswith("MIN") else "130" if a.startswith("MAX") else str(s.mgc)
                s.mgc = int(num(arg, -30, 130, s.mgc))
            elif h in ("GCON:MODE", "GCON:MODE?"):
                if q:
                    return s.gcon_mode
                s.gcon_mode = "AUTO" if arg.strip().upper() in ("AUTO", "AGC") else "FIX"
            elif h in ("GCON:AUTO:TIME", "GCON:AUTO:TIME?"):
                if q:
                    return s.gcon_time
                s.gcon_time = arg.strip().upper()[:4]
            elif h in ("SYST:IF:REM:MODE", "SYST:IF:REM:MODE?"):
                if q:
                    return {"SHORT": "SHOR"}.get(s.if_mode, s.if_mode)
                m = arg.strip().upper()
                m = "SHORT" if m.startswith("SHOR") else m
                if m not in ("OFF", "SHORT", "LONG"):
                    self.err(-224, "Illegal parameter value")
                else:
                    s.if_mode = m
            elif h in ("ROUT:AUTO", "ROUT:AUTO?"):
                if q:
                    return str(s.rout_auto)
                s.rout_auto = 1 if arg.strip().upper() in ("ON", "1") else 0
            elif h in ("ROUT:HF", "ROUT:HF?"):
                if q:
                    a = arg.upper()
                    v = 0 if a.startswith("MIN") else 1 if a.startswith("MAX") else s.hf_input
                    return f"#14(@{v})"
                v = arg.replace(" ", "")
                if v not in ("(@0)", "(@1)"):
                    self.err(-224, "Illegal parameter value")
                else:
                    s.hf_input, s.rout_auto = int(v[2]), 0
            elif h == "FREQ:RANG:HF?":
                return str(s.hf_limit)
            elif h == "SYST:COMM:LAN:ACT:MTU?":
                return "1500"
            elif h == "SENS:DATA?":
                return "23.4"
            elif h in ("TRAC:TCP:TAG", "TRAC:TCP:FLAG"):
                key, items = parse_path(arg)
                p = s.paths.setdefault(key, {"tags": set(), "flags": set(), "owner": None})
                (p["tags"] if h.endswith("TAG") else p["flags"]).update(items)
                if "PRIV" in p["flags"]:
                    p["owner"] = self.sid
            elif h == "TRAC:TCP:DEL":
                if arg.strip().upper() == "ALL":
                    s.paths.clear()
                else:
                    key, _ = parse_path(arg)
                    s.paths.pop(key, None)
            else:
                self.err(-113, "Undefined header")
                return "" if q else None
        return None

    def run(self):
        f = self.conn.makefile("rwb")
        try:
            for raw in f:
                for part in raw.decode(errors="replace").split(";"):
                    reply = self.handle(part)
                    if reply is not None:
                        f.write((reply + "\n").encode())
                        f.flush()
        except OSError:
            pass
        finally:
            with self.s.lock:  # PRIV paths die with their SCPI client
                for k in [k for k, p in self.s.paths.items() if p["owner"] == self.sid]:
                    del self.s.paths[k]
            self.conn.close()


def build_frame(seq, mode, rate, freq, bw, demod, count, start_ns, payload):
    n = FRAME_SAMPLES
    comp = 4 if mode == 2 else 2
    oh = struct.pack(">hhIIIHhHh8sQIhhQh", mode, 2 * comp, int(rate), freq & 0xFFFFFFFF, bw,
                     DEMODS.index(demod), 0, 1, 0x7FFF, demod.encode(), count, freq >> 32, 0, 0, start_ns, 0)
    trace = struct.pack(">hBBI", n, 0, len(oh), 0x80000000) + oh + payload
    attr = struct.pack(">HH", 901, len(trace)) + trace
    size = 16 + len(attr)
    return struct.pack(">IHHHHI", 0x000EB200, 0x64, 0x02, seq & 0xFFFF, (seq >> 16) & 0xFFFF, size) + attr


def tone_payload(mode):
    amp = 0.5 * (2 ** 31 - 1 if mode == 2 else 2 ** 15 - 1)
    fmt = ">i" if mode == 2 else ">h"
    out = bytearray()
    for i in range(FRAME_SAMPLES):  # rate/16 tone: 256 whole periods per frame
        ph = 2 * math.pi * i / 16
        out += struct.pack(fmt, int(amp * math.cos(ph))) + struct.pack(fmt, int(amp * math.sin(ph)))
    return bytes(out)


PAYLOADS = {1: tone_payload(1), 2: tone_payload(2)}


def data_session(state, conn, peer):
    seq, next_t = 1, None
    try:
        while True:
            if select.select([conn], [], [], 0)[0] and conn.recv(16) == b"":
                return  # client closed the data connection
            with state.lock:
                p = state.paths.get(peer)
                active = p is not None and "IF" in p["tags"] and state.if_mode in ("SHORT", "LONG")
                rate = state.rate()
                mode = 1 if state.if_mode == "SHORT" or state.band > 1_000_000 else 2
                args = (mode, rate, state.freq, state.band, state.demod, state.sample_count, state.start_ns)
                if active and rate:
                    state.sample_count += FRAME_SAMPLES
            if not active or not rate:
                next_t = None
                time.sleep(0.05)
                continue
            now = time.monotonic()
            next_t = now if next_t is None else next_t
            if next_t > now:
                time.sleep(next_t - now)
            conn.sendall(build_frame(seq, *args, PAYLOADS[mode]))
            seq += 1
            next_t += FRAME_SAMPLES / rate
    except OSError:
        pass
    finally:
        conn.close()


def serve(sock, fn):
    while True:
        conn, addr = sock.accept()
        fn(conn, addr)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=15555)
    a = ap.parse_args()
    state = State()

    def listen(port):
        s = socket.socket()
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind((a.host, port))
        s.listen(8)
        return s

    ctl, dat = listen(a.port), listen(a.port + 10)
    ids = iter(range(1, 1 << 30))
    threading.Thread(target=serve, args=(dat, lambda c, ad: threading.Thread(
        target=data_session, args=(state, c, ad), daemon=True).start()), daemon=True).start()
    print(f"EB500 simulator: SCPI {a.host}:{a.port}, data {a.host}:{a.port + 10}", flush=True)
    serve(ctl, lambda c, ad: ScpiSession(state, c, next(ids)).start())


if __name__ == "__main__":
    main()
