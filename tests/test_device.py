#!/usr/bin/env python3
"""End-to-end test of the SoapyEB200 driver through the SoapySDR Python API.

Against the simulator:   test_device.py --addr 127.0.0.1 --port 15555 --sim
Against a real EB500:    test_device.py --addr 192.168.2.5

On a real receiver the test saves frequency, bandwidth, demodulation, gain
settings and restores them at the end.
"""
import argparse
import sys
import time

import numpy as np
import SoapySDR
from SoapySDR import SOAPY_SDR_CF32, SOAPY_SDR_CS16, SOAPY_SDR_HAS_TIME, SOAPY_SDR_OVERFLOW, SOAPY_SDR_RX

failures = []


def check(cond, msg):
    print(("  ok   " if cond else "  FAIL ") + msg)
    if not cond:
        failures.append(msg)


def read_samples(dev, rx, n, fmt=np.complex64, timeout_s=10.0):
    buf = np.zeros(4096, dtype=fmt)
    out, times, overflows = [], [], 0
    got, t_end = 0, time.time() + timeout_s
    while got < n and time.time() < t_end:
        sr = dev.readStream(rx, [buf], len(buf), timeoutUs=500000)
        if sr.ret == SOAPY_SDR_OVERFLOW:
            overflows += 1
            continue
        if sr.ret <= 0:
            continue
        if sr.flags & SOAPY_SDR_HAS_TIME:
            times.append((got, sr.timeNs))
        out.append(buf[: sr.ret].copy())
        got += sr.ret
    return (np.concatenate(out) if out else np.zeros(0, fmt)), times, overflows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--addr", required=True)
    ap.add_argument("--port", default="5555")
    ap.add_argument("--sim", action="store_true", help="simulator: also check the test tone")
    ap.add_argument("--rate", type=float, default=320e3)
    a = ap.parse_args()

    found = SoapySDR.Device.enumerate(f"driver=eb200,addr={a.addr},port={a.port}")
    check(len(found) == 1, f"enumerate finds one device ({len(found)})")
    dev = SoapySDR.Device(f"driver=eb200,addr={a.addr},port={a.port}")
    print("  ", dict(dev.getHardwareInfo())["idn"])

    # Save what we change on a real receiver
    saved = dict(freq=dev.getFrequency(SOAPY_SDR_RX, 0), bw=dev.getBandwidth(SOAPY_SDR_RX, 0),
                 agc=dev.getGainMode(SOAPY_SDR_RX, 0), rf=dev.getGain(SOAPY_SDR_RX, 0, "RF"),
                 ifg=dev.getGain(SOAPY_SDR_RX, 0, "IF"), att_auto=dev.readSetting("att_auto"),
                 antenna=dev.getAntenna(SOAPY_SDR_RX, 0))
    try:
        run(dev, a)
    finally:
        dev.setFrequency(SOAPY_SDR_RX, 0, saved["freq"])
        dev.setBandwidth(SOAPY_SDR_RX, 0, saved["bw"])
        dev.setGain(SOAPY_SDR_RX, 0, "RF", saved["rf"])
        dev.setGain(SOAPY_SDR_RX, 0, "IF", saved["ifg"])
        dev.setGainMode(SOAPY_SDR_RX, 0, saved["agc"])
        dev.writeSetting("att_auto", saved["att_auto"])
        dev.setAntenna(SOAPY_SDR_RX, 0, saved["antenna"])
        print(f"  restored frequency, bandwidth, gain settings and antenna {saved['antenna']}")

    print("FAILED: %d" % len(failures) if failures else "all device tests passed")
    return 1 if failures else 0


def run(dev, a):
    # Controls
    dev.setFrequency(SOAPY_SDR_RX, 0, 100.1e6)
    check(abs(dev.getFrequency(SOAPY_SDR_RX, 0) - 100.1e6) < 1, "frequency set and read back")
    dev.setSampleRate(SOAPY_SDR_RX, 0, 1.0e6)
    check(dev.getSampleRate(SOAPY_SDR_RX, 0) == 1.28e6, "1 MS/s request gives 1.28 MS/s")
    check(dev.getBandwidth(SOAPY_SDR_RX, 0) == 1e6, "... with 1 MHz bandwidth")
    dev.setBandwidth(SOAPY_SDR_RX, 0, 900e3)
    check(dev.getBandwidth(SOAPY_SDR_RX, 0) == 1e6, "900 kHz bandwidth at 1.28 MS/s gives 1 MHz")
    dev.setBandwidth(SOAPY_SDR_RX, 0, 500e3)
    check(dev.getBandwidth(SOAPY_SDR_RX, 0) == 800e3, "500 kHz bandwidth at 1.28 MS/s gives 800 kHz")
    check(dev.getSampleRate(SOAPY_SDR_RX, 0) == 1.28e6, "... and the rate stays 1.28 MS/s")
    dev.setSampleRate(SOAPY_SDR_RX, 0, 32e3)
    dev.setBandwidth(SOAPY_SDR_RX, 0, 10e3)
    check(dev.getBandwidth(SOAPY_SDR_RX, 0) == 12e3, "10 kHz bandwidth at 32 kS/s gives 12 kHz")
    check(dev.getSampleRate(SOAPY_SDR_RX, 0) == 32e3, "... and the rate stays 32 kS/s")
    # What gqrx does: rate first, then a 30 MHz bandwidth
    dev.setSampleRate(SOAPY_SDR_RX, 0, 320e3)
    dev.setBandwidth(SOAPY_SDR_RX, 0, 30e6)
    check(dev.getSampleRate(SOAPY_SDR_RX, 0) == 320e3, "30 MHz bandwidth request keeps 320 kS/s")
    check(dev.getBandwidth(SOAPY_SDR_RX, 0) == 250e3, "... with the widest bandwidth for it (250 kHz)")
    check(max(dev.listSampleRates(SOAPY_SDR_RX, 0)) == 6.4e6, "12.8 MS/s not offered at MTU 1500")
    dev.setGainMode(SOAPY_SDR_RX, 0, False)
    check(not dev.getGainMode(SOAPY_SDR_RX, 0), "AGC off")
    dev.setGain(SOAPY_SDR_RX, 0, "RF", 30)
    check(dev.getGain(SOAPY_SDR_RX, 0, "RF") == 30, "RF gain 30 dB (10 dB attenuation)")
    dev.setGain(SOAPY_SDR_RX, 0, "IF", 80)
    check(dev.getGain(SOAPY_SDR_RX, 0, "IF") == 80, "IF gain 80")
    dev.setGainMode(SOAPY_SDR_RX, 0, True)
    check(dev.getGainMode(SOAPY_SDR_RX, 0), "AGC on")
    check(dev.readSetting("demod") == "IQ", "demodulation is IQ")
    try:
        dev.writeSetting("demod", "BOGUS")
        check(False, "bad setting raises an error")
    except Exception:
        check(True, "bad setting raises an error")
    print("   level sensor:", dev.readSensor(SOAPY_SDR_RX, 0, "level"))

    # Antenna sockets
    ants = list(dev.listAntennas(SOAPY_SDR_RX, 0))
    check(ants[:2] == ["AUTO", "X13 HF/V/UHF"] and ants[2:] in ([], ["X14 HF"]), f"antennas listed: {ants}")
    for ant in ants[1:] + ["AUTO"]:
        dev.setAntenna(SOAPY_SDR_RX, 0, ant)
        check(dev.getAntenna(SOAPY_SDR_RX, 0) == ant, f"antenna {ant} set and read back")
    dev.setAntenna(SOAPY_SDR_RX, 0, "X13")
    check(dev.getAntenna(SOAPY_SDR_RX, 0) == ants[1], "short name X13 selects the X13 entry")
    try:
        dev.setAntenna(SOAPY_SDR_RX, 0, "X99")
        check(False, "unknown antenna raises an error")
    except Exception:
        check(True, "unknown antenna raises an error")

    # Streaming at the requested rate, CF32
    dev.setSampleRate(SOAPY_SDR_RX, 0, a.rate)
    rate = dev.getSampleRate(SOAPY_SDR_RX, 0)
    rx = dev.setupStream(SOAPY_SDR_RX, SOAPY_SDR_CF32)
    dev.activateStream(rx)
    t0 = time.time()
    n = int(rate * 2)
    x, times, ovf = read_samples(dev, rx, n)
    dt = time.time() - t0
    check(len(x) >= n, f"read {len(x)} CF32 samples at {rate:.0f} S/s in {dt:.2f} s")
    check(ovf == 0, f"no overflows ({ovf})")
    check(len(times) > 0, "samples carry hardware timestamps")
    if len(times) > 1:
        (i0, t0ns), (i1, t1ns) = times[0], times[-1]
        expect = (i1 - i0) / rate * 1e9
        check(abs((t1ns - t0ns) - expect) < 2e3, f"timestamps follow the sample count (error {(t1ns - t0ns) - expect:.0f} ns)")
    check(np.all(np.abs(x) <= 1.0), "CF32 samples within full scale")
    check(np.any(x != 0), "samples are not all zero")
    print("   stream stats:", dev.readSensor(SOAPY_SDR_RX, 0, "stream_stats"), "| rx_gain",
          dev.readSensor(SOAPY_SDR_RX, 0, "rx_gain"), "dB")
    print("   protocol version:", dict(dev.getHardwareInfo()).get("eb200_protocol_version"))
    if a.sim and len(x) >= 4096:
        spec = np.abs(np.fft.fft(x[:4096]))
        peak = np.fft.fftfreq(4096, 1 / rate)[np.argmax(spec)]
        check(abs(peak - rate / 16) < rate / 4096 * 2, f"simulator tone at +rate/16 ({peak:.0f} Hz)")
        check(abs(np.abs(x[:4096]).mean() - 0.5) < 0.01, "tone amplitude 0.5 full scale")
    dev.deactivateStream(rx)
    dev.closeStream(rx)

    # CS16, reactivated stream
    rx = dev.setupStream(SOAPY_SDR_RX, SOAPY_SDR_CS16)
    dev.activateStream(rx)
    buf = np.zeros(2 * 4096, dtype=np.int16)
    got = 0
    for _ in range(50):
        sr = dev.readStream(rx, [buf], 4096, timeoutUs=500000)
        if sr.ret > 0:
            got += sr.ret
        if got >= 8192:
            break
    check(got >= 8192, f"CS16 stream after restart ({got} samples)")
    dev.deactivateStream(rx)
    dev.closeStream(rx)


if __name__ == "__main__":
    sys.exit(main())
