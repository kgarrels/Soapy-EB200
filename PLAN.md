# SoapyEB200 – SoapySDR driver for the R&S EB500 (EB200 protocol + SCPI)

## Status (2026-12-18)

v1 is built and tested. All "Features to implement" below are done, plus:
`agc_time` setting, `signal_valid` and `stream_stats` sensors, an MTU warning for
12.8 MS/s, `pixi run test` / `test-sim` tasks. See README.md for usage.

Test results:
- Parser unit tests (`pixi run test`) and simulator end-to-end test (`pixi run test-sim`) pass.
- Real EB500 (192.168.2.5): `tests/test_device.py` passes; streaming at 32 kS/s,
  320 kS/s, 1.28, 3.2 and 6.4 MS/s ran with no gaps or drops.
- 12.8 MS/s: the receiver sends no data at MTU 1500 (as the manual says); needs jumbo frames.

Found while testing:
- The flags (`"OPT","PRIV"`) must be registered **before** the IF tag, or the
  first frame comes without the optional header.
- The receiver closes the data socket after `TRAC:TCP:DEL`; that is normal.

## Architecture

```
SoapySDR app (GQRX, SDR++, CubicSDR, Python …)
        │  SoapySDR::Device API
┌───────▼──────────────────────────────────────────┐
│ SoapyEB200 module (libSoapyEB200.so / .dylib)    │
│                                                  │
│  ScpiClient ── TCP :5555 ──► EB500 (control)     │
│  Eb200Stream ── TCP :5565 ──► EB500 (I/Q data)   │
│     ├─ frame parser (EB200 header, IF tag)       │
│     └─ ring buffer → readStream()                │
└──────────────────────────────────────────────────┘
```

- **Control:** SCPI text commands over TCP (port 5555, configurable).
- **Data:** EB200 protocol over a **TCP** data connection (SCPI port + 10 = 5565).
  The driver opens the connection itself, so no incoming port has to pass the
  macOS firewall. A background thread reads the stream.
- **Path registration (tested on the unit):**
  1. Connect to `<rx>:5565`, set a large `SO_RCVBUF` before connecting, read the
     socket's own local address and port (`getsockname`).
  2. Send one byte on the data socket (the receiver ignores it; it starts TCP keep-alive).
  3. `TRAC:TCP:TAG "<local-ip>",<local-port>,IF`
  4. `TRAC:TCP:FLAG "<local-ip>",<local-port>,"OPT","PRIV"`. With `PRIV` the
     receiver deletes the path by itself when the SCPI connection closes, so a
     crashed client leaves no stream running.
  5. On close: `TRAC:TCP:DEL "<local-ip>",<local-port>`, then close the socket.
- **Framing:** TCP is a byte stream. The reader finds the magic `0x000EB200`,
  reads `DataSize`, and waits for the whole frame. If the magic is wrong it
  searches for the next one.
- **IF output:** `SYSTem:IF:REMote:MODE SHORt|LONG` (16- or 32-bit I/Q), set back
  to the previous value on close.

## Verified protocol details (manual ch. 6, pp. 492–544)

**EB200 header (16 bytes, big-endian):** `UINT32 magic = 0x000EB200`,
`UINT16 VersionMinor`, `UINT16 VersionMajor (0x02)`, `UINT16 SeqLow`, `UINT16 SeqHigh`
(32-bit sequence from VersionMinor 0x60), `UINT32 DataSize` (from 0x31).

**Generic attribute:** `UINT16 Tag` (< 5000), `UINT16 Length` (bytes after these 4).
IF tag = **901** (FSCan 101, MSCan 201, AUDio 401, IFPan 501, CW 801, VIDeo 1001,
VDPan 1101, PSCan 1201, SELCall 1301, DFPan 1401, PIFPan 1601, GPSCompass 1801).
From VersionMinor 0x50 an "advanced" attribute form exists. The parser checks the
tag value and skips any attribute it does not know.

**Trace attribute:** `INT16 NumberOfTraceItems`, `UINT8 ChannelNumber`
(0 = receiver, 1–3 = DDC1–3), `UINT8 OptionalHeaderLength`, `UINT32 SelectorFlags`
(`0x80000000` = optional header present, `0x20000000` = SWAP). Sample data starts
at `OptionalHeaderLength`, never at an offset guessed from the flags.

**IF optional header (58 bytes base):**

| Offset | Type | Field |
|---|---|---|
| 0 | INT16 | IFMode (1 = SHORT, 2 = LONG) |
| 2 | INT16 | FrameLength (bytes per I/Q frame) |
| 4 | UINT32 | SampleRate [Hz] |
| 8 | UINT32 | Freq_low [Hz] |
| 12 | UINT32 | Bandwidth [Hz] |
| 16 | UINT16 | Demodulation (0 FM, 1 AM, 2 PULS, 3 PM, 4 IQ, 5 ISB, 6 CW, 7 USB, 8 LSB) |
| 18 | INT16 | RxAttenuation |
| 20 | UINT16 | Flags (bit0 signal valid, bit1 RX blanking, bit15 K factor valid) |
| 22 | INT16 | KFactor [0.1 dB/m] |
| 24 | char[8] | Demodulation string |
| 32 | UINT64 | SampleCount (index of the first sample) |
| 40 | UINT32 | Freq_high [Hz · 2³²] |
| 44 | INT16 | RxGain [0.1 dB] |
| 46 | 2 bytes | reserved |
| 48 | UINT64 | StartTimestamp [ns since 1970, no leap seconds] |
| 56 | INT16 | SignalSource (0 antenna, 1 replay) |
| 58+ | | From VersionMinor 0x80: `UINT64 BaseSampleRate`, `UINT32 Decimation`, `UINT32 Interpolation` (exact rate = base · interp / decim) |

Samples: interleaved `INT16 I, INT16 Q` (SHORT) or `INT32 I, INT32 Q` (LONG).

**Bandwidth → I/Q sample rate (Table 6-45):**

| IF bandwidth [kHz] | Sample rate [kHz] |
|---|---|
| 0.1, 0.15 | 1 |
| 0.3 | 2 |
| 0.6, 1, 1.5 | 4 |
| 2.1, 2.4, 2.7, 3.1 | 8 |
| 4, 4.8, 6 | 16 |
| 8.333, 9, 12, 15 | 32 |
| 25, 30 | 64 |
| 50, 75 | 128 |
| 120, 150, 250 | 320 |
| 300, 500 | 640 |
| 800, 1000 | 1280 |
| 1250, 1500, 2000 | 3200 (SHORT forced) |
| 5000 | 6400 (SHORT forced) |
| 8000, 10000 | 12800 (SHORT forced; needs MTU 9000 jumbo frames, one client) |
| 12500, 15000, 20000 | 25600 – **no streaming** |

## Checked on the real receiver (192.168.2.5)

**TCP IF stream (AM, 12 kHz bandwidth, 2.407 GHz):** 79 frames in 10 s, no sequence
or sample-count gaps, 32 000 samples/s, as the table says. Version `0x02.0x64`
(so no fractional sample-rate fields), optional header length 58, tag 901,
4096 I/Q pairs per frame (16 470 bytes in SHORT, 32 854 in LONG),
channel 0, selector flags `0x80000000`.

- **Timestamp:** `StartTimestamp` stays the same in every frame; it is the start of
  sampling, and `SampleCount` keeps counting from there. The time of the first
  sample in a frame is `StartTimestamp + SampleCount · 10⁹ / SampleRate` ns.
  The receiver clock was about 70 min ahead of the Mac. Hardware time is receiver
  time; the driver doesn't correct it.
- **Scaling:** with a weak signal, SHORT samples were tiny (peak ±7, RMS 0.2) and
  LONG samples were about 2¹⁶ times larger (RMS ≈ 14 000). SHORT is the top
  16 bits of the same value, so weak signals lose almost all resolution.
  **Default to LONG** for bandwidths up to 1 MHz (the receiver forces SHORT
  above that). CF32 scaling: SHORT ÷ 2¹⁵, LONG ÷ 2³¹.

**Earlier read-only checks:**

`ROHDE&SCHWARZ,EB500,100.867/003,V04.70` · options `PS`, `HF` (no DDC option) ·
frequency 8 kHz – 3.6 GHz · bandwidth 100 Hz – 20 MHz · `INP:ATT` 0–40 dB ·
`GCON` −30 … 130 dBµV · MTU 1500 · `SYST:COMM:LAN:PING` 0 (off) ·
`TRAC:UDP? MAX` 10 paths · `SENS:DATA? "VOLT:AC"` works. A UDP path registered
fine, but no UDP packets reached the Mac (macOS firewall), which is why the
driver uses TCP.

## Features to implement (v1)

| Area | Feature | SoapySDR API | SCPI / protocol |
|---|---|---|---|
| Discovery | `driver=eb200,addr=<ip>`; check the receiver with `*IDN?` | `findEB200`, `makeEB200` | `*IDN?`, `*OPT?` |
| Identity | Driver/hardware key, serial, firmware, options | `getHardwareInfo` | `*IDN?`, `*OPT?` |
| Channels | 1 RX channel, no TX | `getNumChannels` | – |
| Frequency | Set/get tuning frequency; range read from the device; IF header frequency used for readback | `setFrequency`, `getFrequencyRange` | `FREQ`, `FREQ? MIN/MAX` |
| Sample rate | Discrete rates 1 kHz – 12.8 MHz from Table 6-45; `setSampleRate` picks the widest bandwidth with that rate; actual rate read from the IF header | `setSampleRate`, `listSampleRates` | `BAND`, IF header `SampleRate` |
| Bandwidth | Demodulation bandwidth from the table; sets the sample rate with it | `setBandwidth`, `listBandwidths` | `BAND` |
| Gain | Element `RF` = 40 − attenuation (0–40 dB, 1 dB steps) and `IF` = MGC max − MGC value; higher = more gain in both | `setGain`, `getGainRange` | `INP:ATT`, `GCON`, `GCON? MIN/MAX` |
| AGC | Automatic gain on/off | `setGainMode` | `GCON:MODE AUTO/FIX` (auto attenuation separately via a setting) |
| Antenna | `AUTO`, `X13`, `X14` (input sockets; X14 with HF option) | `listAntennas`, `setAntenna`, `getAntenna` | `ROUT:AUTO`, `ROUT:HF (@0/@1)`, `ROUT:HF? MAX` |
| Streaming | TCP data connection; native `CS16` (SHORT) and `CS32` (LONG), converted to `CF32`/`CS16` | `setupStream`, `readStream`, `activateStream` … | `TRAC:TCP:TAG … IF`, `TRAC:TCP:FLAG … "OPT","PRIV"`, `TRAC:TCP:DEL` |
| Overflow detection | TCP doesn't drop frames, so overflow means the host ring buffer was full, or a `SampleCount` jump from the receiver | `readStream` returns `SOAPY_SDR_OVERFLOW` | IF `SampleCount`, EB200 sequence |
| Timestamps | Hardware time (ns since 1970) from the IF header, advanced per sample with `SampleCount` | `hasHardwareTime`, `HAS_TIME` flag | IF header `StartTimestamp`, `SampleCount` |
| Settings | Attenuation mode (normal / low distortion), auto attenuation, demodulation (default `IQ`), IF mode SHORT/LONG (default LONG), SCPI port, data port (default SCPI + 10) | `getSettingInfo`, `writeSetting` | `INP:ATT:MODE NORM/LOWD`, `INP:ATT:AUTO`, `DEM`, `SYST:IF:REM:MODE` |
| Sensors | Signal level (dBµV); RX gain and attenuation from the IF header | `listSensors`, `readSensor` | `SENS:DATA? "VOLT:AC"` |
| Cleanup | Remove the TCP path and restore the IF mode on close; `PRIV` covers crashes | destructor | `TRAC:TCP:DEL "<ip>",<port>` |

## Not in v1 (could follow later)

- Scans (FScan, MScan, PScan), IFPan/spectrum trace, audio stream, CW/level traces
- Direction finding, selective call, video/VDPan
- Antenna switching (`ROUT:HF`, `ROUT:VUHF`), preamp (`ROUT:GAIN`)
- DDC channels 1–3 (needs the DDC option, not on this unit)
- UDP data transport, AMMOS and VITA 49 IF formats
- Device auto-discovery by broadcast
- TX (the EB500 is a receiver only)

## Project layout

```
CMakeLists.txt            # find_package(SoapySDR), SOAPY_SDR_MODULE_UTIL
src/Registration.cpp      # findEB200 / makeEB200
src/SoapyEB200.hpp/.cpp   # Device class: settings, frequency, gain, rates
src/Streaming.cpp         # setupStream / readStream, TCP reader thread
src/ScpiClient.hpp/.cpp   # TCP line-based SCPI with timeouts, error queue (SYST:ERR?)
src/Eb200Protocol.hpp/.cpp# datagram + IF attribute parser (endianness, LONG/SHORT)
src/RingBuffer.hpp        # lock-free SPSC sample buffer
tools/eb500_sim.py        # mock receiver: SCPI server + TCP I/Q test signal
tools/eb500_capture.py    # captures IF frames from a real unit over TCP and prints the header
tests/                    # parser unit tests on captured/synthetic datagrams
README.md
```

## Steps

1. CMake skeleton and module registration (`SoapySDRUtil --find=driver=eb200`).
2. SCPI client: connect, send/query, timeout, error check with `SYST:ERR?`.
3. Device controls: frequency, bandwidth/sample rate, gain/AGC, settings, sensors.
4. EB200 protocol parser plus unit tests on synthetic datagrams.
5. Streaming: TCP reader thread with framing, ring buffer, format conversion, overflow and time handling.
6. Python EB500 simulator so the full chain runs without hardware
   (`SoapySDRUtil --probe`, `--rate` against the simulator).
7. README: build, usage, network notes (jumbo frames for 8/10 MHz).

## Open points

- **12.8 MS/s untested with jumbo frames.** It needs MTU 9000 on the receiver, the
  Mac and the link; the receiver is at MTU 1500 and changing it is a network
  decision, not done here.
- **Firmware V04.70 sends protocol version 0x64**, so the exact fractional sample
  rate (0x80 and later) isn't available. The parser reads those fields only when
  `OptionalHeaderLength` is long enough.
- **Build tools:** managed with pixi (`pixi.toml`: cmake, ninja, C++ compiler,
  SoapySDR 0.8, Boost.Endian headers from conda-forge). `pixi run install` builds the module and installs
  it into the pixi environment, where `pixi run SoapySDRUtil` finds it.
