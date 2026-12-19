# SoapyEB200

SoapySDR driver for the Rohde & Schwarz EB500 monitoring receiver. The receiver is
controlled over SCPI (TCP 5555), and the I/Q stream comes in over a TCP data
connection (port 5565) in the EB200 protocol. Any SoapySDR application (GQRX,
SDR++, CubicSDR, GNU Radio, Python …) can then use the EB500 as an I/Q source.

Tested with an EB500, firmware V04.70, EB200 protocol version 2.64.

## Build

Dependencies come from [pixi](https://pixi.sh) (cmake, ninja, C++ compiler,
SoapySDR 0.8 and the header-only Boost.Endian from conda-forge):

```bash
pixi run install      # configure, build, install the module into the pixi env
pixi run test         # protocol parser unit tests
pixi run test-sim     # end-to-end test against the built-in EB500 simulator
```

`pixi run install` puts `libeb200Support.so` into
`.pixi/envs/default/lib/SoapySDR/modules0.9`, where `pixi run SoapySDRUtil` and
the pixi Python find it. To build against another SoapySDR installation, use plain
CMake with `-DCMAKE_INSTALL_PREFIX=<SoapySDR prefix>`.

## Use

There is no network discovery; give the receiver's address:

```bash
pixi run SoapySDRUtil --find="driver=eb200,addr=192.168.2.5"
pixi run SoapySDRUtil --probe="driver=eb200,addr=192.168.2.5"
pixi run SoapySDRUtil --args="driver=eb200,addr=192.168.2.5" --rate=1.28e6 --direction=RX
```

```python
import SoapySDR, numpy as np
from SoapySDR import SOAPY_SDR_RX, SOAPY_SDR_CF32
dev = SoapySDR.Device("driver=eb200,addr=192.168.2.5")
dev.setFrequency(SOAPY_SDR_RX, 0, 100.1e6)
dev.setSampleRate(SOAPY_SDR_RX, 0, 320e3)
rx = dev.setupStream(SOAPY_SDR_RX, SOAPY_SDR_CF32)
dev.activateStream(rx)
buf = np.zeros(4096, np.complex64)
sr = dev.readStream(rx, [buf], len(buf))   # sr.ret samples, sr.timeNs receiver time
```

### Device arguments

| Key | Default | Meaning |
|---|---|---|
| `addr` | – | Receiver IP address or host name (required) |
| `port` | 5555 | SCPI port |
| `data_port` | port + 10 | TCP data port |
| `demod` | `IQ` | Demodulation set on open; `keep` leaves the receiver's setting alone |
| `if_mode` | `LONG` | `LONG` = 32-bit, `SHORT` = 16-bit I/Q |
| `timeout_ms` | 3000 | SCPI and connect timeout |

## What the driver does

- **Frequency:** element `RF`, range read from the receiver (`FREQ? MIN/MAX`).
- **Antenna:** the input sockets, named with their band: `X13 HF/V/UHF` and
  `X14 HF`. Only the first word counts when setting one, so `X13`, `X14` and
  `AUTO` work as well.
  - `X13` (HF/V/UHF) and `X14` (HF only, listed when the HF option is installed)
    select the socket for the HF tuner (`ROUT:HF`) and switch automatic antenna
    control off.
  - The V/UHF tuner always uses X13, so X14 only matters below the HF tuner limit
    (`FREQ:RANG:HF`, 30 MHz by default).
  - `AUTO` (`ROUT:AUTO ON`) lets the receiver choose from its antenna setup table.
- **Sample rate and bandwidth:** the EB500 ties the I/Q rate to the demodulation
  bandwidth. `setSampleRate` picks the smallest available rate at or above the
  request and the widest bandwidth with that rate. `setBandwidth` never changes the
  sample rate: it picks the next bandwidth at or above the request among those with
  the current rate (or the widest of them), and `listBandwidths` lists only those.
- **Latency at low rates:** the receiver sends 4096 samples per packet, so data
  arrives in steps of 4096 / rate: 2 s at 2 kS/s, 128 ms at 32 kS/s, 13 ms at
  320 kS/s. For gqrx and similar apps use 320 kS/s or more.

  | Sample rate | Bandwidths |
  |---|---|
  | 1, 2, 4, 8, 16 kS/s | 0.1 – 6 kHz |
  | 32 kS/s | 8.333, 9, 12, 15 kHz |
  | 64 / 128 kS/s | 25, 30 / 50, 75 kHz |
  | 320 kS/s | 120, 150, 250 kHz |
  | 640 kS/s | 300, 500 kHz |
  | 1.28 MS/s | 800 kHz, 1 MHz |
  | 3.2 MS/s | 1.25, 1.5, 2 MHz (16-bit only) |
  | 6.4 MS/s | 5 MHz (16-bit only) |
  | 12.8 MS/s | 8, 10 MHz (16-bit only, needs jumbo frames, see below) |

- **Gain:** two elements, higher = more gain in both.
  - `RF` 0–40 dB = 40 − RF attenuation (`INP:ATT`). Setting it switches automatic
    attenuation off.
  - `IF` 0–160 dB = MGC maximum − MGC value (`GCON`). Only has an effect with AGC off.
  - Gain mode (AGC) switches `GCON:MODE AUTO/FIX`.
- **Stream formats:** `CF32`, `CS32` (native, full scale 2³¹) and `CS16`. 16-bit
  samples from the receiver are shifted up to 32 bits, so the scale is the same in
  both modes.
- **Timestamps:** every `readStream` result has `SOAPY_SDR_HAS_TIME`, in ns since
  1970 on the **receiver's** clock: frame start time + sample count / rate.
- **Overflow:** `SOAPY_SDR_OVERFLOW` is returned once if the host queue was full
  (frames dropped) or the receiver's sample count jumped.
- **Settings:** `demod`, `if_mode`, `att_mode` (`NORM`/`LOWD`), `att_auto`, `agc_time`.
- **Sensors (channel 0):** `level` (dBµV), `rx_gain`, `rx_attenuation`,
  `signal_valid` (from the stream header), `stream_stats`.

### Receiver state

On open the driver sets demodulation to `IQ` (unless `demod=keep`). While streaming
it registers a private TCP data path (`"PRIV"` flag), which the receiver deletes by
itself if the driver's control connection drops. On close it deletes the path and
puts the IF output mode back to what it was. Frequency, bandwidth and gain stay as
the application left them.

## Network notes

- TCP is used instead of UDP so that the receiver never has to open a connection
  to the host: the macOS firewall blocks incoming UDP, and TCP also does not lose
  packets.
- Measured on a direct 1 Gbit link: 32 kS/s – 6.4 MS/s with no gaps or drops.
- **12.8 MS/s (8 and 10 MHz) needs MTU 9000** on the receiver
  (`SYST:COMM:LAN:ACT:MTU 9000`), the host and every switch in between. With the
  default MTU 1500 the receiver sends no data at all, so the driver reads the
  receiver's MTU on open and only offers 12.8 MS/s at MTU 9000 or more.

## gqrx

gqrx (through gr-osmosdr) needs the module built against the same SoapySDR as
gqrx itself (0.8 in a conda-forge/pixi gqrx). `pixi run install-gqrx` builds the
module and copies it into the pixi environment of a gqrx checkout next to this one
(`../gqrx`; the path is `GQRX_ENV` in `pixi.toml`). Restart gqrx afterwards. In gqrx's I/O configuration use device string
`driver=eb200,addr=<ip>`, an input rate of 320 kS/s or more, and bandwidth 0.

## Tools

- `tools/eb500_sim.py`: EB500 simulator (SCPI + TCP I/Q, test tone at +rate/16).
  `pixi run sim` starts it on port 15555; use `addr=127.0.0.1,port=15555`.
- `tools/eb500_capture.py <ip> [frames] [SHORT|LONG]`: captures IF frames over TCP
  and prints the raw header fields, without the driver.
- `tests/test_device.py --addr <ip>`: end-to-end test on a real receiver. It
  changes frequency, bandwidth and gain while it runs and restores them at the end;
  it leaves demodulation at `IQ`.

## Not supported

Scans (FScan/MScan/PScan), IF panorama, audio, direction finding, DDC channels,
selecting named antennas, receive path, polarization, preamplifier, UDP transport, AMMOS and VITA 49 formats, transmit.
