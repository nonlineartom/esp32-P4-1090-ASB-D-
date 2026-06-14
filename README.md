# ESP32-P4 1090 MHz ADS-B Receiver

A standalone ESP-IDF receiver that connects an RTL-SDR dongle directly to the
ESP32-P4 high-speed USB host, demodulates Mode S at 2 MS/s, tracks aircraft,
and serves dump1090-compatible JSON over Wi-Fi.

This repository contains only the reusable ESP32-P4 SDR and ADS-B work. It
does not require a Raspberry Pi, Linux, dump1090, or a display.

## Current Status

The complete radio-to-network path is running on a Guition
`JC-ESP32P4-M3-DEV`:

- ESP32-P4 revision 1.3 at 360 MHz
- 16 MiB flash and 32 MiB PSRAM
- generic RTL2832U dongle with Fitipower FC0013 tuner
- 1090 MHz reception at 2,000,000 complex samples per second
- sustained 3.813-3.817 MiB/s USB payload
- live aircraft identification, altitude, position and velocity
- station Wi-Fi with automatic SoftAP fallback
- runtime SDR disconnect/reconnect without rebooting
- zero short USB transfers, IQ queue drops or frame queue drops in the
  published validation runs

The implementation is useful as a headless receiver today and as a base for
ESP32-P4 display projects.

## Features

### USB and RTL-SDR

- ESP32-P4 high-speed USB host
- external USB hub support
- RTL2832U discovery and tuner probing
- E4000, FC0012, FC0013, FC2580, R820T and R828D tuner code
- 1090 MHz tuning and configurable tuner gain
- four 16 KiB asynchronous USB transfers
- optional RTL2832U counter-stream integrity test
- automatic discovery when booted without a dongle
- automatic recovery after dongle removal and reinsertion

### Mode S and ADS-B

- streaming 2 MS/s magnitude conversion
- Mode S preamble detection and 56/112-bit slicing
- CRC validation
- one-bit error repair
- phase-correction retry
- DF11, DF17 and DF18 direct-address reception
- trusted ICAO cache for DF4, DF5, DF20 and DF21 address-parity replies
- callsign and emitter category
- barometric and geometric altitude
- squawk
- ground speed, track and vertical rate
- airborne global and receiver-relative CPR
- surface global and receiver-relative CPR
- aircraft-relative CPR updates
- plausibility and receiver-range checks
- per-field expiry and fixed-capacity aircraft tracking

### Networking and diagnostics

- ESP-Hosted Wi-Fi through the Guition board's onboard ESP32-C6
- station, SoftAP or station-with-SoftAP-fallback modes
- HTTP server on port `8080`
- dump1090-compatible aircraft and receiver JSON
- transport and demodulator statistics
- networking remains available while the SDR is absent

## HTTP Endpoints

| Endpoint | Purpose |
|---|---|
| `/data/aircraft.json` | Current aircraft in dump1090-compatible form |
| `/data/receiver.json` | Receiver position and version |
| `/data/stats.json` | Message, USB, queue and correction statistics |

Example:

```bash
curl http://192.168.4.1:8080/data/aircraft.json
curl http://192.168.4.1:8080/data/receiver.json
curl http://192.168.4.1:8080/data/stats.json
```

Receiver-specific transport counters are under the `receiver` object in
`stats.json`.

## Hardware

### Proven board

The current defaults target the Guition `JC-ESP32P4-M3-DEV`:

- P4 high-speed USB-C port for the RTL-SDR
- native USB-JTAG/serial port for power, flashing and logs
- onboard ESP32-C6 connected over four-bit SDIO
- C6 reset on GPIO54

The tested USB-C adapter enumerates as an external high-speed hub. Hub support
is enabled in `sdkconfig.defaults`.

The high-speed USB-C connector does not provide the same host-power guarantees
as a normal USB-A host socket. A powered USB 2.0 high-speed hub is recommended
for long-running or high-current dongles. Avoid arrangements that back-feed
competing 5 V supplies.

### Other ESP32-P4 boards

The demodulator, decoder, CPR, aircraft table, JSON and RTL-SDR components are
portable. Other boards will need their own:

- USB host controller and VBUS setup
- flash/PSRAM settings
- Wi-Fi transport or Ethernet initialisation
- ESP32-C6 SDIO pins, if ESP-Hosted is used

The current application installs USB controller `BIT0`, which is the
high-speed controller used on the proven Guition setup.

## Requirements

- ESP-IDF 5.5.x; tested with 5.5.2
- an ESP32-P4 board with PSRAM
- RTL2832U-based SDR dongle
- 1090 MHz antenna
- a C compiler for the optional host tests

Clone recursively is not required. ESP-IDF Component Manager downloads the
pinned ESP-Hosted dependencies from `main/idf_component.yml`.

## Build and Flash

```bash
git clone https://github.com/nonlineartom/esp32-P4-1090-ASB-D-.git
cd esp32-P4-1090-ASB-D-

source "$HOME/esp/esp-idf/export.sh"
idf.py set-target esp32p4
idf.py menuconfig
idf.py build
idf.py -p /dev/cu.usbmodemXXXX flash monitor
```

On Linux the serial device will normally resemble `/dev/ttyACM0`. Exit the
ESP-IDF monitor with `Ctrl+]`.

Build output and the local `sdkconfig` are ignored so Wi-Fi credentials cannot
be committed accidentally.

## Configuration

Open `ESP32-P4 ADS-B Receiver` in `idf.py menuconfig`.

Important settings:

- **RTL-SDR test mode**: live ADS-B or counter-stream validation
- **Receiver latitude/longitude**: set these to the antenna position
- **Maximum receiver-relative CPR range**
- **Maximum plausible aircraft speed**
- **RTL-SDR reconnect delay**
- **Connect through the onboard ESP32-C6**
- **Wi-Fi operating mode and credentials**

The committed receiver coordinates are `0.0, 0.0` deliberately. Configure the
real antenna position before relying on single-frame receiver-relative CPR.
Global odd/even CPR decoding does not depend on this reference.

Wi-Fi is disabled by default. When enabled, automatic mode first attempts the
configured station network and falls back to:

```text
SSID: ESP32P4-ADSB
Password: adsb1090
Address: 192.168.4.1
```

Change the default AP password before deploying the receiver publicly.

## Expected Serial Output

Startup should include:

```text
ESP32-P4 ADS-B Receiver live 1090 MHz ADS-B test
opened device 0 with ... tuner
RF configured: 1090.000 MHz, ... gain, 2000000 samples/s
starting live IQ stream and Mode S demodulator
```

The five-second report should remain near `3.815 MiB/s`. On the tested board,
the IQ queue normally remains at depth one and all drop counters remain zero.

Valid frames are logged in Beast-style text form:

```text
*8d...; DF=17 ICAO=xxxxxx TC=n signal=n
```

## SDR Hotplug

The network and HTTP server start before SDR discovery. If no compatible
dongle is present, the firmware continues serving diagnostics and polls for a
device at the configured interval.

When a streaming dongle is removed:

1. The USB host callback records device loss.
2. The asynchronous RTL-SDR reader returns `LIBUSB_ERROR_NO_DEVICE`.
3. The vanished device is closed without endpoint I/O.
4. DMA buffers are released.
5. Discovery resumes.
6. A reinserted dongle is opened, configured and streamed automatically.

The `reconnects` counter in `/data/stats.json` increments after a successful
restart. Live validation resumed at 3.816 MiB/s with aircraft data immediately
flowing again.

## Architecture

```text
RTL2832U USB bulk transfers
          |
          v
  fixed PSRAM IQ queue
          |
          v
 core-1 Mode S demodulator
          |
          v
 bounded decoded-frame queue
          |
          v
 decoder + CPR + aircraft table
          |
          v
 dump1090-compatible JSON snapshots
          |
          v
       HTTP :8080
```

USB callbacks only copy into preallocated buffers and enqueue work. RF
demodulation runs on core 1. JSON is generated from a snapshot outside the
aircraft-table critical section, and socket I/O never holds that lock.

## Host Tests

The native tests do not require ESP-IDF:

```bash
sh host_tests/run.sh
```

They cover:

- captured identification, altitude, velocity and squawk frames
- global, local, airborne and surface CPR
- position plausibility and expiry
- aircraft-table merging
- dump1090-compatible JSON
- trusted address-parity recovery
- synthetic 2 MS/s I/Q demodulation
- exact one-bit repair

## Measured Performance

On the Guition board with an FC0013 dongle:

- sample rate: approximately 2,000,000.053 samples/s
- payload: 3.813-3.817 MiB/s
- USB buffers: four by 16 KiB
- IQ worker buffers: six by 16 KiB
- typical IQ queue depth: one
- measured demodulator peaks: approximately 1.1-1.7 ms per 16 KiB buffer
- time represented by one buffer: 4.096 ms
- observed short transfers and queue drops: zero

One validation run processed more than 1.2 GiB of live I/Q while reception
correction was enabled.

## Known Limitations

- This is an active receiver project, not a certified aviation product.
- Signal dBFS is not calibrated and is omitted from compatibility JSON.
- Per-frame serial logging may become expensive in extremely busy RF areas.
- The FC0013 works at 1090 MHz but is near the upper end of its range; an
  R820T/R820T2/R828D dongle is preferable for a final installation.
- The one-hour and 24-hour soak gates remain to be completed.
- Reception parity should be compared against dump1090-fa using the same
  antenna, dongle and recorded I/Q before treating this as a drop-in
  replacement.
- The Guition factory ESP32-C6 reports ESP-Hosted 2.3.0 while the P4 host uses
  2.12.x. The warning has not caused an observed transport failure.

## Repository Layout

```text
components/
  aircraft_table/      Fixed-capacity tracking and field expiry
  compat_json/         dump1090-compatible JSON
  modes_cpr/           Airborne and surface CPR
  modes_decode/        Mode S and ADS-B field decoding
  modes_demod/         Streaming 2 MS/s demodulator
  xtrsdr_librtlsdr/    ESP32 USB-host RTL-SDR port
host_tests/            Native decoder and synthetic-I/Q tests
main/
  main.c               Receiver orchestration and HTTP server
  receiver_wifi.c      ESP-Hosted station/SoftAP networking
```

## Licence and Upstream Work

The combined firmware is distributed under GPL-2.0-or-later because it links
the ESP32 `librtlsdr` port from
[xtr1984/xtrsdr](https://github.com/xtr1984/xtrsdr), based on commit
`8021113372df1be3d581a26bd53413b216342366`. The full GPL text is in
[`COPYING`](COPYING), and upstream notices remain in the source.

`components/modes_demod` is adapted from the BSD-3-Clause
[antirez/dump1090](https://github.com/antirez/dump1090) demodulator, based on
commit `efe64db3c6ba1520291331628a33c1e208e851a6`. Its licence is retained in
[`components/modes_demod/LICENSE`](components/modes_demod/LICENSE).

Contributions, hardware reports and portability patches are welcome.
