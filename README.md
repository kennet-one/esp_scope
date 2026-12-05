# esp_scope — Hantek 6022BE oscilloscope mesh node

An ESP32-S3 USB-host node that drives a **Hantek 6022BE** oscilloscope over
USB-OTG, so the scope becomes a networked instrument you can trigger and read
from anywhere (laptop console today; keemash mesh + remote tooling next).

```
Hantek 6022BE (Cypress FX2LP) --USB--> ESP32-S3 (USB host, full-speed)
                                        |
                                        +--> USB-serial console (stage 1)
                                        +--> keemash mesh node   (stage 2)
```

## How it works

- On attach the node uploads the FX2LP RAM firmware (from
  [OpenHantek/OpenHantek6022](https://github.com/OpenHantek/OpenHantek6022),
  GPL-2.0-or-later) via the standard 0xA0 vendor request; the scope
  re-enumerates from `04b4:6022` to `04b5:6022`.
- Configuration uses the OpenHantek control commands: gain per channel
  (0xE0/0xE1), samplerate table index (0xE2), start/stop (0xE3), channel count
  (0xE4). The firmware does internal oversampling, so effective rates from
  100 S/s to 48 MS/s are selectable while the USB bulk stream stays modest.
- Samples stream on the bulk IN endpoint into a 512 KB PSRAM capture buffer;
  captures report min/max/mean/Vpp/zero-crossing frequency.

## Console (stage 1, 115200 8N1 over the on-board USB-UART)

```
help               list commands
scan               state, samplerate, last capture size
cfg <s> <g> <ch>   samplerate table index 0..19, V/div index 0..7, channels 1|2
cap <ms>           capture and print stats
dump <n>           print n raw samples from the last capture
mon <ms>           repeated captures
```

Samplerate table (index → rate): 0:100, 1:200, 2:500, 3:1k, 4:2k, 5:5k,
6:10k, 7:20k, 8:50k, 9:100k, 10:200k, 11:500k, 12:1M, 13:2M, 14:5M, 15:10M,
16:12M, 17:15M, 18:24M, 19:48M (S/s).

V/div index → range: 0:20m, 1:50m, 2:100m, 3:200m, 4:500m, 5:1V, 6:2V, 7:5V.

## Hardware notes

- ESP32-S3 devkit with a USB-UART (CH343) for the console and the native
  USB-OTG pins for the scope. The scope is bus-powered: feed 5V into the
  OTG adapter VBUS.
- The ESP32-S3 host runs full-speed USB; the FX2LP falls back from high-speed
  to full-speed and the on-chip oversampling keeps the bulk stream well under
  the full-speed budget for rates up to ~500 kS/s dual-channel.

## Build

```
python tools/fetch_fw.py     # generate main/fx2_fw.h from the OpenHantek hex
idf.py set-target esp32s3
idf.py menuconfig            # esp_scope Configuration: set mesh credentials
idf.py build
idf.py -p COMxx flash
```

## Mesh node (stage 2)

The node joins an ESP-MESH network (keemash mesh core, `kennet-one/keemash_core`)
as a child, so the console cable is optional:

- Boot log, telemetry and one-line command replies flow over the mesh
  (V2 reliable control + log stream) — no USB cable needed after flashing.
- OTA rollback protection: the running image is confirmed ~45 s after boot
  (`OTA: self-confirm running image err=0` in the boot log).
- Mesh credentials live in the gitignored project `sdkconfig`
  (`idf.py menuconfig → "esp_scope Configuration"`), never in this repo.
- Commands (V2 text, one line each; replies are a single line):
  `scope.status`, `scope.scan`, `scope.cfg <sIdx> <gIdx> <ch>`,
  `scope.cap <ms>` (1..10000).

## License

MIT for this project's code. The FX2LP firmware is generated at build time
from OpenHantek6022 and remains GPL-2.0-or-later; it is NOT stored in this
repository.
