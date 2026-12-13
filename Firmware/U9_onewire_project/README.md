# Coil Array 1-Wire Thermal Monitor (U9 firmware)

ESP-IDF firmware for the second ESP32 (U9) on Coil_Control_uC, reading 38x
DS18B20 temperature sensors split across two buffered 1-Wire branches, with
a command console over the RXP/TXP UART link to the main board.

---

## 1. Setting up ESP-IDF in VS Code (first time only)

You only do this section once per computer.

1. **Install VS Code** if you don't have it: https://code.visualstudio.com

2. **Install the "ESP-IDF" extension.**
   - Open VS Code → Extensions icon (left sidebar, or `Ctrl+Shift+X`) → search
     `ESP-IDF` → install the one published by **Espressif Systems**.

3. **Run the extension's setup wizard.**
   - Press `Ctrl+Shift+P` (Command Palette) → type `ESP-IDF: Configure ESP-IDF
     Extension` → Enter.
   - Choose **"Express"** install mode unless you already have ESP-IDF
     installed elsewhere.
   - Pick an ESP-IDF version — **5.1 or newer** (this project targets v5.1+).
   - Let it download the toolchain (~1-2 GB, first time only — this needs a
     working internet connection and can take 10-20 minutes).
   - When it finishes, VS Code shows a status bar at the bottom with ESP-IDF
     controls (target chip, COM port, build/flash/monitor icons). If you see
     that status bar, setup worked.

4. **Open this project folder.**
   - `File → Open Folder...` → select this `onewire_project` folder (the one
     containing `CMakeLists.txt` at the top level).

---

## 2. Building and flashing this project

All of these are buttons in the **blue status bar at the bottom of VS Code**,
or available via `Ctrl+Shift+P → ESP-IDF: ...`.

| Step | Status bar icon | What it does |
|---|---|---|
| 1. Set target | gear icon / "ESP-IDF: Set Espressif Target" | Choose `esp32` (this board uses classic ESP32-WROOM-32, not S2/S3/C3) |
| 2. Select port | plug icon | Pick the COM port / `/dev/ttyUSB*` your board enumerates as when plugged in via USB |
| 3. Build | flame/gear icon ("Build") | Compiles the project. **First build will also auto-download the `espressif/onewire_bus` managed component** — needs internet the first time only |
| 4. Flash | lightning bolt ("Flash") | Uploads the compiled firmware to the board |
| 5. Monitor | monitor icon | Opens a serial terminal showing the board's debug log output (this is UART0, the USB port) |

You can also just run **"Build, Flash and Monitor"** (one combined button) to
do all three at once — this is the normal day-to-day workflow.

If a build step ever fails with a component-download error, check your
network connection and re-run the build — the component manager caches
what it already downloaded, so retries are fast.

---

## 3. What each pin needs to be wired to

Confirm these against your actual schematic before flashing — two of the
three 1-Wire pins were not fully confirmed during PCB review (see
`main/onewire_ds18b20.h`, top of file):

| Signal | GPIO | Confirmed? |
|---|---|---|
| RXP (UART2 RX, data link to host) | GPIO16 | Yes — fixed ESP32 hardware UART2 pin |
| TXP (UART2 TX, data link to host) | GPIO17 | Yes — fixed ESP32 hardware UART2 pin |
| 1_WIRE (master data line) | GPIO4 (placeholder) | **No — confirm against schematic** |
| 1Wire_BUFF_EN0 | GPIO32 (placeholder) | **No — confirm against schematic** |
| 1Wire_BUFF_EN1 | GPIO33 (placeholder) | **No — confirm against schematic** |

Edit the three `#define`s at the top of `main/onewire_ds18b20.h` once you've
confirmed the real pin numbers.

---

## 4. How the firmware behaves

- **On boot:** scans both 1-Wire branches (only one branch enabled/driven at
  a time, to keep each segment's bus capacitance low with ~19 sensors per
  branch), sets every found sensor to the configured accuracy, computes the
  minimum possible telemetry interval for that sensor count + accuracy, and
  starts the telemetry loop.
- **Every telemetry cycle:** broadcasts one "start conversion" command per
  branch (not per sensor — this is what keeps 38 sensors fast: without this,
  reading 38 sensors one-at-a-time at 12-bit resolution would take
  38 x 750 ms = 28+ seconds per cycle), waits the correct conversion time,
  then reads each sensor's scratchpad individually with a CRC8 check.
- **Debug output (USB):** always available via `idf.py monitor` / the VS Code
  monitor button. Telemetry is also mirrored there automatically whenever
  the firmware has recently seen you type something on that port (see the
  caveat in `main/uart_console.h` about why this is activity-based rather
  than true USB-plugged-in detection on this hardware).
- **Data link (RXP/TXP):** always receives full telemetry + accepts commands,
  independent of whether anyone is watching the USB port.

### Telemetry line format (sent on every cycle)

```
T,<timestamp_ms>,<rom_code_hex16>,<label_or_dash>,<temperature_c>,<fault_flag>,<fault_name>,<bus_segment>
...one line per sensor...
C,<timestamp_ms>,<sensor_count>,<fault_count>,<synced|unsynced>
```

`bus_segment` is `0` or `1` (see `ONEWIRE_NUM_SEGMENTS` in `onewire_ds18b20.h`) —
which physical 1-Wire branch that sensor was found on.

Example:
```
T,1735268401123,28FF641E0417036A,COIL_00_CENTER,42.3125,0,OK,0
T,1735268401123,28FF9A2C0417032B,-,127.9375,1,CRC_ERROR,1
C,1735268401123,38,1,synced
```

### Status line format

```
STATUS,chip_id=<12-hex-digit MAC>,sensors=<n>,accuracy_bits=<9|10|11|12>,interval_ms=<n>,min_interval_ms=<n>,time_synced=<0|1>,labels=<n>,groups=<n>
```

`groups` is the number of ROM codes currently assigned to a user-defined
group via `SET_GROUP` (see section 5) -- independent of `labels`, a sensor
can have a label, a group, both, or neither.

`chip_id` is the board's base MAC address (from `esp_efuse_mac_get_default`),
used as a stable identifier for whichever ESP32 a host is currently talking
to. It's also included in the boot line: `EVT,BOOT_COMPLETE,chip_id=<...>`.

### Fault codes

| Code | Meaning |
|---|---|
| `OK` | Reading valid |
| `CRC_ERROR` | Scratchpad checksum mismatch — noisy line, bad connection, or collision |
| `BUS_ERROR` | No presence pulse on that sensor's branch — branch wiring likely broken |
| `READ_TIMEOUT` | Match-ROM or scratchpad read did not complete |
| `POWER_ON_DEFAULT_85C` | Sensor returned its 85.0000 C power-on-reset value — conversion likely didn't actually run for this device |
| `OUT_OF_RANGE` | Reading outside the DS18B20's physical -55..+125 C range — treat as garbage |

All faults are also logged as `ESP_LOGE`/`ESP_LOGW` lines on the debug port,
and counted per-sensor (visible via `GET_STATUS`/internal `fault_count`).

---

## 5. Command reference (send over either UART, newline-terminated)

| Command | Example | Effect |
|---|---|---|
| `SET_RES <9\|10\|11\|12>` | `SET_RES 12` | Sets DS18B20 accuracy (bits). 12-bit = ±0.0625°C / 750ms conversion; 9-bit = ±0.5°C / 94ms conversion. Recomputes the minimum interval automatically. |
| `SET_INTERVAL <ms>` | `SET_INTERVAL 3000` | Requests a telemetry period. If below the hardware floor for your current sensor count + accuracy, it is automatically clamped up and a warning is logged — you'll never get an interval the hardware genuinely can't sustain. |
| `GET_MININT` | `GET_MININT` | Reports the currently-computed minimum interval, so you can see the floor before choosing `SET_INTERVAL`. |
| `SET_ID <rom_hex16> <label>` | `SET_ID 28FF641E0417036A COIL_00_CENTER` | Assigns a friendly name (up to 15 chars) to a sensor's ROM code. This is your ID matrix. |
| `LIST_ID` | `LIST_ID` | Dumps every assigned ROM-code -> label pair, one `IDMAP,<rom_hex16>,<label>` line each. |
| `SET_GROUP <rom_hex16> <group>` | `SET_GROUP 28FF641E0417036A RING1` | Assigns a sensor's ROM code to a user-defined group (up to 15 chars) -- e.g. for grouping sensors by coil/ring for Min/Max analysis on the host side. Independent of, and does not replace, the ID label. |
| `LIST_GROUP` | `LIST_GROUP` | Dumps every assigned ROM-code -> group pair, one `GROUPMAP,<rom_hex16>,<group>` line each. |
| `SYNC <epoch_ms>` | `SYNC 1735268400000` | Synchronizes the board's wall-clock time from the host. Every telemetry timestamp afterward is real epoch time; before the first `SYNC`, timestamps are milliseconds-since-boot and the `C` line reports `unsynced`. |
| `GET_STATUS` | `GET_STATUS` | Reports sensor count, accuracy, interval, sync state, number of labeled sensors, number of grouped sensors. |
| `SCAN` | `SCAN` | Re-runs 1-Wire discovery on both branches (e.g. after physically adding/removing a sensor). |
| `SAVE` | `SAVE` | Persists accuracy, interval, ID map, and group map to flash (NVS) so they survive a reboot. Commands are NOT auto-saved — call this explicitly once you're happy with a configuration. |
| `HELP` | `HELP` | Prints this command list. |

**Typical first-time setup sequence**, once flashed and all 38 sensors are
wired in:

```
GET_STATUS
SCAN
SET_RES 12
GET_MININT
SET_INTERVAL 2000
SET_ID 28FF641E0417036A COIL_00_CENTER
SET_ID 28FF9A2C0417032B COIL_01
... (repeat for all 38) ...
SET_GROUP 28FF641E0417036A RING1
SET_GROUP 28FF9A2C0417032B RING1
... (repeat as needed -- grouping is optional) ...
SYNC 1735268400000
SAVE
```

After `SAVE`, accuracy/interval/ID map/group map survive power cycles; you
only need to re-issue `SYNC` after each reboot since there's no
battery-backed RTC on this board.

---

## 6. Project layout

```
onewire_project/
├── CMakeLists.txt              top-level project file
├── sdkconfig.defaults          seed configuration (edit via idf.py menuconfig)
├── main/
│   ├── CMakeLists.txt
│   ├── idf_component.yml       pulls in espressif/onewire_bus automatically
│   ├── main.c                  app_main, command handling, telemetry loop
│   ├── onewire_ds18b20.{c,h}   bus segment select, broadcast convert, CRC-checked read
│   ├── config_store.{c,h}      NVS-backed accuracy/interval/ID-map storage
│   ├── uart_console.{c,h}      dual-UART line I/O + USB-activity detection
│   └── time_sync.{c,h}         host-synced wall-clock time
└── README.md                   this file
```

---

## 7. Known limitations / things to verify on real hardware

- **Fixed 2026-12-13 -- SCAN collided with the telemetry task.** `SCAN` and
  `SET_RES` run in the UART command task while `telemetry_task` was reading
  the same 1-Wire bus, so a SCAN during a read cycle corrupted the ROM search
  and returned a random, too-small count (seen: 2, 8, 19 out of 19). All bus
  access and `s_sensors` updates now go through one mutex (`s_bus_lock` in
  `main.c`). Verified: 5 consecutive SCANs during live telemetry all
  returned 19, no faulted readings.

- The three 1-Wire GPIO numbers in `onewire_ds18b20.h` are placeholders —
  confirm against your schematic before flashing (Section 3 above).
- USB-connected detection is activity-based, not a true VBUS hardware sense
  (Section "What each pin needs" and comments in `uart_console.h` explain
  why, and how to upgrade it if you add a sense pin later).
- The per-sensor read-time budget used in the minimum-interval calculation
  (12 ms/sensor) is a conservative estimate based on standard 1-Wire timing.
  Once you have real hardware, you can measure the actual Phase-2 loop
  duration (wrap it in `esp_timer_get_time()` calls in `onewire_ds18b20.c`)
  and tighten that constant if you want a faster achievable minimum interval.
- This has not been build-tested against a real ESP-IDF toolchain in the
  environment this was written in (no toolchain/network access to the
  component registry from here) — please run a full `idf.py build` as your
  first step and treat any compiler errors as normal first-pass fixes rather
  than a sign the overall structure is wrong.
