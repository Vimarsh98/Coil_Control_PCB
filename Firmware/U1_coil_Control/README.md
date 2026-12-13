# Coil Control (U1 firmware + GUI)

Kessler Dynamics -- Coil_Control_uC / Coil_Control board set. This folder is
U1's counterpart to `../onewire_project` (U9): U1 drives the 21 coils' BTS7960
H-bridges through 3x PCA9685 PWM ICs and reads two independent current
sources per coil (R-shunt via INA228, and the BTS7960's own IS pin via
ADS7828). The GUI in `gui/` is a single desktop app for both U1 and U9.

**U1 and U9 are already wired together on the PCB via UART2 (RXP/TXP)** --
U1's firmware transparently relays commands to U9 and U9's replies back (see
section 5), so by default the GUI only needs **one** USB connection (to U1)
to get both coil control and U9's temperature telemetry. U9's own USB port
is only needed if you explicitly want to bypass U1 (the U9 tab's "Direct COM
port" mode) -- e.g. bench-testing U9 on its own, off the assembled board.

```
coil_Control/
├── firmware/     ESP-IDF project for U1 (builds clean against IDF v6.1-beta1, see below)
└── gui/          Tkinter desktop app (U1 + U9 tabs)
```

---

## 1. Why this exists / what changed from the reference sketch

You provided a single-coil BTS7960 Arduino sketch (direct ESP32 GPIO PWM +
native ADC) as a starting point. U1's real job is 21 coils fanned out over
I2C (3x PCA9685 for PWM, 21x INA228 + 3x ADS7828 for current), so this
firmware ports the sketch's *concepts* -- dead-time-safe direction
switching, PI current control, sine/triangle waveform generation, fault
handling -- onto that I2C multi-coil architecture rather than reusing the
GPIO calls directly. See `firmware/main/coil.c`.

---

## 2. I2C address map -- frozen where possible

Every one of the 21 `Coil_interface` sheets in `Coil_Control.kicad_sch`
wires its INA228's SDA/SCL to the **same shared, unbuffered bus**. INA228's
A1/A0 pins only support 4 states each (GND/V+/SDA/SCL) = **16 unique
addresses max**, but there are **21 coils**. That's a hard collision --
21 > 16 -- independent of how the jumpers are strapped.

**Assumed fix this firmware is built against:** split that bus into 3
buffered segments aligned with the existing PCA9685 grouping (8/8/5 coils),
so addresses only need to be unique *within* a group (max 8, well under 16)
and are safely reused across groups since only one segment is ever
electrically live at a time -- exactly like `I2C_BUFF_EN0..3` already do for
the other four bus segments.

**PCB action item:** Group A's segment enable reuses the existing
`I2C_BUFF_EN0` line. **Groups B and C each need one new NTS0102 buffer stage
+ one new GPIO enable line from U1** (see the GPIO table below, marked NEW).
Until that exists, only Group A (coils 1-8) can be live on the bus at once.

| Device | Qty | Bus segment | Address(es) |
|---|---|---|---|
| PCA9685 (PWM driver) | 3 | `SCL3/SDA3` | Group A (U2, coils 1-8) = `0x40`; Group B (U7, coils 9-16) = `0x41`; Group C (U8, coils 17-21) = `0x42` |
| ADS7828 (BTS-native current ADC) | 3 | `SCL2/SDA2` | Group A (U3) = `0x48`; Group B (U4) = `0x49`; Group C (U5) = `0x4A` |
| INA228 (rail sense) | 2 | `SCL1/SDA1` | 3.3V rail (U2 in LDO_3.3V) = `0x40`; 5V rail (U44 in DCDC_+5V) = `0x44` |
| INA228 (per-coil shunt) | 21 | `SCL/SDA`, split into 3 time-multiplexed segments (see above) | **Reused per segment**: `0x40..0x47` within Group A's segment, `0x40..0x47` again within Group B's segment, `0x40..0x44` within Group C's segment (coil `local_index` = 0..7/0..7/0..4 -> `0x40 + local_index`) |

Full derivation (which coil -> which channel/address) is in
`firmware/main/hw_config.c` -- it's generated directly from the schematic's
coil numbering, one line per coil, so it's easy to cross-check against the
silkscreen.

---

## 3. GPIO pin map -- PLACEHOLDERS, confirm before flashing

Same convention as `onewire_project/main/onewire_ds18b20.h`: every pin
number in `firmware/main/hw_config.h` is a placeholder that must be checked
against the real Coil_Control_uC schematic/board before trusting it. Two are
marked **NEW** because they don't exist on the current PCB rev at all (see
the address-map section above).

| Define | Assumed GPIO | Net | Status |
|---|---|---|---|
| `PIN_I2C_SCL_MASTER` / `PIN_I2C_SDA_MASTER` | 26 / 22 | I2C_SCL / I2C_SDA | confirm |
| `PIN_GROUP_A/B/C_OE` | 18 / 19 / 21 | PWM_EN1/2/3 | confirm |
| `PIN_RAIL_BUS_EN` | 27 | I2C_BUFF_EN1 | confirm |
| `PIN_ADC_BUS_EN` | 23 | I2C_BUFF_EN2 | confirm |
| `PIN_PWM_BUS_EN` | 25 | I2C_BUFF_EN3 | confirm |
| `PIN_GROUP_A_I2C_SEG_EN` | 32 | -- | **NEW, not on current PCB** |
| `PIN_GROUP_B_I2C_SEG_EN` | 4 | -- | **NEW, not on current PCB** |
| `PIN_GROUP_C_I2C_SEG_EN` | 5 | -- | **NEW, not on current PCB** |
| `PIN_EXT_CLK_A/B/C` | 13 / 14 / 15 | EXT_CLK_PWM1/2/3 | confirm, optional |
| `STATUS_LED_GPIO` | 2 | onboard LED (fixed, ESP32-DEVKIT-V1) | confirm |

**Fixed 2026-09-22**: `PIN_GROUP_A_I2C_SEG_EN` was originally also GPIO2, colliding
with `STATUS_LED_GPIO`. The I2C segment-select logic runs every control-loop
tick and kept forcing GPIO2 high whenever Group A's coil-current bus was
selected, fighting the LED task -- symptom was "LED_EN,0 doesn't actually turn
the LED off." Moved to GPIO32 (a genuinely free pin). **Re-flash U1 for this
fix to take effect** -- it's a firmware change, not just the GUI. One
consequence: Group A's segment enable is no longer a reused existing net, so
all three groups now need the same PCB change (new buffer stage + enable
line), not just B and C.

---

## 4. Known limitations / design decisions (please read before wiring the GUI's promises into a spec)

**Per-coil EN is software-only.** The schematic has no per-coil hardware
disable -- only 3 group-level PCA9685 `OE` lines (covering ~7-8 coils each).
The GUI's per-coil ON/OFF toggle and "refuse commands + show EN error when
OFF" behavior (`coil.c: coil_set_enabled` / `coil_can_drive`) is a firmware
gate: duty is forced to 0 and drive commands are rejected with
`ERR,COIL_DISABLED,<id>`, but it isn't a real per-pin hardware kill switch.
`GROUP_EN,<A|B|C>,<0|1>` is the real hardware disable, at the whole-group level.

**PWM frequency is per-chip, not per-coil, and capped well under 10 kHz.**
PCA9685's datasheet ceiling is ~1526 Hz on its internal oscillator (an
external clock on `EXT_CLK_PWMx` can raise that somewhat, but nowhere near
10 kHz with usable duty resolution), and that one frequency is shared by
every coil on the same chip. `GROUP_SET_FREQ` reflects this honestly as a
per-group control, not per-coil.

**The current *waveform* oscillation frequency (SET_WAVE) is implemented at
0.1-100 Hz**, matching your requested range for that feature specifically.
It is NOT the PWM carrier -- it's the sine/triangle current setpoint the PI
loop tracks, same idea as the reference sketch's `SET_WAVE`. Real achievable
fidelity across all 21 coils depends on the I2C-bus-bound service loop time,
reported live as `cycle_ms` in `GET_STATUS` / the `CK` telemetry line --
watch that number if you push frequency or coil count up.

**BTS7960 IS-pin current (`i_bts_a`) needs bench calibration.** The exact
sense-resistor/divider values live in the `PWM_Driver` sub-sheet that wasn't
expanded in the schematic this was written against, so the ADC-to-amps
conversion uses a placeholder full-scale (`BTS_ADC_FULLSCALE_AMPS` in
`coil.c`). This is exactly the accuracy problem you described -- use
`COIL_SET_BTS_CAL,<id>,<scale>,<offset>` (GUI: "BTS7960 IS-pin current
calibration" panel) to fit `i_bts_a` against the trusted `i_shunt_a`
(R-shunt/INA228) reading at a few known steady-state duty points per coil.

**Rail-sense (3.3V/5V) INA228s are initialized but not yet wired into
telemetry/GUI** -- low priority relative to the per-coil ask, easy to add
the same way coil current is read (`ina228_read_*` already supports it).

---

## 5. U1 UART protocol (USB-serial, 115200 baud, ASCII lines)

See `firmware/main/main.c: handle_command()` for the authoritative list;
`HELP` also prints it from the device. Summary:

**Info:** `PING`, `GET_STATUS`, `SCAN`, `GET_COIL,<id>`, `GET_GROUP,<A|B|C>`

**Per coil (`id` = 1-21):** `COIL_EN,<id>,<0|1>` ·
`COIL_MODE,<id>,<MANUAL|CLOSEDLOOP|WAVE_SINE|WAVE_TRI>` ·
`COIL_SET_DUTY,<id>,<F|R>,<0.00-100.00>` (float -- PCA9685 is 12-bit, ~0.024%/step) · `COIL_STOP,<id>` ·
`COIL_SET_SP,<id>,<amps>` · `COIL_SET_PI,<id>,<kp>,<ki>` · `COIL_GET_PI,<id>` ·
`COIL_SET_ILIMIT,<id>,<amps>` ·
`COIL_SET_WAVE,<id>,<SINE|TRI>,<amp_A>,<freq_hz 0.1-100>,<offset_A>` ·
`COIL_WAVE_START,<id>` / `COIL_WAVE_STOP,<id>` ·
`COIL_SET_BTS_CAL,<id>,<scale>,<offset>` · `COIL_CLEAR_FAULT,<id>`

**Group:** `GROUP_SET_FREQ,<A|B|C>,<hz 24-1526>` · `GROUP_EN,<A|B|C>,<0|1>`

**Persistence:** `SAVE` (NVS; every coil still boots EN=off regardless of
what was saved, by design)

**U9 relay (internal UART bridge, RXP/TXP):** `U9,<command>` forwards
`<command>` to U9 verbatim over UART2; every line U9 sends back comes back
to the GUI as `U9RX,<line>`. This is what lets the GUI's "U9 - Temperature"
tab work without its own COM port -- see `gui/app.py`'s `_send_u9` /
`_process_u9_line`. `<command>` uses U9's own space-delimited syntax (e.g.
`U9,GET_STATUS`, `U9,SET_ID 28FF641E0417036A COIL_00_CENTER`), not U1's
comma-delimited one.

**U9 temperatures via U1's local table (added 2026-12-13):** U9's periodic
`T,`/`C,` telemetry lines are **no longer relayed** as `U9RX,...`. U1's UART2
reader stores them in a RAM table (`firmware/main/temp_db.c`) and the GUI
polls it:

```
GET_TEMPS   ->  TEMP,<rom_hex16>,<temp_c>,<fault 0|1>,<fault_str>,<bus_seg>,<age_ms>   (one per sensor)
                TEMPS_END,<n>,<u9_sensor_count>,<u9_fault_count>,<synced 0|1>,<cycle_age_ms>
TEMPS_CLEAR ->  OK,TEMPS_CLEAR      (forget stored sensors, e.g. after re-wiring + U9 SCAN)
```

Why: the 21 coil `K` lines per control tick already fill UART0 at 115200
baud, so relaying U9's lines blocked U1's UART2 reader and dropped readings
(17 of 19 sensors arrived). The table is written only by the UART2 reader
and read only by the command handler. **The coil control task is
unchanged.** Replies to `U9,<cmd>` (STATUS, OK, ERR, IDMAP, EVT, ...) still
come back as `U9RX,<line>`. At boot U1 also sends one bare CRLF to U9 to
flush junk received while U1's TX2 pin glitched during reset.

**Telemetry (every ~10ms + I2C service time, see `cycle_ms`):**
```
K,<ts_ms>,<id>,<en 0|1>,<mode>,<dir F|R|->,<duty_pct>,<i_shunt_A>,<i_bts_A>,<fault 0|1>,<fault_str>
...one line per coil...
CK,<ts_ms>,<coil_count>,<fault_count>,<cycle_ms>
```

---

## 6. Building / running

**Firmware** (already build-tested against ESP-IDF v6.1-beta1 in this repo's
environment -- built clean, produced `coil_control_u1.bin`):
```
cd coil_Control/firmware
idf.py set-target esp32
idf.py build
idf.py -p COMx flash monitor
```

**GUI:**
```
cd coil_Control/gui
pip install -r requirements.txt
python app.py
```
Connect U1 on the "U1 - Coil Control" tab -- the "U9 - Temperature" tab then
shows "Linked via U1" automatically (its default "Via U1" link mode) and
needs no further action. Only switch that tab to "Direct COM port" if you
want to bypass U1 and connect U9's own USB port directly.

---

## 7. Not done yet (scope trims, flagged rather than silently skipped)

- Rail-sense (3.3V/5V) telemetry not surfaced in GUI/protocol yet.
- Automation tab is an explicit placeholder (per your request -- future dev).
- GUI temperature logging: every new U9 reading (sensor ROM address +
  temperature + status) is appended to `gui/temp_logs/temps_<date>_<time>.csv`.
  Groups are not used on the Temperature tab.
- `onewire_project/main.c` already has `config_store` support for sensor
  *groups* (`config_store_set_group` etc.) but never wires up
  `SET_GROUP`/`LIST_GROUP` commands in its UART handler -- the GUI's U9 tab
  sends `LIST_GROUP` expecting it to work. Left as-is per "nothing to change
  in the main files," but flagging it since it means the U9 tab's Group
  column will stay empty until that firmware gets that handler added.
