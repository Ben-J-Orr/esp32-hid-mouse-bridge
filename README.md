<p align="center">
  <img src="docs/hero.gif" width="100%" alt="Animation: a USB mouse feeds Board A, which sends CRC-checked frames over UART to Board B, which drives a PC at 1 kHz while a macro moves the cursor along an eased curved path and clicks">
</p>

# Two-board HID mouse bridge (ESP32-S3)

<p align="center">
  <img src="https://img.shields.io/badge/ESP32--S3-arduino--esp32_3.x-E7352C?logo=espressif&logoColor=white" alt="ESP32-S3, arduino-esp32 3.x">
  <img src="https://img.shields.io/badge/USB-TinyUSB_host_%2B_device-0A7EA4" alt="TinyUSB host and device">
  <img src="https://img.shields.io/badge/C%2B%2B-Arduino-00979D?logo=arduino&logoColor=white" alt="C++ / Arduino">
  <img src="https://img.shields.io/badge/licence-MIT-green" alt="MIT licence">
</p>

Two ESP32-S3 boards sit between a USB mouse and a PC. Board A reads the mouse as a USB host, Board B presents itself to the PC as a USB mouse, and the two talk over a CRC-checked UART link. On top of a clean 1 kHz pass-through, Board B adds:

- **A scripted macro engine** for UI testing: queued moves, clicks and scrolls over a serial command channel, with curved paths, minimum-jerk easing and Fitts-law timing. Touching the real mouse aborts a run.
- **A motor-assist layer** for people with tremor or limited hand control: a 1-Euro filter, a deadband, click freeze, debounce and dwell click, all tunable live.

The device uses its own USB identity (Espressif's vendor ID, product name "HID Mouse Bridge") rather than copying the mouse's.

---


Board A enumerates a USB mouse as a host and forwards raw boot-protocol
reports over UART. Board B re-emits them to a target PC as a USB HID mouse on
a fixed 1 kHz cadence.

```
 mouse/dongle --USB--> [Board A: host] --UART1--> [Board B: device] --USB--> PC
```

## Wiring

| Board A        | Board B        |
|----------------|----------------|
| GPIO17 (TX)    | GPIO18 (RX)    |
| GPIO18 (RX)    | GPIO17 (TX)    |
| GND            | GND            |

Both boards use their **native** USB port (GPIO19 = D-, GPIO20 = D+) for the
HID path. The second connector on a devkit is a UART bridge and can be left on
your development machine for flashing and debug output.

Board A must supply 5 V to the downstream device's VBUS — a devkit does not
source it. Use a USB-A breakout with 5 V from the board's 5 V pin and a common
ground.

## Board settings (both)

- Tools → USB Mode → **USB-OTG (TinyUSB)**
- Board B: Tools → USB CDC On Boot → **Disabled**

## Dependencies

Board A needs `<usb/hid_host.h>`, the Espressif USB HID host class driver
(`espressif/usb_host_hid`). It is a managed IDF component and is **not** bundled
with the stock Arduino core. Either build under PlatformIO with the component
declared in `idf_component.yml`, or copy the driver's `hid_host.c` / `hid_host.h`
into the sketch folder.

Board B needs only `USB.h` / `USBHIDMouse.h` from arduino-esp32 core 3.x.

## Shared protocol

`mouse_link.h` is byte-identical in both sketch folders (Arduino will not share
a header between sketches). After editing either copy:

```bash
cp BoardA_UsbHost_Bridge/mouse_link.h BoardB_UsbDevice_Bridge/mouse_link.h
```

`ML_PROTO_VER` is folded into the CRC, so a mismatch shows up as a 100% CRC
failure rate rather than as silent garbage. Verified: a v1 (8-bit) frame fed to
a v2 board is counted as a CRC error, not misparsed.

## Two things that will probably bite you

**Baud.** The default is 1 Mbaud, not 115200. A 9-byte frame at 115200 8N1
takes 781 µs against a 1000 µs budget — 78% utilisation, so the first burst of
back-to-back reports builds a queue that never drains and latency grows until
motion stops. At 1 Mbaud it is 90 µs. Change `ML_BAUD` only if you understand
that trade.

**Report layout.** Board A requests `HID_REPORT_PROTOCOL_BOOT`, but many gaming
and wireless mice advertise a boot interface and then ignore `SET_PROTOCOL`,
continuing to send native reports — usually little-endian 16-bit deltas, often
with a leading report-ID byte. Board A now handles all three shapes and selects
by report length:

| layout | length | buttons | X | Y | wheel |
|---|---|---|---|---|---|
| `boot` | ≤ 4 | 0 | 1 (int8) | 2 (int8) | 3 |
| `rpt16` | 5–6 | 0 | 1 (int16) | 3 (int16) | 5 |
| `rpt16+id` | ≥ 7 | 1 | 2 (int16) | 4 (int16) | 6 |

If your device matches none of them, set `ML_DEBUG 1` and read the raw dump —
move the mouse slowly right and watch which byte pair counts up — then add an
entry and point `g_layout_override` at it. Parsing the HID report descriptor
properly is the general solution, but it is a much larger job and rarely worth
it when you control which mouse is plugged in.

**Wire format is 16-bit.** `dx`/`dy` are `int16_t` (`ML_PROTO_VER` 0x02).
Truncating a native 16-bit report to `int8` does not just clip, it wraps — a
300-count flick arrives as +44 and the pointer jumps the wrong way. Board B
still emits 8-bit HID deltas, which the boot report descriptor fixes and is not
ours to change; clamp-with-carry drains anything larger across later ticks, so
the range survives the link and the displacement survives the clamp.

The CRC is now taken byte-wise over the payload. The old field-by-field version
XORed `(uint8_t)p->dx`, covering only the low byte of each axis — harmless when
the axes were 8-bit, a hole the moment they were not.

## Behaviour notes

- Deltas are accumulated and drained on a 1 ms tick rather than forwarded 1:1,
  which decouples upstream jitter from what the PC sees.
- Clamping to HID's −127..127 carries the remainder into the next tick, so total
  displacement is preserved exactly during fast motion.
- Unplugging the mouse mid-click sends an all-buttons-released frame, so the
  target PC cannot be left holding a button down.

## Board B: scripted automation engine

Board B runs a macro program fed by a test harness over the debug UART
(115200 8N1, the devkit's UART-bridge port — separate from both the 1 Mbaud
link to Board A and the native USB going to the target PC).

```
M <dx> <dy> [ms]   move relative; omit ms for a Fitts-law estimate
P <mask>           press   (1=L 2=R 4=M)
U <mask>           release
C <mask>           click = press + dwell + release
W <detents>        wheel
D <ms>             delay
A                  abort and clear the queue
?                  status
```

Replies are `+OK <queued>`, `-ERR <why>`, `!ABORT <reason> ...`, `!DONE`.

```
M 420 -160
C 1
D 250
M -420 160
```

**Path model.** Cubic Bezier, evaluated at a minimum-jerk-warped parameter
(Flash & Hogan 1985: `s = 10t³ − 15t⁴ + 6t⁵`), which is zero-velocity and
zero-acceleration at both ends — that single polynomial is where the easing
comes from. Duration follows Fitts's law, so a 1000 px move is not ten times a
100 px move. Path shape and speed along it are deliberately separate: feeding
raw `t` to the Bezier would trace the same curve at a constant pace.

The lateral bow is worth keeping for a reason unrelated to realism — a curved
path sweeps a different set of pixels than a straight one, so it exercises
hover states, tooltip timers and drag thresholds that a teleporting cursor
jumps straight over. Set `AUTO_BOW_FRACTION` to 0 for straight paths.

## Concurrency: physical input aborts a run

One source drives the cursor at a time. Idle → Board A passes through.
Running → the script drives, physical input is measured and discarded, and
past `AUTO_CONTAMINATION_COUNTS` (default 8) the run aborts: queue dropped,
script-held buttons released, `!ABORT` sent to the harness.

This is not a limitation, it is the point. Vector-adding operator input to
script input means the pointer lands somewhere the script did not specify, the
click at the end of the path hits a different widget, and the run still reports
pass or fail as though nothing happened — a corrupted result indistinguishable
from a real one. Aborting turns a silent wrong answer into a loud re-runnable
one.

The abort doubles as a clutch: bump the mouse and the script yields to you.

If you want the operator's nudge to survive rather than abort, the right place
is the harness — catch `!ABORT` and re-issue the case — not the firmware.

## Board B: motor-assistance layer (`assist.h`)

Applies to the physical passthrough path only. Five stages, each separately
switchable, all live-tunable over the command channel — tremor varies hugely
between people and across the day, so fitting is done at the desk, not by
reflashing.

| | stage | what it fixes |
|---|---|---|
| 1 | gain | scale motion down for finer control |
| 2 | 1-Euro filter | tremor, without lagging intentional motion |
| 2b | hysteresis deadband | residual ±1-count shiver at rest |
| 3 | click freeze | the hand-jerk a button press causes |
| 4 | debounce | involuntary repeat clicks |
| 5 | dwell click | clicking for users who can't operate a switch |

**Why the 1-Euro filter** (Casiez, Roussel & Vogel, CHI 2012): a fixed low-pass
forces a bad choice — cut low enough to kill tremor and the pointer visibly
lags; cut high enough to feel responsive and tremor passes. 1-Euro adapts its
cutoff to the signal's own speed (`fc = fc_min + β·|v|`), so it smooths hard at
rest, where precision matters, and opens up during a deliberate sweep.

**Why a deadband is also needed.** Filtering can't finish the job. HID deltas
are whole counts, so a residual half-count oscillation still rounds to a stream
of ±1s and the pointer shivers. Attenuating further would crush real slow
movement too. The hysteresis band pins output until the filtered position
escapes it, then drags the anchor along its edge so motion stays continuous.
Cost: positioning finer than `deadband` counts becomes impossible — worth it
when the tremor is wider than that, and `XN 0` disables it.

### Measured on host-compiled simulation

| case | result |
|---|---|
| 8 Hz ±6 ct tremor, 3 s | 99% suppressed (4 ct emitted of 576) |
| deliberate sweep 500 ct / 400 ms | 499 ct delivered, 11 ms onset lag |
| click jerk, 30 ct impulse | 0 ct emitted |
| sustained drag, 1000 ct held | 947 ct delivered (freeze released) |
| 20 ms switch bounce | rejected |
| intentional re-click after window | passes |
| dwell, 2.5 s still | 1 click |

### Tuning commands

```
X                              status + counters
XE <0|1>                       enable/bypass whole layer
XG <gain x1000>                1000 = unity; 600 for fine work
XF <mincutoff x1000> <beta x1e6>
XN <deadband counts>           0 disables
XZ <0|1> [freeze_ms]
XB <0|1> [debounce_ms]
XD <0|1> [dwell_ms] [radius]
```

Integer args with fixed scaling — scanf float support isn't reliably linked on
this core.

## Board B: macro profiles

A profile is a list of timed relative steps, `{duration_ms, dx, dy}`, played
back through the same engine as the `M`/`C`/`D` queue — command-channel
triggered, physical input aborts.

```
R <name>            play (square | sweep | settle | nudge | user)
RL                  list
RD                  begin defining the user profile (clears it)
RS <ms> <dx> <dy>   append a step
RW                  finish and persist to NVS
A                   abort
```

Built-ins are `static const`, so on ESP32 they sit in `.rodata` — genuinely in
flash, no RAM cost, memory-mapped and readable by ordinary dereference. The
`PROGMEM`/`pgm_read_*` dance is an AVR workaround and is neither needed nor
useful here. The `user` profile lives in NVS and survives reboots; it's
length- and alignment-checked on load, because NVS contents outlive firmware
versions and a struct layout change would otherwise be read back as garbage
and played as motion.

**Steps are linear, not Bezier.** Both for reproducibility: the `M` command's
lateral bow is deliberately randomised, and its min-jerk profile decelerates to
zero at each endpoint, which would make a multi-step path stutter at every
joint. A macro should replay identically every time and move smoothly across
its own steps.

Playback pulls one step at a time rather than expanding into the command
queue, so a profile may be longer than the queue is deep. Explicit commands run
ahead of profile steps if the harness interjects mid-playback. Starting a
profile while one is running is refused rather than merged — silently combining
two profiles produces a path neither describes.

### Verified in host simulation

Real `loop()` driven by a simulated clock, HID output captured:

| case | result |
|---|---|
| `square`, 1.2 s | net (0, 0) — returns exactly to origin |
| `settle`, 6 steps | net (+150, −75) = exact sum of steps |
| user profile define → save → play | net (0, 0) |
| bump mouse mid-`sweep` | `!ABORT physical-motion steps_left=2` |
| 900 ct in 3 ms (saturates 8-bit field) | 900 delivered over 8 reports, peak 127 |
| `R` while running | `-ERR busy; send A to abort` |

`!ABORT` is no longer followed by `!DONE`, so the terminal state of a run is
unambiguous to a parser.

### 16-bit link, verified in host simulation

| case | result |
|---|---|
| `sizeof(ml_packet_t)` | 9 bytes |
| CRC sensitivity to axis high byte | detected |
| single 300-count flick | (+300, −300) delivered over 3 reports, peak 127 |
| 200 frames × 400 counts sustained | 80000 of 80000 delivered |
| v1 frame on a v2 link | rejected as CRC error |
