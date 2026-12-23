# amigaos4-powermanagement (`PowerMgr`)

PowerPC G4 CPU power management, Dynamic Frequency Switching (`DFS2`), and MAX6642 thermal watchdog for **AmigaOS 4.1 Final Edition** on Apple **Mac mini G4** (`PowerMac10,1` / `PowerMac10,2`, MPC7447A + Intrepid) and compatible G4 systems.

## Why This Exists

On a Mac mini G4 running AmigaOS 4.1 FE:

1. The kernel's `idle.task` (priority `-128`) executes a tight infinite branch (`b .`) without ever asserting `MSR[POW]`.
2. The kernel leaves `HID0[DOZE]=1, HID0[NAP]=0` (`0x8490c0bc`). On the **MPC7447A** (`PVR 0x8003xxxx`), DOZE mode does not exist in silicon—only **NAP** (`HID0[NAP]`) and SLEEP do.
3. Because the CPU never enters NAP, it dissipates full active power continuously inside the compact Mac mini chassis. The MAX6642 local sensor climbs past its 70 °C hardware alarm limit, causing the PMU-controlled blower fan to spin at full speed and eventually triggering thermal shutdown.

## What `PowerMgr` Does

- **MPC74xx CPU NAP Idle Worker (priority `-127`)**: Runs one priority step above `idle.task` (`-128`) and below all normal tasks. Configures `HID0[NAP | DPM]` (clearing `DOZE`/`SLEEP`) and enters NAP (`dssall; sync; mtmsr(MSR_POW | MSR_EE); isync` with a bounded `QACK#` handshake loop) whenever the system is idle, waking cleanly on the next external or decrementer interrupt.
- **MPC7447A Dynamic Frequency Switching (`HID1[DFS2]`)**: Glitch-free 1:1 / 1:2 core clock scaling (e.g. `1333 MHz` ↔ `666 MHz`) without touching the PLL or core voltage:
  - `SPEED=HIGH` (default): keeps full clock during normal operation (NAP alone handles idle cooling), while the thermal watchdog still engages `DFS2` half-clock automatically above `WARN`.
  - `SPEED=AUTO`: also drops to half clock after sustained idle (`>=85%`), ramping back to full speed immediately under load (`<65%` idle).
  - `SPEED=LOW`: forces half clock continuously.
- **MAX6642 Thermal Sensor & Watchdog (PMU I²C)**: Reads local and remote temperatures at 0.25 °C resolution from the Maxim MAX6642 (PMU I²C bus 1, address `0x90`, manufacturer ID `0x4D`) over the Apple MacIO VIA PMU99 interface:
  - Above `WARN` (default `65 °C`, 4 °C hysteresis): forces `DFS2` half-clock.
  - Above `CRIT` (default `75 °C`, 4 °C hysteresis): forces `DFS2` half-clock and engages `ICTC` instruction-cache throttling (`FI=16`, escalating to `FI=32` at `CRIT+5 °C`) to prevent thermal shutdown.
- **Safe Hardware Guards & Clean Exit**: Verifies CPU `PVR`, checks UniNorth/Intrepid revision (`> 3`) via DBAT-safe probing, verifies Apple PCI vendor `0x106b` + MAX6642 manufacturer ID `0x4D`, and restores original `HID0`, `HID1`, and `ICTC` registers cleanly on `PowerMgr QUIT` or `Ctrl-C`.

## PowerBook G4

`PowerMgr` tells the Mac mini from a PowerBook/iBook G4 by the graphics
chip's PCI ID (Radeon 9200 `1002:5962` = Mac mini; Mobility Radeon
`1002:4E50`–`4E56`, `5C61`, `5C63`, `4C66` = PowerBook/iBook). On a PowerBook:

- **No PMU I²C.** The MAX6642 probe is a Mac mini thing; on a PowerBook5,7
  it (or the clock change below) froze the machine at boot.
- **Sensors on the Uni-N I²C cell** (`0xF8001000`, bus 1), read only: an
  Analog Devices **ADT7467** at `0x5C` (Company ID `0x41`, Device ID `0x68`;
  remote 1, local, remote 2, and fan 1's tachometer) and an **LM75-type**
  sensor at `0x92`. The ADT7467 keeps running the fan as the firmware set
  it up. The thermal watchdog uses the hottest reading.
- **Half clock kept.** The PowerBook boots with `DFS2` on (e.g. 833 of
  1666 MHz on the 5,7) at a lower core voltage that only the firmware/PMU
  raises, so `PowerMgr` never clears `DFS2` that the firmware set, whatever
  `SPEED` says. It can still go to half clock on its own if it started at full.
- **NAP** works as on the Mac mini (PowerBook5,7: ~98 % idle, ~300 naps/s).

```
Sensors  : ADT7467 Remote 1: 49.00 C | Local: 50.00 C | Remote 2: 46.00 C | Fan: stopped | LM75: 36.00 C
```

## Measured Cooling on Mac mini G4 (1.33 GHz MPC7447A, AmigaOS 4.1 FE Update 3)

| State | MAX6642 Local (`0x00`, lim 70 °C) | MAX6642 Remote (`0x01`, lim 120 °C) | Alarm |
| --- | ---: | ---: | --- |
| Stock AmigaOS 4 idle (no `PowerMgr`) | **71.75–72.75 °C** | **49.25–50.25 °C** | `ALARM(LOCAL)` |
| `PowerMgr` after 30 s | 65.25 °C | 47.25 °C | `OK` |
| `PowerMgr` after 110 s | 55.50 °C | 43.75 °C | `OK` |
| `PowerMgr` after 194 s (full 1333 MHz + NAP) | **50.50 °C** (-21.25 °C) | **42.00 °C** (-7.25 °C) | `OK` |

## Usage

### Start at Boot (`S:User-Startup`)

Copy `build/PowerMgr` to `C:PowerMgr` and add to `S:User-Startup`:

```amigados
Run >NIL: C:PowerMgr QUIET
```

### CLI Commands

```
PowerMgr [STATUS] [TEMP] [DAEMON] [NAP=ON|OFF] [SPEED=AUTO|HIGH|LOW]
         [THROTTLE=ON|OFF] [WARN=<C>] [CRIT=<C>] [INTERVAL=<secs>]
         [QUIET] [QUIT]
```

Examples:

```amigados
PowerMgr STATUS          ; Show CPU, clock, HID0/HID1/ICTC, idle %, thermal state, MAX6642 temps
PowerMgr TEMP            ; Print one-line MAX6642 temperatures (works with or without daemon)
PowerMgr SPEED=HIGH      ; Full clock unless thermal warning/critical (default)
PowerMgr SPEED=LOW       ; Force half clock (DFS2)
PowerMgr SPEED=AUTO      ; Automatic load & temperature-based DFS2
PowerMgr NAP=OFF         ; Temporarily disable NAP idle
PowerMgr NAP=ON          ; Re-enable NAP idle
PowerMgr WARN=62 CRIT=72 ; Adjust thermal thresholds (Celsius)
PowerMgr QUIT            ; Stop daemon cleanly and restore original HID0/HID1/ICTC
```

## Building & Testing

```sh
# Run host unit tests (policy state machine, hysteresis, MAX6642 decoding, CPU caps)
make test
python3 tests/ci/test_os4depot_release.py

# Cross-compile native AmigaOS 4 PowerMgr binary (and optional LHA archive)
make CC=/opt/amiga-ppc-16.2/bin/ppc-amigaos-gcc
make amigaos4-lha CC=/opt/amiga-ppc-16.2/bin/ppc-amigaos-gcc
```

## License

GNU General Public License v2.0 or later (`GPL-2.0-or-later`). See [LICENSE](LICENSE).
PMU VIA shift-register and I²C protocol details follow Linux `drivers/macintosh/via-pmu.c`, `arch/powerpc/platforms/powermac/low_i2c.c`, and `amigaos4-pmu/pmuio.h`; MPC7447A NAP and DFS2 sequences follow Linux `arch/powerpc/kernel/idle_6xx.S` and `misc_32.S`.
