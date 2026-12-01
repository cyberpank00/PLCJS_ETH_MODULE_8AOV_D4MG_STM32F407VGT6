# AGENTS.md

Firmware for the PLCJS Ethernet 8AOV module (8 × 0–10 V voltage outputs:
DAC80508Z + OPA4192 ×4.74 booster, MCP3008 readback through 100k/33k,
isolated ±15 V DPBW06F; STM32F407VGT6, KSZ8863 switch, Modbus TCP). This file
is the orientation map for agents; user documentation is `README.md` /
`README_EN.md`.

Specification: `DOC/8AOV_firmware_spec.md` (TZ); schematic `DOC/SCH_8AOV.pdf`.
Derived from 8AOC fw 1.4 (commit `659a7a6` there): shared subsystems are
unchanged; `mcp3008/`, `aov/`, `nvstore/`, `calib/`, `board/` are new.

## Build

```
cmake --preset Debug
cmake --build --preset Debug
```

Toolchain `starm-clang` (STM32CubeCLT), Ninja. Output
`build/<preset>/PLCJS_ETH_MODULE_8AOV_D4MG_STM32F407VGT6.{elf,hex,bin,map}`.

Host tests (maths, diagnostics, journal on simulated Flash) need a native gcc
(Qt MinGW at `C:\Qt\Tools\mingw1310_64\bin` on this workstation):

```
cmake -S tests -B build/host-tests -G Ninja -DCMAKE_C_COMPILER=gcc
cmake --build build/host-tests
ctest --test-dir build/host-tests --output-on-failure
```

"Verified" without hardware = both presets warning-free + host tests green.
The TZ section 12 acceptance on a board is the real verification.

## Module map (`Application/`)

| Module | Responsibility |
|---|---|
| `app/` | Boot order, factory reset, network, housekeeping (also the deferred calibration save), AOV/LED tasks. |
| `board/board_pins.h` | `BOARD_DAC_MAP`, `BOARD_ADC_MAP`, analog nominals. MCU pins stay in `Core/Inc/main.h` (same as 8AOC). |
| `spi/` | SPI1 shared by DAC (mode 1) and MCP3008 (mode 0), mode per transaction, ≈2.6 MHz. |
| `dac80508/` | DEVICE_ID check, CONFIG/GAIN/SYNC with read-back, register access. Codes checked against SLASEL1 (header). |
| `mcp3008/` | Single-ended conversions, sums. |
| `aov/aov_math.*` | Pure maths: S7/mV ↔ code, readback, calibration + plausibility, debounced diagnostics, overload retry state machine, dead-ADC rule. Host tested. |
| `aov/aov_module.*` | AO task logic: setpoints → codes, readback, supervision, re-init, DC/DC restart, comms loss, start, service registers. **Only owner of the SPI bus.** |
| `nvstore/` | Append-only A/B record journal (pure, host tested) + Flash binding to sectors 10/11. |
| `calib/` | Calibration record (TZ 8.1). |
| `settings/` | Network + module parameters record (TZ 9.2). |
| `modbus/modbus_app.*` | Register map — **documented in the header of `modbus_app.h`**. |

## Invariants

- **Start-up within 200 ms (TZ 7.1).** `aov_early_init()` runs in `main()`
  (USER CODE 2) before `ksz8863_boot_init()` and the scheduler: settings +
  calibration, DAC soft reset, start values. It uses no RTOS calls. `gpio.c`
  drives `PVD_CTRL` to the ON level, so the ±15 V rail stays up across MCU
  resets (8AOC switched it off — not here).
- **The AOV task is the only code touching SPI** (TZ 3). Modbus calls only store
  values and wake the task (`AOV_TASK_FLAG_WAKE`).
- **No PG_ANA** (TZ rev. 2): analog power = DEVICE_ID answers (20 ms poll,
  2 bad -> ANA_POWER_FAIL; 100 ms poll while down, 2 good -> re-init). DAC
  silent > 1 s -> DC/DC restart (`start_restart`), >= 5 s apart, counted in
  IR347; DAC_FAIL after 3. Overload probes of different channels never
  overlap (`may_probe`).
- `aov_early_pins()` (main.c, USER CODE 0/1) drives DAC_CS/MCP_CS high and
  PVD_CTRL on before HAL_Init (TZ rev. 2 section 3).
- **Flash:** only through `nvstore_flash` (sectors 10/11). Records are appended
  to both sectors; a sector is erased only when full, and the other sector
  holds a complete copy meanwhile. Changing `settings_t` or `calib_rec_t` needs a
  new record type version (`SETTINGS_NVS_TYPE` / `CALIB_NVS_TYPE`). Writes are
  done from housekeeping or `main()`, never from the tcpip / Modbus thread.
- **PVD_CTRL / DC/DC remote ON/OFF.** DPBW06F datasheet: ON/OFF is
  active-high and current driven — pin open = ON, 2..4 mA sourced into the pin
  (vs −Vin = GND) = OFF. Firmware: `PVD_CTRL_ON_LEVEL = GPIO_PIN_RESET` (0 or
  MCU reset = ON, 1 = OFF) in `main.h`, the only place to flip it.
  **The 13.11.2026 board cannot switch the converter off:** AO3400A only
  shorts CTRL to GND, so the rail is on at either level and `start_restart()`
  / service command 6 are no-ops in hardware (IR347 still counts). Needs a
  current source into CTRL (GPIO via resistor or a high-side switch); a
  non-inverting fix needs no code change. TZ 7.4 assumes "CTRL to −Vin = OFF",
  which contradicts the datasheet.
- **Gain** ×4.74 is the nominal (`BOARD_OUT_GAIN`); the schematic of 13.11.2026
  draws R33/R34-type resistors swapped — the board must be built with 37k4 in
  the feedback.

### Single sources of truth
- Identity — `fw_header.h`: `FW_PRODUCT_ID = 0x504C0808`, `FW_HW_REVISION =
  0x0101`, `FW_VERSION_VALUE = 0x0100`. Module ID `MODULE_ID_08AOV = 0x08A8`.
- Register map — `modbus_app.h` header + `MB_*`; ModbusTool `build8AOV()` mirrors it.

### Version policy — bump the minor on every change
Every behaviour change bumps `FW_VERSION_VALUE` by one minor (`0x0100` →
`0x0101`); update the version rows in `README.md` / `README_EN.md`.
Changelog: every version bump also adds an entry (`DATE -- reason`, appended at
the end) to the shared `CHANGELOG.md` / `CHANGELOG.txt` in the bootloader repo
(`BOOTLOADER_PLCJS_ETH_MODULE_STM32F407VGT6`) - one file for all repos.

## Gotchas
- SWD flashing alone leaves the board in the bootloader (metadata CRC since
  BL 1.8): use the bootloader's `scripts/service_flash.ps1 -AppBin <app.bin>`.
- Shared gotchas (SET_NET probe, IR129/IR130, 4-slot Modbus server, KSZ8863
  policy, HR118 magics) are as in 8AOC.
- The TZ register addresses (HR100..119, IR0..28) are moved: those collide with
  the family registers. Keep the family layout.

## Multi-repo
Bootloader `scripts/variants.csv` row `8aov,0x504C0808,0x010101`; ModbusTool
`build8AOV()`; shared CHANGELOG in the bootloader repo. Subsystems are
copy-pasted between variants — a fix here is not a fix elsewhere.
