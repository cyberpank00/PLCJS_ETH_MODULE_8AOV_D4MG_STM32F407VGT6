# PLCJS_ETH_MODULE_8AOV_D4MG_STM32F407VGT6

Firmware for the PLCJS Ethernet module with 8 voltage outputs, 0–10 V
(over-range up to 11.76 V), on `STM32F407VGT6`.

Sources: [`DOC/8AOV_firmware_spec.md`](DOC/8AOV_firmware_spec.md) and
`DOC/SCH_8AOV.pdf`. Shared subsystems (network, Modbus TCP, PDP, ARP probe,
KSZ8863, LEDs, button, bootloader/OTA) come from `8AOC` fw 1.4.

## Hardware

DAC80508Z (internal 2.5 V reference, 0..2.5 V) → OPA4192 ×4.74 + BCX56/BCX53
booster (~15 mA limit) → terminal; MCP3008 readback (10 bit, VREF 5V_ISO)
through 100k/33k. Isolated ±15 V from a DPBW06F-15, enabled by `PVD_CTRL`
(PB7). SPI1 at ≈2.6 MHz, DAC mode 1, ADC mode 0. Channel AVk+ is driven by DAC
OUT `{6,5,4,7,3,2,1,0}`, readback is straight (`Application/board/board_pins.h`).
HW 1.1: the gain
×4.74 needs 10k to ground and 37k4 in the feedback path.

## Behaviour

- Setpoint in S7 int16 (27648 = 10 V, up to 32511) or mV; clamped + flagged.
- Readback: 8 channels × 4 samples every 5 ms.
- OVERLOAD / EXT_VOLTAGE against a threshold (300 mV; >= 500 mV uncalibrated),
  20 ms blanking, 50 ms debounce. Overload action 1: 0 V + retry every 5 s.
- DAC supervision every 100 ms, re-init after 3 mismatches, DAC_FAIL plus a
  one-shot DC/DC restart after 3 failed re-inits; REF-ALM → DAC_REF_ALARM.
- No PG_ANA on the board: DAC silent + all ADC codes at a rail = ANA_POWER_FAIL,
  DAC silent with a live ADC = DAC_COMM_FAIL.
- Start values written from `main()` before the network stack (target ≤ 200 ms).
- Comms loss: any request restarts the timer; substitutes stay until the
  channel's next setpoint write.
- Settings and calibration: append-only A/B journal in sectors 10/11, CRC32.

## Modbus map

See the header of `Application/modbus/modbus_app.h`. HR 0..7 S7, 8..15 mV,
16..23 substitutes, 140..151 parameters, 117 SAVE, 200..211 service/calibration;
IR 300..346 readback, applied value, channel/module status, counters,
calibration date, DAC/ADC codes, serial. IR120 / IR121 firmware version
major / minor (**1 / 0**), IR125 module id `0x08A8`.

## Image

| Field | Value |
|---|---|
| `product_id` | `0x504C0808` |
| `hw_revision` | `0x0101` |
| `fw_version` | `0x0100` (fw 1.0) |

## Build and tests

```powershell
cmake --preset Debug
cmake --build --preset Debug
cmake -S tests -B build/host-tests -G Ninja -DCMAKE_C_COMPILER=gcc
cmake --build build/host-tests
ctest --test-dir build/host-tests --output-on-failure
```

## Status

Builds and passes the host tests. Hardware acceptance (TZ section 12) has
**not** been run; the DAC SDO tri-state is unverified.

**DC/DC remote ON/OFF (HW 1.1).** The faulty pilot batch is retired.
PB7 drives CTRL through 1 kOhm with a 10 kOhm pull-down at PB7. Low = ON.
Verify that high sources 2..4 mA into DPBW06F-15 CTRL and both rails turn
off. IR347 counts restart attempts, not confirmed power cycles.
