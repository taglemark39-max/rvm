# RVM Session Notes

Last updated: 2026-03-25

## Current Firmware Status
- File: `firmware/rvm_controller.ino`
- Added inductive sensor diagnostics:
  - Configurable active level and pullup for inductive input.
  - Edge logging for inductive raw signal changes.
  - Dynamic idle-baseline detection (`INDUCTIVE_USE_DYNAMIC_IDLE_DETECT = true`).
- Added live debug endpoint:
  - `GET /debug_sensors`
  - Returns raw photo/inductive values, interpreted states, sensor state machine state, and capture values.

## Sensor Wiring/Pitfall Checklist
- Ensure **common ground** between ESP32 and sensor power source.
- Ensure inductive output to ESP32 GPIO never exceeds **3.3V**.
- If sensor output is open-collector, pull up to 3.3V (internal or external).
- Verify inductive output is connected to GPIO 26 (`PIN_INDUCTIVE`).

## Quick Debug Procedure
1. Flash firmware and open Serial Monitor at 115200.
2. Confirm boot logs include inductive config and idle baseline.
3. Poll `http://192.168.4.1/debug_sensors` while moving metal near sensor.
4. Check if `inductive.raw` changes and if `inductive.metal` becomes `true`.
5. If raw never changes, issue is likely hardware wiring/voltage level.

## Pending/Next Actions
- Confirm `/debug_sensors` output with real hardware.
- If raw changes but classification still fails:
  - tune aluminum weight range in `classifyObject()`.
  - review timing around beam block duration.
- If raw does not change at all:
  - rewire sensor output stage with proper level shifting.
