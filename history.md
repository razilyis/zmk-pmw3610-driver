# Development History

## 2026-12-13

### Keep slow motion precise with motion-threshold

- `0e4e0f7` made `motion-threshold` active again, and it discarded every sample whose X and Y were both at or below the threshold. With the default of 1, slow trackball motion (single counts) was thrown away, so low-speed precision got worse.
- Sub-threshold samples are now held per axis and released with their full distance once the same direction exceeds the threshold. Held motion is dropped on a direction reversal or after `motion-threshold-timeout-ms` (new, default 500 ms) without motion, so back-and-forth jitter and isolated drift counts still do not reach the host.
- Runaway safeguards from `0e4e0f7` (SPI timing, MOT/FAULT checks, max-motion-delta, recovery) are unchanged.

## 2026-11-27

### Restore runaway safeguards on Dev-v0.4_inertial-scroll

- `d31c0d0` replaced the driver core and dropped the v0.3 safeguards; this restores them on top of the current engine.
- Reads hold CS across address/data and wait tSRAD; writes wait tSWW; CS hold delay added; SPI sequences are serialized with a mutex.
- Motion bursts are used only when MOT is set; FAULT, repeated read failures and an IRQ stuck without MOT restart the sensor.
- Async init retries failed steps and restarts the sequence with a backoff instead of stopping permanently.
- `max-motion-delta`, `max-report-delta`, `motion-threshold` and `low-speed-stabilizer` bindings are implemented again (they were silently ignored).

## 2026-08-17

### Add Dev-v0.4_inertial-scroll branch for ZMK v0.4 (Zephyr 4.1)

- Created `Dev-v0.4_inertial-scroll` based on `main` (Zephyr 4.1 compatible with `pixart,pmw3610-alt` and `CONFIG_PMW3610_ALT`).
- Ported inertial scrolling with gesture velocity estimation, flick attack/decay, duration limit, and fade-out.
- Ported low-speed micro-motion stabilizer for smooth, drift-free pointer control.
- Ported runtime behaviors and split layer/state sync:
  - `pmw3610_inertia_toggle`
  - `pmw3610_scroll_direction_toggle`
  - `pmw3610_horizontal_scroll_direction_toggle`
- Added backward-compatible DTS bindings supporting both `pixart,pmw3610-alt` and `pixart,pmw3610`.
- Integrated Kconfig fallback macros to seamlessly support `CONFIG_PMW3610_ALT` and `CONFIG_PMW3610`.

## 2026-07-31

### Harden SPI timing, drift filtering, and pending motion

- Added a CS hold delay and the PMW3610-required delay between write commands.
- Reworked reads to hold CS across the address/data phases and wait for tSRAD.
- Added `motion-threshold` support to the ALT binding and driver.
- Dropped previously accumulated motion when a corrupt sample is detected.
- Filtered micro-motion now flushes only fresh pending motion and drops stale data.
- This affects PMW3610 SPI and input handling on both central and peripheral
  builds. CPI, layers, transforms, BLE limits, stacks, and ACL buffers are
  unchanged.

### Bound accumulated motion and isolate split-axis frames

- Added `max-report-delta` to bound one emitted report after interval-based
  motion accumulation. Excess motion is discarded instead of being released as
  delayed reports.
- Split peripherals now synchronize each non-zero axis independently. Losing
  one BLE notification can no longer leave an unsynchronized axis value to be
  combined with a later frame.
- Changed the default PMW3610 work queue priority from 1 to 10 so the input
  consumer can drain queued events during sustained sensor activity.
- Central and non-split builds still combine X/Y into one synchronized frame,
  preserving the existing HID report rate for diagonal pointer movement.
