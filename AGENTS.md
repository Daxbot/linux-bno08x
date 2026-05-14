# AGENTS

This file is the fast-entry context for coding agents working on the kernel driver in this directory.

## Primary References

- Architecture and control flow: [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)
- SH-2 and SHTP protocol behavior: [docs/SH2_PROTOCOL.md](docs/SH2_PROTOCOL.md)
- IIO channels, buffer format, and sysfs behavior: [docs/IIO_INTEGRATION.md](docs/IIO_INTEGRATION.md)

## Current Implementation Summary

- 11 SH-2 reports wired through a single table-driven dispatcher
  (`bno086_reports[]` in [bno086_core.c](bno086_core.c)). See README for the
  full list.
- Ingest path: IRQ or polling read -> `rx_fifo` -> service work ->
  `sh2_service` -> `bno086_sensor_cb` -> `bno086_decode_report` -> IIO push.
- Each report owns a contiguous slice of `bno086_data.scan.v[]` starting at
  `cache_offset`, and a contiguous range of scan indices starting at
  `scan_index_base` (length `num_channels`). Total cache size:
  `BNO086_SCAN_NCOMPONENTS = 36` s32 slots.
- Buffer push: `bno086_decode_report()` writes the report's slice and then
  walks `active_scan_mask` to repack enabled slots into a stack scratch
  buffer in mask order before `iio_push_to_buffers_with_timestamp()`.
- Quaternion reports keep `repeat=4`; vector reports use one `iio_chan_spec`
  per axis (`X/Y/Z` modified channels).
- Each report has a per-slot `report_interval_us` and a `streaming_mask` bit;
  there is no global streaming flag.

## Invariants

- `bno086_transport_read()` must remain non-blocking and return complete
  SHTP transfers only (it runs inside the SH-2 service loop).
- Keep I2C transport operations out of the SH-2 parser service loop; they
  belong in the IRQ thread or polling worker.
- Keep boottime clock source consistent across transport timestamping and IIO push timestamps.
- Always bounds-check report length before decoding report payload bytes
  (`e->len >= 4 + 2 * num_components`).
- Preserve little-endian decoding; calibrated reports are sign-extended s16,
  raw reports are zero-extended u16 (controlled by `bno086_report.raw`).
- GRV stays at scan_index 0 (sysfs `in_rot0_quaternion_*`) -- preserve the
  scan-index ordering of `bno086_channels[]` so it stays aligned with
  `bno086_reports[]` and `bno086_report_for_scan_index()`.
- The buffer push path MUST hand `iio_push_to_buffers_with_timestamp()` a
  buffer laid out in `active_scan_mask` order, NOT the fixed cache layout.
- Single-device per kernel: the SHTP layer's static `instances[1]` pool
  prevents a second probe from succeeding. Lifting requires per-device
  `shtp_t` / `sh2_t` contexts and is intentionally deferred.

## Add Another SH-2 Report: Required Touchpoints

1. Add an enum slot to `BNO086_REPORT_*` in [bno086_core.c](bno086_core.c).
2. Bump `BNO086_NUM_REPORTS` and `BNO086_SCAN_NCOMPONENTS` in
   [bno086.h](bno086.h) by `num_components`.
3. Append a `bno086_reports[]` row with `sh2_id`, `num_components`,
   `cache_offset`, `scan_index_base`, `num_channels`, `q_shift`, `raw`.
4. Append matching `iio_chan_spec` entries to `bno086_channels[]` (use
   `BNO086_VEC3()` / `BNO086_QUAT_CHAN()` macros for the common cases).
   Bump the `IIO_CHAN_SOFT_TIMESTAMP(N)` index.
5. Initialize `bno->report_interval_us[<slot>]` in probe (the existing init
   loop covers all `BNO086_NUM_REPORTS` slots automatically).
6. Re-validate `scan_bytes` for each enable combination of interest and
   confirm `dmesg` shows the new `<name> push` log line.
7. No new decoder function is needed -- the generic decoder handles any
   report whose payload is 4-byte header + `num_components` little-endian
   16-bit values.

## Quick Validation

- Confirm probe and SH-2 init logs in dmesg.
- Confirm 28 scan elements (or whatever the new total is) under
  `/sys/bus/iio/devices/iio:deviceN/scan_elements/`.
- For each report: enable its X/Y/Z (or quaternion) + timestamp, then
  `dd if=/dev/iio:deviceN bs=$(cat buffer/scan_bytes) count=N`.
- Confirm dmesg shows `<name> push n=... scan_bytes=<expected>`.
