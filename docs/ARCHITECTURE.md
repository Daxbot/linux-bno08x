# BNO086 Kernel Driver Architecture

This document describes the current kernel-driver design in [bno086_core.c](../bno086_core.c) and [bno086.h](../bno086.h).

## Scope

- Driver: CEVA BNO086 I2C kernel module
- Stack: I2C transport, in-tree SH-2 / SHTP protocol layer (originally
  derived from the CEVA reference library, now pruned and kernel-typed),
  Linux IIO software buffer.
- Implemented SH-2 reports: 11 reports dispatched from a table-driven
  registry (`bno086_reports[]`). See [README](../README.md) for the full list.
- Out of scope: DFU, runtime PM/suspend-resume, step counter / activity
  classifier, FRS records, multi-device per-kernel, userspace Node tooling.

## High-Level Data Flow

1. Hardware asserts host interrupt (or polling work runs when IRQ is unavailable).
2. Driver reads one complete SHTP transfer in [bno086_read_shtp](../bno086_core.c).
3. Transfer is pushed into `rx_fifo` (`struct bno086_rx_record`).
4. Service work runs [bno086_svc_work](../bno086_core.c) and calls `sh2_service()` in bounded iterations.
5. SH-2 dispatches callbacks:
   - Async events -> [bno086_event_cb](../bno086_core.c)
   - Sensor reports -> [bno086_sensor_cb](../bno086_core.c)
6. The sensor callback looks up the report row by `sh2_id`
   ([bno086_report_for_sh2](../bno086_core.c)) and hands it to the generic
   decoder [bno086_decode_report](../bno086_core.c).
7. The decoder writes that report's slice of `bno086_data.scan.v[]`,
   then -- if a buffer is enabled -- repacks the enabled scan slots into a
   stack scratch buffer in `active_scan_mask` order and calls
   `iio_push_to_buffers_with_timestamp()`.

## Report Registry

`bno086_reports[]` in [bno086_core.c](../bno086_core.c) is the single source
of truth for per-report behavior. Each row carries:

- `name`, `sh2_id` -- identity and SH-2 dispatch key.
- `num_components` -- number of 16-bit values in the SH-2 payload.
- `cache_offset` -- start of this report's slice inside
  `scan.v[BNO086_SCAN_NCOMPONENTS]`.
- `scan_index_base`, `num_channels` -- the contiguous range of IIO scan
  indices owned by this report. `num_channels == 1` means a single
  iio_chan_spec covers all components (e.g. quaternion `repeat=4`);
  `num_channels == num_components` means one iio_chan_spec per axis.
- `q_shift` -- exponent for the SCALE attribute (`scale = 1 / (1 << q_shift)`,
  or `1/1` when `q_shift == 0`).
- `raw` -- when true, payload words are zero-extended u16 LSB counts;
  otherwise sign-extended s16 Q-point values.

Both `bno086_channels[]` and `bno086_reports[]` are kept in matching order
so `bno086_report_for_scan_index()` is a simple range walk.

## Component Boundaries

- I2C transport work: IRQ thread and polling worker only
- SH-2 parser work: ordered service workqueue only
- IIO push point: sensor callback decode path
- Device state container: `struct bno086_data` in [bno086.h](../bno086.h)

## Synchronization Model

- `bus_lock` (mutex): serializes all I2C read/write transactions.
- `sh2_lock` (mutex): serializes all SH-2 API calls (`sh2_open`, `sh2_service`, `sh2_setSensorConfig`, `sh2_close`, `sh2_getProdIds`).
- `rx_lock` (spinlock): protects `rx_fifo` producer/consumer access.
- `scan_lock` (mutex): protects the multi-report scan cache for sysfs/raw
  reads, the buffer push repack, and `last_accuracy[]`.
- `cfg_lock` (mutex): protects `report_interval_us[]` and `streaming_mask`.

## Runtime Lifecycle

### Probe and Deferred Initialization

1. [bno086_probe](../bno086_core.c) allocates IIO device and initializes locks/work.
2. IRQ is resolved; if missing, `use_polling=true` fallback is enabled.
3. Ordered workqueue is created.
4. Driver requests threaded IRQ when available.
5. Probe initializes `report_interval_us[i] = BNO086_DEFAULT_INTERVAL_US`
   for all reports and clears `streaming_mask`.
6. Deferred init work [bno086_init_work](../bno086_core.c) performs:
   - `sh2_open(bno, ...)` (calls `bno086_transport_open()` -> hardware reset)
   - `sh2_setSensorCallback`
   - optional product-id logging (`sh2_getProdIds`)

### Stream Enable/Disable

- Buffer enable hook [bno086_buffer_postenable](../bno086_core.c) walks
  `bno086_reports[]`. For each report whose `[scan_index_base,
  scan_index_base + num_channels)` range intersects `active_scan_mask`,
  it calls [bno086_set_feature](../bno086_core.c) with that report's
  current `report_interval_us` and sets the matching bit in `streaming_mask`.
  Polling work is started once if any report becomes active and IRQ is unavailable.
- Buffer disable hook [bno086_buffer_predisable](../bno086_core.c) iterates
  the bits in `streaming_mask`, calls `bno086_set_feature(.., 0)` on each
  to disable it, clears `streaming_mask`, and stops polling work.

## Core Design Decisions

- IRQ/polling ingestion is decoupled from SH-2 parsing through `rx_fifo`.
- Driver is integer-only on the data path; report values stay in their
  native Q-point representation, sign-extended (or zero-extended for raw
  reports) into s32 for the IIO scan buffer.
- One generic decoder handles every report whose payload is 4-byte SH-2
  header + N little-endian 16-bit components. Reports with non-uniform
  payloads (e.g. step counter, activity classifier) are intentionally not
  wired and would require their own decoder.
- Single-device per kernel: the in-tree SHTP layer in [bno086_shtp.c](../bno086_shtp.c)
  uses a static `instances[1]` slot pool, so a second probe will fail at
  `sh2_open()`. Lifting this requires per-device `shtp_t` and `sh2_t`
  contexts and is intentionally deferred.
- Time base is `ktime_get_boottime_ns()` across both the transport layer and
  IIO timestamping.
- The SH-2 / SHTP layers call straight into [bno086_hal.h](../bno086_hal.h)
  (`bno086_transport_open/close/read/write`, `bno086_get_time_us`,
  `bno086_transport_wait_rx`); there is no `sh2_Hal_t` function-pointer
  vtable.

## Implementation Pitfalls

- Do not call blocking I2C APIs from `bno086_transport_read()` -- it runs
  inside the SH-2 service loop and must remain a non-blocking fifo dequeue.
- Always bounds-check report length before byte extraction
  (`e->len >= 4 + 2 * num_components`).
- Preserve little-endian extraction; honor `bno086_report.raw` for the
  signed-vs-unsigned 16-bit choice.
- `iio_push_to_buffers_with_timestamp()` expects the source laid out in
  `active_scan_mask` order. Never hand it the fixed cache directly --
  always repack first.
- Re-check `scan_bytes` impact after channel layout changes; userspace
  must derive scan record size from `buffer/scan_bytes`, never hard-code it.
- Keep sequence handling in SH-2/SHTP layer; do not add ad-hoc kernel
  sequence tracking.
