# IIO Integration Guide (Kernel Driver)

This document captures how the current BNO086 driver maps SH-2 data into IIO.

## IIO Device Shape

Defined in [bno086_core.c](../bno086_core.c) (`bno086_channels[]`):

| scan_index | Channel sysfs name              | Type          | Modifier        | Notes                                  |
| ---------- | ------------------------------- | ------------- | --------------- | -------------------------------------- |
| 0          | `in_rot0_quaternion_*`          | `IIO_ROT`     | QUATERNION (x4) | Game RV                                |
| 1          | `in_rot1_quaternion_*`          | `IIO_ROT`     | QUATERNION (x4) | Rotation Vector                        |
| 2          | `in_rot2_quaternion_*`          | `IIO_ROT`     | QUATERNION (x4) | Geomagnetic RV                         |
| 3-5        | `in_accel_{x,y,z}_*`            | `IIO_ACCEL`   | X/Y/Z           | Calibrated accel                       |
| 6-8        | `in_accel1_{x,y,z}_*`           | `IIO_ACCEL`   | X/Y/Z           | Linear accel (gravity removed)         |
| 9-11       | `in_accel2_{x,y,z}_*`           | `IIO_ACCEL`   | X/Y/Z           | Raw accel (u16 LSB)                    |
| 12-14      | `in_anglvel_{x,y,z}_*`          | `IIO_ANGL_VEL`| X/Y/Z           | Calibrated gyro                        |
| 15-17      | `in_anglvel1_{x,y,z}_*`         | `IIO_ANGL_VEL`| X/Y/Z           | Raw gyro (u16 LSB)                     |
| 18-20      | `in_magn_{x,y,z}_*`             | `IIO_MAGN`    | X/Y/Z           | Calibrated magnetometer                |
| 21-23      | `in_magn1_{x,y,z}_*`            | `IIO_MAGN`    | X/Y/Z           | Raw magnetometer (u16 LSB)             |
| 24-26      | `in_gravity_{x,y,z}_*`          | `IIO_GRAVITY` | X/Y/Z           | Gravity vector                         |
| 27         | `in_timestamp`                  | TIMESTAMP     | -               | s64 boottime ns                        |

All vector channels expose `info_mask_separate` for `RAW`, `SCALE`, and
`SAMP_FREQ`. Quaternion channels carry `repeat=4` so a single channel covers
 all four components; vector reports use one `iio_chan_spec` per axis.

Scan types:

- Quaternion channels: `s16` realbits, `s32` storagebits, `repeat=4`.
- Calibrated vector channels: `s16` realbits, `s32` storagebits.
- Raw vector channels: `u16` realbits, `s32` storagebits (zero-extended).

Note: per-channel `.label` is not available in 5.15's `iio_chan_spec`; we
rely on the sysfs index suffix (`in_accel_*` vs `in_accel1_*`) for naming.

## Buffer Record Layout

`scan_bytes` depends entirely on which `scan_elements/in_*_en` files are
set. Userspace must read it from
`/sys/bus/iio/devices/iio:deviceN/buffer/scan_bytes` after enabling channels.

General record shape:

- Bytes `0 .. N*4 - 1`: enabled vector / quaternion components in ascending
  scan_index order, each `s32` little-endian. Quaternion channels emit four
  consecutive `s32` words.
- Trailing alignment padding so the timestamp lands on its 8-byte boundary.
- Last 8 bytes: timestamp (`s64`, boottime ns).

Examples:

- Linear accel only (X/Y/Z + ts): `3 * 4 + 8 = 20`, padded to `24` bytes.
- GRV only (quaternion + ts): `4 * 4 + 8 = 24`, padded to `32` bytes.
- Full enable (28 scan elements): set by current channel layout; check
  `buffer/scan_bytes` for the live value.

## Push Path: Mask-Order Repack

[bno086_decode_report](../bno086_core.c) writes the just-decoded report into
`bno->scan.v[]` at the report's `cache_offset` and -- if a buffer is enabled --
repacks before push:

1. Allocate a stack scratch buffer (`s32 scratch[BNO086_SCAN_NCOMPONENTS + 2]`).
2. `for_each_set_bit(b, active_scan_mask, masklength)`:
   - Look up the owning report via `bno086_report_for_scan_index(b)`.
   - For `num_channels == 1` reports (quaternions) copy the entire cache
     slice once per range.
   - For `num_channels == num_components` reports copy the single axis word
     `(scan_index - scan_index_base)` from the cache.
3. Call `iio_push_to_buffers_with_timestamp(indio, scratch, ts)`.

This is required because IIO blits the source pointer straight into the
kfifo and expects mask-order layout; handing it the fixed cache layout
would splice unrelated reports into one record.

## Sysfs Raw / Scale / Sampling Frequency

Implemented in [bno086_read_raw](../bno086_core.c) and [bno086_write_raw](../bno086_core.c):

- `IIO_CHAN_INFO_RAW` returns one component from the cache:
  - For vector channels (`num_channels > 1`): the axis selected by
    `scan_index - scan_index_base`.
  - For repeat-style quaternion channels: the first component.
- `IIO_CHAN_INFO_SCALE` returns `1 / (1 << q_shift)` from the report row,
  or `1/1` when `q_shift == 0` (raw_* reports). Returned as
  `IIO_VAL_FRACTIONAL`.
- `IIO_CHAN_INFO_SAMP_FREQ` is per-report: read converts
  `report_interval_us[idx]` to Hz; write converts the requested Hz to
  microseconds, clamps to 1 .. 1000 Hz, stores in
  `report_interval_us[idx]`, and re-applies via `sh2_setSensorConfig` if
  that report is currently streaming.

## Buffer Lifecycle Hooks

Buffer setup ops in [bno086_core.c](../bno086_core.c):

- `postenable`:
  - For each report whose scan-index range intersects `active_scan_mask`,
    call `bno086_set_feature(idx, report_interval_us[idx])` and set the
    matching `streaming_mask` bit.
  - Start polling fallback once if IRQ is unavailable and any report became active.
- `predisable`:
  - Iterate set bits in `streaming_mask`; call `bno086_set_feature(idx, 0)`
    on each, clear the bit.
  - Stop polling fallback once `streaming_mask` reaches zero.

## Polling Fallback

When no IRQ is available:

- Poll worker feeds the same `rx_fifo` path as IRQ thread.
- Poll interval is sized from the smallest enabled `report_interval_us`,
  clamped to a 5 ms floor.
- SH-2 parsing and IIO push path remain identical after ingest.

## Validation Commands

```bash
cd /sys/bus/iio/devices/iio:deviceN
ls scan_elements/                     # 28 enable triples + timestamp
cat buffer/scan_bytes                 # 0 until something is enabled

# Single report capture (linear accel example):
echo 0 > buffer/enable
for f in scan_elements/in_*_en; do echo 0 > $f; done
for a in x y z; do echo 1 > scan_elements/in_accel1_${a}_en; done
echo 1 > scan_elements/in_timestamp_en
echo 50 > in_accel1_x_sampling_frequency
echo 64 > buffer/length
echo 1 > buffer/enable
SB=$(cat buffer/scan_bytes)
sudo dd if=/dev/iio:deviceN bs=$SB count=8 2>/dev/null | xxd
echo 0 > buffer/enable
```

Reads from `/dev/iio:deviceN` MUST be a multiple of `scan_bytes` -- using
`head -c` or any non-aligned read returns `-EINVAL`.
