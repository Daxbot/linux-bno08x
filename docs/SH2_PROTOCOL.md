# SH-2 and SHTP Protocol Notes (Kernel Driver)

This is the stable protocol reference for kernel-side work in [bno086](..).

## Transport Contract Used by the SH-2 / SHTP Layers

The SH-2 protocol layer ([bno086_sh2.c](../bno086_sh2.c)) and SHTP framing
layer ([bno086_shtp.c](../bno086_shtp.c)) call directly into the kernel
transport API in [bno086_hal.h](../bno086_hal.h). There is no
function-pointer vtable.

```c
int  bno086_transport_open(struct bno086_data *bno);
void bno086_transport_close(struct bno086_data *bno);
int  bno086_transport_read(struct bno086_data *bno, u8 *buf,
                           unsigned int len, u32 *t_us);
int  bno086_transport_write(struct bno086_data *bno, const u8 *buf,
                            unsigned int len);
bool bno086_transport_wait_rx(struct bno086_data *bno, u32 timeout_us);
u32  bno086_get_time_us(void);
```

Implementation notes for [bno086_hal.c](../bno086_hal.c):

- `open`: pulses NRST, clears the rx fifo so the boot-time SHTP advert
  lands in a fresh queue.
- `close`: asserts reset (if a reset gpio is wired).
- `read`: non-blocking fifo dequeue of one complete SHTP transfer pushed
  by the IRQ thread / polling worker; returns 0 when nothing is queued.
- `write`: non-blocking I2C write under `bus_lock`; returns 0 on retryable
  conditions (`-EAGAIN`/`-EBUSY`/`-ENXIO`).
- `wait_rx`: `wait_event_interruptible_timeout()` on `bno->rx_wq` keyed on
  `!kfifo_is_empty(&bno->rx_fifo)`. Used by `sh2_open()` and `opProcess()`
  to sleep on the IRQ instead of busy-polling.
- `get_time_us`: `ktime_get_boottime_ns() / 1000` truncated to `u32`.

## SHTP Frame Structure

Each transfer delivered to SH-2 starts with a 4-byte SHTP header:

- Byte 0: length LSB
- Byte 1: length bits [14:8] and continuation bit [7]
- Byte 2: channel id
- Byte 3: channel sequence number
- Bytes 4..: payload

Special length values used by the driver:

- `len == 0`: no data pending
- `len == 0x7FFF`: transport error indicator

## Channel Usage

Common SHTP channels (from SH-2 conventions):

- 0: command/advert
- 1: executable operations
- 2: control (feature config, product id)
- 3: sensor input reports
- 4: wake reports
- 5: gyro-integrated/wake variants depending on firmware profile

The current data report path uses channel 3 via SH-2 callback dispatch.

## I2C Transfer Behavior in Current Driver

Read path in [bno086_read_shtp](../bno086_core.c):

1. Read header (4 bytes).
2. Parse 15-bit transfer length.
3. If valid/non-zero, read full transfer length where device includes header again.
4. Timestamp capture in microseconds for HAL transport timing.

Write path in [bno086_transport_write](../bno086_hal.c):

- Passes SH-2-generated frame directly to `i2c_master_send` under `bus_lock`.
- Retryable conditions (`-EAGAIN`, `-EBUSY`, `-ENXIO`) map to `0` per the
  transport contract (caller treats 0 as "try again later").

## Sensor Report Envelope

SH-2 sensor callback uses `sh2_SensorEvent_t` from [bno086_sh2.h](../bno086_sh2.h):

- `reportId`: report selector
- `len`: report length
- `report[]`: report bytes

Report payload convention used by every wired report in this driver:

- Byte 0: report id
- Byte 1: report sequence
- Byte 2: status/accuracy bits (low 2 bits cached in `last_accuracy[]`)
- Byte 3: delay/status extension
- Bytes 4+: `num_components` little-endian 16-bit words

This uniform shape is why a single `bno086_decode_report()` handles all 11
wired reports. Reports with non-uniform payloads (e.g. step counter,
activity classifier) cannot use this path and would need a dedicated decoder.

## Implemented Reports

Dispatch is table-driven via `bno086_reports[]` in
[bno086_core.c](../bno086_core.c). Each row's `sh2_id` is matched against
`sh2_SensorEvent_t.reportId` by `bno086_report_for_sh2()`.

| Slot                       | sh2_id constant                  | num_components | q_shift | sign  |
| -------------------------- | -------------------------------- | -------------- | ------- | ----- |
| `BNO086_REPORT_GRV`        | `SH2_GAME_ROTATION_VECTOR`       | 4              | 14      | s16   |
| `BNO086_REPORT_RV`         | `SH2_ROTATION_VECTOR`            | 4              | 14      | s16   |
| `BNO086_REPORT_GEO_RV`     | `SH2_GEOMAGNETIC_ROTATION_VECTOR`| 4              | 12      | s16   |
| `BNO086_REPORT_ACCEL`      | `SH2_ACCELEROMETER`              | 3              |  8      | s16   |
| `BNO086_REPORT_LIN_ACCEL`  | `SH2_LINEAR_ACCELERATION`        | 3              |  8      | s16   |
| `BNO086_REPORT_RAW_ACCEL`  | `SH2_RAW_ACCELEROMETER`          | 3              |  0      | u16   |
| `BNO086_REPORT_GYRO`       | `SH2_GYROSCOPE_CALIBRATED`       | 3              |  9      | s16   |
| `BNO086_REPORT_RAW_GYRO`   | `SH2_RAW_GYROSCOPE`              | 3              |  0      | u16   |
| `BNO086_REPORT_MAG`        | `SH2_MAGNETIC_FIELD_CALIBRATED`  | 3              |  4      | s16   |
| `BNO086_REPORT_RAW_MAG`    | `SH2_RAW_MAGNETOMETER`           | 3              |  0      | u16   |
| `BNO086_REPORT_GRAVITY`    | `SH2_GRAVITY`                    | 3              |  8      | s16   |

Minimum payload length per report is `4 + 2 * num_components` bytes; the
generic decoder rejects shorter events without dispatching.

The `q_shift` column controls IIO `IIO_CHAN_INFO_SCALE` (see
[IIO_INTEGRATION.md](IIO_INTEGRATION.md)). The `sign` column controls
whether each 16-bit word is sign-extended (s16) or zero-extended (u16) into
the s32 scan cache slot.

## Initialization Handshake (Kernel View)

Deferred init work in [bno086_init_work](../bno086_core.c) performs:

1. `sh2_open` (waits for boot-time transport readiness/advert path).
2. `sh2_setSensorCallback` registration.
3. Optional `sh2_getProdIds` logging.

IIO streaming/config APIs return `-EAGAIN` while SH-2 open is not completed.

## Protocol Invariants to Preserve

- `bno086_transport_read()` remains non-blocking and returns complete
  transfers only.
- I2C operations remain outside the SH-2 parser loop context (they run
  in the IRQ thread or polling worker).
- Time source for the transport layer and pushed IIO timestamps remains
  boottime-based.
- SH-2/SHTP layer owns sequence number progression.
- Sensor report decode must validate `e->len` before reading bytes; the
  generic decoder enforces `e->len >= 4 + 2 * num_components`.
- `bno086_report.raw` controls signed-vs-unsigned 16-bit extraction; do not
  hard-code one or the other in the decoder.

## Add-Report Workflow

For the canonical add-report checklist and implementation touchpoints, use [AGENTS.md](../AGENTS.md).

Keep this document focused on protocol behavior and invariants.
