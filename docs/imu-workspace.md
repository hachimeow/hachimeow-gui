# IMU workspace

Open **IMU** from Device Applications, alongside Motor Control. HPM bimu uses a dedicated native parser; the older STM32 IMU panel retains its original protocol.

## Connect and acquire

1. Connect CAN-FD at nominal 1 Mbit/s and data 4 Mbit/s. Linux uses SocketCAN; macOS/Windows use the existing gs_usb backend. SocketCAN timing is configured outside the GUI.
2. Select the discovered IMU. HPM bimu must match `1018:01=6865786D`, `1018:02=62696D75`. Hardware `2102:00=00010000/00010001` and sensor configuration `3100:01..04` are checked again before setup. Reserved Node-IDs 100/101 cannot be selected.
3. **Configure & acquire** saves the three previous PDO profiles, directs only this node to PRE-OPERATIONAL, maps/readbacks PDO1–3, then starts it. The selected serial must match a fresh identity. Unknown products receive no configuration writes. Setup failure attempts full RAM-profile rollback only if identity still matches; the target stays PRE-OPERATIONAL.
4. Keep the PCB still for **Still calibration · 2 s**, then **Zero both poses**. Motion or too few fresh samples rejects calibration. This changes host bias and references only, without persisting settings to the device.
5. Inspect charts and diagnostic fields. **Export last 60 s · CSV** writes full RX-rate data to the platform app-data directory's `captures/` folder and shows the path. Export remains available after Stop until a new acquisition replaces the on-screen capture. This is a bounded recent-history recorder, not continuous disk logging.

Stop ends host reception only. RAM mappings remain until the device resets; no NMT Stop/Reset, OTP, NVS, firmware update or sensor-register writes are issued by Stop. Switch tools/disconnect for another workspace. Acquisition setup locks navigation/disconnect until the transaction completes.

## PDO profiles

All payload fields are little endian, standard 11-bit identifiers, CAN-FD. BRS follows the device's existing communication configuration. PDO3 is 100 ms. There are at most 24 objects and 64 payload bytes per PDO in this firmware; this viewer uses 13/13/16 objects respectively.

**Auto** reads all four sensor settings before any NMT or configuration write. The GUI leaves these settings unchanged. Unknown ranges and mismatched accelerometer/gyro rates stop setup.

| `3100:01..04` | IMU output data rate | Auto PDO1 | Auto PDO2 |
| --- | --- | --- | --- |
| `2,6,2,6` | 120 Hz | 8 ms | 8 ms |
| `2,9,2,9` | 960 Hz | 2 ms (500 Hz) | 8 ms |

Manual 2/8 ms requires 960 Hz firmware. Selecting 8, 10 or 20 ms sets both periods to that value. The IMU sample rate uses the change in the 32-bit sample counter over time. PDO1 RX counts valid frames, including repeated samples. Each pose card shows the rate of distinct samples. At 960 Hz the counter typically advances by one or two per 500 Hz PDO1 frame. Chip SFLP still updates at about 120 Hz.

| PDO | COB-ID | Objects, in wire order | Logical / wire bytes |
| --- | --- | --- | --- |
| 1 | `180 + node` | `3002:01..03` accel i16 mg; `3003:01..03` gyro i16 0.1°/s; `3005:01..03` mag i16 0.1µT; `3004:01` temperature i16 0.01°C; `3004:02` counter u32; `3004:03` status u8; `3004:04` fault u32 | 29 / 32, zero padding |
| 2 | `280 + node` | `3000:01..04` SFLP quaternion w/x/y/z i16 /10000; `3006:01..03` gravity i16 mg; `3006:04..06` bias i16 0.1°/s; `3008:01` counter u32; `3008:02` age u32 ms; `3008:05` status u8 | 29 / 32, zero padding |
| 3 | `380 + node` | `3007:01..0C`, followed by `3008:01..04`, all u32 | 64 / 64 |

`3007` reports IMU/mag counts, IMU/mag age, IMU/mag errors, magnetic overflows, uptime, SPI/I²C error status, UART dropped messages and sensor status. `3008` adds SFLP count/age/errors/FIFO overflows. These are device sensor/bus diagnostics, not CAN-controller TEC/REC counters.

## Pose conventions and validity

The host runs upstream **x-io Fusion v1.3.3**, pinned and licensed under [vendor/fusion](../src-tauri/vendor/fusion/README.md), through a small C bridge. It uses gyro + acceleration in NWU, gain 0.5, gyro range 500°/s, acceleration rejection 10°, recovery timeout 5 s. Initial tilt comes from gravity; actual receive intervals drive integration, and duplicate device counters do not integrate again.

The chip pose is the received **LSM6DSV SFLP game rotation vector**, not an emulation of it. Both are six-axis estimates with relative yaw. Magnetometer measurements are displayed separately and do not correct heading in either algorithm. The 3D board has a +X marker; X/Y/Z axes are red/green/blue, with world Z up.

Common zero stores each estimator's current quaternion reference. Displayed quaternions, Euler angles and 3D poses then share that local reference; the raw received chip quaternion is also shown. Angular difference is `2 acos(abs(dot(q_host, q_chip)))`, normalized, and is shown only after common zero while both estimates are fresh. This is estimator consistency, not an absolute accuracy measurement.

Raw/SFLP data expire after 250 ms (chip age includes both the firmware-reported age and host reception age). Diagnostics expire after 500 ms. Stale views are marked and dimmed; comparison and calibration/zero are disabled. Invalid chip data retains the last visual pose. Duplicate counters do not refresh freshness; a backwards/discontinuous raw counter requires explicit reconfiguration, while normal u32 rollover is accepted.

The UI polls sequentially at approximately 25 Hz and downsamples chart history. CSV is captured in Rust for every accepted raw sample, up to 60 seconds with a 32,000-row safety limit, and contains validity, raw data, both poses, chip raw quaternion, calibration bias, receive ages, diagnostic fields and node/serial/hardware/firmware identity. Chip/diagnostic values are the latest received values held at each raw sample; they are not interpolated or falsely synchronized. Offline or invalid values have explicit validity columns.

## Validation

- A synthetic 62-second stream checks 960 Hz counter progression through rollover, 500 Hz PDO1 reception, 120 Hz chip updates and the 60-second CSV window. The SDO fixture checks both automatic profiles and manual overrides, including rejection before writes. These checks leave real device timing and flash acceptance for the hardware test.

- Native Rust tests replay 120 recorded PCB1.1 raw/SFLP frames through the real decoders and host Fusion. Codec/units, freshness, duplicate/restart/rollover behavior, calibration rejection, quaternion comparison, CSV column consistency and buffer bounds pass.
- A CANopen device fixture exercises real expedited SDO packets of 1/2/4 bytes, all 24 old map slots, 64-byte diagnostic mapping/readback, identity rejection and failed-setup rollback. Stop transmits no frames.
- Frontend model tests check exact identity filtering, reserved IDs and bounded history.
- Offline browser interaction checks the independent entry, acquisition target/period, dual WebGL views, tabs, stale-action blocking, stop/export and 960px layout without JavaScript errors. Browser IPC uses Rust replay snapshots with synthetic diagnostic values; it performs no hardware transactions.
- The actual PCB was taken for other testing. New GUI/PDO3 on-board acceptance and enclosure-mounted stillness/precision tests remain pending. Earlier successful APP upgrade and sensor communication do not count as this GUI's on-board acceptance.
