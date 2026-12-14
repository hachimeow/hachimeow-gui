# Known devices catalog (CANopen `0x1018` identity)

A **human-readable** catalog of known CANopen devices, keyed by each device's
`0x1018` identity `(vendor_id, product_code)`. Use it to proofread the GUI's
central catalog and the driver-level names:

| Device class | Source of truth (code) | Used for |
| --- | --- | --- |
| **CANopen device registry** | [`hexmeow-dfu-targets::TARGETS`](../src-tauri/crates/hexmeow-dfu-targets/src/lib.rs), exposed by [`device_registry.rs`](../src-tauri/src/device_registry.rs) | device class, friendly name, associated firmware policy, safe panel/settings routing |
| **Driver names** | `hex-motor` → `KNOWN_DEVICES` and `MeowMotorModel::display_name()` | driver-level discovery and motor display names |

> Keep this file in sync by hand when you edit the catalog or driver. Classification
> always requires an exact `(vendor_id, product_code)` tuple. Vendor-wide
> wildcard routing is deliberately forbidden.

HPM update-only identities use a separate catalog, described at the end of
this document.

ASCII note: identities are often ASCII-as-hex — `0x00686578` = `\0 h e x` =
**"hex"** (HEXFELLOW), `0x6865786D` = `h e x m` = **"hexm"** (HachiMeow),
`0x00696D75` = `\0 i m u`, `0x61696D75` = `a i m u`, and
`0x006C6674` = `\0 l f t`.

The `hexm` value is a legacy identifier from the former HEXMEOW brand and
remains unchanged. Current host-side product labels use HachiMeow; raw
firmware names, product codes, and third-party identities retain their exact
protocol values.

---

## Vendors

| Vendor ID | ASCII | Who |
| --- | --- | --- |
| `0x00686578` | `"hex"` | **HEXFELLOW** — CiA402 motors, GELLO, … |
| `0x6865786D` | `"hexm"` | **HachiMeow** — IMU, lift, … |
| `0x4859444C` | — | HEX CiA402 motor-series vendor |

---

## Motors  — routes to the **Motor** panel (`MotorDetail`)

Source: the GUI target catalog, mirrored by `hex-motor` `KNOWN_DEVICES`.

| Vendor ID | Product code | ASCII (product) | Name | Settings schema | Zero |
| --- | --- | --- | --- | --- | --- |
| `0x4859444C` | `0xAAAA0001` | — | CiA402 HEX-4310 | `0x2001` | `0x3001` |
| `0x4859444C` | `0xAAAA0002` | — | CiA402 HEX-4342P | `0x2001` | `0x3001` |
| `0x4859444C` | `0xAAAA0005` | — | CiA402 HEX-4360P | `0x2001` | `0x3001` |

Unknown products under either motor vendor remain `unknown` until their exact
tuple is registered. This prevents an unrelated product sharing a vendor ID
from being routed into CiA402 controls.

The custom Meow Motor protocol uses its own exact identities and `MeowMotorPanel`:

| Vendor ID | Product code | Name | Gear ratio | PV target ceiling (Rev/s) |
| --- | --- | --- | --- | --- |
| `0x00686578` | `0x6C64AE8D` | HachiMeow 3525 | 25:1 | 10 (provisional) |
| `0x00686578` | `0x6C64BC78` | HachiMeow 4310 | 10:1 | 8 |
| `0x00686578` | `0x6C64BCAA` | HachiMeow 4342 | 42:1 | 3 |

Commands and feedback already use output-shaft units; the gear ratio is display
metadata. TODO: replace the provisional 3525 ceiling in `src/meowMotorUi.ts`
after measurement with the updated GUI. The 2026-10-14 `can0` check confirmed
the 3525 identity and low-speed PV motion at 0.05 Rev/s with a 20-permille torque
cap. The updated driver's non-motion initialization also confirmed 500 Hz TPDO1
and 50 Hz TPDO2 feedback, then returned the motor to Disabled/Pre-operational.
It did not qualify the maximum speed or firmware updating. Its updater
profile remains disabled until the exact IAP device/firmware policy is known.

The shared discovery path also registers the 3525 tuple in `hex-motor`'s
`cia402::device_can` and `cia402::known_devices` tables. The sidebar and link
checks use this path's cached `0x2001` result, independently of the custom motor
control manager; omitting the tuple there produces `CAN config schema unsupported`
even when custom motor control works.

The supplied `GB4658_Hexfellow_V2.img` was inspected on 2026-10-15 without
flashing: its encrypted IMG header reports IAP device ID `0xAAAA0006`, firmware
ID `0x20260711`, version `0x65780002`, and start address `0x1000C000`. File size,
address range and the embedded SHA-256 are consistent. These artifact checks
do not confirm the device's IAP handshake identity or enable OTA by themselves.

> SmartKnob and HopeA3 are **applications** that run *on* these motors, not
> separate identities. SmartKnob lets the user choose one motor; the raw
> HopeA3 application requires the same **Meow Motor** firmware as Motor Control
> (not CiA402) on Node-IDs `21`, `22`, and `23`. Host `10` streams shared
> uncompressed MIT targets at 500 Hz (`0x18A`) and mode changes (`0x28A`).
> See [HopeA3 speed testing and readback](hopea3-speed-test.md).

---

## Non-motor devices — routed by `device_type` to a dedicated panel

Source: `hexmeow-dfu-targets::TARGETS`, exposed through `device_registry.rs`.

| Vendor ID | Product code | ASCII (product) | Kind | Panel | Settings schema | Heartbeat | Name |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `0x6865786D` | `0x00696D75` | `"imu"` | `imu` | `ImuPanel` (2D + 3D) | `0x2100/0x2101` | 500 ms | HachiMeow IMU G4 |
| `0x6865786D` | `0x61696D75` | `"aimu"` | `imu` | `ImuPanel` (2D + 3D) | `0x2100/0x2101` | 500 ms | HachiMeow arm IMU |
| `0x6865786D` | `0x006C6674` | `"lft"` | `lift` | redirects to the Lift tool | `0x2100/0x2101` | device-defined | HachiMeow lift controller |

> Multiple IMU product codes may be added here; they all share the one `ImuPanel`.
> `0x2100:00` remains the runtime capability source: a known product reporting
> `1` is Classic-only and must not be offered data-rate or BRS writes; only
> `3` enables those fields.

---

## Other known product codes (informational — not in a routing registry)

Observed in firmware sources under the HEXFELLOW vendor `0x00686578`. They
remain `unknown` until given explicit entries. Listed so a human can decide
whether they need dedicated handling.

| Vendor ID | Product code | Device | Source |
| --- | --- | --- | --- |
| `0x00686578` | `0x00001145` | GELLO joint | `gello/joint` firmware `GELLO_JOINT_V1_PRODUCT_CODE` |
| `0x00686578` | `0x00001146` | GELLO end controller | `gello/end_controller` firmware `GELLO_END_CONTROLLER_V1_PRODUCT_CODE` |

---

## A note on heartbeats & discovery

Discovery (in `hex-motor`'s `Cia402Manager`) finds a node when it sees that
node's **heartbeat** (`0x700 + node-id`) and then reads its `0x1018` identity.

**Heartbeat period is per-device, not universal** — it's the device's `0x1017`
producer-heartbeat-time:

- HachiMeow **IMU**: 500 ms (firmware `0x1017` default)
- **motors**: ~1 s (typical)

Discovery only needs the node to heartbeat *at all*; the exact period only
affects how fast it appears and how quickly an offline node ages out.

## HPM V3 firmware upgrade identities

The exact update-only catalog in `src-tauri/src/hpm_can_profiles.rs` recognizes `(6865786D,45564B33)` EVK3 and `(6865786D,62696D75)` bimu chassis 9-axis IMU. Both use the HPM V3 backend and their own recovery profile; no vendor wildcard is accepted. APP sensor/settings routing remains governed by the device catalog above.
