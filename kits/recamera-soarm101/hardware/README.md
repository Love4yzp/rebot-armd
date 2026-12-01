# Hardware: reCamera + SO-ARM101

Facts below were measured on one unit on 2026-12-01. Everything else is TBD (to be supplied).

## Controller and bus (measured)

| Item | Value |
|---|---|
| Controller | reCamera with expansion board |
| CAN | MCP2518FD on `spi0.0` (not used by the SO-ARM101) |
| UART | SC16IS752 on `spi0.1`, exposed as `/dev/ttySC0` |
| Serial rate | 1 Mbps |
| Duplex | RS485-style half-duplex, RTS asserted on send, through two SN74LVC1G125 buffers (schematic `B4_v0.3-arm` rev2) |
| Servos | 6 Feetech STS3215, IDs 1-6; J6 = gripper |
| Read length | with vision on, reads above about 64 bytes lost bytes; reads of 62 bytes or less were clean. Intermediate lengths and other workloads not tested |

## Bill of materials

TBD (to be supplied): orderable part numbers and revisions for the arm kit, six servos, camera,
expansion board, controller, harnesses, mount and fasteners, with quantities.

## Servo variant

The unit's owner reports 5 V STS3215. TBD (to be supplied): confirmation from labels or order
records.

## Power

The bench unit was powered through a USB servo controller board at 4.9 V. A dedicated supply is
required before publication. Supply voltage, continuous and peak current, power entry, connector
pinout, polarity and grounding: TBD (to be supplied). Adequacy of the 4.9 V arrangement has not
been established.

## Board

Board revision, public design location, design files and licence: TBD (to be supplied). Match the
physical board to `B4_v0.3-arm` rev2 before relying on the facts above.

## Camera mount

SO-ARM101 mount revision, CAD, licence, hardware and orientation: TBD (to be supplied). The
mount files in the [B601-DM kit](../../recamera-b601dm/hardware/README.md) are for a different
gripper and are not validated for this arm.
