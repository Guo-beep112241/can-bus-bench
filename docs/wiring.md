# Wiring

The board is the DM-MC-Board02 (STM32H723VGT6). The firmware opens **CAN1 only**, at 1 Mbit/s, and
uses the on-board USB-C port for commands and telemetry. No USB-CAN or USB-TTL adapter is involved.

## CAN1

CAN1 is on the **P7** XT30 2+2 connector. Check the silkscreen with a meter before applying power;
the pin order below is from the V1.1 manual.

| P7 pin | Signal | Connect to |
|---|---|---|
| 1 | VCC, switched 24 V | do not use for motor power |
| 2 | GND | motor supply ground and board ground |
| 3 | CAN1_L | bus CAN_L |
| 4 | CAN1_H | bus CAN_H |

Take only GND, CAN_L and CAN_H from P7. Feed the motors from an external supply.

- Every node shares ground.
- 120 Ω at both ends of the bus. Turn the last motor's termination switch on; leave the others off.
- Do not fit 120 Ω on every motor.
- CAN2 (P8) and CAN3 (extension) are not used by this firmware.

## USB-C

The USB-C port carries USB CDC ACM: ASCII commands in, `$S` telemetry out. It is the port the GUI
opens. The debug probe's USB port is a separate device and must not be selected in the GUI.

## SWD

The SWD 4-pin header is silkscreened with MCU pin names, not SWD signal names:

| Header, top to bottom | MCU pin | Probe signal |
|---|---|---|
| PA13 | SWDIO | SWDIO / TMS |
| PA14 | SWCLK | SWCLK / TCK |
| GND | ground | GND |
| 3V3 | 3.3 V reference | VTREF / VREF |

Use USB or the external supply to power the board. The probe's 3.3 V is a reference only. If
`probe-rs` cannot connect, check common ground and SWDIO/SWCLK, then try
`probe-rs run --connect-under-reset`.

## First power-up

1. Leave the motors unpowered or unloaded.
2. Flash the firmware and open the GUI.
3. Add one motor only, at its real CAN ID and model, target 0.
4. Connect, Apply, then START. Confirm `Age` falls and `TEC`/`REC` stay at 0.
5. Raise the target in small steps.

The firmware sends zeros while stopped and stops on command timeout, lost feedback or host
disconnect, but a wrong model or a wrong CAN ID is still a wiring/configuration error, not something
the firmware can detect for you.
