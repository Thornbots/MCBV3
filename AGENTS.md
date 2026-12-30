# MCBV3

Firmware for a robot that moves and shoots. Read [Constraints](README.md#constraints) before changing
code, and run the [tests](README.md#continuous-integration) after.

- Always pass `robot=`: the default, `engineer`, is not calibrated. Keep it out of CI until it is.
- Warnings are errors: fix the source, not the flags.
- Never edit Taproot or modm copies without keeping their
  [local fixes](README.md#constraints).
- Hosted tests use fake hardware. They prove nothing about board timing, boot or calibration.
