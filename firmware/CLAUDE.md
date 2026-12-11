# Node firmware

Read with the root CLAUDE.md. These rules apply to everything under `firmware/`.

- `firmware.ino`: the node (Seeed XIAO nRF52840 + BNO086). It runs a power
  state machine, logs to QSPI flash and talks BLE. The header comment lists
  the GATT layout, the Status and Time Info bytes and the control commands.
- `state_machine_test/`: a separate test sketch for the state machine.
- Full description: `docs/TECHNICAL_REFERENCE.md` §2 (nodes, BLE protocol,
  flash log, bench checks in §2.8) and §3 (capture folder).

## Rules

- The 20-byte record and the BLE protocol are shared with `tools/`. A change
  here means a matching change there, in the same commit (`firmware-change`
  skill). Keep the header comment and the technical reference up to date.
- Every node advertises a unique name from its MAC, so one build serves every
  board. Don't add per-board constants.
- Offload, gap re-send and time sync are accepted only in IDLE (enforced in
  `handleControl`). Keep those checks: they protect flash reads and writes.
- **Firmware cannot be compiled, flashed or tested on a node from a cloud
  session.** Say so, give the user flashing and bench-check steps, and write
  "untested on hardware" until they confirm a test.
