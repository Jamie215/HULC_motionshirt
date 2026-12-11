---
name: firmware-change
description: Change the node firmware (firmware/firmware.ino), its BLE characteristics or commands, or the capture-folder format (.bin 20-byte records, .seg.json header, montage.json). Use for any edit to a .ino file or to code that reads or writes those files.
---

# Change the firmware or the capture-folder format

Firmware can't be compiled, flashed or tested on a node from a cloud session.
Say so clearly, and give the user the steps to do it.

## 1. Find every place the format lives

The capture-folder format is the contract between firmware and tools
(CLAUDE.md, Rules). The 20-byte little-endian record (`uint32 t_ms` +
4 × `float32` quaternion) appears in:
- `firmware/firmware.ino` (format comment near the top, `writeLogRecord()`)
- `tools/reconcile_nodes.py` (`RECORD`, `RECORD_SIZE`)
- `tools/multinode_test.py` (`RECORD_SIZE`, BLE offload)
- `tools/validate_capture.py` (imports `RECORD_SIZE` from reconcile_nodes)
- `tools/analyze_session.py` (synthetic `.bin` writer used by selftests)
- README.md and `docs/TECHNICAL_REFERENCE.md` where they describe the format

Change them all in one commit. Search for `Iffff`, `RECORD_SIZE` and `20-byte`
to make sure nothing is missed. BLE commands and characteristics live in
`firmware.ino` and `tools/multinode_test.py`. Change those together too.

Prefer additions that keep old captures readable. If old captures can't be
read any more, say so and update `validate_capture.py` to explain the error.

## 2. Test what can be tested here

```bash
python hulc-ms.py selftest
```

`firmware/state_machine_test/` is a separate sketch for the state machine. It
also needs a board.

## 3. Tell the user how to flash and check

Start from `docs/TECHNICAL_REFERENCE.md` §2.8 (bench checks) and update it if
the change affects it. Then tell the user, in plain steps:
1. Which nodes need reflashing. Usually all of them, so every node in a capture
   runs the same version.
2. How to flash: open `firmware/firmware.ino` in the Arduino IDE (Seeed
   nRF52840 mbed core, ArduinoBLE, SparkFun BNO08x), choose the port, Upload.
3. A bench check:
   - `python hulc-ms.py nodes check --count <n>`, then a short recording
   - offload with `python hulc-ms.py nodes offload` (see `--help` for options)
   - `python hulc-ms.py validate --capture-dir <capture folder>`
   - run the analysis on it
4. What "good" looks like for this change, and what to send back if it
   doesn't work.

In the summary and PR, write **"untested on hardware"** unless the user has
confirmed a bench test.
