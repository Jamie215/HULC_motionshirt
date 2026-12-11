---
name: analysis-change
description: Change the offline analysis under tools/ (alignment, montage, segment calibration, metrics, block check OK/UNUSABLE, review page, analyze_session) in any way that could move a number, a verdict or a detected event. Use before editing those modules, so the before/after regression comparison is captured.
---

# Change the analysis, with a before/after regression run

The regression library (`tools/regress.py`, cases in `tools/regress_cases/`)
replays real recordings and checks the analysis still finds the same freeze,
session end, verdict and plausible ranges that people checked by hand.
`python hulc-ms.py regress --help` explains the case format.

## 1. Baseline before you change anything

```bash
python hulc-ms.py selftest
python hulc-ms.py regress run --data <folder> -v
```

Save the output (for example to the scratchpad) so you can compare after.

**Recordings are not in the repo.** Without `--data` (or `$HULC_REGRESS_DATA`)
every case is SKIPPED and the command still exits 0. "0 passed, N skipped"
means **not run**, never a pass. If you don't have the data:
- say so plainly
- still run `selftest`
- ask the user to run the regress command on the lab machine before and after,
  and give them the exact commands

## 2. Make the change

- Keep each tool's own `selftest` passing, and add a selftest case for the new
  behaviour where you can (synthetic data only).
- Output locations go through `tools/hulc_paths.py`. Don't hard-code paths.
- If the change touches the `.bin` record layout, use the `firmware-change`
  skill instead: that format is a contract with the firmware.

## 3. Run again and compare

Run the same two commands. Report:
- each case: pass/fail before vs after
- any number that moved (freeze start, session end, ranges), with old → new
- whether an expectation in a case file needs updating. Only change an
  expectation if the user agrees the new result is more correct. Explain why
  in the commit body.

## Privacy

Never commit recordings or per-session outputs (`.bin`, `aligned.csv`, session
`.json`, generated `.html`). Subjects are IDs (`S01`), never names.
