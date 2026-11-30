# Source of these files

| Item | Value |
|---|---|
| Sweep suite | `dev-sweep` version 1 of precision-landing-lab (100 registered seeds, all flown) |
| Suite file SHA-256 | `999ffcb7788a329b9d76b666ba93abb87bdb0ed101035dd78c83476834189d39` |
| Harness | https://github.com/CollinCraig/precision-landing-lab at commit `6a719f9c9966f20082f8ef0eebe6bdb8cf0e303a` (clean checkout) |
| Controller | `lua/prec_land_fsm.lua`, SHA-256 `d6aad1efa4082854c13b78ddd6f372e1826228b8ace92ba83319ef7e84f4e062` (the only script loaded) |
| Simulator | ArduPilot SITL, Copter 4.7.2 (`fb77356`), local build, no container |
| Evidence level | `equipment-check` (WSL2 development computer) |
| Run date | 2026-11-29 (local date; the sweep ended after midnight UTC) |

The six files are the output of the harness's plot command (`python3 -m lab.sweep_plot`) for that sweep. They were checked for local paths, host names, addresses and keys before they were copied. None were found, so nothing was changed: each file is byte-identical to the harness output. The two SVG files keep the metadata that Matplotlib writes (creation time and Matplotlib version).

`summary.md` refers to `docs/sweep.md`. That file is in precision-landing-lab.

## SHA-256 of each file

| File | SHA-256 |
|---|---|
| `touchdown-dispersion.png` | `6c7b77e72291feb0f10bc35c9e85ad9081fa676a1a104159dbe95506da3742ef` |
| `touchdown-dispersion.svg` | `760f1ce19d1bb8cf0e7d4ffdaa3f6ec701982de4b94fcd905c52349d9b820161` |
| `failure-taxonomy.png` | `c501c2c6aaf1aefd08df282e00a51352a297a8949e5df94931eef81da2e2c876` |
| `failure-taxonomy.svg` | `3e65ed7b32865955ff9e69b1f0b598e795e872bf7559f248ca2683b9a1bfb128` |
| `summary.md` | `5448257c762876381ff54d0f03c6a60c7524897c69d042d158f06a48022d8ab6` |
| `runs.csv` | `c484a66c2dd38d9c2eef30efbfa176a0a5b8b8d9b46d0d81438f6d104c69f908` |
