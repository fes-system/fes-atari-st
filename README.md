# fes-atari-st

The Atari ST core family for [FES](https://github.com/fes-system/fes): one
core, `fes.atari-st`, a 520ST for the DE10-Nano and the DE25-Nano.
[The core's README](cores/fes-atari-st/README.md) describes the machine.

| Directory | Contents |
| --- | --- |
| `cores/fes-atari-st` | The machine, its tests and its open-source toolchain build |
| `boards/de25nano/atari-st` | The DE25-Nano layer and its HDMI+PR shell persona |
| `boards/de25nano/producers` | The DE25 package producer |
| `scripts`, `tests` | Build, simulation, diagnostic and test scripts |
| `fes` | What fes needs to build and test this family (`core.toml`, `core.mk`) |

This is a native core family repository, cut from fes-system/fes with its
history. Its layout, its `fes/core.toml` contract and how fes builds it are
described in
[native core family repositories](https://github.com/fes-system/fes/blob/main/docs/native-core-repos.md).
The 68000 is shared with other cores and stays in fes, in
[`cores/fes-common/rtl/m68000`](https://github.com/fes-system/fes/tree/main/sources/misteross/cores/fes-common/rtl/m68000).

No Atari ROM is part of this repository or a package: the kit links the
selected firmware in when a core is downloaded. The simulations fetch EmuTOS.

An Atari STE is queued and has no code yet.

Licence: GPL-3.0-or-later, the same as fes ([LICENSE](LICENSE)). The YM2149
volume table keeps its own notice, in `cores/fes-atari-st/data`.
