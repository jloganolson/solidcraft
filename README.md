> **Experimental Community Fork (`feat/native-harness`, synced to SolidCraft `v0.75.0`):**
> This independent fork of [`tangency-labs/solidcraft`](https://github.com/tangency-labs/solidcraft) (MIT OR Apache-2.0) experiments with a **Native 3D Wire & Cable Harness Engine** in pure safe Rust (`crates/feature-harness/`, 23 `harness.*` CLI & MCP commands): WireViz bi-directional sync, circle-packed multi-color conductors, peelable PET/loom sheaths, parametric B-Rep clips/clamps & ring lugs, deterministic B-Rep + electrical DRC, dynamic joint-sweep routing, 1:1 printable nailboards, and build guides.
>
> [![Native 3D Wire & Cable Harness Demo](docs/harness_demo.webp)](https://github.com/jloganolson/solidcraft/releases/download/harness-demo-v0.75.0/solidcraft_cadxcore_reel_19s_zknee_lead.mp4)
> <sub>Click preview for full 1080p 30fps MP4 (`solidcraft-cli 0.75.0` native renders: Z-knee 5-loom fold, 15-cable netlist build, live parametric clamp re-routing & hardware swap, coaxial hinge dynamics).</sub>
>
> **Status & Caveats:**
> - **Independent fork (not an upstream PR):** Upstream SolidCraft is building its own `feature-route` / `CableBody` and `craft-plugin` architecture, so this stays a standalone fork rather than competing with upstream's design.
> - **CLI & MCP-first (WIP):** Full headless/CLI/MCP support, no desktop GUI dialogs yet; stricter clamp-envelope & grommet DRC rules are still being tuned across some legacy benchmark fixtures.
> - **Start here:** [`docs/harness.md`](docs/harness.md) · [`examples/harness/`](examples/harness/) · [`benchmarks/harness_bench_25/`](benchmarks/harness_bench_25/) · [`skills/solidcraft-harness/SKILL.md`](skills/solidcraft-harness/SKILL.md).
>
> Per [`LICENSE-BRAND`](LICENSE-BRAND), this fork is an independent derivative project and is not affiliated with or endorsed by Tangency Labs.

<p align="center">
  <img src="assets/icons/app/linux/exports/hicolor/256x256/apps/io.tangencylabs.solidcraft.png" width="96" height="96" alt="SolidCraft" />
</p>

<h1 align="center">SolidCraft</h1>

<p align="center">
  <strong>Open-source parametric 3D CAD for Windows, macOS, Linux and the web.</strong>
</p>

<p align="center">
  <a href="https://solidcraft.io">Website</a> ·
  <a href="https://solidcraft.io/download">Download</a> ·
  <a href="https://solidcraft.io/app">Try it in the browser</a> ·
  <a href="https://docs.solidcraft.io/">Documentation</a> ·
  <a href="https://discord.gg/FtU4NQNVDH">Discord</a>
</p>

<p align="center">
  <a href="https://github.com/tangency-labs/solidcraft/actions/workflows/ci.yml?query=branch%3Amain"><img src="https://github.com/tangency-labs/solidcraft/actions/workflows/ci.yml/badge.svg?branch=main" alt="CI" /></a>
  <a href="https://solidcraft.io/download"><img src="https://img.shields.io/endpoint?url=https://solidcraft.io/badges/downloads.json" alt="Downloads" /></a>
  <a href="#licence"><img src="https://img.shields.io/badge/licence-MIT%20OR%20Apache--2.0-67ac09" alt="Licence: MIT OR Apache-2.0" /></a>
  <a href="https://discord.gg/FtU4NQNVDH"><img src="https://img.shields.io/badge/Discord-join-5865F2?logo=discord&logoColor=white" alt="Discord" /></a>
</p>

![SolidCraft modelling a Raspberry Pi 4 case from an empty design, then one height change in Parameters that rebuilds everything](docs/screenshots/demo.gif)

## Download

- **Windows:** the [installer](https://github.com/tangency-labs/solidcraft/releases/latest/download/solidcraft-windows-x64.msi).
- **macOS:** [Apple silicon](https://github.com/tangency-labs/solidcraft/releases/latest/download/solidcraft-macos-aarch64.dmg) or [Intel](https://github.com/tangency-labs/solidcraft/releases/latest/download/solidcraft-macos-x86_64.dmg).
- **Linux:** the [AppImage](https://github.com/tangency-labs/solidcraft/releases/latest/download/solidcraft-linux-x86_64.AppImage), or the [apt repository](https://docs.solidcraft.io/guide/getting-started.html#linux-apt-repository) on Debian and Ubuntu.
- **Web:** [try it in your browser](https://solidcraft.io/app), no install.

Every other package (ARM64, Snap, Flatpak, .deb, .rpm, portable) is on the [downloads page](docs/downloads.md).

## Features

- **Part modelling:** constrained sketches, extrude, revolve, sweep, loft, fillet, shell, holes, threads and patterns on an editable timeline, driven by parameters.
- **Surfaces:** lofts, boundaries, patches, blends, trim, stitch and thicken, plus freeform Forms.
- **Sheet metal:** flanges, hems, tabs, unfold and refold, flat patterns to DXF.
- **Plastic parts:** bosses, lips and snap fits.
- **Weldments:** frame members from a profile library, gussets, end caps, copes and welds.
- **Assemblies:** joints, gears and cams, motion studies, interference checks, exploded views and a bill of materials.
- **Drawings:** views, sections, dimensions, balloons and title blocks, out to PDF, SVG, PNG or DXF.
- **Files:** STEP, IGES, 3MF, STL, OBJ, SprutCAM OSD, glTF and OpenUSD in and out; FreeCAD and Rhino files in; URDF out for robotics.
- **3D printing:** Send to Slicer in one click.
- **Rendering:** product images with materials, studio lights and HDR environments.
- **AI agents:** a built-in MCP server and an Agent chat panel for the agent or model you choose.
- **Plugins:** add commands, importers and themes, sandboxed in WebAssembly.
- **Scripting:** every action is a command you can script from the CLI or Python.

## For developers

- **Build:** install Rust and run `cargo run --release -p solidcraft`. More in [docs/building.md](docs/building.md).
- **Docs:** the user and developer guide is at [docs.solidcraft.io](https://docs.solidcraft.io/); every command is listed in [docs/features.md](docs/features.md).
- **Agents and MCP:** [docs/mcp.md](docs/mcp.md). Plugins: [docs/plugin-runtime.md](docs/plugin-runtime.md).
- **Contributing:** see [CONTRIBUTING.md](CONTRIBUTING.md); open work is in [GitHub issues](https://github.com/tangency-labs/solidcraft/issues).

## Sponsors

[![CI powered by Blacksmith](docs/sponsors/blacksmith-ci-powered.png)](https://www.blacksmith.sh)

SolidCraft's CI runs on [Blacksmith](https://www.blacksmith.sh), which sponsors its CI minutes.

## Disclaimer

Provided as is, without warranty, liability or indemnity: read [DISCLAIMER.md](DISCLAIMER.md).

## Licence

MIT OR Apache-2.0, at your option ([LICENSE-MIT](LICENSE-MIT), [LICENSE-APACHE](LICENSE-APACHE)).
The SolidCraft name, logo and icon artwork are licensed separately under [LICENSE-BRAND](LICENSE-BRAND);
[ATTRIBUTION.md](ATTRIBUTION.md) lists the licence of every asset file.

SolidCraft is independent and not affiliated with, sponsored by or endorsed by any other CAD vendor.
Other product names are trademarks of their respective owners, named only to describe compatibility
(see [NOTICE](NOTICE)).
