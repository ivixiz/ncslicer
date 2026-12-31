<h1 align="center">
  <img src="viewer/icons/applogo.svg" alt="" width="56" height="56" align="absmiddle">
  NCSlicer
</h1>

<p align="center">
  A Linux resin slicer for Anycubic printers, built with Rust, Qt 6 and OpenGL.
</p>

<p align="center">
  <a href="#build-on-linux">Build</a> ·
  <a href="#first-plate">First plate</a> ·
  <a href="#gallery">Gallery</a> ·
  <a href="#command-line">CLI</a> ·
  <a href="#documentation">Documentation</a>
</p>

[![NCSlicer showing a supported impeller and two gears, with the selected gear highlighted in orange](docs/images/editor.png)](docs/images/editor.png)

NCSlicer turns 3D models into **PWSZ** print jobs. Arrange parts on the plate,
edit individual supports and inspect the sliced layers before sending a job
to a printer. Save the editable plate as **PWSCENE** to continue later.

The desktop editor and the `anycubicstudio` command line share a native Rust
engine. Local slicing works without a Cloud account, Wine or Photon Workshop
DLLs. The default printer profile targets the **Photon Mono M7 Pro**.

## Build on Linux

You need Rust with Edition 2024 support, a C++17 compiler, CMake 3.21+,
Qt 6 Widgets, OpenGL and OpenGLWidgets, the Qt SVG plugin and a desktop
OpenGL 3.3 driver.

```bash
git clone https://github.com/ivixiz/anycubicstudio.git
cd anycubicstudio
cargo build --release --locked
cmake -S viewer -B viewer/build -DCMAKE_BUILD_TYPE=Release
cmake --build viewer/build --parallel
./target/release/NCSlicer docs/examples/pinion.stl
```

The last command opens the [sample gear](docs/examples/pinion.stl). To start
with an empty plate, run `./target/release/NCSlicer` without arguments.
For CLI-only use, the Cargo build is enough.

| Input | Requirements |
| --- | --- |
| STL, 3MF, PWSCENE and PWSZ | Built in |
| STEP, STP, IGES and IGS | Open CASCADE with data exchange libraries, or Gmsh on `PATH` |
| Gerber and Excellon drill files | Built in |
| SVG exposure masks | librsvg and Cairo development files available through `pkg-config` at build time |

See the [build requirements](docs/compatibility.md#requirements) for optional SDK paths.

## First plate

1. **Orient the part.** Select the gear and open **Settings → Transform**.
   To reproduce the grid below, rotate it **21° around X** and move it to
   **X = −66 mm** and **Y = −33 mm** on the default M7 Pro plate.
2. **Add supports.** In **Support**, choose Light, Medium or Heavy and click
   **Generate support**. Use **Manual Support Editing** to adjust contacts.
3. **Make a batch.** In **Transform → Linear Pattern**, set both offsets to
   **33 mm**, then set **Instance number X** to **5** and **Y** to **3**.
   This gives the source and 14 linked copies. The editor adds complete rows
   and columns that fit on the plate. Check the gaps between rafts.
4. **Save and inspect.** Use **File → Save project** for the editable
   `.pwscene`. Check the printer and resin settings in **Print Zone**, click
   **Slice** to write a local `.pwsz`, then use **Layers** to inspect the result.

**Layers → Opacity** controls models and supports separately. Set both to
**100%** for the solid view shown below.

## Gallery

| [Linear Pattern](docs/desktop.md#linear-pattern) | [Manual Support Editing](docs/supports.md#manual-support-editing) |
| :---: | :---: |
| [![Fifteen supported gears in a five by three grid](docs/images/linear-pattern.png)](docs/images/linear-pattern.png) | [![Editing contacts on an inclined impeller](docs/images/manual-supports.png)](docs/images/manual-supports.png) |
| **[Section View](docs/desktop.md#camera-and-section-view)** | **[PWSZ layer preview](docs/slicing.md)** |
| [![A lattice shade and a cut through the wall of a second shade](docs/images/section-view.png)](docs/images/section-view.png) | [![Layer 144 showing the impeller blades and shaft opening](docs/images/layers.png)](docs/images/layers.png) |
| **[Gerber and Excellon](docs/pcb.md#example-board)** | **[Sliced PCB mask](docs/pcb.md#pcb-workflow-in-the-gui)** |
| [![Gerber outlines with drill holes on a round board](docs/images/gerber.png)](docs/images/gerber.png) | [![The same board as a single exposure layer with clear drill holes](docs/images/pcb-mask.png)](docs/images/pcb-mask.png) |

Select a screenshot to open it at full resolution. The examples demonstrate
the editor. Review support and drainage warnings before printing.

## Command line

Run these commands from the repository root to slice the sample locally
and read the resulting job metadata.

```bash
./target/release/anycubicstudio slice docs/examples/pinion.stl target/pinion.pwsz --supports none
./target/release/anycubicstudio pwsz target/pinion.pwsz
```

With the default 0.05 mm layer height, the sample produces **137 layers**
and three embedded previews. Open the job with
`./target/release/NCSlicer target/pinion.pwsz` to browse the layers.

## Documentation

| Guide | Topics |
| --- | --- |
| [Desktop editor](docs/desktop.md) | Import, part selection, transforms, layout, hollowing, holes and camera controls |
| [Supports and Workshop projects](docs/supports.md) | Contact editing, presets, linked copies and PWSCENE import |
| [Slicing and APIs](docs/slicing.md) | [CLI options](docs/slicing.md#slicer-cli-options), JSON projects, Rust library and [C interface](include/anycubic_slicer.h) |
| [PCB artwork](docs/pcb.md) | Gerber, Excellon and SVG masks, polarity and alignment |
| [Printer connections](docs/printers.md) | Browser login, Anycubic Cloud, LAN discovery and print controls |
| [Compatibility](docs/compatibility.md) | Tested hardware, build dependencies and known limitations |

For implementation details, see the [PWSZ and PWSCENE format notes](SLICER.md),
[printer protocol](PROTOCOL.md) and [support comparisons with Photon Workshop](docs/workshop-support-audit.md).

> [!WARNING]
> **Run** can upload a job and start physical printer motion. **Slice** only
> prepares a local file. Even a single-layer PCB job with zero lift can
> trigger Z homing. Read the [PCB precautions](docs/pcb.md) before using a printer for exposure.

NCSlicer is an independent project with no affiliation to Anycubic. Native
support placement and branching can differ from Photon Workshop.
