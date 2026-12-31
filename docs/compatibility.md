# Compatibility and project structure

[← NCSlicer](../README.md) · [Status](#current-status) · [Dependencies](#requirements) · [Source tree](#project-structure) · [Limitations](#known-limitations)

## Current Status

| Feature                              | Status                                                                                    |
| ------------------------------------ | ----------------------------------------------------------------------------------------- |
| Retrieve Cloud printer list          | Tested on M7 Pro                                                                          |
| Read Cloud files and projects        | Tested on M7 Pro                                                                          |
| Upload and Cloud parsing of `.pwsz`  | Tested on M7 Pro                                                                          |
| Start Cloud print, `order_id = 1`    | Tested on M7 Pro                                                                          |
| Cancel Cloud print, `order_id = 4`   | Tested on M7 Pro                                                                          |
| Pause/resume, `order_id = 2/3`       | Confirmed from Workshop code and an external implementation; not sent to the test printer |
| Automatic active-project resolution  | Fail-closed: requires exactly one known active project                                     |
| LAN SSDP/bootstrap/MQTT              | Implemented based on Workshop 4.1.8; test M7 Pro did not advertise the LAN API            |
| Standalone browser-based OAuth login | Implemented with Workshop's browser authorization-code flow; passwords are never accepted by this program |
| STL and 3MF slicing                  | Core plus Production Extension/external `.model` parts used by Bambu Studio and OrcaSlicer |
| STEP/STP/IGES slicing                | Native OpenCascade B-Rep healing/adaptive tessellation; Gmsh fallback; tested with `example.step` and `test/test.step` |
| Automatic/manual supports            | Editable Light, Medium and Heavy profiles. Native generation still differs in placement and branching. [Windows layer comparison](workshop-support-audit.md) |
| Interactive supports                 | Background calculation with cancellation and per-object cache; focused mini-preview retained |
| Workshop reference inspection        | Original factory parameters and PWSCENE support graphs/meshes readable locally; exact generator port is unfinished |
| PWSZ rendered previews               | Three real software-rendered views: 224×168, 336×252, and 800×600                          |
| Graphical plate editor               | Qt 6/OpenGL multi-model GUI: drag/drop, selection, transform/mirror/layout, supports and M7 Pro build volume |
| GUI slicing and printer workflow     | Unified mesh/SVG/Gerber/DRL scene, PWSZ layer import, background Slice, and contextual Run/Pause/Resume and Abort controls |
| Gerber + Excellon PCB exposure       | Native M7-resolution composition, exact LCD preview and Cloud-parseable one-layer PWSZ; a normal start was observed to move Z |
| SVG exposure masks                   | Full librsvg rendering; transparent and white pixels are off, every other visible RGB/ARGB colour is UV-on |
| Built-in LCD service exposure        | Order 301/302 and firmware patterns 1/2/4 implemented; cannot display a caller-provided Gerber bitmap |
| `libanycubicstudio.so` C ABI         | Builds and exports configuration, slicing, and explicit manual-support functions           |
| Generated PWSZ compatibility         | Generated PCB PWSZ uploaded and parsed by Anycubic Cloud; normal start reached the printer and was cancelled after observed Z motion |

During a live test, the original `example.pwsz` was uploaded, parsed by the
Cloud, started, and cancelled after 64 seconds. A newly generated PCB PWSZ was
also accepted by the Cloud. Starting that one-layer file through the normal
print path caused platform/Z preparation despite zero configured lift, so it
was cancelled. The GUI therefore shows a platform-removal warning before Run
starts a PCB-only job.

## Requirements

* Rust with Edition 2024 support and a C++17 toolchain.
* A complete Open CASCADE SDK with STEP and IGES data exchange libraries for
  native CAD input. Set `OPENCASCADE_ROOT` to the SDK prefix. The build also
  checks `/usr`. Gmsh in `PATH` provides fallback CAD import.
* On Linux, `pkg-config`, `librsvg2-dev` and `libcairo2-dev` enable SVG input.
* For the desktop app, CMake 3.21+, Qt 6 Widgets, OpenGL, OpenGLWidgets,
  the SVG icon plugin and an OpenGL 3.3 driver.
* For Cloud, sign in through [browser OAuth](printers.md#cloud-authentication)
  or provide a Workshop account configuration. Check your system clock.
* For LAN discovery, the firmware must advertise `ac:3dprinter:lcd` via SSDP.

Project verification:

```bash
cargo test
cargo clippy --all-targets -- -D warnings
```

## Project Structure

```text
src/
├── lib.rs        public modules
├── cloud.rs      Cloud auth, status, upload, and control
├── discovery.rs  SSDP, /info, and signed bootstrap
├── protocol.rs   structures, signatures, MQTT topics
├── transport.rs  MQTT/TLS transport and report stream
├── printer.rs    high-level LAN Printer
├── commands.rs   confirmed LAN commands
├── upload.rs     direct LAN HTTP upload
├── pwsz.rs       PWSZ metadata and vector-layer parser
├── slicer/
│   ├── mesh.rs          STL/3MF readers, native OCCT/Gmsh CAD import, transforms
│   ├── geometry.rs      plane intersections, contours, layer merging
│   ├── pcb.rs           Gerber/Excellon parsing and unified artwork objects
│   ├── support.rs       automatic/manual branch and pillar supports
│   ├── render.rs        software-rendered PWSZ previews
│   ├── viewer_scene.rs  compact viewer interchange file
│   ├── writer.rs        PWSZ metadata and binary members
│   └── ffi.rs           stable C ABI used by libanycubicstudio.so
├── status.rs     progress and telemetry parsing
└── error.rs      typed errors

viewer/
├── CMakeLists.txt
├── main.cpp         application startup
├── main_window.*    unified scene editor, slicer and Cloud workflow
├── print_view.*     OpenGL model/support/build-volume and layer renderer
└── scene.*          internal `.acv` scene parser and GUI project state

include/
└── anycubic_slicer.h    public C/C++ header
```

Reverse-engineering details, function addresses, and JSON packets are documented in [PROTOCOL.md](../PROTOCOL.md). Slicer format and PWSZ analysis are documented in [SLICER.md](../SLICER.md).

## Known Limitations

* Browser OAuth authorization-code login is implemented, but secure long-term
  token storage currently relies on the permissions of the selected INI file,
  not an OS keychain.
* The Cloud API is undocumented by the manufacturer and may change.
* Cloud pause/resume codes have not been live-tested on the current M7 Pro.
* The test M7 Pro did not respond to Workshop SSDP, so Cloud communication was used instead.
* Generated PCB PWSZ files pass local validation and Anycubic Cloud parsing.
  A normal hardware start was accepted, but cancelled when its initial Z
  preparation moved the platform; the photoresist pattern itself has not yet
  been physically validated.
* `cloud-start-pcb` disables every editable preparation flag captured from
  Workshop, but the M7 Pro exposes levelling/platform/resin/residue checks as
  non-editable. No known PWSZ setting suppresses initial firmware homing.
* The motion-free `cloud-exposure-*` path supports only firmware patterns
  1, 2 and 4; the recovered request has no custom bitmap/PWSZ field.
* `calc_layer_volumes.data` has a confirmed container/record layout, but its adaptive M7 grouping algorithm is approximated with four-layer groups.
* Preview members now contain actual model/support renders at the expected 224×168, 336×252, and 800×600 dimensions. Their exact Workshop camera, lighting, and PNG compression are not byte-identical.
* Native branch supports share trunks and use inclined arms; independent
  cylinder/tapered/square modes remain available. Workshop/VoxSDK-identical
  region optimisation, cross-bracing and exact preset topology are not
  implemented.
* Auto layout searches a finite set of placements and rotations. It can fail
  to find a packing even if a different arrangement would fit.
* Hollowing, BCC/FCC infill and hole cutting are available in the
  [desktop editor](desktop.md#hollowing-and-drain-holes). Check the resulting
  walls and holes before slicing. Open or non-manifold input can still fail.
* The built-in 3MF reader handles Core meshes, build items, components, units,
  transforms, and Production Extension `p:path` references to external model
  parts. It rejects unknown required extensions; optional material, texture,
  slicer-configuration, and thumbnail data are not used for monochrome resin
  slicing.
* PWSZ import restores final sliced contours and print metadata, not the
  original editable CAD/mesh objects: Workshop jobs do not contain those
  source models in a form this editor can reconstruct.
* The library does not schedule print jobs and does not replace the printer's hardware safety interlocks.

The project is not affiliated with Anycubic and uses an undocumented protocol. Before publishing or distributing it, check the applicable licenses and terms of service.
