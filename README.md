# anycubicstudio

![Main Window](./assets/preview.png)

Unofficial async Rust library and diagnostic CLI for interacting with Anycubic resin 3D printers. The protocol was reverse-engineered from Anycubic Photon Workshop 4.1.8 and tested on an Anycubic Photon Mono M7 Pro. 

NCSlicer is the Qt desktop application. It uses the `anycubicstudio` CLI and
Rust library for Anycubic slicing and printer integration.

The project supports two independent communication paths:

* **Anycubic Cloud:** printer and file listing, status retrieval, PWSZ upload, print start, pause, resume, and cancellation;
* **Local network:** SSDP discovery, HTTP bootstrap, and MQTT/TLS commands and reports.

> **Warning:** `cloud-start`, `cloud-start-pcb`, `cloud-exposure-start`,
> `cloud-pause`, `cloud-resume`, `cloud-stop`, and MQTT control commands operate
> real hardware. A one-layer file with zero lift does **not** disable the
> firmware's initial Z homing and non-editable checks. Remove the build
> platform before using `cloud-start-pcb` for photoresist work, and protect
> eyes and skin from UV.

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
| Automatic/manual supports            | Editable Light, Medium and Heavy profiles. Native generation still differs in placement and branching. [Windows layer comparison](docs/workshop-support-audit.md) |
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

* Rust with Edition 2024 support;
* for native STEP/STP/IGES input, a complete OpenCascade SDK including Data
  Exchange headers/libraries; set `OPENCASCADE_ROOT` to its prefix. The build
  checks the local SDK under `/home/dima/Documents/Code/C/opencascade`, the
  older `/home/dima/Documents/VSCode/C/opencascade` installation, and `/usr`;
* `gmsh` in `PATH` is the CAD fallback when a complete OpenCascade SDK is not
  available (neither dependency is needed for STL or 3MF);
* on Linux, `librsvg-2.0` and Cairo development files discoverable through
  `pkg-config` enable native SVG mask import. Debian/Ubuntu packages are
  `librsvg2-dev` and `libcairo2-dev`;
* CMake 3.21+, Qt 6 Widgets/OpenGL/OpenGLWidgets, and a working OpenGL 3.3 driver for the optional viewer;
* synchronized system date and time;
* for Cloud mode — at least one successful login through an installed Photon Workshop instance;
* for LAN mode — firmware that advertises `ac:3dprinter:lcd` via SSDP.

Project verification:

```bash
cargo test
cargo clippy --all-targets -- -D warnings
```

## Graphical plate editor and printer control

Build both the Rust engine and the Qt 6 frontend, then start the complete GUI:

```bash
cargo build --release
cmake -S viewer -B viewer/build -DCMAKE_BUILD_TYPE=Release
cmake --build viewer/build --parallel
target/release/anycubicstudio gui
```

**Settings → Transform → Linear Pattern** sits below Scale. Select one 3D
source and set **Instance number X** (columns) and **Instance number Y** (rows).
Both start at 1. A 3 × 2 grid contains the source and five linked copies.
Only complete rows and columns that fit on the plate are added. The fit check
includes supports and rafts when their preview is available.

* **Direction** rotates both grid axes counterclockwise. At 90° columns
  advance along +Y and rows along −X. **Offset X** and **Offset Y** set
  the two grid pitches and default to the source's width and depth.
* **Angle** adds a rotation around Z per step along either axis. At 15°,
  the copy one column and one row from the source turns 30°.
* You can move each instance in XY and rotate it around Z independently.
  Tilt, scaling, Z offset and support generation use the shared source.
  Changing either count preserves manual placements of surviving copies.
  Changing the direction, offsets or angle places the grid again.
* **Break Copy Link** makes the selected copy independent. The grid total
  excludes detached copies. A row or column drops from its counter when
  empty. Copies pasted via Ctrl+V stay outside the pattern. NCSlicer saves
  grid membership, settings and individual placements in PWSCENE and also
  opens older single-row patterns.

Check spacing between neighbouring parts and rafts before printing. The
plate limit does not check for collisions with other objects.
Run `QT_QPA_PLATFORM=offscreen target/release/NCSlicer --smoke-pattern test/test.stl`
to check editing and undo/redo.

**Hollow/Punching** is below Linear Pattern in **Settings → Transform**. Apply creates an
inner shell with optional cavity filtering and BCC or FCC infill. In Punching
mode, click a selected model to cut a round hole and press Esc to leave the
mode. The edited mesh is used for slicing and saved inside the PWSCENE.

Hollow and Punching run in the native Rust backend. The geometry grid uses
the requested accuracy and a bounded number of samples. Imported PWSCENE
supports use the stored contact and routing graph when the saved placement
and support settings still apply.

Objects may also be supplied together at startup:

```bash
target/release/anycubicstudio gui model.stl enclosure.step board-F_Cu.gbr \
  board-PTH.drl mask.svg existing-job.pwsz
```

To verify the complete import path without entering the GUI event loop, use
the viewer's non-interactive regression mode. It runs each real importer and
returns a non-zero status unless every supplied source becomes a scene object:

```bash
QT_QPA_PLATFORM=offscreen target/release/NCSlicer --smoke-import \
  test/test.step test/test.3mf test/test.svg test/testRGB.svg test/test.pwsz
```

Success ends with `Import smoke test passed: 5 object(s).`; Rust importer
errors and the command that caused them are written to the terminal.

The same mode can exercise snapshot history after a real import:

```bash
QT_QPA_PLATFORM=offscreen target/release/NCSlicer --smoke-history test/test.stl
```

It verifies both transform and print-setting Undo/Redo.

The support popup has its own focus/redraw regression check:

```bash
QT_QPA_PLATFORM=offscreen target/release/NCSlicer \
  --smoke-support-preview test/test.stl
```

It exercises the same popup lifecycle used by focus handling, verifies that a
value change produces a valid newly rendered frame, cycles all three brace
patterns, verifies Rust project serialization, and checks the hide path.

The combined imported-PWSZ/model priority and drag acceptance have a separate
order-independent check:

```bash
QT_QPA_PLATFORM=offscreen target/release/NCSlicer \
  --smoke-pwsz-workflow test/test.pwsz test/test.stl
```

`ANYCUBICSTUDIO_CLI=/absolute/path/to/anycubicstudio` can be set when the Qt
executable and Rust executable are installed in different directories. The GUI
never reimplements slicing or Cloud packets in C++: it invokes the Rust
executable directly with `QProcess`, without a command shell. The bottom
`Rust API output` dock shows the exact operation and its result.

`Models on plate`, `Settings`, `Layers`, and `Rust API output` are independent
movable/dockable panels and can be restored from the `View` menu. The default
right column is `Settings/Transform`, then `Models on plate`, then `Layers`; the
left side is left free for the 3D canvas. The diagnostic Rust output is hidden
by default. The workflow toolbar uses only the PNG artwork shipped in
`viewer/icons`, including Import, Auto layout, Move, Rotate, Scale, Slice and
printer controls. The PNG files are embedded into the executable through Qt
RCC, so the icons do not depend on the current working directory after
installation.

Viewer preferences persist through Qt `QSettings`: window/view state, printing
zone, grid-snap state and step, sliced model/support opacity, exposure and
motion values, PCB/support defaults, named custom support presets,
account-config path, printer ID, and built-in LCD-test values. Account tokens remain only in the
selected `global_config.ini`; QSettings stores its path, never its contents.
Imported objects, PWSZ paths and Cloud file IDs are deliberately not restored,
preventing a stale job from being started after reopening.

When the saved account config exists, the viewer performs a read-only
`cloud-status` connection at startup and retains the detected printer ID. This
request is a background `QProcess`: it does not show a modal progress dialog,
block importing/editing, or delay the first usable window. The Cloud panel
shows `Reading…` until the response arrives. `Connect / detect printer` repeats
the same asynchronous operation manually. If no config path has been saved, a
`global_config.ini` in the working/project directory is used as a convenience
fallback.

The `Printer/Cloud` tab always shows a green `Success` or red `Fail` result and
keeps the complete CLI response immediately below it (for example the printer
ID, model, device/ready/printing state, progress and layer fields returned by
Cloud). A successful process with no parseable numeric printer ID is treated as
`Fail`, not as a detected device. Both `id=Some(609126)` and
`id=Some("609126")` forms are accepted.

### Unified scene architecture

All supported inputs follow one pipeline:

```text
source file
  → type-specific importer (CAD/STL/3MF, SVG/Gerber/Excellon, or PWSZ layers)
  → SceneObject { source_type, transform, visibility, supports, pcb }
  → one PreparedScene layer stream
  → ACV sliced preview and PWSZ writer
```

The Qt side owns one `std::vector<SceneObject>` and one `Models on plate`
list—there are no parallel Gerber and mesh collections. The serialized Rust
`SceneProject.objects` array uses the same `model`, `svg`, `gerber`, and `drill`
types. Support fields are consumed only by mesh objects and PCB fields only by
SVG/Gerber/DRL objects. Imported PWSZ jobs are read-only scene objects because
the container has final layers but no editable source mesh.

Gerber and Excellon sources retain one common KiCad coordinate frame before
their independent transforms, so drill alignment is preserved. Their contours
and mesh/support contours are merged into the same final layer stream. Every
SVG has an independent viewport and is centred by its visible, non-white
artwork; it does not participate in or displace the Gerber/DRL KiCad frame.
PCB Z translation chooses its target layer. A PCB-only scene uses its common PCB
exposure value and zero requested lift; a mixed scene uses the global print
profile because one physical LCD layer cannot have two exposure durations.

### Plate workflow

1. Press `Import…`, pass paths on the command line, or drag any mixture of STL,
   mesh-3MF, STEP/STP, IGES/IGS, SVG, Gerber, Excellon DRL, and PWSZ into the window. All
   inputs appear in `Models on plate` and the same 3D scene. CAD uses native
   OpenCascade when available and Gmsh otherwise. `Open Recent` reopens the
   last 12 successfully imported paths. The list persists between sessions.
   When a STEP/STP, IGES/IGS, STL or 3MF file contains disjoint parts, the
   import dialog shows the part count. Choose `One object` (default) to keep
   the model together or `Separate objects` to edit the numbered parts
   independently. `Cancel` skips that file. Separate parts keep their relative
   positions and heights, so check for elevated parts before printing.
   Surfaces that touch or intersect stay together, as do the inner and outer
   walls of a hollow body. Splitting uses the full tessellated mesh and leaves
   the source file unchanged. Saving a PWSCENE embeds the individual meshes.
2. Click an object in the list or directly on its actual triangles/artwork in
   the 3D view. Picking uses a camera ray/triangle test (and the real 2D artwork
   contours), not the object's coarse bounding box. Large meshes are indexed
   in contiguous 256-triangle AABB blocks: screen-space bounds reject blocks,
   while the remaining candidates still use exact ray/triangle or
   triangle/rectangle tests. Thus CAD box semantics remain exact without
   projecting every triangle of a 100 MB STL on every click or release. A
   left-to-right blue rectangle selects any object geometry crossing it; a
   right-to-left green rectangle selects only fully enclosed geometry. The
   rectangle overlay is cleared before committing the selection. Selection in the view and
   `Models on plate` stays synchronized and opens `Transform`. Ctrl/Shift-click
   toggles multi-selection. `Ctrl+A` selects all visible editable 3D models
   from the viewport or list. Press `Delete` to remove the selection.
3. Choose Move, Rotate, or Scale in the toolbar and drag a selected object.
   Dragging is projected through the current camera instead of treating screen
   X/Y as fixed world X/Y. Move snaps to 1 mm by default, Rotate to 15°, and the
   Scale drag remains deliberately coarse. Numeric Scale accepts fractional
   factors from `0.001` with three decimal places and a 0.1 scroll and spin step, so an
   object can be reduced below its imported size. Uniform scaling is enabled
   by default. Editing any scale field applies that factor on all three axes.
   PCB objects use Z rotation and uniform XY scale.
   `Center X/Y` and `Align PCB layers` are in the `Other` section.
   Z rotation moves the existing supports with their model. Export uses
   the same support orientation and applies the rotation before slicing.
   Interactive motion is applied as a per-object OpenGL model matrix, so a
   multi-million-triangle object is not rewritten and re-uploaded on every
   mouse event. Move/Rotate/Scale/Mirror, numeric edits, PCB settings, and PCB
   snapping do not launch a background `Preparing` task. Picking and box
   selection use the same live matrix; Rust consumes the stored absolute
   transforms and rebuilds exact geometry only when `Slice` is pressed. `Grid
   snap` and `Snap step` in `Print & zone` can disable snapping or replace the
   default 1 mm increment; the same step is used by the Move spin boxes.
4. `Auto layout` places the centres of imported objects on non-overlapping
   shelf rows with a 5 mm margin. It refuses the operation if the current
   bounds do not fit the configured plate. It is a deterministic basic layout,
   not yet a polygon nesting optimiser.
5. Configure supports for selected 3D objects on the `Supports` tab. The
   visible editor follows Photon Workshop 4.1.8: one Support script selector
   and the `Anchors`, `Connection`, `Bar`, `Base`, and `Advance` pages. The
   built-in profiles use the print settings from `test/support_script.pwss`.
   Heavy tapers from 2.2 to 1.6 mm and Medium from 2.2 to 1.5 mm.
   The [Charger comparison](docs/workshop-charger.md) covers the original
   Windows generator, native results and legacy scene handling. The former `Workshop-style`, `Prusa
   SLA-style`, structure/shape/distribution and load-analysis GUI controls are
   no longer exposed. Supports are object state: Slice generates them and
   returns the generated geometry to the 3D view. Focusing a support dimension opens a non-activating
   `Support preview` beside and one form row below that editor, leaving its
   label unobscured. It renders one representative support
   between the plate and a translucent hanging surface and updates immediately
   as a value changes; no Rust preparation or slicing process is started. Base,
   trunk, tip, tip/base heights, penetration, radial faceting, pillar shape,
   platform thickness/outset, and the shared branch layout are visualized.
   With cross connection enabled it shows two supports generated by the same
   shape path and the configured crossed braces. Its vertical view is automatically fit to
   the platform and actual clearance, so unused space above the hanging plane
   is minimized. For `branch`, the preview also
   shows the root-zone boundary, the configured number of arms and the capped
   load-dependent shared-trunk diameter. Density is previewed with cheap
   attachment markers; only the one explanatory support (or the identical
   reinforced pair) is rendered completely. Moving focus outside the support
   editors hides the popup. A spin box or combo box accepts mouse-wheel
   changes only while that editor has keyboard focus, preventing accidental
   parameter changes while scrolling the panel.
   Editing after Slice removes only the separate prepared-model,
   sliced-support, and layer GPU tails; the imported editable model and its
   selection index are retained and become visible immediately.
   Import and transform previews intentionally contain neither generated
   supports nor per-layer mesh outlines. Enabling supports starts cached
   background generation, and Slice adds the printable layer outlines.
   Presets use `branch` by default: up to the configured number of nearby
   contacts share one thicker vertical trunk and fan out through thinner arms.
   Automatic contacts at separate Z levels are retained even when they share
   an XY cell. The router tries a direct plate root, then collision-free roots
   only in the contact group's local neighbourhood. Visibility bends may
   provide an XY skeleton, but Z is assigned afterwards so every segment
   obeys `horizontal <= tan(Branch angle) * vertical`; an old constant-Z
   dogleg can therefore never become a 90° support. The same reach value caps
   additional path length over the direct route, preventing a branch behind a
   wall from touring around the whole part. Every accepted segment is then
   checked as a radius-aware capsule against the actual triangles. It never
   creates an unconnected foot on the model: a contact for which no complete
   path to Z=0 is found is omitted.
   Cylinder, tapered, and square supports remain independent pillars; their XY
   packing distance includes the complete base diameter and clearance, so
   neighbouring feet/trunks cannot overlap. Choose `+ Add new preset` at the
   bottom of the Preset list to name and persist the complete current support
   configuration (including manual contacts). Right-click a selected user
   preset and choose `Delete current preset` to remove it; built-in presets
   cannot be deleted. Millimetre editors step by 0.1 mm. Their dynamic ranges
   make `tip <= trunk <= base`, `trunk <= maximum shared trunk <= base`, and
   `minimum height <= maximum height` impossible to violate in the GUI, so
   these mistakes do not appear later as slice-error dialogs. Controls that
   have no effect for the chosen shape are hidden; for example, pillar modes
   do not display branch angle or tree-routing fields.
6. In `Print & zone`, configure the build volume, layer/exposure and lift
   values. The default volume is the recovered Photon Mono M7 Pro profile:
   **223.642 × 126.480 × 230 mm**, 13312 × 5120 pixels. The bed grid and the
   complete three-dimensional volume outline are rendered in the 3D view.
7. The right tabs follow selection. Model-only selection shows Supports;
   PCB-only selection shows PCB settings; mixed selection shows both. Each edit
   is applied only to compatible selected objects.
8. Press `Slice`. The first invocation asks for a PWSZ path; later invocations
   overwrite that same path without another dialog. Rust prepares geometry only
   once and writes both PWSZ and its matching viewer scene from that result.
   Importing a PWSZ makes its own path the output path: if editable models are
   also present, Slice replaces that imported archive with the newly generated
   job instead of asking for another name.
9. There is no separate 2D layer window. After Slice the 3D objects become
   translucent, supports appear, and the selected cyan layer cross-section is
   drawn at its real Z height. UV-on regions are filled at 50% opacity and
   use non-zero winding: real inner contours remain holes while overlapping
   model/support solids stay filled. The model mesh, global support mesh, and
   layer contours are loaded from the exact same prepared scene as the PWSZ.
   The Viewer therefore does not keep drawing the pre-slice import preview
   after Rust applies automatic platform clearance. Prepared geometry is not
   transformed a second time by any individual model matrix. The bottom slider has stable geometry and
   updates only the small layer VBO, keeping dragging responsive. The full-width
   spin box accepts an exact layer number, and the corresponding Z height is
   shown to three decimal places. `Model opacity` and `Supports opacity` in the
   Layers dock become active only while this sliced view exists and
   independently control both meshes; 0% is invisible and 100% is opaque.
   `Esc` or the
   first `Ctrl+Z` exits the overlay without deleting the prepared PWSZ; a
   following `Ctrl+Z` performs normal Undo.
10. Press `Run` to upload the already prepared PWSZ and, after confirmation,
    start it. Run never invokes Slice implicitly. An imported PWSZ remains the
    explicit Run target while existing models are still unsliced; ordinary
    model edits hide its layer overlay but do not silently discard that file.

Camera controls in 3D mode:

| Input | Action |
| --- | --- |
| click object / empty space | exact geometry selection / clear selection |
| Ctrl/Shift + click | toggle multi-selection |
| left drag selected object | active Move/Rotate/Scale gizmo |
| left-to-right drag empty space | crossing box: select every object touching the rectangle |
| right-to-left drag empty space | enclosed box: select only objects fully inside the rectangle |
| middle-button drag (hold wheel) | orbit around the point under the initial cursor, marked by a yellow dot and ring while held |
| Shift + left drag | pan |
| right drag | pan with a slower decrease in sensitivity at high zoom |
| mouse wheel | zoom towards the point under the pointer, down to 0.2 mm from the camera |
| `Fit view` | reset camera |
| `Ctrl+Z` / `Ctrl+Shift+Z` | undo / redo scene and setting changes |

Orbit anchors to the nearest visible model, support or raft under the cursor.
On empty space it uses the plate, then the plane through the camera target.
The marker stays visible even when the model rotates in front of it.
Move is ray-projected onto the plate plane, with a stable
camera-relative fallback at an edge-on view. Rotate uses the cursor angle
around the projected selection centre; Scale uses radial cursor distance.
One complete mouse drag is one Undo step. Consecutive numeric `valueChanged`
events are coalesced into a short history transaction.

`Transform → Z offset` is stored independently for every scene object. `0`
is the Auto sentinel for a model with enabled supports: the GUI immediately
raises it by the same clearance used by Rust, without first dropping it while
the background support cache is rebuilt. Changing Base height, Plate height,
tip/trunk clearance, minimum height, or layer height recalculates that one
stable auto lift. A positive value selects fixed placement: neither live
generation nor final Slice adds another hidden lift. When
several objects are selected, entering one value assigns that exact offset to
all of them without replacing their different X/Y placement, rotation, or
scale; its mouse-wheel/spin-button step is 1 mm (X/Y follow the configurable
grid snap step). Undo restores the previous individual values. It is the same Z
component used by the Rust scene `Transform`, so GUI, JSON projects and the
`--move X,Y,Z` CLI option produce identical geometry.

Outside the slice overlay, models are opaque and depth-tested. In the overlay
their model/support opacity is controlled independently. A value of 100% uses
the normal opaque depth-writing path. A translucent model resolves the nearest
inward-facing shell and then the nearest outer shell with separate depth and
stencil passes. Cavities and contact penetration therefore remain visible
without blending every internal/coincident triangle into a noisy surface.
Supports are composed before the model: a support in front remains blue,
whereas an outer model wall in front correctly attenuates it. The model depth
is never cleared between these passes, fixing the case where changing model
transparency from 0% to 1% made all supports visible on top.
Layer contours are antialiased OpenGL lines derived from native LCD pixels;
contour simplification changes vector complexity, not the physical pixel grid.

Any geometry, support, printing-zone, or exposure change invalidates the
previous PWSZ and Cloud file ID and disables Run. This makes a stale file
impossible to start without an explicit new Slice.
Sliced objects remain selectable and movable: the first transform immediately
removes the slice overlay and generated-support preview, invalidates the stale
PWSZ, and returns to the normal editable 3D view. Press `Slice` again after the
new placement is final.

### GUI Cloud workflow

On `Printer/Cloud`, select Photon Workshop's `global_config.ini` and enter the
numeric Cloud printer ID returned by `cloud-status`. You may set
`ANYCUBIC_CONFIG` to prefill the configuration path. The file path is logged,
but its token contents are never displayed by the GUI.

The GUI workflow is deliberately explicit:

| GUI action | Rust command | Effect |
| --- | --- | --- |
| `Slice…` | `anycubic_live_slice` | Prepare a local PWSZ and 3D layer overlay in the background, reusing ready supports |
| `Run…` | `cloud-upload` → `cloud-start` or `cloud-start-pcb` | Upload the existing prepared PWSZ and start after confirmation; never re-slice |
| `Pause` / `Resume` | `cloud-pause-project` / `cloud-resume-project` | The Run button changes to the control appropriate for the selected printer's active project |
| `Abort` | Cancel local Slice, `cloud-stop-project` for a print | Cancel background slicing immediately. Confirm **Yes** or **No** before aborting an active print |
| `Run built-in LCD test…` / `STOP LCD test` | `cloud-exposure-start` / `cloud-exposure-stop` | Motion-free firmware test pattern; not the imported Gerber image |
| `Printer status` | `cloud-status-detail <CONFIG>` | Read-only Cloud state |

`Printing / Cloud` also contains the Workshop print-function checkboxes used
for a normal resin job. Their values are saved with the other GUI settings and
are shown again in the final confirmation before `START_PRINT` is sent.
Failure detection and light-off compensation default to enabled, matching the
M7 Pro manual; the remaining functions default to disabled. Hover any checkbox
or its text to see what the function does, its exact Workshop field, and its
availability for the detected printer. The complete tab is vertically
scrollable when its dock is shorter than the content.

`Connect / detect printer` fills the detected-printer selector from every
printer returned by the account. Selecting an entry switches the Printer ID
and its capability profile; the M7 Pro is therefore one supported profile, not
a global assumption or the only printer the GUI can address. Unknown models
use a generic, explicitly unverified profile so another printer can still be
selected without pretending that its feature set has been reverse-engineered.

| GUI option | Cloud `task_settings` field |
| --- | --- |
| Preprint heating | `resinHeat` |
| Automatic resin feed | `resinAutoLoad` |
| Resin stirring (1–60 min) | `stir_settings.stirTime` |
| Intelligent release | `dynamicRelease` |
| Failure detection | `failDetection` |
| Light-off compensation | `offLightCompensation` |
| Smart speed | `smartSpeed` |
| Automatic resin top-up | `autoTop` |
| Platform offset compensation | `platformOffsetComp` |
| Camera timelapse | `camera_timelapse` |
| AI camera detection | `ai_detect` |

The flat editable-key list is recovered from `FUN_1800dede0 @ 0x1800dede0` in
`accloud.c`. The recovered/captured start-task serializer additionally
confirms `resinAutoLoad` and the nested `stir_settings.stirTime` object.
Availability still depends on the connected printer and firmware. Levelling,
platform, resin-presence and residue checks are intentionally not exposed as
checkboxes because the M7 Pro Cloud status marks them non-editable.

The captured Photon Mono M7 Pro metadata exposes only `resinHeat`,
`resinAutoLoad`, `dynamicRelease`, `failDetection`, `offLightCompensation` and
`autoTop` as editable. For that detected model, resin stirring, smart speed,
platform-offset compensation, camera timelapse and AI camera detection remain
visible for discoverability but are greyed out, cleared, and always serialized
as disabled.

The GUI extracts `CLOUD_FILE_ID` from the successful upload response, so no
file, G-code or project ID is copied manually. The upload happens before the
final start confirmation; cancelling that confirmation leaves an uploaded
Cloud file but does not send a start command. Viewer polls the selected printer
with `cloud-print-session` and enables the next print action after observing the
state change. Pause, Resume and Abort use the project ID from that status check.
The Cloud project `pause` flag is separate from `print_status`.
[Anycubic Cloud API project model](https://github.com/Nino6689/anycubic-cloud-api/blob/f41ab06c5530a4bdc0a05dbdeaa45b60fc6ce7a8/src/anycubic_cloud_api/data_models/project.py#L980)

The Slice progress window is non-modal. Closing it or using Abort cancels the
local slice and preserves any previous PWSZ at the output path. Editing the
scene during slicing marks the result outdated and leaves the previous PWSZ in
place. For local-only PWSZ
creation without upload/start, press Slice and stop there, or use the explicit
`slice`, `project-slice`, or `pcb-slice` CLI command. Manual support contacts
are still coordinate-based. Branch/tree supports are a native approximation
derived from the recovered Workshop controls, not byte-for-byte VoxSDK
tree-support parity.

## PCB photoresist exposure from KiCad Gerber and drill files

The Rust engine can compose one or more RS-274X Gerber files with one or more
Excellon drill files at the native **13312 × 5120** LCD resolution of the
Photon Mono M7 Pro. It then traces the final raster back into the vector
`pwszImg` representation and creates a normal PWSZ with exactly one layer. The
default layer/bottom exposure is **60 seconds** and the default configured lift
is zero.

This is intentionally implemented as a one-layer print job. It is **not** a
direct `UV on with this bitmap for N seconds` firmware command. A live test on
the M7 Pro showed that the normal print-start sequence moves/prepares Z even
when the PWSZ says zero lift. Layer thickness and lift settings only describe
layer motion; they do not suppress initial homing. The 60-second value is only
a starting example, not a calibrated recommendation for a particular resist,
film stack, transparency, LCD or UV intensity.

`cloud-start-pcb` uses a dedicated start profile recovered from Photon
Workshop's own request. It sets the following editable task options to zero:

```json
{
  "autoTop": 0,
  "dynamicRelease": 0,
  "failDetection": 0,
  "offLightCompensation": 0,
  "platformOffsetComp": 0,
  "smartSpeed": 0,
  "resinAutoLoad": 0,
  "resinHeat": 0,
  "camera_timelapse": 0,
  "ai_detect": 0,
  "stir_settings": {"stirTime": 0}
}
```

This disables automatic feed, preprint heating, stirring, end-of-print
auto-top, intelligent release, failure detection and off-light compensation
for that job. The printer reports `levelling`, `platform`, `resin`, and
`residual` as supported but `editable = 0`; omitting or falsifying those fields
cannot be claimed to disable them. The program therefore does not provide a
"no motion" promise for arbitrary Gerber PWSZ jobs.

### Coordinate composition and polarity

Gerber and DRL inputs from the same KiCad board are transformed as one group.
Their original board coordinates are preserved, so drill hits overlay their
pads directly; there is no independent centring or unreliable bounding-box
matching. The combined group is centred on the LCD by default. Rotation,
scale, mirror and XY offset are subsequently applied to the whole group.

The default composition rules are:

* dark Gerber primitives become UV-on LCD pixels;
* clear Gerber polarity removes pixels inside that Gerber layer;
* multiple Gerber files are OR-composited after each file's own dark/clear
  operations have been evaluated;
* `--drill-mode clear` removes Excellon hole/slot diameters, retaining visible
  alignment/drill centres in pads;
* `--invert` inverts only the transformed artwork rectangle, optionally
  enlarged with `--invert-margin`; it never turns the entire unused LCD on.

For negative dry-film resist, exposing the KiCad copper features is commonly
the useful starting polarity. Positive resist commonly needs the inverse, but
process chemistry and artwork orientation differ: always verify with a small
coupon. `--mirror-x`/`--mirror-y` are intended for contact-side orientation;
do not assume which one is correct without looking at text or an asymmetric
fiducial in the exact LCD preview.

Direct Rust CLI use enables X mirroring automatically when any Gerber filename
contains `F_Cu`, `F_Mask`, `F_Paste`, or `F_Silkscreen` (case-insensitive;
punctuation variants such as `F.Cu` are accepted). The whole Gerber+DRL group
is mirrored together, preserving drill alignment. Use
`--no-auto-mirror-front` or `--no-mirror-layers` to override this after
inspecting the preview. Back-side and unrelated filenames are not mirrored
automatically.

The parser currently covers the constructs used by ordinary KiCad plots:
metric/inch units, fixed coordinate formats, absolute/incremental coordinates,
circle/rectangle/obround/polygon apertures, common aperture macros, flashes,
linear and circular interpolation, regions, dark/clear polarity, Excellon
tools, drill hits, routes and `G85` slots. Exotic vendor aperture macros,
step-and-repeat and attributes that affect geometry still require a sample and
parser verification. Parser warnings are printed; they must not be ignored for
a production mask.

### PCB CLI workflow

Generate an exact viewer scene first, then create and inspect the one-layer
PWSZ:

```bash
target/release/anycubicstudio pcb-viewer-scene \
  board-F_Cu.gbr board.acv \
  --drill board-PTH.drl \
  --exposure 60 --drill-mode clear

target/release/NCSlicer board.acv

target/release/anycubicstudio pcb-slice \
  board-F_Cu.gbr board-photoresist.pwsz \
  --drill board-PTH.drl \
  --exposure 60 --drill-mode clear

target/release/anycubicstudio pwsz board-photoresist.pwsz
unzip -t board-photoresist.pwsz
```

Additional layers and drill files are repeatable:

```bash
target/release/anycubicstudio pcb-slice \
  board-F_Cu.gbr board.pwsz \
  --gerber board-F_Mask.gbr \
  --drill board-PTH.drl --drill board-NPTH.drl
```

The checked-in `test/pcb_demo-F_Cu.gbr` and
`test/pcb_demo-PTH.drl` form a small deterministic fixture. For example:

```bash
target/release/anycubicstudio pcb-slice \
  test/pcb_demo-F_Cu.gbr test/pcb_demo.pwsz \
  --drill test/pcb_demo-PTH.drl --exposure 60
```

The path was also exercised with the supplied KiCad 10.99
`DCDrillController-F_Cu.gbr`, `DCDrillController-PTH.drl`, and an empty but
valid `DCDrillController-NPTH.drl`. It produced one 60 s layer with 89
contours/19,252 vector segments and 2,172,412 UV-on pixels. The archive reader
confirmed 13312×5120, one `layer_0.pwszImg`, three previews, zero requested
lift and the expected 60 s exposure. This validates parsing and PWSZ structure,
not yet the physical photoresist exposure.

`pcb-default-config output.json` writes a complete editable
`PcbExposureConfig`. `--config` is applied when encountered and following
options override it; `--save-config` writes the final effective settings.

| PCB option | Meaning and default |
| --- | --- |
| `--gerber FILE` | Add another Gerber file; repeatable. The first Gerber is the required positional input. |
| `--drill FILE` | Add an Excellon drill/slot file; repeatable. |
| `--exposure SEC` | Exposure of the only layer; default 60 s. |
| `--drill-mode clear\|expose\|ignore` | Subtract, add, or parse without rendering drill geometry; default `clear`. |
| `--invert` / `--no-invert` | Invert/not invert the bounded artwork rectangle; default off. |
| `--invert-margin MM` | Expand the bounded inverse region; default 0. |
| `--mirror-x`, `--mirror-y` | Mirror the complete Gerber+DRL group. |
| `--auto-mirror-front`, `--no-auto-mirror-front` | Enable/disable filename-based front-layer X mirroring; enabled by default. |
| `--mirror-layers`, `--no-mirror-layers` | Explicitly enable/disable transfer-side X mirroring; disabling also suppresses the filename default. |
| `--rotate DEG` | Rotate the complete group around its source centre. |
| `--scale FACTOR` | Uniform scale; default 1.0. |
| `--move X,Y` | Offset from the LCD centre in millimetres. |
| `--simplify MM` | Pixel-boundary contour simplification tolerance; default 0.012 mm. Increase only if a complex job exceeds the printer's segment limit. |
| `--layer-height MM` | Synthetic single-layer thickness stored in the print profile; default 0.05 mm. |
| `--lift-height MM` | Requested post-layer lift; default 0 mm. This does not suppress firmware homing. |
| `--lift-speed MM_S` | Motion value stored in the generated profile; default 6 mm/s. |
| `--build-volume X,Y,Z` | Override the machine area; resolution remains the M7 Pro profile. |
| `--config FILE`, `--save-config FILE` | Load or save complete JSON configuration. |

### PCB workflow in the GUI

Use the same top `Import…` action as for STEP/STL/3MF, or drag KiCad `.gbr` and
`.drl` files into the window. Every source becomes an independently selectable
row in `Models on plate`; its physical contour is also visible and pickable in
the 3D view. Move, Z rotation, uniform XY scale, X/Y mirror, multi-selection,
layout and `Delete` use the common scene controls.

When only Gerber/DRL-compatible objects are selected, the PCB tab exposes
exposure, polarity, invert margin and contour simplification. The old GUI
`Drill pixels` selector is retained read-only and marked deprecated; existing
projects/CLI values remain accepted. `Invert inside artwork bounds` now applies
to DRL objects too: the drill raster is inverted inside its transformed bounds
plus the configured margin before it is exposed or subtracted.
The common Transform tab owns mirror, rotate and move. Importing a filename
containing `F_Cu`, `F_Mask`, `F_Paste`, or `F_Silkscreen` makes the effective X
mirror active automatically for the complete Gerber/DRL alignment group;
editing a mirror checkbox turns that into an explicit per-object transform.
The choice is stored with the scene object.

Every PCB object's 3D preview is exported separately for selection, but uses
the complete PCB set to calculate the common KiCad source centre. Therefore
the pre-slice Gerber and drill display uses the same coordinates as final
slicing. `Align PCB layers` uses the layer at the lowest Z in the group as its
reference. It copies that layer's translation, Z rotation, uniform XY scale
and effective mirror, then regenerates the layer previews in the shared PCB
coordinate frame. With one PCB layer selected, the group is all visible PCB
layers.

Press `Slice` to compose the exact UV layer. The viewer overlays its cyan
cross-section at the real Z height over translucent 3D objects. Press `Run`
only after that preview has been checked. It uploads this already prepared PWSZ and uses the
guarded PCB start path for a PCB-only scene; there is no separate PCB start or
preview workflow. Printer status, pause, resume and safe active-project stop
use the same Rust Cloud API as resin jobs.

Before an actual exposure:

1. inspect the complete layer for scale, polarity, clipped geometry, holes and
   mirror direction;
2. validate the PWSZ locally; `Slice` never uploads or starts it;
3. read printer status and require idle state;
4. remove the build platform before starting an arbitrary Gerber PWSZ, verify
   all remaining clearance, close the UV cover and prevent direct eye/skin
   exposure;
5. begin with a short calibration coupon, not a 60-second full board;
6. keep `cloud-stop <CONFIG> <PRINTER_ID>` ready and verify idle status after
   cancellation.

The separate built-in LCD service command has no print/Z fields and uses
firmware patterns 1, 2 or 4. It is useful for checking the screen without
platform motion, but the recovered protocol contains no filename, PWSZ or
bitmap field, so it cannot expose the imported Gerber artwork.

### Why RERF is not a no-motion custom LCD path

Photon Workshop's `Calibration Exposure`/RERF mode was checked separately
because firmware 4.0.8.6 advertises expanded 4/6/8-partition calibration.
The recovered implementation confirms that it is a specialised **sliced print
job**, not a service-screen bitmap upload:

* `FUN_1802cd2c0 @ 0x1802cd2c0` stores the partition count and
  `FUN_1802cdb30 @ 0x1802cdb30` stores the per-partition exposure-time array;
* `FUN_1802c96b0 @ 0x1802c96b0` prepares the RERF models and invokes
  `runSliceTask`;
* `FUN_1802cce60 @ 0x1802cce60` and
  `FUN_1802cd050 @ 0x1802cd050` invoke `saveSlicedFile` and
  `saveSlicedFileToTempFile` respectively;
* `lcd_func::Func_Rerf::ToJsonString @ 0x18002460e` serialises
  `rerf_function` metadata containing `enable`, `model_type`, `model_name`,
  `partition_num`, and `partition_exposure_array` into the sliced-file path.

This agrees with Anycubic's
[4.0.8.6 firmware notes](https://wiki.anycubic.com/en/resin-3d-printer/photon-mono-m7-pro/firmware-update-log):
the feature changes calibration partitions and their exposure times. It does
not document or expose a command that accepts arbitrary LCD pixels.

Consequently the recovered stock Workshop/Cloud/LAN API currently offers only
two choices: a normal PWSZ print that may perform mandatory initial Z
preparation, or a motion-free service exposure using one of the firmware's
built-in patterns. The project deliberately has no `custom-exposure` command:
implementing one from guessed fields or probing unknown `exposure_type` values
would be both unsupported and unsafe.

This does not prove that custom motion-free display is impossible inside the
printer. Resolving it requires the M7 Pro's **system/application firmware** (an
update package containing the root filesystem and printer daemons, or a
read-only dump), followed by analysis of the handler for exposure order 301
and the LCD/framebuffer or layer-decoder process. The separately published
`FPGA_1422_0047(0821).bin` bitstream is not that system firmware. Back up the
original storage before any firmware modification; no firmware image was
flashed during this work.

As a second check, Anycubic's official M7 Pro `R_E_R_F.pwsz` was inspected
without uploading it. It contains 288 ordinary layer images and requests an
8 mm Z lift on every layer; it is therefore particularly unsuitable as a
no-motion PCB exposure shortcut. The Cloud SDK does expose a possible route
to the missing system image: `FUN_1801f55a0 @ 0x1801f55a0` parses an OTA
`firmware_url`. The current 4.0.8.6 printer reports `need_update = 0`, however,
so the server response does not include that URL. A future OTA response, an
existing update cache, or a read-only eMMC/rootfs dump is needed to continue.

Rust callers can use the same path without the CLI:

```rust
use std::path::PathBuf;
use anycubicstudio::slicer::pcb::{PcbExposureConfig, slice_pcb};

let gerbers = vec![PathBuf::from("board-F_Cu.gbr")];
let drills = vec![PathBuf::from("board-PTH.drl")];
let mut config = PcbExposureConfig::default();
config.exposure_s = 60.0;
let report = slice_pcb(&gerbers, &drills, "board.pwsz", &config)?;
println!("{} exposed pixels", report.exposed_pixels);
# Ok::<(), anycubicstudio::Error>(())
```

## Standalone PWSZ Slicer

The default profile targets **Anycubic Photon Mono M7 Pro** and uses the resin settings recovered from the supplied Workshop job: 0.05 mm layers, five 28 s bottom layers, 1.8 s normal exposure, and 8 mm lift at 6 mm/s.

```bash
cargo run --release -- slice \
  ../anycubic_disassembled/example.step \
  example.pwsz

cargo run -- pwsz example.pwsz
```

The slicer accepts STL, STEP/STP, IGES, Core 3MF, and Production Extension 3MF
packages whose component meshes live in external `.model` parts (the layout
written by current Bambu Studio and OrcaSlicer). It also accepts SVG directly
as a one-layer PCB exposure mask. By default it centres a 3D model in XY and
places its lowest Z point on the bed. It rejects models outside the M7 Pro
build volume.

With OpenCascade enabled, CAD solids are healed and checked as B-Reps before
tessellation. Chordal deflection is derived from half an LCD pixel and curved
surfaces are refined adaptively. Only a B-Rep verified as closed receives the
larger, chord-aware face-seam matching needed when adjacent CAD faces sample a
common curve at different parameter positions. Each imported object is sliced
with its own source-aware tolerance, so adding an STL/3MF beside a STEP no
longer disables STEP seam healing. For STL/3MF, paired contour
ends may be joined only within an explicit eight-pixel local limit measured on
the physically coarser LCD axis; this heals
small exporter T-junctions such as `MINION.stl` (0.086886 mm gap on layer 357)
without discarding segments. Larger or unpaired open/non-manifold contours
remain fatal errors. Set
`ANYCUBIC_OCCT_DIAGNOSTICS=1` for imported/sewn/fixed topology counts, or
`ANYCUBIC_OCCT_DEBUG_STL=/tmp/model.stl` to retain the intermediate mesh.

SVG import uses the complete SVG renderer rather than a path-only parser, so
curves, transforms, CSS styles, opacity, RGB/ARGB colours and gradients are
resolved before exposure. The final rendered colour defines a binary mask:
fully transparent and white pixels are off; every other visible colour,
including black, is on. CSS physical dimensions are interpreted at 96 dpi.
An SVG larger than the LCD is proportionally fitted once and reports a warning;
subsequent Move/Rotate/Scale/Mirror operations use the normal PCB object path.
The intermediate SVG raster always uses one isotropic samples-per-millimetre
value, preserving its aspect ratio despite the M7 Pro's rectangular LCD
pixels. The compositor then samples it independently at the physical X/Y LCD
pitch before its boundary is encoded in the one-layer PWSZ. Move, Scale and
Rotate use the centre of the visible mask—not the possibly asymmetric SVG
viewport—as their pivot, so the live object and its sliced layer stay aligned.

An existing PWSZ can be dropped into the GUI. Its machine/build volume,
per-layer Z positions and all `pwszImg` segment streams are validated and
converted to the internal scene without inventing a 3D mesh. The sliced-layer
overlay opens immediately and its slider traverses the imported layers. The
Print Zone panel is populated with the archived build volume and the common
layer-height, bottom-layer, exposure, lift-height, and lift-speed values. A
matching active-resin profile also restores its off-time. A PWSZ may vary these
values per layer; the original per-layer controller remains authoritative and
is not rewritten by the Viewer. Imported one-layer jobs use the same
idle-checked, preparation-disabled Run path as generated PCB masks. PWSZ is
accepted by both `Import…` and normal file drag-and-drop. If editable models
and an imported job coexist, `Run` uses the imported archive until `Slice`
explicitly overwrites it at the same path. This avoids both implicit
re-slicing and an ambiguous second output file. The same conversion is
available without the GUI:

```bash
target/release/anycubicstudio pwsz-viewer-scene job.pwsz job.acv
target/release/NCSlicer job.acv
```

Each generated PWSZ contains three rendered model previews, per-layer vector
polygons, resin/machine settings, print estimates, `scene.slice`, and
`calc_layer_volumes.data`. The generated file is structurally compatible with
the recovered PWSZ contract, but has not yet been accepted by the physical
printer. Inspect it locally and do not start a print until the remaining
firmware-specific member has been validated.

### Recommended local workflow

Build the slicer and viewer once:

```bash
cargo build --release
cmake -S viewer -B viewer/build -DCMAKE_BUILD_TYPE=Release
cmake --build viewer/build --parallel
```

Inspect a transformed model and generated supports before writing PWSZ:

```bash
target/release/anycubicstudio viewer model.stl --supports medium
```

The editor renders the triangle mesh in teal and generated supports in blue.
Hold the wheel and drag to orbit around the initial cursor, use Shift+left or right drag to pan, and use
the wheel to zoom. After Slice, the same 3D view makes the meshes translucent
and the bottom slider moves the exact cross-section that will be encoded into
`layer_<n>.pwszImg` through the model at its real Z height. Model and supports
are sliced separately and their oriented contours are merged. Model nesting
still creates real holes, while every overlapping generated support primitive
keeps positive winding; branch/trunk intersections therefore form a solid
union instead of alternating into layer-dependent empty spots.

After inspecting the orientation and supports, create and validate the job:

```bash
target/release/anycubicstudio slice model.stl model.pwsz --supports medium
target/release/anycubicstudio pwsz model.pwsz
unzip -t model.pwsz
```

`viewer-scene` is the non-interactive equivalent. It writes an `.acv` scene
that can be opened later or by another process:

```bash
target/release/anycubicstudio viewer-scene \
  model.stl model.acv --supports medium
target/release/NCSlicer model.acv
```

The `.acv` file is an internal inspection format, not a printer format and not
an editable Workshop `.pwscene` project.

### Camera performance on Workshop projects

PWSCENE import builds two display tessellations from each distinct embedded
mesh and reuses them across instances. Simplification limits displacement and
normal changes, preserves the triangles along narrow shading transitions,
and carries the original corner normals into both display meshes. The
Viewer selects a display mesh by screen size and skips models and supports
outside the viewport. Close views request the original meshes when camera
motion stops. A worker thread uploads them in a shared OpenGL context
and finished buffers stay in a bounded GPU cache. Platforms without threaded
OpenGL upload in 1 MiB blocks, one per frame during motion and in batches
with a 2 ms time budget at rest. The camera fits the near and far planes to
visible mesh bounds so closely spaced surfaces retain depth precision as the
camera moves. Selection, transforms and slicing use the original geometry.
Opaque models use one depth-tested pass.

On `test/16.11.pwscene`, the 61 instances contain 12,463,972 original triangles.
The navigation smoke test measures orbiting, panning and the zoom preview
frame, including framebuffer readback. It checks the orbit marker in both
projections, measures the camera settle callback and verifies reuse of
uploaded detail buffers.
Run it on an OpenGL-enabled desktop.

```bash
OPENCASCADE_ROOT=/home/dima/Documents/Code/C/opencascade cargo build --release --offline --lib --bins
cmake --build viewer/build --parallel 2
target/release/NCSlicer --smoke-navigation test/16.11.pwscene
```

OpenCascade supplies B-Rep tessellation for STEP and IGES. PWSCENE already
ships triangular meshes, so the Viewer derives its display geometry from them.

### Slicer performance and reproducible benchmarks

Use a **release build** for real models (`cargo build --release`). The CLI,
Viewer's Rust backend and `libanycubicstudio.so` use the same optimized pipeline;
no special fast/low-quality mode is required. Rebuild the Rust backend when
updating an existing Viewer installation.

The performance table below is the saved benchmark from before automatic
platform clearance changed support geometry. It used `test/test3.stl` (about
105 MB, 2,187,838 model triangles), the M7 Pro profile, 0.05 mm layers, 172
supported contacts, 64,776 support triangles, and 3,119 layers. The optimized
column is the median of three release runs on this machine, with a warm
filesystem cache and eight slicer workers, compared with the saved original
release binary. Treat it as a pipeline benchmark, not a current geometry count
or a promise for other hardware:

| Operation | Before | Optimized | Speedup |
| --- | ---: | ---: | ---: |
| Complete STL → PWSZ, no supports | 13.42 s | 3.59 s | 3.7× |
| Complete STL → PWSZ, medium branch supports | 42.79 s | 5.47 s | 7.8× |
| Branch routing stage alone | 22.30 s | about 0.75 s | about 30× |

Peak resident memory for the supported PWSZ run decreased from about **2.35 GiB
to 1.52 GiB**. The complete supported `viewer-scene` export took 4.24 s; writing
the approximately 197 MiB ACV itself took 0.094 s. These timings exclude GUI
loading/rendering and all cloud/printer operations.

The changes do not decimate the mesh, increase layer height, reduce support
density, or relax collision/contour tolerances:

- A conservative 3D triangle BVH rejects distant geometry before the unchanged
  exact capsule/triangle collision test. Cylinder/manual support surface
  queries reuse this index instead of scanning the entire mesh per contact.
  Geometrically impossible branch slopes are rejected before path search.
- Independent layer sections, preview images and layer compression run on a
  shared, bounded worker pool. Layer and archive-entry order remain stable.
- Triangle/plane intersections use stack storage; common graph adjacency lists
  avoid small heap allocations. Contour nesting no longer clones all polygons.
- Layer merging moves polygon storage instead of copying the complete layer
  stream. Bounds/reporting no longer require a duplicate combined triangle mesh.
- PWSZ compression uses bounded batches of 128 layers, merging compressed ZIP
  entries without recompressing them. ACV and ZIP output are buffered; ACV no
  longer performs an OS write for every coordinate.

The default pool size is `min(8, max(1, available CPUs - 1))`. It is reused by all
slicer calls in a process, including the shared library. Override it before the
first slice using `ANYCUBIC_SLICER_THREADS`; positive values are limited to the
available CPUs and 32 workers. More workers are not necessarily faster and can
increase peak memory. For an embedded GUI, choose a smaller limit to leave CPU
capacity for rendering. Worker startup errors are returned through the usual
Rust/C API error path.

```bash
# Timings are optional and printed only at stage boundaries on stderr.
ANYCUBIC_SLICER_TIMINGS=1 ANYCUBIC_SLICER_THREADS=8 \
  target/release/anycubicstudio slice test/test3.stl /tmp/test3.pwsz --supports medium

# Three runs per preset; reports wall time, peak RSS, output size and stages.
# Also checks every decompressed ZIP member/CRC against a one-worker run.
python3 scripts/benchmark_slicer.py test/test3.stl --repeat 3 --verify-determinism

# Compare a saved older release binary, or measure the Viewer export path.
python3 scripts/benchmark_slicer.py --baseline /path/to/old/anycubicstudio
python3 scripts/benchmark_slicer.py --command viewer-scene --supports medium
```

The benchmark needs Python 3 and GNU `/usr/bin/time`. It uses isolated temporary
files, removes them afterwards (unless `--keep` is set), and never connects to a
printer. Each run prints a JSON record; summaries contain median wall time and
maximum peak RSS. `--threads N` sets the parallel worker count.

Validation included all Rust tests, randomized BVH-versus-exhaustive collision
checks, surface queries at triangle edges, and a full `test3.stl` slice. Its
exported model/support triangle data and three preview PNGs match the previous
implementation. Current one-worker/eight-worker PWSZ contents match exactly.
Contour traversal now preserves input edge order instead of randomized hash
iteration: historical archives can differ in contour starts/order, retained
near-duplicate vertices and floating-point area accumulation. Comparisons should
not require byte identity with those older nondeterministic archives.

### Automatic resin-support system

Support generation is deterministic: the same transformed mesh and complete
`SupportConfig` produce the same contacts and triangles. The implementation
uses the already computed model layer sections instead of slicing the model a
second time. For each layer it records exposed area, area change, contour
centroids, new islands and persistent holes. Triangle and capsule queries use a
BVH; contact sampling caches expensive thin-wall queries per physical grid
cell. This keeps dense source tessellation from multiplying the analysis cost.

The automatic pipeline is:

1. Validate the configuration and transform the model into printer space.
2. Slice the model once and analyse `A(z)`, `ΔA`, contour overlap, centroids,
   island area, bridges and persistent closed holes.
3. Add mandatory contacts for newly appearing islands. These contacts survive
   even when additional density is 0 contacts/cm².
4. Sample downward triangles. `overhang_angle_deg` is a threshold measured from
   the downward vertical: a horizontal underside has severity 1, while a face
   at the threshold has severity 0. With adaptive density, the acceptance
   probability is `min(1, 0.35 + 0.65*severity + 0.15*min(load,1) + edge_bonus)`.
   This selects candidates from the physical density lattice; disabling adaptive
   density keeps all eligible cells before spacing and collision filtering.
5. Apply the configured minimum/maximum spacing, wall/feature tests and load
   balancing. Density `d` is contacts/cm² of XY-projected downward surface;
   nominal pitch is `sqrt(100/d)` mm, clamped to the minimum/maximum spacing.
   Uniform uses cell centres; Random jitters those cells using a saved seed.
   Contact edge offset excludes the true boundary of eligible surfaces, not
   internal triangle seams. Required islands can override this offset.
6. Route every retained contact to a legal local plate root. Straight pillars
   may incline only up to `pillar_angle_deg`, without forks. Branch builds a shared
   two-level hierarchy (trunk → group node → contact branches), cap children at
   every node, subdivide overlong members, and reject every segment that fails
   angle, build-volume or radius-aware model-collision checks. Legacy Tree/Hybrid
   values map to Branch; shape no longer overrides routing structure. The coarse
   search grid is not treated as proof of collision; final checks use the BVH.
7. Emit closed contact, arm, trunk, foot, brace and raft solids. Automatic
   contacts retain the source-triangle normal: the tip shoulder and signed
   penetration are placed on that normal, so the tip axis is perpendicular to
   the contacted surface instead of always being vertical. Printability
   validation removes degenerate/non-finite triangles and reports contacts for
   which no complete route could be produced.

Tree roots stay in `branch_max_distance_mm` around their contact group. The
router deliberately drops an unreachable contact instead of selecting a root
on the opposite side of the model, producing a detached tip, or making a long
loop around an obstacle. `maximum_branch_length_mm` limits every emitted tree
member, while `branch_merge_distance_mm` controls which nearby contacts may
share hierarchy. With automatic trunk scaling, accumulated contact/load risk
increases trunk diameter only up to `branch_max_trunk_diameter_mm`.

All support shapes use `base_diameter_mm` and `base_height_mm`. Straight
`cylinder`, `tapered`, and `square` modes therefore have real configured feet,
not implicit trunk-sized bases. `individual_feet` emits one closed foot per
plate-connected root. `raft` can emit a bevelled transformed-model convex hull,
local contour pads joined by deterministic beams, or an orthogonal grid. A
convex platform hull includes the complete support-foot circles, and every
hole-bearing grid platform adds a solid local pad below each base. Thus holes
may save resin between supports but can never leave a base partly unsupported.
Every raft is clipped to the configured build plate and the model is lifted by
the same clearance formula used by the GUI preview.

The settings are grouped as follows; every listed field is serialized in scene
projects, custom presets, saved GUI defaults, Rust JSON, and the C ABI:

| Group | Parameters | Effect |
| --- | --- | --- |
| General | preset, `support_structure`, `density_per_cm2`, `distribution`, seed, minimum/maximum spacing | Explicit preset dimensions, Straight/Branch routing, target optional-contact count and spacing bounds. |
| Overhang/islands | overhang threshold, automatic island detection, island area threshold | Downward-face severity and mandatory layer-birth contacts. |
| Contact | contact diameter/depth, cone/sphere tip, tip length/angle, edge offset, minimum wall thickness | Attachment geometry, signed depth [-1,1] mm, actual boundary inset and fragile-surface queries. |
| Pillar | trunk diameter, minimum/maximum height, maximum unsupported length, inclination, taper, collision clearance | Independent-column geometry and legal routing envelope. |
| Tree | enable, branch diameter/angle/length, children, merge distance, reach zone, maximum trunk, automatic scaling | Fractal hierarchy topology and load-scaled dimensions. |
| Bracing | enable, horizontal/diagonal/cross pattern, diameter, interval, angle, minimum height, maximum span | Closed removable reinforcement between compatible trunks. Horizontal braces have flat LCD-parallel top/bottom faces. |
| Base/raft | feet/raft, base diameter/height, raft thickness/margin/shape/bevel | Plate attachment and model lift. |
| Load | peel heuristic, maximum layer area, safety factor, adaptive density/diameter, centre balancing | Increases contact risk/size around high-area or unbalanced sections. It is a geometric heuristic, not a physical resin-force simulation. |
| Advanced | thin features, suction cups, bridges, minimum feature size, edge reinforcement, avoid visible surfaces, validation | Extra geometric risk detection, contact preference and final mesh checks. |

The preview calls `anycubic_support_preview_json` in the Rust shared library,
using the production emitters and router on a small suspended-plane fixture.
There is no second C++ geometry implementation. Work runs off the GUI thread;
only the latest request is displayed. Reinforcement duplicates the complete
support, not a differently shaped substitute. A common isotropic projection
preserves proportions; the reference viewport stays stable for normal edits,
and auto-fits larger geometry without independently stretching axes.
Density markers use the same sampling code. Full-model island, cavity and load
analysis is not simulated by this tiny fixture. Millimetre fields step by 0.1 mm;
Density steps by 1 contact/cm². Wheel events over an unfocused editor scroll
the panel without changing its value or stealing focus.

The generator may print non-fatal `Support warning:` lines for persistent-hole
(suction-cup) risk, sudden cross-section changes, small mandatory islands, high
estimated layer area, or mandatory contacts that could not be routed. These are
inspection prompts, not claims of a physical failure. Always inspect the
contact locations and sliced layers before printing a new model.

### Slicer CLI options

The same options are accepted by `slice`, `viewer`, and `viewer-scene`. For
`viewer`, omit the output path.

| Option | Meaning |
| --- | --- |
| `--config FILE` | Load the complete `SlicerConfig` JSON before applying subsequent CLI overrides. |
| `--save-config FILE` | Save the final configuration after every option has been applied. |
| `--supports none\|light\|medium\|heavy` | Disable supports or load one of the three Photon Workshop factory profiles used by the GUI. |
| `--support-auto on\|off` | Enable/disable automatic contacts while retaining manual contacts and dimensions. |
| `--support-structure straight\|branch` | Independent unbranched shafts or shared trees. Old tree/hybrid aliases map to branch. |
| `--support-shape cylinder\|tapered\|square` | Cross-section/profile for both structures; it no longer selects routing. |
| `--support-spacing MM` | Compatibility shortcut setting density to `100 / MM²`; explicit min/max limits still apply. |
| `--support-density N_PER_CM2` | Target optional-contact density. 0 disables only optional lattice contacts; GUI wheel step is 1 contact/cm². |
| `--support-distribution uniform\|random`, `--support-seed N` | Regular lattice or reproducible stratified jitter. |
| `--support-min-spacing MM`, `--support-max-spacing MM` | Bounds on physical lattice pitch; root spacing also accounts for foot diameter. |
| `--support-angle DEG` | Downward overhang threshold, strictly between 1° and 89°. This is independent of branch routing angle. |
| `--support-auto-islands on\|off`, `--support-island-area MM2` | Detect newly appearing layer contours and preserve a mandatory contact above the area threshold. |
| `--support-tip MM` | Contact-tip diameter. |
| `--support-tip-shape cone\|sphere`, `--support-tip-angle DEG` | Contact solid and opening angle. Old tapered tip is an alias for cone. |
| `--support-contact-offset MM`, `--support-min-wall MM` | Real contact inset from eligible-surface edges and thin-wall query depth. |
| `--support-trunk MM` | Main shaft diameter. Must be at least the tip diameter. |
| `--support-base MM` | Build-plate foot diameter. Must be at least the trunk diameter. |
| `--support-tip-height MM` | Length of the tapered contact section. |
| `--support-base-height MM` | Height of the build-plate foot. |
| `--support-platform-thickness MM` | Thickness of the mandatory closed support platform/raft. Default: 1 mm. Every plate-connected support starts on its top surface. |
| `--support-platform-outset MM` | XY expansion of the platform beyond the transformed model bounds. It is clipped to the configured build plate. Default: 3 mm. |
| `--support-penetration MM` | Signed contact depth [-1,1] mm: positive enters the model, negative deliberately leaves a gap. |
| `--support-min-height MM` | Ignore shorter automatic supports; useful for suppressing contacts on a model already flat on the bed. |
| `--support-max-height MM` | Reject supports longer than this value. |
| `--support-max-unsupported-length MM` | Limit unbraced pillar/member length. |
| `--support-pillar-angle DEG`, `--support-pillar-taper RATIO` | Maximum straight-support inclination and fractional root widening. |
| `--support-collision-clearance MM` | Radius added to exact model collision tests. |
| `--support-tree on\|off` | Enable/disable shared tree routing without discarding other settings. |
| `--support-branch-diameter MM`, `--support-branch-angle DEG` | Tree arm diameter and maximum tilt from vertical. |
| `--support-branch-max-length MM`, `--support-branch-merge-distance MM` | Maximum emitted member length and hierarchy grouping radius. |
| `--support-branch-max-distance MM` | Maximum plate-root zone outside the model XY bounds and maximum extra routed detour over a direct arm. |
| `--support-branch-max-children N` | Maximum contact arms sharing one branch node/tree trunk (1–32). |
| `--support-branch-max-trunk MM` | Diameter cap for the load-dependent shared tree trunk; must remain between ordinary trunk and base diameters. |
| `--support-reinforcement on\|off` | Add removable braces between nearby tall support trunks. Enabled by default. |
| `--support-reinforcement-pattern horizontal\|diagonal\|cross` | Select flat `\|-\|`, alternating diagonal `\|/\|`, or crossed `\|X\|` connections. Default: `horizontal`. |
| `--support-reinforcement-interval MM` | Target vertical distance between braces and the minimum common free height required before a pair is reinforced. Default: 12 mm. |
| `--support-reinforcement-max-span MM` | Maximum XY distance between two trunks that may be joined. Default: 15 mm. |
| `--support-reinforcement-thickness MM` | Flat-beam width/Z thickness or diagonal square-section width. Default: 0.8 mm. |
| `--support-bracing-angle DEG`, `--support-min-bracing-height MM` | Preferred diagonal cell angle and minimum common column height. |
| `--support-base-type feet\|raft` | Emit individual feet or a common raft. Base diameter/height applies to every support shape. |
| `--support-raft-shape convex_hull\|contour\|grid`, `--support-raft-bevel MM` | Raft topology and edge bevel. |
| `--support-peel-estimation on\|off`, `--support-max-layer-area MM2`, `--support-load-safety FACTOR` | Configure the layer-area load heuristic. |
| `--support-adaptive-density on\|off`, `--support-adaptive-diameter on\|off`, `--support-center-balancing on\|off` | Enable local severity spacing, risk-scaled diameter, and centroid balancing. |
| `--support-detect-thin on\|off`, `--support-detect-suction on\|off`, `--support-detect-bridges on\|off` | Enable advanced layer/mesh risk detectors. |
| `--support-min-feature MM`, `--support-edge-reinforcement on\|off`, `--support-avoid-visible on\|off`, `--support-validate on\|off` | Configure feature risk, contact preference, and final printability checks. |
| `--support-segments N` | Radial polygon resolution for branch/cylinder/tapered supports; square always uses four sides. |
| `--manual-support X,Y,Z[,BASE_Z]` | Add one support contact. If `BASE_Z` is omitted, the nearest surface below or the plate is used. Repeatable. |
| `--layer-height MM` | Layer thickness. Default: 0.05 mm. |
| `--bottom-layers N` | Number of bottom layers. Default: 5. |
| `--bottom-exposure SEC` | Bottom-layer exposure. Default: 28 s. |
| `--exposure SEC` | Normal-layer exposure. Default: 1.8 s. |
| `--lift-height MM` | Lift distance. Default: 8 mm. |
| `--lift-speed MM_S` | Lift/retract speed used in the generated profile. Default: 6 mm/s. |
| `--build-volume X,Y,Z` | Override the machine printing zone in millimetres. |
| `--move X,Y,Z` | Translation in millimetres, applied after centring/bed placement. |
| `--rotate X,Y,Z` | Euler rotations in degrees. |
| `--scale X,Y,Z` | Per-axis non-zero scale. A negative component mirrors that axis and repairs winding. |
| `--no-center` | Preserve the imported XY position instead of centring the transformed bounds. |
| `--no-place-on-bed` | Preserve imported Z position instead of moving the lowest point to Z=0. |

Support preset values:

| Preset | Legacy spacing | Optional density | Tip | Arm trunk | Base | Shared trunk cap | Tip height |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| light | 5.0 mm | 4.00/cm² | 0.35 mm | 0.8 mm | 3.5 mm | 2.5 mm | 1.5 mm |
| medium | 4.0 mm | 6.25/cm² | 0.5 mm | 1.2 mm | 4.5 mm | 3.2 mm | 1.5 mm |
| heavy | 3.0 mm | 11.11/cm² | 0.8 mm | 1.8 mm | 6.0 mm | 4.5 mm | 2.0 mm |
| workshop | 4.0 mm | 6.25/cm² | 0.5 mm | 1.2 mm | 4.5 mm | 3.2 mm | 1.5 mm |
| prusa-sla | 4.0 mm | 6.25/cm² | 0.4 mm | 1.0 mm | 4.0 mm | 3.2 mm | 1.0 mm |

Light/medium/heavy use Branch structure with cylinder sections, a 45° overhang
threshold, a separate 45° branch limit, at most six children per node,
a 30 mm root/detour zone, 0.15 mm contact penetration, a 2 mm minimum
height, a 180 mm maximum height, and 12 radial segments. A later CLI option
overrides the value selected by the preset. `--supports none` resets the support section to
disabled medium defaults and clears manual contacts already loaded on the CLI;
place any later `--manual-support` after it.

Examples:

```bash
# Rotate, move, and use light branch supports.
target/release/anycubicstudio viewer model.stl \
  --rotate 20,0,90 --move 5,0,8 --supports light

# Manual-only supports. Repeat --manual-support as needed.
target/release/anycubicstudio slice model.stl model.pwsz \
  --supports medium --support-auto off \
  --manual-support 12.5,-4.0,31.2 \
  --manual-support '-8.0,2.0,24.0,0.0'

# Save a reproducible JSON profile after applying overrides.
target/release/anycubicstudio slice model.stl model.pwsz \
  --supports heavy --support-tip 0.7 --save-config model-config.json
```

Quote a `--manual-support` value when its first coordinate is negative so the
shell passes it as one argument.

For placement diagnostics, enable the opt-in support summary:

```bash
ANYCUBIC_SUPPORT_DIAGNOSTICS=1 \
  target/release/anycubicstudio slice model.stl model.pwsz --supports medium
```

It reports sampled overhang contacts, contacts remaining after safe spacing,
height-eligible contacts, and contacts for which a complete collision-free
route was generated. This is useful when distinguishing sparse overhang
detection from an unreachable internal island.

Generate a complete default JSON file without slicing:

```bash
target/release/anycubicstudio slicer-default-config slicer.json
```

The support portion of that JSON has the following shape and may be edited
directly. Enum strings use `snake_case`:

```json
{
  "supports": {
    "enabled": true,
    "auto_generate": true,
    "shape": "cylinder",
    "support_type": "medium",
    "support_structure": "branch",
    "support_density_percent": 100.0,
    "overhang_angle_deg": 45.0,
    "spacing_mm": 4.0,
    "minimum_support_spacing_mm": 2.0,
    "maximum_support_spacing_mm": 6.0,
    "auto_island_detection": true,
    "island_size_threshold_mm2": 0.25,
    "density_per_cm2": 6.25,
    "distribution": "uniform",
    "distribution_seed": 1,
    "tip_shape": "cone",
    "tip_diameter_mm": 0.5,
    "trunk_diameter_mm": 1.2,
    "base_diameter_mm": 4.5,
    "tip_height_mm": 1.5,
    "tip_angle_deg": 30.0,
    "contact_offset_mm": 0.15,
    "minimum_wall_thickness_mm": 0.4,
    "base_height_mm": 0.8,
    "platform_thickness_mm": 1.0,
    "platform_outset_mm": 3.0,
    "penetration_mm": 0.15,
    "min_height_mm": 2.0,
    "max_height_mm": 180.0,
    "maximum_unsupported_length_mm": 20.0,
    "pillar_angle_deg": 12.0,
    "pillar_taper": 0.08,
    "collision_clearance_mm": 0.3,
    "enable_tree_supports": true,
    "branch_diameter_mm": 0.8,
    "branch_angle_deg": 45.0,
    "maximum_branch_length_mm": 20.0,
    "branch_merge_distance_mm": 8.0,
    "auto_trunk_scaling": true,
    "branch_max_distance_mm": 30.0,
    "branch_max_children": 6,
    "branch_max_trunk_diameter_mm": 3.2,
    "reinforcement_enabled": true,
    "reinforcement_pattern": "horizontal",
    "reinforcement_interval_mm": 12.0,
    "reinforcement_max_span_mm": 15.0,
    "reinforcement_thickness_mm": 0.8,
    "bracing_angle_deg": 45.0,
    "minimum_bracing_height_mm": 15.0,
    "base_type": "raft",
    "raft_shape": "convex_hull",
    "raft_edge_bevel_mm": 0.4,
    "enable_peel_force_estimation": true,
    "maximum_layer_area_mm2": 2500.0,
    "load_safety_factor": 1.5,
    "adaptive_support_density": true,
    "adaptive_support_diameter": true,
    "center_of_load_balancing": true,
    "detect_thin_features": true,
    "detect_suction_cups": true,
    "detect_unsupported_bridges": true,
    "minimum_feature_size_mm": 0.25,
    "edge_reinforcement": true,
    "avoid_visible_surfaces": true,
    "validate_support_printability": true,
    "radial_segments": 12,
    "manual_points": [
      {"contact_mm": [4.0, -3.0, 18.0], "base_z_mm": null}
    ]
  }
}
```

This is only a fragment for explanation; `--config` expects the complete
`SlicerConfig` produced by `slicer-default-config` or `--save-config`.

### Unified scene project API

The GUI serializes a public `SceneProject`: one global `SlicerConfig` plus an
array of typed `SceneObjectConfig` values. Mesh, Gerber and drill objects share
visibility and `Transform`; supports are consumed only by mesh objects and PCB
properties only by Gerber/DRL objects. Host programs may construct the same
type directly:

```rust
use anycubicstudio::slicer::{
    SceneObjectConfig, SceneObjectType, SceneProject, SlicerConfig,
    SupportConfig, Transform, slice_project,
};
use anycubicstudio::slicer::pcb::PcbObjectConfig;

fn main() -> anycubicstudio::Result<()> {
    let mut left = Transform::default();
    left.translation_mm = [-35.0, 0.0, 0.0];

    let mut right = Transform::default();
    right.translation_mm = [35.0, 0.0, 0.0];
    right.scale = [-1.0, 1.0, 1.0]; // mirror X

    let mut medium = SupportConfig::medium();
    medium.enabled = true;
    let mut light = SupportConfig::light();
    light.enabled = true;

    let project = SceneProject {
        config: SlicerConfig::default(),
        objects: vec![
            SceneObjectConfig {
                input: "left.stl".into(),
                source_type: SceneObjectType::Model,
                visible: true,
                transform: left,
                supports: medium,
                pcb: PcbObjectConfig::default(),
            },
            SceneObjectConfig {
                input: "right.step".into(),
                source_type: SceneObjectType::Model,
                visible: true,
                transform: right,
                supports: light,
                pcb: PcbObjectConfig::default(),
            },
        ],
    };
    let report = slice_project(&project, "plate.pwsz")?;
    println!("{} layers", report.layer_count);
    Ok(())
}
```

The equivalent non-interactive JSON commands used by the GUI are:

```bash
target/release/anycubicstudio project-viewer-scene plate.json plate.acv
target/release/anycubicstudio project-slice plate.json plate.pwsz
target/release/anycubicstudio project-slice-with-viewer \
  plate.json plate.pwsz plate.acv
```

The GUI uses `project-model-viewer-scene` while importing a mesh (transformed
triangles only, no layers/supports) and `project-slice-with-viewer` when Slice is
pressed. The latter writes PWSZ and ACV from one prepared scene and avoids the
old double-slicing cost.

Mesh objects must not geometrically overlap. Gerber and Excellon objects retain
one common source-coordinate frame, so KiCad drills align automatically, and
then receive independent scene transforms. PCB contours and mesh/support
contours are merged into one final layer stream. For a PCB-only job all PCB
objects must use the same exposure time; in a mixed scene the global print
profile controls exposure because a physical LCD layer cannot have two timings.

The native default uses an OrcaSlicer-inspired tree invariant rather than
copying Orca's FDM geometry. Nearby SLA contact tips are clustered into at
most `branch_max_children` arms. One plate-connected trunk is emitted for the
cluster; its diameter grows with `arm_diameter * sqrt(arm_count)` and is capped
by `branch_max_trunk_diameter_mm`. Arms retain the smaller configured trunk
diameter. There is deliberately no fallback that turns every failed arm into
an independent full-size tree.

The router builds a three-dimensional triangle BVH and a conservative voxel
occupancy map. Direct visibility, local dogleg candidates, and a bounded search
for only the nearest few roots produce XY skeletons. The search result still
has to remain inside a narrow direct corridor, so it cannot choose a root
behind a model and return to a front contact. Each local skeleton is then
graded monotonically in Z using
the same layerwise movement rule used conceptually by Orca tree supports:
`max_horizontal = tan(overhang_angle) * delta_z`. The final path is rejected
if even one segment exceeds this limit, leaves the build volume, collides as a
full-radius capsule, leaves the narrow root-to-contact corridor, or adds more
than the local detour allowance. Root candidates are restricted to the contact
group's neighbourhood. They are allowed beneath the lifted model footprint;
only the physical foot and the eventual routed members are collision-tested.
This removes constant-height 90° elbows, corner-to-centre diagonals, and
routes that cross behind a part and circle back to its front.

The voxel grid is only a fast rejection/route-search aid; exact triangle
distance remains authoritative. Multi-segment arms use overlapping closed
junction solids, and nodes that coincide with an LCD layer section are moved
by a small fraction of one layer to avoid degenerate open contours. Automatic
supports never use the model as their foundation. Manual contacts may still
intentionally specify `BASE_Z` on a model.

Straight routing (with cylinder, tapered or square section) uses independent pillars. Its
minimum XY distance is at least `base diameter + clearance`, rather than only
the contact sampling spacing, so their feet and parallel trunks do not collide.
An automatic pillar with model geometry below it may incline within the configured
angle, but never grows a branch; if blocked, it is rejected. Branch arms belonging to one tree may
overlap deliberately and are sliced as a positive solid union.

Every support style shares one printable platform. It is a closed rectangular
solid from Z=0 to `platform_thickness_mm`, based on the transformed model XY
bounds plus `platform_outset_mm` and clipped to the machine area. Feet and tree
roots begin on the platform top, so changing its thickness changes both the
3D support mesh and the final PWSZ pixels. Before support generation the model
is raised, if necessary, so its minimum Z is
`platform_thickness + max(min_height, base_height + trunk_diameter + max(tip_height, trunk_collision_radius) + layer_height)`.
For a branch tree, `trunk_collision_radius` is half the configured maximum
shared-trunk diameter plus contact clearance. This is the same capsule radius
used by routing, so a visible gap cannot later be rejected as a hidden
collision.
`Z offset = 0` enables this automatic lift. An explicit positive object Z
offset disables it and remains the exact requested model placement before and
after live generation and final Slice. If no valid plate-connected support can be generated, the
automatic lift is rolled back and no empty platform is retained. The Support
focus preview uses the same clearance formula, platform dimensions, diameters,
angle and reinforcement settings; it is not a decorative viewer-only plate.

With `reinforcement_enabled`, nearby plate-connected trunks are considered in
nearest-first order. A pair must be within `reinforcement_max_span_mm`, share
at least `reinforcement_interval_mm` of usable height, and pass an exact
model-collision test. Braces are spaced through that common height. Each trunk
is limited to two neighbours to avoid an unremovable dense cage. The Support
preview deliberately draws two example supports and their braces while the
checkbox is active; the sliced scene contains only braces justified by the
actual generated trunks.
`reinforcement_pattern` selects `horizontal` (`|-|` flat partitions),
`diagonal` (alternating `|/|` zig-zag cells), or `cross` (`|X|`, both diagonals
per cell). Diagonal and cross members are closed square-section beams aligned
to their 3D segment; every candidate is collision-tested against the model.
`reinforcement_thickness_mm` controls the square/rectangular beam section. All
reinforcements are closed beams, not round cylinders. Horizontal partitions
have LCD-parallel top/bottom faces and vertical sides, so every interior layer
gets the same full-width longitudinal strip; diagonal/cross members keep a
square section perpendicular to their 3D axis. The GUI field, custom support
presets, saved Viewer settings, JSON configuration, CLI, C ABI, 3D mesh and
live support preview all use the same value (0.8 mm by default).
If an unusually large thickness would make adjacent braces overlap, the
generator reduces their count. It also requires the two trunks to share at
least the larger of the configured interval and thickness, so a partition
never protrudes above or below their common usable height.
Candidate pairs come from an XY spatial hash sized by the maximum span; the
reinforcement pass therefore examines local neighbours instead of all O(n²)
support pairs on dense models.

This is a bounded 2.5D SLA routing implementation, not OrcaSlicer tree-support
or Workshop VoxSDK topology parity. Orca's architecture was used for the
angle-limited downward routing/merging principle; its FDM extrusion paths,
layer-area propagation and soluble-interface rules are not applicable to
closed resin support solids. A fully enclosed island, a passage narrower than
the configured branch capsule, or a path requiring a genuinely 3D up/down
search can still be unreachable and is omitted rather than replaced with a
floating fragment or an illegal long tour. On the supplied 105 MB
`test/test3.stl` stress model, the current medium profile samples 2,961 contacts
after automatic model lifting, retains 1,477 after spacing/density, and finds
298 complete plate-connected, angle-limited contacts. The full viewer export
contains 2,187,838 model triangles, 121,596 support triangles, and 3,218 layers.
Always inspect contacts
and sliced layers, especially for islands, internal cavities, fragile details,
and meshes with inconsistent triangle winding.

This limitation is confirmed by the supplied binaries, not guessed from the
UI. Photon Workshop delegates its bar-support algorithm to
`VoxSDKSupportGeneration.dll`:

* `VoxApi::SupportGeneratorBar::generateSupport @ 0x18000f750` converts the
  opaque `SupportParaBar` ABI into `SUPPORTVARIABLESBAR`, updates mesh topology,
  detects support regions, generates blocks, and returns a `SupportKernel`;
* `Support::SupportPrepare::detectSuportAreas @ 0x1800f70c0` performs the
  proprietary overhang/region pass;
* `VoxApi::SupportKernel::getSupportMesh @ 0x180013a60` exposes the final
  generated mesh;
* `FUN_1800b9900 @ 0x1800b9900` in `mainwindow.c` is the surrounding
  `AppWorker::supportModel` worker (confirmed by its log strings) and emits
  `modelSupported` when orchestration finishes.

The Ghidra output does not recover a stable declaration for the approximately
0x50-byte `SupportParaBar`, its dependent `VoxApi::Mesh` ownership ABI, or the
many fields copied into the roughly 0x150-byte support-variable object. Calling
the Windows C++ DLL directly from a portable Linux `.so` without those layouts
would be memory-unsafe, while translating only a few visible constants would
not reproduce Workshop exactly. Therefore the current native Rust fallback is
kept and is explicitly not described as VoxSDK parity. Exact parity requires
either the matching SDK headers/import library, or a separately validated
Windows bridge around these three exported APIs plus deterministic reference
outputs for Light/Medium/Heavy and tree support.

If `anycubicstudio viewer` cannot find NCSlicer, set `ANYCUBIC_VIEWER` to its
absolute path. The default search checks the slicer binary's directory,
`target/release/NCSlicer`, and `viewer/build/NCSlicer`. On Linux, the build
also links the old `anycubic-viewer` launch path to NCSlicer. The GUI
requires a graphical session and desktop OpenGL 3.3 or later. On Linux
with X11, if the initial graphics check fails, NCSlicer retries with Mesa
on the alternate GPU and then with Mesa software rendering. These settings
apply only to the current launch. If all attempts fail, the application
exits with code 8 before opening the scene. PWSZ generation itself is
headless and does not depend on Qt/OpenGL.

### Rust API

```rust
use anycubicstudio::slicer::{SlicerConfig, SupportShape, slice_file};

fn main() -> anycubicstudio::Result<()> {
    let mut config = SlicerConfig::default();
    config.transform.rotation_deg = [0.0, 0.0, 90.0];
    config.transform.translation_mm = [10.0, 0.0, 0.0];
    config.print.layer_height_mm = 0.05;
    config.supports.enabled = true;
    config.supports.auto_generate = true;
    config.supports.shape = SupportShape::Tapered;
    config.supports.tip_diameter_mm = 0.5;
    config.supports.trunk_diameter_mm = 1.2;
    config.supports.add_manual_point([4.0, -3.0, 18.0], None);

    let report = slice_file("model.step", "model.pwsz", &config)?;
    println!("{} layers, {:.3} ml", report.layer_count, report.estimated_volume_ml);
    Ok(())
}
```

Scale, move, rotate, exposure, lift, machine/profile values, automatic support
presets, and manual support contacts are represented in the public Rust API.
Hollowing and non-zero XY contour offset still return
`UnsupportedSlicerOption`; they are not silently ignored.

### Shared library / Bambu Studio integration

```bash
cargo build --release
```

This produces `target/release/libanycubicstudio.so`. The stable C interface is declared in [`include/anycubic_slicer.h`](include/anycubic_slicer.h):

```cpp
#include "anycubic_slicer.h"
#include <cstdio>

int main() {
    AnycubicSlicerConfig config;
    if (anycubic_slicer_default_config(&config) != 0)
        return 1;

    config.rotation_deg[2] = 90.0;
    config.supports_enabled = 1;
    config.supports_auto_generate = 1;
    config.support_shape = 3; /* branch */
    config.support_platform_thickness_mm = 1.0;
    config.support_platform_outset_mm = 3.0;
    config.support_reinforcement_enabled = 1;
    config.support_reinforcement_pattern = 1; /* 0 |-|, 1 |/|, 2 |X| */
    config.support_reinforcement_interval_mm = 12.0;
    config.support_reinforcement_max_span_mm = 15.0;
    config.support_reinforcement_thickness_mm = 0.8;
    if (anycubic_slicer_slice("model.step", "model.pwsz", &config) != 0) {
        std::fprintf(stderr, "%s\n", anycubic_slicer_last_error());
        return 1;
    }
}
```

For explicit contacts call `anycubic_slicer_slice_with_supports`. A `NAN`
`base_z_mm` asks the generator to find the nearest model surface below the
contact and then fall back to the build plate:

```cpp
#include "anycubic_slicer.h"
#include <cmath>

AnycubicSupportPoint points[] = {
    {{4.0, -3.0, 18.0}, NAN},
    {{12.0, 5.0, 24.0}, 0.0},
};

config.supports_enabled = 1;
config.supports_auto_generate = 0;
int result = anycubic_slicer_slice_with_supports(
    "model.stl", "model.pwsz", &config,
    points, sizeof(points) / sizeof(points[0]));
```

`support_shape` is `0` for cylinder, `1` for tapered, `2` for square, and `3`
for branch. New default configurations use branch.
The returned error code is zero on success. On failure, read the thread-local
message immediately with `anycubic_slicer_last_error()`.

Example link flags:

```bash
c++ example.cpp -Iinclude -Ltarget/release \
  -Wl,-rpath,"$PWD/target/release" -lanycubicstudio
```

For Bambu Studio, add the header and shared library to a small CMake target and
call the C ABI from the plate export action. With `OPENCASCADE_ROOT` configured,
STEP/IGES conversion runs in-process; without it the library starts `gmsh` as a
fallback. A future in-memory mesh ABI can avoid either CAD conversion path when
Bambu Studio already owns the tessellated mesh.

### Prepared test jobs

The requested local fixtures were generated with the M7 Pro profile and then
validated by both the strict project PWSZ parser and `unzip -t`:

| Output | Support decision | Result |
| --- | --- | --- |
| `test/core_last.pwsz` | `--supports medium`; the part is elevated and presents a large unsupported underside in the supplied orientation | 4,308 model triangles, 150 supports/18,000 support triangles, 1,320 layers, 42.243 ml estimate, 34,522,625 bytes |
| `test/trumna_last.pwsz` | `--supports none`; the part already lies on a broad flat face, and short edge supports were visually judged unnecessary | 880 model triangles, 0 supports, 320 layers, 11.748 ml estimate, 980,434 bytes |

SHA-256 checksums for the current files:

```text
aa63a22cd8173f4d9dd5f787303d844ead0a500ded3f16ba8e25931b2b44f179  test/core_last.pwsz
ccbb04a68b75774a34d1e27937094d96543fed702ff52eeffbad4f429f6c8c8e  test/trumna_last.pwsz
```

These jobs were not uploaded or started on the physical printer. In
particular, inspect all 150 contacts on `core_last` in the viewer before using
resin. Passing ZIP/binary validation proves container consistency, not that the
independent support placement is mechanically sufficient or that M7 Pro
firmware accepts the still-approximate volume grouping.

## Cloud Authentication

The program supports the same browser OAuth flow as Photon Workshop. It does
not accept or store an account password: credentials are entered only on the
Anycubic login page. To create or refresh a configuration:

```bash
cargo run -- cloud-login ./global_config.ini
```

The command opens the Anycubic page. After login, copy the final
`acpws://login?...` callback address (or only its `code`) back to the terminal.
For GUI use, select a config path and press `Log in / refresh account…`.

For scripts that open the browser separately:

```bash
cargo run -- cloud-login-url
printf '%s' '<ACPWS_CALLBACK>' | \
  cargo run -- cloud-login-complete ./global_config.ini
```

The resulting OAuth `accessToken` is saved with Unix mode `0600` where the
platform supports permissions. It is exchanged for a short-lived `XX-Token`:

```text
POST /v3/public/loginWithAccessToken
```

Typical file location on Windows:

```text
%LOCALAPPDATA%\ANYCUBIC\AnycubicPhotonWorkshop_V4.1.8\global_config.ini
```

An existing Workshop file is still accepted. When running from Linux with a
mounted Windows partition, provide its actual path. Do not copy
`global_config.ini` into the repository or expose its contents in logs.

The embedded `WORKSHOP_APP_SECRET` is a shared Photon Workshop application key, not a user secret. It is identical across accounts for this SDK version and is not derived from the user's password. The actual secrets are the `accessToken`, `XX-Token`, refresh token, and pre-signed upload URLs.

## Quick Start via CLI

Run all commands from the project root. In the examples below, replace values enclosed in angle brackets; do not type the brackets themselves.

The positional order is now uniform wherever the same values occur:

```text
<CONFIG> <PRINTER_ID> <OPERATION-SPECIFIC VALUE>
```

The public Rust methods follow the same rule: `printer_id` comes before a file,
Cloud file id, or project id.

### 1. Find the printer's Cloud ID

```bash
cargo run -- cloud-status <PATH_TO_GLOBAL_CONFIG.INI>
```

Detailed Cloud status:

```bash
cargo run -- cloud-status-detail <PATH_TO_GLOBAL_CONFIG.INI>
```

### 2. Validate a PWSZ file locally

This command does not send anything over the network:

```bash
cargo run -- pwsz <FILE.PWSZ>
```

Check the printer model, LCD resolution, build-area dimensions, and layer count.

The file extension alone does not guarantee compatibility; the application must perform this validation before issuing a start command.

### 3. Upload a file

```bash
cargo run -- cloud-upload \
  <PATH_TO_GLOBAL_CONFIG.INI> \
  <PRINTER_ID> \
  <FILE.PWSZ>
```

The command reserves storage space, performs the file `PUT`, registers the Cloud file, and calls `sendFile`. It **does not start printing**. Save the printed `cloud_file_id`.

### 4. Wait for the file to be parsed

```bash
cargo run -- cloud-inspect <PATH_TO_GLOBAL_CONFIG.INI>
```

Before starting, the target file should have a non-zero `gcode_id` and a completed `parse_status`. Do not poll the Cloud more often than once every few seconds because the server applies rate limiting.

### 5. Start printing

```bash
cargo run -- cloud-start \
  <PATH_TO_GLOBAL_CONFIG.INI> \
  <PRINTER_ID> \
  <CLOUD_FILE_ID> \
  [--resin-preheating on|off] \
  [--automatic-resin-feed on|off] \
  [--stirring-minutes 0..60] \
  [--intelligent-release on|off] \
  [--failure-detection on|off] \
  [--light-off-compensation on|off] \
  [--smart-speed on|off] \
  [--automatic-top-up on|off] \
  [--platform-offset-compensation on|off] \
  [--camera-timelapse on|off] \
  [--ai-detection on|off]
```

Omitted options use the same defaults as the GUI: failure detection and
light-off compensation on, everything else off. A stirring value of `0`
disables stirring.

A successful response contains a `msgid`, but this only indicates that the Cloud accepted the command. To confirm that printing actually started, locate the newly created project.

For a one-layer PCB file, use the separate start mode only after removing the
build platform:

```bash
cargo run -- cloud-start-pcb \
  <PATH_TO_GLOBAL_CONFIG.INI> \
  <PRINTER_ID> \
  <CLOUD_FILE_ID>
```

This sends all confirmed editable M7 Pro preparation flags as zero, including
automatic resin feeding and heating. It does not and cannot disable
firmware-controlled homing or non-editable checks. The command also fails
closed unless Cloud reports the target printer online and in the observed idle
state.

To light only one of the firmware's built-in diagnostic patterns without
starting a print project or issuing a Z command:

```bash
cargo run -- cloud-exposure-start \
  <PATH_TO_GLOBAL_CONFIG.INI> <PRINTER_ID> <1|2|4> <SECONDS>

cargo run -- cloud-exposure-stop \
  <PATH_TO_GLOBAL_CONFIG.INI> <PRINTER_ID>
```

This diagnostic command cannot display a Gerber/PWSZ layer. The start command
is limited to 300 seconds by the client and refuses to run unless the target
printer is observed online and idle.

### 6. Monitor the project state

```bash
cargo run -- cloud-projects <PATH_TO_GLOBAL_CONFIG.INI>
```

Find the new project using its `printer_id`, `gcode_id`, and filename. The safe
pause/resume/stop commands resolve this project automatically, so normal CLI
usage does not require copying its `id`. The field is still useful for
monitoring and advanced explicit control. Never substitute `cloud_file_id` or
`gcode_id` for a `project_id`.

### 7. Pause, resume, and cancel

```bash
cargo run -- cloud-pause \
  <PATH_TO_GLOBAL_CONFIG.INI> <PRINTER_ID>

cargo run -- cloud-resume \
  <PATH_TO_GLOBAL_CONFIG.INI> <PRINTER_ID>

cargo run -- cloud-stop \
  <PATH_TO_GLOBAL_CONFIG.INI> <PRINTER_ID>
```

Each command first lists recent projects for the printer. It sends the order
only when exactly one project has a known active status and no completion
timestamp. It refuses to act when there are no active projects, multiple
candidates, or an unknown non-terminal status.

For advanced use, an exact project can still be controlled explicitly:

```bash
cargo run -- cloud-pause-project  <CONFIG> <PRINTER_ID> <PROJECT_ID>
cargo run -- cloud-resume-project <CONFIG> <PRINTER_ID> <PROJECT_ID>
cargo run -- cloud-stop-project   <CONFIG> <PRINTER_ID> <PROJECT_ID>
```

After sending a control command, run `cloud-projects` again and monitor the state transition. A `msgid` alone does not guarantee that the operation has completed.

## CLI Command Reference

| Command                                           | Purpose                                         | Effect                 |
| ------------------------------------------------- | ----------------------------------------------- | ---------------------- |
| `cargo run --`                                    | Search for LAN printers via SSDP for 10 seconds | Read-only              |
| `cargo run -- <HOST> <INFO_PORT>`                 | `GET http://HOST:PORT/info`                     | Read-only              |
| `cargo run -- pwsz <FILE>`                        | Validate PWSZ metadata                          | Local, read-only       |
| `pwsz-viewer-scene <PWSZ> <ACV>`                  | Decode an existing job's layers for the Viewer  | Local file creation    |
| `cargo run --release -- slice <INPUT> <PWSZ>`     | Slice STL/3MF/STEP/IGES or an SVG mask           | Local file creation    |
| `slicer-default-config <JSON>`                    | Write the complete default slicer configuration | Local file creation    |
| `viewer <MODEL> [SLICE_OPTIONS]`                  | Generate a temporary scene and inspect it        | Local GUI/read-only    |
| `viewer-scene <MODEL> <ACV> [SLICE_OPTIONS]`      | Export the internal viewer scene without a GUI   | Local file creation    |
| `gui [OBJECT ...]`                                | Open the unified model/PCB plate editor          | Local GUI; buttons may invoke Cloud |
| `project-viewer-scene <JSON> <ACV>`               | Export a unified scene for inspection             | Local file creation    |
| `project-object-viewer-scene <JSON> <INDEX> <ACV>` | Export one selectable object in the common alignment frame | Local file creation |
| `project-model-viewer-scene <JSON> <INDEX> <ACV>` | Export transformed mesh only, without slicing/support generation | Local file creation |
| `project-slice <JSON> <PWSZ>`                     | Slice a serialized model/PCB scene                | Local file creation    |
| `project-slice-with-viewer <JSON> <PWSZ> <ACV>`   | Prepare once and write both the job and matching layer scene | Local file creation |
| `pcb-default-config <JSON>`                       | Write the default PCB exposure configuration      | Local file creation    |
| `pcb-viewer-scene <GERBER> <ACV> [PCB_OPTIONS]`   | Compose Gerber/DRL and export exact LCD preview    | Local file creation    |
| `pcb-slice <GERBER> <PWSZ> [PCB_OPTIONS]`         | Create a one-layer PCB photoresist exposure job    | Local file creation    |
| `cloud-login <CONFIG>`                            | Browser OAuth login; save token without collecting a password | Modifies local config |
| `cloud-login-url`                                 | Print Workshop's OAuth authorization URL          | Read-only              |
| `cloud-login-complete <CONFIG> [CALLBACK_OR_CODE]` | Exchange OAuth callback/code and save the token   | Modifies local config  |
| `cloud-status <CONFIG>`                           | List Cloud printers                             | Read-only              |
| `cloud-status-detail <CONFIG>`                    | List printers and detailed status               | Read-only              |
| `cloud-inspect <CONFIG>`                          | Show recent Cloud files and projects            | Read-only              |
| `cloud-file-status <CONFIG> <FILE_ID>`            | Read one uploaded file's parse state            | Read-only              |
| `cloud-slice-info <CONFIG> <GCODE_ID>`            | Read Cloud slice metadata for a parsed file      | Read-only              |
| `cloud-projects <CONFIG>`                         | Show recent projects and their states           | Read-only              |
| `cloud-upload <CONFIG> <PRINTER_ID> <FILE>`       | Upload and deliver a file without starting it   | Modifies Cloud storage |
| `cloud-start <CONFIG> <PRINTER_ID> <FILE_ID> [PRINT_OPTIONS]` | Start a file with Workshop print-function flags, `order_id=1` | Active command |
| `cloud-start-pcb <CONFIG> <PRINTER_ID> <FILE_ID>` | Start a PCB file with confirmed editable preparation flags disabled | Active command |
| `cloud-exposure-start <CONFIG> <PRINTER_ID> <1\|2\|4> <SECONDS>` | Run a built-in LCD pattern, `order_id=301` | Active UV command |
| `cloud-exposure-stop <CONFIG> <PRINTER_ID>`       | Stop the built-in LCD test, `order_id=302`      | Active command         |
| `cloud-pause <CONFIG> <PRINTER_ID>`               | Safely resolve and pause the active project     | Active command         |
| `cloud-resume <CONFIG> <PRINTER_ID>`              | Safely resolve and resume the active project    | Active command         |
| `cloud-stop <CONFIG> <PRINTER_ID>`                | Safely resolve and cancel the active project    | Active command         |
| `cloud-*-project <CONFIG> <PRINTER_ID> <PROJECT_ID>` | Explicit advanced project control            | Active command         |

For `cloud-status`, `cloud-status-detail`, `cloud-inspect`, and `cloud-upload`, you can optionally pass a different HTTPS API root as the final argument. The default is:

```text
https://cloud-universe.anycubic.com/p/p/workbench/api
```

## Cloud Project States

Numeric values should be preserved in logs in their original form, since Anycubic may extend the enum in future firmware versions.

| `print_status` | Observed/externally confirmed meaning |
| -------------: | ------------------------------------- |
|            `1` | printing                              |
|            `2` | complete                              |
|            `3` | cancelled                             |
|            `4` | downloading                           |
|            `5` | checking                              |
|            `6` | preheating                            |
|            `7` | slicing                               |
|            `9` | levelling                             |

On the tested M7 Pro, `device_status = 1` meant **online**, while `is_printing = 1` meant **free/idle**. These are Cloud status codes, not JSON booleans.

## Using It as a Rust Library

### Reading Cloud state

```rust
use anycubicstudio::cloud::CloudClient;

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let cloud = CloudClient::from_global_config(
        r"C:\path\to\global_config.ini",
    )?;

    for printer in cloud.list_printers().await? {
        println!(
            "id={:?} model={:?} online={:?} print_state={:?}",
            printer.id,
            printer.model,
            printer.device_status,
            printer.is_printing,
        );
    }

    for project in cloud.list_projects(20).await? {
        println!(
            "project={} printer={:?} progress={:?} status={:?}",
            project.id,
            project.printer_id,
            project.progress_percent,
            project.print_status,
        );
    }

    Ok(())
}
```

### Uploading and controlling

```rust
use anycubicstudio::cloud::CloudClient;

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let cloud = CloudClient::from_global_config(
        r"C:\path\to\global_config.ini",
    )?;

    let printer_id = 123_456;

    // Uploads and sends the file to the printer, but does not start printing.
    let transfer = cloud
        .upload_pwsz_to_printer(printer_id, "job.pwsz")
        .await?;

    println!("cloud_file_id={}", transfer.cloud_file_id);

    // The operations below actively control the hardware. They are left
    // commented out so that copying this example cannot start the printer.
    //
    // Before calling start, the application should validate the file model,
    // wait for Cloud parsing to complete, and obtain explicit user confirmation:
    //
    // let ack = cloud
    //     .start_cloud_print(printer_id, transfer.cloud_file_id)
    //     .await?;
    //
    // println!("start accepted: {}", ack.message_id);
    //
    // Safe high-level calls resolve exactly one active project themselves:
    // cloud.pause_active_cloud_print(printer_id).await?;
    // cloud.resume_active_cloud_print(printer_id).await?;
    // cloud.stop_active_cloud_print(printer_id).await?;
    //
    // Explicit project-id variants remain available for advanced clients:
    // let project_id = 123_456_789_u64;
    // cloud.stop_cloud_print(printer_id, project_id).await?;

    Ok(())
}
```

In a real application, do not execute pause/resume/stop consecutively. After each command, wait for the corresponding report or project state change, and implement a timeout followed by a state re-check.

## LAN API

Workshop sends the following SSDP request:

```text
UDP 239.255.255.250:1900
ST: ac:3dprinter:lcd
```

If the printer responds, the sequence is:

```text
discover()
  → LOCATION / GET /info
  → authenticate(location, did)
  → decrypted LanInfo
  → Printer::connect(LanInfo)
  → MQTT/TLS query/control/report
```

Minimal example after obtaining the selected network interface's `host`, `port`, and MAC address:

```rust
use std::time::Duration;

use anycubicstudio::{
    Printer,
    commands::Command,
    discovery::{authenticate, fetch_location_info},
    protocol::workshop_did_from_mac,
    status::PrintProgress,
};

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let http = reqwest::Client::builder()
        .timeout(Duration::from_secs(10))
        .build()?;

    let location = fetch_location_info(&http, "192.168.1.100", 18910).await?;
    let did = workshop_did_from_mac([0x02, 0x00, 0x00, 0x00, 0x00, 0x01]);

    let lan_info = authenticate(&http, &location, &did).await?;

    let printer = Printer::connect(lan_info).await?;

    let msgid = printer.query(Command::print_query()).await?;

    let reply = printer
        .wait_for_msgid(&msgid, Duration::from_secs(10))
        .await?;

    println!("progress={:?}", PrintProgress::from_report(&reply));

    // LanInfo contains active MQTT credentials. Do not persist or print
    // the entire structure.

    printer.disconnect().await?;

    Ok(())
}
```

Port `18910` above is only an example. Use the port provided in the SSDP `LOCATION`; the library intentionally does not guess it. Workshop's fallback MQTT port is `8883`, but an explicit port from `LanInfo.broker` takes precedence.

### Confirmed LAN commands

| Constructor                              | MQTT `type`     | `action`    | Purpose                                           |
| ---------------------------------------- | --------------- | ----------- | ------------------------------------------------- |
| `Command::status_query()`                | `status`        | `query`     | General status                                    |
| `Command::lan_info_query()`              | `lanInfo`       | `query`     | LAN information                                   |
| `Command::print_query()`                 | `print`         | `query`     | Print status                                      |
| `Command::peripherie_query()`            | `peripherie`    | `query`     | Peripherals                                       |
| `Command::light_query()`                 | `light`         | `query`     | Light status                                      |
| `Command::auto_operation_status()`       | `autoOperation` | `getStatus` | Automatic functions/telemetry                     |
| `Command::signal_strength_query()`       | `properties`    | `read`      | Wi-Fi signal strength                             |
| `Command::connection_properties_query()` | `properties`    | `read`      | Connection property                               |
| `Command::pause()`                       | `print`         | `pause`     | Pause                                             |
| `Command::resume()`                      | `print`         | `resume`    | Resume                                            |
| `Command::stop()`                        | `print`         | `stop`      | Stop                                              |
| `Command::light(bool)`                   | `light`         | `control`   | Light control                                     |
| `Command::start_print(...)`              | `print`         | `start`     | Start a LAN print with explicitly supplied fields |

`Command::start_print` does not fill in unknown `task_mode`, `filetype`, or `project_type` values. The caller must obtain them from a verified source.

## Error Handling and Monitoring

All library methods return `anycubicstudio::Result<T>`. The main error variants are:

* `Http`, `Io`, `Mqtt`, `MqttConnection` — transport errors;
* `Timeout`, `Disconnected` — waiting for a report timed out or the connection was lost;
* `Cloud` — the server rejected a Cloud request;
* `BootstrapRejected` — the printer rejected LAN bootstrap;
* `Protocol` — a required field is missing or an operation is unsafe;
* `Json`, `Zip`, `Base64` — corrupted or malformed data.

Recommended Cloud monitoring loop:

1. Save the `msgid` of the command that was sent.
2. Poll `list_projects()` at a reasonable interval with a timeout.
3. Match the project using `printer_id`, `gcode_id`, and timestamp together.
4. Do not treat HTTP 200 as proof that the physical operation was performed.
5. After `stop`, wait for `print_status = 3` or a confirmed idle state.
6. After a network error, re-read the current state before blindly repeating an active command.

For LAN, use `Printer::reports()` and `Printer::wait_for_msgid()`. Older firmware versions may not return a `msgid`; in that case, a timeout means **"not confirmed"**, not necessarily **"not executed."**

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

Reverse-engineering details, function addresses, and JSON packets are documented in `PROTOCOL.md`. Slicer format and PWSZ analysis are documented in `SLICER.md`.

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
* GUI model/artwork selection, camera-relative drag transforms, CAD-style
  screen-space box selection, and undo/redo are implemented. Manual support
  contacts are still entered numerically; ray-picked support placement and
  project save/load are not implemented yet.
* GUI `Auto layout` is rectangular shelf packing from transformed bounds, not contour-aware nesting. It does not rotate parts to optimise plate usage.
* Hollowing, drain holes, broad solid/voxel mesh reconstruction, and XY contour
  compensation are not implemented yet. The existing repair is deliberately
  limited to coincident 3D vertices/duplicate triangles and small paired 2D
  contour cracks.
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

## SLA support audit: parameters, preview, and results

### How to use

Select a model → Supports → Support script and one of the factory profiles:
Light, Medium, or Heavy. Parameters are grouped as in Photon Workshop:
Anchors, Connection, Bar, Base, and Advance. The former experimental GUI
fields—Straight/Branch, Cross-section style, Distribution, Load analysis, and
separate bracing variants—have been removed. The CLI still preserves the
low-level parameters for project compatibility, but they are not presented as
Workshop interface elements.

The wheel scrolls the panel when it is over an unfocused field. To change a
number with the wheel, click the field first. Dimension steps are 0.1 mm;
Density is **1 contact/cm²**, not millimetres or a percentage. Contact depth is
limited to −1…+1 mm. A negative value leaves a physical gap, so that support
will not attach to the model by itself. Normal printing requires positive
contact.

For reproducible random placement, choose `random` and set Random seed. The
same seed, geometry, and settings produce the same placement. `uniform` uses a
regular grid with a step of `sqrt(100 / Density)` mm. Density applies to the XY
projection of suitable lower surfaces. The actual support count can be lower
because of offsets, base diameter, collisions, and routing limits, or higher
because mandatory islands are added. Density=0 disables additional grid
contacts but does not disable mandatory islands.

```bash
# Low-level CLI variant of the factory Medium profile (these extra fields are hidden in the GUI).
target/release/anycubicstudio slice test/test.stl /tmp/workshop-sample.pwsz \
  --supports medium --support-structure branch \
  --support-density 8 --support-distribution random --support-seed 42 \
  --support-contact-offset 0.3 --support-penetration 0.15

# Straight square supports without adaptive diameter changes.
target/release/anycubicstudio slice test/test.stl /tmp/straight-sample.pwsz \
  --supports medium --support-structure straight --support-shape square \
  --support-pillar-angle 0 --support-adaptive-diameter off
```

### What is synchronized

The source of the built-in presets is `SupportConfig::named_preset` in Rust.
The GUI receives them through `anycubic_support_presets_json`, so it does not
contain a second size table. Custom presets and settings preserve the complete
support JSON. The preview passes the same JSON to
`anycubic_support_preview_json` and renders the triangles produced by the same
functions used for slicing. For braces, the first support is copied in full,
so the second one is identical.

| Setting | Actual behavior / important limitation |
| --- | --- |
| Density / distribution / seed | Physical spacing and reproducible placement; preview-plane points use the same sampler. |
| Overhang threshold | Selects lower faces by normal; Adaptive density favors more horizontal overhangs. |
| Contact edge offset | Minimum distance from the boundary of a suitable surface; internal STL seams are not treated as edges. Mandatory islands may bypass this offset. |
| Tip shape / diameter / depth / length | Controls the actual contact shape. `tapered` tip remains only as the legacy `cone` alias; the standalone option was removed from the GUI. |
| Tip direction | Automatic contacts preserve the STL/STEP face normal; tip and penetration follow it and remain perpendicular to the surface. For a manual XYZ point, the normal comes from the nearest triangle through the BVH; the vertical fallback is used only when the point is not near the model. |
| Tip angle | Opening angle limited by the carrier radius; after that radius is reached, increasing the angle may no longer change the shape. The field is hidden for sphere tips. |
| Cross-section / base diameter / base height | Change the actual support bodies, including Straight and Branch bases. Base size is not silently multiplied by the preset type. |
| Branch children / reach / merge / angle / length | Limit a local two-level hierarchy; when merging is impossible, other contacts receive separate roots. An unrestricted recursive tree is not implemented yet. |
| Rounded nodes | Nodes use the maximum radius of incident branches and connectors change thickness smoothly; round sections merge with spherical nodes. Square keeps faceted connections. |
| Automatic trunk scaling / adaptive diameter | Can increase the main trunk up to Maximum trunk diameter; therefore Pillar diameter is the input value, not a guaranteed final diameter. |
| Bracing / raft | Choose `|-|`, `|/|`, or `|X|` directly in Supports → Bar without a separate mini-editor. Minimum Area may have gaps only between feet; each Base always receives a solid raft pad from Z=0 to Plate height. |
| Max unsupported length | Currently limits the vertical brace interval and the search radius for inclined Straight supports. It is **not** a mechanical stability calculation for a long single trunk. |
| Islands / thin features / suction / load | Uses the complete model and layers; a simple preview plane does not reproduce every condition of a particular model. Suction is a warning, not automatic drain creation. |
| Avoid visible surfaces | Geometrically favors lower horizontal surfaces over inclined ones; it does not analyze visibility from the current camera. |
| Validate printability | Checks final coordinates and degenerate triangles and reports uncovered mandatory contacts; it is not a physical resin or peel simulation. |

When a support cannot be built, the preview reports it instead of showing an
empty platform. Parameters that require the full model (islands, cavities, and
load centers) should be checked after Slice. Uncovered mandatory contacts are
now counted separately from the total support count: successfully creating an
archive does not guarantee sufficient support for every island.

PWSZ stores the result: layer contours, the service scene, and exposure/motion
parameters. Support algorithm settings are not a recoverable parametric tree in
this format. Synchronization verification means that the archive contains
sections of the generated geometry; for further editing, keep the source
scene/JSON rather than only the PWSZ file.

### Preset fidelity boundaries

The built-in scripts are Light, Medium, and Heavy. Medium uses **2.2 mm trunk
bottom width and 0.2 mm minimum contact width**. Heavy uses **2.2 mm and
0.35 mm**. These values agree with the screenshots and the saved Windows user
configuration. The three `Final_Print` scenes also use the Heavy values.
Light retains the factory settings. The native geometry still differs from
TreeSupportLib for some models and options.

### Compatibility and checks

GUI settings are stored in `supports/defaultV4`. Panel schema version 6
migrates the default to the verified Medium profile. Custom presets remain
available. Scene JSON keeps the full Workshop block under `supports.workshop`.
Legacy `tree`/`hybrid` values are read as Branch, `shape=branch` as a round
section, and `tip_shape=tapered` as Cone. The CLI options `--support-type` and
`--support-density-percent` now provide an explicit replacement hint instead of
being silently ignored. Legacy JSON fields `support_type`,
`support_density_percent`, and `spacing_mm` remain compatibility metadata; when
working directly with legacy Rust JSON, set `density_per_cm2` explicitly.
Workshop scripts use `anchorDistance`. Passing an old dimensional
`--support-*` CLI override switches that invocation to legacy settings.

The fixed C ABI struct addresses the legacy support parameters. Use the JSON
interface for the complete Workshop configuration. Recompile older `.so`
consumers with the current `include/anycubic_slicer.h`. Preview JSON
functions return a library-owned string valid until the next support JSON call
on the same thread; the caller must not free it.

```bash
# Run the library tests with two test threads.
cargo test --lib -- --test-threads=2
cargo build --release -j 2
cmake --build viewer/build --parallel 2
QT_QPA_PLATFORM=offscreen target/release/NCSlicer \
  --smoke-support-preview test/test.stl
```

Regression tests check density on a plane of known area, seed handling,
tessellation independence, offsets, branch-free Straight supports, actual
sections, contact-depth sign, identical preview pairs, all built-in presets,
JSON ↔ C ABI, and exact PWSZ segment matches against prepared sections for both
structures and three slices. The GUI smoke test checks the unfocused wheel,
preset-value persistence, and asynchronous updates of actual geometry. It does
not replace testing the main OpenGL window on real GPU hardware.

Base rendering in the mini-preview uses a per-pixel depth buffer rather than
sorting polygons by average depth. Smoothing is applied to the complete frame
with supersampling ≥2×; this removes dark diagonal seams on flat bases and
incorrect face overlap. The frame is cached until geometry or DPI changes.
The GUI smoke test also checks independence from triangle order and the absence
of gaps along the shared diagonal of two coplanar faces.

Reference run `test/test3.stl` with the old experimental configuration: 347
contacts, 499,892 support triangles, and 3,218 layers; full export took about
22 seconds while tests were running concurrently. This is not a strict
benchmark. A significant open issue remains: current diagnostics report only
**2/170 mandatory contacts reached**. This is therefore a format and generation
test, **not a confirmed print-ready profile**. Island points and local routing
on this complex model require further verification. When this warning appears,
the GUI opens Rust API output and marks the result `Support review required`
instead of hiding the issue behind a successful file export.

## Returning to Workshop logic: current stage

The installed `/mnt/C/Program Files/AnycubicPhotonWorkshop/` and
`test/test1.pwscene` have been inspected. A detailed analysis with function
addresses, original Light/Medium/Heavy values, file structure, and open
questions is available in
[workshop-support-reconstruction.md](docs/workshop-support-reconstruction.md).

Linux applies the recovered local branch merge, including three 3D search
radii, selection of an existing trunk, and attachment height based on the
minimum angle above XY. The generator also builds base plates from support
roots, preserves raft perforations in PWSZ, and can add a companion trunk to
a tall isolated support. Exact contact selection, full tree topology, Project
Area and some Advance filters still require reconstruction.

Rafts use the original perforation pattern by default. Enable **Honeycomb
perforation** in **Supports → Advance** to use a honeycomb for six-sided holes.
In this mode, `Hole interval` sets the thickness between facing sides. The
setting is saved per model and in custom support presets, and applies to both
the Viewer and exported PWSZ layers.

### Opening and comparing a Workshop project

Open or drop a `.pwscene` in Viewer. The importer reads the meshes embedded in
the archive, places each instance at its saved position and orientation, and
loads the recovered support settings per model. Import accepts either the 4.1
or 4.2 model records and checks the archive signature independently of the
version text. It reports skipped records in Rust API output. If several
readable build plates contain models, select one in the import dialog. An empty
Viewer also loads the available basic resin and layer settings. The Rust engine
reconstructs saved support graphs locally. For the original layer contours,
open the corresponding Workshop `.pwsz` in another Viewer window.

New models use the editable Heavy profile with a 2.2 mm lower trunk diameter
and a 1.6 mm upper diameter. Imported projects retain their saved values.
Click or drag a visible support, brace or raft to select or move its model.
Linked instances can be selected independently. Manual support placement and
punching still target the model surface.

Use **File → Save project** to save the active 3D plate as an editable PWSCENE.
The archive embeds the meshes, part visibility and placement, printer settings,
and compatible Workshop support graphs. Custom support settings are retained
for NCSlicer. PCB artwork is outside the native 3D project format.

```bash
ref='/mnt/C/Users/amper/Desktop/Final_Print/9.11.pwscene'
target/release/anycubicstudio workshop-scene-plates "$ref"
target/release/anycubicstudio workshop-scene-import "$ref" /tmp/workshop-plate.json
target/release/anycubicstudio workshop-scene-graph "$ref" 0 > /tmp/workshop-node0.json
target/release/anycubicstudio workshop-scene-save /tmp/workshop-plate.json /tmp/edited.pwscene
target/release/anycubicstudio project-slice /tmp/workshop-plate.json /tmp/linux-plate.pwsz
```

For archives with several populated plates, pass `--plate ID` to
`workshop-scene-import`. The exported JSON references the original archives and
stores the member index as `workshop_node`, so keep the PWSCENE reachable.
`workshop-scene-graph` exports contacts, tree nodes, and braces in current
plate coordinates, with their archived IDs, edge connectivity, and merge flags.
Use the node's archive member index as the argument. The archived graph and
regenerated geometry can differ. On `PROJ_PRINT/FINAL_PRINT/9.11.pwscene`,
the archived graph has 604 contacts and Linux regeneration produced 510.
The [support audit](docs/workshop-support-audit.md) compares both paths against
the Windows print jobs. Check warnings about missing island contacts before printing.

The rounded connector between a tip and a branch or direct trunk is structural.
`Ball Contact` still controls the shape at the end that touches the model.
See the [reverse-engineering notes](docs/workshop-support-reconstruction.md)
for the recovered Workshop geometry and the remaining differences.

For `test/BOSCH_12V_BATTERY_CHRG_5.3mf`, contour assembly now keeps the same
representative for repeated intersections, and the mesh weld preserves distinct
faces that snap to the same coordinates. The model slices at 0.05 mm with 125
Heavy supports and 1,372 layers. A valid output archive can still carry
printability warnings, including the suction-cup warning in this example.
Shells with unresolved open contours still fail with the layer number and
coordinates.

### What can already be checked

```bash
# Build the shared library and CLI; no printer requests are made.
cargo build --release --offline --lib --bins

# All original factory parameters, in Light / Medium / Heavy order.
target/release/anycubicstudio workshop-support-factory \
  '/mnt/C/Program Files/AnycubicPhotonWorkshop/support_type/support_config.json'

# Settings and support-graph statistics for a saved project.
target/release/anycubicstudio workshop-support-reference test/test1.pwscene

# Includes the real user PWSCENE rather than fixtures only.
cargo test --release --offline --lib slicer::workshop -- --include-ignored
```

The first object in `test1.pwscene` contains 1,519 contacts and tree records,
586 braces, and a source model with 1,008,196 triangles. The graph stores merge
flags, so the record count is not the number of independent trunks. It contains
Heavy-like settings with a lower trunk thickness of 2.2 mm instead of the
factory 1.6 mm. The second object has no supports.

Rust API in `slicer::workshop`:

- `FactoryLibrary::read(path)` — factory groups with their original field names;
- `read_reference(path)` — typed TreeGroup values from PWSCENE nodes;
- `ReferenceMesh::read(path, id)` — indexed model in its local coordinates,
  without assumptions about transforms;
- `FactoryPreset::merge_rules()`, `MergeRules::attachment()`, and `merge_pivot()` —
  local-merge arithmetic from `FUN_18007cec0`, used by the Workshop routing
  path.

ZIP reading is size-limited, and archive files are not extracted to disk. Mesh
indices, identifiers, graph references, and coordinates are checked. Unknown
TreeGroup fields are preserved, and the round trip is compared with the original
JSON.

### Real-time and mini-preview

Live support generation is incremental per model. Support edits, rotation,
scale and changes to Z queue only affected models. Edits are coalesced for
220 ms and superseded work is cancelled. Pure X/Y movement translates the
ready automatic supports and raft in the viewport, including while dragging.
A move that would take the supports outside the build area queues a new route
for that model. Manual contacts use plate coordinates, so a move of a model
with manual contacts queues a fresh result.

Viewer's **Slice** uses the same Rust session as the live preview. It verifies
the model source, shape, layer height, build area and support settings before
reusing a support result. The 512 MiB cache drops intermediate routing data
and model sections before evicting ready support geometry. This allows a
large plate to retain its generated supports even when some model sections
must be recomputed. Slice still assembles and validates the final layers and
writes the PWSZ. **Rust API Output** logs the counts of reused and generated
supports. Viewer keeps its existing display meshes for unchanged sources and
loads the final layer contours, supports and per-model lift from Slice. An
external CLI selected with `ANYCUBICSTUDIO_CLI` slices in its own process.

Model preview and Rust use the same absolute rotation and scale. After a tilt,
both recalculate the bounds from the transformed vertices and place the lowest
point at the configured Z offset plus the automatic support lift, when active.
Live preview keeps the support lift from the current result through X/Y moves.
Workshop-style automatic supports require a real underside for each top contact
and clear the other model walls on the way to it. The router checks nearby
branches and trunks, allowing adjoining branches to share their own junction.
The branch transition is rounded at that junction. Warnings in the live report
and slice output identify mandatory contacts for which no valid route was found.

When a Supports field receives focus, the mini-preview appears again to the
right and below the field. It uses the current generator's mesh emitters,
updates asynchronously, does not take focus, and hides when focus leaves. The
full model continues recalculating independently. The small sample does not
replace checking every contact and collision in the actual model.

```bash
cmake --build viewer/build -j 2
QT_QPA_PLATFORM=offscreen target/release/NCSlicer \
  --smoke-live test/test.stl
```

On `test/16.11.pwscene` with 61 models, an offscreen Viewer run took about
14 ms to apply a 1 mm X translation to a small model without queuing any live
generation. Rotating that model took 0.50 s through the editor, including the
220 ms debounce. Export after the X move reused all 61 support results and
produced 628 layers in 6.4 s through the editor. These timings depend on the
machine and on which part of the plate is cached.

The live API accepts `changed_object_ids` to return previews for a subset of
the complete plate. `anycubic_live_slice` exports from the same session and
reports how many support results were reused. The request fields, staging and
cancellation contract are defined in [anycubic_slicer.h](include/anycubic_slicer.h).

The next stage is porting contact regions, primary trees, merge/collision logic,
and emitters, followed by switching the panel to confirmed original fields.
Further decompilation is not currently required; comparison projects with clean
factory Light, Medium, and Heavy profiles and no manual changes would be useful.
