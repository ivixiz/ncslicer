# NCSlicer desktop guide

[← NCSlicer](../README.md) · [Plate workflow](#plate-workflow) · [Linear Pattern](#linear-pattern) · [Camera controls](#camera-and-section-view) · [Device](#gui-cloud-workflow)

Build both the Rust engine and the Qt 6 frontend, then start the complete GUI:

```bash
cargo build --release
cmake -S viewer -B viewer/build -DCMAKE_BUILD_TYPE=Release
cmake --build viewer/build --parallel
target/release/anycubicstudio gui
```

## Linear Pattern

![A five by three grid of linked pinions](images/linear-pattern.png)

Open **Settings → Transform → Linear Pattern** below Scale. Select one 3D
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
Run `QT_QPA_PLATFORM=offscreen target/release/NCSlicer --smoke-pattern docs/examples/pinion.stl`
to check editing and undo/redo.

## Hollowing and drain holes

**Hollow/Punching** is below Linear Pattern in **Settings → Transform**. Apply creates an
inner shell with optional cavity filtering and BCC or FCC infill. In Punching
mode, click a selected model to cut a round hole and press Esc to leave the
mode. The edited mesh is used for slicing and saved inside the PWSCENE.

Hollow and Punching run in the native Rust backend. The geometry grid uses
the requested accuracy and a bounded number of samples. Imported PWSCENE
supports use the stored contact and routing graph when the saved placement
and support settings still apply.

## Import and regression checks

The examples use paths relative to the repository root. Several tests in the
development notes use additional local models. You can substitute files of the
same type. To open several objects together, pass their paths at startup.

```bash
target/release/anycubicstudio gui model.stl enclosure.step board-F_Cu.gbr \
  board-PTH.drl mask.svg existing-job.pwsz
```

To verify the complete import path without entering the GUI event loop, use
the viewer's non-interactive regression mode. It runs each real importer and
returns a non-zero status unless every supplied source becomes a scene object:

```bash
QT_QPA_PLATFORM=offscreen target/release/NCSlicer --smoke-import \
  test/test.step test/test.stl test/test.gbr test/test.drl test/test.pwsz
```

A successful run reports the number of imported files and scene objects.

The same mode can exercise snapshot history after a real import:

```bash
QT_QPA_PLATFORM=offscreen target/release/NCSlicer --smoke-history test/test.stl
```

It verifies both transform and print-setting Undo/Redo.

To check the live support generator, cache and edit handling, run

```bash
QT_QPA_PLATFORM=offscreen target/release/NCSlicer --smoke-live test/test.stl
```

The combined imported-PWSZ/model priority and drag acceptance have a separate
order-independent check:

```bash
QT_QPA_PLATFORM=offscreen target/release/NCSlicer \
  --smoke-pwsz-workflow test/test.pwsz test/test.stl
```

## Workspace and settings

Set `ANYCUBICSTUDIO_CLI=/absolute/path/to/anycubicstudio` if the CLI and
desktop executable live in different directories. NCSlicer uses the Rust
shared library for live work and calls the CLI for file operations.

The **Settings**, **Layers** and **Rust API output** docks can be moved
and reopened from **View**. **Parts** is the selection list inside
**Settings**. The build embeds toolbar icons from `viewer/icons` in the
executable.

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

The `Device` tab always shows a green `Success` or red `Fail` result and
keeps the complete CLI response immediately below it (for example the printer
ID, model, device/ready/printing state, progress and layer fields returned by
Cloud). A successful process with no parseable numeric printer ID is treated as
`Fail`, not as a detected device. Both `id=Some(609126)` and
`id=Some("609126")` forms are accepted.

## Unified scene architecture

All supported inputs follow one pipeline:

```text
source file
  → type-specific importer (CAD/STL/3MF, SVG/Gerber/Excellon, or PWSZ layers)
  → SceneObject { source_type, transform, visibility, supports, pcb }
  → one PreparedScene layer stream
  → ACV sliced preview and PWSZ writer
```

The Qt side owns one `std::vector<SceneObject>` and one `Parts`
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

## Plate workflow

1. Press `Import…`, pass paths on the command line, or drag any mixture of STL,
   mesh-3MF, STEP/STP, IGES/IGS, SVG, Gerber, Excellon DRL, and PWSZ into the window. All
   inputs appear in `Parts` and the same 3D scene. CAD uses native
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
   `Parts` stays synchronized and opens `Transform`. Ctrl/Shift-click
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
   snapping update the displayed placement immediately. Picking and box
   selection use the same live matrix; Rust consumes the stored absolute
   transforms and rebuilds exact geometry only when `Slice` is pressed. `Grid
   snap` and `Snap step` in `Print Zone` can disable snapping or replace the
   default 1 mm increment; the same step is used by the Move spin boxes.
4. In **Transform → Layout**, set model spacing, platform margins, the
   Z rotation step, placement order and starting position. **Layout Platform**
   and **Layout All** place visible, editable objects on the current plate.
   The editor preserves the original positions if it cannot find a layout.

5. Configure supports for selected 3D objects on the `Support` tab. The
   visible editor follows Photon Workshop 4.1.8: one Support script selector
   and the `Anchors`, `Connection`, `Bar`, `Base`, and `Advance` pages.
   Select **Light**, **Medium** or **Heavy** and choose **Generate support**.
   **Continuous update** schedules background changes. With it turned off,
   **Generate support** and **Slice** calculate supports on demand.
   The [support guide](supports.md) covers individual contacts and the
   [comparison](workshop-charger.md) shows differences from Photon Workshop.
   When a dimension editor has focus, a small preview shows its effect on a
   representative support. Click a field before using the mouse wheel to
   change its value.

   Editing after Slice removes only the separate prepared-model,
   sliced-support, and layer GPU tails; the imported editable model and its
   selection index are retained and become visible immediately.
   For faster editing, linked copies share source geometry and support data.
   Use **Break Copy Link** to configure one instance independently.

6. In `Print Zone`, configure the build volume, layer/exposure and lift
   values. The default volume is the recovered Photon Mono M7 Pro profile:
   **223.642 × 126.480 × 230 mm**, 13312 × 5120 pixels. The bed grid and the
   complete three-dimensional volume outline are rendered in the 3D view.
7. The tabs follow selection. Models expose **Support** and PCB objects
   expose **Layer**. With both selected, each edit affects compatible objects.
8. Press `Slice`. The first invocation asks for a PWSZ path; later invocations
   overwrite that same path without another dialog. Rust prepares geometry only
   once and writes both PWSZ and its matching viewer scene from that result.
   Importing a PWSZ makes its own path the output path: if editable models are
   also present, Slice replaces that imported archive with the newly generated
   job instead of asking for another name.
9. There is no separate 2D layer window. After Slice the selected cyan layer cross-section is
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
   Layers dock are available for live or sliced previews and
   independently control both meshes. 0% is invisible and 100% is opaque.
   `Esc` or the first `Ctrl+Z` exits the overlay without deleting the prepared PWSZ; a
   following `Ctrl+Z` performs normal Undo.
10. Press `Run` to upload the already prepared PWSZ and, after confirmation,
    start it. Run never invokes Slice implicitly. An imported PWSZ remains the
    explicit Run target while existing models are still unsliced; ordinary
    model edits hide its layer overlay but do not silently discard that file.

## Camera and section view

![An intact lattice shade and a section through its twin](images/section-view.png)

Use **Section View** on the canvas toolbar to look inside the mesh. Drag
the arrows to move the plane and the rings to rotate it. Hold Ctrl for
grid increments and 15° rotation steps. Click away to hide the handles.
The toolbar button toggles the cut and remembers the plane position.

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
| `Fit view` | frame the selection or the build volume |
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

With live supports or a sliced job, use **Layers → Opacity** to change
**Model** and **Supports** separately. Set both to 100% for a solid view. A value of 100% uses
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

## GUI Cloud workflow

On `Device`, select Photon Workshop's `global_config.ini` and enter the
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
`slice`, `project-slice`, or `pcb-slice` CLI command. For contact editing, see [Manual Support Editing](supports.md#manual-support-editing).
