# Supports and Workshop projects

[← NCSlicer](../README.md) · [Manual contacts](#manual-support-editing) · [Presets](#support-scripts-and-preview) · [PWSCENE](#opening-and-comparing-a-workshop-project) · [Live preview](#real-time-and-mini-preview)

## Manual Support Editing

![Selected automatic contact points in the manual support editor](images/manual-supports.png)

Select a model and open **Support → Manual Support Editing**. When multiple
models are selected the editor isolates the most recently selected one.
Select contacts in the list or drag a rectangle in the viewport. The parameter
pages edit the selected contacts. The list includes generated points.

| Action | Input |
| --- | --- |
| Add a contact | Ctrl + click the model |
| Remove a contact | Shift + click the point |
| Reposition a contact | Alt + click the point, then Alt + click its new location |
| Delete the selected contacts | Delete or the list context menu |

Choose **Apply** to commit or **Cancel** to discard changes.

## Support scripts and preview

### How to use

Select a model, open **Support → Support script** and choose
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

For reproducible random placement with the legacy CLI options, use `--support-distribution random` and `--support-seed`. The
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
| Bracing / raft | Choose `\|-\|`, `\|/\|`, or `\|X\|` directly in Support → Bar without a separate mini-editor. Minimum Area may have gaps only between feet; each Base always receives a solid raft pad from Z=0 to Plate height. |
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

## Photon Workshop compatibility

The installed `/mnt/C/Program Files/AnycubicPhotonWorkshop/` and
`test/test1.pwscene` have been inspected. A detailed analysis with function
addresses, original Light/Medium/Heavy values, file structure, and open
questions is available in
[workshop-support-reconstruction.md](workshop-support-reconstruction.md).

Linux applies the recovered local branch merge, including three 3D search
radii, selection of an existing trunk, and attachment height based on the
minimum angle above XY. The generator also builds base plates from support
roots, preserves raft perforations in PWSZ, and can add a companion trunk to
a tall isolated support. Exact contact selection, full tree topology, Project
Area and some Advance filters still require reconstruction.

Rafts use the original perforation pattern by default. Enable **Honeycomb
perforation** in **Support → Advance** to use a honeycomb for six-sided holes.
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
ref='plate.pwscene'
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
The [support audit](workshop-support-audit.md) compares both paths against
the Windows print jobs. Check warnings about missing island contacts before printing.

The rounded connector between a tip and a branch or direct trunk is structural.
`Ball Contact` still controls the shape at the end that touches the model.
See the [reverse-engineering notes](workshop-support-reconstruction.md)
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
cancellation contract are defined in [anycubic_slicer.h](../include/anycubic_slicer.h).

The next stage is porting contact regions, primary trees, merge/collision logic,
and emitters, followed by switching the panel to confirmed original fields.
Further decompilation is not currently required; comparison projects with clean
factory Light, Medium, and Heavy profiles and no manual changes would be useful.
