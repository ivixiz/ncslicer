# PWSZ slicing and developer reference

[← NCSlicer](../README.md) · [Workflow](#recommended-local-workflow) · [CLI options](#slicer-cli-options) · [Scene API](#unified-scene-project-api) · [Rust API](#rust-api) · [C ABI](../include/anycubic_slicer.h)

The default profile targets **Anycubic Photon Mono M7 Pro** and uses the resin settings recovered from the supplied Workshop job: 0.05 mm layers, five 28 s bottom layers, 1.8 s normal exposure, and 8 mm lift at 6 mm/s.

```bash
cargo run --release -- slice \
  test/test.step \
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

![Layer 144 of a sliced impeller](images/layers.png)

## Recommended local workflow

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

## Camera performance on Workshop projects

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
cargo build --release --locked --lib --bins
cmake --build viewer/build --parallel 2
target/release/NCSlicer --smoke-navigation test/16.11.pwscene
```

OpenCascade supplies B-Rep tessellation for STEP and IGES. PWSCENE already
ships triangular meshes, so the Viewer derives its display geometry from them.

## Slicer performance and reproducible benchmarks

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

## Automatic resin-support system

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

## Slicer CLI options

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

## Unified scene project API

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
by a small fraction of one layer to avoid degenerate open contours. The legacy plate-only router requires a plate foundation. Workshop profiles
can also route internal supports to model surfaces. Manual contacts may
specify `BASE_Z` on a model.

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

## Rust API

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

## Shared library / Bambu Studio integration

```bash
cargo build --release
```

This produces `target/release/libanycubicstudio.so`. The stable C interface is declared in [`include/anycubic_slicer.h`](../include/anycubic_slicer.h):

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

## Prepared test jobs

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
