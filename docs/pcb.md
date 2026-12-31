# PCB artwork and exposure masks

[← NCSlicer](../README.md) · [Polarity](#coordinate-composition-and-polarity) · [CLI](#pcb-cli-workflow) · [Desktop](#pcb-workflow-in-the-gui)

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

## Example board

Open the included [Gerber artwork](../test/test.gbr) and
[Excellon drill file](../test/test.drl) together from the repository root.

```bash
./target/release/NCSlicer test/test.gbr test/test.drl
```

Select both objects in **Parts** and use the **TOP** face of the view cube
to check alignment. Click **Slice** to write a local PWSZ and inspect the
single exposure layer. The dark circles in the mask show the drill openings.

| Selected artwork and drills | Exposure layer |
| :---: | :---: |
| [![Gerber outlines and Excellon drills](images/gerber.png)](images/gerber.png) | [![PCB mask after slicing](images/pcb-mask.png)](images/pcb-mask.png) |

## Coordinate composition and polarity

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

## PCB CLI workflow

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

## PCB workflow in the GUI

Use the same top `Import…` action as for STEP/STL/3MF, or drag KiCad `.gbr` and
`.drl` files into the window. Every source becomes an independently selectable
row in `Parts`; its physical contour is also visible and pickable in
the 3D view. Move, Z rotation, uniform XY scale, X/Y mirror, multi-selection,
layout and `Delete` use the common scene controls.

When only Gerber/DRL-compatible objects are selected, the **Layer** tab exposes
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

## Why RERF is not a no-motion custom LCD path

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
