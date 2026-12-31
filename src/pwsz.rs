//! Reader for the ZIP-based PWSZ print-job container.
//!
//! This module reads the parts proved by a real PWSZ file and the 4.1.8
//! writer/reader code. Native `pwszImg` members contain sorted vector segments,
//! not PNG images or LCD-sized bitmaps.

use std::{
    collections::HashMap,
    fs::File,
    io::{BufWriter, Read, Seek, Write},
    path::Path,
};

use serde::Deserialize;
use serde_json::{Map, Value};
use zip::ZipArchive;

use crate::error::{Error, Result};
use crate::slicer::{
    PrintConfig,
    estimate::{PrintEstimates, layer_exposure, layer_overhead},
    viewer_scene::write_print_estimates,
};

const MACHINE_PROFILE: &str = "anycubic_photon_resins.pwsp";
const PRINT_INFO: &str = "print_info.json";
const LAYERS: &str = "layers_controller.conf";
const SOFTWARE_INFO: &str = "software_info.conf";
const LCD_FUNCTION: &str = "lcd_function.json";
const LAYER_PREFIX: &str = "layer_images/layer_";
const PREVIEW_PREFIX: &str = "preview_images/preview_";

/// A PWSZ job held in an ordinary ZIP archive.
pub struct PwszArchive<R: Read + Seek> {
    archive: ZipArchive<R>,
    metadata: PwszMetadata,
}

impl PwszArchive<File> {
    /// Opens a PWSZ file from disk. No print or network operation is made.
    pub fn open(path: impl AsRef<Path>) -> Result<Self> {
        Self::from_reader(File::open(path)?)
    }
}

impl<R: Read + Seek> PwszArchive<R> {
    /// Opens a PWSZ archive from any seekable source, such as an in-memory
    /// cursor. The source must be a valid ZIP archive.
    pub fn from_reader(reader: R) -> Result<Self> {
        let mut archive = ZipArchive::new(reader)?;
        let metadata = PwszMetadata::read_from(&mut archive)?;
        Ok(Self { archive, metadata })
    }

    pub fn metadata(&self) -> &PwszMetadata {
        &self.metadata
    }

    /// Reads the exact stored bytes of a layer image. The returned bytes are
    /// the *uncompressed ZIP member*; they are still in native `pwszImg`
    /// representation and are not a PNG or raw LCD bitmap.
    pub fn read_layer(&mut self, index: u32) -> Result<PwszLayerImage> {
        let path = format!(
            "{LAYER_PREFIX}{index}.{}",
            self.metadata.machine.key_image_format
        );
        let mut file = self.archive.by_name(&path)?;
        let mut bytes = Vec::with_capacity(file.size() as usize);
        file.read_to_end(&mut bytes)?;
        Ok(PwszLayerImage { index, bytes })
    }

    /// Reads a preview image. In the observed format previews are regular PNG
    /// files, but the method deliberately returns their original bytes.
    pub fn read_preview(&mut self, index: u32) -> Result<Vec<u8>> {
        let path = format!("{PREVIEW_PREFIX}{index}.png");
        let mut file = self.archive.by_name(&path)?;
        let mut bytes = Vec::with_capacity(file.size() as usize);
        file.read_to_end(&mut bytes)?;
        Ok(bytes)
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PwszViewerReport {
    pub layer_count: u32,
    pub contour_count: u64,
    pub segment_count: u64,
    pub output_bytes: u64,
    pub build_volume_mm: [f64; 3],
    pub layer_height_mm: f64,
    pub bottom_layers: u32,
    pub bottom_exposure_s: f64,
    pub exposure_s: f64,
    pub lift_height_mm: f64,
    pub lift_speed_mm_s: f64,
    pub off_time_s: Option<f64>,
    pub single_layer_job: bool,
}

#[derive(Debug, Clone, Copy, Default)]
struct ArchivedPrintSettings {
    layer_height_mm: Option<f64>,
    bottom_layers: Option<u32>,
    bottom_exposure_s: Option<f64>,
    exposure_s: Option<f64>,
    lift_height_mm: Option<f64>,
    lift_speed_mm_s: Option<f64>,
    off_time_s: Option<f64>,
}

fn active_resin(machine: &MachineExtern) -> Option<&Value> {
    let active_name = machine.active_resins.first()?;
    machine
        .user_resins
        .iter()
        .chain(&machine.factory_resins)
        .find(|resin| {
            resin.pointer("/property/name").and_then(Value::as_str) == Some(active_name.as_str())
        })
}

fn archived_print_settings(parameters: &Value) -> ArchivedPrintSettings {
    let finite = |name: &str| {
        parameters
            .get(name)
            .and_then(Value::as_f64)
            .filter(|value| value.is_finite())
    };
    ArchivedPrintSettings {
        layer_height_mm: finite("zthick").filter(|value| *value > 0.0),
        bottom_layers: parameters
            .get("bott_layers")
            .and_then(Value::as_u64)
            .and_then(|value| u32::try_from(value).ok()),
        bottom_exposure_s: finite("bott_time").filter(|value| *value >= 0.0),
        exposure_s: finite("exposure_time").filter(|value| *value >= 0.0),
        lift_height_mm: finite("zup_height").filter(|value| *value >= 0.0),
        lift_speed_mm_s: finite("zup_speed").filter(|value| *value > 0.0),
        off_time_s: finite("off_time").filter(|value| *value >= 0.0),
    }
}

pub(crate) fn workshop_print_config(profile: &[u8]) -> Result<crate::slicer::PrintConfig> {
    let machine: MachineProfile = serde_json::from_slice(profile)?;
    Ok(active_resin(&machine.machine_extern)
        .map(resin_print_config)
        .unwrap_or_default())
}

pub(crate) fn workshop_factory_print_configs(
    profile: &str,
) -> Result<Vec<crate::slicer::PrintConfig>> {
    let machine: MachineProfile = serde_json::from_str(profile)?;
    Ok(machine
        .machine_extern
        .factory_resins
        .iter()
        .map(resin_print_config)
        .collect())
}

fn resin_print_config(resin: &Value) -> crate::slicer::PrintConfig {
    let slice = &resin["slicepara"];
    let ext = &resin["slice_extpara"];
    let property = &resin["property"];
    let stored = archived_print_settings(slice);
    let defaults = crate::slicer::PrintConfig::default();
    let nonnegative =
        |object: &Value, key: &str| object[key].as_f64().filter(|v| v.is_finite() && *v >= 0.0);
    let integer =
        |object: &Value, key: &str| object[key].as_u64().and_then(|v| u32::try_from(v).ok());
    let enabled = |object: &Value, key: &str| {
        object[key]
            .as_bool()
            .unwrap_or_else(|| integer(object, key).is_some_and(|v| v != 0))
    };
    let name = |key: &str, default: String| {
        property[key]
            .as_str()
            .filter(|v| !v.trim().is_empty() && !v.contains('@'))
            .map(str::to_owned)
            .unwrap_or(default)
    };
    let motion = |prefix: &str, fallback: [crate::slicer::MotionStep; 2]| {
        std::array::from_fn(|i| {
            let stage = &ext["multi_state_paras"][format!("{prefix}_{i}")];
            crate::slicer::MotionStep {
                height: nonnegative(stage, "height").unwrap_or(fallback[i].height),
                up_speed: nonnegative(stage, "up_speed").unwrap_or(fallback[i].up_speed),
                down_speed: nonnegative(stage, "down_speed").unwrap_or(fallback[i].down_speed),
            }
        })
    };
    let shrinkage_scale = ["x", "y", "z"].map(|axis| {
        nonnegative(&ext["material_scale_xyz"], axis)
            .filter(|v| (0.000_01..=9.99).contains(v))
            .unwrap_or(1.0)
    });
    crate::slicer::PrintConfig {
        layer_height_mm: stored.layer_height_mm.unwrap_or(defaults.layer_height_mm),
        bottom_layers: stored.bottom_layers.unwrap_or(defaults.bottom_layers),
        bottom_exposure_s: stored
            .bottom_exposure_s
            .unwrap_or(defaults.bottom_exposure_s),
        exposure_s: stored.exposure_s.unwrap_or(defaults.exposure_s),
        lift_height_mm: stored.lift_height_mm.unwrap_or(defaults.lift_height_mm),
        lift_speed_mm_s: stored.lift_speed_mm_s.unwrap_or(defaults.lift_speed_mm_s),
        off_time_s: stored.off_time_s.unwrap_or(defaults.off_time_s),
        retract_speed_mm_s: nonnegative(slice, "zdown_speed").filter(|v| *v > 0.0),
        wait_before_lift_s: nonnegative(slice, "wait_before_lift").unwrap_or(0.0),
        wait_after_lift_s: nonnegative(slice, "wait_after_lift").unwrap_or(0.0),
        bottom_off_time_s: nonnegative(slice, "bott_off_time"),
        bottom_wait_before_lift_s: nonnegative(slice, "bott_wait_before_lift").unwrap_or(0.0),
        bottom_wait_after_lift_s: nonnegative(slice, "bott_wait_after_lift").unwrap_or(0.0),
        two_stage_motion: enabled(ext, "multi_state_used"),
        normal_motion: motion("normal", defaults.normal_motion),
        bottom_motion: motion("bott", defaults.bottom_motion),
        transition_layers: integer(ext, "transition_layercount").unwrap_or(0),
        anti_alias: integer(slice, "anti_count")
            .filter(|v| (1..=4).contains(v))
            .unwrap_or(1),
        random_erode_shell: enabled(slice, "use_random_erode"),
        shrinkage_scale,
        release_film: name("film_name", defaults.release_film),
        setting_name: name("setting_name", defaults.setting_name),
        resin_brand: name("brand_name", defaults.resin_brand),
        resin_name: name("resin_name", defaults.resin_name),
        resin_density_g_ml: nonnegative(property, "density").unwrap_or(defaults.resin_density_g_ml),
        resin_price: nonnegative(property, "price").unwrap_or(defaults.resin_price),
        resin_volume_ml: nonnegative(property, "volume").unwrap_or(defaults.resin_volume_ml),
        currency: name("currency", defaults.currency),
    }
}

/// Converts a sliced PWSZ job into the lightweight ACV scene consumed by the
/// GUI. PWSZ has no editable source mesh, so the resulting scene contains only
/// the exact layer contours and the machine build volume.
pub fn export_viewer_scene(
    input: impl AsRef<Path>,
    output: impl AsRef<Path>,
) -> Result<PwszViewerReport> {
    export_viewer_scene_with_print_config(input, output).map(|(report, _)| report)
}

/// Also returns the complete active print profile when present in the archive.
pub fn export_viewer_scene_with_print_config(
    input: impl AsRef<Path>,
    output: impl AsRef<Path>,
) -> Result<(PwszViewerReport, Option<crate::slicer::PrintConfig>)> {
    let output = output.as_ref();
    let mut job = PwszArchive::open(input)?;
    let machine = job.metadata.machine.clone();
    let resin = active_resin(&job.metadata.machine_extern);
    let archived_settings = resin
        .and_then(|value| value.get("slicepara"))
        .map(archived_print_settings)
        .unwrap_or_default();
    let print_config = resin.map(resin_print_config);
    let indices = job.metadata.layer_indices.clone();
    let parameters = job
        .metadata
        .layers
        .paras
        .iter()
        .map(|parameter| (parameter.layer_index, parameter.clone()))
        .collect::<HashMap<_, _>>();
    let mut file = BufWriter::with_capacity(1024 * 1024, File::create(output)?);
    file.write_all(b"ACVSCN1\0")?;
    write_u32(&mut file, 1)?;
    for size in [
        machine.print_xsize,
        machine.print_ysize,
        machine.print_zsize,
    ] {
        write_f32(&mut file, size as f32)?;
    }
    write_u32(&mut file, 0)?; // no model triangles are stored by PWSZ
    write_u32(&mut file, 0)?; // support contours are already merged into layers
    write_u32(&mut file, indices.len() as u32)?;
    let mut contour_count = 0_u64;
    let mut segment_count = 0_u64;
    for &index in &indices {
        let parameter = parameters.get(&index).ok_or(Error::Protocol(
            "PWSZ layer image has no matching layer parameters",
        ))?;
        let layer = job.read_layer(index)?;
        let header = layer.header()?;
        let segments = layer.segments()?;
        let contours = contours_from_segments(&segments, header.contour_count)?;
        let z = parameter.layer_minheight + parameter.layer_thickness * 0.5;
        write_f32(&mut file, z as f32)?;
        write_u32(&mut file, contours.len() as u32)?;
        for contour in &contours {
            write_u32(&mut file, contour.len() as u32)?;
            for point in contour {
                write_f32(&mut file, point[0])?;
                write_f32(&mut file, point[1])?;
            }
        }
        contour_count += contours.len() as u64;
        segment_count += segments.len() as u64;
    }
    let estimates = archived_estimates(
        &job.metadata.print_info,
        print_config.as_ref(),
        indices.iter().map(|index| &parameters[index]),
    );
    write_print_estimates(&mut file, &estimates)?;
    file.flush()?;
    let first = job
        .metadata
        .layers
        .paras
        .first()
        .ok_or(Error::Protocol("PWSZ contains no layer parameters"))?;
    let last = job
        .metadata
        .layers
        .paras
        .last()
        .ok_or(Error::Protocol("PWSZ contains no layer parameters"))?;
    let normal_exposure = last.exposure_time;
    let bottom_layers = job
        .metadata
        .layers
        .paras
        .iter()
        .take_while(|parameter| (parameter.exposure_time - normal_exposure).abs() > f64::EPSILON)
        .count() as u32;
    let report = PwszViewerReport {
        layer_count: job.metadata.layers.count,
        contour_count,
        segment_count,
        output_bytes: std::fs::metadata(output)?.len(),
        build_volume_mm: [
            machine.print_xsize,
            machine.print_ysize,
            machine.print_zsize,
        ],
        layer_height_mm: archived_settings
            .layer_height_mm
            .unwrap_or(first.layer_thickness),
        bottom_layers: archived_settings.bottom_layers.unwrap_or(bottom_layers),
        bottom_exposure_s: archived_settings
            .bottom_exposure_s
            .unwrap_or(first.exposure_time),
        exposure_s: archived_settings.exposure_s.unwrap_or(normal_exposure),
        lift_height_mm: archived_settings
            .lift_height_mm
            .unwrap_or_else(|| first.zup_height.unwrap_or(0.0)),
        lift_speed_mm_s: archived_settings
            .lift_speed_mm_s
            .unwrap_or_else(|| first.zup_speed.unwrap_or(0.0)),
        off_time_s: archived_settings.off_time_s,
        single_layer_job: job.metadata.layers.count == 1,
    };
    Ok((report, print_config))
}

fn archived_estimates<'a>(
    info: &PrintInfo,
    print: Option<&PrintConfig>,
    layers: impl ExactSizeIterator<Item = &'a LayerParameters>,
) -> PrintEstimates {
    let archived_time = info.print_time.or_else(|| {
        info.sub_estimated_infos
            .iter()
            .filter_map(|item| item.estimated_time)
            .max()
    });
    let resin_ml = info.volume.or_else(|| {
        let mut amounts = info
            .sub_estimated_infos
            .iter()
            .filter_map(|item| item.estimated_volume);
        amounts.next().map(|first| first + amounts.sum::<f64>())
    });
    let count = layers.len();
    let mut elapsed = 0.0;
    let mut cumulative = layers
        .map(|layer| {
            let mut exposure = layer.exposure_time;
            let overhead = if let Some(print) = print {
                let bottom = layer.layer_index < print.bottom_layers;
                // The controller stores the base exposure when firmware
                // handles the transition. Preserve explicit per-layer values.
                if !bottom && (exposure - print.exposure_s).abs() < 1e-5 {
                    exposure = layer_exposure(print, layer.layer_index);
                }
                layer_overhead(print, bottom)
            } else if let (Some(height), Some(speed)) = (layer.zup_height, layer.zup_speed) {
                if speed > 0.0 {
                    2.0 * height / speed
                } else {
                    0.0
                }
            } else {
                0.0
            };
            let duration = exposure + overhead;
            if duration.is_finite() {
                elapsed += duration.max(0.0);
            }
            elapsed
        })
        .collect::<Vec<_>>();
    // Preserve the archived total, which can include printer-specific
    // timing. Apportion it using the duration of each layer.
    if let Some(total) = archived_time {
        for (i, seconds) in cumulative.iter_mut().enumerate() {
            let fraction = if elapsed > 0.0 {
                *seconds / elapsed
            } else {
                (i + 1) as f64 / count as f64
            };
            *seconds = fraction * total as f64;
        }
    }
    let mut layer_seconds = cumulative
        .into_iter()
        .map(|seconds| seconds.round() as u64)
        .collect::<Vec<_>>();
    if let (Some(last), Some(total)) = (layer_seconds.last_mut(), archived_time) {
        *last = total;
    }
    PrintEstimates {
        layer_seconds,
        resin_ml,
    }
}

fn coordinate_key(value: f32) -> u32 {
    if value == 0.0 { 0 } else { value.to_bits() }
}

fn point_key(point: [f32; 2]) -> [u32; 2] {
    [coordinate_key(point[0]), coordinate_key(point[1])]
}

fn contours_from_segments(
    segments: &[PwszSegment],
    expected_contours: u32,
) -> Result<Vec<Vec<[f32; 2]>>> {
    if segments
        .iter()
        .flat_map(|segment| segment.start.into_iter().chain(segment.end))
        .any(|value| !value.is_finite())
    {
        return Err(Error::Protocol("PWSZ layer contains a non-finite point"));
    }
    let directed = segments
        .iter()
        .map(|segment| {
            if segment.direction {
                (segment.start, segment.end)
            } else {
                (segment.end, segment.start)
            }
        })
        .collect::<Vec<_>>();
    let mut outgoing = HashMap::<[u32; 2], Vec<usize>>::new();
    for (index, (start, _)) in directed.iter().enumerate() {
        outgoing.entry(point_key(*start)).or_default().push(index);
    }
    let mut used = vec![false; directed.len()];
    let mut contours = Vec::with_capacity(expected_contours as usize);
    for first in 0..directed.len() {
        if used[first] {
            continue;
        }
        let start = directed[first].0;
        let mut current = start;
        let mut edge = first;
        let mut contour = Vec::new();
        loop {
            if used[edge] {
                return Err(Error::Protocol("PWSZ contour reuses a segment"));
            }
            used[edge] = true;
            let (edge_start, edge_end) = directed[edge];
            if point_key(edge_start) != point_key(current) {
                return Err(Error::Protocol("PWSZ contour has disconnected segments"));
            }
            // Cancel a backtrack inside a longer contour too.
            if contour.last().is_some_and(|&p| point_key(p) == point_key(edge_end)) {
                contour.pop();
            } else if point_key(edge_start) != point_key(edge_end) {
                contour.push(edge_start);
            }
            current = edge_end;
            if point_key(current) == point_key(start) {
                break;
            }
            let incoming = [edge_end[0] - edge_start[0], edge_end[1] - edge_start[1]];
            edge = outgoing
                .get(&point_key(current))
                .and_then(|candidates| {
                    candidates
                        .iter()
                        .copied()
                        .filter(|index| !used[*index])
                        .max_by(|left, right| {
                            contour_continuation(incoming, directed[*left])
                                .total_cmp(&contour_continuation(incoming, directed[*right]))
                                .then_with(|| right.cmp(left))
                        })
                })
                .ok_or(Error::Protocol("PWSZ contour is not closed"))?;
            if contour.len() > segments.len() {
                return Err(Error::Protocol("PWSZ contour traversal did not terminate"));
            }
        }
        // At a shared support seam the directed walk can leave a closed
        // A -> B -> A pair, or a single edge collapsed by f32 rounding.
        // Both have zero winding at every pixel. Open chains still fail above.
        if contour.len() >= 3 {
            contours.push(contour);
        }
    }
    // Workshop sometimes emits two directed contours that touch at one exact
    // float vertex. The segment stream carries no contour delimiter, so either
    // pairing at that zero-area junction is geometrically equivalent while it
    // can change the reconstructed contour count by one. Keep the header count
    // as an allocation hint and preserve every directed edge instead of
    // rejecting an otherwise valid Workshop archive.
    Ok(contours)
}

fn contour_continuation(incoming: [f32; 2], edge: ([f32; 2], [f32; 2])) -> f32 {
    let outgoing = [edge.1[0] - edge.0[0], edge.1[1] - edge.0[1]];
    let denominator = (incoming[0] * incoming[0] + incoming[1] * incoming[1]).sqrt()
        * (outgoing[0] * outgoing[0] + outgoing[1] * outgoing[1]).sqrt();
    if denominator == 0.0 {
        -1.0
    } else {
        (incoming[0] * outgoing[0] + incoming[1] * outgoing[1]) / denominator
    }
}

fn write_u32(output: &mut impl Write, value: u32) -> std::io::Result<()> {
    output.write_all(&value.to_le_bytes())
}

fn write_f32(output: &mut impl Write, value: f32) -> std::io::Result<()> {
    output.write_all(&value.to_le_bytes())
}

/// Metadata and index collected from the PWSZ members.
#[derive(Debug, Clone)]
pub struct PwszMetadata {
    pub machine: MachineType,
    pub machine_extern: MachineExtern,
    pub print_info: PrintInfo,
    pub layers: LayerController,
    /// `software_info.conf` is JSON in the observed PWSZ sample.
    pub software_info: Value,
    /// Optional because old files may precede this writer member.
    pub lcd_function: Option<Value>,
    /// All ZIP member names in central-directory order.
    pub entries: Vec<ArchiveEntry>,
    pub layer_indices: Vec<u32>,
    pub preview_indices: Vec<u32>,
}

impl PwszMetadata {
    fn read_from<R: Read + Seek>(archive: &mut ZipArchive<R>) -> Result<Self> {
        let profile: MachineProfile = read_json(archive, MACHINE_PROFILE)?;
        let print_info = read_json(archive, PRINT_INFO)?;
        let layers: LayerController = read_json(archive, LAYERS)?;
        let software_info = read_json(archive, SOFTWARE_INFO)?;
        let lcd_function = read_json_optional(archive, LCD_FUNCTION)?;

        let entries = (0..archive.len())
            .map(|index| {
                let file = archive.by_index(index)?;
                Ok(ArchiveEntry {
                    name: file.name().to_owned(),
                    uncompressed_size: file.size(),
                    compressed_size: file.compressed_size(),
                })
            })
            .collect::<Result<Vec<_>>>()?;

        let extension = format!(".{}", profile.machine_type.key_image_format);
        let mut layer_indices = entries
            .iter()
            .filter_map(|entry| parse_index(&entry.name, LAYER_PREFIX, &extension))
            .collect::<Vec<_>>();
        layer_indices.sort_unstable();

        let mut preview_indices = entries
            .iter()
            .filter_map(|entry| parse_index(&entry.name, PREVIEW_PREFIX, ".png"))
            .collect::<Vec<_>>();
        preview_indices.sort_unstable();

        if layers.count != layers.paras.len() as u32 {
            return Err(Error::Protocol(
                "layers_controller count does not match its parameter array",
            ));
        }
        if layers.count != layer_indices.len() as u32 {
            return Err(Error::Protocol(
                "layers_controller count does not match layer image entries",
            ));
        }

        Ok(Self {
            machine: profile.machine_type,
            machine_extern: profile.machine_extern,
            print_info,
            layers,
            software_info,
            lcd_function,
            entries,
            layer_indices,
            preview_indices,
        })
    }
}

/// ZIP central-directory information; this makes no claim about a member's
/// internal data format.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ArchiveEntry {
    pub name: String,
    pub uncompressed_size: u64,
    pub compressed_size: u64,
}

#[derive(Debug, Clone, Deserialize)]
struct MachineProfile {
    machine_type: MachineType,
    machine_extern: MachineExtern,
}

/// LCD/build-volume data read from `machine_type`.
#[derive(Debug, Clone, Deserialize)]
pub struct MachineType {
    pub name: String,
    pub key_suffix: String,
    pub key_image_format: String,
    pub res_x: u32,
    pub res_y: u32,
    pub xy_pixel: f64,
    pub xy_pixel_y: f64,
    pub print_xsize: f64,
    pub print_ysize: f64,
    pub print_zsize: f64,
    #[serde(default)]
    pub max_file_version: Option<u32>,
    #[serde(default)]
    pub raster_segments_capacity: Option<u32>,
    #[serde(default)]
    pub raster_antialiasing: Option<u32>,
    #[serde(flatten)]
    pub extra: Map<String, Value>,
}

/// Printer-specific resin and firmware-calculation data. Unknown fields are
/// deliberately retained instead of being discarded during reverse engineering.
#[derive(Debug, Clone, Deserialize)]
pub struct MachineExtern {
    pub alias: String,
    #[serde(default)]
    pub active_resins: Vec<String>,
    #[serde(default)]
    pub factory_resins: Vec<Value>,
    #[serde(default)]
    pub user_resins: Vec<Value>,
    #[serde(flatten)]
    pub extra: Map<String, Value>,
}

#[derive(Debug, Clone, Deserialize)]
pub struct PrintInfo {
    #[serde(default)]
    pub cost: Option<f64>,
    #[serde(default)]
    pub currency: Option<String>,
    #[serde(default)]
    pub model_layers_count: Option<u32>,
    #[serde(default)]
    pub print_time: Option<u64>,
    #[serde(default)]
    pub volume: Option<f64>,
    #[serde(default)]
    pub weight: Option<f64>,
    #[serde(default)]
    pub sub_estimated_infos: Vec<EstimatedInfo>,
    #[serde(flatten)]
    pub extra: Map<String, Value>,
}

#[derive(Debug, Clone, Deserialize)]
pub struct EstimatedInfo {
    #[serde(default)]
    pub estimated_cost: Option<f64>,
    #[serde(default)]
    pub estimated_cost_currency: Option<String>,
    #[serde(default)]
    pub estimated_time: Option<u64>,
    #[serde(default)]
    pub estimated_volume: Option<f64>,
    #[serde(default)]
    pub estimated_weight: Option<f64>,
    #[serde(default)]
    pub model_layers_count: Option<u32>,
    #[serde(flatten)]
    pub extra: Map<String, Value>,
}

#[derive(Debug, Clone, Deserialize)]
pub struct LayerController {
    pub count: u32,
    pub paras: Vec<LayerParameters>,
    #[serde(flatten)]
    pub extra: Map<String, Value>,
}

/// Per-layer motion and exposure values as written in `layers_controller.conf`.
#[derive(Debug, Clone, Deserialize)]
pub struct LayerParameters {
    pub layer_index: u32,
    pub layer_minheight: f64,
    pub layer_thickness: f64,
    pub exposure_time: f64,
    #[serde(default)]
    pub zup_height: Option<f64>,
    #[serde(default)]
    pub zup_speed: Option<f64>,
    #[serde(flatten)]
    pub extra: Map<String, Value>,
}

/// The uncompressed body of `layer_images/layer_<n>.pwszImg`.
#[derive(Debug, Clone, PartialEq)]
pub struct PwszLayerImage {
    pub index: u32,
    pub bytes: Vec<u8>,
}

impl PwszLayerImage {
    /// Parses and validates the recovered little-endian vector header.
    pub fn header(&self) -> Result<PwszImageHeader> {
        PwszImageHeader::parse(&self.bytes)
    }

    /// Returns the binary segment stream, validating both footer magic values.
    pub fn segments(&self) -> Result<Vec<PwszSegment>> {
        let header = self.header()?;
        if header.encoding != 1 {
            return Err(Error::Protocol(
                "pwszImg uses an unsupported non-binary segment encoding",
            ));
        }
        let segment_bytes = (header.segment_count as usize)
            .checked_mul(PwszSegment::LEN)
            .ok_or(Error::Protocol("pwszImg segment byte count overflows"))?;
        let expected_len = header
            .header_len
            .checked_add(segment_bytes)
            .and_then(|length| length.checked_add(8))
            .ok_or(Error::Protocol("pwszImg total byte count overflows"))?;
        if self.bytes.len() != expected_len {
            return Err(Error::Protocol(
                "pwszImg length does not match its segment count",
            ));
        }
        let footer = header.header_len + segment_bytes;
        if read_u32(&self.bytes, footer)? != 0x005d_2d2d
            || read_u32(&self.bytes, footer + 4)? != 0x007d_3d3d
        {
            return Err(Error::Protocol("invalid pwszImg footer magic"));
        }
        (0..header.segment_count as usize)
            .map(|index| {
                let offset = header.header_len + index * PwszSegment::LEN;
                Ok(PwszSegment {
                    start: [
                        read_f32(&self.bytes, offset)?,
                        read_f32(&self.bytes, offset + 4)?,
                    ],
                    end: [
                        read_f32(&self.bytes, offset + 8)?,
                        read_f32(&self.bytes, offset + 12)?,
                    ],
                    direction: self.bytes[offset + 16] != 0,
                })
            })
            .collect()
    }

    pub fn payload(&self) -> Result<&[u8]> {
        let header = self.header()?;
        Ok(&self.bytes[header.header_len..])
    }
}

/// Recovered header of native `pwszImg` data.
#[derive(Debug, Clone, PartialEq)]
pub struct PwszImageHeader {
    /// Bytes `7b 3d 3d 00` (`"{==\\0"`).
    pub magic: [u8; 4],
    /// Sum of contour shoelace products, i.e. signed area multiplied by two.
    pub signed_twice_area: f32,
    /// `min_x, min_y, max_x, max_y`, in millimetres around the platform centre.
    pub bounds: [f32; 4],
    pub auxiliary_indices: Vec<u32>,
    pub contour_count: u32,
    pub inner_magic: u32,
    pub inner_reserved: u32,
    pub segment_count: u32,
    /// `1` selects the observed 17-byte binary segment representation.
    pub encoding: u32,
    pub header_len: usize,
}

impl PwszImageHeader {
    /// Header length when the auxiliary index vector is empty (as in the
    /// supplied sample and files produced by the independent slicer).
    pub const LEN: usize = 48;

    fn parse(bytes: &[u8]) -> Result<Self> {
        if bytes.len() < Self::LEN {
            return Err(Error::Protocol(
                "pwszImg is shorter than its observed header",
            ));
        }
        let mut magic = [0; 4];
        magic.copy_from_slice(&bytes[..4]);
        if magic != [0x7b, 0x3d, 0x3d, 0] {
            return Err(Error::Protocol("invalid pwszImg outer magic"));
        }
        let signed_twice_area = read_f32(bytes, 4)?;
        let bounds = std::array::from_fn(|index| {
            let offset = 8 + index * 4;
            f32::from_le_bytes(bytes[offset..offset + 4].try_into().expect("fixed range"))
        });
        let auxiliary_count = read_u32(bytes, 24)? as usize;
        let header_len = Self::LEN
            .checked_add(auxiliary_count.saturating_mul(4))
            .ok_or(Error::Protocol("pwszImg header length overflows"))?;
        if bytes.len() < header_len {
            return Err(Error::Protocol("truncated pwszImg auxiliary vector"));
        }
        let auxiliary_indices = (0..auxiliary_count)
            .map(|index| read_u32(bytes, 28 + index * 4))
            .collect::<Result<Vec<_>>>()?;
        let base = 28 + auxiliary_count * 4;
        let contour_count = read_u32(bytes, base)?;
        let inner_magic = read_u32(bytes, base + 4)?;
        if inner_magic != 0x002d_2d5b {
            return Err(Error::Protocol("invalid pwszImg inner magic"));
        }
        let inner_reserved = read_u32(bytes, base + 8)?;
        let segment_count = read_u32(bytes, base + 12)?;
        let encoding = read_u32(bytes, base + 16)?;
        Ok(Self {
            magic,
            signed_twice_area,
            bounds,
            auxiliary_indices,
            contour_count,
            inner_magic,
            inner_reserved,
            segment_count,
            encoding,
            header_len,
        })
    }
}

/// One normalized polygon edge from a binary `pwszImg` stream.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PwszSegment {
    pub start: [f32; 2],
    pub end: [f32; 2],
    /// Preserves the original contour direction after endpoints were sorted by Y.
    pub direction: bool,
}

impl PwszSegment {
    pub const LEN: usize = 17;
}

fn read_u32(bytes: &[u8], offset: usize) -> Result<u32> {
    let value = bytes
        .get(offset..offset + 4)
        .ok_or(Error::Protocol("truncated pwszImg integer"))?;
    Ok(u32::from_le_bytes(value.try_into().expect("fixed range")))
}

fn read_f32(bytes: &[u8], offset: usize) -> Result<f32> {
    Ok(f32::from_bits(read_u32(bytes, offset)?))
}

fn read_json<R: Read + Seek, T: for<'de> Deserialize<'de>>(
    archive: &mut ZipArchive<R>,
    name: &str,
) -> Result<T> {
    let mut file = archive.by_name(name)?;
    Ok(serde_json::from_reader(&mut file)?)
}

fn read_json_optional<R: Read + Seek>(
    archive: &mut ZipArchive<R>,
    name: &str,
) -> Result<Option<Value>> {
    match archive.by_name(name) {
        Ok(mut file) => Ok(Some(serde_json::from_reader(&mut file)?)),
        Err(zip::result::ZipError::FileNotFound) => Ok(None),
        Err(error) => Err(error.into()),
    }
}

fn parse_index(name: &str, prefix: &str, suffix: &str) -> Option<u32> {
    name.strip_prefix(prefix)?
        .strip_suffix(suffix)?
        .parse()
        .ok()
}

#[cfg(test)]
mod tests {
    use std::io::Cursor;

    use zip::{CompressionMethod, ZipWriter, write::SimpleFileOptions};

    use super::*;

    fn json_profile() -> &'static str {
        r#"{
            "machine_type": {
                "name":"Test", "key_suffix":"pwsz", "key_image_format":"pwszImg",
                "res_x":1, "res_y":1, "xy_pixel":1.0, "xy_pixel_y":1.0,
                "print_xsize":1.0, "print_ysize":1.0, "print_zsize":1.0
            },
            "machine_extern":{"alias":"Test"}
        }"#
    }

    #[test]
    fn reads_known_pwsz_members_and_decodes_the_layer_stream() {
        let mut writer = ZipWriter::new(Cursor::new(Vec::new()));
        let options = SimpleFileOptions::default().compression_method(CompressionMethod::Deflated);
        for (name, contents) in [
            (MACHINE_PROFILE, json_profile().as_bytes()),
            (PRINT_INFO, br#"{"print_time": 42}"# as &[u8]),
            (LAYERS, br#"{"count":1,"paras":[{"layer_index":0,"layer_minheight":0.0,"layer_thickness":0.05,"exposure_time":1.0}]}"# as &[u8]),
            (SOFTWARE_INFO, br#"{"version":"test"}"# as &[u8]),
            ("preview_images/preview_0.png", b"png" as &[u8]),
        ] {
            writer.start_file(name, options).unwrap();
            std::io::Write::write_all(&mut writer, contents).unwrap();
        }
        let mut layer = Vec::new();
        for value in [0x003d_3d7b_u32, 1.0_f32.to_bits()] {
            layer.extend_from_slice(&value.to_le_bytes());
        }
        for value in [1.0_f32, 2.0, 3.0, 4.0] {
            layer.extend_from_slice(&value.to_le_bytes());
        }
        for value in [0_u32, 1, 0x002d_2d5b, 0, 1, 1] {
            layer.extend_from_slice(&value.to_le_bytes());
        }
        for value in [1.0_f32, 2.0, 3.0, 4.0] {
            layer.extend_from_slice(&value.to_le_bytes());
        }
        layer.push(1);
        layer.extend_from_slice(&0x005d_2d2d_u32.to_le_bytes());
        layer.extend_from_slice(&0x007d_3d3d_u32.to_le_bytes());
        writer
            .start_file("layer_images/layer_0.pwszImg", options)
            .unwrap();
        std::io::Write::write_all(&mut writer, &layer).unwrap();
        let cursor = writer.finish().unwrap();
        let mut job = PwszArchive::from_reader(Cursor::new(cursor.into_inner())).unwrap();

        assert_eq!(job.metadata().layer_indices, [0]);
        assert_eq!(job.metadata().preview_indices, [0]);
        assert_eq!(job.metadata().print_info.print_time, Some(42));
        assert_eq!(job.read_preview(0).unwrap(), b"png");

        let image = job.read_layer(0).unwrap();
        let header = image.header().unwrap();
        assert_eq!(header.magic, [0x7b, 0x3d, 0x3d, 0]);
        assert_eq!(header.bounds, [1.0, 2.0, 3.0, 4.0]);
        assert_eq!(header.signed_twice_area, 1.0);
        assert_eq!(header.contour_count, 1);
        assert_eq!(
            image.segments().unwrap(),
            [PwszSegment {
                start: [1.0, 2.0],
                end: [3.0, 4.0],
                direction: true,
            }]
        );
    }

    #[test]
    fn a_closed_backtrack_at_a_support_joint_has_no_printable_area() {
        let edge = |start, end| PwszSegment { start, end, direction: true };
        let (a, b, c, d) = ([0., 0.], [1., 0.], [1., 1.], [2., 2.]);
        let segments = [edge(a,b), edge(b,c), edge(c,a), edge(c,d), edge(d,c)];
        let contours = contours_from_segments(&segments, 2).unwrap();
        assert_eq!(contours, [vec![a,b,c]]);
        assert!(contours_from_segments(&segments[..4], 2).is_err());
    }

    #[test]
    fn restores_directed_contours_from_y_sorted_layer_segments() {
        let segments = [
            PwszSegment {
                start: [0.0, 0.0],
                end: [1.0, 0.0],
                direction: true,
            },
            PwszSegment {
                start: [0.0, 0.0],
                end: [0.0, 1.0],
                direction: false,
            },
            PwszSegment {
                start: [1.0, 0.0],
                end: [1.0, 1.0],
                direction: true,
            },
            PwszSegment {
                start: [0.0, 1.0],
                end: [1.0, 1.0],
                direction: false,
            },
        ];
        let contours = contours_from_segments(&segments, 1).unwrap();
        assert_eq!(contours.len(), 1);
        assert_eq!(contours[0].len(), 4);
        assert_eq!(contours[0][0], [0.0, 0.0]);
    }
}
