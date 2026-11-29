use rayon::prelude::*;

use crate::Result;

use super::{MachineConfig, MotionStep, PrintConfig, SlicerConfig, geometry::LayerSlice};

pub(super) const VOLUME_STEP_MM: f32 = 0.2;
const RESIN_ALLOWANCE: f32 = 1.1;
const SUBPIXELS: f64 = 256.0;

pub(crate) struct PrintEstimates {
    pub layer_seconds: Vec<u64>,
    pub resin_ml: Option<f64>,
}

impl PrintEstimates {
    pub(super) fn for_slice(print: &PrintConfig, layer_count: usize, resin_ml: f64) -> Self {
        let mut seconds = 0.0;
        let layer_seconds = (0..layer_count as u32)
            .map(|index| {
                let bottom = index < print.bottom_layers;
                seconds += layer_exposure(print, index) + layer_overhead(print, bottom);
                seconds.round() as u64
            })
            .collect();
        Self {
            layer_seconds,
            resin_ml: Some(resin_ml),
        }
    }

    pub(super) fn total_seconds(&self) -> u64 {
        self.layer_seconds.last().copied().unwrap_or_default()
    }
}

pub(crate) fn layer_exposure(print: &PrintConfig, index: u32) -> f64 {
    if index < print.bottom_layers {
        return print.bottom_exposure_s;
    }
    let transition = index - print.bottom_layers;
    if transition >= print.transition_layers {
        return print.exposure_s;
    }
    let fraction = 1.0 - (f64::from(transition) + 1.0) / (f64::from(print.transition_layers) + 1.0);
    print.exposure_s + (print.bottom_exposure_s - print.exposure_s) * fraction
}

pub(crate) fn layer_overhead(print: &PrintConfig, bottom: bool) -> f64 {
    let (lift, retract, _) = layer_motion(print, bottom);
    let pause = if bottom {
        print.bottom_off_time() + print.bottom_wait_before_lift_s + print.bottom_wait_after_lift_s
    } else {
        print.off_time_s + print.wait_before_lift_s + print.wait_after_lift_s
    };
    lift + retract + pause
}

/// Return lift time, retract time and total travel.
pub(super) fn layer_motion(print: &PrintConfig, bottom: bool) -> (f64, f64, f64) {
    let single = [MotionStep {
        height: print.lift_height_mm,
        up_speed: print.lift_speed_mm_s,
        down_speed: print.retract_speed(),
    }];
    let steps: &[MotionStep] = if !print.two_stage_motion {
        &single
    } else if bottom {
        &print.bottom_motion
    } else {
        &print.normal_motion
    };
    steps.iter().filter(|step| step.height > 0.0).fold(
        (0.0, 0.0, 0.0),
        |(lift, retract, height), step| {
            (
                lift + step.height / step.up_speed,
                retract + step.height / step.down_speed,
                height + step.height,
            )
        },
    )
}

pub(super) struct VolumeGroup {
    pub index: u32,
    pub start_z: f32,
    pub thickness: f32,
    pub volume_mm3: f32,
}

pub(super) fn volume_groups(
    config: &SlicerConfig,
    layers: &[LayerSlice],
    pcb_mode: bool,
) -> Result<Vec<VolumeGroup>> {
    let height = config.print.layer_height_mm;
    if pcb_mode {
        return Ok(layers
            .chunks(4)
            .map(|group| VolumeGroup {
                index: group[0].index,
                start_z: (f64::from(group[0].index) * height) as f32,
                thickness: (group.len() as f64 * height) as f32,
                volume_mm3: group.iter().map(|layer| layer.area() * height).sum::<f64>() as f32,
            })
            .collect());
    }

    // MachineLayersPara::get_calvolume_layers uses float Z limits from the
    // layer controller and carries the closing layer into the next interval.
    let thickness = height as f32;
    let mut groups = Vec::new();
    let mut start_z = layers
        .first()
        .map_or(0.0, |layer| layer.index as f32 * thickness);
    let mut representative = 0;
    for (offset, layer) in layers.iter().enumerate() {
        let z = layer.index as f32 * thickness;
        let top = z + thickness;
        if thickness >= VOLUME_STEP_MM {
            groups.push((offset, z, thickness));
        } else if start_z + VOLUME_STEP_MM <= top {
            groups.push((representative, start_z, top - start_z));
        } else {
            continue;
        }
        start_z = top;
        representative = offset;
    }
    if groups.is_empty() && !layers.is_empty() {
        groups.push((0, 0.0, VOLUME_STEP_MM));
    }

    let grid = VolumeRaster::new(&config.machine);
    let cancelled = super::live::cancellation_probe();
    super::parallel::install(|| {
        groups
            .into_par_iter()
            .map(|(offset, start_z, thickness)| {
                cancelled()?;
                let layer = &layers[offset];
                Ok(VolumeGroup {
                    index: layer.index,
                    start_z,
                    thickness,
                    volume_mm3: thickness * grid.pixel_area * grid.count_pixels(layer) as f32,
                })
            })
            .collect()
    })?
}

pub(super) fn resin_ml(groups: &[VolumeGroup]) -> f64 {
    let volume: f32 = groups.iter().map(|group| group.volume_mm3).sum();
    f64::from((f64::from(volume) * f64::from(RESIN_ALLOWANCE) / 1000.0) as f32)
}

struct VolumeRaster {
    size: [i32; 2],
    scale: [f64; 2],
    origin: [f64; 2],
    pixel_area: f32,
}

#[derive(Default, Clone, Copy)]
struct Cell {
    x: i32,
    cover: f64,
    area: f64,
}

impl VolumeRaster {
    fn new(machine: &MachineConfig) -> Self {
        let pixel_mm = machine.pixel_size_um.map(|pitch| (pitch / 1000.0) as f32);
        let downsample = (VOLUME_STEP_MM / pixel_mm[0].max(pixel_mm[1])).max(1.0) as u32;
        let scale = pixel_mm.map(|pitch| 1.0 / f64::from(pitch) / f64::from(downsample));
        let size = machine
            .resolution
            .map(|pixels| pixels.div_ceil(downsample) as i32);
        let origin = std::array::from_fn(|axis| {
            f64::from(machine.resolution[axis] as f32 * pixel_mm[axis] * 0.5)
        });
        Self {
            size,
            scale,
            origin,
            pixel_area: 1.0 / (scale[0] as f32 * scale[1] as f32),
        }
    }

    fn count_pixels(&self, layer: &LayerSlice) -> u64 {
        let [width, height] = self.size;
        let mut rows = vec![Vec::<Cell>::new(); height as usize];
        let pixel = |value: f64, axis: usize| {
            let v = (value + self.origin[axis]) * self.scale[axis];
            (v * SUBPIXELS).round() / SUBPIXELS
        };
        // Reproduce the faint edges included by Workshop's gray > 2 test.
        // Integrate signed edge coverage on the raster's 1/256 grid.
        for edge in &layer.segments {
            let (mut x0, mut y0) = (pixel(edge.start.x, 0), pixel(edge.start.y, 1));
            let (mut x1, mut y1) = (pixel(edge.end.x, 0), pixel(edge.end.y, 1));
            let mut sign = if edge.direction { 1.0 } else { -1.0 };
            if y1 < y0 {
                std::mem::swap(&mut x0, &mut x1);
                std::mem::swap(&mut y0, &mut y1);
                sign = -sign;
            }
            if y0 == y1 {
                continue;
            }
            let dx_dy = (x1 - x0) / (y1 - y0);
            let x_at = |y| x0 + dx_dy * (y - y0);
            let start = (y0.floor() as i32).clamp(0, height);
            let end = (y1.ceil() as i32).clamp(0, height);
            for row in start..end {
                let bottom = y0.max(f64::from(row));
                let top = y1.min(f64::from(row + 1));
                add_row_edge(
                    &mut rows[row as usize],
                    width,
                    [x_at(bottom), x_at(top)],
                    (top - bottom) * sign,
                );
            }
        }
        rows.iter_mut().map(|row| count_row(row, width)).sum()
    }
}

fn add_row_edge(row: &mut Vec<Cell>, width: i32, [start, end]: [f64; 2], cover: f64) {
    let left = start.min(end);
    let right = start.max(end);
    let first = (left.floor() as i32).clamp(-1, width);
    let last = (right.floor() as i32).clamp(-1, width - 1);
    if start == end {
        if first < width {
            row.push(Cell {
                x: first,
                cover,
                area: cover * (left - f64::from(first)),
            });
        }
        return;
    }
    if left < 0.0 {
        row.push(Cell {
            x: -1,
            cover: cover * ((-left) / (right - left)).min(1.0),
            area: 0.0,
        });
    }
    for x in first.max(0)..=last {
        let a = left.max(f64::from(x));
        let b = right.min(f64::from(x + 1));
        let cell_cover = cover * (b - a) / (right - left);
        row.push(Cell {
            x,
            cover: cell_cover,
            area: cell_cover * ((a + b) * 0.5 - f64::from(x)),
        });
    }
}

fn count_row(row: &mut [Cell], width: i32) -> u64 {
    let exposed = |coverage: f64| coverage.abs() >= 2.0 / SUBPIXELS;
    row.sort_unstable_by_key(|cell| cell.x);
    let mut covered = 0.0;
    let mut x = 0;
    let mut count = 0;
    for same_x in row.chunk_by(|a, b| a.x == b.x) {
        let column = same_x[0].x;
        if exposed(covered) {
            count += (column - x).max(0);
        }
        covered += same_x.iter().map(|cell| cell.cover).sum::<f64>();
        let area = same_x.iter().map(|cell| cell.area).sum::<f64>();
        if column >= 0 && exposed(covered - area) {
            count += 1;
        }
        x = column + 1;
    }
    if exposed(covered) {
        count += width - x;
    }
    count as u64
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::slicer::geometry::{Vec2, layer_from_contours};

    #[test]
    fn volume_raster_clips_to_plate_and_preserves_holes() {
        let grid = VolumeRaster {
            size: [10, 8],
            scale: [1.0, 1.0],
            origin: [0.0, 0.0],
            pixel_area: 1.0,
        };
        let outer = [(-1.0, 1.0), (7.0, 1.0), (7.0, 7.0), (-1.0, 7.0)];
        let hole = [(2.0, 2.0), (2.0, 5.0), (4.0, 5.0), (4.0, 2.0)];
        let contours = [outer, hole]
            .map(|contour| contour.into_iter().map(|(x, y)| Vec2 { x, y }).collect())
            .into();
        let layer = layer_from_contours(0, 0.025, contours);
        assert_eq!(grid.count_pixels(&layer), 7 * 6 - 2 * 3);
    }
}
