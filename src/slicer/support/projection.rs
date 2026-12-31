//! Workshop Project Area uses the projected samples, including gaps between
//! components. The half-millimetre lattice is also present in TreeGroup.
//! FUN_1800418b0 -> FUN_180039b10 -> FUN_180125310 -> FUN_180124880.
//! Compute both offsets on one triangulation so an inner channel can narrow
//! or close between the two caps without unmatched vertices or open seams.

use super::super::geometry::stitch_directed_segments;
use super::*;

const STEP: f64 = 0.5;
type Ring = Vec<Vec2>;

struct Projection {
    origin: Vec2,
    width: usize,
    height: usize,
    distances: Vec<f64>,
}

impl Projection {
    fn new(model: &Mesh, columns: &[SupportColumn], samples: &[Vec2], offset: f64) -> Result<Self> {
        let (mut lo, mut hi) = if let Some(first) = samples.first() {
            samples.iter().fold((*first, *first), |(lo, hi), p| {
                (
                    Vec2 {
                        x: lo.x.min(p.x),
                        y: lo.y.min(p.y),
                    },
                    Vec2 {
                        x: hi.x.max(p.x),
                        y: hi.y.max(p.y),
                    },
                )
            })
        } else {
            let (a, b) = model.bounds();
            (Vec2 { x: a.x, y: a.y }, Vec2 { x: b.x, y: b.y })
        };
        // Include remote feet without changing the phase of archived grid points.
        for c in columns {
            lo.x -= ((lo.x - c.center.x) / STEP).ceil().max(0.0) * STEP;
            lo.y -= ((lo.y - c.center.y) / STEP).ceil().max(0.0) * STEP;
            hi.x = hi.x.max(c.center.x);
            hi.y = hi.y.max(c.center.y);
        }
        let pad = (offset / STEP).ceil() + 2.0;
        let width = ((hi.x - lo.x) / STEP + pad * 2.0 + 1.0).ceil() as usize;
        let height = ((hi.y - lo.y) / STEP + pad * 2.0 + 1.0).ceil() as usize;
        if width < 3 || height < 3 || width.saturating_mul(height) > 16_000_000 {
            return Err(Error::InvalidModel(
                "invalid Workshop projection grid bounds".into(),
            ));
        }
        let mut grid = Self {
            origin: Vec2 {
                x: lo.x - pad * STEP,
                y: lo.y - pad * STEP,
            },
            width,
            height,
            distances: vec![f64::INFINITY; width * height],
        };
        if samples.is_empty() {
            for (i, &triangle) in model.triangles.iter().enumerate() {
                if i % 2048 == 0 {
                    crate::slicer::live::check_cancelled()?;
                }
                grid.project_triangle(triangle);
            }
        } else {
            for &p in samples {
                grid.mark(p);
            }
        }
        // A ground foot outside the projected body is itself a sample.
        for column in columns {
            grid.mark(Vec2 {
                x: column.center.x,
                y: column.center.y,
            });
        }
        grid.distance_transform(offset)?;
        Ok(grid)
    }

    fn index(&self, p: Vec2) -> (usize, usize) {
        (
            ((p.x - self.origin.x) / STEP).round() as usize,
            ((p.y - self.origin.y) / STEP).round() as usize,
        )
    }

    fn mark(&mut self, p: Vec2) {
        let (x, y) = self.index(p);
        if x < self.width && y < self.height {
            self.distances[y * self.width + x] = 0.0;
        }
    }

    fn project_triangle(&mut self, t: Triangle) {
        let [a, b, c] = t.0;
        let lo = a.min(b).min(c);
        let hi = a.max(b).max(c);
        let (x0, y0) = self.index(Vec2 { x: lo.x, y: lo.y });
        let (x1, y1) = self.index(Vec2 { x: hi.x, y: hi.y });
        for y in y0..=y1 {
            for x in x0..=x1 {
                let cell = &mut self.distances[y * self.width + x];
                if *cell != 0.0
                    && vertical_intersection(
                        t,
                        self.origin.x + x as f64 * STEP,
                        self.origin.y + y as f64 * STEP,
                    )
                    .is_some()
                {
                    *cell = 0.0;
                }
            }
        }
    }

    // Exact Euclidean distance to the nearest occupied lattice point within
    // the offset band. Two linear sweeps per row, then a bounded column pass.
    fn distance_transform(&mut self, offset: f64) -> Result<()> {
        let reach = (offset / STEP).ceil() as usize + 2;
        for row in self.distances.chunks_exact_mut(self.width) {
            for i in 1..self.width {
                row[i] = row[i].min(row[i - 1] + STEP);
            }
            for i in (0..self.width - 1).rev() {
                row[i] = row[i].min(row[i + 1] + STEP);
            }
        }
        let mut col = vec![0.0; self.height];
        for x in 0..self.width {
            crate::slicer::live::check_cancelled()?;
            for (y, d) in col.iter_mut().enumerate() {
                *d = self.distances[y * self.width + x].powi(2);
            }
            for y in 0..self.height {
                let mut best = col[y];
                for dy in 1..=reach {
                    let dz = (dy as f64 * STEP).powi(2);
                    if dz >= best {
                        break;
                    }
                    if dy <= y {
                        best = best.min(dz + col[y - dy]);
                    }
                    if y + dy < self.height {
                        best = best.min(dz + col[y + dy]);
                    }
                }
                self.distances[y * self.width + x] = best.sqrt();
            }
        }
        Ok(())
    }

    fn walls(
        &self,
        output: &mut Vec<Triangle>,
        lower: f64,
        upper: f64,
        height: f64,
        build: [f64; 3],
    ) -> Result<[Vec<Ring>; 2]> {
        let mut edges = [Vec::new(), Vec::new()];
        let at = |x: usize, y: usize| Vec3 {
            x: self.origin.x + x as f64 * STEP,
            y: self.origin.y + y as f64 * STEP,
            z: self.distances[y * self.width + x],
        };
        let project = |p: Vec3| Vec2 {
            x: p.x.clamp(-build[0] * 0.5, build[0] * 0.5),
            y: p.y.clamp(-build[1] * 0.5, build[1] * 0.5),
        };
        for y in 0..self.height - 1 {
            crate::slicer::live::check_cancelled()?;
            for x in 0..self.width - 1 {
                let a = at(x, y);
                let b = at(x + 1, y);
                let c = at(x + 1, y + 1);
                let d = at(x, y + 1);
                for tri in [[a, b, c], [a, c, d]] {
                    if tri.iter().all(|p| p.z <= lower) || tri.iter().all(|p| p.z > upper) {
                        continue;
                    }
                    let mut band = smallvec::SmallVec::<[Vec3; 6]>::new();
                    let mut cuts = [[Vec2::default(); 2]; 2];
                    let mut crossed = [false; 2];
                    for i in 0..3 {
                        let p = tri[i];
                        let q = tri[(i + 1) % 3];
                        if p.z >= lower && p.z <= upper {
                            band.push(p);
                        }
                        let levels = if p.z < q.z {
                            [(0, lower), (1, upper)]
                        } else {
                            [(1, upper), (0, lower)]
                        };
                        for (idx, level) in levels {
                            if (p.z <= level) == (q.z <= level) {
                                continue;
                            }
                            let (from, to) = if p.z < q.z { (p, q) } else { (q, p) };
                            let mut v =
                                add_scaled(from, to - from, (level - from.z) / (to.z - from.z));
                            v.z = level;
                            // Both cap outlines have material on their left.
                            crossed[idx] = true;
                            cuts[idx][usize::from(p.z > q.z)] = project(v);
                            if p.z != level && q.z != level {
                                band.push(v);
                            }
                        }
                    }
                    for idx in 0..2 {
                        if crossed[idx] && cuts[idx][0] != cuts[idx][1] {
                            edges[idx].push(cuts[idx]);
                        }
                    }
                    if upper > lower && band.len() >= 3 {
                        for v in &mut band {
                            let xy = project(*v);
                            *v = Vec3 {
                                x: xy.x,
                                y: xy.y,
                                z: (v.z - lower) * height / (upper - lower),
                            };
                        }
                        // The plate expands upwards, so the outside of its
                        // sloped wall faces down when seen from above.
                        for i in 2..band.len() {
                            let t = Triangle([band[0], band[i], band[i - 1]]);
                            if triangle_area(t) > 1.0e-12 {
                                output.push(t);
                            }
                        }
                    }
                }
            }
        }
        let [bottom, top] = edges;
        let stitch =
            |e: &[[Vec2; 2]]| stitch_directed_segments(e, 1.0e-7).map_err(Error::InvalidModel);
        Ok([stitch(&bottom)?, stitch(&top)?])
    }
}

pub(super) fn append(
    output: &mut Vec<Triangle>,
    model: &Mesh,
    columns: &[SupportColumn],
    config: &SupportConfig,
    build: [f64; 3],
    samples: &[Vec2],
) -> Result<Vec<RaftHole>> {
    let w = config.workshop.as_ref().unwrap();
    let height = w.base_plate_height_mm;
    let lower = w.base_plate_offset_mm + 0.1;
    let upper = lower + workshop_raft_bevel(height, w.base_plate_slope_deg);
    let grid = Projection::new(model, columns, samples, upper)?;
    let [bottom, top] = grid.walls(output, lower, upper, height, build)?;
    if bottom.is_empty() || top.is_empty() {
        return Err(Error::InvalidModel("empty Workshop projection".into()));
    }
    if upper == lower {
        for ring in &bottom {
            append_raft_walls(output, ring, ring, height);
        }
    }
    let vertices = bottom.iter().flatten().copied().collect::<Vec<_>>();
    let holes = perforation_grid(&vertices, columns, config, |p, clearance| {
        if bottom
            .iter()
            .filter(|ring| point_in_polygon(p, ring))
            .count()
            % 2
            == 0
        {
            return false;
        }
        let xyz = |p: Vec2| Vec3 {
            x: p.x,
            y: p.y,
            z: 0.0,
        };
        bottom.iter().all(|ring| {
            ring.iter()
                .zip(ring.iter().cycle().skip(1))
                .all(|(&a, &b)| point_segment_distance_xy(xyz(p), xyz(a), xyz(b)) >= clearance)
        })
    })?;
    append_raft_caps(output, &bottom, &holes, 0.0, true)?;
    append_raft_caps(output, &top, &holes, height, false)?;
    Ok(holes)
}
