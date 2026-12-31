//! Signed-distance mesh edits for the Linux viewport.
use std::{
    collections::HashMap,
    fs::File,
    io::{BufReader, BufWriter, Read, Write},
    path::Path,
};

use rayon::prelude::*;

use super::{
    mesh::{Mesh, Triangle, Vec3},
    spatial::TriangleIndex,
    support::vertical_intersection,
};
use crate::{Error, Result};

mod infill;
mod punch;

const MAX_EXCHANGE: u64 = 512 * 1024 * 1024;
const MAX_GRID_POINTS: usize = 9_000_000;

fn invalid(message: &str) -> Error {
    Error::InvalidModel(message.into())
}

fn vec(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3 { x, y, z }
}

fn dot(a: Vec3, b: Vec3) -> f64 {
    a.x * b.x + a.y * b.y + a.z * b.z
}

fn advance(p: Vec3, v: Vec3, t: f64) -> Vec3 {
    vec(p.x + v.x * t, p.y + v.y * t, p.z + v.z * t)
}

fn mesh_contains(index: &TriangleIndex<'_>, point: Vec3, top: f64, parity: bool) -> bool {
    let mut hits = Vec::new();
    index.visit_segment(point, vec(point.x, point.y, top), |triangle| {
        if let Some(z) = vertical_intersection(triangle, point.x, point.y) {
            if z > point.z {
                let [a, b, c] = triangle.0;
                let normal = (b - a).cross(c - a);
                hits.push((z, if normal.z > 0.0 { 1i32 } else { -1 }));
            }
        }
    });
    hits.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
    let mut winding = 0;
    let mut i = 0;
    while i < hits.len() {
        let (z, mut direction) = hits[i];
        i += 1;
        while i < hits.len() && (hits[i].0 - z).abs() <= 1.0e-8 {
            direction += hits[i].1;
            i += 1;
        }
        winding += direction.signum();
    }
    if parity {
        winding % 2 != 0
    } else {
        winding != 0
    }
}

struct Grid {
    origin: Vec3,
    step: f64,
    dimensions: [usize; 3],
}

impl Grid {
    fn covering(mesh: &Mesh, mut step: f64) -> Result<Self> {
        let (min, max) = mesh.bounds();
        let span = max - min;
        // Bound peak memory for large plates and for the smallest UI tolerances.
        for _ in 0..24 {
            let dimensions = [span.x, span.y, span.z].map(|size| (size / step).ceil() as usize + 5);
            if dimensions.iter().fold(1usize, |n, d| n.saturating_mul(*d)) <= MAX_GRID_POINTS {
                return Ok(Self {
                    origin: min - vec(2.137 * step, 2.219 * step, 2.317 * step),
                    step,
                    dimensions,
                });
            }
            step *= 1.22;
        }
        Err(invalid("Model is too large for the geometry grid"))
    }

    fn point(&self, x: usize, y: usize, z: usize) -> Vec3 {
        advance(self.origin, vec(x as f64, y as f64, z as f64), self.step)
    }

    fn occupancy(&self, index: &TriangleIndex<'_>) -> Vec<u8> {
        let [nx, ny, nz] = self.dimensions;
        let mut field = vec![0; nx * ny * nz];
        field
            .par_chunks_mut(nz)
            .enumerate()
            .for_each_init(Vec::new, |hits, (column, values)| {
                let start = self.point(column / ny, column % ny, 0);
                let end = vec(start.x, start.y, start.z + self.step * nz as f64);
                hits.clear();
                index.visit_segment(start, end, |triangle| {
                    if let Some(z) = vertical_intersection(triangle, start.x, start.y) {
                        let [a, b, c] = triangle.0;
                        hits.push((
                            z,
                            if (b - a).cross(c - a).z > 0.0 {
                                1i32
                            } else {
                                -1
                            },
                        ));
                    }
                });
                hits.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
                let mut crossing = 0;
                let mut winding = 0;
                for (z, value) in values.iter_mut().enumerate() {
                    let z = start.z + self.step * z as f64;
                    while crossing < hits.len() && hits[crossing].0 <= z {
                        let (level, mut direction) = hits[crossing];
                        crossing += 1;
                        while crossing < hits.len() && (hits[crossing].0 - level).abs() < 1.0e-8 {
                            direction += hits[crossing].1;
                            crossing += 1;
                        }
                        winding += direction.signum();
                    }
                    *value = u8::from(winding != 0);
                }
            });
        field
    }

    fn coordinates(&self, index: usize) -> [usize; 3] {
        let [_, ny, nz] = self.dimensions;
        [index / (ny * nz), index / nz % ny, index % nz]
    }

    fn position(&self, index: usize) -> Vec3 {
        let [x, y, z] = self.coordinates(index);
        self.point(x, y, z)
    }

    fn offset_field(&self, index: &TriangleIndex<'_>, offset: f64) -> Vec<f32> {
        let inside = self.occupancy(index);
        let bandwidth = offset + self.step * 2.0;
        inside
            .par_iter()
            .enumerate()
            .map(|(i, &inside)| {
                if inside == 0 {
                    self.step as f32
                } else {
                    let (distance, _) = index.nearest_triangle(self.position(i), bandwidth);
                    (offset - distance) as f32
                }
            })
            .collect()
    }

    fn visit_surface(
        &self,
        field: &[f32],
        mut cube: impl FnMut([usize; 8], [Vec3; 8], [f64; 8]) -> Result<()>,
    ) -> Result<()> {
        let [nx, ny, nz] = self.dimensions;
        let yz = ny * nz;
        let offsets = [0, yz, nz, yz + nz, 1, yz + 1, nz + 1, yz + nz + 1];
        for x in 0..nx - 1 {
            for y in 0..ny - 1 {
                for z in 0..nz - 1 {
                    let first = x * yz + y * nz + z;
                    let indices = offsets.map(|offset| first + offset);
                    let values = indices.map(|i| {
                        let value = f64::from(field[i]);
                        value.abs().max(1.0e-6).copysign(value)
                    });
                    if values
                        .iter()
                        .all(|v| v.is_sign_positive() == values[0].is_sign_positive())
                    {
                        continue;
                    }
                    let corners = std::array::from_fn(|i| {
                        self.point(x + (i & 1), y + ((i >> 1) & 1), z + (i >> 2))
                    });
                    cube(indices, corners, values)?;
                }
            }
        }
        Ok(())
    }

    fn extract(&self, field: &[f32]) -> Result<Vec<Triangle>> {
        let mut result = Vec::new();
        self.visit_surface(field, |_, corners, values| {
            tetrahedra(corners, values, |_, triangle| result.push(triangle));
            if result.len() > 4_000_000 {
                return Err(invalid("Edited mesh exceeds four million triangles"));
            }
            Ok(())
        })?;
        Ok(result)
    }
}

fn tetrahedra(corners: [Vec3; 8], values: [f64; 8], mut visit: impl FnMut(usize, Triangle)) {
    const TETS: [[usize; 4]; 6] = [
        [0, 1, 3, 7],
        [0, 3, 2, 7],
        [0, 2, 6, 7],
        [0, 6, 4, 7],
        [0, 4, 5, 7],
        [0, 5, 1, 7],
    ];
    let crossing = |a: usize, b: usize| {
        let (a, b) = if a < b { (a, b) } else { (b, a) };
        advance(
            corners[a],
            corners[b] - corners[a],
            values[a] / (values[a] - values[b]),
        )
    };
    for tet in TETS {
        let (mut below, mut above) = ([0; 4], [0; 4]);
        let (mut inside, mut outside) = (0, 0);
        for i in tet {
            if values[i] < 0.0 {
                below[inside] = i;
                inside += 1;
            } else {
                above[outside] = i;
                outside += 1;
            }
        }
        let outward = corners[above[0]] - corners[below[0]];
        let mut emit = |a: Vec3, mut b: Vec3, mut c: Vec3| {
            if dot((b - a).cross(c - a), outward) < 0.0 {
                std::mem::swap(&mut b, &mut c);
            }
            visit(below[0], Triangle([a, b, c]));
        };
        match inside {
            1 => emit(
                crossing(below[0], above[0]),
                crossing(below[0], above[1]),
                crossing(below[0], above[2]),
            ),
            2 => {
                let a = crossing(below[0], above[0]);
                let b = crossing(below[0], above[1]);
                let c = crossing(below[1], above[1]);
                let d = crossing(below[1], above[0]);
                emit(a, b, c);
                emit(a, c, d);
            }
            3 => emit(
                crossing(above[0], below[0]),
                crossing(above[0], below[1]),
                crossing(above[0], below[2]),
            ),
            _ => {}
        }
    }
}

fn filter_cavities(grid: &Grid, field: &mut [f32], request: &Request) -> Result<()> {
    if request.filter == 2 {
        return Ok(());
    }
    let [nx, ny, nz] = grid.dimensions;
    let yz = ny * nz;
    let mut labels = vec![0u32; field.len()];
    let mut components = 0;
    let mut queue = Vec::new();
    for start in 0..field.len() {
        if labels[start] != 0 || field[start] >= 0.0 {
            continue;
        }
        components += 1;
        labels[start] = components;
        queue.clear();
        queue.push(start);
        let mut i = 0;
        while i < queue.len() {
            let p = queue[i];
            i += 1;
            let [x, y, z] = grid.coordinates(p);
            // Match the edges of the tetrahedral decomposition, including
            // its face and body diagonals.
            let [dx, dy, dz] = [x > 0, y > 0, z > 0];
            let [ux, uy, uz] = [x + 1 < nx, y + 1 < ny, z + 1 < nz];
            for neighbor in [
                dx.then(|| p - yz),
                ux.then(|| p + yz),
                dy.then(|| p - nz),
                uy.then(|| p + nz),
                dz.then(|| p - 1),
                uz.then(|| p + 1),
                (dx && dy).then(|| p - yz - nz),
                (ux && uy).then(|| p + yz + nz),
                (dx && dz).then(|| p - yz - 1),
                (ux && uz).then(|| p + yz + 1),
                (dy && dz).then(|| p - nz - 1),
                (uy && uz).then(|| p + nz + 1),
                (dx && dy && dz).then(|| p - yz - nz - 1),
                (ux && uy && uz).then(|| p + yz + nz + 1),
            ]
            .into_iter()
            .flatten()
            {
                if labels[neighbor] == 0 && field[neighbor] < 0.0 {
                    labels[neighbor] = components;
                    queue.push(neighbor);
                }
            }
        }
    }
    let mut volumes = vec![0.0f64; components as usize + 1];
    grid.visit_surface(field, |indices, corners, values| {
        tetrahedra(corners, values, |sample, triangle| {
            let label = labels[indices[sample]] as usize;
            let [a, b, c] = triangle.0.map(|point| point - grid.origin);
            volumes[label] += dot(a, b.cross(c)) / 6.0;
        });
        Ok(())
    })?;
    let mut keep = vec![false; volumes.len()];
    if request.filter == 0 {
        let mut order: Vec<_> = (1..volumes.len()).collect();
        order.sort_by(|&a, &b| volumes[b].total_cmp(&volumes[a]).then_with(|| a.cmp(&b)));
        for label in order.into_iter().take(request.cavities as usize) {
            keep[label] = true;
        }
    } else {
        for (keep, volume) in keep.iter_mut().zip(volumes).skip(1) {
            *keep = volume >= request.volume;
        }
    }
    for (value, label) in field.iter_mut().zip(labels) {
        if label != 0 && !keep[label as usize] {
            *value = value.abs();
        }
    }
    Ok(())
}

struct Request {
    operation: u32,
    thickness: f64,
    accuracy: f64,
    cell: f64,
    radius: f64,
    volume: f64,
    filter: u32,
    cavities: u32,
    lattice: u32,
    contact: Vec3,
    inward: Vec3,
    inner_radius: f64,
    outer_radius: f64,
    depth: f64,
    extension: f64,
    keep_plug: bool,
    exterior: usize,
}

fn read_request(path: &Path) -> Result<(Request, Mesh)> {
    let file = File::open(path)?;
    let size = file.metadata()?.len();
    let mut reader = BufReader::new(file);
    fn word(reader: &mut impl Read) -> Result<u32> {
        let mut bytes = [0; 4];
        reader.read_exact(&mut bytes)?;
        Ok(u32::from_le_bytes(bytes))
    }
    fn float(reader: &mut impl Read) -> Result<f64> {
        let value = f64::from(f32::from_bits(word(reader)?));
        if !value.is_finite() || value.abs() > 1.0e6 {
            return Err(invalid("Invalid coordinates or settings for geometry edit"));
        }
        Ok(value)
    }
    fn point(reader: &mut impl Read) -> Result<Vec3> {
        Ok(vec(float(reader)?, float(reader)?, float(reader)?))
    }
    if size > MAX_EXCHANGE || word(&mut reader)? != 0x31475357 {
        return Err(invalid("Invalid geometry request"));
    }
    let (operation, vertices, faces) = (word(&mut reader)?, word(&mut reader)?, word(&mut reader)?);
    if size != 96 + (u64::from(vertices) + u64::from(faces)) * 12 || vertices == 0 || faces == 0 {
        return Err(invalid("Invalid input mesh size"));
    }
    let request = Request {
        operation,
        thickness: float(&mut reader)?,
        accuracy: float(&mut reader)?,
        cell: float(&mut reader)?,
        radius: float(&mut reader)?,
        volume: float(&mut reader)?,
        filter: word(&mut reader)?,
        cavities: word(&mut reader)?,
        lattice: word(&mut reader)?,
        contact: point(&mut reader)?,
        inward: point(&mut reader)?,
        inner_radius: float(&mut reader)?,
        outer_radius: float(&mut reader)?,
        depth: float(&mut reader)?,
        extension: float(&mut reader)?,
        keep_plug: word(&mut reader)? != 0,
        exterior: word(&mut reader)? as usize,
    };
    if request.operation > 1
        || request.exterior > faces as usize
        || request.filter > 2
        || request.lattice > 2
        || request.thickness <= 0.0
        || request.accuracy <= 0.0
        || request.cell <= 0.0
        || request.radius <= 0.0
        || request.inner_radius <= 0.0
        || request.outer_radius <= 0.0
        || request.depth <= 0.0
        || request.extension < 0.0
    {
        return Err(invalid("Invalid Hollow/Punching parameters"));
    }
    let points = (0..vertices)
        .map(|_| point(&mut reader))
        .collect::<Result<Vec<_>>>()?;
    let mut triangles = Vec::with_capacity(faces as usize);
    for _ in 0..faces {
        let mut face = [Vec3::default(); 3];
        for vertex in &mut face {
            *vertex = *points
                .get(word(&mut reader)? as usize)
                .ok_or_else(|| invalid("Invalid geometry triangle index"))?;
        }
        triangles.push(Triangle(face));
    }
    Ok((request, Mesh { triangles }))
}

fn write_mesh(path: &Path, triangles: &[Triangle]) -> Result<()> {
    let mut indices = HashMap::new();
    let mut points = Vec::new();
    let mut faces = Vec::with_capacity(triangles.len());
    for triangle in triangles {
        let face = triangle.0.map(|p| {
            let p = [p.x as f32, p.y as f32, p.z as f32];
            *indices.entry(p.map(f32::to_bits)).or_insert_with(|| {
                let id = points.len() as u32;
                points.push(p);
                id
            })
        });
        faces.push(face);
    }
    let mut output = BufWriter::new(File::create(path)?);
    output.write_all(&(points.len() as u32).to_le_bytes())?;
    output.write_all(&(faces.len() as u32).to_le_bytes())?;
    for value in points.into_iter().flatten() {
        output.write_all(&value.to_le_bytes())?;
    }
    for index in faces.into_iter().flatten() {
        output.write_all(&index.to_le_bytes())?;
    }
    output.flush()?;
    Ok(())
}

fn hollow(request: &Request, mesh: &Mesh, output: &Path) -> Result<bool> {
    let step = (request.accuracy * 0.55).clamp(0.06, 1.2);
    let grid = Grid::covering(mesh, step)?;
    let index = TriangleIndex::new(mesh);
    let mut field = grid.offset_field(&index, request.thickness);
    filter_cavities(&grid, &mut field, request)?;
    let mut cavity = Mesh {
        triangles: grid.extract(&field)?,
    };
    if cavity.triangles.is_empty() {
        return Ok(false);
    }
    let lattice = if request.lattice < 2 {
        infill::lattice(request, &index, &cavity)?
    } else {
        Vec::new()
    };
    for triangle in &mut cavity.triangles {
        triangle.0.swap(1, 2);
    }
    write_mesh(&output.join("result.bin"), &cavity.triangles)?;
    write_mesh(&output.join("extra.bin"), &lattice)?;
    Ok(true)
}

/// Execute the viewport's geometry edit request in a cancellable Linux process.
pub fn edit_request(path: &Path, output: &Path) -> Result<bool> {
    let (request, mesh) = read_request(path)?;
    if request.operation == 0 {
        hollow(&request, &mesh, output)
    } else {
        let lattice = path.with_file_name("lattice-input.bin");
        let lattice = lattice
            .is_file()
            .then(|| read_request(&lattice))
            .transpose()?
            .map(|(_, mesh)| mesh);
        punch::punch(&request, &mesh, lattice, output)
    }
}
