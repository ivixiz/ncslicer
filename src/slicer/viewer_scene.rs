use std::{
    fs::File,
    io::{BufWriter, Write},
    path::Path,
};

use crate::Result;

use super::{
    SlicerConfig,
    estimate::PrintEstimates,
    geometry::LayerSlice,
    mesh::{Mesh, Triangle, Vec3},
};

/// Binary viewer scene v1:
/// magic[8], version, build volume, triangle/layer counts, model triangles,
/// support triangles, then Z + polygon point arrays for every final layer.
pub(crate) fn write_viewer_scene(
    output: &Path,
    config: &SlicerConfig,
    model: &Mesh,
    supports: &Mesh,
    layers: &[LayerSlice],
) -> Result<()> {
    write_viewer_scene_with_support_parts(output, config, model, &supports.triangles, &[], layers)
}

pub(super) fn write_sliced_viewer_scene(
    output: &Path,
    config: &SlicerConfig,
    model: &Mesh,
    supports: &Mesh,
    layers: &[LayerSlice],
    estimates: &PrintEstimates,
    parts: &[[usize; 3]],
) -> Result<()> {
    write_scene(
        output,
        config,
        model,
        None,
        &supports.triangles,
        &[],
        layers,
        Some((estimates, parts)),
    )
}

pub(super) fn write_viewer_scene_with_support_parts(
    output: &Path,
    config: &SlicerConfig,
    model: &Mesh,
    supports: &[Triangle],
    raft_walls: &[Triangle],
    layers: &[LayerSlice],
) -> Result<()> {
    write_scene(
        output, config, model, None, supports, raft_walls, layers, None,
    )
}

/// Version 2 interleaves corner normals with the model positions. Version 3
/// uses the same representation for supports and leaves model positions packed.
pub(super) fn write_viewer_model_with_normals(
    output: &Path,
    config: &SlicerConfig,
    model: &Mesh,
    normals: &[[Vec3; 3]],
) -> Result<()> {
    debug_assert_eq!(model.triangles.len(), normals.len());
    write_scene(output, config, model, Some(normals), &[], &[], &[], None)
}

#[allow(clippy::too_many_arguments)]
fn write_scene(
    output: &Path,
    config: &SlicerConfig,
    model: &Mesh,
    normals: Option<&[[Vec3; 3]]>,
    supports: &[Triangle],
    raft_walls: &[Triangle],
    layers: &[LayerSlice],
    estimates: Option<(&PrintEstimates, &[[usize; 3]])>,
) -> Result<()> {
    let mut timings = super::timing::Timings::new("ACV");
    let mut file = BufWriter::with_capacity(1024 * 1024, File::create(output)?);
    debug_assert!(normals.is_none() || supports.is_empty());
    let support_normals = if supports.is_empty() {
        Vec::new()
    } else {
        super::viewport_mesh::triangle_corner_normals(supports)
    };
    super::live::check_cancelled()?;
    let version = if !support_normals.is_empty() { 3 } else if normals.is_some() { 2 } else { 1 };
    file.write_all(b"ACVSCN1\0")?;
    write_u32(&mut file, version)?;
    for size in config.machine.build_volume_mm {
        write_f32(&mut file, size as f32)?;
    }
    write_u32(&mut file, model.triangles.len() as u32)?;
    write_u32(&mut file, (supports.len() + raft_walls.len()) as u32)?;
    write_u32(&mut file, layers.len() as u32)?;
    for (i, triangle) in model.triangles.iter().enumerate() {
        if i % 8192 == 0 {
            super::live::check_cancelled()?;
        }
        for (j, point) in triangle.0.iter().enumerate() {
            write_vec3(&mut file, *point)?;
            if let Some(normals) = normals {
                write_vec3(&mut file, normals[i][j])?;
            }
        }
    }
    for (i, triangle) in supports.iter().chain(raft_walls).enumerate() {
        if i % 8192 == 0 {
            super::live::check_cancelled()?;
        }
        let flat_normals = || {
            let [a, b, c] = triangle.0;
            let normal = (b - a).cross(c - a);
            let norm = normal.length_squared().sqrt();
            [if norm > 0.0 {
                Vec3 { x: normal.x / norm, y: normal.y / norm, z: normal.z / norm }
            } else {
                Vec3 { x: 0.0, y: 0.0, z: 1.0 }
            }; 3]
        };
        let face_normals = support_normals.get(i).copied().unwrap_or_else(flat_normals);
        for (point, normal) in triangle.0.into_iter().zip(face_normals) {
            write_vec3(&mut file, point)?;
            if version == 3 {
                write_vec3(&mut file, normal)?;
            }
        }
    }
    for layer in layers {
        super::live::check_cancelled()?;
        write_f32(&mut file, layer.z as f32)?;
        write_u32(&mut file, layer.contours.len() as u32)?;
        for contour in &layer.contours {
            write_u32(&mut file, contour.len() as u32)?;
            for point in contour {
                write_f32(&mut file, point.x as f32)?;
                write_f32(&mut file, point.y as f32)?;
            }
        }
    }
    if let Some((estimates, parts)) = estimates {
        write_print_estimates(&mut file, estimates)?;
        // Optional ownership trailer. Never infer an owner by the closest
        // model: adjacent rafts and branches can overlap in projection.
        file.write_all(b"ACVPART1")?;
        write_u32(&mut file, parts.len() as u32)?;
        for &[index, body, support] in parts {
            write_u32(&mut file, index as u32)?;
            write_u32(&mut file, if model.triangles.is_empty() { 0 } else { body as u32 })?;
            write_u32(&mut file, support as u32)?;
        }
    }
    file.flush()?;
    timings.lap("buffered scene export");
    Ok(())
}

/// Import previews retain the original face order even for interleaved meshes.
/// A label follows for each model triangle. Single objects need no trailer.
pub(super) fn append_import_parts(output: &Path, count: u32, labels: &[u32]) -> Result<()> {
    let mut file = BufWriter::new(File::options().append(true).open(output)?);
    file.write_all(b"ACVSPLT1")?;
    write_u32(&mut file, count)?;
    for &label in labels {
        write_u32(&mut file, label)?;
    }
    file.flush()?;
    Ok(())
}

/// Optional trailer shared by final slices and PWSZ inspection scenes.
/// Older ACV files end immediately after the layer contours.
pub(crate) fn write_print_estimates(
    file: &mut impl Write,
    estimates: &PrintEstimates,
) -> std::io::Result<()> {
    file.write_all(b"ACVSTAT1")?;
    file.write_all(&estimates.resin_ml.unwrap_or(-1.0).to_le_bytes())?;
    write_u32(file, estimates.layer_seconds.len() as u32)?;
    for seconds in &estimates.layer_seconds {
        file.write_all(&seconds.to_le_bytes())?;
    }
    Ok(())
}

fn write_vec3(file: &mut impl Write, point: Vec3) -> std::io::Result<()> {
    write_f32(file, point.x as f32)?;
    write_f32(file, point.y as f32)?;
    write_f32(file, point.z as f32)
}

fn write_u32(file: &mut impl Write, value: u32) -> std::io::Result<()> {
    file.write_all(&value.to_le_bytes())
}

fn write_f32(file: &mut impl Write, value: f32) -> std::io::Result<()> {
    file.write_all(&value.to_le_bytes())
}
