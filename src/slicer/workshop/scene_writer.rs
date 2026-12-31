use super::{super as slicer, *};
use std::{
    fs::{self, OpenOptions},
    io::{BufWriter, Write},
    path::PathBuf,
};
use zip::{CompressionMethod, ZipArchive, ZipWriter, write::SimpleFileOptions};

const EDITOR_MEMBER: &str = "anycubicstudio/scene.json";
pub(super) const IDENTITY: [f64; 16] = [
    1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1.,
];

#[derive(Debug, Deserialize)]
pub struct SceneSaveRequest {
    #[serde(flatten)]
    pub project: SceneProject,
    #[serde(default)]
    pub names: Vec<String>,
    #[serde(default)]
    pub geometry_partitions: BTreeMap<u32, [u32; 2]>,
    /// Optional editor controls keyed by source node. Geometry and support
    /// reuse always come from the standard linked copies, even without this.
    #[serde(default)]
    pub linear_patterns: BTreeMap<u32, serde_json::Value>,
}

#[derive(Debug)]
pub struct SceneSaveReport {
    pub models: usize,
    pub meshes: usize,
    pub contacts: usize,
    pub warnings: Vec<String>,
}

#[derive(Deserialize, Serialize)]
pub(super) struct EditorState {
    #[serde(default)]
    pub(super) version: u32,
    pub(super) machine: slicer::MachineConfig,
    pub(super) parts: BTreeMap<u32, PartState>,
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub(super) linear_patterns: BTreeMap<u32, serde_json::Value>,
}

#[derive(Deserialize, Serialize)]
pub(super) struct PartState {
    pub(super) visible: bool,
    pub(super) supports: SupportConfig,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub(super) geometry_partitions: Option<[u32; 2]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub(super) copy_source_node: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub(super) copy_rotation_z_deg: Option<f64>,
}

pub(super) fn read_editor_state(zip: &mut ZipArchive<File>) -> Result<Option<EditorState>> {
    if zip.index_for_name(EDITOR_MEMBER).is_none() {
        return Ok(None);
    }
    let data = read_member(zip, EDITOR_MEMBER, MAX_NODE_BYTES)?;
    Ok(Some(serde_json::from_slice(&data)?))
}

struct SourceArchive {
    zip: ZipArchive<File>,
    meshes: BTreeMap<u32, (ReferenceMesh, Option<u32>)>,
}

impl SourceArchive {
    fn load_meshes(&mut self, node: &MainNode) -> Result<Mesh> {
        let mut triangles = Vec::new();
        for &id in &node.mesh_ids {
            if let std::collections::btree_map::Entry::Vacant(entry) = self.meshes.entry(id) {
                let Ok(mesh) = scene_mesh(&mut self.zip, id) else { continue };
                entry.insert((mesh, None));
            }
            node.append_mesh(&self.meshes[&id].0, &mut triangles);
        }
        if triangles.is_empty() {
            return Err(invalid(format!("mainnode {} has no readable meshes", node.id)));
        }
        Ok(Mesh { triangles })
    }
}

struct StagedFile(PathBuf);

impl Drop for StagedFile {
    fn drop(&mut self) {
        let _ = fs::remove_file(&self.0);
    }
}

struct SavedCopySource {
    mesh_ids: Vec<u32>,
    matrix: [f64; 16],
    rotation: [f32; 4],
    graph: NativeGraph,
    support_placement: [f64; 16],
}

/// Write the indexed meshes, transforms and TreeGroups used by Photon Workshop
/// 4.1. The separate editor member stores settings without a native equivalent.
pub fn save_scene(request: &SceneSaveRequest, output: impl AsRef<Path>) -> Result<SceneSaveReport> {
    let project = &request.project;
    if project.objects.is_empty() || project.objects.len() > 10_000 {
        return Err(invalid("PWSCENE save requires between 1 and 10,000 models"));
    }
    if project
        .objects
        .iter()
        .any(|object| object.source_type != SceneObjectType::Model)
    {
        return Err(invalid(
            "PWSCENE save requires a 3D plate without PCB artwork",
        ));
    }
    if !request.names.is_empty() && request.names.len() != project.objects.len() {
        return Err(invalid("model names do not match the number of parts"));
    }
    slicer::validate_config(&project.config)?;
    let output = output.as_ref();
    let temporary =
        StagedFile(output.with_file_name(format!(".pwscene-{}.tmp", uuid::Uuid::new_v4())));
    let file = OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(&temporary.0)?;
    let mut zip = ZipWriter::new(BufWriter::with_capacity(256 * 1024, file));
    let mut editor = EditorState {
        // v2 preserves an explicitly chosen straight trunk even if every
        // field coincides with the former built-in defaults.
        version: 2,
        machine: project.config.machine.clone(),
        parts: BTreeMap::new(),
        linear_patterns: request.linear_patterns.clone(),
    };
    let mut archives = BTreeMap::<PathBuf, SourceArchive>::new();
    let mut next_mesh = 0_u32;
    let mut mesh_bytes = 0_u64;
    let mut contacts = 0;
    let mut warnings = Vec::new();

    let mut sources = BTreeMap::<usize, SavedCopySource>::new();
    let mut linked_copies = BTreeMap::<usize, Vec<usize>>::new();
    let mut placements = BTreeMap::new();
    for (index, object) in project.objects.iter().enumerate() {
        if let Some(source) = object.copy_source {
            linked_copies.entry(source).or_default().push(index);
        }
    }
    let indices = 0..project.objects.len();
    for index in indices
        .clone()
        .filter(|&i| project.objects[i].copy_source.is_none())
        .chain(indices.filter(|&i| project.objects[i].copy_source.is_some()))
    {
        slicer::live::check_cancelled()?;
        let object = &project.objects[index];
        let id = index as u32;
        let source = object
            .input
            .file_name()
            .and_then(|name| name.to_str())
            .unwrap_or("Model");
        let name = request
            .names
            .get(index)
            .filter(|name| !name.is_empty())
            .map_or(source, String::as_str);
        if let Some(source_index) = object.copy_source {
            let saved = sources
                .get(&source_index)
                .ok_or_else(|| invalid(format!("{name}: invalid linked model source")))?;
            let placement: slicer::CopyPlacement = placements[&index];
            let pose = placement.matrix();
            let matrix = multiply(&pose, &saved.matrix);
            let support_placement = multiply(&pose, &saved.support_placement);
            let [x, y, z, w] = saved.rotation;
            let (sin, cos) = (placement.yaw_deg.to_radians() as f32 * 0.5).sin_cos();
            let rotation = [
                cos * x - sin * y,
                cos * y + sin * x,
                cos * z + sin * w,
                cos * w - sin * z,
            ];
            let inverse = multiply(&invert_affine(&matrix)?, &support_placement);
            let graph_json = saved.graph.encode(inverse)?;
            let node = encode_node(
                id,
                object.visible,
                source,
                name,
                &saved.mesh_ids,
                &matrix,
                rotation,
                &inverse,
                &graph_json,
                saved.graph.contacts > 0,
            )?;
            member(&mut zip, &format!("mainnodes/node_{id}.nd"), &node)?;
            let source_state = &editor.parts[&(source_index as u32)];
            editor.parts.insert(
                id,
                PartState {
                    visible: object.visible,
                    supports: source_state.supports.clone(),
                    geometry_partitions: source_state.geometry_partitions,
                    copy_source_node: Some(source_index as u32),
                    copy_rotation_z_deg: (placement.yaw_deg != 0.0).then_some(placement.yaw_deg),
                },
            );
            contacts += saved.graph.contacts;
            continue;
        }
        let config = slicer::instance_config(&project.config, object)?;
        let mut archived = None;
        let mut archive = None;
        let mut model = if let Some(node_id) = object.workshop_node {
            let path = object.input.canonicalize()?;
            let archive = archive.insert(match archives.entry(path.clone()) {
                std::collections::btree_map::Entry::Vacant(entry) => entry.insert(SourceArchive {
                    zip: open_scene(&path)?,
                    meshes: BTreeMap::new(),
                }),
                std::collections::btree_map::Entry::Occupied(entry) => entry.into_mut(),
            });
            let bytes = mainnode_bytes(&mut archive.zip, node_id)?;
            let mut node = MainNode::parse(node_id, &bytes)?;
            let model = archive.load_meshes(&node)?;
            let complete_mesh = node.mesh_ids.iter().all(|id| archive.meshes.contains_key(id));
            node.mesh_ids.retain(|id| archive.meshes.contains_key(id));
            let group = complete_mesh.then(|| tree_group_from_node(&bytes).ok()).flatten();
            archived = Some((node, group));
            model
        } else {
            object.load_model(&config.gmsh_path, slicer::tessellation_error_mm(&config))?
        };
        let geometry_partitions = request.geometry_partitions.get(&id).copied();
        if geometry_partitions.is_some_and(|[cavity, lattice]| {
            cavity == 0 || cavity > lattice || lattice as usize > model.triangles.len()
        }) {
            return Err(invalid(format!("{name}: invalid hollow mesh ranges")));
        }
        let source_min = model.bounds().0;
        let placement = model.apply_transform_matrix(&config.transform)?;
        let minimum = model.bounds().0;
        if ![minimum.x, minimum.y, minimum.z]
            .iter()
            .all(|v| v.is_finite())
        {
            return Err(invalid(format!("{name}: invalid model placement")));
        }
        if let Some(copies) = linked_copies.get(&index) {
            for &copy in copies {
                let placement = slicer::CopyPlacement::between(
                    &object.transform,
                    &project.objects[copy].transform,
                    &model,
                )?;
                placements.insert(copy, placement);
            }
        }

        let (graph, lift, support_placement) = prepare_graph(
            object,
            &config,
            archived.as_ref(),
            &placement,
            source_min,
            minimum,
        )
        .map_err(|error| invalid(format!("{name}: {error}")))?;
        if let Some(message) = &graph.warning {
            warnings.push(format!("{name}: {message}"));
        }
        contacts += graph.contacts;

        // Reuse the original indexed mesh and quaternion for untouched linear
        // transforms. Bake the edited linear geometry into a new local mesh so
        // signed scale and composed rotations are representable without shear.
        let translation_only =
            config.transform.rotation_deg == [0.; 3] && config.transform.scale == [1.; 3];
        let (mesh_ids, mut matrix, rotation) = if let Some((node, _)) = &archived
            && translation_only
        {
            let archive = archive.unwrap();
            let mut ids = Vec::with_capacity(node.mesh_ids.len());
            for source_id in &node.mesh_ids {
                let (mesh, saved_id) = archive.meshes.get_mut(source_id).unwrap();
                if let Some(id) = saved_id {
                    ids.push(*id);
                } else {
                    let id = write_mesh(
                        &mut zip,
                        &mut next_mesh,
                        &mut mesh_bytes,
                        &mesh.vertices,
                        &mesh.faces,
                    )?;
                    *saved_id = Some(id);
                    ids.push(id);
                }
            }
            (ids, multiply(&placement, &node.matrix), node.rotation)
        } else {
            let mut matrix = IDENTITY;
            matrix[12..15].copy_from_slice(&[
                config.transform.translation_mm[0],
                config.transform.translation_mm[1],
                minimum.z,
            ]);
            for point in model
                .triangles
                .iter_mut()
                .flat_map(|triangle| triangle.0.iter_mut())
            {
                point.x -= matrix[12];
                point.y -= matrix[13];
                point.z -= matrix[14];
            }
            let (vertices, faces) = indexed_triangles(&model.triangles);
            let mesh = write_mesh(&mut zip, &mut next_mesh, &mut mesh_bytes, &vertices, &faces)?;
            (vec![mesh], matrix, [0., 0., 0., 1.])
        };
        matrix[14] += lift;
        let inverse = multiply(&invert_affine(&matrix)?, &support_placement);
        let graph_json = graph.encode(inverse)?;
        let node = encode_node(
            id,
            object.visible,
            source,
            name,
            &mesh_ids,
            &matrix,
            rotation,
            &inverse,
            &graph_json,
            graph.contacts > 0,
        )?;
        member(&mut zip, &format!("mainnodes/node_{id}.nd"), &node)?;

        let mut supports = object.supports.clone();
        let yaw = object
            .support_rotation_z_deg
            .unwrap_or(config.transform.rotation_deg[2]);
        if (!supports.manual_points.is_empty() || supports.automatic_points.is_some())
            && (yaw != config.transform.rotation_deg[2] || object.support_source_xy_mm.is_some())
        {
            let mut reference =
                object.load_model(&config.gmsh_path, slicer::tessellation_error_mm(&config))?;
            let mut pose = config.transform.clone();
            pose.rotation_deg[2] = yaw;
            if let Some(source) = object.support_source_xy_mm {
                pose.translation_mm[..2].copy_from_slice(&source);
            }
            let reference = reference.apply_transform_matrix(&pose)?;
            let delta = multiply(&placement, &invert_affine(&reference)?);
            for point in supports.manual_points.iter_mut().chain(supports.automatic_points.iter_mut().flatten()) {
                point.contact_mm = affine_point(&delta, point.contact_mm);
                point.surface_normal = point.surface_normal.and_then(|normal| affine_normal(&delta, normal));
                if let Some(z) = &mut point.base_z_mm {
                    *z += delta[14];
                }
            }
        }
        editor.parts.insert(
            id,
            PartState {
                visible: object.visible,
                supports,
                geometry_partitions,
                copy_source_node: None,
                copy_rotation_z_deg: None,
            },
        );
        if linked_copies.contains_key(&index) {
            sources.insert(
                index,
                SavedCopySource {
                    mesh_ids,
                    matrix,
                    rotation,
                    graph,
                    support_placement,
                },
            );
        }
    }

    let profile = slicer::writer::machine_profile(&project.config, false)?;
    member(
        &mut zip,
        "config/anycubic_photon_resins.pwsp",
        &serde_json::to_vec(&profile)?,
    )?;
    member(&mut zip, "config/custom_resin_names.json", b"")?;
    member(
        &mut zip,
        "multi_plates.bin",
        &encode_plate(project.objects.len() as u32),
    )?;
    member(&mut zip, EDITOR_MEMBER, &serde_json::to_vec(&editor)?)?;
    let mut header = [0; 100];
    let signature = b"ANYCUBIC-SCENE\0\0ANYCUBIC-PC4.1.0";
    header[..signature.len()].copy_from_slice(signature);
    let count = project.objects.len() as u32;
    for (slot, word) in header[80..]
        .chunks_exact_mut(4)
        .zip([3, next_mesh, count, count, 0])
    {
        slot.copy_from_slice(&word.to_le_bytes());
    }
    member(&mut zip, "header", &header)?;
    let mut file = zip.finish()?;
    file.flush()?;
    file.get_ref().sync_all()?;
    drop(file);
    drop(archives);
    fs::rename(&temporary.0, output)?;
    Ok(SceneSaveReport {
        models: project.objects.len(),
        meshes: next_mesh as usize,
        contacts,
        warnings,
    })
}

struct NativeGraph {
    group: Option<TreeGroup>,
    contacts: usize,
    warning: Option<String>,
}

impl NativeGraph {
    fn encode(&self, inverse: [f64; 16]) -> Result<Vec<u8>> {
        let mut envelope = match &self.group {
            Some(group) => serde_json::json!({"TreeGroup": group}),
            None => serde_json::json!({"TreeGroup": {
                "baseConfig": -1, "modelConfigfId": -1, "config": {
                    "configsContainer": {"configVec": []}, "idToConfigMap": []
                }, "treeMap": [], "supportTipMap": [], "crossBarMap": [], "projectPoints": []
            }}),
        };
        envelope["TreeGroup"]["invert_matrix"] = serde_json::json!(inverse);
        Ok(serde_json::to_vec(&envelope)?)
    }
}

fn prepare_graph(
    object: &SceneObjectConfig,
    config: &SlicerConfig,
    archived: Option<&(MainNode, Option<TreeGroup>)>,
    placement: &[f64; 16],
    source_min: Vec3,
    minimum: Vec3,
) -> Result<(NativeGraph, f64, [f64; 16])> {
    let empty = |warning| {
        (
            NativeGraph {
                group: None,
                contacts: 0,
                warning,
            },
            0.0,
            IDENTITY,
        )
    };
    let supports = &config.supports;
    if !supports.wants_supports() {
        return Ok(empty(None));
    }
    if let Some((node, Some(group))) = archived
        && object.workshop_supports == Some(WorkshopSupportSource::Saved)
        && !group.support_tip_map.is_empty()
        && config.transform.scale == [1.; 3]
        && config.transform.rotation_deg[..2] == [0.; 2]
        && (source_min.z - minimum.z).abs() < 1.0e-4
        && supports.manual_points.is_empty()
        && supports.automatic_points.is_none()
        && group.support_settings().is_ok_and(|settings| settings.workshop == supports.workshop)
    {
        let world = multiply(&multiply(placement, &node.matrix), &group.invert_matrix);
        return Ok((
            NativeGraph {
                group: Some(group.clone()),
                contacts: group.support_tip_map.len(),
                warning: None,
            },
            0.0,
            world,
        ));
    }
    Ok(empty(Some(
        "stored support settings for NCSlicer regeneration".into(),
    )))
}

pub(super) fn multiply(left: &[f64; 16], right: &[f64; 16]) -> [f64; 16] {
    std::array::from_fn(|i| {
        (0..4)
            .map(|j| left[i % 4 + 4 * j] * right[i / 4 * 4 + j])
            .sum()
    })
}

fn member(zip: &mut ZipWriter<BufWriter<File>>, name: &str, bytes: &[u8]) -> Result<()> {
    zip.start_file(
        name,
        SimpleFileOptions::default().compression_method(CompressionMethod::Deflated),
    )?;
    zip.write_all(bytes)?;
    Ok(())
}

fn write_mesh(
    zip: &mut ZipWriter<BufWriter<File>>,
    next_id: &mut u32,
    total: &mut u64,
    vertices: &[[f32; 3]],
    faces: &[[u32; 3]],
) -> Result<u32> {
    let size = 20 + (vertices.len() as u64 + faces.len() as u64) * 12;
    if faces.is_empty() || size > MAX_MESH_BYTES || *total + size > MAX_TOTAL_BYTES {
        return Err(invalid("PWSCENE mesh size exceeds supported limits"));
    }
    if vertices
        .iter()
        .flatten()
        .any(|coordinate| !coordinate.is_finite())
    {
        return Err(invalid("invalid coordinate in PWSCENE mesh"));
    }
    let id = *next_id;
    *next_id += 1;
    *total += size;
    let mut bytes = Vec::with_capacity(size as usize);
    words(&mut bytes, [id, 3, 1, (vertices.len() * 3) as u32]);
    for vertex in vertices {
        words(&mut bytes, vertex.map(f32::to_bits));
    }
    words(&mut bytes, [(faces.len() * 3) as u32]);
    for face in faces {
        words(&mut bytes, *face);
    }
    member(zip, &format!("meshes/mesh_{id}.vf"), &bytes)?;
    Ok(id)
}

#[allow(clippy::too_many_arguments)]
fn encode_node(
    id: u32,
    visible: bool,
    source: &str,
    name: &str,
    mesh_ids: &[u32],
    matrix: &[f64; 16],
    rotation: [f32; 4],
    inverse: &[f64; 16],
    graph: &[u8],
    has_supports: bool,
) -> Result<Vec<u8>> {
    if source.len() > 1024 * 1024 || name.len() > 1024 * 1024 {
        return Err(invalid("PWSCENE model name exceeds size limit"));
    }
    if matrix
        .iter()
        .chain(inverse)
        .any(|value| !(*value as f32).is_finite())
    {
        return Err(invalid("PWSCENE transform exceeds the native float range"));
    }
    let mut bytes = Vec::new();
    words(&mut bytes, [id, if visible { 0x3f } else { 0 }, 6, id + 1]);
    string(&mut bytes, source);
    string(&mut bytes, name);
    words(&mut bytes, [1, id, 1, 6, mesh_ids.len() as u32]);
    words(&mut bytes, mesh_ids.iter().copied());
    words(&mut bytes, [1.0_f32.to_bits(); 3]);
    words(&mut bytes, matrix.map(|value| (value as f32).to_bits()));
    words(&mut bytes, IDENTITY.map(|value| (value as f32).to_bits()));
    words(&mut bytes, rotation.map(f32::to_bits));
    // Default display fields and empty model annotation/index vectors.
    words(&mut bytes, [0, 0, 1, 0, 0xfbe8_0384, 0xfbe8_0384, 0, 0]);
    // SupportDataState, SupportMeshMask, and SupportMeshId in scene_gpu_mnode.
    words(
        &mut bytes,
        [
            if has_supports { 2 } else { 1 },
            if visible { 11 } else { 0 },
            id,
        ],
    );
    words(&mut bytes, inverse.map(|value| (value as f32).to_bits()));
    words(&mut bytes, [1.0_f32.to_bits(); 3]);
    words(&mut bytes, [graph.len() as u32]);
    bytes.extend_from_slice(graph);
    if bytes.len() as u64 > MAX_NODE_BYTES {
        return Err(invalid("PWSCENE node exceeds size limit"));
    }
    Ok(bytes)
}

fn encode_plate(count: u32) -> Vec<u8> {
    let mut bytes = Vec::new();
    words(&mut bytes, [2]);
    // Workshop uses an empty auxiliary plate and the active plate at the origin.
    for (id, x, count) in [(0, 287.9391_f32, 0), (1, 0.0, count)] {
        words(&mut bytes, [id, 0]);
        bytes.push(0);
        words(&mut bytes, [x.to_bits(), 0, 0, count]);
        words(&mut bytes, 0..count);
    }
    bytes
}

fn string(bytes: &mut Vec<u8>, value: &str) {
    words(bytes, [value.len() as u32]);
    bytes.extend_from_slice(value.as_bytes());
}

fn words(bytes: &mut Vec<u8>, values: impl IntoIterator<Item = u32>) {
    for value in values {
        bytes.extend_from_slice(&value.to_le_bytes());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn saves_embedded_geometry_and_keeps_the_destination_on_failure() {
        let input = Path::new(env!("CARGO_MANIFEST_DIR")).join("test/test.stl");
        let object = SceneObjectConfig {
            input,
            workshop_node: None,
            cavity_start: None,
            lattice_start: None,
            workshop_supports: None,
            support_rotation_z_deg: None,
            support_source_xy_mm: None,
            copy_source: None,
            source_type: SceneObjectType::Model,
            visible: false,
            transform: Transform {
                translation_mm: [28.0, -14.0, 3.5],
                rotation_deg: [15.0, 20.0, 40.0],
                scale: [-1.0, 1.2, 0.8],
                ..Transform::default()
            },
            supports: SupportConfig {
                enabled: false,
                ..SupportConfig::default()
            },
            pcb: Default::default(),
        };
        let mut config = SlicerConfig::default();
        config.machine.build_volume_mm[2] = 210.0;
        let mut expected = object
            .load_model(&config.gmsh_path, slicer::tessellation_error_mm(&config))
            .unwrap();
        expected.apply_transform(&object.transform).unwrap();
        let mut request = SceneSaveRequest {
            project: SceneProject {
                config,
                objects: vec![object],
            },
            names: vec!["Деталь".into()],
            geometry_partitions: BTreeMap::from([(0, [12, 24])]),
            linear_patterns: BTreeMap::new(),
        };
        let output = std::env::temp_dir().join(format!(
            "anycubic-save-test-{}.pwscene",
            uuid::Uuid::new_v4()
        ));
        let output = StagedFile(output);
        let report = save_scene(&request, &output.0).unwrap();
        assert_eq!((report.models, report.meshes, report.contacts), (1, 1, 0));
        let reopened = import_scene(&output.0).unwrap();
        assert_eq!(reopened.names, request.names);
        assert_eq!(reopened.geometry_partitions, request.geometry_partitions);
        assert!(!reopened.project.objects[0].visible);
        assert!(!reopened.project.objects[0].supports.enabled);
        assert_eq!(reopened.project.config.machine.build_volume_mm[2], 210.0);
        let embedded = load_scene_model(&output.0, 0).unwrap();
        assert_eq!(embedded.triangles.len(), expected.triangles.len());
        for (actual, expected) in embedded.triangles.iter().zip(&expected.triangles) {
            for (actual, expected) in actual.0.iter().zip(&expected.0) {
                assert!((*actual - *expected).length_squared().sqrt() < 1.0e-5);
            }
        }

        let valid_archive = fs::read(&output.0).unwrap();
        request.project.objects[0].input = output.0.with_extension("missing.stl");
        assert!(save_scene(&request, &output.0).is_err());
        assert_eq!(fs::read(&output.0).unwrap(), valid_archive);
    }
}
