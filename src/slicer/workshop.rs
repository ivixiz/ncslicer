//! Workshop reference readers and recovered local tree-merge rules.
//! See docs/workshop-support-reconstruction.md for the evidence and the
//! differences between the reference graphs and the native generator.

use crate::{Error, Result};
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::{
    collections::{BTreeMap, BTreeSet},
    fs::File,
    io::{Cursor, Read},
    path::Path,
};

use super::{
    SceneObjectConfig, SceneObjectType, SceneProject, SlicerConfig, SupportConfig, Transform,
    WorkshopSupportConfig, WorkshopSupportSource,
    mesh::{Mesh, Triangle, Vec3},
    support::GeneratedSupports,
    viewer_scene::write_viewer_model_with_normals,
    viewport_mesh::{DisplayDetail, corner_normals, simplify},
};

const MAX_NODE_BYTES: u64 = 64 * 1024 * 1024;
const MAX_MESH_BYTES: u64 = 512 * 1024 * 1024;
const MAX_TOTAL_BYTES: u64 = 1024 * 1024 * 1024;

mod scene_writer;
pub use scene_writer::{SceneSaveRequest, save_scene};

fn invalid(message: impl Into<String>) -> Error {
    Error::InvalidWorkshopReference(message.into())
}

/// Factory data, with original field names and units, not guessed equivalents.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FactoryPreset {
    pub name: String,
    pub groups: BTreeMap<String, BTreeMap<String, Value>>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FactoryLibrary {
    pub version: String,
    pub active_support: String,
    pub presets: Vec<FactoryPreset>,
}

/// Local merge arithmetic recovered from TreeSupportLib. The generator uses
/// this for neighbours and attachment heights, alongside its own geometry and
/// collision checks.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct MergeRules {
    pub anchor_distance_mm: f32,
    /// Minimum inclination above XY, NOT the old generator's maximum from Z.
    pub minimum_branch_angle_deg: f32,
    pub maximum_branches: u32,
    pub merge_position_drop_mm: f32,
}

impl FactoryPreset {
    pub fn merge_rules(&self) -> Result<MergeRules> {
        let number = |group: &str, key: &str| -> Result<f32> {
            self.groups
                .get(group)
                .and_then(|g| g.get(key))
                .and_then(Value::as_f64)
                .map(|v| v as f32)
                .filter(|v| v.is_finite())
                .ok_or_else(|| invalid(format!("missing/invalid {group}.{key}")))
        };
        let rules = MergeRules {
            anchor_distance_mm: number("anchors", "anchorDistance")?,
            minimum_branch_angle_deg: number("bar_shape_connection", "shpTrunkMaxBranchAngle")?,
            maximum_branches: self
                .groups
                .get("bar_shape_connection")
                .and_then(|g| g.get("shpBrunchMaxNum"))
                .and_then(Value::as_u64)
                .and_then(|n| u32::try_from(n).ok())
                .filter(|n| *n > 0)
                .ok_or_else(|| invalid("invalid shpBrunchMaxNum"))?,
            merge_position_drop_mm: number("bar_shape_connection", "shpMergePosDropDis")?,
        };
        if rules.anchor_distance_mm <= 0.0
            || !(0.0..=90.0).contains(&rules.minimum_branch_angle_deg)
            || rules.merge_position_drop_mm < 0.0
        {
            return Err(invalid("invalid merge rule dimensions/angle"));
        }
        Ok(rules)
    }
}

impl MergeRules {
    /// FUN_18007cec0: start at anchorDistance*4; three passes, halve each time.
    /// The original search is a 3D radius query, not a flat XY root-zone grid.
    pub fn search_radii_mm(&self) -> [f32; 3] {
        let first = self.anchor_distance_mm * 4.0;
        [first, first * 0.5, first * 0.5 * 0.5]
    }

    /// FUN_18007cec0 @ 0x18007d8xx..0x18007d9xx, using degrees conversion from
    /// FUN_18000aba0 and Euclidean distance from FUN_18000ad00.
    /// A candidate stays on the chosen trunk's XY, drops according to the
    /// child's horizontal distance, is capped at the trunk top, and is rejected
    /// below the lower trunk node. Collision tests MUST still follow this step.
    pub fn attachment(
        &self,
        trunk_upper: [f32; 3],
        trunk_lower_z: f32,
        child: [f32; 3],
    ) -> Option<[f32; 3]> {
        if trunk_upper
            .iter()
            .chain(&child)
            .chain(std::iter::once(&trunk_lower_z))
            .any(|v| !v.is_finite())
            || trunk_lower_z > trunk_upper[2]
            || !self.minimum_branch_angle_deg.is_finite()
            || !(0.0..=90.0).contains(&self.minimum_branch_angle_deg)
        {
            return None;
        }
        let dx = child[0] - trunk_upper[0];
        let dy = child[1] - trunk_upper[1];
        let distance = (dx * dx + dy * dy).sqrt();
        // Explicit numerical guard: a 90° rule allows only vertical members.
        // MSVC tanf(pi/2 as float) is not a reliable representation of infinity.
        if self.minimum_branch_angle_deg == 90.0 && distance > 0.0 {
            return None;
        }
        // DAT_1801a9e88 = 3.1415926, not the standard library's full PI.
        const WORKSHOP_PI: f64 = f64::from_bits(0x4009_21fb_4d12_d84a);
        let radians = ((f64::from(self.minimum_branch_angle_deg) / 180.0) * WORKSHOP_PI) as f32;
        let z = if distance == 0.0 {
            child[2]
        } else {
            child[2] - radians.tan() * distance
        };
        if !z.is_finite() || z < trunk_lower_z {
            return None;
        }
        Some([trunk_upper[0], trunk_upper[1], z.min(trunk_upper[2])])
    }
}

/// Pivot selection inside FUN_18007cec0: mean the already-filtered eligible
/// points, then choose an EXISTING candidate nearest that centroid. Do not
/// create a new trunk at the centroid. Equal-distance ties retain input order;
/// reproducing the DLL's KD-query ordering is separate work.
pub fn merge_pivot(points: &[[f32; 3]]) -> Option<usize> {
    if points.is_empty() || points.iter().flatten().any(|v| !v.is_finite()) {
        return None;
    }
    let mut centroid = [0.0f32; 3];
    for point in points {
        for i in 0..3 {
            centroid[i] += point[i];
        }
    }
    for c in &mut centroid {
        *c /= points.len() as f32;
    }
    if centroid.iter().any(|v| !v.is_finite()) {
        return None;
    }
    let mut best = None;
    let mut distance = f32::INFINITY;
    for (index, point) in points.iter().enumerate() {
        let d = ((point[0] - centroid[0]).powi(2)
            + (point[1] - centroid[1]).powi(2)
            + (point[2] - centroid[2]).powi(2))
        .sqrt();
        if d < distance {
            distance = d;
            best = Some(index);
        }
    }
    best
}

impl FactoryLibrary {
    pub fn read(path: impl AsRef<Path>) -> Result<Self> {
        let mut data = Vec::new();
        File::open(path)?
            .take(2 * 1024 * 1024 + 1)
            .read_to_end(&mut data)?;
        if data.len() > 2 * 1024 * 1024 {
            return Err(invalid("factory config exceeds 2 MiB"));
        }
        Self::parse(&data)
    }

    pub fn parse(data: &[u8]) -> Result<Self> {
        let root: Value = serde_json::from_slice(data)?;
        let text = |key: &str| -> Result<String> {
            root["config_support"][key]
                .as_str()
                .map(str::to_owned)
                .ok_or_else(|| invalid(format!("missing config_support.{key}")))
        };
        let mut result = Self {
            version: text("version")?,
            active_support: text("active_support")?,
            presets: Vec::new(),
        };
        let array = root["factory_support"]
            .as_array()
            .ok_or_else(|| invalid("missing factory_support array"))?;
        let mut names = BTreeSet::new();
        for value in array {
            let preset = FactoryPreset::from_groups(value)?;
            if !names.insert(preset.name.clone()) {
                return Err(invalid(format!("duplicate preset {}", preset.name)));
            }
            result.presets.push(preset);
        }
        // FUN_1802e51a0: the file itself is Heavy, Light, Medium; the UI isn't.
        result.presets.sort_by_key(|p| match p.name.as_str() {
            "Light" => 0,
            "Medium" => 1,
            "Heavy" => 2,
            _ => 3,
        });
        Ok(result)
    }
}

impl FactoryPreset {
    fn from_groups(value: &Value) -> Result<Self> {
        let mut groups = BTreeMap::<String, BTreeMap<String, Value>>::new();
        for entry in value
            .as_array()
            .ok_or_else(|| invalid("preset must be an array of groups"))?
        {
            for (key, fields) in entry
                .as_object()
                .ok_or_else(|| invalid("preset group must be an object"))?
            {
                let fields = fields
                    .as_object()
                    .ok_or_else(|| invalid(format!("{key} must be an object")))?;
                if groups
                    .insert(
                        key.clone(),
                        fields
                            .iter()
                            .map(|(key, value)| (key.clone(), value.clone()))
                            .collect(),
                    )
                    .is_some()
                {
                    return Err(invalid(format!("duplicate preset group {key}")));
                }
            }
        }
        let name = groups
            .get("property")
            .and_then(|group| group.get("support_name"))
            .and_then(Value::as_str)
            .filter(|name| !name.trim().is_empty())
            .ok_or_else(|| invalid("missing property.support_name"))?
            .to_owned();
        Ok(Self { name, groups })
    }

    fn apply_fields(&self, fields: &mut Value) -> Result<usize> {
        let mut mapped = 0;
        for (group, values) in &self.groups {
            for (key, value) in values {
                let target = match (group.as_str(), key.as_str()) {
                    ("anchors", "reinforceRadius") => "reinforceHeight",
                    ("top_connection", "topContactWidth") => "supportUpLinkUpWidth",
                    ("bottom_connection", "btmContactWidth") => "supportDownLinkDownWidth",
                    ("bottom_connection", "btmMinAngleToSurface") => "downLinkToFaceMinAngle",
                    ("bottom_connection", "btmMaxAngleToVertical") => "downLinkMaxDegrees",
                    ("filter_connection", "removefilterShort") => "barFilterShort",
                    ("filter_connection", "filterShortSupportLength") => {
                        "barFilterShortSupportLength"
                    }
                    ("bar_shape_connection", "shpMergePosDropDis") => "mergePosDropDis",
                    ("advance_simplified", "supportFaceMinArea") => "supportFacesMinArea",
                    (_, key) => key,
                };
                if let Some(field) = fields.get_mut(target) {
                    *field = if target == "basePlateType" {
                        base_plate_type(value)?
                    } else {
                        value.clone()
                    };
                    mapped += 1;
                }
            }
        }
        Ok(mapped)
    }
}

fn base_plate_type(value: &Value) -> Result<Value> {
    let name = value
        .as_u64()
        .and_then(|index| usize::try_from(index).ok())
        .and_then(|index| ["rectangle", "convex_hull", "minimum_area", "project_area"].get(index))
        .ok_or_else(|| invalid("unknown Workshop base plate type"))?;
    Ok(Value::from(*name))
}

#[derive(Debug, Serialize)]
pub struct ScriptPreset {
    pub name: String,
    pub settings: SupportConfig,
}

/// Reads the PWSS groups in export order. Workshop matches current parameter
/// overrides to the default profile by its embedded name (FUN_1802e031e).
pub fn parse_support_script(data: &[u8]) -> Result<Vec<ScriptPreset>> {
    const MAX_BYTES: usize = 2 * 1024 * 1024;
    if data.len() > MAX_BYTES {
        return Err(invalid("support script exceeds 2 MiB"));
    }
    let data = data.strip_prefix(&[0xef, 0xbb, 0xbf]).unwrap_or(data);
    let root: Value = serde_json::from_slice(data)?;
    let read = |entries: &Value| -> Result<Vec<FactoryPreset>> {
        let array = entries
            .as_array()
            .ok_or_else(|| invalid("expected an array of presets"))?;
        let mut names = BTreeSet::new();
        array
            .iter()
            .map(|entry| {
                let preset = FactoryPreset::from_groups(entry)?;
                if !names.insert(preset.name.clone()) {
                    return Err(invalid(format!("duplicate preset {}", preset.name)));
                }
                Ok(preset)
            })
            .collect()
    };
    let defaults = read(&root["default_param"])?;
    let current = root
        .get("current_param")
        .map(read)
        .transpose()?
        .unwrap_or_default();
    if defaults.is_empty() {
        return Err(invalid("support script has no default profiles"));
    }
    defaults
        .into_iter()
        .map(|preset| {
            let mut settings = SupportConfig::named_preset(&preset.name.to_ascii_lowercase())
                .filter(|config| config.workshop.is_some())
                .unwrap_or_else(|| SupportConfig::named_preset("medium").unwrap());
            let mut fields = serde_json::to_value(&settings.workshop)?;
            if preset.apply_fields(&mut fields)? == 0 {
                return Err(invalid(format!(
                    "preset {} has no support parameters",
                    preset.name
                )));
            }
            if let Some(profile) = current.iter().find(|profile| profile.name == preset.name) {
                profile.apply_fields(&mut fields)?;
            }
            let workshop: WorkshopSupportConfig = serde_json::from_value(fields)?;
            workshop.validate()?;
            settings.workshop = Some(workshop);
            Ok(ScriptPreset {
                name: preset.name,
                settings: settings.with_workshop_parameters(),
            })
        })
        .collect()
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct TreeNode {
    pub id: i64,
    pub attribute: i32,
    pub point: [f64; 3],
    #[serde(flatten)]
    pub extra: BTreeMap<String, Value>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TreeEdge {
    #[serde(rename = "parentNodeId1")]
    pub parent: i64,
    #[serde(rename = "childNodeId2")]
    pub child: i64,
    #[serde(flatten)]
    pub extra: BTreeMap<String, Value>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct SupportTree {
    pub id: i64,
    pub config_id: i64,
    pub support_tip_id: i64,
    pub is_valid: bool,
    pub is_ground_tree: bool,
    pub is_merge_from: bool,
    pub is_merge_to: bool,
    pub merge_to_tree_id: i64,
    pub node_map: Vec<(i64, TreeNode)>,
    pub connects: Vec<TreeEdge>,
    #[serde(flatten)]
    pub extra: BTreeMap<String, Value>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct SupportTip {
    pub tip_id: i64,
    pub face_index: i64,
    pub point: [f64; 3],
    // Original misspelling is part of the on-disk contract.
    #[serde(rename = "normnal")]
    pub normal: [f64; 3],
    pub attr: i32,
    pub attr_child: i32,
    #[serde(flatten)]
    pub extra: BTreeMap<String, Value>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct CrossBar {
    pub id: i64,
    pub config_id: i64,
    pub start_tree_id: i64,
    pub end_tree_id: i64,
    pub start_point: [f64; 3],
    pub end_point: [f64; 3],
    #[serde(flatten)]
    pub extra: BTreeMap<String, Value>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct TreeGroup {
    pub base_config: i64,
    #[serde(rename = "modelConfigfId")]
    pub model_config_id: i64,
    pub config: Value,
    #[serde(rename = "invert_matrix")]
    pub invert_matrix: [f64; 16],
    pub tree_map: Vec<(i64, SupportTree)>,
    pub support_tip_map: Vec<(i64, SupportTip)>,
    pub cross_bar_map: Vec<(i64, CrossBar)>,
    pub project_points: Value,
    #[serde(flatten)]
    pub extra: BTreeMap<String, Value>,
}

/// Locate a length-prefixed TreeGroup JSON inside the binary node. We do not
/// assume a fixed offset: source filenames and other strings have variable size.
/// This is a reference extractor, NOT a general .pwscene scene importer.
pub fn tree_group_from_node(bytes: &[u8]) -> Result<TreeGroup> {
    #[derive(Deserialize)]
    struct Envelope {
        #[serde(rename = "TreeGroup")]
        group: TreeGroup,
    }
    let group = serde_json::from_slice::<Envelope>(tree_group_payload(bytes)?)?.group;
    group.validate()?;
    Ok(group)
}

fn tree_group_payload(bytes: &[u8]) -> Result<&[u8]> {
    const MARKER: &[u8] = b"{\"TreeGroup\"";
    let mut found = None;
    for start in bytes
        .windows(MARKER.len())
        .enumerate()
        .filter_map(|(i, w)| (w == MARKER).then_some(i))
    {
        if start < 4 {
            continue;
        }
        let length = u32::from_le_bytes(bytes[start - 4..start].try_into().unwrap()) as usize;
        let Some(end) = start.checked_add(length).filter(|&e| e <= bytes.len()) else {
            continue;
        };
        if found.replace(&bytes[start..end]).is_some() {
            return Err(invalid("multiple TreeGroup payloads in one node"));
        }
    }
    found.ok_or_else(|| invalid("node has no valid length-prefixed TreeGroup JSON"))
}

fn ids<T>(entries: &[(i64, T)], name: &str) -> Result<BTreeSet<i64>> {
    let set: BTreeSet<_> = entries.iter().map(|(id, _)| *id).collect();
    if set.len() != entries.len() {
        return Err(invalid(format!("duplicate {name} IDs")));
    }
    Ok(set)
}

impl TreeGroup {
    /// Check identities, finite coordinates and graph references without trying
    /// to infer which archived/merged tree records contribute printable mesh.
    pub fn validate(&self) -> Result<()> {
        let trees = ids(&self.tree_map, "tree")?;
        let tips = ids(&self.support_tip_map, "tip")?;
        ids(&self.cross_bar_map, "crossbar")?;
        for (id, tree) in &self.tree_map {
            if *id != tree.id {
                return Err(invalid(format!("tree {id}: ID/contact reference mismatch")));
            }
            // Workshop may append a synthetic ground tree solely to reinforce
            // an existing support.  The user's known-good 9.11.pwscene has two
            // such records: isReinForceSingleTree=true, a valid
            // connectTreeSet target, and no SupportTip entry of their own.
            // Ordinary trees still require an exact contact reference.
            let reinforcement_targets = tree.extra.get("connectTreeSet").and_then(Value::as_array);
            let tipless_reinforcement = tree
                .extra
                .get("isReinForceSingleTree")
                .and_then(Value::as_bool)
                == Some(true)
                && reinforcement_targets.is_some_and(|targets| {
                    !targets.is_empty()
                        && targets
                            .iter()
                            .all(|target| target.as_i64().is_some_and(|id| trees.contains(&id)))
                });
            if !tips.contains(&tree.support_tip_id) && !tipless_reinforcement {
                return Err(invalid(format!("tree {id}: ID/contact reference mismatch")));
            }
            let nodes = ids(&tree.node_map, "node")?;
            for (id, node) in &tree.node_map {
                if *id != node.id || node.point.iter().any(|v| !v.is_finite()) {
                    return Err(invalid(format!("node {id}: invalid ID/coordinates")));
                }
            }
            for edge in &tree.connects {
                if edge.parent == edge.child
                    || !nodes.contains(&edge.parent)
                    || !nodes.contains(&edge.child)
                {
                    return Err(invalid(format!("tree {id}: invalid node connection")));
                }
            }
            if tree.is_merge_from && !trees.contains(&tree.merge_to_tree_id) {
                return Err(invalid(format!("tree {id}: missing merge target")));
            }
        }
        for (id, tip) in &self.support_tip_map {
            if *id != tip.tip_id || tip.point.iter().chain(&tip.normal).any(|v| !v.is_finite()) {
                return Err(invalid(format!("tip {id}: invalid ID/coordinates")));
            }
        }
        for (id, bar) in &self.cross_bar_map {
            if *id != bar.id
                || !trees.contains(&bar.start_tree_id)
                || !trees.contains(&bar.end_tree_id)
                || bar
                    .start_point
                    .iter()
                    .chain(&bar.end_point)
                    .any(|v| !v.is_finite())
            {
                return Err(invalid(format!(
                    "crossbar {id}: invalid tree reference/coordinates"
                )));
            }
        }
        if self.invert_matrix.iter().any(|v| !v.is_finite()) {
            return Err(invalid("invalid invert_matrix"));
        }
        Ok(())
    }

    pub fn summary(&self) -> Value {
        let mut attributes = BTreeMap::<i32, usize>::new();
        for (_, t) in &self.tree_map {
            for (_, n) in &t.node_map {
                *attributes.entry(n.attribute).or_default() += 1;
            }
        }
        serde_json::json!({
            "tree_records":self.tree_map.len(),"contacts":self.support_tip_map.len(),
            "crossbars":self.cross_bar_map.len(),"valid_tree_records":self.tree_map.iter().filter(|(_,t)|t.is_valid).count(),
            "merged_from_records":self.tree_map.iter().filter(|(_,t)|t.is_merge_from).count(),
            "merged_to_records":self.tree_map.iter().filter(|(_,t)|t.is_merge_to).count(),
            "ground_tree_records":self.tree_map.iter().filter(|(_,t)|t.is_ground_tree).count(),
            "node_attributes":attributes,"base_config":self.base_config,"model_config_id":self.model_config_id,
            "config":self.config,
            "note":"Counts describe serialized records, not independent printable roots; no topology or placement equivalence is claimed."
        })
    }
}

#[derive(Debug, Serialize)]
pub struct ReferenceNode {
    pub member: String,
    pub group: TreeGroup,
}

/// Enumerates only node members; never extracts ZIP paths to the filesystem.
pub fn read_reference(path: impl AsRef<Path>) -> Result<Vec<ReferenceNode>> {
    let mut zip = zip::ZipArchive::new(File::open(path)?)?;
    let header = read_member(&mut zip, "header", 4096)?;
    if !header.starts_with(b"ANYCUBIC-SCENE\0\0") {
        return Err(invalid("not an ANYCUBIC-SCENE archive"));
    }
    let names: Vec<_> = zip
        .file_names()
        .filter(|n| n.starts_with("mainnodes/node_") && n.ends_with(".nd"))
        .map(str::to_owned)
        .collect();
    if names.is_empty() || names.len() > 10000 {
        return Err(invalid("unsupported node count"));
    }
    let mut result = Vec::new();
    let mut total = 0;
    for name in names {
        let data = read_member(&mut zip, &name, MAX_NODE_BYTES)?;
        total += data.len() as u64;
        if total > MAX_TOTAL_BYTES {
            return Err(invalid("reference node data exceeds 1 GiB"));
        }
        result.push(ReferenceNode {
            member: name,
            group: tree_group_from_node(&data)?,
        });
    }
    Ok(result)
}

fn read_member(zip: &mut zip::ZipArchive<File>, name: &str, limit: u64) -> Result<Vec<u8>> {
    let file = zip.by_name(name)?;
    if file.size() > limit {
        return Err(invalid(format!("{name} exceeds size limit")));
    }
    let mut bytes = Vec::new();
    file.take(limit + 1).read_to_end(&mut bytes)?;
    if bytes.len() as u64 > limit {
        return Err(invalid(format!("{name} exceeds size limit")));
    }
    Ok(bytes)
}

#[derive(Debug, Serialize)]
pub struct SceneImport {
    #[serde(flatten)]
    pub project: SceneProject,
    pub names: Vec<String>,
    pub plate_id: Option<u32>,
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    pub geometry_partitions: BTreeMap<u32, [u32; 2]>,
}

#[derive(Debug, Serialize)]
pub struct ScenePlate {
    pub id: u32,
    pub name: String,
    pub saved_node_ids: BTreeSet<u32>,
}

fn read_scene_word(stream: &mut Cursor<&[u8]>) -> Result<u32> {
    let mut bytes = [0; 4];
    stream.read_exact(&mut bytes)?;
    Ok(u32::from_le_bytes(bytes))
}

fn read_scene_string(stream: &mut Cursor<&[u8]>) -> Result<String> {
    let size = read_scene_word(stream)? as usize;
    let end = stream.position() as usize + size;
    if end > stream.get_ref().len() || size > 1024 * 1024 {
        return Err(invalid("invalid scene string length"));
    }
    let text = String::from_utf8_lossy(&stream.get_ref()[stream.position() as usize..end]);
    let owned = text.into_owned();
    stream.set_position(end as u64);
    Ok(owned)
}

pub fn scene_plates(path: impl AsRef<Path>) -> Result<Vec<ScenePlate>> {
    read_plates(&mut open_scene(path.as_ref())?)
}

fn read_plates(zip: &mut zip::ZipArchive<File>) -> Result<Vec<ScenePlate>> {
    if zip.index_for_name("multi_plates.bin").is_none() {
        return Ok(Vec::new());
    }
    let data = read_member(zip, "multi_plates.bin", MAX_NODE_BYTES)?;
    let mut stream = Cursor::new(data.as_slice());
    let count = read_scene_word(&mut stream)?;
    if count > 10_000 {
        return Err(invalid("invalid build plate count"));
    }
    let mut plates = Vec::new();
    for _ in 0..count {
        let id = read_scene_word(&mut stream)?;
        let name = read_scene_string(&mut stream)?;
        // eigen_scene_file::read_multi_plates reads one flag and three floats
        // before the vector of saved mainnode IDs.
        let mut flags_and_position = [0; 13];
        stream.read_exact(&mut flags_and_position)?;
        let count = read_scene_word(&mut stream)?;
        if count > 10_000 {
            return Err(invalid("invalid build plate model count"));
        }
        let saved_node_ids = (0..count)
            .map(|_| read_scene_word(&mut stream))
            .collect::<Result<BTreeSet<_>>>()?;
        if !saved_node_ids.is_empty() {
            plates.push(ScenePlate {
                id,
                name,
                saved_node_ids,
            });
        }
    }
    if stream.position() != data.len() as u64 {
        return Err(invalid("unexpected trailing build plate data"));
    }
    Ok(plates)
}

struct MainNode {
    id: u32,
    saved_id: u32,
    mask: u32,
    name: String,
    mesh_ids: Vec<u32>,
    matrix: [f64; 16],
    rotation: [f32; 4],
}

impl MainNode {
    // eigen_scene_file::read_mainnode @ 0x1800050bf reads the homogeneous
    // model matrix after two counted strings and the mesh descriptor list.
    fn parse(id: u32, data: &[u8]) -> Result<Self> {
        use read_scene_string as string;
        use read_scene_word as word;
        let mut stream = Cursor::new(data);
        let saved_id = word(&mut stream)?;
        let mask = word(&mut stream)?;
        let kind = word(&mut stream)?;
        let _instance = word(&mut stream)?;
        if kind != 6 {
            return Err(invalid(format!("unsupported mainnode {id} of type {kind}")));
        }
        let _source = string(&mut stream)?;
        let name = string(&mut stream)?;
        let count = word(&mut stream)?;
        if count == 0 || count > 10_000 {
            return Err(invalid("invalid mainnode descriptor count"));
        }
        let mut mesh_ids = Vec::new();
        for _ in 0..count {
            let _descriptor_id = word(&mut stream)?;
            let _status = word(&mut stream)?;
            let descriptor_kind = word(&mut stream)?;
            let meshes = word(&mut stream)?;
            if descriptor_kind != 6 || meshes == 0 || meshes > 10_000 {
                return Err(invalid(format!("unsupported descriptor in mainnode {id}")));
            }
            for _ in 0..meshes {
                mesh_ids.push(word(&mut stream)?);
            }
            let scales = [word(&mut stream)?, word(&mut stream)?, word(&mut stream)?];
            if scales != [1.0f32.to_bits(); 3] {
                return Err(invalid(format!(
                    "unsupported mesh descriptor scale in mainnode {id}"
                )));
            }
        }
        let mut matrix = [0.0; 16];
        for entry in &mut matrix {
            *entry = f64::from(f32::from_bits(word(&mut stream)?));
        }
        if matrix.iter().any(|v| !v.is_finite())
            || [matrix[3], matrix[7], matrix[11], matrix[15]] != [0.0, 0.0, 0.0, 1.0]
        {
            return Err(invalid(format!("invalid mainnode {id} transform")));
        }
        // The original writes a secondary matrix before the XYZW quaternion.
        stream.set_position(stream.position() + 64);
        let mut rotation = [0.0; 4];
        for component in &mut rotation {
            *component = f32::from_bits(word(&mut stream)?);
        }
        if rotation.iter().any(|component| !component.is_finite()) {
            return Err(invalid(format!("invalid mainnode {id} rotation")));
        }
        Ok(Self {
            id,
            saved_id,
            mask,
            name,
            mesh_ids,
            matrix,
            rotation,
        })
    }

    fn transform(&self, point: [f64; 3]) -> [f64; 3] {
        affine_point(&self.matrix, point)
    }

    fn reversed(&self) -> bool {
        let m = self.matrix;
        m[0] * (m[5] * m[10] - m[9] * m[6]) - m[4] * (m[1] * m[10] - m[9] * m[2])
            + m[8] * (m[1] * m[6] - m[5] * m[2])
            < 0.0
    }

    fn append_mesh(&self, mesh: &ReferenceMesh, triangles: &mut Vec<Triangle>) {
        let points = mesh
            .vertices
            .iter()
            .map(|p| {
                let [x, y, z] = self.transform(p.map(f64::from));
                Vec3 { x, y, z }
            })
            .collect::<Vec<_>>();
        let reversed = self.reversed();
        triangles.extend(mesh.faces.iter().map(|face| {
            let mut points = face.map(|i| points[i as usize]);
            if reversed {
                points.swap(1, 2);
            }
            Triangle(points)
        }));
    }

    fn append_normal_fans(&self, source: &[[Vec3; 3]], normals: &mut Vec<[Vec3; 3]>) {
        let column = |i: usize| Vec3 {
            x: self.matrix[i],
            y: self.matrix[i + 1],
            z: self.matrix[i + 2],
        };
        let [a, b, c] = [column(0), column(4), column(8)];
        let [x, y, z] = [b.cross(c), c.cross(a), a.cross(b)];
        let reversal = self.reversed();
        let sign = if reversal { -1.0 } else { 1.0 };
        normals.extend(source.iter().map(|face| {
            let mut face = face.map(|n| Vec3 {
                x: sign * (x.x * n.x + y.x * n.y + z.x * n.z),
                y: sign * (x.y * n.x + y.y * n.y + z.y * n.z),
                z: sign * (x.z * n.x + y.z * n.y + z.z * n.z),
            });
            if reversal {
                face.swap(1, 2);
            }
            face
        }));
    }
}

fn affine_point(matrix: &[f64; 16], point: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| {
        matrix[i] * point[0] + matrix[i + 4] * point[1] + matrix[i + 8] * point[2] + matrix[i + 12]
    })
}

fn open_scene(path: &Path) -> Result<zip::ZipArchive<File>> {
    let mut zip = zip::ZipArchive::new(File::open(path)?)?;
    let header = read_member(&mut zip, "header", 4096)?;
    if !header.starts_with(b"ANYCUBIC-SCENE\0\0ANYCUBIC-PC4.1.") {
        return Err(invalid("supported editable scene format is ANYCUBIC-PC4.1"));
    }
    Ok(zip)
}

fn read_mainnode(zip: &mut zip::ZipArchive<File>, id: u32) -> Result<MainNode> {
    MainNode::parse(id, &mainnode_bytes(zip, id)?)
}

fn mainnode_bytes(zip: &mut zip::ZipArchive<File>, id: u32) -> Result<Vec<u8>> {
    read_member(zip, &format!("mainnodes/node_{id}.nd"), MAX_NODE_BYTES)
}

fn scene_mesh(zip: &mut zip::ZipArchive<File>, id: u32) -> Result<ReferenceMesh> {
    let mesh = ReferenceMesh::parse(&read_member(
        zip,
        &format!("meshes/mesh_{id}.vf"),
        MAX_MESH_BYTES,
    )?)?;
    if mesh.id != id || mesh.faces.is_empty() {
        return Err(invalid(format!("invalid embedded mesh {id}")));
    }
    Ok(mesh)
}

pub(super) fn load_scene_model(path: &Path, id: u32) -> Result<Mesh> {
    let mut zip = open_scene(path)?;
    let node = read_mainnode(&mut zip, id)?;
    let mut triangles = Vec::new();
    for &mesh_id in &node.mesh_ids {
        let mesh = scene_mesh(&mut zip, mesh_id)?;
        node.append_mesh(&mesh, &mut triangles);
    }
    Ok(Mesh { triangles })
}

fn invert_affine(matrix: &[f64; 16]) -> Result<[f64; 16]> {
    let [a, b, c, _, d, e, f, _, g, h, i, _, x, y, z, _] = *matrix;
    let cofactors = [
        e * i - f * h,
        c * h - b * i,
        b * f - c * e,
        g * f - d * i,
        a * i - g * c,
        d * c - a * f,
        d * h - g * e,
        g * b - a * h,
        a * e - b * d,
    ];
    let determinant = a * cofactors[0] + d * cofactors[1] + g * cofactors[2];
    if !determinant.is_finite() || determinant.abs() < 1.0e-12 {
        return Err(invalid("singular Workshop support transform"));
    }
    let [a, b, c, d, e, f, g, h, i] = cofactors.map(|value| value / determinant);
    Ok([
        a,
        b,
        c,
        0.0,
        d,
        e,
        f,
        0.0,
        g,
        h,
        i,
        0.0,
        -(a * x + d * y + g * z),
        -(b * x + e * y + h * z),
        -(c * x + f * y + i * z),
        1.0,
    ])
}

pub(super) fn original_scene_supports(
    instance: &SceneObjectConfig,
    config: &SlicerConfig,
    model: &Mesh,
) -> Result<Option<GeneratedSupports>> {
    use super::workshop_runner as engine;
    let (Some(mode), Some(installation), Some(workshop)) = (
        instance.workshop_supports,
        engine::installation(),
        config.supports.workshop.as_ref(),
    ) else {
        return Ok(None);
    };
    let supports = &config.supports;
    if !supports.enabled
        || !supports.auto_generate
        || !supports.manual_points.is_empty()
        || workshop.honeycomb_perforation
    {
        return Ok(None);
    }
    let generate = || -> Result<Option<GeneratedSupports>> {
        let (vertices, faces) = indexed_triangles(model);
        let graph = serde_json::to_vec(&engine_profile_document(workshop))?;
        let output = engine::calculate(installation, &vertices, &faces, &graph, 0, false)?;
        Ok(Some(GeneratedSupports {
            count: output.graph.support_tip_map.len(),
            mesh: output.mesh.clone(),
            base_triangle_count: output.base_triangle_count,
            raft_holes: Vec::new(),
            warnings: Vec::new(),
        }))
    };
    let Some(node_id) = instance.workshop_node else {
        return generate();
    };
    let mut zip = open_scene(&instance.input)?;
    let bytes = mainnode_bytes(&mut zip, node_id)?;
    let node = MainNode::parse(node_id, &bytes)?;
    let group = tree_group_from_node(&bytes)?;
    let archived_settings = group.support_settings()?;
    if group.support_tip_map.is_empty() || supports.workshop != archived_settings.workshop {
        return generate();
    }
    let index = group
        .config_record_index(group.model_config_id)
        .and_then(|index| u32::try_from(index).ok())
        .ok_or_else(|| invalid("missing original Workshop configuration index"))?;
    let graph = tree_group_payload(&bytes)?;
    let meshes = node
        .mesh_ids
        .iter()
        .map(|&id| scene_mesh(&mut zip, id))
        .collect::<Result<Vec<_>>>()?;
    let archived_minimum = meshes
        .iter()
        .flat_map(|mesh| &mesh.vertices)
        .map(|&point| node.transform(point.map(f64::from)))
        .fold([f64::INFINITY; 3], |a, b| {
            std::array::from_fn(|i| a[i].min(b[i]))
        });
    let minimum = model.bounds().0;
    let offset = [
        minimum.x - archived_minimum[0],
        minimum.y - archived_minimum[1],
        minimum.z - archived_minimum[2],
    ];
    let translation_only =
        config.transform.rotation_deg == [0.0; 3] && config.transform.scale == [1.0; 3];
    let restore =
        mode == WorkshopSupportSource::Saved && translation_only && offset[2].abs() < 1.0e-4;
    let (vertices, faces) = if translation_only {
        let generation_matrix = if restore {
            invert_affine(&group.invert_matrix)?
        } else {
            node.matrix
        };
        let mut vertices = Vec::new();
        let mut faces = Vec::new();
        for mesh in meshes {
            let start = vertices.len() as u32;
            vertices.extend(mesh.vertices.into_iter().map(|point| {
                let mut point = affine_point(&generation_matrix, point.map(f64::from));
                if !restore {
                    for i in 0..3 {
                        point[i] += offset[i];
                    }
                }
                point.map(|value| value as f32)
            }));
            faces.extend(mesh.faces.into_iter().map(|indices| {
                let mut face = indices.map(|index| start + index);
                if !restore && node.reversed() {
                    face.swap(1, 2);
                }
                face
            }));
        }
        (vertices, faces)
    } else {
        indexed_triangles(model)
    };
    let output = engine::calculate(installation, &vertices, &faces, graph, index, restore)?;
    let count = output.graph.support_tip_map.len();
    if restore && count != group.support_tip_map.len() {
        return Err(invalid(format!(
            "original Workshop restored {count} of {} contacts",
            group.support_tip_map.len()
        )));
    }
    let mut mesh = output.mesh.clone();
    if restore {
        for triangle in &mut mesh.triangles {
            triangle.0 = triangle.0.map(|point| {
                let [x, y, z] = node.transform(affine_point(
                    &group.invert_matrix,
                    [point.x, point.y, point.z],
                ));
                Vec3 {
                    x: x + offset[0],
                    y: y + offset[1],
                    z: z + offset[2],
                }
            });
        }
    }
    Ok(Some(GeneratedSupports {
        mesh,
        base_triangle_count: output.base_triangle_count,
        count,
        raft_holes: Vec::new(),
        warnings: Vec::new(),
    }))
}

/// TreeSupportLib's own graph parser fills the binary settings record. For a
/// new or edited job, provide the old and new profile groups it expects.
fn engine_profile_document(w: &WorkshopSupportConfig) -> Value {
    use super::WorkshopBasePlateType as Base;
    let base_type = match w.base_plate_type {
        Base::Rectangle => 0,
        Base::ConvexHull => 1,
        Base::MinimumArea => 2,
        Base::ProjectArea => 3,
    };
    let break_point = serde_json::json!({
        "enabled": false, "endHeight": 0.1, "height": 0.1, "startHeight": 0.1, "width": 0.28,
    });
    let old = serde_json::json!({
        "supportParaBar": {
            "criticalAngle": w.critical_angle_deg,
            "anchorDistance": w.anchor_distance_mm,
            "borderAnchorDistance": w.border_anchor_distance_mm,
            "borderOffset": w.border_offset_mm,
            "lowestAnchorDistance": w.lowest_anchor_distance_mm,
            "noSupportOffset": w.min_spacing_from_model_mm,
            "reinforceHeight": w.reinforce_radius_mm,
            "reinforceLowestPts": w.reinforce_lowest_points,
            "structure": {
                "bar": {
                    "polygonEdgeNumber": w.polygon_edge_number,
                    "brunch": {"maxBrunchNum": w.max_branch_number, "topWidth": w.branch_top_width_mm,
                        "botWidth": w.branch_bottom_width_mm},
                    "trunk": {"heightType": 0, "maxHeight": 5.0, "maxBranchAngle": w.branch_min_angle_deg,
                        "topWidth": w.trunk_top_width_mm, "botWidth": w.trunk_bottom_width_mm}
                },
                "connect": {
                    "top": {"topWidth": w.top_width_mm, "distanceInPart": w.top_distance_in_model_mm,
                        "ballContact": w.top_ball_contact, "ballDiameter": w.top_ball_diameter_mm,
                        "length": w.top_length_mm, "tipType": w.top_tip_type, "breakPoint": break_point},
                    "bottom": {"topWidth": w.bottom_top_width_mm, "distanceInPart": w.bottom_distance_in_model_mm,
                        "ballContact": w.bottom_ball_contact, "ballDiameter": w.bottom_ball_diameter_mm,
                        "length": w.bottom_length_mm, "breakPoint": break_point},
                    "platform": {"enabled": w.platform_connection_enabled, "height": w.platform_connection_height_mm,
                        "radius": w.platform_connection_radius_mm, "slotAngle": w.platform_connection_slope_deg}
                },
                "cross": {"enabled": w.cross_connection_enabled, "startHeight": w.cross_start_height_mm,
                    "width": w.cross_width_mm, "angle": w.cross_angle_deg, "interval": w.cross_interval_mm,
                    "connectType": 0, "crossType": 0},
                "filter": {"filterShort": w.remove_short_supports, "shortSupportLength": w.short_support_length_mm,
                    "scale": 0.3, "scaleSupportOnMesh": true, "scaleSupportOnMeshMaxLength": 3.0},
                "locateSurfaceType": 0
            }
        },
        "supportParaBase": {"enabled": w.base_plate_enabled, "offset": w.base_plate_offset_mm,
            "height": w.base_plate_height_mm, "slotAngle": w.base_plate_slope_deg, "type": base_type,
            "enableHoles": w.base_perforation_enabled, "holeRadius": w.base_hole_radius_mm,
            "holeInterval": w.base_hole_interval_mm, "holeEdgeNum": w.base_hole_edge_number, "projectHeight": 1.0}
    });
    let new = serde_json::json!({
        "supportUpLinkUpWidth": w.top_contact_width_mm,
        "supportDownLinkDownWidth": w.bottom_contact_width_mm,
        "downLinkToFaceMinAngle": w.bottom_min_angle_to_surface_deg,
        "_downLinkMaxDegrees": w.bottom_max_angle_to_vertical_deg,
        "_smallPillarHeight": w.max_small_pillar_height_mm,
        "_smallPillarWidth": w.small_pillar_width_mm,
        "mergePosDropDis": w.branch_max_start_height_mm,
        "_stickMaxHorizontalLength": w.max_offset_from_contact_mm,
        "_treeShrinkScale": w.auto_reduction_scale,
        "minSupportUpLinkUpWidth": w.min_contact_width_mm,
        "_upEmbDistanceScaleInDepth": w.thin_wall_distance_scale,
        "_minUpEmbDistanceInDepth": w.thin_wall_min_distance_mm,
        "supportFaceExpandOffset": w.self_support_offset_mm,
        "lowestFaceExpandOffset": w.lowest_surface_self_support_offset_mm,
        "_minLineLength": w.min_support_line_length_mm,
        "_supportFacesMinArea": w.min_overhang_area_mm2,
        "_supportLowestFacesMinArea": w.min_lowest_surface_mm2,
        "_isReinforceSingleTreeEnable": w.reinforce_single_support,
        "_reinforceSingleTreeHeight": w.reinforce_single_support_height_mm,
        "reinforceSingleTreeMaxHorizontalDis": w.reinforce_single_support_spacing_mm,
        "lowestBorderReiforceDis": w.lowest_anchor_distance_mm,
        "lowestFaceAnchorDistance": w.horizontal_surface_anchor_distance_mm,
        "lowestFaceBorderOffset": w.border_offset_mm,
        "reinforceLowestLine": w.reinforce_lowest_points,
        "isCanTreeAdpative": true,
        "_isOnlyNeedGroundTree": false,
        "_maxBranchNum": 20
    });
    serde_json::json!({"TreeGroup": {
        "config": {
            "configsContainer": {"configVec": [{"configOld": old, "configNew": new}]},
            "idToConfigMap": [[0, 0]]
        },
        "baseConfig": 0, "modelConfigfId": 0,
        "treeMap": [], "supportTipMap": [], "crossBarMap": [], "projectPoints": [],
        "invert_matrix": [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]
    }})
}

fn indexed_triangles(model: &Mesh) -> (Vec<[f32; 3]>, Vec<[u32; 3]>) {
    let mut indices = std::collections::HashMap::new();
    let mut vertices = Vec::new();
    let faces = model
        .triangles
        .iter()
        .map(|triangle| {
            triangle.0.map(|point| {
                let point = [point.x as f32, point.y as f32, point.z as f32];
                *indices.entry(point.map(f32::to_bits)).or_insert_with(|| {
                    let index = vertices.len() as u32;
                    vertices.push(point);
                    index
                })
            })
        })
        .collect();
    (vertices, faces)
}

/// Archived contacts and structural edges in current build-plate coordinates.
/// Merged records retain their original flags for comparing routing decisions.
pub fn scene_graph(path: impl AsRef<Path>, node_index: u32) -> Result<Value> {
    let mut zip = open_scene(path.as_ref())?;
    let data = mainnode_bytes(&mut zip, node_index)?;
    let node = MainNode::parse(node_index, &data)?;
    let group = tree_group_from_node(&data)?;
    let in_world = |point| node.transform(affine_point(&group.invert_matrix, point));
    let contacts = group.support_tip_map.iter().map(|(_, tip)| {
        serde_json::json!({"id": tip.tip_id, "face_index": tip.face_index, "point_mm": in_world(tip.point)})
    }).collect::<Vec<_>>();
    let trees = group
        .tree_map
        .iter()
        .map(|(_, tree)| {
            let points = tree.node_map.iter().map(|(_, n)| {
            serde_json::json!({"id": n.id, "type": n.attribute, "point_mm": in_world(n.point)})
        }).collect::<Vec<_>>();
            serde_json::json!({"id": tree.id, "tip_id": tree.support_tip_id, "valid": tree.is_valid,
            "ground_tree": tree.is_ground_tree, "merge_from": tree.is_merge_from,
            "merge_target": tree.merge_to_tree_id,"nodes": points, "connects": tree.connects})
        })
        .collect::<Vec<_>>();
    let braces = group.cross_bar_map.iter().map(|(_, bar)| {
        serde_json::json!({"id": bar.id, "start_mm": in_world(bar.start_point), "end_mm": in_world(bar.end_point),
            "start_tree_id": bar.start_tree_id, "end_tree_id": bar.end_tree_id})
    }).collect::<Vec<_>>();
    Ok(
        serde_json::json!({"name": node.name, "node_index": node.id, "saved_id": node.saved_id,
        "summary": group.summary(), "contacts": contacts, "trees": trees, "braces": braces}),
    )
}

/// Imports independently editable instances with the embedded geometry and
/// saved pose. All paths continue to reference the original archive.
pub fn import_scene(path: impl AsRef<Path>) -> Result<SceneImport> {
    import_scene_plate(path.as_ref(), None, None)
}

pub fn import_scene_plate(
    path: &Path,
    previews: Option<&Path>,
    plate_id: Option<u32>,
) -> Result<SceneImport> {
    let path = path.canonicalize()?;
    let mut zip = open_scene(&path)?;
    let plates = read_plates(&mut zip)?;
    let selected = if let Some(id) = plate_id {
        Some(
            plates
                .iter()
                .find(|plate| plate.id == id)
                .ok_or_else(|| invalid(format!("empty or missing build plate {id}")))?,
        )
    } else if plates.len() > 1 {
        return Err(invalid(
            "multiple populated build plates; select one with --plate ID",
        ));
    } else {
        plates.first()
    };
    let mut remaining = selected.map(|plate| plate.saved_node_ids.clone());
    let ids = zip
        .file_names()
        .filter_map(|n| {
            n.strip_prefix("mainnodes/node_")?
                .strip_suffix(".nd")?
                .parse()
                .ok()
        })
        .collect::<BTreeSet<u32>>();
    if ids.is_empty() || ids.len() > 10_000 {
        return Err(invalid("unsupported node count"));
    }
    let mut project = SceneProject {
        config: SlicerConfig::default(),
        objects: Vec::new(),
    };
    let editor = scene_writer::read_editor_state(&mut zip)?;
    if let Some(editor) = &editor {
        project.config.machine = editor.machine.clone();
    }
    const PROFILE: &str = "config/anycubic_photon_resins.pwsp";
    if zip.index_for_name(PROFILE).is_some() {
        let profile = read_member(&mut zip, PROFILE, 16 * 1024 * 1024)?;
        project.config.print = crate::pwsz::workshop_print_config(&profile)?;
    }
    let mut names = Vec::new();
    let mut geometry_partitions = BTreeMap::new();
    let mut meshes = BTreeMap::new();
    let mut viewport_meshes = BTreeMap::new();
    let mut mesh_budget = MAX_TOTAL_BYTES / 12;
    let mut preview_budget = 20_000_000_usize;
    for id in ids {
        let data = mainnode_bytes(&mut zip, id)?;
        let node = MainNode::parse(id, &data)?;
        if remaining
            .as_mut()
            .is_some_and(|nodes| !nodes.remove(&node.saved_id))
        {
            continue;
        }
        let mut min = [f64::INFINITY; 3];
        let mut max = [f64::NEG_INFINITY; 3];
        for mesh in &node.mesh_ids {
            if let std::collections::btree_map::Entry::Vacant(entry) = meshes.entry(*mesh) {
                let data = scene_mesh(&mut zip, *mesh)?;
                mesh_budget = mesh_budget
                    .checked_sub((data.vertices.len() + data.faces.len()) as u64)
                    .ok_or_else(|| invalid("embedded meshes exceed 1 GiB"))?;
                entry.insert(data);
            }
            for p in &meshes[mesh].vertices {
                let p = node.transform(p.map(f64::from));
                for i in 0..3 {
                    min[i] = min[i].min(p[i]);
                    max[i] = max[i].max(p[i]);
                }
            }
        }
        if let Some(directory) = previews {
            for id in &node.mesh_ids {
                preview_budget = preview_budget
                    .checked_sub(meshes[id].faces.len())
                    .ok_or_else(|| invalid("scene exceeds 20 million preview triangles"))?;
                // The archive stores one mesh for many copies. Simplify the
                // local geometry once, then apply each copy's exact matrix.
                viewport_meshes.entry(*id).or_insert_with(|| {
                    let mesh = &meshes[id];
                    // Keep the intermediate surface accurate enough for close
                    // views while the original is still streaming to the GPU.
                    let normals = corner_normals(mesh);
                    let lods = [DisplayDetail::DISTANT, DisplayDetail::NEAR]
                        .map(|detail| simplify(mesh, &normals, detail));
                    (normals, lods)
                });
            }
            for (level, suffix) in [".motion", ".preview", ""].into_iter().enumerate() {
                if level < 2
                    && !node
                        .mesh_ids
                        .iter()
                        .any(|id| viewport_meshes[id].1[level].is_some())
                {
                    continue;
                }
                let mut lod = Mesh {
                    triangles: Vec::new(),
                };
                let mut normals = Vec::new();
                for mesh_id in &node.mesh_ids {
                    let (original_normals, levels) = &viewport_meshes[mesh_id];
                    let (mesh, source_normals) = levels
                        .get(level)
                        .and_then(Option::as_ref)
                        .map(|(mesh, normals)| (mesh, normals))
                        .unwrap_or((&meshes[mesh_id], original_normals));
                    node.append_mesh(mesh, &mut lod.triangles);
                    node.append_normal_fans(source_normals, &mut normals);
                }
                write_viewer_model_with_normals(
                    &directory.join(format!("{id}{suffix}.acv")),
                    &project.config,
                    &lod,
                    &normals,
                )?;
            }
        }
        let group = tree_group_from_node(&data)?;
        let state = editor.as_ref().and_then(|state| state.parts.get(&id));
        if let Some(ranges @ [cavity, lattice]) = state.and_then(|part| part.geometry_partitions) {
            let faces = node
                .mesh_ids
                .iter()
                .map(|mesh| meshes[mesh].faces.len())
                .sum::<usize>();
            if cavity == 0 || cavity > lattice || lattice as usize > faces {
                return Err(invalid(format!("invalid hollow mesh ranges for mainnode {id}")));
            }
            geometry_partitions.insert(id, ranges);
        }
        let supports = match state {
            Some(state) => state.supports.clone(),
            None => group.support_settings()?,
        };
        project.objects.push(SceneObjectConfig {
            input: path.clone(),
            workshop_node: Some(node.id),
            workshop_supports: Some(if !group.support_tip_map.is_empty() {
                WorkshopSupportSource::Saved
            } else {
                WorkshopSupportSource::Regenerate
            }),
            support_rotation_z_deg: None,
            support_source_xy_mm: None,
            source_type: SceneObjectType::Model,
            visible: state.map_or(node.mask != 0, |part| part.visible),
            transform: Transform {
                translation_mm: [
                    (min[0] + max[0]) * 0.5,
                    (min[1] + max[1]) * 0.5,
                    min[2].max(0.0),
                ],
                ..Transform::default()
            },
            supports,
            pcb: Default::default(),
        });
        names.push(node.name);
    }
    if remaining.is_some_and(|nodes| !nodes.is_empty()) || names.is_empty() {
        return Err(invalid("build plate references a missing mainnode"));
    }
    Ok(SceneImport {
        project,
        names,
        plate_id: selected.map(|plate| plate.id),
        geometry_partitions,
    })
}

impl TreeGroup {
    fn config_record_index(&self, id: i64) -> Option<u64> {
        self.config["idToConfigMap"]
            .as_array()?
            .iter()
            .find(|entry| entry[0].as_i64() == Some(id))?[1]
            .as_u64()
    }

    fn support_settings(&self) -> Result<SupportConfig> {
        if self.tree_map.is_empty() {
            return Ok(SupportConfig::default());
        }
        let mut config = SupportConfig::medium();
        let mut fields = serde_json::to_value(WorkshopSupportConfig::medium())?;
        let entries = self.config["idToConfigMap"]
            .as_array()
            .ok_or_else(|| invalid("missing TreeGroup config ID map"))?;
        let record = |id: i64| {
            let index = entries.iter().find(|entry| entry[0].as_i64() == Some(id))?[1].as_u64()?;
            self.config
                .pointer(&format!("/configsContainer/configVec/{index}"))
        };
        let model =
            record(self.model_config_id).ok_or_else(|| invalid("missing model support config"))?;
        let old = &model["configOld"]["supportParaBar"];
        let base = record(self.base_config)
            .unwrap_or(model)
            .pointer("/configOld/supportParaBase");
        let new = &model["configNew"];
        for (source, prefix, mappings) in [
            (
                old,
                "",
                &[
                    ("criticalAngle", "criticalAngle"),
                    ("anchorDistance", "anchorDistance"),
                    ("borderAnchorDistance", "borderAnchorDistance"),
                    ("borderOffset", "borderOffset"),
                    ("lowestAnchorDistance", "lowestAnchorDistance"),
                    ("noSupportOffset", "noSupportOffset"),
                    ("reinforceHeight", "reinforceHeight"),
                    ("reinforceLowestPts", "reinforceLowestPts"),
                ][..],
            ),
            (
                old,
                "/structure/bar",
                &[("polygonEdgeNumber", "shpPolygonEdgeNumber")],
            ),
            (
                old,
                "/structure/bar/brunch",
                &[
                    ("maxBrunchNum", "shpBrunchMaxNum"),
                    ("topWidth", "shpBrunchTopWidth"),
                    ("botWidth", "shpBrunchBottomWidth"),
                ],
            ),
            (
                old,
                "/structure/bar/trunk",
                &[
                    ("topWidth", "shpTrunkTopWidth"),
                    ("botWidth", "shpTrunkBottWidth"),
                    ("maxBranchAngle", "shpTrunkMaxBranchAngle"),
                ],
            ),
            (
                old,
                "/structure/connect/top",
                &[
                    ("topWidth", "topTopWidth"),
                    ("distanceInPart", "topDistanceInPart"),
                    ("ballContact", "topBallContact"),
                    ("ballDiameter", "topBallDiameter"),
                    ("length", "topLength"),
                    ("tipType", "topConnectTipType"),
                ],
            ),
            (
                old,
                "/structure/connect/bottom",
                &[
                    ("topWidth", "btmTopWidth"),
                    ("distanceInPart", "btmDistanceInPart"),
                    ("ballContact", "btmBallContact"),
                    ("ballDiameter", "btmBallDiameter"),
                    ("length", "btmLength"),
                ],
            ),
            (
                old,
                "/structure/connect/platform",
                &[
                    ("enabled", "pltEnabled"),
                    ("height", "pltHeight"),
                    ("radius", "pltRadius"),
                    ("slotAngle", "pltSlotAngle"),
                ],
            ),
            (
                old,
                "/structure/cross",
                &[
                    ("enabled", "crsEnabled"),
                    ("startHeight", "crsStartHeight"),
                    ("width", "crsWidth"),
                    ("angle", "crsAngle"),
                    ("interval", "crsInterval"),
                ],
            ),
            (
                old,
                "/structure/filter",
                &[
                    ("filterShort", "barFilterShort"),
                    ("shortSupportLength", "barFilterShortSupportLength"),
                ],
            ),
            (
                new,
                "",
                &[
                    ("supportUpLinkUpWidth", "supportUpLinkUpWidth"),
                    ("supportDownLinkDownWidth", "supportDownLinkDownWidth"),
                    ("downLinkToFaceMinAngle", "downLinkToFaceMinAngle"),
                    ("_downLinkMaxDegrees", "downLinkMaxDegrees"),
                    ("_smallPillarHeight", "smallPillarHeight"),
                    ("_smallPillarWidth", "smallPillarWidth"),
                    ("mergePosDropDis", "mergePosDropDis"),
                    ("_stickMaxHorizontalLength", "stickMaxHorizontalLength"),
                    ("_treeShrinkScale", "treeShrinkScale"),
                    ("minSupportUpLinkUpWidth", "minSupportUpLinkUpWidth"),
                    ("_upEmbDistanceScaleInDepth", "upEmbDistanceScaleInDepth"),
                    ("_minUpEmbDistanceInDepth", "minUpEmbDistanceInDepth"),
                    ("supportFaceExpandOffset", "supportFaceExpandOffset"),
                    ("lowestFaceExpandOffset", "lowestFaceExpandOffset"),
                    ("_minLineLength", "minLineLength"),
                    ("_supportFacesMinArea", "supportFacesMinArea"),
                    ("_supportLowestFacesMinArea", "supportLowestFacesMinArea"),
                    (
                        "_isReinforceSingleTreeEnable",
                        "isReinforceSingleTreeEnable",
                    ),
                    ("_reinforceSingleTreeHeight", "reinforceSingleTreeHeight"),
                    (
                        "reinforceSingleTreeMaxHorizontalDis",
                        "reinforceSingleTreeMaxHorizontalDis",
                    ),
                ],
            ),
        ] {
            if let Some(object) = source.pointer(prefix) {
                for &(key, target) in mappings {
                    if let Some(value) = object.get(key) {
                        fields[target] = value.clone();
                    }
                }
            }
        }
        if let Some(base) = base {
            for (key, target) in [
                ("enabled", "baseEnabled"),
                ("offset", "baseOffset"),
                ("height", "baseHeight"),
                ("slotAngle", "baseSlotAngle"),
                ("enableHoles", "baseEnableHoles"),
                ("holeRadius", "baseHoleRadius"),
                ("holeInterval", "baseHoleInterval"),
                ("holeEdgeNum", "baseHoleEdgeNum"),
            ] {
                if let Some(value) = base.get(key) {
                    fields[target] = value.clone();
                }
            }
            if let Some(value) = base.get("type").filter(|value| value.is_u64()) {
                fields["basePlateType"] = base_plate_type(value)?;
            }
        }
        config.workshop = Some(serde_json::from_value(fields)?);
        config.enabled = true;
        if let Some(workshop) = &config.workshop {
            workshop.validate()?;
        }
        Ok(config)
    }
}

/// Indexed mesh from eigen_scene_file::read_mesh @ 0x180025540. Original local
/// coordinates only: mainnode and TreeGroup transforms are NOT applied here.
#[derive(Debug, Clone)]
pub struct ReferenceMesh {
    pub id: u32,
    pub vertices: Vec<[f32; 3]>,
    pub faces: Vec<[u32; 3]>,
}

impl ReferenceMesh {
    pub fn read(path: impl AsRef<Path>, id: u32) -> Result<Self> {
        let mut zip = zip::ZipArchive::new(File::open(path)?)?;
        let mesh = Self::parse(&read_member(
            &mut zip,
            &format!("meshes/mesh_{id}.vf"),
            MAX_MESH_BYTES,
        )?)?;
        if mesh.id != id {
            return Err(invalid(".vf ID does not match ZIP member name"));
        }
        Ok(mesh)
    }
    pub fn parse(bytes: &[u8]) -> Result<Self> {
        let word = |p: usize| -> Result<u32> {
            p.checked_add(4)
                .and_then(|end| bytes.get(p..end))
                .map(|b| u32::from_le_bytes(b.try_into().unwrap()))
                .ok_or_else(|| invalid("truncated .vf mesh"))
        };
        let id = word(0)?;
        if word(4)? != 3 || word(8)? != 1 {
            return Err(invalid("unsupported .vf layout (expected 3,1)"));
        }
        let count = word(12)? as usize;
        let faces_offset = 16usize
            .checked_add(
                count
                    .checked_mul(4)
                    .ok_or_else(|| invalid(".vf size overflow"))?,
            )
            .ok_or_else(|| invalid(".vf size overflow"))?;
        let index_count = word(faces_offset)? as usize;
        if count % 3 != 0
            || index_count % 3 != 0
            || index_count
                .checked_mul(4)
                .and_then(|n| n.checked_add(4))
                .and_then(|n| faces_offset.checked_add(n))
                != Some(bytes.len())
        {
            return Err(invalid(".vf vector lengths do not match payload"));
        }
        let mut vertices = Vec::with_capacity(count / 3);
        for b in bytes[16..faces_offset].chunks_exact(12) {
            let p = std::array::from_fn(|i| {
                f32::from_le_bytes(b[i * 4..i * 4 + 4].try_into().unwrap())
            });
            if p.iter().any(|v| !v.is_finite()) {
                return Err(invalid("non-finite .vf vertex"));
            }
            vertices.push(p);
        }
        let mut faces = Vec::with_capacity(index_count / 3);
        for b in bytes[faces_offset + 4..].chunks_exact(12) {
            let face = std::array::from_fn(|i| {
                u32::from_le_bytes(b[i * 4..i * 4 + 4].try_into().unwrap())
            });
            if face.iter().any(|&i| i as usize >= vertices.len()) {
                return Err(invalid(".vf face index out of bounds"));
            }
            faces.push(face);
        }
        Ok(Self {
            id,
            vertices,
            faces,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn recovered_merge_search_and_angle_are_not_old_root_routing() {
        let mut rules = MergeRules {
            anchor_distance_mm: 3.0,
            minimum_branch_angle_deg: 45.0,
            maximum_branches: 8,
            merge_position_drop_mm: 10.0,
        };
        assert_eq!(rules.search_radii_mm(), [12.0, 6.0, 3.0]);
        let joint = rules.attachment([0., 0., 10.], 0.8, [3., 4., 12.]).unwrap();
        assert_eq!(&joint[..2], &[0.0, 0.0]);
        // Workshop's truncated PI introduces a sub-micron difference here;
        // do not accidentally "fix" the recovered constant to std::PI.
        assert!((joint[2] - 7.0).abs() < 1e-6);
        assert_eq!(
            rules.attachment([0., 0., 6.], 0.8, [3., 4., 12.]),
            Some([0., 0., 6.])
        );
        assert_eq!(rules.attachment([0., 0., 10.], 8.0, [3., 4., 12.]), None);
        rules.minimum_branch_angle_deg = 60.;
        assert!(rules.attachment([0., 0., 10.], 0.8, [3., 4., 12.]).unwrap()[2] < 7.0);
        rules.minimum_branch_angle_deg = 90.;
        assert_eq!(rules.attachment([0., 0., 10.], 0.8, [3., 4., 12.]), None);
        assert_eq!(
            rules.attachment([0., 0., 10.], 0.8, [0., 0., 12.]),
            Some([0., 0., 10.])
        );
        assert_eq!(
            merge_pivot(&[[0., 0., 10.], [5., 0., 10.], [6., 0., 10.]]),
            Some(1)
        );
        assert_eq!(merge_pivot(&[]), None);
    }
    #[test]
    fn factory_order_and_unknown_fields_are_preserved() {
        let data=br#"{"config_support":{"version":"3.5","active_support":"Medium"},"factory_support":[[{"property":{"support_name":"Heavy"}},{"new_group":{"unknown":42}}],[{"property":{"support_name":"Light"}}],[{"property":{"support_name":"Medium"}}]]}"#;
        let parsed = FactoryLibrary::parse(data).unwrap();
        assert_eq!(
            parsed
                .presets
                .iter()
                .map(|p| p.name.as_str())
                .collect::<Vec<_>>(),
            ["Light", "Medium", "Heavy"]
        );
        assert_eq!(parsed.presets[2].groups["new_group"]["unknown"], 42);
        assert_eq!(
            parsed,
            serde_json::from_slice::<FactoryLibrary>(&serde_json::to_vec(&parsed).unwrap())
                .unwrap()
        );
    }

    #[test]
    fn pwss_current_profile_overrides_its_matching_default() {
        let presets = parse_support_script(
            br#"{
            "version":"3.5",
            "default_param":[
                [{"property":{"support_name":"Heavy"}},
                 {"top_connection":{"topContactWidth":0.62}},
                 {"base":{"basePlateType":2}}],
                [{"property":{"support_name":"Medium"}},
                 {"base":{"basePlateType":1}}]
            ],
            "current_param":[
                [{"property":{"support_name":"Heavy"}},
                 {"bar_shape_connection":{"shpTrunkBottWidth":2.45}},
                 {"anchors":{"lowestPointSearchHorizontalError":0.17}}]
            ]
        }"#,
        )
        .unwrap();
        assert_eq!(presets[0].name, "Heavy");
        let heavy = presets[0].settings.workshop.as_ref().unwrap();
        assert_eq!(heavy.top_contact_width_mm, 0.62);
        assert_eq!(heavy.trunk_bottom_width_mm, 2.45);
        assert_eq!(heavy.lowest_point_search_horizontal_error_mm, 0.17);
        assert_eq!(
            heavy.base_plate_type,
            super::super::WorkshopBasePlateType::MinimumArea
        );
        assert_eq!(
            presets[1].settings.workshop.as_ref().unwrap(),
            &WorkshopSupportConfig::medium()
        );
        assert!(parse_support_script(br#"{"default_param":[[{"property":{"support_name":"Heavy"}},{"base":{"basePlateType":8}}]]}"#).is_err());
    }

    #[test]
    #[ignore = "requires the user's original PWSS export and PWSCENE"]
    fn supplied_pwss_matches_working_presets_and_archived_heavy() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR"));
        let export = std::fs::read(root.join("docs/support_script.pwss")).unwrap();
        let presets = parse_support_script(&export).unwrap();
        assert_eq!(
            presets
                .iter()
                .map(|preset| preset.name.as_str())
                .collect::<Vec<_>>(),
            ["Heavy", "Light", "Medium"]
        );
        let heavy = presets[0].settings.workshop.as_ref().unwrap();
        let check = |expected: &WorkshopSupportConfig, actual: &WorkshopSupportConfig| {
            let expected = serde_json::to_value(expected).unwrap();
            let actual = serde_json::to_value(actual).unwrap();
            for (key, value) in expected.as_object().unwrap() {
                if let (Some(a), Some(b)) = (actual[key].as_f64(), value.as_f64()) {
                    assert!((a - b).abs() < 1.0e-6, "{key}: {a} vs {b}");
                } else {
                    assert_eq!(&actual[key], value, "{key}");
                }
            }
        };
        check(&WorkshopSupportConfig::heavy(), heavy);
        check(
            &WorkshopSupportConfig::medium(),
            presets[2].settings.workshop.as_ref().unwrap(),
        );
        let scene = import_scene(root.join("test/16.11.pwscene")).unwrap();
        assert_eq!(scene.project.objects.len(), 61);
        for object in scene.project.objects {
            check(heavy, &object.supports.workshop.unwrap());
        }
    }

    #[test]
    #[ignore = "requires Photon Workshop 4.1.8, Wine and test/16.11.pwscene"]
    fn original_engine_restores_all_contacts_on_november_plate() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("test/16.11.pwscene");
        let project = import_scene(&path).unwrap().project;
        assert_eq!(project.objects.len(), 61);
        let mut archive = open_scene(&path).unwrap();
        let mut contacts = 0;
        for object in &project.objects {
            let node = object.workshop_node.unwrap();
            let saved = tree_group_from_node(&mainnode_bytes(&mut archive, node).unwrap()).unwrap();
            let model = load_scene_model(&path, node).unwrap();
            let config = super::super::instance_config(&project.config, object).unwrap();
            let rendered = original_scene_supports(object, &config, &model)
                .unwrap()
                .expect("original Workshop engine unavailable");
            assert_eq!(rendered.count, saved.support_tip_map.len(), "node {node}");
            assert!(!rendered.mesh.triangles.is_empty(), "node {node}");
            contacts += rendered.count;
        }
        assert_eq!(contacts, 1567);
    }

    fn empty_node() -> Vec<u8> {
        let data=serde_json::to_vec(&serde_json::json!({"TreeGroup":{
            "baseConfig":-1,"modelConfigfId":-1,"config":{},"invert_matrix":[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1],
            "treeMap":[],"supportTipMap":[],"crossBarMap":[],"projectPoints":[],"future":true
        }})).unwrap();
        let mut b = b"variable length binary header".to_vec();
        b.extend((data.len() as u32).to_le_bytes());
        b.extend(data);
        b
    }
    #[test]
    fn node_reader_bounds_and_lossless_unknowns() {
        let b = empty_node();
        let parsed = tree_group_from_node(&b).unwrap();
        assert_eq!(parsed.extra["future"], true);
        for n in 0..b.len() {
            assert!(tree_group_from_node(&b[..n]).is_err());
        }
        let mut duplicated = b.clone();
        duplicated.extend(b);
        assert!(tree_group_from_node(&duplicated).is_err());
    }

    #[test]
    fn tipless_single_tree_reinforcement_is_a_valid_workshop_record() {
        let ordinary = SupportTree {
            id: 10,
            config_id: 1,
            support_tip_id: 20,
            is_valid: true,
            is_ground_tree: true,
            is_merge_from: false,
            is_merge_to: false,
            merge_to_tree_id: -1,
            node_map: Vec::new(),
            connects: Vec::new(),
            extra: BTreeMap::new(),
        };
        let mut reinforcement_extra = BTreeMap::new();
        reinforcement_extra.insert("isReinForceSingleTree".into(), Value::Bool(true));
        reinforcement_extra.insert("connectTreeSet".into(), serde_json::json!([10]));
        let reinforcement = SupportTree {
            id: 30,
            config_id: 1,
            // Synthetic reinforcement IDs in 9.11.pwscene point beyond the
            // tip map; they are not model-contact records.
            support_tip_id: 31,
            extra: reinforcement_extra,
            ..ordinary.clone()
        };
        let group = TreeGroup {
            base_config: 1,
            model_config_id: 1,
            config: Value::Null,
            invert_matrix: [
                1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1.,
            ],
            tree_map: vec![(10, ordinary), (30, reinforcement)],
            support_tip_map: vec![(
                20,
                SupportTip {
                    tip_id: 20,
                    face_index: 0,
                    point: [0., 0., 1.],
                    normal: [0., 0., -1.],
                    attr: 0,
                    attr_child: 0,
                    extra: BTreeMap::new(),
                },
            )],
            cross_bar_map: Vec::new(),
            project_points: Value::Null,
            extra: BTreeMap::new(),
        };
        group.validate().unwrap();

        let mut invalid = group.clone();
        invalid.tree_map[1]
            .1
            .extra
            .insert("isReinForceSingleTree".into(), Value::Bool(false));
        assert!(invalid.validate().is_err());
    }
    #[test]
    fn vf_reader_rejects_bad_indices_and_truncation() {
        let mut b = Vec::new();
        for v in [0u32, 3, 1, 9] {
            b.extend(v.to_le_bytes());
        }
        for v in [0f32, 0., 0., 1., 0., 0., 0., 1., 0.] {
            b.extend(v.to_le_bytes());
        }
        for v in [3u32, 0, 1, 2] {
            b.extend(v.to_le_bytes());
        }
        let mesh = ReferenceMesh::parse(&b).unwrap();
        assert_eq!(mesh.vertices.len(), 3);
        assert_eq!(mesh.faces, [[0, 1, 2]]);
        for n in 0..b.len() {
            assert!(ReferenceMesh::parse(&b[..n]).is_err());
        }
        let n = b.len();
        b[n - 4..].copy_from_slice(&99u32.to_le_bytes());
        assert!(ReferenceMesh::parse(&b).is_err());
    }
    #[test]
    #[ignore = "requires the user's original Workshop test/test1.pwscene"]
    fn supplied_scene_has_verified_reference_topology() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("test/test1.pwscene");
        let nodes = read_reference(&path).unwrap();
        assert_eq!(nodes.len(), 2);
        let group = &nodes
            .iter()
            .find(|n| n.member == "mainnodes/node_0.nd")
            .unwrap()
            .group;
        assert_eq!(group.tree_map.len(), 1519);
        assert_eq!(group.support_tip_map.len(), 1519);
        assert_eq!(group.cross_bar_map.len(), 586);
        let roundtrip: TreeGroup =
            serde_json::from_value(serde_json::to_value(group).unwrap()).unwrap();
        roundtrip.validate().unwrap();
        let mut zip = zip::ZipArchive::new(File::open(&path).unwrap()).unwrap();
        let node = read_member(&mut zip, "mainnodes/node_0.nd", MAX_NODE_BYTES).unwrap();
        let offset = node
            .windows(12)
            .position(|w| w == b"{\"TreeGroup\"")
            .unwrap();
        let length = u32::from_le_bytes(node[offset - 4..offset].try_into().unwrap()) as usize;
        let original: Value = serde_json::from_slice(&node[offset..offset + length]).unwrap();
        assert_eq!(serde_json::to_value(group).unwrap(), original["TreeGroup"]);
        let m = ReferenceMesh::read(&path, 0).unwrap();
        assert_eq!(m.vertices.len(), 503990);
        assert_eq!(m.faces.len(), 1008196);
        let m = ReferenceMesh::read(&path, 1).unwrap();
        assert_eq!(m.vertices.len(), 4344);
        assert_eq!(m.faces.len(), 8716);
        let imported = import_scene(&path).unwrap();
        assert_eq!(imported.plate_id, Some(1));
        assert_eq!(imported.project.objects.len(), 2);
        let supported = &imported.project.objects[0];
        assert_eq!(supported.workshop_node, Some(0));
        assert!((supported.transform.translation_mm[2] - 4.0).abs() < 0.001);
        assert!(
            (supported
                .supports
                .workshop
                .as_ref()
                .unwrap()
                .trunk_bottom_width_mm
                - 2.2)
                .abs()
                < 0.001
        );
        let first = scene_graph(&path, 0).unwrap()["contacts"][0].clone();
        let mesh = load_scene_model(&path, 0).unwrap();
        let contact = first["point_mm"].as_array().unwrap();
        let face = &mesh.triangles[first["face_index"].as_u64().unwrap() as usize];
        assert!(face.0.iter().any(|point| {
            [point.x, point.y, point.z]
                .iter()
                .zip(contact)
                .all(|(x, y)| (x - y.as_f64().unwrap()).abs() < 0.001)
        }));
    }
}
