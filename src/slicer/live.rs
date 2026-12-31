//! Persistent, cancellable geometry preparation for interactive editors.
//!
//! Cache production geometry per model for interactive previews and PWSZ export.
//! Final layer assembly and validation always use the requested plate.

use super::{
    PreparedModel, SceneObjectConfig, SceneObjectType, SceneProject, SlicerConfig,
    lifted_support_config,
    mesh::{Mesh, Triangle},
    prepare_model_geometry, restore_unsupported_model,
    support::{GeneratedSupports, SupportCache, generate_supports_cached},
};
use crate::{Error, Result};
use serde::Deserialize;
use serde_json::{Value, json};
use std::{
    cell::RefCell,
    collections::{HashMap, HashSet},
    path::PathBuf,
    sync::{
        Arc, Mutex,
        atomic::{AtomicU64, Ordering},
    },
    time::Instant,
};

thread_local! {
    static CANCELLATION: RefCell<Option<(Arc<AtomicU64>, u64)>> = const { RefCell::new(None) };
}
pub(super) fn is_cancelled() -> bool {
    CANCELLATION.with(|slot| {
        slot.borrow()
            .as_ref()
            .is_some_and(|(current, expected)| current.load(Ordering::Relaxed) != *expected)
    })
}
pub(super) fn check_cancelled() -> Result<()> {
    if is_cancelled() {
        Err(Error::InvalidModel("live calculation superseded".into()))
    } else {
        Ok(())
    }
}
pub(super) fn cancellation_probe() -> impl Fn() -> Result<()> + Send + Sync {
    let token = CANCELLATION.with(|slot| slot.borrow().clone());
    move || {
        if token
            .as_ref()
            .is_some_and(|(current, expected)| current.load(Ordering::Relaxed) != *expected)
        {
            Err(Error::InvalidModel("live calculation superseded".into()))
        } else {
            Ok(())
        }
    }
}
struct CancellationScope(Option<(Arc<AtomicU64>, u64)>);
impl Drop for CancellationScope {
    fn drop(&mut self) {
        CANCELLATION.with(|slot| *slot.borrow_mut() = self.0.take());
    }
}

#[derive(Deserialize)]
pub struct LiveRequest {
    pub revision: u64,
    pub project: SceneProject,
    /// Stable editor IDs, in exactly the same order as project.objects.
    pub object_ids: Vec<u64>,
    /// Caller-owned temporary directory. Each result lives only in this request.
    pub output_dir: PathBuf,
}

/// Export with the same object IDs that were used for live previews.
#[derive(Deserialize)]
pub struct LiveSliceRequest {
    pub revision: u64,
    pub project: SceneProject,
    pub object_ids: Vec<u64>,
    pub output: PathBuf,
    pub viewer_output: PathBuf,
    #[serde(default = "super::default_true")]
    pub include_viewer_models: bool,
}

struct ModelGeometry {
    model: PreparedModel,
    lift: f64,
    gap: f64,
    xy: [f64; 2],
    bytes: usize,
    analysis: SupportCache,
}

impl ModelGeometry {
    fn prepare(instance: &SceneObjectConfig, config: &SlicerConfig) -> Result<Self> {
        let (model, lift, gap) = prepare_model_geometry(instance, config)?;
        let bytes = model.mesh.triangles.capacity() * size_of::<Triangle>()
            + model.layers.capacity() * size_of::<super::geometry::LayerSlice>()
            + model
                .layers
                .iter()
                .flat_map(|layer| &layer.contours)
                .map(|contour| {
                    size_of::<Vec<super::geometry::Vec2>>()
                        + contour.capacity() * size_of::<super::geometry::Vec2>()
                })
                .sum::<usize>();
        Ok(Self {
            model,
            lift,
            gap,
            xy: xy(config),
            bytes,
            analysis: SupportCache::default(),
        })
    }
}

struct CachedSupports {
    key: Value,
    generated: GeneratedSupports,
    lift: f64,
    xy: [f64; 2],
    planar_origin: [f64; 2],
    bounds: Option<[f64; 4]>,
    layer_count: usize,
}

impl CachedSupports {
    fn origin_at(&self, position: [f64; 2]) -> [f64; 2] {
        let [dx, dy] = xy_delta(self.xy, position);
        [self.planar_origin[0] + dx, self.planar_origin[1] + dy]
    }

    fn matches(&self, key: &Value, config: &SlicerConfig) -> bool {
        if self.key != *key {
            return false;
        }
        let offset = xy_delta(self.xy, xy(config));
        if offset == [0.0; 2] {
            return true;
        }
        // Manual supports use caller-supplied plate coordinates.
        if !config.supports.manual_points.is_empty() || config.supports.automatic_points.is_some() {
            return false;
        }
        // An empty result can depend on the old placement (no valid roots
        // reached the plate). Re-evaluate it when the model moves.
        self.bounds.is_some_and(|[min_x, min_y, max_x, max_y]| {
            let [width, depth, _] = config.machine.build_volume_mm;
            min_x + offset[0] >= -width * 0.5
                && max_x + offset[0] <= width * 0.5
                && min_y + offset[1] >= -depth * 0.5
                && max_y + offset[1] <= depth * 0.5
        })
    }

    fn at(&self, target: [f64; 2]) -> GeneratedSupports {
        let mut result = self.generated.clone();
        let [dx, dy] = xy_delta(self.xy, target);
        if dx != 0.0 || dy != 0.0 {
            move_mesh_xy(&mut result.mesh, [dx, dy]);
            if let Some(plan) = &mut result.raft_plan {
                plan.transform(|x, y| [x + dx, y + dy]);
            }
            for point in &mut result.automatic_points {
                point.contact_mm[0] += dx;
                point.contact_mm[1] += dy;
            }
            for point in result
                .raft_holes
                .iter_mut()
                .flat_map(|hole| &mut hole.contour)
            {
                point.x += dx;
                point.y += dy;
            }
        }
        result
    }
}

#[derive(Clone, PartialEq)]
struct GeometryKey {
    shape: Value,
    support_source_xy: Option<[f64; 2]>,
}

struct Entry {
    geometry_key: GeometryKey,
    geometry: Option<ModelGeometry>,
    result: Option<CachedSupports>,
    last_used: u64,
}

impl Entry {
    fn bytes(&self) -> usize {
        self.geometry
            .as_ref()
            .map_or(0, |g| g.bytes + g.analysis.bytes())
            + self.result.as_ref().map_or(0, |cached| {
                let r = &cached.generated;
                r.mesh.triangles.capacity() * size_of::<Triangle>()
                    + r.raft_plan.as_ref().map_or(0, |p| p.bytes())
                    + r.automatic_points.capacity() * size_of::<super::SupportPoint>()
                    + r.raft_holes
                        .iter()
                        .map(|hole| {
                            size_of::<super::support::RaftHole>()
                                + hole.contour.capacity() * size_of::<super::geometry::Vec2>()
                        })
                        .sum::<usize>()
            })
    }

    fn generate(
        &mut self,
        instance: &SceneObjectConfig,
        config: &SlicerConfig,
        key: Value,
    ) -> Result<()> {
        let target = xy(config);
        if self.geometry.is_none() {
            self.geometry = Some(ModelGeometry::prepare(instance, config)?);
        }
        let geometry = self.geometry.as_mut().unwrap();
        if geometry.xy != target {
            move_model_xy(&mut geometry.model, xy_delta(geometry.xy, target));
            geometry.xy = target;
            geometry.analysis = SupportCache::default();
        }
        geometry.analysis.cavity_start = geometry.model.cavity_start;
        let generated = match super::workshop::restore_scene_supports(instance, config, &geometry.model.mesh)? {
            Some(generated) => generated,
            None => generate_supports_cached(
                &geometry.model.mesh,
                &lifted_support_config(&config.supports, geometry.lift),
                config.machine.build_volume_mm,
                config.print.layer_height_mm,
                Some(&geometry.model.layers),
                &mut geometry.analysis,
            )?,
        };
        let bounds = (!generated.mesh.triangles.is_empty()).then(|| {
            let (min, max) = generated.mesh.bounds();
            [min.x, min.y, max.x, max.y]
        });
        check_cancelled()?;
        self.result = Some(CachedSupports {
            key,
            generated,
            lift: geometry.lift,
            xy: target,
            planar_origin: geometry.model.planar_origin,
            bounds,
            layer_count: geometry.model.layers.len(),
        });
        Ok(())
    }
}

fn xy(config: &SlicerConfig) -> [f64; 2] {
    [
        config.transform.translation_mm[0],
        config.transform.translation_mm[1],
    ]
}

fn xy_delta(from: [f64; 2], to: [f64; 2]) -> [f64; 2] {
    [to[0] - from[0], to[1] - from[1]]
}

fn move_mesh_xy(mesh: &mut Mesh, [dx, dy]: [f64; 2]) {
    for point in mesh
        .triangles
        .iter_mut()
        .flat_map(|triangle| &mut triangle.0)
    {
        point.x += dx;
        point.y += dy;
    }
}

fn move_model_xy(model: &mut PreparedModel, [dx, dy]: [f64; 2]) {
    if dx == 0.0 && dy == 0.0 {
        return;
    }
    move_mesh_xy(&mut model.mesh, [dx, dy]);
    model.planar_origin[0] += dx;
    model.planar_origin[1] += dy;
    for layer in &mut model.layers {
        if layer.contours.is_empty() {
            continue;
        }
        for point in layer.contours.iter_mut().flatten() {
            point.x += dx;
            point.y += dy;
        }
        for (value, shift) in layer.bounds.iter_mut().zip([dx, dy, dx, dy]) {
            *value += shift;
        }
    }
}

pub(super) fn rotate_supports_xy(
    supports: &mut GeneratedSupports,
    origin: [f64; 2],
    target: [f64; 2],
    angle_deg: f64,
) {
    let (sin, cos) = angle_deg.to_radians().sin_cos();
    let rotate = |x: f64, y: f64| {
        let [x, y] = [x - origin[0], y - origin[1]];
        [target[0] + cos * x - sin * y, target[1] + sin * x + cos * y]
    };
    if let Some(plan) = &mut supports.raft_plan {
        plan.transform(rotate);
    }
    for point in supports.mesh.triangles.iter_mut().flat_map(|triangle| &mut triangle.0) {
        [point.x, point.y] = rotate(point.x, point.y);
    }
    for point in supports.raft_holes.iter_mut().flat_map(|hole| &mut hole.contour) {
        [point.x, point.y] = rotate(point.x, point.y);
    }
    for point in &mut supports.automatic_points {
        let [x, y, z] = point.contact_mm;
        let [x, y] = rotate(x, y);
        point.contact_mm = [x, y, z];
        if let Some([x, y, z]) = point.surface_normal {
            point.surface_normal = Some([cos * x - sin * y, sin * x + cos * y, z]);
        }
    }
}

#[derive(Default)]
struct Engine {
    entries: HashMap<u64, Entry>,
    clock: u64,
}

impl Engine {
    fn begin(&mut self, ids: &HashSet<u64>) {
        self.entries.retain(|id, _| ids.contains(id));
    }

    fn entry(&mut self, id: u64, key: GeometryKey) -> (&mut Entry, bool) {
        self.clock += 1;
        let entry = self.entries.entry(id).or_insert_with(|| Entry {
            geometry_key: key.clone(),
            geometry: None,
            result: None,
            last_used: self.clock,
        });
        if entry.geometry_key != key {
            *entry = Entry {
                geometry_key: key,
                geometry: None,
                result: None,
                last_used: self.clock,
            };
        }
        entry.last_used = self.clock;
        let geometry_hit = entry.geometry.is_some();
        (entry, geometry_hit)
    }

    fn placed_entry(
        &mut self,
        id: u64,
        key: GeometryKey,
        support_key: &Value,
        config: &SlicerConfig,
    ) -> (&mut Entry, bool) {
        // A detached copy keeps its support-generation pose even when its
        // plate position or displayed Z rotation changes.
        if key.support_source_xy.is_some() {
            if let Some((&cached_id, entry)) = self.entries.iter()
                .filter(|(_, entry)| entry.geometry_key.shape == key.shape
                    && entry.result.as_ref().is_some_and(|result| result.matches(support_key, config)))
                .max_by_key(|(candidate, entry)| (**candidate == id, entry.last_used))
            {
                let cached_key = entry.geometry_key.clone();
                return self.entry(cached_id, cached_key);
            }
        }
        self.entry(id, key)
    }

    fn bytes(&self) -> usize {
        self.entries.values().map(Entry::bytes).sum()
    }

    fn trim(&mut self, budget: usize) {
        let mut bytes = self.bytes();
        if bytes <= budget {
            return;
        }
        let mut ids = self
            .entries
            .iter()
            .map(|(&id, entry)| (entry.last_used, id))
            .collect::<Vec<_>>();
        ids.sort_unstable();
        // Intermediate routing data and contours can be rebuilt without
        // discarding the much smaller, ready-to-print support meshes.
        for &(_, id) in &ids {
            if let Some(geometry) = self.entries.get_mut(&id).unwrap().geometry.as_mut() {
                bytes -= geometry.analysis.bytes();
                geometry.analysis = SupportCache::default();
                if bytes <= budget {
                    return;
                }
            }
        }
        for &(_, id) in &ids {
            if let Some(geometry) = self.entries.get_mut(&id).unwrap().geometry.take() {
                bytes -= geometry.bytes;
                if bytes <= budget {
                    return;
                }
            }
        }
        for (_, id) in ids {
            bytes -= self.entries.remove(&id).unwrap().bytes();
            if bytes <= budget {
                return;
            }
        }
    }
}

fn geometry_key(instance: &SceneObjectConfig, config: &SlicerConfig) -> Result<GeometryKey> {
    let source = std::fs::canonicalize(&instance.input)?;
    let metadata = std::fs::metadata(&source)?;
    let modified = metadata
        .modified()?
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos()
        .to_string();
    let lift_floor = if config.supports.wants_supports()
        && config.transform.translation_mm[2].abs() <= 1e-9
    {
        super::required_support_model_minimum_z(&config.supports, config.print.layer_height_mm)
    } else {
        0.0
    };
    let mut shape = config.transform.clone();
    shape.translation_mm[0] = 0.0;
    shape.translation_mm[1] = 0.0;
    Ok(GeometryKey { support_source_xy: instance.support_source_xy_mm, shape: json!([
        source,
        instance.input.extension().and_then(|ext| ext.to_str()),
        instance.workshop_node,
        instance.workshop_supports,
        instance.cavity_start,
        instance.lattice_start,
        metadata.len(),
        modified,
        shape,
        config.machine,
        config.print.layer_height_mm,
        config.gmsh_path,
        config.xy_offset_mm,
        config.hollow,
        lift_floor
    ]) })
}

fn validated_ids(project: &SceneProject, ids: &[u64]) -> Result<HashSet<u64>> {
    let unique: HashSet<_> = ids.iter().copied().collect();
    if ids.len() != project.objects.len() || unique.len() != ids.len() {
        return Err(Error::InvalidModel(
            "live request requires unique IDs for every object".into(),
        ));
    }
    Ok(unique)
}

/// One worker per session; revision changes are lock-free and may be called
/// concurrently by the UI. Stale computations never publish partial geometry.
pub struct LiveSession {
    revision: Arc<AtomicU64>,
    engine: Mutex<Engine>,
    budget: usize,
}

impl Default for LiveSession {
    fn default() -> Self {
        Self::new(512 * 1024 * 1024)
    }
}

impl LiveSession {
    pub fn new(cache_budget_bytes: usize) -> Self {
        Self {
            revision: Arc::new(AtomicU64::new(0)),
            engine: Mutex::new(Engine::default()),
            budget: cache_budget_bytes,
        }
    }

    pub fn set_revision(&self, revision: u64) {
        self.revision.store(revision, Ordering::Relaxed);
    }

    fn enter(&self, revision: u64) -> CancellationScope {
        let old = CANCELLATION.with(|slot| slot.replace(Some((self.revision.clone(), revision))));
        CancellationScope(old)
    }

    pub fn calculate(&self, request: LiveRequest) -> Result<Value> {
        self.calculate_changed(request, None)
    }

    /// With an explicit list, emit support meshes only for those editor IDs.
    /// The project/ID arrays still contain the entire plate for cache pruning.
    pub fn calculate_changed(
        &self,
        request: LiveRequest,
        changed_ids: Option<&[u64]>,
    ) -> Result<Value> {
        let _scope = self.enter(request.revision);
        check_cancelled()?;
        let ids = validated_ids(&request.project, &request.object_ids)?;
        let changed = changed_ids.map(|ids| ids.iter().copied().collect::<HashSet<_>>());
        if changed
            .as_ref()
            .is_some_and(|changed| !changed.is_subset(&ids))
        {
            return Err(Error::InvalidModel(
                "changed IDs must belong to the live project".into(),
            ));
        }
        if !request.output_dir.is_dir() {
            return Err(Error::InvalidModel(
                "live output directory does not exist".into(),
            ));
        }
        let mut engine = self
            .engine
            .lock()
            .map_err(|_| Error::InvalidModel("live session poisoned".into()))?;
        check_cancelled()?;
        engine.begin(&ids);
        let started = Instant::now();
        let mut objects = Vec::new();
        for (&id, object) in request.object_ids.iter().zip(&request.project.objects) {
            check_cancelled()?;
            if object.source_type != SceneObjectType::Model
                || !object.visible
                || changed.as_ref().is_some_and(|ids| !ids.contains(&id))
            {
                continue;
            }
            let result = (|| -> Result<Value> {
                let config = super::instance_config(&request.project.config, object)?;
                if !config.supports.enabled {
                    return Ok(
                        json!({"id":id,"lift_mm":0.0,"count":0,"warnings":[],"disabled":true}),
                    );
                }
                let support_config = object.support_geometry_config(&config);
                let key = geometry_key(object, &support_config)?;
                let support_key = serde_json::to_value(&config.supports).expect("support JSON");
                let (entry, geometry_hit) = engine.placed_entry(id, key, &support_key, &support_config);
                let result_hit = entry
                    .result
                    .as_ref()
                    .is_some_and(|result| result.matches(&support_key, &support_config));
                if !result_hit {
                    entry.generate(object, &support_config, support_key)?;
                }
                let cached = entry.result.as_ref().unwrap();
                let position = xy(&config);
                let translated = cached.xy != position;
                let yaw = config.transform.rotation_deg[2] - support_config.transform.rotation_deg[2];
                let mut origin = cached.origin_at(position);
                let mut placed = if yaw != 0.0 && cached.generated.count > 0 {
                    let (model, _, _) = prepare_model_geometry(object, &config)?;
                    let mut placed = cached.at(position);
                    rotate_supports_xy(&mut placed, origin, model.planar_origin, yaw);
                    origin = model.planar_origin;
                    Some(placed)
                } else {
                    translated.then(|| cached.at(position))
                };
                if let Some(copy) = &mut placed {
                    copy.fit_raft(&config)?;
                }
                let result = placed.as_ref().unwrap_or(&cached.generated);
                let output = request
                    .output_dir
                    .join(format!("{}-{id}.acv", request.revision));
                let mut raft_walls = Vec::new();
                for hole in &result.raft_holes {
                    hole.append_walls(&mut raft_walls);
                }
                super::viewer_scene::write_viewer_scene_with_support_parts(
                    &output,
                    &config,
                    &Mesh { triangles: vec![] },
                    &result.mesh.triangles,
                    &raft_walls,
                    &[],
                )?;
                let analysis = entry.geometry.as_ref().map(|geometry| &geometry.analysis);
                // The editor stores contact positions before applying Auto lift.
                let automatic_points = result.automatic_points.iter().cloned().map(|mut point| {
                    point.contact_mm[2] -= cached.lift;
                    if let Some(z) = point.base_z_mm.as_mut() && *z > 1.0e-6 {
                        *z -= cached.lift;
                    }
                    point
                }).collect::<Vec<_>>();
                Ok(
                    json!({"id":id,"path":output,"lift_mm":if result.count > 0 { cached.lift } else { 0.0 },
                    "translated":translated,"planar_origin_mm":origin,"support_source_xy_mm":cached.xy,
                    "entry_bytes":entry.bytes(),"count":result.count,
                    "triangles":result.mesh.triangles.len() + raft_walls.len(),
                    "layers":cached.layer_count,
                    "automatic_points":automatic_points,
                    "warnings":result.warnings,"geometry_hit":geometry_hit,"result_hit":result_hit,
                    "analysis_hit":result_hit || analysis.is_some_and(|cache| cache.analysis_hit),
                    "core_hit":result_hit || analysis.is_some_and(|cache| cache.core_hit),
                    "samples_hit":result_hit || analysis.is_some_and(|cache| cache.samples_hit)}),
                )
            })();
            // A revision can advance after generation succeeded but before
            // the ACV was written. Retain validated entries, with the usual
            // memory limit, for the next calculation or Slice.
            engine.trim(self.budget);
            check_cancelled()?;
            objects.push(match result {
                Ok(value) => value,
                Err(error) => json!({"id":id,"error":error.to_string()}),
            });
        }
        Ok(json!({"revision":request.revision,"objects":objects,
            "elapsed_ms":started.elapsed().as_secs_f64()*1000.0,
            "cache_bytes":engine.bytes(),"print_ready":false}))
    }

    pub fn slice(&self, request: LiveSliceRequest) -> Result<Value> {
        let _scope = self.enter(request.revision);
        check_cancelled()?;
        let ids = validated_ids(&request.project, &request.object_ids)?;
        let started = Instant::now();
        let mut reused_supports = 0;
        let mut generated_supports = 0;
        let mut reused_models = 0;
        let mut model_lifts = Vec::new();
        let scene = {
            let mut engine = self
                .engine
                .lock()
                .map_err(|_| Error::InvalidModel("live session poisoned".into()))?;
            check_cancelled()?;
            engine.begin(&ids);
            super::prepare_project_using(&request.project, None, |index, instance, config| {
                let support_config = instance.support_geometry_config(config);
                let key = geometry_key(instance, &support_config)?;
                let support_key = serde_json::to_value(&config.supports).expect("support JSON");
                let id = request.object_ids[index];
                let (entry, geometry_hit) = engine.placed_entry(id, key, &support_key, &support_config);
                let result_hit = entry
                    .result
                    .as_ref()
                    .is_some_and(|result| result.matches(&support_key, &support_config));
                if !result_hit {
                    if config.supports.enabled {
                        generated_supports += 1;
                    }
                    if let Err(error) = entry.generate(instance, &support_config, support_key) {
                        engine.trim(self.budget);
                        return Err(error);
                    }
                } else if config.supports.enabled {
                    reused_supports += 1;
                }
                let cached = entry.result.as_ref().unwrap();
                let mut generated = cached.at(xy(config));
                let yaw = config.transform.rotation_deg[2] - support_config.transform.rotation_deg[2];
                let (model, lift, gap) = if let Some(geometry) = &entry.geometry
                    && yaw == 0.0
                {
                    reused_models += usize::from(geometry_hit);
                    let mut model = geometry.model.clone();
                    move_model_xy(&mut model, xy_delta(geometry.xy, xy(config)));
                    (model, geometry.lift, geometry.gap)
                } else {
                    // Streaming through an oversized plate must not evict
                    // later warm entries simply because earlier contours are cold.
                    prepare_model_geometry(instance, config)?
                };
                if yaw != 0.0 {
                    rotate_supports_xy(&mut generated, cached.origin_at(xy(config)), model.planar_origin, yaw);
                }
                let model = restore_unsupported_model(model, &generated, lift, gap, config);
                model_lifts.push((
                    request.object_ids[index],
                    if generated.count > 0 { lift } else { 0.0 },
                ));
                engine.trim(self.budget);
                Ok((model?, generated))
            })?
        };
        let include_viewer_models = request.include_viewer_models
            || scene.config.print.shrinkage_scale != [1.0; 3];
        let (report, _) = super::write_project_with_viewer(
            &request.project,
            &scene,
            &request.output,
            &request.viewer_output,
            include_viewer_models,
        )?;
        check_cancelled()?;
        Ok(
            json!({"revision":request.revision,"elapsed_ms":started.elapsed().as_secs_f64()*1000.0,
            "reused_supports":reused_supports,"generated_supports":generated_supports,
            "reused_models":reused_models,"warnings":scene.warnings,"model_lifts":model_lifts,
            "viewer_models_included":include_viewer_models,
            "support_count":report.support_count,"layer_count":report.layer_count,
            "model_triangles":report.model_triangle_count,"output_bytes":report.output_bytes}),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::super::{SceneObjectConfig, SlicerConfig, SupportConfig, Transform};
    use super::*;
    struct Fixture {
        directory: PathBuf,
        project: SceneProject,
    }
    impl Fixture {
        fn new() -> Self {
            let directory =
                std::env::temp_dir().join(format!("anycubic-live-test-{}", uuid::Uuid::new_v4()));
            std::fs::create_dir(&directory).unwrap();
            let mut config = SlicerConfig::default();
            config.print.layer_height_mm = 0.5;
            Self {
                directory,
                project: SceneProject {
                    config,
                    objects: vec![SceneObjectConfig {
                        input: PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("test/test.stl"),
                        workshop_node: None,
                        cavity_start: None,
                        lattice_start: None,
                        workshop_supports: None,
                        support_rotation_z_deg: None,
                        support_source_xy_mm: None,
                        copy_source: None,
                        source_type: SceneObjectType::Model,
                        visible: true,
                        transform: Transform {
                            translation_mm: [0.0, 0.0, 15.0],
                            ..Default::default()
                        },
                        supports: SupportConfig::named_preset("medium").unwrap(),
                        pcb: Default::default(),
                    }],
                },
            }
        }
        fn run(&self, session: &LiveSession, revision: u64) -> Value {
            session.set_revision(revision);
            let result = session.calculate(self.request(revision)).unwrap();
            assert!(result["objects"][0]["error"].is_null(), "{result}");
            result
        }
        fn request(&self, revision: u64) -> LiveRequest {
            LiveRequest {
                revision,
                project: self.project.clone(),
                object_ids: vec![7],
                output_dir: self.directory.clone(),
            }
        }
        fn bytes(report: &Value) -> Vec<u8> {
            std::fs::read(report["objects"][0]["path"].as_str().unwrap()).unwrap()
        }
    }
    impl Drop for Fixture {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.directory);
        }
    }

    fn preview_support_positions(bytes: &[u8]) -> impl Iterator<Item = [f64; 3]> {
        let header = |offset| u32::from_le_bytes(bytes[offset..offset + 4].try_into().unwrap());
        let version = header(8);
        let model_stride = if version == 2 { 72 } else { 36 };
        let support_stride = if version == 3 { 24 } else { 12 };
        let start = 36 + header(24) as usize * model_stride;
        let length = header(28) as usize * 3 * support_stride;
        bytes[start..start + length].chunks_exact(support_stride).map(|point| {
            std::array::from_fn(|axis| {
                let at = axis * 4;
                f64::from(f32::from_le_bytes(point[at..at + 4].try_into().unwrap()))
            })
        })
    }

    #[test]
    fn stages_reuse_cache_and_equal_uncached_production_geometry() {
        let mut f = Fixture::new();
        let session = LiveSession::default();
        let first = f.run(&session, 1);
        assert_eq!(first["objects"][0]["geometry_hit"], false);
        assert!(first["objects"][0]["count"].as_u64().unwrap() > 0);
        let original_bytes = Fixture::bytes(&first);
        let same = f.run(&session, 2);
        assert_eq!(same["objects"][0]["result_hit"], true);
        assert_eq!(original_bytes, Fixture::bytes(&same));
        f.project.objects[0]
            .supports
            .workshop
            .as_mut()
            .unwrap()
            .cross_width_mm += 0.1;
        let brace = f.run(&session, 3);
        for field in ["geometry_hit", "analysis_hit", "samples_hit", "core_hit"] {
            assert_eq!(brace["objects"][0][field], true, "{field}");
        }
        assert_eq!(brace["objects"][0]["result_hit"], false);
        let cached_bytes = Fixture::bytes(&brace);
        let fresh = f.run(&LiveSession::default(), 4);
        assert_eq!(cached_bytes, Fixture::bytes(&fresh));
        f.project.objects[0]
            .supports
            .workshop
            .as_mut()
            .unwrap()
            .anchor_distance_mm -= 0.25;
        let density = f.run(&session, 5);
        assert_eq!(density["objects"][0]["geometry_hit"], true);
        assert_eq!(density["objects"][0]["analysis_hit"], true);
        assert_eq!(density["objects"][0]["samples_hit"], false);
        f.project.objects[0].transform.rotation_deg[2] = 15.0;
        assert_eq!(f.run(&session, 6)["objects"][0]["geometry_hit"], false);
        f.project.config.print.layer_height_mm = 0.25;
        assert_eq!(f.run(&session, 7)["objects"][0]["geometry_hit"], false);
        f.project.objects[0]
            .supports
            .workshop
            .as_mut()
            .unwrap()
            .reinforce_radius_mm += 0.3;
        let lowest = f.run(&session, 8);
        assert_eq!(lowest["objects"][0]["geometry_hit"], true);
        assert_eq!(lowest["objects"][0]["analysis_hit"], false);

        // Projecting an opposing lip depends on the upper contact direction.
        let w = f.project.objects[0].supports.workshop.as_mut().unwrap();
        w.top_tip_type = if w.top_tip_type == 0 { 1 } else { 0 };
        let direction = f.run(&session, 9);
        assert_eq!(direction["objects"][0]["samples_hit"], false);
        let w = f.project.objects[0].supports.workshop.as_mut().unwrap();
        w.only_ground_supports = !w.only_ground_supports;
        let ground = f.run(&session, 10);
        assert_eq!(ground["objects"][0]["samples_hit"], false);
    }

    #[test]
    fn changed_support_parameters_never_reuse_stale_contacts() {
        let mut f = Fixture::new();
        let session = LiveSession::default();
        let baseline = serde_json::to_value(&f.project.objects[0].supports).unwrap();
        let mut revision = 1;
        // Audit every numeric/boolean scalar, including analysis and sample
        // dependencies. Reversing each change also exercises cache invalidation.
        for (name, value) in baseline.as_object().unwrap() {
            let changed = if let Some(b) = value.as_bool() {
                json!(!b)
            } else if value.is_f64() {
                json!(value.as_f64().unwrap() * 0.9 + 0.01)
            } else {
                continue;
            };
            let mut variant = baseline.clone();
            variant[name] = changed;
            let Ok(supports) = serde_json::from_value::<SupportConfig>(variant) else {
                continue;
            };
            let mut config = f.project.config.clone();
            config.supports = supports.clone();
            if super::super::validate_config(&config).is_err() {
                continue;
            }
            f.project.objects[0].supports = supports;
            let cached = f.run(&session, revision);
            if cached["objects"][0]["disabled"] == true {
                revision += 1;
                continue;
            }
            let cached_bytes = Fixture::bytes(&cached);
            let fresh = f.run(&LiveSession::default(), revision + 1);
            assert_eq!(cached_bytes, Fixture::bytes(&fresh), "parameter {name}");
            assert_eq!(
                cached["objects"][0]["warnings"], fresh["objects"][0]["warnings"],
                "{name}"
            );
            revision += 2;
        }
    }

    #[test]
    fn changed_ids_skip_other_objects_and_xy_shifts_the_cached_supports() {
        let mut f = Fixture::new();
        let mut second = f.project.objects[0].clone();
        second.transform.translation_mm[0] = 40.0;
        f.project.objects.push(second);
        let session = LiveSession::default();
        let request = |f: &Fixture, revision| LiveRequest {
            object_ids: vec![7, 8],
            ..f.request(revision)
        };
        session.set_revision(1);
        let initial = session.calculate(request(&f, 1)).unwrap();
        let before = Fixture::bytes(&initial);
        assert!(before.len() > 36);

        f.project.objects[0].transform.translation_mm[0] += 1.0;
        f.project.objects[0].transform.translation_mm[1] -= 2.0;
        session.set_revision(2);
        let changed = session
            .calculate_changed(request(&f, 2), Some(&[7]))
            .unwrap();
        let objects = changed["objects"].as_array().unwrap();
        assert_eq!(objects.len(), 1);
        assert_eq!(objects[0]["result_hit"], true);
        assert_eq!(objects[0]["translated"], true);
        let after = Fixture::bytes(&changed);
        assert_eq!(before[..36], after[..36]);
        for (old, new) in preview_support_positions(&before).zip(preview_support_positions(&after)) {
            for axis in 0..3 {
                assert!((new[axis] - old[axis] - [1.0, -2.0, 0.0][axis]).abs() < 1.0e-4);
            }
        }

        f.project.objects[0].transform.rotation_deg[2] = 15.0;
        session.set_revision(3);
        let rotated = session
            .calculate_changed(request(&f, 3), Some(&[7]))
            .unwrap();
        assert_eq!(rotated["objects"][0]["result_hit"], false);
    }

    #[test]
    fn slice_uses_ready_supports_after_heavier_geometry_was_evicted() {
        let f = Fixture::new();
        let session = LiveSession::default();
        f.run(&session, 1);
        {
            let mut engine = session.engine.lock().unwrap();
            let entry = &engine.entries[&7];
            let g = entry.geometry.as_ref().unwrap();
            let support_bytes = entry.bytes() - g.bytes - g.analysis.bytes();
            engine.trim(support_bytes);
            assert!(engine.entries[&7].geometry.is_none());
        }
        let cached = f.directory.join("cached.pwsz");
        let viewer = f.directory.join("cached.acv");
        session.set_revision(2);
        let result = session
            .slice(LiveSliceRequest {
                revision: 2,
                project: f.project.clone(),
                object_ids: vec![7],
                output: cached.clone(),
                viewer_output: viewer.clone(),
                include_viewer_models: false,
            })
            .unwrap();
        assert_eq!(result["reused_supports"], 1);
        assert_eq!(result["generated_supports"], 0);
        assert_eq!(result["reused_models"], 0);
        assert_eq!(result["model_lifts"], json!([[7, 0.0]]));
        assert_eq!(std::fs::read(&viewer).unwrap()[24..28], [0; 4]);

        let cold = f.directory.join("cold.pwsz");
        super::super::slice_project(&f.project, &cold).unwrap();
        assert_eq!(std::fs::read(cached).unwrap(), std::fs::read(cold).unwrap());
    }

    #[test]
    fn z_rotation_moves_existing_supports_and_exports_the_same_contacts() {
        let mut f = Fixture::new();
        f.project.objects[0].support_rotation_z_deg = Some(0.0);
        let session = LiveSession::default();
        let before = f.run(&session, 1);
        let original = Fixture::bytes(&before);
        assert!(original.len() > 36);

        f.project.objects[0].transform.rotation_deg[2] = 37.0;
        let after = f.run(&session, 2);
        assert_eq!(after["objects"][0]["result_hit"], true);
        assert_eq!(before["objects"][0]["count"], after["objects"][0]["count"]);
        let placed = Fixture::bytes(&after);
        assert_eq!(original[..36], placed[..36]);
        let origin = |report: &Value| -> [f64; 2] {
            std::array::from_fn(|i| report["objects"][0]["planar_origin_mm"][i].as_f64().unwrap())
        };
        let [ox, oy] = origin(&before);
        let [tx, ty] = origin(&after);
        let (sin, cos) = 37.0_f64.to_radians().sin_cos();
        for ([x, y, z], placed) in preview_support_positions(&original).zip(preview_support_positions(&placed)) {
            let [x, y] = [x - ox, y - oy];
            let expected = [tx + cos * x - sin * y, ty + sin * x + cos * y, z];
            for (got, expected) in placed.into_iter().zip(expected) {
                assert!((got - expected).abs() < 1.0e-4);
            }
        }

        let cached = f.directory.join("rotated-cached.pwsz");
        session.set_revision(3);
        let result = session.slice(LiveSliceRequest {
            revision: 3,
            project: f.project.clone(),
            object_ids: vec![7],
            output: cached.clone(),
            viewer_output: f.directory.join("rotated.acv"),
            include_viewer_models: false,
        }).unwrap();
        assert_eq!(result["reused_supports"], 1);
        assert_eq!(result["generated_supports"], 0);
        assert_eq!(result["support_count"], before["objects"][0]["count"]);

        let cold = f.directory.join("rotated-cold.pwsz");
        super::super::slice_project(&f.project, &cold).unwrap();
        assert_eq!(std::fs::read(cached).unwrap(), std::fs::read(cold).unwrap());
    }

    #[test]
    fn copied_manual_supports_keep_their_source_geometry_in_preview_and_slice() {
        let mut f = Fixture::new();
        let object = &mut f.project.objects[0];
        object.supports.auto_generate = false;
        object.supports.auto_island_detection = false;
        object.supports.add_manual_point([1.0, 2.0, 14.9], None);
        let source = f.run(&LiveSession::default(), 1);
        assert_eq!(source["objects"][0]["count"], 1);
        let original = Fixture::bytes(&source);

        let offset = [37.0, -9.0, 0.0];
        let copy = &mut f.project.objects[0];
        copy.support_source_xy_mm = Some([0.0, 0.0]);
        copy.transform.translation_mm[..2].copy_from_slice(&offset[..2]);
        let live = LiveSession::default();
        let placed = f.run(&live, 2);
        assert_eq!(placed["objects"][0]["count"], 1);
        let check_geometry = |bytes: &[u8]| {
            let source = preview_support_positions(&original).collect::<Vec<_>>();
            let target = preview_support_positions(bytes).collect::<Vec<_>>();
            assert_eq!(source.len(), target.len());
            for (source, target) in source.into_iter().zip(target) {
                for (axis, shift) in offset.iter().enumerate() {
                    assert!((target[axis] - source[axis] - shift).abs() < 1.0e-5);
                }
            }
        };
        let preview = Fixture::bytes(&placed);
        assert_eq!(preview.len(), original.len());
        check_geometry(&preview);

        let output = f.directory.join("copy.pwsz");
        let viewer = f.directory.join("copy.acv");
        live.set_revision(3);
        let report = live
            .slice(LiveSliceRequest {
                revision: 3,
                project: f.project.clone(),
                object_ids: vec![7],
                output,
                viewer_output: viewer.clone(),
                include_viewer_models: false,
            })
            .unwrap();
        assert_eq!(report["support_count"], 1);
        assert_eq!(report["reused_supports"], 1);
        check_geometry(&std::fs::read(viewer).unwrap());

        let (report, _) = super::super::slice_project_with_viewer(
            &f.project,
            f.directory.join("cold-copy.pwsz"),
            f.directory.join("cold-copy.acv"),
        )
        .unwrap();
        assert_eq!(report.support_count, 1);
    }

    #[test]
    fn xy_reuse_is_rejected_when_shifted_supports_leave_the_plate() {
        let mut config = SlicerConfig::default();
        let half_width = config.machine.build_volume_mm[0] * 0.5;
        let mut cached = CachedSupports {
            key: Value::Null,
            generated: GeneratedSupports {
                automatic_points: Vec::new(),
                mesh: Mesh { triangles: vec![] },
                base_triangle_count: 0,
                raft_holes: vec![],
                raft_plan: None,
                count: 1,
                warnings: vec![],
            },
            lift: 0.0,
            xy: [0.0, 0.0],
            planar_origin: [0.0, 0.0],
            bounds: Some([0.0, 0.0, half_width - 0.5, 1.0]),
            layer_count: 1,
        };
        config.transform.translation_mm[0] = 0.25;
        assert!(cached.matches(&Value::Null, &config));
        config.transform.translation_mm[0] = 1.0;
        assert!(!cached.matches(&Value::Null, &config));

        cached.generated.count = 0;
        cached.bounds = None;
        assert!(!cached.matches(&Value::Null, &config));
        config.transform.translation_mm[0] = 0.0;
        assert!(cached.matches(&Value::Null, &config));
    }

    #[test]
    fn cancellation_eviction_and_disabled_supports() {
        let mut f = Fixture::new();
        let session = LiveSession::new(0);
        session.set_revision(2);
        assert!(session.calculate(f.request(1)).is_err());
        assert!(
            !is_cancelled(),
            "cancellation scope leaked to subsequent calls"
        );
        assert_eq!(f.run(&session, 3)["cache_bytes"], 0);
        assert_eq!(f.run(&session, 4)["objects"][0]["geometry_hit"], false);
        f.project.objects[0].supports.enabled = false;
        let off = f.run(&session, 5);
        assert_eq!(off["objects"][0]["lift_mm"], 0.0);
        assert_eq!(off["objects"][0]["count"], 0);
        assert_eq!(off["print_ready"], false);
    }
}
