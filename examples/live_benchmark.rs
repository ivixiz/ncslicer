//! cargo run --release --offline --example live_benchmark -- test/test3.stl
use anycubicstudio::slicer::{
    SceneObjectConfig, SceneObjectType, SceneProject, SlicerConfig, SupportConfig, Transform,
    live::{LiveRequest, LiveSession},
};
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let input = std::env::args().nth(1).ok_or("pass a model path")?;
    let directory =
        std::env::temp_dir().join(format!("anycubic-live-bench-{}", uuid::Uuid::new_v4()));
    std::fs::create_dir(&directory)?;
    let mut project = SceneProject {
        config: SlicerConfig::default(),
        objects: vec![SceneObjectConfig {
            input: input.into(),
            workshop_node: None,
            cavity_start: None,
            lattice_start: None,
            workshop_supports: None,
            support_rotation_z_deg: None,
            support_source_xy_mm: None,
            copy_source: None,
            source_type: SceneObjectType::Model,
            visible: true,
            transform: Transform::default(),
            supports: SupportConfig::named_preset("workshop").unwrap(),
            pcb: Default::default(),
        }],
    };
    let session = LiveSession::default();
    for (revision, label) in [
        (1, "cold"),
        (2, "identical"),
        (3, "brace thickness"),
        (4, "density"),
    ] {
        if revision == 3 {
            project.objects[0].supports.reinforcement_thickness_mm += 0.1;
        }
        if revision == 4 {
            project.objects[0].supports.density_per_cm2 += 1.0;
        }
        session.set_revision(revision);
        let report = session.calculate(LiveRequest {
            revision,
            project: project.clone(),
            object_ids: vec![1],
            output_dir: directory.clone(),
        })?;
        println!("{label}: {report}");
    }
    println!("Support-only ACV results: {}", directory.display());
    Ok(())
}
