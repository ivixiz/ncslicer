//! Isolated access to the original Photon Workshop 4.1.8 support engine.

use std::{
    collections::{HashMap, HashSet, VecDeque},
    fs::{self, File},
    io::{Cursor, Read},
    path::{Path, PathBuf},
    process::{Command, Stdio},
    sync::{Arc, Mutex, OnceLock},
    thread,
    time::{Duration, Instant},
};

use md5::{Digest, Md5};
use serde::Deserialize;

use crate::{Error, Result};

use super::{
    live::check_cancelled,
    mesh::{Mesh, Triangle, Vec3},
    workshop::TreeGroup,
};

#[cfg(anycubic_workshop_runner)]
const RUNNER: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/workshop_runner.exe"));
#[cfg(not(anycubic_workshop_runner))]
const RUNNER: &[u8] = &[];

const MAX_BYTES: usize = 512 * 1024 * 1024;
const MAX_TRIANGLES: usize = 4_000_000;
const DLL_HASH: [u8; 16] = [
    0x1c, 0xda, 0x75, 0x31, 0x56, 0x9f, 0x5d, 0x00, 0xe0, 0x4a, 0x2c, 0x2a, 0x3b, 0xa7, 0xf1, 0x8a,
];

fn invalid(message: impl Into<String>) -> Error {
    Error::InvalidWorkshopReference(message.into())
}

pub(super) fn installation() -> Option<&'static Path> {
    static INSTALLATION: OnceLock<Option<PathBuf>> = OnceLock::new();
    INSTALLATION
        .get_or_init(|| {
            if RUNNER.is_empty()
                || !std::env::var_os("PATH").is_some_and(|paths| {
                    std::env::split_paths(&paths).any(|path| path.join("wine").is_file())
                })
            {
                return None;
            }
            let path = std::env::var_os("ANYCUBIC_WORKSHOP_DIR")
                .map_or_else(
                    || PathBuf::from("/mnt/C/Program Files/AnycubicPhotonWorkshop"),
                    PathBuf::from,
                )
                .canonicalize()
                .ok()?;
            // Internal MSVC layouts and function addresses are specific to this DLL.
            let dll = path.join("TreeSupportLib.dll");
            if dll.metadata().ok()?.len() != 2_076_752 {
                return None;
            }
            let hash: [u8; 16] = Md5::digest(fs::read(dll).ok()?).into();
            (hash == DLL_HASH).then_some(path)
        })
        .as_deref()
}

#[derive(Deserialize)]
pub(super) struct Output {
    #[serde(rename = "TreeGroup")]
    pub graph: TreeGroup,
    #[serde(skip, default = "empty_mesh")]
    pub mesh: Mesh,
    #[serde(skip)]
    pub base_triangle_count: usize,
}

fn empty_mesh() -> Mesh {
    Mesh {
        triangles: Vec::new(),
    }
}

struct Exchange(PathBuf);

impl Drop for Exchange {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

type SavedMeshes = VecDeque<([u8; 16], Arc<Output>)>;

pub(super) fn calculate(
    installation: &Path,
    vertices: &[[f32; 3]],
    faces: &[[u32; 3]],
    graph: &[u8],
    config_index: u32,
    restore: bool,
) -> Result<Arc<Output>> {
    let byte_count = 24 + 12 * (vertices.len() + faces.len()) + graph.len();
    if vertices.is_empty() || faces.is_empty() || byte_count > MAX_BYTES {
        return Err(invalid("Workshop engine input exceeds its mesh limits"));
    }
    let mut request = Vec::with_capacity(byte_count);
    for word in [
        0x314e4957_u32,
        u32::from(restore),
        vertices.len() as u32,
        faces.len() as u32,
        graph.len() as u32,
        config_index,
    ] {
        request.extend(word.to_le_bytes());
    }
    for point in vertices {
        for coordinate in point {
            request.extend(coordinate.to_le_bytes());
        }
    }
    for face in faces {
        for index in face {
            request.extend(index.to_le_bytes());
        }
    }
    request.extend(graph);

    static SAVED: Mutex<SavedMeshes> = Mutex::new(VecDeque::new());
    let key: [u8; 16] = Md5::digest(&request).into();
    if restore && let Some(output) = SAVED.lock().unwrap().iter().find(|entry| entry.0 == key) {
        return Ok(Arc::clone(&output.1));
    }
    let output = Arc::new(run(installation, &request)?);
    if restore && output.mesh.triangles.len() < 250_000 {
        let mut cache = SAVED.lock().unwrap();
        if cache.len() == 8 {
            cache.pop_front();
        }
        cache.push_back((key, Arc::clone(&output)));
    }
    Ok(output)
}

fn run(installation: &Path, request: &[u8]) -> Result<Output> {
    check_cancelled()?;
    let path = std::env::temp_dir().join(format!("anycubic-workshop-{}", uuid::Uuid::new_v4()));
    fs::create_dir(&path)?;
    let directory = Exchange(path);
    let file = |name| directory.0.join(name);
    fs::write(file("request.bin"), request)?;
    let executable = file("workshop_runner.exe");
    fs::write(&executable, RUNNER)?;
    let log_path = file("error.log");
    let windows_dir = installation
        .to_str()
        .ok_or_else(|| invalid("Workshop path must be UTF-8"))?;
    let windows_dir = format!("Z:{}", windows_dir.replace('/', "\\"));
    let mut child = Command::new("wine")
        .arg(executable)
        .current_dir(&directory.0)
        .env("ANYCUBIC_WORKSHOP_WINDOWS_DIR", windows_dir)
        .env("WINEDEBUG", "-all")
        // The runner is a console process. Keep Wine's window driver away
        // from the display that the editor uses for frame presentation.
        .env_remove("DISPLAY")
        .env_remove("WAYLAND_DISPLAY")
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(File::create(&log_path)?)
        .spawn()?;
    let deadline = Instant::now() + Duration::from_secs(180);
    let status = loop {
        match child.try_wait() {
            Ok(Some(status)) => break status,
            Ok(None) if Instant::now() < deadline && !super::live::is_cancelled() => {
                thread::sleep(Duration::from_millis(25));
            }
            result => {
                let _ = child.kill();
                let _ = child.wait();
                check_cancelled()?;
                result?;
                return Err(invalid("original Workshop support process timed out"));
            }
        }
    };
    if !status.success() {
        let mut message = String::new();
        let _ = File::open(log_path)?
            .take(2048)
            .read_to_string(&mut message);
        return Err(invalid(format!(
            "original Workshop support process {status}: {}",
            message.trim()
        )));
    }
    let mut graph_bytes = Vec::new();
    File::open(file("result.json"))?
        .take(64 * 1024 * 1024 + 1)
        .read_to_end(&mut graph_bytes)?;
    if graph_bytes.len() > 64 * 1024 * 1024 {
        return Err(invalid("Workshop output graph exceeds 64 MiB"));
    }
    let mut output: Output = serde_json::from_slice(&graph_bytes)?;
    output.mesh = read_mesh(File::open(file("supports.bin"))?)?;
    let base = read_mesh(File::open(file("base.bin"))?)?;
    output.base_triangle_count = base.triangles.len();
    output.mesh.triangles.extend(base.triangles);
    Ok(output)
}

fn read_mesh(file: File) -> Result<Mesh> {
    let mut bytes = Vec::new();
    file.take(MAX_BYTES as u64 + 1).read_to_end(&mut bytes)?;
    if bytes.len() > MAX_BYTES {
        return Err(invalid("Workshop output mesh exceeds 512 MiB"));
    }
    let mut stream = Cursor::new(bytes.as_slice());
    let mut mesh = empty_mesh();
    while stream.position() < bytes.len() as u64 {
        let vertices = word(&mut stream)? as usize;
        let faces = word(&mut stream)? as usize;
        if vertices + faces > (bytes.len() - stream.position() as usize) / 12
            || faces > MAX_TRIANGLES - mesh.triangles.len()
        {
            return Err(invalid("invalid Workshop mesh part size"));
        }
        let mut vertex_ids = Vec::with_capacity(vertices);
        let mut points = Vec::with_capacity(vertices);
        let mut cells = HashMap::new();
        for _ in 0..vertices {
            let [x, y, z] = [word(&mut stream)?, word(&mut stream)?, word(&mut stream)?]
                .map(|value| f64::from(f32::from_bits(value)));
            if !(x.is_finite() && y.is_finite() && z.is_finite()) {
                return Err(invalid(
                    "non-finite vertex in original Workshop support mesh",
                ));
            }
            vertex_ids.push(weld_vertex(Vec3 { x, y, z }, &mut points, &mut cells));
        }
        let mut sections = HashSet::with_capacity(faces);
        for _ in 0..faces {
            let mut triangle = [0; 3];
            for index in &mut triangle {
                *index = *vertex_ids
                    .get(word(&mut stream)? as usize)
                    .ok_or_else(|| invalid("original Workshop mesh index out of range"))?;
            }
            let mut key = triangle;
            key.sort_unstable();
            if key[0] != key[1] && key[1] != key[2] && sections.insert(key) {
                mesh.triangles
                    .push(Triangle(triangle.map(|index| points[index])));
            }
        }
    }
    Ok(mesh)
}

// The spherical joint emitter repeats its first longitude at the seam.
// Weld within a mesh part before comparing faces, so roundoff in the two
// longitudes cannot leave duplicate faces or open contour segments.
fn weld_vertex(
    point: Vec3,
    points: &mut Vec<Vec3>,
    cells: &mut HashMap<[i64; 3], Vec<usize>>,
) -> usize {
    const EPSILON: f64 = 0.000025;
    let [x, y, z] = [point.x, point.y, point.z].map(|value| (value / EPSILON).floor() as i64);
    for dx in -1..=1 {
        for dy in -1..=1 {
            for dz in -1..=1 {
                if let Some(indices) = cells.get(&[x + dx, y + dy, z + dz])
                    && let Some(&index) = indices.iter().find(|&&index| {
                        (point - points[index]).length_squared() <= EPSILON * EPSILON
                    })
                {
                    return index;
                }
            }
        }
    }
    let index = points.len();
    points.push(point);
    cells.entry([x, y, z]).or_default().push(index);
    index
}

fn word(stream: &mut impl Read) -> Result<u32> {
    let mut word = [0; 4];
    stream.read_exact(&mut word)?;
    Ok(u32::from_le_bytes(word))
}
