//! Conservative 3D broad phase. Exact triangle tests remain authoritative.

use super::mesh::{Mesh, Triangle, Vec3};
use std::{cell::RefCell, sync::Arc};

#[derive(Clone, Copy)]
struct Bounds {
    min: [f64; 3],
    max: [f64; 3],
}

impl Bounds {
    fn triangle(triangle: Triangle) -> Self {
        let points = triangle.0.map(|p| [p.x, p.y, p.z]);
        let mut bounds = Self {
            min: std::array::from_fn(|a| points[0][a].min(points[1][a]).min(points[2][a])),
            max: std::array::from_fn(|a| points[0][a].max(points[1][a]).max(points[2][a])),
        };
        // The vertical surface test accepts barycentric coordinates up to
        // 1e-8 outside an edge. Its broad phase must include that same fringe.
        for axis in 0..3 {
            let padding = (bounds.max[axis] - bounds.min[axis]) * 2.0e-8;
            bounds.min[axis] -= padding;
            bounds.max[axis] += padding;
        }
        bounds
    }

    fn union(self, other: Self) -> Self {
        Self {
            min: std::array::from_fn(|a| self.min[a].min(other.min[a])),
            max: std::array::from_fn(|a| self.max[a].max(other.max[a])),
        }
    }

    fn distance_squared(self, point: Vec3) -> f64 {
        [point.x, point.y, point.z].into_iter().enumerate().map(|(axis, value)| {
            let offset = (self.min[axis] - value).max(value - self.max[axis]).max(0.0);
            offset * offset
        }).sum()
    }
}

struct Node {
    bounds: Bounds,
    // Branch: left/right child. Leaf: first triangle offset/count.
    first: usize,
    second: usize,
    leaf: bool,
}

pub(super) struct TriangleIndex<'a> {
    triangles: &'a [Triangle],
    data: Arc<IndexData>,
}

pub(super) struct IndexData {
    indices: Vec<usize>,
    nodes: Vec<Node>,
}
impl IndexData {
    pub fn bytes(&self) -> usize {
        self.indices.capacity() * size_of::<usize>() + self.nodes.capacity() * size_of::<Node>()
    }
}

type ActiveIndex = Option<(usize, usize, Arc<IndexData>)>;
thread_local! { static ACTIVE: RefCell<ActiveIndex> = const { RefCell::new(None) }; }

/// Reuse an immutable BVH within a production support call. Pointer/length
/// identify the borrowed mesh only for this scope; no global pointer cache or
/// retained reference can outlive that mesh. The owner resets `cache` whenever
/// its mesh changes. Unrelated meshes inside the scope build their own index.
pub(super) fn with_cached_index<T>(
    mesh: &Mesh,
    cache: &mut Option<Arc<IndexData>>,
    work: impl FnOnce() -> T,
) -> T {
    struct Reset(ActiveIndex);
    impl Drop for Reset {
        fn drop(&mut self) {
            ACTIVE.with(|s| *s.borrow_mut() = self.0.take());
        }
    }
    let data = cache
        .get_or_insert_with(|| TriangleIndex::build_data(mesh))
        .clone();
    let _guard = Reset(ACTIVE.with(|s| {
        s.replace(Some((
            mesh.triangles.as_ptr() as usize,
            mesh.triangles.len(),
            data,
        )))
    }));
    work()
}

impl<'a> TriangleIndex<'a> {
    pub(super) fn new(mesh: &'a Mesh) -> Self {
        let data = ACTIVE
            .with(|s| {
                s.borrow()
                    .as_ref()
                    .filter(|(ptr, len, _)| {
                        *ptr == mesh.triangles.as_ptr() as usize && *len == mesh.triangles.len()
                    })
                    .map(|(_, _, data)| data.clone())
            })
            .unwrap_or_else(|| Self::build_data(mesh));
        Self {
            triangles: &mesh.triangles,
            data,
        }
    }

    fn build_data(mesh: &Mesh) -> Arc<IndexData> {
        let bounds = mesh
            .triangles
            .iter()
            .copied()
            .map(Bounds::triangle)
            .collect::<Vec<_>>();
        let mut index = IndexData {
            indices: (0..mesh.triangles.len()).collect(),
            nodes: Vec::with_capacity(mesh.triangles.len() / 4),
        };
        if !bounds.is_empty() {
            Self::build(&mut index.nodes, &mut index.indices, 0, &bounds);
        }
        Arc::new(index)
    }

    fn build(
        nodes: &mut Vec<Node>,
        indices: &mut [usize],
        offset: usize,
        bounds: &[Bounds],
    ) -> usize {
        let combined = indices
            .iter()
            .skip(1)
            .fold(bounds[indices[0]], |b, i| b.union(bounds[*i]));
        let id = nodes.len();
        nodes.push(Node {
            bounds: combined,
            first: offset,
            second: indices.len(),
            leaf: true,
        });
        if indices.len() > 12 {
            let axis = (0..3)
                .max_by(|a, b| {
                    (combined.max[*a] - combined.min[*a])
                        .total_cmp(&(combined.max[*b] - combined.min[*b]))
                })
                .unwrap();
            let middle = indices.len() / 2;
            indices.select_nth_unstable_by(middle, |a, b| {
                (bounds[*a].min[axis] + bounds[*a].max[axis])
                    .total_cmp(&(bounds[*b].min[axis] + bounds[*b].max[axis]))
                    .then_with(|| a.cmp(b))
            });
            let (left, right) = indices.split_at_mut(middle);
            let first = Self::build(nodes, left, offset, bounds);
            let second = Self::build(nodes, right, offset + middle, bounds);
            nodes[id].first = first;
            nodes[id].second = second;
            nodes[id].leaf = false;
        }
        id
    }

    /// Expanding each AABB by the capsule radius is conservative: no capsule
    /// hit can be lost, while remote faces in XY *and* Z are skipped together.
    pub(super) fn any_hit(
        &self,
        start: Vec3,
        end: Vec3,
        radius: f64,
        mut exact_hit: impl FnMut(Triangle) -> bool,
    ) -> bool {
        self.any_hit_indexed(start, end, radius, |_, triangle| exact_hit(triangle))
    }

    /// The index identifies the original face even when the BVH visits
    /// leaves in a different order after a rotation or a translation.
    pub(super) fn any_hit_indexed(
        &self,
        start: Vec3,
        end: Vec3,
        radius: f64,
        mut exact_hit: impl FnMut(usize, Triangle) -> bool,
    ) -> bool {
        if self.data.nodes.is_empty() {
            return false;
        }
        let query = SegmentQuery::new(start, end, radius);
        self.visit(0, &query, &mut exact_hit)
    }

    pub(super) fn visit_segment(&self, start: Vec3, end: Vec3, mut visit: impl FnMut(Triangle)) {
        self.any_hit(start, end, 0.0, |triangle| {
            visit(triangle);
            false
        });
    }

    pub(super) fn nearest_triangle(&self, point: Vec3, limit: f64) -> (f64, Option<usize>) {
        let mut best = (limit * limit, None);
        if !self.data.nodes.is_empty() {
            self.nearest(0, point, &mut best);
        }
        (best.0.sqrt(), best.1)
    }

    fn nearest(&self, id: usize, point: Vec3, best: &mut (f64, Option<usize>)) {
        let distance = |id: usize| self.data.nodes[id].bounds.distance_squared(point);
        let node = &self.data.nodes[id];
        if distance(id) > best.0 {
            return;
        }
        if node.leaf {
            for &index in &self.data.indices[node.first..node.first + node.second] {
                let value = super::support::point_triangle_distance_squared(point, self.triangles[index]);
                if value < best.0 {
                    *best = (value, Some(index));
                }
            }
        } else {
            let [first, second] = if distance(node.first) <= distance(node.second) {
                [node.first, node.second]
            } else {
                [node.second, node.first]
            };
            self.nearest(first, point, best);
            self.nearest(second, point, best);
        }
    }

    fn visit(
        &self,
        id: usize,
        query: &SegmentQuery,
        exact_hit: &mut impl FnMut(usize, Triangle) -> bool,
    ) -> bool {
        let node = &self.data.nodes[id];
        if !query.intersects(node.bounds) {
            return false;
        }
        if node.leaf {
            self.data.indices[node.first..node.first + node.second]
                .iter()
                .any(|i| exact_hit(*i, self.triangles[*i]))
        } else {
            self.visit(node.first, query, exact_hit) || self.visit(node.second, query, exact_hit)
        }
    }
}

struct SegmentQuery {
    origin: [f64; 3],
    inverse: [f64; 3],
    parallel: [bool; 3],
    radius: f64,
}

impl SegmentQuery {
    fn new(start: Vec3, end: Vec3, radius: f64) -> Self {
        let delta = [end.x - start.x, end.y - start.y, end.z - start.z];
        Self {
            origin: [start.x, start.y, start.z],
            inverse: delta.map(|v| if v == 0.0 { 0.0 } else { 1.0 / v }),
            parallel: delta.map(|v| v == 0.0),
            radius: radius.max(0.0) + 1.0e-9,
        }
    }

    fn intersects(&self, bounds: Bounds) -> bool {
        let mut near: f64 = 0.0;
        let mut far: f64 = 1.0;
        for axis in 0..3 {
            let low = bounds.min[axis] - self.radius - self.origin[axis];
            let high = bounds.max[axis] + self.radius - self.origin[axis];
            if self.parallel[axis] {
                if low > 0.0 || high < 0.0 {
                    return false;
                }
            } else {
                let first = low * self.inverse[axis];
                let second = high * self.inverse[axis];
                near = near.max(first.min(second));
                far = far.min(first.max(second));
                if near > far {
                    return false;
                }
            }
        }
        true
    }
}
