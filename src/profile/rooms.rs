//! Exact partition for buildings made from perpendicular walls and slabs.
//! Scan between *face* planes so a thin partition costs no more than a
//! thick one. Pairing crossings keeps rooms, shafts and nested voids empty.
use super::{prism, slice};
use crate::{
    gear::Probe,
    mesh::Mesh,
    physics::{Collision, MAX_HULLS, Method, volume},
    polygon::edges,
};
use glam::{DVec2 as P, DVec3 as V};

#[derive(Clone, Copy)]
struct Block {
    lo: V,
    hi: V,
}

fn levels(mut values: Vec<f64>) -> Vec<f64> {
    values.sort_unstable_by(f64::total_cmp);
    values.dedup_by(|a, b| (*a - *b).abs() < 0.000025);
    values
}

// Merge only across a complete matching face. In particular never bridge
// a missing strip above/below a door or between neighbouring windows.
fn merge(parts: &mut Vec<Block>, axis: usize) {
    let a = (axis + 1) % 3;
    let b = (axis + 2) % 3;
    let key =
        |p: &Block| [p.lo[a], p.lo[b], p.hi[a], p.hi[b]].map(|x| (x * 100_000.).round() as i64);
    parts.sort_unstable_by(|p, q| key(p).cmp(&key(q)).then(p.lo[axis].total_cmp(&q.lo[axis])));
    parts.dedup_by(|next, prev| {
        if key(prev) == key(next) && (prev.hi[axis] - next.lo[axis]).abs() < 0.000025 {
            prev.hi[axis] = next.hi[axis];
            true
        } else {
            false
        }
    });
}

pub(crate) fn build(mesh: &Mesh) -> Option<Collision> {
    let mut heights = Vec::new();
    for &f in &mesh.faces {
        let n = mesh.normal(f).abs();
        if n.max_element() < 1. - 1e-12 {
            return None;
        }
        if n.z > 0.99 {
            heights.push(mesh.tri(f)[0].z);
        }
    }
    let heights = levels(heights);
    if heights.len() < 2 || heights.len() * mesh.faces.len() > 12_000_000 {
        return None;
    }
    let mut blocks = Vec::new();
    let mut probes = Vec::new();
    let mut work = 16_000_000usize;
    for z in heights.windows(2) {
        let mid = z[0] + (z[1] - z[0]) * 0.483127;
        let loops = slice(&mesh.points, mesh, mid)?;
        let sides: Vec<_> = loops
            .iter()
            .flat_map(|l| edges(l))
            .filter(|(a, b)| (a.y - b.y).abs() > 0.000025)
            .collect();
        if sides.iter().any(|(a, b)| (a.x - b.x).abs() > 0.000025) {
            return None;
        }
        let rows = levels(sides.iter().flat_map(|(a, b)| [a.y, b.y]).collect());
        work = work.checked_sub(rows.len() * sides.len())?;
        let mut layer = Vec::new();
        for y in rows.windows(2) {
            let cy = (y[0] + y[1]) * 0.5;
            let mut xs: Vec<_> = sides
                .iter()
                .filter(|(a, b)| (a.y > cy) != (b.y > cy))
                .map(|(a, b)| (a.x + b.x) * 0.5)
                .collect();
            xs.sort_unstable_by(f64::total_cmp);
            if xs.len() % 2 != 0 {
                return None;
            }
            for (i, x) in xs.windows(2).enumerate() {
                if x[1] - x[0] < 0.000025 {
                    continue;
                }
                if probes.len() >= 65536 {
                    return None;
                }
                probes.push(Probe {
                    point: V::new((x[0] + x[1]) * 0.5, cy, mid),
                    solid: i % 2 == 0,
                });
                if i % 2 == 0 {
                    layer.push(Block {
                        lo: V::new(x[0], y[0], z[0]),
                        hi: V::new(x[1], y[1], z[1]),
                    });
                }
            }
        }
        merge(&mut layer, 1);
        blocks.extend(layer);
    }
    merge(&mut blocks, 2);
    if blocks.is_empty() || blocks.len() > MAX_HULLS {
        return None;
    }
    let hulls: Vec<_> = blocks
        .iter()
        .map(|&Block { lo, hi }| {
            let corners = [
                lo.truncate(),
                P::new(hi.x, lo.y),
                hi.truncate(),
                P::new(lo.x, hi.y),
            ];
            prism(&corners, lo.z, hi.z, &|p| p)
        })
        .collect();
    let total: f64 = hulls.iter().map(volume).sum();
    if (total / mesh.volume() - 1.).abs() > 0.0001 {
        return None;
    }
    Some(Collision {
        hulls,
        method: Method::Rooms,
        layers: heights.len() - 1,
        tolerance: 0.,
        gear: None,
        probes,
    })
}

/// Archviz exports often use two triangles per wall with no thickness or
/// shared volume. Partition each plane independently so the space between
/// facades never becomes a convex solid. Leave curved scans to surface fit.
pub(crate) fn panels(mesh: &Mesh) -> Option<Collision> {
    use std::collections::{BTreeMap, HashMap};
    let mut groups = BTreeMap::new();
    if mesh.faces.len() > 50000 {
        return None;
    }
    for &f in &mesh.faces {
        let mut n = mesh.normal(f);
        if n[n.abs().max_position()] < 0. {
            n = -n;
        }
        let d = n.dot(mesh.tri(f)[0]);
        let key = (n.extend(d) * 10000.).round().as_ivec4().to_array();
        groups.entry(key).or_insert((n, d, Vec::new())).2.push(f);
        if groups.len() > 512 {
            return None;
        }
    }
    if groups.len() * 2 > mesh.faces.len() {
        return None;
    }
    let mut hulls = vec![];
    let mut probes = vec![];
    let thickness = 0.05;
    for (n, d, faces) in groups.into_values() {
        let basis = super::frame(n);
        let mut points = vec![];
        let mut ids = HashMap::new();
        let mut index = vec![];
        for f in faces {
            let [a, b, c] = mesh.tri(f);
            probes.push(Probe {
                point: (a + b + c) / 3.,
                solid: true,
            });
            for i in f {
                index.push(*ids.entry(i).or_insert_with(|| {
                    points.push((basis.transpose() * mesh.points[i as usize]).truncate());
                    points.len() - 1
                }));
            }
        }
        for poly in crate::polygon::merge(&points, &index) {
            hulls.push(prism(&poly, d - thickness, d + thickness, &|p| basis * p));
            if hulls.len() > MAX_HULLS {
                return None;
            }
        }
    }
    Some(Collision {
        hulls,
        method: Method::Panels,
        layers: 0,
        tolerance: thickness,
        gear: None,
        probes,
    })
}
