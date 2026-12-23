//! Mesh processing is done in a 100-unit box using f64. This keeps tolerances
//! independent of an STL author's choice of metres, inches or millimetres.
use anyhow::{Result, bail, ensure};
use glam::DVec3 as V;
use std::collections::HashMap;
use std::ops::Range;

pub type Face = [u32; 3];

#[derive(Default, Debug, Clone)]
pub struct Mesh {
    pub points: Vec<V>,
    pub faces: Vec<Face>,
}

#[derive(Default, Debug, Clone)]
pub struct Topology {
    pub parts: Vec<Range<usize>>,
    pub discarded: usize,
    pub repaired: usize,
    pub boundary: usize,
    pub non_manifold: usize,
    pub cavities: usize,
}

pub struct Input {
    pub mesh: Mesh,
    pub topology: Topology,
    pub source_span: f64,
    pub source_tris: usize,
}

pub fn bounds(iter: impl IntoIterator<Item = V>) -> (V, V) {
    iter.into_iter()
        .fold((V::INFINITY, V::NEG_INFINITY), |(lo, hi), p| {
            (lo.min(p), hi.max(p))
        })
}

pub fn signed_volume(t: [V; 3]) -> f64 {
    t[0].dot(t[1].cross(t[2])) / 6.0
}

impl Mesh {
    pub fn tri(&self, face: Face) -> [V; 3] {
        face.map(|i| self.points[i as usize])
    }

    pub fn size(&self) -> V {
        let (lo, hi) = bounds(self.points.iter().copied());
        hi - lo
    }

    pub fn volume(&self) -> f64 {
        self.faces
            .iter()
            .map(|&f| signed_volume(self.tri(f)))
            .sum::<f64>()
            .abs()
    }

    pub fn piece(&self, faces: &[Face]) -> Mesh {
        let mut points = Vec::new();
        let mut ids = HashMap::new();
        let faces = faces
            .iter()
            .map(|f| {
                f.map(|i| {
                    *ids.entry(i).or_insert_with(|| {
                        points.push(self.points[i as usize]);
                        (points.len() - 1) as u32
                    })
                })
            })
            .collect();
        Mesh { points, faces }
    }

    pub fn normal(&self, face: Face) -> V {
        let [a, b, c] = self.tri(face);
        (b - a).cross(c - a).normalize_or_zero()
    }

    /// Shells inside another closed shell bound voids. Determine nesting
    /// with a solid-angle winding test on one face centroid, not the box
    /// centre (which may itself lie in a hole of a nonconvex part).
    fn orient_shells(&mut self, top: &mut Topology, changes: &[usize]) -> Result<()> {
        ensure!(
            top.parts.len() <= 1024,
            "В STL больше 1024 отдельных оболочек. Разделите сборку."
        );
        let boxes: Vec<_> = top
            .parts
            .iter()
            .map(|r| bounds(self.faces[r.clone()].iter().flat_map(|&f| self.tri(f))))
            .collect();
        for (i, r) in top.parts.iter().enumerate() {
            let tri = self.tri(self.faces[r.start]);
            let p = (tri[0] + tri[1] + tri[2]) / 3.;
            let mut inside = false;
            for (j, other) in top.parts.iter().enumerate() {
                if i == j
                    || boxes[i].0.cmplt(boxes[j].0).any()
                    || boxes[i].1.cmpgt(boxes[j].1).any()
                {
                    continue;
                }
                let angle: f64 = self.faces[other.clone()]
                    .iter()
                    .map(|&face| {
                        let [a, b, c] = self.tri(face).map(|v| v - p);
                        let det = a.dot(b.cross(c));
                        let denominator = a.length() * b.length() * c.length()
                            + a.dot(b) * c.length()
                            + b.dot(c) * a.length()
                            + c.dot(a) * b.length();
                        2. * det.atan2(denominator)
                    })
                    .sum();
                if angle.abs() > std::f64::consts::TAU {
                    inside = !inside;
                }
            }
            if inside {
                for f in &mut self.faces[r.clone()] {
                    f.swap(0, 1);
                }
                top.repaired = top.repaired - changes[i] + (r.len() - changes[i]);
                top.cavities += 1;
            }
        }
        Ok(())
    }

    /// Keep a face's winding consistent with its neighbours, ignoring the
    /// notoriously unreliable normal fields in both encodings of STL.
    pub(crate) fn orient(&mut self, top: &mut Topology) -> Result<()> {
        const NONE: u32 = u32::MAX;
        let mut edges = Vec::with_capacity(self.faces.len() * 3);
        for (i, f) in self.faces.iter().enumerate() {
            for j in 0..3 {
                let (a, b) = (f[j], f[(j + 1) % 3]);
                let key = (a.min(b) as u64) << 32 | a.max(b) as u64;
                let id = (i * 3 + j) as u32;
                edges.push((key, id * 2 + u32::from(a > b)));
            }
        }
        edges.sort_unstable();
        let mut adj = vec![[NONE; 3]; self.faces.len()];
        for e in edges.chunk_by(|a, b| a.0 == b.0) {
            match e {
                [(_, a), (_, b)] => {
                    let flip = 1 - ((a ^ b) & 1);
                    adj[(a / 6) as usize][(a / 2 % 3) as usize] = (b / 6) * 2 + flip;
                    adj[(b / 6) as usize][(b / 2 % 3) as usize] = (a / 6) * 2 + flip;
                }
                [_] => top.boundary += 1,
                _ => top.non_manifold += 1,
            }
        }
        drop(edges);
        let mut flip = vec![None; self.faces.len()];
        let mut output = Vec::with_capacity(self.faces.len());
        let mut changes = Vec::new();
        let mut stack = Vec::new();
        for start in 0..self.faces.len() {
            if flip[start].is_some() {
                continue;
            }
            let first = output.len();
            stack.push(start);
            flip[start] = Some(false);
            let mut vol = 0.0;
            let mut changed = 0;
            while let Some(i) = stack.pop() {
                let reversed = flip[i].unwrap();
                let mut f = self.faces[i];
                if reversed {
                    f.swap(0, 1);
                    changed += 1;
                }
                vol += signed_volume(self.tri(f));
                output.push(f);
                for link in adj[i] {
                    if link == NONE {
                        continue;
                    }
                    let n = (link / 2) as usize;
                    let want = reversed ^ (link % 2 != 0);
                    match flip[n] {
                        None => {
                            flip[n] = Some(want);
                            stack.push(n);
                        }
                        Some(actual) if actual != want => top.non_manifold += 1,
                        _ => {}
                    }
                }
            }
            if vol < 0.0 {
                for f in &mut output[first..] {
                    f.swap(0, 1);
                }
                changed = output.len() - first - changed;
            }
            top.repaired += changed;
            changes.push(changed);
            top.parts.push(first..output.len());
        }
        self.faces = output;
        if top.parts.len() > 1 && top.boundary == 0 && top.non_manifold == 0 {
            self.orient_shells(top, &changes)?;
        }
        ensure!(
            !self.faces.is_empty(),
            "В файле нет треугольников ненулевой площади."
        );
        Ok(())
    }
}

impl Input {
    pub fn from_triangles(tris: Vec<[V; 3]>) -> Result<Self> {
        ensure!(!tris.is_empty(), "STL не содержит граней.");
        let source_tris = tris.len();
        let (lo, hi) = bounds(tris.iter().flatten().copied());
        let source_span = (hi - lo).max_element();
        ensure!(
            source_span.is_finite() && source_span > 1e-20 && source_span < 1e30,
            "Не удалось определить размер модели. Проверьте координаты вершин."
        );
        let mid = (hi + lo) / 2.;
        let mut mesh = Mesh::default();
        let mut topology = Topology::default();
        let mut weld = HashMap::new();
        let mut seen = std::collections::HashSet::new();
        for tri in tris {
            ensure!(
                tri.iter().all(|v| v.is_finite()),
                "STL содержит NaN или бесконечные координаты."
            );
            let tri = tri.map(|v| (v - mid) * (100. / source_span));
            let f = tri.map(|v| {
                let key = (v * 100_000.).round().as_ivec3();
                *weld.entry(key).or_insert_with(|| {
                    mesh.points.push(v);
                    (mesh.points.len() - 1) as u32
                })
            });
            let [a, b, c] = mesh.tri(f);
            let mut key = f;
            key.sort_unstable();
            if (b - a).cross(c - a).length_squared() <= 1e-18 || !seen.insert(key) {
                topology.discarded += 1;
            } else {
                mesh.faces.push(f);
            }
        }
        drop((weld, seen));
        if topology.discarded > 0 {
            mesh = mesh.piece(&mesh.faces);
        }
        mesh.orient(&mut topology)?;
        if mesh.size().min_element() < 0.0001 {
            bail!("У модели нет толщины. Задайте объём в CAD и повторите экспорт в STL.");
        }
        Ok(Self {
            mesh,
            topology,
            source_span,
            source_tris,
        })
    }
}
