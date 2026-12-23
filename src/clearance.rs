//! Independent space checks. A small hole may contribute almost nothing
//! to total volume, even though completely sealing it breaks a mechanism.
use crate::{gear::Probe, mesh::Mesh, physics};
use anyhow::Result;
use glam::DVec3 as V;
use mdlc::phy::PhyHull;
use parry3d::{
    query::{Ray, RayCast},
    shape::TriMesh,
};

#[derive(Clone, Copy)]
struct Gap {
    start: V,
    direction: V,
    width: f64,
    wall: f64,
}

#[derive(Default)]
pub struct Clearances(Vec<Gap>);

impl Clearances {
    pub fn from_mesh(mesh: &Mesh) -> Result<Self> {
        let surface = TriMesh::new(
            mesh.points.iter().map(|p| p.as_vec3()).collect(),
            mesh.faces.clone(),
        )?;
        let mut gaps = Vec::new();
        // Shoot from the material side out into air. On a wall of a bore
        // this finds the opposite wall. On an outer face it normally misses.
        // Never launch exactly on a surface or from a vertex shared by faces.
        let skip = mesh.faces.len().div_ceil(12288);
        for &face in mesh.faces.iter().step_by(skip) {
            let t = mesh.tri(face);
            // Do not aim at the matching diagonal on the opposite wall
            // of a triangulated cylindrical bore.
            let start = t[0] * 0.317 + t[1] * 0.292 + t[2] * 0.391;
            let direction = mesh.normal(face);
            let ray = Ray::new((start + direction * 0.0004).as_vec3(), direction.as_vec3());
            let Some(hit) = surface.cast_local_ray_and_get_normal(&ray, 180., false) else {
                continue;
            };
            // A gap ends on a surface facing back into it. If the ray
            // grazed an edge or missed a seam, reject the far exit face.
            if mesh
                .normal(mesh.faces[hit.subshape as usize])
                .dot(direction)
                >= -1e-4
            {
                continue;
            }
            let width = hit.time_of_impact as f64 + 0.0004;
            if width > 0.005 && width.is_finite() {
                // Measure the solid side as well. A missing wall would
                // otherwise pass every empty-space probe.
                let inward = Ray::new((start - direction * 0.0004).as_vec3(), -direction.as_vec3());
                let wall = surface
                    .cast_local_ray(&inward, 180., false)
                    .map_or(0., |t| t as f64 + 0.0004);
                gaps.push(Gap {
                    wall,
                    start,
                    direction,
                    width,
                });
            }
        }
        gaps.sort_by(|a, b| a.width.total_cmp(&b.width));
        Ok(Self(gaps))
    }

    /// Low percentile filters out isolated bevels and sliver triangles.
    pub fn typical_narrow_width(&self) -> Option<f64> {
        (self.0.len() >= 4).then(|| self.0[self.0.len() / 30].width)
    }

    pub fn samples(&self, tol: f64) -> Vec<Probe> {
        let mut result = Vec::new();
        for g in &self.0 {
            let margin = (tol * 1.5 / g.width).clamp(0.15, 0.44);
            for t in [margin, 0.50, 1. - margin] {
                result.push(Probe {
                    point: g.start + g.direction * (g.width * t),
                    solid: false,
                });
            }
        }
        result
    }

    /// Check both sides close to the actual facets, independent of the
    /// size of the void. Avoid crossing through a thin wall or a nearby
    /// opposing face when the local clearance is less than the offset.
    pub fn walls(&self, offset: f64) -> Vec<Probe> {
        let mut probes = Vec::new();
        for g in &self.0 {
            if g.width > 2. * offset {
                probes.push(Probe {
                    point: g.start + g.direction * offset,
                    solid: false,
                });
            }
            if g.wall > 2. * offset {
                probes.push(Probe {
                    point: g.start - g.direction * offset,
                    solid: true,
                });
            }
        }
        probes
    }

    pub fn misses(&self, hulls: &[PhyHull], tol: f64) -> usize {
        let query = physics::Query::new(hulls);
        self.samples(tol)
            .into_iter()
            .filter(|p| query.hit(p.point, 0.00002))
            .count()
    }
}
