//! End-to-end cases built from synthetic geometry. Check the decoded files,
//! including the visual bore and the topology after the SMD/IVP round trip.
use glam::DVec3 as V;
use std::f64::consts::{PI, TAU};
use stl_mdl::{Settings, convert, mesh::Mesh, output::Bundle, physics, source, stl};

fn compile(tris: &[[V; 3]]) -> Bundle {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("test.stl");
    let mut bytes = vec![0; 80];
    bytes.extend((tris.len() as u32).to_le_bytes());
    for tri in tris {
        bytes.extend([0; 12]);
        for v in tri {
            bytes.extend(
                v.as_vec3()
                    .to_array()
                    .into_iter()
                    .flat_map(f32::to_le_bytes),
            );
        }
        bytes.extend([0; 2]);
    }
    std::fs::write(&path, bytes).unwrap();
    convert(&path, Settings::default(), |_| {}).unwrap()
}

#[test]
fn overlapping_shaft_disks_leave_a_visible_and_physical_bore() {
    let mesh = stl::parse(include_bytes!("../examples/helix.stl"))
        .unwrap()
        .mesh;
    let end = mesh.size().z * 0.5;
    let mut tris = Vec::new();
    for &face in &mesh.faces {
        let t = mesh.tri(face);
        if t.iter().all(|p| p.z == t[0].z) {
            continue;
        }
        tris.push(t);
        for i in 0..3 {
            let (a, b) = (t[i], t[(i + 1) % 3]);
            if (a.z.abs() - end).abs() < 1e-6 && a.z == b.z {
                // Both the hub and the shaft were capped independently.
                tris.push([b, a, V::Z * a.z]);
            }
        }
    }
    let b = compile(&tris);
    assert_eq!(b.report.teeth, Some(20));
    assert_eq!(b.report.internal_shells, 0);
    assert!(
        !b.scene
            .hulls
            .iter()
            .any(|h| physics::contains(h, V::ZERO, 1e-5))
    );
    for &face in &b.scene.triangles {
        let [a, d, c] = face.map(|i| b.scene.positions[i as usize].truncate());
        let cross = [a.perp_dot(d), d.perp_dot(c), c.perp_dot(a)];
        assert!(cross.iter().any(|&v| v < 0.) && cross.iter().any(|&v| v > 0.));
    }
}

#[test]
fn collinear_render_strip_is_retriangulated() {
    let mesh = Mesh {
        points: vec![-V::X, V::X, V::ZERO, V::Y],
        faces: vec![[0, 1, 2], [1, 0, 3]],
    };
    let mut input = stl::parse(include_bytes!("fixtures/sphere.stl")).unwrap();
    let col = physics::build(&mut input).unwrap();
    let scene = source::compile("strip", &mesh, &col, "plastic", 1.)
        .unwrap()
        .scene;
    assert_eq!(scene.triangles.len(), 2);
    for f in scene.triangles {
        let [a, b, c] = f.map(|i| scene.positions[i as usize]);
        assert!(((b - a).cross(c - a).length() - 1.).abs() < 1e-5);
    }
    assert!(scene.normals.iter().all(|n| n.length() > 0.99));
}

#[test]
fn concave_fruit_and_open_scan_both_produce_valid_phy() {
    let point = |i: usize, j: usize| {
        let a = TAU * (i % 36) as f64 / 36.;
        let t = PI * (j as f64 / 25. - 0.5);
        let r = t.cos() * (1. + 0.12 * t.sin() + 0.032 * (5. * a).cos());
        let d = if t > 0. { 0.32 } else { -0.2 };
        let z = t.sin() - d * (-(r * 4.5).powi(2)).exp() + 0.65 * (-(r * 17.).powi(2)).exp();
        V::new(r * a.cos(), r * a.sin(), z)
    };
    let mut tris = Vec::new();
    for j in 0..25 {
        for i in 0..36 {
            if j != 0 {
                tris.push([point(i, j), point(i + 1, j), point(i, j + 1)]);
            }
            if j != 24 {
                tris.push([point(i + 1, j), point(i + 1, j + 1), point(i, j + 1)]);
            }
        }
    }
    for open in [false, true] {
        if open {
            tris = tris
                .into_iter()
                .enumerate()
                .filter(|(i, _)| i % 101 != 0)
                .map(|(_, f)| f)
                .collect();
        }
        let b = compile(&tris);
        assert!(b.scene.hulls.len() > 1);
        assert!(
            b.scene
                .hulls
                .iter()
                .all(|h| physics::verify_hull(h).is_ok())
        );
        assert!(
            b.scene
                .hulls
                .iter()
                .any(|h| physics::contains(h, V::ZERO, 1e-4))
        );
        if !open {
            assert!(b.report.verified_probes > 0);
            assert!(b.report.volume_difference_percent.unwrap() < 5.);
        }
    }
}
