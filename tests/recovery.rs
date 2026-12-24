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

#[test]
fn inner_teeth_retain_their_gaps_in_straight_twisted_and_reversing_rings() {
    let count = 17;
    let n = 8 * count;
    for kind in 0..3 {
        let phase = |t: f64| match kind {
            0 => 0.,
            1 => t * 0.25,
            _ => 0.25 * (0.5 - (0.5 - t).abs()),
        };
        let point = |i: usize, j: usize, outer: bool| {
            let t = j as f64 / 12.;
            let a = TAU * (i % n) as f64 / n as f64 + phase(t);
            let r = if outer {
                20.
            } else if matches!(i % 8, 0 | 1 | 7) {
                7.5
            } else {
                10.
            };
            V::new(a.cos() * r, a.sin() * r, t * 10. - 5.)
        };
        let mut faces = Vec::new();
        for j in 0..=12 {
            for i in 0..n {
                let mut quad = |a, b, c, d| faces.extend([[a, b, c], [a, c, d]]);
                if j == 0 || j == 12 {
                    quad(
                        point(i, j, false),
                        point(i, j, true),
                        point(i + 1, j, true),
                        point(i + 1, j, false),
                    );
                }
                if j < 12 {
                    for outer in [true, false] {
                        quad(
                            point(i, j, outer),
                            point(i + 1, j, outer),
                            point(i + 1, j + 1, outer),
                            point(i, j + 1, outer),
                        );
                    }
                }
            }
        }
        let b = compile(&faces);
        assert!(b.report.internal_gear);
        assert_eq!(b.report.teeth, Some(count));
        assert!(b.report.volume_difference_percent.unwrap() < 2.);
        for k in 0..=20 {
            let t = 0.001 + 0.998 * k as f64 / 20.;
            for tooth in 0..count {
                for (offset, expected) in [(0., true), (0.5, false)] {
                    let a = phase(t) + (tooth as f64 + offset) * TAU / count as f64;
                    let p = V::new(8.7 * a.cos(), 8.7 * a.sin(), t * 10. - 5.)
                        * b.report.hu_per_stl_unit;
                    assert_eq!(
                        b.scene
                            .hulls
                            .iter()
                            .any(|h| physics::contains(h, p, 0.00005)),
                        expected
                    );
                }
            }
        }
    }
}

#[test]
fn house_with_open_door_two_rooms_and_a_window() {
    // Orthogonal cells share vertices. Omit internal faces so rooms and
    // openings form a single watertight surface.
    let occupied = |[x, y, z]: [i32; 3]| {
        if !(0..12).contains(&x) || !(0..10).contains(&y) || !(0..8).contains(&z) {
            return false;
        }
        z == 0
            || z == 7
            || x == 0
            || y == 9
            || (x == 11 && !((3..7).contains(&y) && (3..6).contains(&z)))
            || (y == 0 && !((2..5).contains(&x) && z <= 5))
            || (x == 6 && !((3..6).contains(&y) && z <= 5))
    };
    let mut faces = vec![];
    for x in 0..12 {
        for y in 0..10 {
            for z in 0..8 {
                let p = [x, y, z];
                if !occupied(p) {
                    continue;
                }
                for axis in 0..3 {
                    for dir in [-1, 1] {
                        let mut other = p;
                        other[axis] += dir;
                        if occupied(other) {
                            continue;
                        }
                        let mut a = V::new(x as f64, y as f64, z as f64) - V::new(6., 5., 4.);
                        if dir > 0 {
                            a[axis] += 1.;
                        }
                        let b = a + V::AXES[(axis + 1) % 3];
                        let d = a + V::AXES[(axis + 2) % 3];
                        faces.extend([[a, b, b + d - a], [a, b + d - a, d]]);
                    }
                }
            }
        }
    }
    let b = compile(&faces);
    assert_eq!(b.report.method, physics::Method::Rooms);
    assert!(b.report.hulls < 32);
    for x in 0..12 {
        for y in 0..10 {
            for z in 0..8 {
                let p = (V::new(x as f64, y as f64, z as f64) - V::new(5.5, 4.5, 3.5))
                    * b.report.hu_per_stl_unit;
                assert_eq!(
                    b.scene.hulls.iter().any(|h| physics::contains(h, p, 1e-5)),
                    occupied([x, y, z]),
                    "{p}"
                );
            }
        }
    }
}

#[test]
fn open_walls_and_sloping_roof_do_not_fill_the_room() {
    let mut tris = vec![];
    for (x, z, dx, dz) in [
        (-5., 0., 0., 6.),
        (5., 0., 0., 6.),
        (-5., 6., 5., 2.),
        (5., 6., -5., 2.),
        (-5., 0., 10., 0.),
    ] {
        let a = V::new(x, -5., z);
        let b = a + V::new(dx, 0., dz);
        let d = V::Y * 10.;
        tris.extend([[a, b, b + d], [a, b + d, a + d]]);
    }
    let b = compile(&tris);
    assert_eq!(b.report.method, physics::Method::Panels);
    for (p, solid) in [
        (V::ZERO, false),
        (V::X * 5., true),
        (-V::Z * 4., true),
        (V::new(-2.5, 0., 3.), true),
    ] {
        assert_eq!(
            b.scene
                .hulls
                .iter()
                .any(|h| physics::contains(h, p * b.report.hu_per_stl_unit, 1e-5)),
            solid
        );
    }
}
