use glam::{DMat3, DVec3 as V};
use stl_mdl::{
    mesh::Input,
    physics::{self, Method},
    stl,
};

const A: &[u8] = include_bytes!("../examples/gear_16.stl");
const B: &[u8] = include_bytes!("../examples/gear_24.stl");

fn check_gear(mut input: Input, teeth: usize) {
    assert_eq!(input.topology.boundary, 0);
    assert_eq!(input.topology.parts.len(), 1);
    let col = physics::build(&mut input).unwrap();
    let g = col.gear.as_ref().expect("gear detected");
    let volume: f64 = col.hulls.iter().map(physics::volume).sum();
    println!(
        "{teeth} teeth => {} pieces, {} pts, deviation {}%, tol {}",
        col.hulls.len(),
        col.hulls.iter().map(|h| h.vertices.len()).sum::<usize>(),
        100. * (volume / input.mesh.volume() - 1.).abs(),
        col.tolerance
    );
    assert_eq!(col.method, Method::Profile);
    assert_eq!(g.teeth, teeth);
    assert_eq!(col.probes.len(), 6 * teeth + 13);
    assert!((volume / input.mesh.volume() - 1.).abs() < 0.01);
    for h in &col.hulls {
        physics::verify_hull(h).unwrap();
    }
    for test in &col.probes {
        assert_eq!(
            test.solid,
            col.hulls
                .iter()
                .any(|h| physics::contains(h, test.point, 1e-5))
        );
    }
}

#[test]
fn involute_pair() {
    check_gear(stl::parse(A).unwrap(), 16);
    check_gear(stl::parse(B).unwrap(), 24);
}

#[test]
fn tilt_offset_and_reversed_winding() {
    let mesh = stl::parse(A).unwrap().mesh;
    let rotation = DMat3::from_rotation_x(0.8) * DMat3::from_rotation_y(0.45);
    let tris = mesh
        .faces
        .iter()
        .enumerate()
        .map(|(i, &f)| {
            let mut tri = mesh
                .tri(f)
                .map(|p| rotation * (p * 0.003) + V::new(1.3, -4.2, 45.));
            if i % 7 == 0 {
                tri.swap(0, 2);
            }
            tri
        })
        .collect();
    let input = Input::from_triangles(tris).unwrap();
    assert!(input.topology.repaired > 0);
    check_gear(input, 16);
}

#[test]
fn ambiguous_solid_header_and_invalid_files() {
    let mut b = A.to_vec();
    b[..5].copy_from_slice(b"solid");
    assert!(stl::parse(&b).is_ok());
    b.truncate(b.len() - 80);
    assert!(stl::parse(&b).is_err());
    assert!(stl::parse(&[]).is_err());
    assert!(stl::parse(b"solid x\nfacet normal 0 0 0\nouter loop\nvertex 0 1 0\nendloop").is_err());
    let mut b = A.to_vec();
    b[96..100].copy_from_slice(&f32::NAN.to_le_bytes());
    assert!(stl::parse(&b).is_err());
}

#[test]
fn studio_v48() {
    let mut input = stl::parse(A).unwrap();
    let col = physics::build(&mut input).unwrap();
    let out = stl_mdl::source::compile("gear_16", &input.mesh, &col, "metal", 42.).unwrap();
    assert_eq!(out.scene.hulls.len(), col.hulls.len());
    assert_eq!(out.scene.triangles.len(), input.mesh.faces.len());
    assert!(out.mdl.windows(9).any(|s| s == b"prop_data"));
}
