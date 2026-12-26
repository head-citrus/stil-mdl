//! Inspect only the just-compiled single-body v48 assets. The preview
//! always shows the actual VVD/VTX data and the reachable IVP leaves.
use crate::physics::{self, Collision, MAX_HULLS};
use anyhow::{Context, Result, ensure};
use glam::Vec3;
use mdlc::phy::PhyHull;
use std::collections::{HashMap, HashSet};

#[derive(Debug)]
pub struct Scene {
    pub positions: Vec<Vec3>,
    pub normals: Vec<Vec3>,
    pub triangles: Vec<[u32; 3]>,
    pub hulls: Vec<PhyHull>,
}

pub(crate) fn word(b: &[u8], o: usize) -> Result<u32> {
    Ok(u32::from_le_bytes(
        b.get(o..o + 4)
            .context("Неверное смещение в модели")?
            .try_into()?,
    ))
}
fn short(b: &[u8], o: usize) -> Result<usize> {
    Ok(u16::from_le_bytes(b.get(o..o + 2).context("Обрезанный индекс")?.try_into()?) as usize)
}
fn vec3(b: &[u8], o: usize) -> Result<Vec3> {
    Ok(Vec3::new(
        f32::from_bits(word(b, o)?),
        f32::from_bits(word(b, o + 4)?),
        f32::from_bits(word(b, o + 8)?),
    ))
}

fn read_phy(data: &[u8]) -> Result<Vec<PhyHull>> {
    ensure!(
        word(data, 0)? == 16
            && word(data, 8)? == 1
            && data.get(20..24) == Some(b"VPHY")
            && data.get(92..96) == Some(b"IVPS"),
        "Некорректный заголовок физики."
    );
    // phyheader_t (16) + VPHY wrapper (32) + IVP_Compact_Surface.
    let surf = &data[48..];
    let root = word(surf, 32)? as usize;
    let inertia = vec3(surf, 12)?;
    ensure!(
        vec3(surf, 0)?.is_finite() && inertia.is_finite() && inertia.min_element() > 0.0,
        "Некорректный центр масс или момент инерции."
    );
    let mut todo = vec![root];
    let mut seen = HashSet::new();
    let mut hulls = Vec::new();
    while let Some(node) = todo.pop() {
        ensure!(
            seen.insert(node) && seen.len() < 2 * MAX_HULLS,
            "Ошибка дерева коллизии."
        );
        let right = word(surf, node)? as usize;
        if right > 0 {
            todo.push(node + right);
            todo.push(node + 28);
            continue;
        }
        let ledge = node
            .checked_add_signed(word(surf, node + 4)? as i32 as isize)
            .context("Неверный адрес части PHY")?;
        let pool = ledge + word(surf, ledge)? as usize;
        let size = short(surf, ledge + 12)?;
        ensure!(
            ledge >= 48 && ledge + 16 + 16 * size <= pool && pool < root,
            "Повреждённая таблица вершин PHY."
        );
        let mut h = PhyHull {
            vertices: vec![],
            faces: vec![],
        };
        let mut map = HashMap::new();
        for i in 0..size {
            let at = ledge + 16 + 16 * i;
            let mut tri = [0; 3];
            for (j, id) in tri.iter_mut().enumerate() {
                let n = short(surf, at + 4 + 4 * j)?;
                ensure!(pool + 16 * n + 16 <= root, "Индекс за границей части PHY.");
                let p = vec3(surf, pool + n * 16)?;
                // Engine-space inches from IVP metres.
                let v = Vec3::new(p.x, p.z, -p.y) / 0.0254;
                *id = *map.entry(n).or_insert_with(|| {
                    h.vertices.push(v.to_array());
                    (h.vertices.len() - 1) as u32
                });
            }
            h.faces.push(tri);
        }
        physics::verify_hull(&h)?;
        hulls.push(h);
    }
    Ok(hulls)
}

pub(crate) fn read_vtx(b: &[u8], count: usize) -> Result<Vec<[u32; 3]>> {
    ensure!(
        word(b, 0)? == 7 && word(b, 20)? == 1 && word(b, 28)? == 1,
        "Неверная версия или структура VTX."
    );
    let mut ptr = word(b, 32)? as usize;
    // One bodypart, one model, one LOD, one material, one strip group.
    for _ in 0..4 {
        ensure!(word(b, ptr)? == 1, "Неожиданная структура VTX.");
        ptr += word(b, ptr + 4)? as usize;
    }
    let nv = word(b, ptr)? as usize;
    let verts = ptr + word(b, ptr + 4)? as usize;
    let ni = word(b, ptr + 8)? as usize;
    let idx = ptr + word(b, ptr + 12)? as usize;
    ensure!(
        nv <= 65535 && ni.is_multiple_of(3) && idx + 2 * ni <= b.len(),
        "Неверное число индексов VTX."
    );
    let mut faces = Vec::with_capacity(ni / 3);
    for i in 0..ni / 3 {
        let mut tri = [0u32; 3];
        for (k, v) in tri.iter_mut().enumerate() {
            let slot = short(b, idx + i * 6 + k * 2)?;
            ensure!(slot < nv, "Индекс за пределами VTX.");
            let id = short(b, verts + 9 * slot + 4)?;
            ensure!(id < count, "Индекс за пределами VVD.");
            *v = id as u32;
        }
        tri.swap(1, 2); // Source draw order is clockwise.
        faces.push(tri);
    }
    Ok(faces)
}

pub fn check(
    mdl: &[u8],
    vvd: &[u8],
    vtx: &[u8],
    phy: &[u8],
    collision: &Collision,
    mass: f32,
    num_tris: usize,
) -> Result<Scene> {
    ensure!(
        mdl.starts_with(b"IDST") && word(mdl, 4)? == 48 && word(mdl, 76)? as usize == mdl.len(),
        "Ожидался файл IDST v48."
    );
    ensure!(
        word(mdl, 156)? == 1 && word(mdl, 188)? != 0 && word(mdl, 204)? == 1,
        "В модели нет кости, материала или idle."
    );
    ensure!(
        f32::from_bits(word(mdl, 328)?) == mass,
        "Масса MDL не совпадает с PHY."
    );
    let token = word(mdl, 8)?;
    ensure!(
        word(vvd, 8)? == token && word(vtx, 16)? == token && word(phy, 12)? == token,
        "Контрольные суммы комплекта не совпадают."
    );
    let decoded = mdlc::vvd::Vvd::parse(vvd)?;
    let positions: Vec<_> = decoded
        .vertices
        .iter()
        .map(|v| Vec3::from_array(v.position))
        .collect();
    let normals: Vec<_> = decoded
        .vertices
        .iter()
        .map(|v| Vec3::from_array(v.normal))
        .collect();
    let triangles = read_vtx(vtx, positions.len())?;
    ensure!(
        triangles.len() == num_tris,
        "В VTX {} треугольников, ожидалось {num_tris}.",
        triangles.len()
    );
    ensure!(
        triangles.iter().all(|&t| {
            let [a, b, c] = t.map(|v| positions[v as usize]);
            (b - a).cross(c - a).length_squared() > 0.
        }),
        "В VTX обнаружены грани нулевой площади."
    );
    let bad = normals
        .iter()
        .filter(|n| !n.is_finite() || n.length() <= 0.9)
        .count();
    ensure!(
        bad == 0,
        "После сборки VVD некорректных нормалей {bad} из {}.",
        normals.len()
    );
    let min = vec3(mdl, 104)? - Vec3::splat(0.001);
    let max = vec3(mdl, 116)? + Vec3::splat(0.001);
    ensure!(
        positions
            .iter()
            .all(|p| p.cmpge(min).all() && p.cmple(max).all()),
        "Вершины вышли за границы MDL."
    );
    let hulls = read_phy(phy)?;
    ensure!(
        physics::fits_debug_mesh(&hulls),
        "Готовая PHY превышает лимит отрисовки Source."
    );
    ensure!(
        hulls.len() == collision.hulls.len(),
        "Составная коллизия потеряла часть геометрии."
    );
    // Quantise expected coordinates through IVP's metres representation
    // before comparing exact vertex sets. Two X values may round to the
    // same f32 in metres and change the order of near-vertical walls.
    let key = |h: &PhyHull, original: bool| {
        let mut v = h
            .vertices
            .iter()
            .map(|p| {
                let p = Vec3::from_array(*p);
                let rounded = if original { p * 0.0254 / 0.0254 } else { p };
                rounded.to_array().map(f32::to_bits)
            })
            .collect::<Vec<_>>();
        v.sort_unstable();
        v
    };
    let mut expected = collision
        .hulls
        .iter()
        .map(|h| key(h, true))
        .collect::<Vec<_>>();
    let mut actual = hulls.iter().map(|h| key(h, false)).collect::<Vec<_>>();
    expected.sort_unstable();
    actual.sort_unstable();
    ensure!(
        actual == expected,
        "Вершины частей PHY не совпали с расчётным профилем."
    );
    ensure!(
        hulls.iter().flat_map(|h| &h.vertices).all(|p| {
            let p = Vec3::from_array(*p);
            p.cmpge(min).all() && p.cmple(max).all()
        }),
        "Коллизия вышла за границы MDL."
    );
    let query = physics::Query::new(&hulls);
    for sample in &collision.probes {
        let hit = query.hit(sample.point, 0.00005);
        ensure!(
            hit == sample.solid,
            "Проверка PHY обнаружила пропуск стенки, потерю зуба или закрытый зазор."
        );
    }
    Ok(Scene {
        positions,
        normals,
        triangles,
        hulls,
    })
}
