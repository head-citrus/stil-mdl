//! Read the scale reference from the user's Garry's Mod installation.
//! Only the preview uses it. No game files are copied into an addon.
use crate::readback::{Scene, read_vtx, word};
use anyhow::{Context, Result, ensure};
use glam::Vec3;
use std::{
    fs::File,
    io::{Read, Seek, SeekFrom},
    path::Path,
};

const MODEL: &str = "models/hunter/blocks/cube05x05x05";
const EXT: [&str; 3] = ["mdl", "vvd", "dx90.vtx"];
const LIMIT: usize = 4 * 1024 * 1024;

fn string<'a>(tree: &mut &'a [u8]) -> Option<&'a [u8]> {
    let len = tree.iter().position(|&b| b == 0)?;
    let value = tree.split_off(..len)?;
    tree.split_off(..1)?;
    (!value.is_empty()).then_some(value)
}

fn archive(path: &Path, materials: &mut Vec<String>) -> Result<[Vec<u8>; 3]> {
    let mut file = File::open(path)?;
    let mut header = [0; 12];
    file.read_exact(&mut header)?;
    ensure!(word(&header, 0)? == 0x55aa1234, "Неизвестный формат VPK.");
    let offset = match word(&header, 4)? {
        1 => 12,
        2 => 28,
        _ => anyhow::bail!("Неизвестная версия VPK."),
    };
    let size = word(&header, 8)? as usize;
    ensure!(size <= 128 * 1024 * 1024, "Слишком большой каталог VPK.");
    file.seek(SeekFrom::Start(offset))?;
    let mut bytes = vec![0; size];
    file.read_exact(&mut bytes)?;
    let mut tree = bytes.as_slice();
    let mut result: [Vec<u8>; 3] = Default::default();
    while let Some(ext) = string(&mut tree) {
        while let Some(dir) = string(&mut tree) {
            while let Some(name) = string(&mut tree) {
                let item = tree.split_off(..18).context("Обрезанная запись VPK.")?;
                let short = |i: usize| u16::from_le_bytes([item[i], item[i + 1]]);
                let preload = tree
                    .split_off(..short(4) as usize)
                    .context("Обрезанные данные VPK.")?;
                if ext.eq_ignore_ascii_case(b"vmt")
                    && dir.starts_with(b"materials/")
                    && let (Ok(dir), Ok(name)) =
                        (std::str::from_utf8(&dir[10..]), std::str::from_utf8(name))
                {
                    let key = format!("{dir}/{name}");
                    if valid_material(&key) {
                        materials.push(key);
                    }
                }
                if !dir.eq_ignore_ascii_case(b"models/hunter/blocks") {
                    continue;
                }
                let Some(i) = EXT.iter().position(|e| {
                    let file = format!("cube05x05x05.{e}");
                    file.as_bytes()
                        .eq_ignore_ascii_case(&[name, b".", ext].concat())
                }) else {
                    continue;
                };
                let index = short(6);
                let mut start = word(item, 8)? as u64;
                let len = word(item, 12)? as usize;
                ensure!(len <= LIMIT, "Слишком большой файл модели.");
                let mut data = if index == 0x7fff {
                    start += offset + size as u64;
                    File::open(path)?
                } else {
                    let prefix = path
                        .file_stem()
                        .and_then(|s| s.to_str())
                        .and_then(|s| s.strip_suffix("_dir"))
                        .context("Имя VPK.")?;
                    File::open(path.with_file_name(format!("{prefix}_{index:03}.vpk")))?
                };
                data.seek(SeekFrom::Start(start))?;
                let mut out = preload.to_vec();
                out.resize(preload.len() + len, 0);
                data.read_exact(&mut out[preload.len()..])?;
                ensure!(
                    crc32fast::hash(&out) == word(item, 0)?,
                    "Повреждён файл куба в VPK."
                );
                result[i] = out;
            }
        }
    }
    ensure!(
        result.iter().all(|v| !v.is_empty()),
        "Куб отсутствует в VPK."
    );
    Ok(result)
}

fn decode([mdl, vvd, vtx]: [Vec<u8>; 3]) -> Result<Scene> {
    ensure!(
        mdl.starts_with(b"IDST")
            && word(&mdl, 8)? == word(&vvd, 8)?
            && word(&mdl, 8)? == word(&vtx, 16)?,
        "Файлы куба не совпадают."
    );
    let decoded = mdlc::vvd::Vvd::parse(&vvd)?;
    let mut vertices = vec![];
    if decoded.fixups.is_empty() {
        vertices = decoded.vertices;
    } else {
        for fix in decoded.fixups {
            let start = fix.source_vertex_id as usize;
            let len = fix.num_vertexes as usize;
            ensure!(
                len <= decoded.vertices.len() - vertices.len(),
                "Таблица VVD."
            );
            vertices.extend_from_slice(
                decoded
                    .vertices
                    .get(start..start + len)
                    .context("Индекс VVD.")?,
            );
        }
    }
    let mut positions: Vec<_> = vertices
        .iter()
        .map(|v| Vec3::from_array(v.position))
        .collect();
    let normals: Vec<_> = vertices
        .iter()
        .map(|v| Vec3::from_array(v.normal))
        .collect();
    let triangles = read_vtx(&vtx, positions.len())?;
    ensure!(
        !triangles.is_empty() && positions.iter().chain(&normals).all(|p| p.is_finite()),
        "Пустая сетка куба."
    );
    let (a, b) = positions
        .iter()
        .fold((Vec3::INFINITY, Vec3::NEG_INFINITY), |(a, b), &p| {
            (a.min(p), b.max(p))
        });
    ensure!(
        (b - a).min_element() > 1. && (b - a).max_element() < 100.,
        "Некорректный размер куба."
    );
    for p in &mut positions {
        *p -= (a + b) * 0.5;
    }
    Ok(Scene {
        positions,
        normals,
        triangles,
        hulls: vec![],
    })
}

pub fn valid_material(path: &str) -> bool {
    !path.is_empty()
        && path.len() <= 220
        && !path.starts_with("materials/")
        && !path.ends_with(".vmt")
        && path
            .split('/')
            .all(|segment| !segment.is_empty() && segment != "." && segment != "..")
        && path
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b"/_-+. ()!".contains(&b))
}

#[derive(Default)]
pub struct Library {
    pub cube: Option<Scene>,
    pub materials: Vec<String>,
}

fn loose_materials(root: &Path, materials: &mut Vec<String>) {
    let mut todo = vec![root.to_owned()];
    while let Some(dir) = todo.pop() {
        let Ok(entries) = dir.read_dir() else {
            continue;
        };
        for entry in entries.flatten() {
            let Ok(kind) = entry.file_type() else {
                continue;
            };
            let path = entry.path();
            if kind.is_dir() {
                todo.push(path);
            } else if kind.is_file()
                && path
                    .extension()
                    .is_some_and(|e| e.eq_ignore_ascii_case("vmt"))
                && let Ok(rel) = path.strip_prefix(root)
            {
                let key = rel.with_extension("").to_string_lossy().replace('\\', "/");
                if valid_material(&key) {
                    materials.push(key);
                }
            }
        }
    }
}

pub fn load(folder: &Path) -> Result<Library> {
    let root = if folder.join("garrysmod").is_dir() {
        folder.join("garrysmod")
    } else {
        folder.to_owned()
    };
    let loose = |dir: &Path| -> Result<_> {
        let mut files: [Vec<u8>; 3] = Default::default();
        for (f, ext) in files.iter_mut().zip(EXT) {
            let path = dir.join(format!("cube05x05x05.{ext}"));
            File::open(path)?.take(LIMIT as u64).read_to_end(f)?;
        }
        decode(files)
    };
    let mut cube = loose(root.join(MODEL).parent().unwrap())
        .or_else(|_| loose(&root))
        .ok();
    let mut materials = vec![];
    loose_materials(&root.join("materials"), &mut materials);
    for path in std::fs::read_dir(root)?.flatten().map(|e| e.path()) {
        if path.to_string_lossy().ends_with("_dir.vpk")
            && let Ok(files) = archive(&path, &mut materials)
            && cube.is_none()
        {
            cube = decode(files).ok();
        }
    }
    materials.sort_unstable();
    materials.dedup();
    ensure!(
        cube.is_some() || !materials.is_empty(),
        "Не найден {MODEL}.mdl. Укажите папку GarrysMod или garrysmod."
    );
    Ok(Library { cube, materials })
}

/// Approximate PHX half-block when the game isn't installed. Always
/// identify this stand-in separately in the viewport.
pub fn fallback() -> Scene {
    let mut scene = Scene {
        positions: vec![],
        normals: vec![],
        triangles: vec![],
        hulls: vec![],
    };
    for n in [
        Vec3::X,
        Vec3::Y,
        Vec3::Z,
        Vec3::NEG_X,
        Vec3::NEG_Y,
        Vec3::NEG_Z,
    ] {
        let u = if n.z.abs() > 0.5 { Vec3::X } else { Vec3::Z };
        let v = n.cross(u);
        let i = scene.positions.len() as u32;
        scene
            .positions
            .extend([n - u - v, n + u - v, n + u + v, n - u + v].map(|p| p * 11.8625));
        scene.normals.extend([n; 4]);
        scene
            .triangles
            .extend([[i, i + 1, i + 2], [i, i + 2, i + 3]]);
    }
    scene
}

#[cfg(windows)]
pub fn installed() -> Option<Library> {
    use std::path::PathBuf;
    use winreg::{RegKey, enums::HKEY_CURRENT_USER};
    let steam = RegKey::predef(HKEY_CURRENT_USER)
        .open_subkey(r"Software\Valve\Steam")
        .ok()?
        .get_value::<String, _>("SteamPath")
        .ok()?;
    let mut folders = vec![PathBuf::from(&steam)];
    if let Ok(data) = std::fs::read_to_string(folders[0].join("steamapps/libraryfolders.vdf")) {
        for line in data.lines() {
            let mut fields = line.split('"');
            if fields.nth(1) == Some("path")
                && let Some(path) = fields.nth(1)
            {
                let folder = PathBuf::from(path.replace(r"\\", r"\"));
                if !folders.contains(&folder) {
                    folders.push(folder);
                }
            }
        }
    }
    folders
        .iter()
        .find_map(|f| load(&f.join("steamapps/common/GarrysMod")).ok())
}
