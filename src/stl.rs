//! Bounded STL reader. The count/size check takes precedence over "solid":
//! some CAD programs deliberately start a binary header with that string.
use crate::mesh::Input;
use anyhow::{Context, Result, bail, ensure};
use glam::DVec3 as V;
use std::{fs::File, io::Read, path::Path};

const MAX_BYTES: u64 = 256 * 1024 * 1024;
const MAX_TRIS: usize = 1_500_000;

pub fn load(path: &Path) -> Result<(Input, u32)> {
    let file =
        File::open(path).with_context(|| format!("Не удалось открыть {}", path.display()))?;
    let info = file.metadata()?;
    ensure!(info.is_file(), "Выберите файл .stl, а не каталог.");
    ensure!(
        info.len() <= MAX_BYTES,
        "STL больше 256 МБ. Уменьшите детализацию при экспорте из CAD."
    );
    let mut bytes = Vec::with_capacity(info.len() as usize);
    file.take(MAX_BYTES + 1).read_to_end(&mut bytes)?;
    ensure!(bytes.len() as u64 <= MAX_BYTES, "Файл больше 256 МБ.");
    let hash = crc32fast::hash(&bytes);
    Ok((parse(&bytes)?, hash))
}

pub fn parse(buf: &[u8]) -> Result<Input> {
    let ascii = buf
        .strip_prefix(&[0xef, 0xbb, 0xbf])
        .unwrap_or(buf)
        .trim_ascii_start();
    let starts_solid = ascii
        .get(..5)
        .is_some_and(|s| s.eq_ignore_ascii_case(b"solid"));
    if buf.len() >= 84 {
        let count = u32::from_le_bytes(buf[80..84].try_into()?) as usize;
        let expected = 84 + 50 * count;
        if expected == buf.len() || !starts_solid || buf[..84].contains(&0) {
            ensure!(
                count <= MAX_TRIS,
                "Неверный STL или больше {MAX_TRIS} треугольников."
            );
            ensure!(
                expected <= buf.len(),
                "Бинарный STL обрезан. Ожидалось {count} треугольников."
            );
            ensure!(
                buf[expected..]
                    .iter()
                    .all(|b| *b == 0 || b.is_ascii_whitespace()),
                "В конце бинарного STL обнаружены лишние данные. Проверьте число граней."
            );
            let mut tris = Vec::with_capacity(count);
            for rec in buf[84..expected].chunks_exact(50) {
                let read = |n| f32::from_le_bytes(rec[n..n + 4].try_into().unwrap()) as f64;
                let p = |n| V::new(read(n), read(n + 4), read(n + 8));
                tris.push([p(12), p(24), p(36)]);
            }
            return Input::from_triangles(tris);
        }
    }
    ensure!(
        starts_solid,
        "Файл не похож на STL. Нужен бинарный или текстовый STL."
    );
    let mut tris = Vec::new();
    let mut inside = false;
    let mut facet = false;
    let mut in_loop = false;
    let mut tri = [V::ZERO; 3];
    let mut n = 0;
    for (line_no, line) in ascii.split(|&b| b == b'\n' || b == b'\r').enumerate() {
        let line = line.trim_ascii();
        if line.is_empty() {
            continue;
        }
        let token = line.split(u8::is_ascii_whitespace).next().unwrap();
        let key = token.to_ascii_lowercase();
        match key.as_slice() {
            b"solid" if !inside => inside = true,
            b"endsolid" if inside && !facet => inside = false,
            b"facet" if inside && !facet => {
                facet = true;
                n = 0;
            }
            b"outer" if facet && n == 0 && !in_loop => in_loop = true,
            b"vertex" if in_loop && n < 3 => {
                let mut fields = std::str::from_utf8(line)?.split_ascii_whitespace().skip(1);
                let mut coord = || -> Result<f64> {
                    Ok(fields
                        .next()
                        .context("У вершины нет координаты.")?
                        .parse::<f64>()
                        .context("Ошибка в координатах STL.")?)
                };
                tri[n] = V::new(coord()?, coord()?, coord()?);
                ensure!(
                    fields.next().is_none(),
                    "Слишком много координат у вершины."
                );
                n += 1;
            }
            b"endloop" if in_loop && n == 3 => in_loop = false,
            b"endfacet" if facet && !in_loop && n == 3 => {
                ensure!(tris.len() < MAX_TRIS, "В STL больше {MAX_TRIS} граней.");
                tris.push(tri);
                facet = false;
            }
            _ => bail!("Некорректный текстовый STL около строки {}.", line_no + 1),
        }
    }
    ensure!(
        !inside && !facet,
        "Текстовый STL обрезан. Не найден конец модели."
    );
    Input::from_triangles(tris)
}
