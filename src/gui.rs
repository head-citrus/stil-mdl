mod view;
use super::default_target;
use anyhow::{Context as _, Result, ensure};
use eframe::egui::*;
use std::{
    path::{Path, PathBuf},
    process::Command,
    sync::mpsc::{self, Receiver},
    thread,
};
use stl_mdl::{
    Material, Preview, Report, Settings, Size, Stage,
    output::{Job, batch_with_menu},
    readback::Scene,
};

const BASE: Color32 = Color32::from_rgb(21, 28, 39);
const SIDE: Color32 = Color32::from_rgb(26, 35, 48);
const TINT: Color32 = Color32::from_rgb(30, 65, 68);
const TEXT: Color32 = Color32::from_rgb(232, 239, 247);
const DIM: Color32 = Color32::from_rgb(152, 172, 192);
const ACCENT: Color32 = Color32::from_rgb(85, 226, 190);
const BAD: Color32 = Color32::from_rgb(255, 136, 117);

fn style(ctx: &Context) {
    ctx.set_theme(Theme::Dark);
    let mut v = Visuals::dark();
    v.panel_fill = BASE;
    v.window_fill = SIDE;
    v.extreme_bg_color = BASE;
    v.override_text_color = Some(TEXT);
    v.selection.bg_fill = TINT;
    v.selection.stroke = Stroke::new(1_f32, ACCENT);
    v.widgets.inactive.weak_bg_fill = Color32::from_rgb(42, 55, 72);
    v.widgets.hovered.weak_bg_fill = Color32::from_rgb(54, 77, 91);
    v.widgets.hovered.bg_stroke = Stroke::new(1_f32, ACCENT);
    v.widgets.noninteractive.bg_stroke = Stroke::new(1_f32, Color32::from_rgb(45, 59, 76));
    ctx.set_visuals(v);
    ctx.style_mut(|s| {
        s.spacing.item_spacing = vec2(8., 9.);
        s.spacing.button_padding = vec2(12., 8.);
        s.text_styles
            .insert(TextStyle::Button, FontId::proportional(15.));
        s.text_styles
            .insert(TextStyle::Body, FontId::proportional(15.));
    });
}

fn primary(ui: &mut Ui, label: &str) -> bool {
    ui.add(
        Button::new(
            RichText::new(label)
                .strong()
                .color(Color32::from_rgb(9, 39, 39)),
        )
        .fill(ACCENT)
        .corner_radius(6)
        .min_size(vec2(148., 36.)),
    )
    .clicked()
}

fn label(ui: &mut Ui, s: impl Into<String>) {
    ui.label(RichText::new(s).size(13.).color(DIM));
}

fn logo(ui: &mut Ui) {
    let (r, _) = ui.allocate_exact_size(vec2(36., 38.), Sense::hover());
    let c = r.center();
    let pts: Vec<_> = (0..6)
        .map(|i| c + Vec2::angled(std::f32::consts::TAU * (i as f32 / 6. - 0.25)) * 17.)
        .collect();
    let p = ui.painter();
    p.add(Shape::closed_line(pts.clone(), Stroke::new(2_f32, ACCENT)));
    for i in [1, 3, 5] {
        p.line_segment([c, pts[i]], Stroke::new(2_f32, ACCENT));
    }
    p.add(Shape::convex_polygon(
        vec![c, pts[1], pts[2], pts[3]],
        ACCENT,
        Stroke::NONE,
    ));
}

fn gather(paths: Vec<PathBuf>) -> Result<Vec<PathBuf>> {
    let mut files = Vec::new();
    for p in paths {
        if p.is_dir() {
            for entry in p
                .read_dir()
                .with_context(|| format!("Не удалось прочитать {}", p.display()))?
            {
                let f = entry?.path();
                if f.is_file() && f.extension().is_some_and(|s| s.eq_ignore_ascii_case("stl")) {
                    files.push(f);
                }
            }
        } else if p.extension().is_some_and(|s| s.eq_ignore_ascii_case("stl")) {
            files.push(p);
        }
    }
    files.sort();
    files.dedup();
    ensure!(!files.is_empty(), "В папке нет файлов STL.");
    Ok(files)
}

struct Entry {
    path: PathBuf,
    preview: Option<Preview>,
    report: Option<Report>,
    error: Option<String>,
    checked: bool,
    group: String,
    material: Material,
    game_material: Option<String>,
    length: f64,
    suggested: f64,
}
impl Entry {
    fn new(path: PathBuf) -> Self {
        Self {
            path,
            preview: None,
            report: None,
            error: None,
            checked: false,
            group: String::new(),
            material: Material::Auto,
            game_material: None,
            length: 48.,
            suggested: 48.,
        }
    }
    fn job(&self) -> Option<Job> {
        Some(Job {
            path: self.path.clone(),
            preview_crc: Some(self.preview.as_ref()?.crc),
            game_material: self.game_material.clone(),
            settings: Settings {
                size: Size::Longest(self.length),
                material: self.material,
                ..Default::default()
            },
        })
    }
    fn changed(&mut self) {
        self.report = None;
        if self.preview.is_some() {
            self.error = None;
        }
    }
}

enum Event {
    Progress(usize, Stage),
    Loaded(usize, Result<Preview>),
    Imported,
    Item(usize, Result<(Report, Scene)>),
    End(Result<PathBuf>),
}

#[derive(Default, PartialEq, Clone, Copy)]
enum Scope {
    #[default]
    Current,
    Checked,
    All,
}

#[derive(Default)]
struct App {
    demo: Option<(Report, Scene)>,
    items: Vec<Entry>,
    selected: usize,
    scope: Scope,
    progress: Option<(usize, Stage)>,
    worker: Option<Receiver<Event>>,
    exporting: bool,
    pending: Vec<PathBuf>,
    destination: Option<PathBuf>,
    addon: Option<PathBuf>,
    error: Option<String>,
    search: String,
    category: String,
    page: usize,
    errors_only: bool,
    view: view::View,
    details: bool,
    reference: Option<Scene>,
    original_cube: bool,
    materials: Vec<String>,
    filter: String,
}

fn longest(d: [f64; 3]) -> f64 {
    d.into_iter().fold(0., f64::max)
}

impl App {
    fn select(&mut self, i: usize) {
        self.selected = i;
        self.scope = Scope::Current;
        self.details = false;
        self.view.reset();
    }

    fn import(&mut self, ctx: &Context, paths: Vec<PathBuf>) {
        if self.worker.is_some() {
            self.pending.extend(paths);
            return;
        }
        let mut files = match gather(paths) {
            Ok(f) => f,
            Err(e) => {
                self.error = Some(format!("{e:#}"));
                return;
            }
        };
        files.retain(|p| !self.items.iter().any(|e| e.path == *p));
        if files.is_empty() {
            return;
        }
        let start = self.items.len();
        self.items.extend(files.iter().cloned().map(Entry::new));
        self.select(start);
        self.addon = None;
        self.error = None;
        self.errors_only = false;
        self.search.clear();
        self.page = 0;
        let (tx, rx) = mpsc::channel();
        self.worker = Some(rx);
        let ctx = ctx.clone();
        thread::spawn(move || {
            for (i, path) in files.iter().enumerate() {
                let _ = tx.send(Event::Progress(start + i, Stage::Read));
                ctx.request_repaint();
                let result =
                    std::panic::catch_unwind(|| stl_mdl::preview(path)).unwrap_or_else(|_| {
                        Err(anyhow::anyhow!("Не удалось прочитать геометрию STL."))
                    });
                if tx.send(Event::Loaded(start + i, result)).is_err() {
                    return;
                }
                ctx.request_repaint();
            }
            let _ = tx.send(Event::Imported);
            ctx.request_repaint();
        });
    }

    fn export(&mut self, ctx: &Context) {
        if self.worker.is_some() {
            return;
        }
        let (indices, jobs): (Vec<_>, Vec<_>) = self
            .items
            .iter()
            .enumerate()
            .filter_map(|(i, e)| Some((i, e.job()?)))
            .unzip();
        if jobs.is_empty() {
            return;
        }
        let dir = self
            .destination
            .clone()
            .unwrap_or_else(|| default_target(&jobs[0].path));
        self.addon = None;
        self.error = None;
        self.details = false;
        self.exporting = true;
        self.errors_only = false;
        for i in &indices {
            self.items[*i].changed();
        }
        let groups: Vec<_> = indices
            .iter()
            .map(|&i| self.items[i].group.clone())
            .collect();
        let category = self.category.clone();
        let (tx, rx) = mpsc::channel();
        self.worker = Some(rx);
        let ctx = ctx.clone();
        thread::spawn(move || {
            let send = |event| {
                let _ = tx.send(event);
                ctx.request_repaint();
            };
            let result = batch_with_menu(
                &jobs,
                &dir,
                &category,
                &groups,
                |i, s| send(Event::Progress(indices[i], s)),
                |i, r| send(Event::Item(indices[i], r)),
            );
            send(Event::End(result));
        });
    }

    fn poll(&mut self, ctx: &Context) {
        while let Some(rx) = &self.worker {
            match rx.try_recv() {
                Ok(Event::Progress(i, s)) => self.progress = Some((i, s)),
                Ok(Event::Loaded(i, result)) => {
                    let e = &mut self.items[i];
                    match result {
                        Ok(p) => {
                            e.length = longest(p.dimensions).clamp(1., 1024.);
                            e.suggested = e.length;
                            e.preview = Some(p);
                        }
                        Err(err) => e.error = Some(format!("{err:#}")),
                    }
                }
                Ok(Event::Item(i, result)) => {
                    let e = &mut self.items[i];
                    match result {
                        Ok((report, scene)) => {
                            if let Some(p) = &mut e.preview {
                                p.scene = scene;
                                p.dimensions = report.dimensions_hu;
                                p.mechanical = report.surface == "metal"
                                    && e.material == Material::Auto
                                    || p.mechanical;
                            }
                            e.report = Some(report);
                        }
                        Err(err) => e.error = Some(format!("{err:#}")),
                    }
                    if self.selected == i {
                        self.view.reset();
                    }
                }
                Ok(Event::End(result)) => {
                    match result {
                        Ok(path) => self.addon = Some(path),
                        Err(e) => {
                            if !self.items.iter().all(|e| e.error.is_some()) {
                                self.error = Some(format!("{e:#}"))
                            }
                        }
                    }
                    self.worker = None;
                }
                Ok(Event::Imported) => self.worker = None,
                Err(mpsc::TryRecvError::Empty) => break,
                Err(_) => {
                    self.worker = None;
                    self.error = Some("Задача прервана. Можно повторить сборку.".into());
                }
            }
        }
        if self.worker.is_none() {
            self.progress = None;
            self.exporting = false;
            if !self.pending.is_empty() {
                let paths = std::mem::take(&mut self.pending);
                self.import(ctx, paths);
            }
        }
    }

    fn header(&mut self, ctx: &Context) {
        TopBottomPanel::top("head")
            .frame(
                Frame::new()
                    .fill(SIDE)
                    .inner_margin(Margin::symmetric(20, 12)),
            )
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    logo(ui);
                    ui.label(RichText::new("STL-MDL").size(23.).strong());
                    ui.separator();
                    ui.hyperlink_to(
                        RichText::new("Powered By Citrus").color(ACCENT),
                        "https://t.me/citrus_code",
                    )
                    .on_hover_text("Telegram · @citrus_code");
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        if primary(ui, "+  Добавить STL")
                            && let Some(paths) = rfd::FileDialog::new()
                                .add_filter("STL", &["stl"])
                                .pick_files()
                        {
                            self.import(ctx, paths);
                        }
                        if ui.button("Добавить папку").clicked()
                            && let Some(path) = rfd::FileDialog::new().pick_folder()
                        {
                            self.import(ctx, vec![path]);
                        }
                    });
                });
            });
    }

    fn sidebar(&mut self, ctx: &Context) {
        SidePanel::left("queue")
            .resizable(false)
            .exact_width(290.)
            .frame(Frame::new().fill(SIDE).inner_margin(16))
            .show(ctx, |ui| {
                let n = self.items.len();
                let ready = self.items.iter().filter(|e| e.preview.is_some()).count();
                let built = self.items.iter().filter(|e| e.report.is_some()).count();
                let bad = self.items.iter().filter(|e| e.error.is_some()).count();
                let busy = self.worker.is_some();
                ui.horizontal(|ui| {
                    ui.heading("Модели");
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        ui.colored_label(ACCENT, format!("{n}"));
                        if n > 0
                            && ui
                                .add_enabled(!busy, Button::new("Очистить").small())
                                .on_hover_text(
                                    "Убрать все модели из списка. Файлы останутся на диске.",
                                )
                                .clicked()
                        {
                            self.items.clear();
                            self.page = 0;
                            self.search.clear();
                            self.select(0);
                            self.addon = None;
                            self.error = None;
                            self.errors_only = false;
                            self.scope = Scope::Current;
                        }
                    });
                });
                if n == 0 {
                    ui.add_space(12.);
                    ui.label(
                        RichText::new("Перетащите STL\nили папку в окно")
                            .size(21.)
                            .strong(),
                    );
                    for (i, s) in [
                        "Добавьте модели",
                        "Настройте размер и материал",
                        "Соберите один аддон",
                    ]
                    .iter()
                    .enumerate()
                    {
                        ui.horizontal(|ui| {
                            ui.colored_label(ACCENT, format!("0{}", i + 1));
                            ui.label(*s);
                        });
                    }
                } else {
                    if let Some((i, stage)) = self.progress {
                        ui.add(
                            ProgressBar::new((i as f32 + stage.fraction()) / n as f32)
                                .fill(ACCENT)
                                .desired_height(5.),
                        );
                        label(ui, format!("{} / {n}   ·   {}", i + 1, stage.label()));
                    } else if let Some(dir) = &self.addon {
                        ui.colored_label(ACCENT, format!("Собрано   {built} / {n}"))
                            .on_hover_text(dir.display().to_string());
                    } else {
                        label(ui, "Отметьте модели для групповой правки");
                    }
                    if !self.pending.is_empty() {
                        label(ui, "Новые файлы в очереди");
                    }
                    let previous_filter = self.errors_only;
                    if bad > 0 {
                        ui.toggle_value(&mut self.errors_only, format!("Только ошибки  ·  {bad}"));
                    } else {
                        self.errors_only = false;
                    }
                    if n > 5 || !self.search.is_empty() {
                        if ui
                            .add(
                                TextEdit::singleline(&mut self.search)
                                    .hint_text("Найти модель…")
                                    .desired_width(f32::INFINITY),
                            )
                            .changed()
                        {
                            self.page = 0;
                        }
                    }
                    if previous_filter != self.errors_only {
                        self.page = 0;
                    }
                    ui.separator();
                    let query = self.search.to_lowercase();
                    let matches = super::pages::Pages::filtered(
                        self.items
                            .iter()
                            .enumerate()
                            .filter(|(_, e)| {
                                (!self.errors_only || e.error.is_some())
                                    && (query.is_empty()
                                        || e.path
                                            .file_name()
                                            .unwrap_or_default()
                                            .to_string_lossy()
                                            .to_lowercase()
                                            .contains(&query))
                            })
                            .map(|(i, _)| i),
                    );
                    let pages = matches.count();
                    self.page = self.page.min(pages - 1);
                    if pages > 1 {
                        ui.horizontal(|ui| {
                            if ui.add_enabled(self.page > 0, Button::new("◀")).clicked() {
                                self.page -= 1;
                            }
                            let mut number = self.page + 1;
                            ui.add(DragValue::new(&mut number).range(1..=pages));
                            self.page = number.clamp(1, pages) - 1;
                            ui.label(format!("/ {pages}"));
                            if ui
                                .add_enabled(self.page + 1 < pages, Button::new("▶"))
                                .clicked()
                            {
                                self.page += 1;
                            }
                            label(ui, format!("{} STL", matches.len()));
                        });
                    } else if matches.len() == 0 {
                        label(ui, "Нет совпадений");
                    }
                    let mut select = None;
                    let mut remove = None;
                    ScrollArea::vertical()
                        .id_salt(("stl", self.page, self.errors_only, &query))
                        .max_height((ui.available_height() - 170.).max(60.))
                        .auto_shrink([false, true])
                        .show(ui, |ui| {
                            for &i in matches.page(self.page) {
                                let e = &mut self.items[i];
                                let name = e.path.file_name().unwrap_or_default().to_string_lossy();
                                ui.push_id(i, |ui| {
                                    ui.horizontal(|ui| {
                                        ui.checkbox(&mut e.checked, "")
                                            .on_hover_text("Выбрать для материала и Spawnmenu");
                                        let color = if e.error.is_some() {
                                            BAD
                                        } else if e.report.is_some() {
                                            ACCENT
                                        } else if e.preview.is_some() {
                                            TEXT
                                        } else {
                                            DIM
                                        };
                                        let w = (ui.available_width() - 42.).max(70.);
                                        let response = ui.add_sized(
                                            [w, 34.],
                                            Button::selectable(
                                                self.selected == i,
                                                RichText::new(name.as_ref()).color(color),
                                            )
                                            .truncate(),
                                        );
                                        if response
                                            .on_hover_text(format!(
                                                "{}\n{}  ·  {:.2} HU",
                                                e.path.display(),
                                                e.material.label(),
                                                e.length
                                            ))
                                            .clicked()
                                        {
                                            select = Some(i);
                                        }
                                        if ui
                                            .add_enabled(!busy, Button::new("×").small())
                                            .on_hover_text("Убрать из списка")
                                            .clicked()
                                        {
                                            remove = Some(i);
                                        }
                                    });
                                });
                            }
                        });
                    if let Some(i) = select {
                        self.select(i);
                    }
                    if let Some(i) = remove {
                        self.items.remove(i);
                        self.addon = None;
                        let chosen = self
                            .selected
                            .saturating_sub(usize::from(i < self.selected))
                            .min(self.items.len().saturating_sub(1));
                        self.select(chosen);
                    }
                }
                ui.with_layout(Layout::bottom_up(Align::Min), |ui| {
                    ui.add_space(8.);
                    ui.add_enabled_ui(!busy, |ui| {
                        ui.horizontal(|ui| {
                            if ui.button("Изменить").clicked()
                                && let Some(p) = rfd::FileDialog::new().pick_folder()
                            {
                                self.destination = Some(p);
                            }
                            if self.destination.is_some() && ui.button("Сбросить").clicked()
                            {
                                self.destination = None;
                            }
                        });
                        let dest = self
                            .destination
                            .as_ref()
                            .map(|p| p.display().to_string())
                            .unwrap_or_else(|| "Рядом с STL  /  STL-MDL".into());
                        ui.add(Label::new(&dest).truncate()).on_hover_text(dest);
                        label(ui, "Папка для новых сборок");
                    });
                    if !self.items.is_empty() {
                        ui.add_enabled_ui(!busy && ready > 0, |ui| {
                            if primary(ui, &format!("Собрать аддон   ·   {ready}")) {
                                self.export(ctx);
                            }
                        });
                    }
                    ui.separator();
                });
            });
    }
    fn edit(&mut self, ui: &mut Ui) {
        let Some(entry) = self.items.get_mut(self.selected) else {
            return;
        };
        if entry.preview.is_none() {
            return;
        }
        let mut dirty = false;
        ui.horizontal(|ui| {
            ui.label("Масштаб");
            let previous = entry.length;
            let mut percent = previous * 100. / entry.suggested;
            ui.spacing_mut().slider_width = (ui.available_width() - 315.).clamp(100., 310.);
            if ui
                .add(
                    Slider::new(
                        &mut percent,
                        (100. / entry.suggested)..=(102400. / entry.suggested),
                    )
                    .logarithmic(true)
                    .suffix(" %")
                    .max_decimals(2),
                )
                .changed()
            {
                entry.length = (entry.suggested * percent / 100.).clamp(1., 1024.);
            }
            ui.separator();
            ui.add(
                DragValue::new(&mut entry.length)
                    .range(1.0..=1024.0)
                    .speed(0.25)
                    .suffix(" HU")
                    .max_decimals(3),
            )
            .on_hover_text("Самая длинная сторона модели в единицах Source");
            if ui.button("Авто").clicked() {
                entry.length = entry.suggested;
            }
            if entry.length != previous {
                entry.changed();
                dirty = true;
            }
        });
        let marked = self.items.iter().filter(|e| e.checked).count();
        if self.scope == Scope::Checked && marked == 0 {
            self.scope = Scope::Current;
        }
        ui.horizontal_wrapped(|ui| {
            ui.label("Изменить");
            ui.selectable_value(&mut self.scope, Scope::Current, "Текущая");
            ui.add_enabled_ui(marked > 0, |ui| {
                ui.selectable_value(
                    &mut self.scope,
                    Scope::Checked,
                    format!("Отмеченные ({marked})"),
                );
            });
            ui.selectable_value(&mut self.scope, Scope::All, "Все");
            ui.separator();
            let applies = |i: usize, checked: bool| match self.scope {
                Scope::Current => i == self.selected,
                Scope::Checked => checked,
                Scope::All => true,
            };
            ui.label("Материал");
            let mut values = self
                .items
                .iter()
                .enumerate()
                .filter(|(i, e)| applies(*i, e.checked))
                .map(|(_, e)| e.material);
            let first = values.next();
            let current = first.filter(|m| values.all(|v| v == *m));
            ComboBox::from_id_salt("material")
                .width(134.)
                .selected_text(current.map_or("Разные", Material::label))
                .show_ui(ui, |ui| {
                    for mat in Material::ALL {
                        if ui
                            .selectable_label(current == Some(mat), mat.label())
                            .clicked()
                        {
                            for (i, e) in self.items.iter_mut().enumerate() {
                                if applies(i, e.checked) && e.material != mat {
                                    e.material = mat;
                                    e.changed();
                                    dirty = true;
                                }
                            }
                        }
                    }
                });
            let mut selected = self
                .items
                .iter()
                .enumerate()
                .filter(|(i, e)| applies(*i, e.checked))
                .map(|(_, e)| e.game_material.as_deref());
            let first = selected.next().flatten();
            let title = if selected.all(|v| v == first) {
                first.unwrap_or("Без VMT")
            } else {
                "Разные VMT"
            };
            let mut choice = None;
            ComboBox::from_id_salt("game_vmt")
                .width(185.)
                .truncate()
                .selected_text(if title == "Без VMT" {
                    "Материалы GMod…"
                } else {
                    title
                })
                .show_ui(ui, |ui| {
                    ui.set_width(345.);
                    if ui
                        .selectable_label(first.is_none(), "Встроенный цвет")
                        .clicked()
                    {
                        choice = Some(None);
                    }
                    ui.add(
                        TextEdit::singleline(&mut self.filter)
                            .hint_text("Фильтр или путь, например models/debug/debugwhite")
                            .desired_width(f32::INFINITY),
                    );
                    label(ui, "В окне виден базовый цвет. VMT загрузится в игре.");
                    let query = self.filter.trim().replace('\\', "/").to_lowercase();
                    let query = query
                        .trim_start_matches("materials/")
                        .trim_end_matches(".vmt");
                    if stl_mdl::reference::valid_material(query)
                        && query.contains('/')
                        && ui.button("Применить введённый путь").clicked()
                    {
                        choice = Some(Some(query.to_owned()));
                    }
                    if self.materials.is_empty() {
                        label(ui, "Для списка материалов укажите папку GMod.");
                    }
                    let matches = self
                        .materials
                        .iter()
                        .filter(|path| path.to_lowercase().contains(query))
                        .collect::<Vec<_>>();
                    ScrollArea::vertical()
                        .id_salt("vmt_paths")
                        .max_height(240.)
                        .show_rows(ui, 20., matches.len(), |ui, range| {
                            for path in &matches[range] {
                                if ui
                                    .add(
                                        Button::selectable(
                                            first == Some(path.as_str()),
                                            path.as_str(),
                                        )
                                        .truncate(),
                                    )
                                    .on_hover_text(path.as_str())
                                    .clicked()
                                {
                                    choice = Some(Some((*path).clone()));
                                }
                            }
                        });
                    if choice.is_some() {
                        ui.close();
                    }
                })
                .response
                .on_hover_text(title);
            if let Some(value) = choice {
                for (i, e) in self.items.iter_mut().enumerate() {
                    if applies(i, e.checked) && e.game_material != value {
                        e.game_material = value.clone();
                        e.changed();
                        dirty = true;
                    }
                }
            }
        });
        ui.horizontal_wrapped(|ui| {
            ui.label("Spawnmenu");
            dirty |= ui
                .add(
                    TextEdit::singleline(&mut self.category)
                        .desired_width(165.)
                        .hint_text("Общая категория")
                        .char_limit(80),
                )
                .on_hover_text("Для всего аддона")
                .changed();
            ui.label("›");
            let applies = |i: usize, e: &Entry| match self.scope {
                Scope::Current => i == self.selected,
                Scope::Checked => e.checked,
                Scope::All => true,
            };
            let mut selected = self
                .items
                .iter()
                .enumerate()
                .filter(|(i, e)| applies(*i, e))
                .map(|(_, e)| &e.group);
            let first = selected.next().cloned().unwrap_or_default();
            let mixed = selected.any(|v| v != &first);
            let mut group = if mixed { String::new() } else { first };
            let mut apply = ui
                .push_id(("group", self.selected), |ui| {
                    ui.add(
                        TextEdit::singleline(&mut group)
                            .desired_width(180.)
                            .char_limit(80)
                            .hint_text(if mixed {
                                "Разные подкатегории"
                            } else {
                                "Подкатегория"
                            }),
                    )
                    .changed()
                })
                .inner;
            ui.menu_button("Выбрать", |ui| {
                let names: std::collections::BTreeSet<_> = self
                    .items
                    .iter()
                    .map(|e| e.group.trim())
                    .filter(|g| !g.is_empty())
                    .collect();
                ScrollArea::vertical().max_height(220.).show(ui, |ui| {
                    for name in std::iter::once("").chain(names) {
                        if ui
                            .button(if name.is_empty() {
                                "Без подкатегории"
                            } else {
                                name
                            })
                            .clicked()
                        {
                            group = name.to_owned();
                            apply = true;
                            ui.close();
                        }
                    }
                });
            });
            if apply {
                for (i, e) in self.items.iter_mut().enumerate() {
                    if applies(i, e) {
                        e.group.clone_from(&group);
                    }
                }
                dirty = true;
            }
            if self.category.trim().is_empty()
                && self.items.iter().any(|e| !e.group.trim().is_empty())
            {
                label(ui, "Категория по умолчанию — STL-MDL");
            }
        });
        if dirty {
            self.addon = None;
            self.details = false;
        }
    }

    fn content(&mut self, ui: &mut Ui) {
        let demo = self.items.is_empty();
        let entry = self.items.get(self.selected);
        let name = entry
            .and_then(|e| e.path.file_name())
            .map(|f| f.to_string_lossy().to_string())
            .unwrap_or_else(|| "Предпросмотр".into());
        ui.horizontal(|ui| {
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                if let Some(dir) = &self.addon {
                    if primary(ui, "Открыть аддон") {
                        self.error = open(dir, false).err();
                    }
                    if let Some(report) = entry.and_then(|e| e.report.as_ref())
                        && ui.button("Показать MDL").clicked()
                    {
                        self.error = open(&dir.join(&report.model), true).err();
                    }
                }
                ui.with_layout(Layout::left_to_right(Align::Center), |ui| {
                    ui.add(Label::new(RichText::new(name).size(21.).strong()).truncate());
                });
            });
        });
        if let Some(error) = self.error.clone() {
            ui.horizontal_wrapped(|ui| {
                if ui.small_button("×").clicked() {
                    self.error = None;
                }
                ui.colored_label(BAD, error);
            });
        }
        if let Some(error) = entry.and_then(|e| e.error.as_ref()) {
            ui.colored_label(BAD, error);
        }
        ui.add_enabled_ui(!self.exporting, |ui| self.edit(ui));
        let (scene, report, rgb, dims, ratio) = if let Some(e) = self.items.get(self.selected) {
            let Some(p) = e.preview.as_ref() else {
                if e.error.is_none() {
                    ui.spinner();
                }
                return;
            };
            let ratio = e.length / longest(p.dimensions);
            let rgb = e
                .report
                .as_ref()
                .map_or_else(|| e.material.color(p.mechanical), |r| r.rgb);
            (
                &p.scene,
                e.report.as_ref(),
                rgb,
                p.dimensions.map(|d| d * ratio),
                ratio as f32,
            )
        } else if let Some((r, s)) = &self.demo {
            (s, Some(r), r.rgb, r.dimensions_hu, 1.)
        } else {
            return;
        };
        if let (Some(dir), Some(report)) = (&self.addon, report) {
            ui.horizontal(|ui| {
                label(ui, "Файлы");
                let path: PathBuf = dir.join(&report.model).components().collect();
                for ext in ["phy", "vvd", "dx90.vtx", "vmt", "vtf"] {
                    let p = if matches!(ext, "vmt" | "vtf") {
                        dir.join("materials").join(&report.model)
                    } else {
                        path.clone()
                    }
                    .with_extension(ext);
                    if ui
                        .small_button(ext.to_uppercase())
                        .on_hover_text(p.display().to_string())
                        .clicked()
                    {
                        self.error = open(&p, true).err();
                    }
                }
                if ui
                    .small_button("Копировать путь")
                    .on_hover_text(path.display().to_string())
                    .clicked()
                {
                    ui.ctx().copy_text(path.display().to_string());
                }
            });
        }
        ui.separator();
        self.view.toolbar(ui, report.is_some());
        let Some(cube) = &self.reference else {
            return;
        };
        let available = ui.available_size();
        let footer = if report.is_some() { 114. } else { 76. };
        ui.allocate_ui(vec2(available.x, (available.y - footer).max(64.)), |ui| {
            self.view.show(ui, scene, rgb, demo, ratio, cube);
        });
        let mut load = false;
        ui.horizontal_wrapped(|ui| {
            let [x, y, z] = dims;
            ui.label(format!("{x:.2} × {y:.2} × {z:.2} HU"));
            ui.separator();
            let kind = if self.original_cube {
                "GMod"
            } else {
                "Макет"
            };
            ui.colored_label(
                ACCENT,
                format!("{kind}  0.5×0.5×0.5  ·  {:.3} HU", view::extent(cube)),
            )
            .on_hover_text(if self.original_cube {
                "models/hunter/blocks/cube05x05x05.mdl"
            } else {
                "Условный куб. Выберите папку игры для загрузки оригинала."
            });
            load = ui.small_button("Папка GMod…").clicked();
        });
        if load && let Some(dir) = rfd::FileDialog::new().pick_folder() {
            match stl_mdl::reference::load(&dir) {
                Ok(lib) => {
                    self.materials = lib.materials;
                    self.filter.clear();
                    self.error = None;
                    if let Some(scene) = lib.cube {
                        self.reference = Some(scene);
                        self.original_cube = true;
                        self.view.reset();
                    } else {
                        self.error =
                            Some("Материалы загружены. В этой папке куб GMod не найден.".into());
                    }
                }
                Err(e) => self.error = Some(format!("{e:#}")),
            }
        }
        let Some(report) = report else {
            label(
                ui,
                "Предпросмотр STL   ·   Физика и разрез будут доступны после сборки",
            );
            return;
        };
        ui.horizontal_wrapped(|ui| {
            ui.label(format!("{:.1} кг", report.mass_kg));
            ui.separator();
            ui.label(format!("Частей PHY  {}", report.hulls));
            ui.separator();
            ui.colored_label(ACCENT, format!("Проверок  {}", report.verified_probes));
        });
        ui.horizontal(|ui| {
            label(ui, report.method.label());
            if let Some(delta) = report.volume_difference_percent {
                label(ui, format!("Разница объёмов  {delta:.3} %"));
            }
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                let title = if report.warnings.is_empty() {
                    "Отчёт".into()
                } else {
                    format!("Отчёт  ·  замечаний {}", report.warnings.len())
                };
                if ui.button(title).clicked() {
                    self.details = true;
                }
            });
        });
        Window::new("Проверка модели")
            .open(&mut self.details)
            .resizable(false)
            .default_width(430.)
            .show(ui.ctx(), |ui| {
                ui.label(&report.model);
                ui.label(format!("Материал    {}", report.surface));
                if let Some(vmt) = &report.game_material {
                    ui.label(format!("VMT    {vmt}"));
                }
                ui.label(format!(
                    "Треугольники STL / MDL    {} / {}",
                    report.input_triangles, report.render_triangles
                ));
                ui.label(format!(
                    "Масштаб    {:.5} HU на единицу STL",
                    report.hu_per_stl_unit
                ));
                ui.label(format!("Закрытые полости    {}", report.internal_shells));
                if let Some(n) = report.teeth {
                    ui.label(format!("Зубья    {n}"));
                }
                if let Some(r) = report.bore_radius_hu {
                    ui.label(format!("Диаметр отверстия    {:.3} HU", 2. * r));
                }
                if report.sections > 0 {
                    ui.label(format!("Слоёв    {}", report.sections));
                }
                for w in &report.warnings {
                    ui.separator();
                    ui.colored_label(Color32::from_rgb(255, 191, 113), w);
                }
            });
    }
}
fn open(path: &Path, select: bool) -> Result<(), String> {
    if !path.exists() {
        return Err(format!("Не найдено {}", path.display()));
    }
    let path = std::path::absolute(path).map_err(|e| e.to_string())?;
    let mut cmd = Command::new("explorer.exe");
    if select {
        cmd.arg("/select,");
    }
    cmd.arg(path.components().collect::<PathBuf>())
        .spawn()
        .map(|_| ())
        .map_err(|e| e.to_string())
}

impl eframe::App for App {
    fn update(&mut self, ctx: &Context, _: &mut eframe::Frame) {
        self.poll(ctx);
        let dropped: Vec<_> = ctx.input(|i| {
            i.raw
                .dropped_files
                .iter()
                .filter_map(|f| f.path.clone())
                .collect()
        });
        if !dropped.is_empty() {
            self.import(ctx, dropped);
        }
        self.header(ctx);
        self.sidebar(ctx);
        CentralPanel::default()
            .frame(Frame::new().fill(BASE).inner_margin(20))
            .show(ctx, |ui| self.content(ui));
        if ctx.input(|i| !i.raw.hovered_files.is_empty()) {
            let paint = ctx.layer_painter(LayerId::new(Order::Foreground, Id::new("drop")));
            paint.rect_filled(ctx.content_rect(), 0, Color32::from_black_alpha(205));
            paint.text(
                ctx.content_rect().center(),
                Align2::CENTER_CENTER,
                if self.worker.is_none() {
                    "Отпустите, чтобы добавить в список"
                } else {
                    "Отпустите, чтобы добавить в очередь"
                },
                FontId::proportional(25.),
                ACCENT,
            );
        }
    }
}

pub fn run(files: Vec<PathBuf>) -> Result<()> {
    let options = eframe::NativeOptions {
        viewport: ViewportBuilder::default()
            .with_icon(eframe::icon_data::from_png_bytes(include_bytes!(
                "../assets/app.png"
            ))?)
            .with_inner_size([1190., 790.])
            .with_min_inner_size([980., 650.])
            .with_drag_and_drop(true),
        ..Default::default()
    };
    eframe::run_native(
        concat!(
            "STL → MDL   /   Garry’s Mod   ·   ",
            env!("CARGO_PKG_VERSION")
        ),
        options,
        Box::new(move |cc| {
            style(&cc.egui_ctx);
            let mut app = App::default();
            let lib = stl_mdl::reference::installed().unwrap_or_default();
            app.materials = lib.materials;
            let cube = lib.cube;
            app.original_cube = cube.is_some();
            app.reference = Some(cube.unwrap_or_else(stl_mdl::reference::fallback));
            if files.is_empty() {
                match stl_mdl::demo() {
                    Ok(b) => app.demo = Some((b.report, b.scene)),
                    Err(e) => app.error = Some(e.to_string()),
                }
            } else {
                app.import(&cc.egui_ctx, files);
            }
            Ok(Box::new(app))
        }),
    )
    .map_err(|e| anyhow::anyhow!("{e}"))
}
