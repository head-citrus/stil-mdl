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
use stl_mdl::{Report, Settings, Stage, output::batch, readback::Scene};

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
    v.selection.stroke = Stroke::new(1., ACCENT);
    v.widgets.inactive.weak_bg_fill = Color32::from_rgb(42, 55, 72);
    v.widgets.hovered.weak_bg_fill = Color32::from_rgb(54, 77, 91);
    v.widgets.hovered.bg_stroke = Stroke::new(1., ACCENT);
    v.widgets.noninteractive.bg_stroke = Stroke::new(1., Color32::from_rgb(45, 59, 76));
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
    p.add(Shape::closed_line(pts.clone(), Stroke::new(2., ACCENT)));
    for i in [1, 3, 5] {
        p.line_segment([c, pts[i]], Stroke::new(2., ACCENT));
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
        } else {
            files.push(p);
        }
    }
    files.sort();
    files.dedup();
    ensure!(!files.is_empty(), "В папке нет файлов STL.");
    Ok(files)
}

type Preview = (Report, Scene);
enum Event {
    Progress(usize, Stage),
    Item(usize, Result<Preview>),
    End(Result<PathBuf>),
}
#[derive(Default)]
struct App {
    demo: Option<Preview>,
    files: Vec<PathBuf>,
    results: Vec<Option<Result<Preview>>>,
    selected: usize,
    progress: Option<(usize, Stage)>,
    worker: Option<Receiver<Event>>,
    destination: Option<PathBuf>,
    addon: Option<PathBuf>,
    error: Option<String>,
    search: String,
    errors_only: bool,
    view: view::View,
    details: bool,
}

impl App {
    fn launch(&mut self, ctx: &Context, paths: Vec<PathBuf>) {
        if self.worker.is_some() {
            return;
        }
        let files = match gather(paths) {
            Ok(f) => f,
            Err(e) => {
                self.error = Some(format!("{e:#}"));
                return;
            }
        };
        let dir = self
            .destination
            .clone()
            .unwrap_or_else(|| default_target(&files[0]));
        self.files = files.clone();
        self.results = (0..files.len()).map(|_| None).collect();
        self.addon = None;
        self.error = None;
        self.progress = None;
        self.selected = 0;
        self.details = false;
        self.errors_only = false;
        self.search.clear();
        self.view.reset();
        let (tx, rx) = mpsc::channel();
        self.worker = Some(rx);
        let ctx = ctx.clone();
        thread::spawn(move || {
            let send = |event| {
                let _ = tx.send(event);
                ctx.request_repaint();
            };
            let result = batch(
                &files,
                &dir,
                Settings::default(),
                |i, s| send(Event::Progress(i, s)),
                |i, r| send(Event::Item(i, r)),
            );
            send(Event::End(result));
        });
    }

    fn poll(&mut self) {
        while let Some(rx) = &self.worker {
            match rx.try_recv() {
                Ok(Event::Progress(i, stage)) => self.progress = Some((i, stage)),
                Ok(Event::Item(i, result)) => {
                    if i == self.selected {
                        self.view.reset();
                    }
                    self.results[i] = Some(result);
                }
                Ok(Event::End(result)) => {
                    match result {
                        Ok(path) => self.addon = Some(path),
                        Err(e) => self.error = Some(format!("{e:#}")),
                    }
                    self.worker = None;
                    self.progress = None;
                }
                Err(mpsc::TryRecvError::Empty) => break,
                Err(_) => {
                    self.worker = None;
                    self.progress = None;
                    self.error = Some("Сборка остановилась.".into());
                }
            }
        }
    }

    fn header(&mut self, ctx: &Context) {
        TopBottomPanel::top("head")
            .frame(
                Frame::new()
                    .fill(SIDE)
                    .inner_margin(Margin::symmetric(20, 14)),
            )
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    logo(ui);
                    ui.label(RichText::new("STL-MDL").size(23.).strong());
                    ui.separator();
                    ui.colored_label(DIM, "Garry’s Mod");
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        ui.add_enabled_ui(self.worker.is_none(), |ui| {
                            if primary(ui, "+  Выбрать STL")
                                && let Some(paths) = rfd::FileDialog::new()
                                    .add_filter("STL", &["stl"])
                                    .pick_files()
                            {
                                self.launch(ctx, paths);
                            }
                            if ui.button("Загрузить папку").clicked()
                                && let Some(path) = rfd::FileDialog::new().pick_folder()
                            {
                                self.launch(ctx, vec![path]);
                            }
                        });
                    });
                });
            });
    }

    fn sidebar(&mut self, ctx: &Context) {
        SidePanel::left("queue")
            .resizable(false)
            .exact_width(290.)
            .frame(Frame::new().fill(SIDE).inner_margin(18))
            .show(ctx, |ui| {
                let n = self.files.len();
                let bad = self.results.iter().flatten().filter(|x| x.is_err()).count();
                let done = self.results.iter().flatten().count() - bad;
                ui.horizontal(|ui| {
                    ui.heading(if n == 0 {
                        "Новая сборка"
                    } else {
                        "Модели"
                    });
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        if n > 0 {
                            ui.colored_label(ACCENT, format!("{done} / {n}"));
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
                    ui.add_space(4.);
                    ui.colored_label(
                        DIM,
                        "Выберите сразу все детали. Они автоматически соберутся в один аддон.",
                    );
                    ui.add_space(16.);
                    ui.separator();
                    for (i, s) in [
                        "Чтение геометрии",
                        "Построение коллизии",
                        "Проверка MDL и PHY",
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
                    let p = self
                        .progress
                        .map_or((done + bad) as f32, |(i, s)| i as f32 + s.fraction());
                    ui.add(
                        ProgressBar::new(p / n as f32)
                            .fill(ACCENT)
                            .desired_height(5.),
                    );
                    if let Some((i, stage)) = self.progress {
                        label(ui, format!("{}  ·  {}", i + 1, stage.label()));
                    } else if self.addon.is_some() {
                        ui.colored_label(ACCENT, "Аддон сохранён");
                        if let Some(dir) = &self.addon {
                            let path = dir.display().to_string();
                            ui.add(
                                Label::new(RichText::new(&path).size(12.).color(DIM)).truncate(),
                            )
                            .on_hover_text(path);
                        }
                    }
                    if bad > 0 {
                        ui.toggle_value(&mut self.errors_only, format!("Только ошибки  ·  {bad}"));
                    }
                    if n > 5 {
                        ui.add(
                            TextEdit::singleline(&mut self.search)
                                .hint_text("Найти модель…")
                                .desired_width(f32::INFINITY),
                        );
                    }
                    ui.separator();
                    let query = self.search.to_lowercase();
                    let height = (ui.available_height() - 170.).max(60.);
                    ScrollArea::vertical()
                        .max_height(height)
                        .auto_shrink([false, true])
                        .show(ui, |ui| {
                            for (i, file) in self.files.iter().enumerate() {
                                let name = file.file_name().unwrap_or_default().to_string_lossy();
                                let result = self.results[i].as_ref();
                                if self.errors_only && !result.is_some_and(Result::is_err)
                                    || !name.to_lowercase().contains(&query)
                                {
                                    continue;
                                }
                                let color = match result {
                                    Some(Ok(_)) => ACCENT,
                                    Some(Err(_)) => BAD,
                                    None if self.progress.is_some_and(|p| p.0 == i) => {
                                        Color32::YELLOW
                                    }
                                    _ => DIM,
                                };
                                ui.horizontal(|ui| {
                                    let (r, _) =
                                        ui.allocate_exact_size(vec2(10., 34.), Sense::hover());
                                    ui.painter().circle_filled(r.center(), 3.5, color);
                                    let b = Button::selectable(self.selected == i, name.as_ref())
                                        .right_text("")
                                        .truncate()
                                        .min_size(vec2(ui.available_width(), 34.));
                                    if ui
                                        .add(b)
                                        .on_hover_text(file.display().to_string())
                                        .clicked()
                                    {
                                        self.selected = i;
                                        self.view.reset();
                                    }
                                });
                            }
                        });
                }
                ui.with_layout(Layout::bottom_up(Align::Min), |ui| {
                    ui.add_enabled_ui(self.worker.is_none(), |ui| {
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
                    if !self.files.is_empty()
                        && self.worker.is_none()
                        && ui.button("Собрать заново").clicked()
                    {
                        self.launch(ctx, self.files.clone());
                    }
                    ui.separator();
                });
            });
    }

    fn content(&mut self, ui: &mut Ui) {
        let demo = self.files.is_empty();
        let selected = self.results.get(self.selected).and_then(Option::as_ref);
        let name = self
            .files
            .get(self.selected)
            .and_then(|f| f.file_name())
            .map(|f| f.to_string_lossy().to_string())
            .unwrap_or_else(|| "Предпросмотр".into());
        ui.horizontal(|ui| {
            if let Some(dir) = &self.addon {
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    if primary(ui, "Открыть аддон") {
                        self.error = open(dir, false).err();
                    }
                    if let Some(Ok((r, _))) = selected
                        && ui.button("Показать MDL").clicked()
                    {
                        self.error = open(&dir.join(&r.model), true).err();
                    }
                    ui.with_layout(Layout::left_to_right(Align::Center), |ui| {
                        ui.add(Label::new(RichText::new(&name).size(21.).strong()).truncate());
                    });
                });
            } else {
                ui.add(Label::new(RichText::new(&name).size(21.).strong()).truncate());
            }
        });
        if let Some(error) = self.error.clone() {
            ui.horizontal_wrapped(|ui| {
                if ui.small_button("×").clicked() {
                    self.error = None;
                }
                ui.colored_label(BAD, error);
            });
        }
        let preview = if demo {
            self.demo.as_ref()
        } else {
            selected.and_then(|s| s.as_ref().ok())
        };
        let Some((report, scene)) = preview else {
            ui.add_space(32.);
            if let Some(Err(e)) = selected {
                ui.colored_label(BAD, format!("{e:#}"));
            } else if self.worker.is_some() {
                ui.spinner();
                ui.label("Идёт сборка. Готовые модели можно выбрать в списке.");
            }
            return;
        };
        if let Some(dir) = &self.addon {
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
        self.view.toolbar(ui);
        ui.add_space(1.);
        let available = ui.available_size();
        ui.allocate_ui(vec2(available.x, (available.y - 82.).max(64.)), |ui| {
            self.view.show(ui, scene, report.rgb, demo)
        });
        ui.horizontal_wrapped(|ui| {
            let [x, y, z] = report.dimensions_hu;
            ui.label(format!("{x:.1} × {y:.1} × {z:.1} HU"));
            ui.separator();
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
        self.poll();
        let dropped: Vec<_> = ctx.input(|i| {
            i.raw
                .dropped_files
                .iter()
                .filter_map(|f| f.path.clone())
                .collect()
        });
        if !dropped.is_empty() {
            if self.worker.is_some() {
                self.error =
                    Some("Дождитесь окончания текущей сборки и повторите загрузку.".into());
            } else {
                self.launch(ctx, dropped);
            }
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
                    "Отпустите для сборки одного аддона"
                } else {
                    "Дождитесь окончания сборки"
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
            if files.is_empty() {
                match stl_mdl::demo() {
                    Ok(b) => app.demo = Some((b.report, b.scene)),
                    Err(e) => app.error = Some(e.to_string()),
                }
            } else {
                app.launch(&cc.egui_ctx, files);
            }
            Ok(Box::new(app))
        }),
    )
    .map_err(|e| anyhow::anyhow!("{e}"))
}
