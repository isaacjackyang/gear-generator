//! Graphical user interface (egui): type selection with illustrations, parameter editor,
//! dimension legend, 3D preview and STEP / STL export.

mod arm;
mod cam;
mod draw2d;
mod editor;
mod legend;
mod section;
mod view3d;
mod wave;
mod window;

use crate::agent;
use crate::calc::{self, Plan};
use crate::model::{Draft, Format, Model};
use crate::params::*;
use crate::render::{encode_png, Scene, View};
use crate::sizing::reachable;
use draw2d::{gear_outlines, type_illustrations, Outline};
use eframe::egui::{self, vec2, Align2, Color32, FontId, RichText, Stroke};
use egui_system_font_provider::SystemFontProvider;
use std::path::{Path, PathBuf};
use std::sync::{mpsc, Arc, Mutex};
use std::time::{Duration, Instant};
use view3d::View3D;

pub use window::run;

/// Start-up options.
#[derive(Default)]
pub struct Options {
    /// Spec to open (default: the single gear example).
    pub spec: Option<GearSpec>,
    /// Save a picture of the window to this PNG file once the model is shown, then quit.
    pub screenshot: Option<PathBuf>,
}

/// What a job in the background has finished, and how many seconds it took.
enum Done {
    /// The model of a version of the parameters, with its picture unless it has too many triangles.
    Model { version: u64, result: Result<(Arc<Model>, Option<Scene>), String>, seconds: f64 },
    Files { result: Result<Vec<PathBuf>, String>, seconds: f64 },
}

/// Runs `job` in the background and sends what it returns.
fn spawn(ctx: &egui::Context, tx: &mpsc::Sender<Done>, job: impl FnOnce() -> Done + Send + 'static) {
    let (tx, ctx) = (tx.clone(), ctx.clone());
    std::thread::spawn(move || {
        let _ = tx.send(job());
        ctx.request_repaint();
    });
}

/// The result of `f` and its duration in seconds. A defect of the program is reported instead of
/// leaving the window waiting forever.
fn timed<T>(f: impl FnOnce() -> Result<T, String>) -> (Result<T, String>, f64) {
    let t0 = Instant::now();
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(f));
    (result.unwrap_or_else(|_| Err("內部錯誤 (internal error)".into())), t0.elapsed().as_secs_f64())
}

pub struct App {
    ctx: egui::Context,
    spec: GearSpec,
    /// Last edited assembly of every kind, so switching types keeps the user's settings.
    stash: Vec<Option<Assembly>>,
    sel: usize,
    /// Teeth and positions of all gears.
    plan: Result<Plan, String>,
    /// What the legend shows instead while something is wrong with bevel gears or a roller cam.
    sketch: Option<Plan>,
    /// The whole design with hubs, shafts, bores and carrier.
    draft: Result<Draft, String>,
    /// Why this computer cannot build the model, if it cannot.
    too_large: Option<String>,
    outlines: Vec<Outline>,
    /// Center distances possible with the given teeth (center distance mode with own teeth).
    reach: Option<(f64, f64)>,
    version: u64,
    /// The version for which a build was started, or which does not need one.
    requested: u64,
    /// The user wants the model although it is large.
    asked: bool,
    building: bool,
    changed_at: Option<Instant>,
    model: Option<Arc<Model>>,
    model_gen: u64,
    build_err: Option<String>,
    build_secs: f64,
    /// File to write as soon as the model is ready.
    waiting: Option<PathBuf>,
    /// Files are being written.
    exporting: bool,
    /// The window gets closed when they are finished.
    leaving: bool,
    tx: mpsc::Sender<Done>,
    rx: mpsc::Receiver<Done>,
    view: View3D,
    last_kind: Option<AssemblyKind>,
    illus: Vec<Vec<Outline>>,
    fmt: Format,
    separate: bool,
    /// Of a strain wave gear only the flexspline is written, in its round shape.
    round_flexspline: bool,
    tol_auto: bool,
    tol: f64,
    /// Helix angle set by the user; until then the usual angle of the tooth type is used.
    helix_edited: Option<f64>,
    /// Legend symbol of the input under the pointer.
    hl: Option<String>,
    status: String,
    status_err: bool,
    /// The dialog about AI agents is open.
    agent_help: bool,
    screenshot: Option<PathBuf>,
    /// Whether the picture of the window could be saved, as soon as this is known.
    shot: Arc<Mutex<Option<Result<(), String>>>>,
    settled_frames: u32,
}

/// Part tabs of each assembly type: (label, part name in the plan).
fn tabs(kind: AssemblyKind) -> &'static [(&'static str, &'static str)] {
    match kind {
        AssemblyKind::RackPinion => &[("小齒輪", "pinion"), ("齒條", "rack")],
        AssemblyKind::Single => &[("外齒輪", "gear")],
        AssemblyKind::Pair => &[("小齒輪 (主動)", "pinion"), ("大齒輪 (從動)", "gear")],
        AssemblyKind::Internal => &[("小齒輪", "pinion"), ("內齒輪", "ring")],
        AssemblyKind::Planetary => &[("太陽輪", "sun"), ("行星輪", "planet_1"), ("內齒輪", "ring"), ("行星架", "carrier")],
        AssemblyKind::Worm => &[("蝸桿 (主動)", "worm"), ("蝸輪 (從動)", "wheel")],
        AssemblyKind::Bevel => &[("小齒輪 (主動)", "pinion"), ("大齒輪 (從動)", "gear")],
        AssemblyKind::RollerCam => &[("凸輪 (主動)", "cam"), ("軸承盤 (從動)", "disc"), ("滾子", "roller")],
        AssemblyKind::StrainWave => {
            &[("柔輪", "flexspline"), ("剛輪", "circular_spline"), ("波產生器 (主動)", "wave_generator"), ("柔性軸承", "bearing")]
        }
        AssemblyKind::StrainWaveLite => {
            &[("柔輪", "flexspline"), ("剛輪", "circular_spline"), ("轉臂 (主動)", "arm"), ("兩個軸承", "bearing")]
        }
    }
}

/// Parameters a type starts with. The center distance is left open: it follows the gears until
/// the user switches to center distance mode.
fn start(kind: AssemblyKind) -> GearSpec {
    let mut spec = example(kind);
    if let Some(sizing) = spec.assembly.sizing_mut() {
        *sizing = Sizing::default();
    }
    spec
}

/// Bevel gears, a roller cam or a strain wave gear about as large as those given, which cannot be made.
fn sketch(spec: &GearSpec) -> Option<Plan> {
    let mut spec = spec.clone();
    if let Assembly::RollerCam { center_distance, cam, disc, rollers } = &mut spec.assembly {
        *center_distance = 0.0;
        (cam.outer_diameter, cam.length, cam.engagement, cam.clearance) = (0.0, 0.0, 0.0, 0.0);
        (disc.outer_diameter, disc.bolts.circle_diameter) = (0.0, 0.0);
        (rollers.gap, rollers.stud_diameter, rollers.chamfer) = (0.0, 0.0, 0.0);
        let bolts = std::mem::take(&mut disc.bolts);
        let without_bolts = calc::plan(&spec);
        if let Assembly::RollerCam { disc, .. } = &mut spec.assembly {
            disc.bolts = bolts;
        }
        let usual = || calc::plan(&example(AssemblyKind::RollerCam));
        return calc::plan(&spec).or(without_bolts).or_else(|_| usual()).ok();
    }
    if let Assembly::StrainWave { flexspline, circular_spline, .. } | Assembly::StrainWaveLite { flexspline, circular_spline, .. } =
        &mut spec.assembly
    {
        // the shape stays, all dimensions are chosen automatically
        *flexspline = Flexspline { teeth: flexspline.teeth, bottom: flexspline.bottom, ..Default::default() };
        *circular_spline = CircularSpline::default();
        match &mut spec.assembly {
            Assembly::StrainWave { generator, bearing, .. } => {
                generator.width = 0.0;
                *bearing = FlexBearing { mode: bearing.mode, ..Default::default() };
            }
            Assembly::StrainWaveLite { arm, bearings, .. } => {
                (arm.length, arm.width, arm.thickness, arm.seat_diameter, arm.pin_length) = (0.0, 0.0, 0.0, 0.0, 0.0);
                arm.spacer = Spacer { enabled: arm.spacer.enabled, ..Default::default() };
                *bearings = ArmBearings { enabled: bearings.enabled, ..Default::default() };
            }
            _ => {}
        }
        let usual = || calc::plan(&example(spec.assembly.kind()));
        return calc::plan(&spec).or_else(|_| usual()).ok();
    }
    let Assembly::Bevel { pinion, gear, .. } = &mut spec.assembly else { return None };
    (pinion.back_thickness, gear.back_thickness) = (0.0, 0.0);
    let with_width = |mut spec: GearSpec| {
        spec.common.face_width = *limits::FACE_WIDTH.start();
        let distance = calc::plan(&spec).ok()?.parts[0].gear.bevel()?.distance;
        spec.common.face_width = distance / 3.0;
        calc::plan(&spec).ok()
    };
    calc::plan(&spec).ok().or_else(|| with_width(spec.clone())).or_else(|| {
        spec.common = Common { module: spec.common.module, ..Common::default() };
        if let Assembly::Bevel { shaft_angle, profile_shift, .. } = &mut spec.assembly {
            (*shaft_angle, *profile_shift) = (90.0, 0.0);
        }
        with_width(spec)
    })
}

const ACCENT: Color32 = Color32::from_rgb(25, 105, 200);
const WARN: Color32 = Color32::from_rgb(176, 110, 0);
const ERR: Color32 = Color32::from_rgb(200, 30, 30);
const OK: Color32 = Color32::from_rgb(20, 130, 60);

impl App {
    pub fn new(ctx: &egui::Context, opts: Options) -> Self {
        let mut app = App::closed(opts);
        app.attach(ctx);
        app
    }

    /// Everything but a window.
    fn closed(opts: Options) -> Self {
        let (tx, rx) = mpsc::channel();
        let mut app = App {
            ctx: egui::Context::default(),
            spec: GearSpec::default(),
            stash: vec![None; AssemblyKind::ALL.len()],
            sel: 0,
            plan: Err(String::new()),
            sketch: None,
            draft: Err(String::new()),
            too_large: None,
            outlines: Vec::new(),
            reach: None,
            version: 0,
            requested: 0,
            asked: false,
            building: false,
            changed_at: None,
            model: None,
            model_gen: 0,
            build_err: None,
            build_secs: 0.0,
            waiting: None,
            exporting: false,
            leaving: false,
            tx,
            rx,
            view: View3D::default(),
            last_kind: None,
            illus: type_illustrations(),
            fmt: Format::Step,
            separate: false,
            round_flexspline: false,
            tol_auto: true,
            tol: 0.02,
            helix_edited: None,
            hl: None,
            status: "就緒。選擇齒輪類型並設定參數，完成後按「匯出」。".into(),
            status_err: false,
            agent_help: false,
            screenshot: opts.screenshot,
            shot: Arc::default(),
            settled_frames: 0,
        };
        app.set_spec(opts.spec.unwrap_or_else(|| start(AssemblyKind::Single)));
        app
    }

    /// Goes on in the window of `ctx`.
    fn attach(&mut self, ctx: &egui::Context) {
        ctx.set_theme(egui::Theme::Light);
        // the texts are in Traditional Chinese on every computer: with the language of the system,
        // as eframe chooses the fonts, some characters would come from other fonts
        ctx.set_font_providers(vec![Arc::new(SystemFontProvider::new().with_locale(Some("zh-TW")))]);
        self.ctx = ctx.clone();
        self.view.forget_picture();
        self.settled_frames = 0;
    }

    pub fn spec(&self) -> &GearSpec {
        &self.spec
    }

    pub fn set_spec(&mut self, spec: GearSpec) {
        self.helix_edited = Some(spec.common.helix_angle).filter(|b| *b > 0.0);
        self.spec = spec;
        self.sel = 0;
        self.on_change();
    }

    /// True when nothing is left to do: the model (or the error) for the current parameters is on
    /// screen, or a large one waits until the user wants it, and all files are written.
    pub fn settled(&self) -> bool {
        !self.building && !self.exporting && self.requested == self.version
    }

    /// Error message for the current parameters, if any.
    pub fn error(&self) -> Option<&str> {
        self.draft.as_ref().err().or(self.build_err.as_ref()).map(String::as_str)
    }

    /// Models that take long are only built when the user asks for them.
    fn is_large(&self) -> bool {
        self.draft.as_ref().is_ok_and(|d| d.cost.is_large())
    }

    fn kind(&self) -> AssemblyKind {
        self.spec.assembly.kind()
    }

    fn tolerance(&self) -> Option<f64> {
        if self.tol_auto { None } else { Some(self.tol) }
    }

    fn on_change(&mut self) {
        self.version += 1;
        self.asked = false;
        self.build_err = None;
        self.plan = calc::plan(&self.spec);
        self.draft = self.plan.clone().and_then(|p| Draft::of(&self.spec, p, self.tolerance()));
        self.too_large = self.draft.as_ref().ok().and_then(|d| d.cost.check().err());
        if self.is_large() {
            // the former model would be mistaken for the new one, and it may need the memory
            self.model = None;
            self.view.clear();
        }
        if self.waiting.take().is_some() {
            self.set_status("參數已更改，已取消匯出", true);
        }
        self.sketch = if self.plan.is_err() { sketch(&self.spec) } else { None };
        let tol = (self.spec.scale() * 0.005).max(0.002);
        let drawn = self.plan.as_ref().ok().or(self.sketch.as_ref());
        self.outlines = drawn.map_or(Vec::new(), |p| gear_outlines(p, tol).unwrap_or_default());
        let own_teeth = |s: &Sizing| s.mode == SizingMode::CenterDistance && s.keep_teeth;
        self.reach = self.spec.assembly.sizing().is_some_and(own_teeth).then(|| reachable(&self.spec)).flatten();
        self.changed_at = Some(Instant::now());
    }

    fn model_current(&self) -> Option<&Arc<Model>> {
        self.model.as_ref().filter(|_| self.model_gen == self.version && self.build_err.is_none())
    }

    fn poll(&mut self) {
        while let Ok(done) = self.rx.try_recv() {
            match done {
                Done::Model { version, result, seconds } => {
                    self.building = false;
                    if version == self.version {
                        self.show(result, seconds);
                    }
                }
                Done::Files { result, seconds } => {
                    self.exporting = false;
                    match result {
                        Ok(files) => {
                            let list: Vec<String> = files.iter().map(|p| p.display().to_string()).collect();
                            self.set_status(format!("已匯出 {} 個檔案 ({seconds:.1} s): {}", files.len(), list.join(" , ")), false);
                        }
                        Err(e) => {
                            self.leaving = false;
                            self.set_status(format!("匯出失敗: {e}"), true);
                        }
                    }
                }
            }
        }
    }

    /// Takes over the finished model of the current parameters.
    fn show(&mut self, result: Result<(Arc<Model>, Option<Scene>), String>, seconds: f64) {
        self.model_gen = self.version;
        let waiting = self.waiting.take();
        match result {
            Ok((model, scene)) => {
                let kind = model.spec.assembly.kind();
                match scene {
                    Some(scene) => self.view.set_scene(scene, self.last_kind != Some(kind)),
                    None => self.view.clear(),
                }
                self.last_kind = Some(kind);
                self.build_secs = seconds;
                if let Some(path) = waiting {
                    self.write_files(model.clone(), path);
                }
                self.model = Some(model);
            }
            Err(e) => {
                if waiting.is_some() {
                    self.set_status(format!("匯出失敗: {e}"), true);
                }
                self.build_err = Some(e);
            }
        }
    }

    fn schedule(&mut self) {
        if self.building || self.requested == self.version {
            return;
        }
        if self.draft.is_err() || self.is_large() && !self.asked {
            // the error is shown instead, or how large the model would be
            self.requested = self.version;
            return;
        }
        let Some(t) = self.changed_at else { return };
        let wait = Duration::from_millis(220).saturating_sub(t.elapsed());
        if wait.is_zero() {
            self.build();
        } else {
            self.ctx.request_repaint_after(wait);
        }
    }

    /// Builds a large model, too.
    fn ask(&mut self) {
        self.asked = true;
        self.requested = 0;
        self.ctx.request_repaint();
    }

    /// Builds the model of the current parameters in the background.
    fn build(&mut self) {
        let Ok(draft) = self.draft.clone() else { return };
        let version = self.version;
        self.requested = version;
        self.building = true;
        spawn(&self.ctx, &self.tx, move || {
            let shown = draft.cost.can_be_shown();
            let (result, seconds) = timed(|| {
                let model = draft.build()?;
                let scene = shown.then(|| Scene::from_model(&model));
                Ok((Arc::new(model), scene))
            });
            Done::Model { version, result, seconds }
        });
    }

    fn switch_kind(&mut self, k: AssemblyKind) {
        let cur = self.kind();
        if cur == k {
            return;
        }
        let idx = |k: AssemblyKind| AssemblyKind::ALL.iter().position(|x| *x == k).unwrap();
        self.stash[idx(cur)] = Some(self.spec.assembly.clone());
        self.spec.assembly = self.stash[idx(k)].take().unwrap_or_else(|| start(k).assembly);
        self.sel = 0;
    }

    fn set_status(&mut self, msg: impl Into<String>, err: bool) {
        self.status = msg.into();
        self.status_err = err;
    }

    // ---------------------------------------------------------------- files

    fn load_spec(&mut self) {
        let Some(p) = rfd::FileDialog::new().set_title("開啟參數檔").add_filter("齒輪參數 JSON", &["json"]).pick_file() else {
            return;
        };
        match agent::read_spec(&p) {
            Ok(s) => {
                self.set_spec(s);
                self.set_status(format!("已載入 {}", p.display()), false);
            }
            Err(e) => self.set_status(format!("無法讀取參數檔: {e}"), true),
        }
    }

    fn save_spec(&mut self) {
        let name = format!("{}.json", self.kind().key());
        let Some(p) = rfd::FileDialog::new()
            .set_title("儲存參數檔")
            .add_filter("齒輪參數 JSON", &["json"])
            .set_file_name(&name)
            .save_file()
        else {
            return;
        };
        match agent::write_spec(&self.spec, &p) {
            Ok(()) => self.set_status(format!("已儲存 {}", p.display()), false),
            Err(e) => self.set_status(format!("無法儲存: {e}"), true),
        }
    }

    /// Why nothing can be exported now.
    fn export_blocked(&self) -> Option<&str> {
        if self.exporting || self.waiting.is_some() {
            Some("正在匯出")
        } else if self.error().is_some() {
            Some("請先修正參數錯誤")
        } else if self.too_large.is_some() {
            self.too_large.as_deref()
        } else if self.model_current().is_none() && !self.is_large() {
            Some("模型計算中")
        } else {
            None
        }
    }

    /// The choice stays while another type without a flexspline is shown, but means nothing there.
    fn only_flexspline(&self) -> bool {
        self.round_flexspline && self.kind().has_flexspline()
    }

    fn export(&mut self) {
        let (filter, exts): (&str, &[&str]) = match self.fmt {
            Format::Step => ("STEP (AP214)", &["step", "stp"]),
            Format::Stl => ("STL (binary)", &["stl"]),
        };
        let stem = if self.only_flexspline() { "flexspline_round" } else { self.kind().key() };
        let name = format!("{stem}.{}", self.fmt.ext());
        let Some(path) = rfd::FileDialog::new().set_title("匯出").add_filter(filter, exts).set_file_name(&name).save_file() else {
            return;
        };
        self.export_to(&path);
    }

    /// Writes the current model to `path` in the selected format, in the background. A large model
    /// is built first if that has not happened yet.
    pub fn export_to(&mut self, path: &Path) {
        if let Some(why) = self.export_blocked() {
            self.set_status(format!("無法匯出：{why}"), true);
        } else if let Some(model) = self.model_current().cloned() {
            self.write_files(model, path.into());
        } else {
            self.set_status("先產生模型，接著匯出…", false);
            self.waiting = Some(path.into());
            self.ask();
        }
    }

    fn write_files(&mut self, model: Arc<Model>, path: PathBuf) {
        self.exporting = true;
        self.set_status(format!("正在匯出 {} …", path.display()), false);
        let (format, separate, only_flexspline) = (self.fmt, self.separate, self.only_flexspline());
        spawn(&self.ctx, &self.tx, move || {
            let (result, seconds) = timed(|| {
                if only_flexspline { model.export_round_flexspline(&path, format) } else { model.export(&path, format, separate) }
            });
            Done::Files { result, seconds }
        });
    }

    // ---------------------------------------------------------------- panels

    fn top_bar(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.add_space(4.0);
            ui.label(RichText::new("齒輪產生器").size(20.0).strong());
            ui.label(RichText::new("Gear Generator · 漸開線 · STEP / STL").weak());
            ui.separator();
            if ui.button("開啟參數…").on_hover_text("載入參數檔 (JSON，與命令列、AI agent 相同格式)").clicked() {
                self.load_spec();
            }
            if ui.button("儲存參數…").on_hover_text("將目前設定存成參數檔 (JSON)，命令列、AI agent 也能使用").clicked() {
                self.save_spec();
            }
            if ui.button("重設此類型").on_hover_text("恢復為此類型的預設範例").clicked() {
                self.set_spec(start(self.kind()));
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.add_space(6.0);
                if ui.button("AI agent…").on_hover_text("讓 AI agent 透過 MCP 使用本程式").clicked() {
                    self.agent_help = true;
                }
            });
        });
    }

    /// How an AI agent starts this program.
    fn agent_dialog(&mut self, ctx: &egui::Context) {
        let frame = egui::Frame::popup(&ctx.global_style()).inner_margin(16);
        let r = egui::Modal::new(egui::Id::unique("agent")).frame(frame).show(ctx, |ui| {
            ui.set_width(660.0);
            ui.label(RichText::new("讓 AI agent 使用本程式").size(18.0).strong());
            ui.label("AI agent 可以透過 MCP 計算尺寸、看預覽圖、開啟與儲存參數檔，並輸出 STEP 或 STL。");
            let [settings, command] = agent::connection();
            for (title, hint, text, copy) in [
                ("MCP 設定檔", "加入後重新啟動 agent。Claude Desktop：Settings → Developer → Edit Config", settings, "複製設定"),
                ("Claude Code", "在終端機執行一次", command, "複製指令"),
            ] {
                ui.add_space(10.0);
                ui.horizontal(|ui| {
                    ui.label(RichText::new(title).size(15.0).strong());
                    ui.weak(hint);
                });
                egui::Frame::new().fill(ui.visuals().faint_bg_color).inner_margin(8).corner_radius(4).show(ui, |ui| {
                    ui.set_width(ui.available_width());
                    ui.label(RichText::new(&text).monospace());
                });
                if ui.button(copy).clicked() {
                    ui.ctx().copy_text(text);
                    self.set_status("已複製到剪貼簿", false);
                }
            }
            ui.add_space(10.0);
            ui.weak("搬移這個程式或更改檔名後，請更新設定裡的路徑。");
            ui.vertical_centered(|ui| ui.button("關閉").clicked()).inner
        });
        if r.inner || r.should_close() {
            self.agent_help = false;
        }
    }

    fn status_bar(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            let col = if self.status_err { ERR } else { ui.visuals().text_color() };
            ui.label(RichText::new(&self.status).color(col));
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if self.exporting {
                    ui.label("匯出中…");
                    ui.add(egui::Spinner::new());
                } else if self.building || self.requested != self.version && self.draft.is_ok() {
                    ui.label("模型計算中…");
                    ui.add(egui::Spinner::new());
                } else if let Some(m) = self.model_current() {
                    let pieces = m.pieces();
                    let triangles: usize = pieces.iter().map(|p| p.mesh.triangle_count()).sum();
                    ui.label(
                        RichText::new(format!(
                            "✔ 模型就緒：{} 個零件 · {triangles} 三角面 · 網格精度 {:.3} mm · {:.2} s",
                            pieces.len(),
                            m.tolerance,
                            self.build_secs
                        ))
                        .color(OK),
                    );
                }
            });
        });
    }

    fn view_ui(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.label(RichText::new("3D 預覽").size(15.0).strong());
            // the disc of a roller cam lies flat
            let names = match self.kind() {
                AssemblyKind::RollerCam => ["立體", "另一側", "由下方", "由上方", "正面"],
                _ => ["立體", "另一側", "左端面", "右端面", "側面"],
            };
            for (label, v) in names.into_iter().zip([View::Iso, View::IsoBack, View::Left, View::Right, View::Side]) {
                if ui.button(label).clicked() {
                    self.view.look(v);
                }
            }
            ui.checkbox(&mut self.view.show_edges, "邊線");
        });
        let rect = self.view.ui(ui).rect;
        let painter = ui.painter_at(rect);
        let weak = ui.visuals().weak_text_color();
        if self.view.scene().is_some() {
            let hint = "左鍵旋轉 · 右鍵平移 · 滾輪縮放 · 雙擊重設";
            painter.text(rect.right_bottom() - vec2(10.0, 8.0), Align2::RIGHT_BOTTOM, hint, FontId::proportional(12.0), weak);
        }
        if let Some(e) = self.error() {
            let stale = if self.view.scene().is_some() { "\n(畫面為上一個有效的模型)" } else { "" };
            let galley = painter.layout(format!("✖ {e}{stale}"), FontId::proportional(15.0), ERR, rect.width() - 60.0);
            let r = egui::Rect::from_min_size(rect.left_top() + vec2(16.0, 14.0), galley.size());
            painter.rect(r.expand(8.0), 6.0, Color32::from_rgb(255, 240, 240), Stroke::new(1.0, ERR), egui::StrokeKind::Middle);
            painter.galley(r.min, galley, ERR);
        } else if self.view.scene().is_none() && self.is_large() {
            self.large_model_card(ui, rect);
        } else if self.building || self.requested != self.version {
            painter.text(rect.right_top() + vec2(-14.0, 14.0), Align2::RIGHT_TOP, "計算中…", FontId::proportional(15.0), weak);
        }
    }

    /// Instead of the picture: how large the model is, and what can be done.
    fn large_model_card(&mut self, ui: &mut egui::Ui, rect: egui::Rect) {
        let Ok(draft) = &self.draft else { return };
        let built = self.model_current().is_some();
        let (title, text) = match &self.too_large {
            _ if built => ("模型已產生", format!("三角面太多，不顯示 3D 畫面，可以直接匯出。\n{}", draft.cost.describe())),
            _ if self.asked => ("正在產生模型…", draft.cost.describe()),
            Some(why) => ("這台電腦無法產生實體", why.clone()),
            None => ("大型模型", format!("{}\n按下按鈕後才開始產生；直接按「匯出」也可以。", draft.cost.describe())),
        };
        let possible = !built && !self.asked && self.too_large.is_none();
        let width = (rect.width() - 60.0).clamp(120.0, 460.0);
        let place = egui::Rect::from_center_size(rect.center(), vec2(width, 0.9 * rect.height()));
        let mut clicked = false;
        ui.scope_builder(egui::UiBuilder::new().max_rect(place).layout(egui::Layout::top_down(egui::Align::Center)), |ui| {
            ui.add_space(0.22 * rect.height());
            egui::Frame::popup(ui.style()).inner_margin(14).show(ui, |ui| {
                ui.label(RichText::new(title).size(17.0).strong());
                ui.add_space(4.0);
                ui.label(text);
                if possible {
                    ui.add_space(8.0);
                    clicked = ui.add_sized([160.0, 32.0], egui::Button::new(RichText::new("產生模型").size(15.0).strong())).clicked();
                }
            });
        });
        if clicked {
            self.ask();
        }
    }

    /// Keeps the window open until all files are complete, unless the user insists.
    fn finish_files_first(&mut self) {
        let busy = self.exporting || self.waiting.is_some();
        if self.leaving && !busy {
            self.ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        } else if busy && !self.leaving && self.ctx.input(|i| i.viewport().close_requested()) {
            self.leaving = true;
            self.ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
            self.set_status("正在匯出，完成後會自動關閉視窗；再關閉一次會中斷匯出", true);
        }
    }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        self.poll();
        let before = (self.spec.clone(), self.tol_auto, self.tol);

        egui::Panel::top("top").show(ui, |ui| {
            ui.add_space(4.0);
            self.top_bar(ui);
            ui.add_space(2.0);
        });
        egui::Panel::bottom("status").show(ui, |ui| {
            ui.add_space(2.0);
            self.status_bar(ui);
            ui.add_space(2.0);
        });
        self.hl = None;
        let w = ui.available_width();
        let legend_w = (0.255 * w).clamp(320.0, 376.0);
        egui::Panel::left("params").resizable(true).default_size(384.0).min_size(370.0).show(ui, |ui| self.editor_panel(ui));
        egui::Panel::right("legend").resizable(true).default_size(legend_w).min_size(300.0).show(ui, |ui| {
            egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| self.legend_panel(ui));
        });
        egui::Panel::bottom("results").resizable(true).default_size(184.0).min_size(60.0).show(ui, |ui| self.results_panel(ui));
        egui::CentralPanel::default().show(ui, |ui| self.view_ui(ui));

        if (self.spec.clone(), self.tol_auto, self.tol) != before {
            self.on_change();
        }
        if self.agent_help {
            self.agent_dialog(&ctx);
        }
        self.schedule();
        self.finish_files_first();
        self.self_portrait(&ctx);
    }
}

impl App {
    /// `--screenshot`: once everything is on screen, save the window contents and quit.
    fn self_portrait(&mut self, ctx: &egui::Context) {
        let Some(path) = &self.screenshot else { return };
        if self.shot.lock().unwrap().is_some() {
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            return;
        }
        self.settled_frames = if self.settled() { self.settled_frames + 1 } else { 0 };
        ctx.request_repaint();
        if self.settled_frames != 10 {
            return;
        }
        let (path, shot, ctx2) = (path.clone(), self.shot.clone(), ctx.clone());
        ctx.request_screenshot(move |img| {
            let [w, h] = img.resolution();
            let data: Vec<u8> = img.pixels().iter().flat_map(|c| c.to_array()).collect();
            let saved = encode_png(w, h, &data, true).and_then(|b| std::fs::write(&path, b).map_err(|e| e.to_string()));
            *shot.lock().unwrap() = Some(saved.map_err(|e| format!("{}: {e}", path.display())));
            ctx2.request_repaint();
        });
    }

    /// After the window has been closed: has the picture been saved, if one was wanted?
    fn portrait_result(&mut self) -> Result<(), String> {
        let missing = || Err("視窗在存圖前就關閉了 (the window was closed before the picture was saved)".into());
        self.shot.lock().unwrap().take().unwrap_or_else(|| if self.screenshot.is_some() { missing() } else { Ok(()) })
    }
}
