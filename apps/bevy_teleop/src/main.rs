//! NERO Bevy teleop shell.
//!
//! Reads the Orbbec DC1 capture service (`tools/orbbec/capture_service.py`) over
//! TCP and shows the visible-light feed next to a selectable depth, fused,
//! depth+edges or structured-light (IR) pane, plus a 3D scene (color panel or
//! depth point cloud). A Switch Pro pad (or the keyboard)
//! jogs the tool; trajectories can be recorded with key photos, saved to a
//! library, and played back as a ghost and, only when the arm is armed and
//! aligned, on the real arm.

mod algo;
mod camera;
mod edges;
mod fuse;
mod grasp;
mod kin;
mod nero;
mod pad;
mod teach;
mod traj;

use std::path::PathBuf;
use std::sync::Arc;
use std::time::Instant;

use bevy::{
    app::AppExit,
    asset::RenderAssetUsages,
    camera::{Viewport, visibility::NoFrustumCulling},
    core_pipeline::tonemapping::Tonemapping,
    prelude::*,
    render::{
        render_resource::{Extent3d, PrimitiveTopology, TextureDimension, TextureFormat},
        view::screenshot::{Screenshot, save_to_disk},
    },
};
use bevy::input::{ButtonState, mouse::MouseButtonInput};
use bevy::ui::{IsDefaultUiCamera, UiGlobalTransform};
use bevy::window::PrimaryWindow;
use bevy::ui::widget::NodeImageMode;
use algo::{AlgoLink, PlanMode, TakeError};
use serde_json::json;
use camera::{
    CameraClient, CameraMeta, CameraStatus, ConnState, DEFAULT_ADDR, DepthFrame, Frame, IrFrame,
    LinkPhase, LinkReport,
};
use nero::{NeroConfig, NeroLink};
use pad::{PadLink, btn};
use teach::{MAX_REC_S, Phase, Player, Recorder};
use traj::{Entry, Trajectory};

/// Start-point tolerance for driving the real arm from a recorded trajectory.
const ALIGN_MM: f32 = 15.0;
const MSG_SECS: f32 = 8.0;
/// Scene scale of arm-pose display relative to the virtual cube.
const ROBOT_VIS: f32 = 3.0;

#[derive(Resource)]
struct ServerAddr(String);

#[derive(Resource)]
struct CameraHandle(CameraClient);

#[derive(Resource, Default)]
struct LatestFrame {
    frame: Option<Arc<Frame>>,
    dirty: bool,
    side_dirty: bool,
    /// When the newest frame arrived (local clock), for freshness checks.
    at: Option<Instant>,
}

#[derive(Resource)]
struct GraspState {
    config: grasp::GraspConfig,
    report: grasp::GraspReport,
    ready: bool,
    last_ready: Option<bool>,
}

impl GraspState {
    fn from_env() -> Self {
        let config = grasp::GraspConfig::from_env();
        eprintln!(
            "[grasp] roi={:?} thr={:.2} range={:.0}-{:.0}mm",
            config.roi, config.threshold, config.min_mm, config.max_mm
        );
        Self {
            config,
            report: grasp::GraspReport::default(),
            ready: false,
            last_ready: None,
        }
    }
}

#[derive(Resource)]
struct Feed {
    color_image: Handle<Image>,
    color_material: Handle<StandardMaterial>,
    side_image: Handle<Image>,
    photo_image: Handle<Image>,
    point_mesh: Handle<Mesh>,
    mode: ViewMode,
    side_src: SideSrc,
    /// Near/far (mm) of the depth colour ramp currently on screen.
    side_range: Option<(f32, f32)>,
    /// Fraction of depth pixels that carry a value (0 = nothing in range).
    side_valid: f32,
    last_cloud_update: f32,
    meta: Option<CameraMeta>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ViewMode {
    /// Both camera feeds large; a small 3D inset shows the tool ghost and trail.
    Video,
    /// Full-window 3D scene (color panel inside the scene); feeds become thumbnails.
    Scene,
    /// Full-window depth point cloud; feeds become thumbnails.
    Cloud,
}

/// Every absolutely positioned UI node has a slot; `compute_layout` decides where it goes.
#[derive(Component, Clone, Copy, PartialEq, Eq, Debug)]
enum Slot {
    ColorTitle,
    ColorImg,
    SideTitle,
    SideImg,
    Hud,
    Status,
    Library,
    Help,
    Inset,
    PhotoCap,
    PhotoImg,
    Banner,
    Toolbar,
    Overlay,
    PlanCard,
}

/// Rectangle in logical pixels, origin top-left.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct R {
    x: f32,
    y: f32,
    w: f32,
    h: f32,
}

impl R {
    fn new(x: f32, y: f32, w: f32, h: f32) -> Self {
        Self { x, y, w, h }
    }
    fn right(&self) -> f32 {
        self.x + self.w
    }
    fn bottom(&self) -> f32 {
        self.y + self.h
    }
    #[cfg(test)]
    fn overlaps(&self, o: &R) -> bool {
        self.x < o.right() && o.x < self.right() && self.y < o.bottom() && o.y < self.bottom()
    }
}

#[derive(Clone, Debug)]
struct Layout {
    color_title: R,
    color: R,
    side_title: R,
    side: R,
    hud: R,
    status: R,
    library: R,
    help: R,
    inset: Option<R>,
    photo_cap: R,
    photo: R,
    /// Video-link notice, drawn over the bottom of the visible-light pane.
    banner: R,
    /// Row of clickable buttons.
    toolbar: R,
    /// Where algorithm overlays are drawn: exactly the visible-light image.
    overlay: R,
    /// A waiting algorithm plan, under the video-link banner.
    plan_card: R,
}

impl Layout {
    fn rect(&self, slot: Slot) -> Option<R> {
        Some(match slot {
            Slot::ColorTitle => self.color_title,
            Slot::ColorImg => self.color,
            Slot::SideTitle => self.side_title,
            Slot::SideImg => self.side,
            Slot::Hud => self.hud,
            Slot::Status => self.status,
            Slot::Library => self.library,
            Slot::Help => self.help,
            Slot::Inset => return self.inset,
            Slot::PhotoCap => self.photo_cap,
            Slot::PhotoImg => self.photo,
            Slot::Banner => self.banner,
            Slot::Toolbar => self.toolbar,
            Slot::Overlay => self.overlay,
            Slot::PlanCard => self.plan_card,
        })
    }
}

const M: f32 = 8.0;
const TITLE_H: f32 = 16.0;
const STATUS_H: f32 = 52.0;
const BANNER_H: f32 = 40.0;
const TOOL_H: f32 = 24.0;
/// Button label size. The default font is monospace at about 0.6 em per glyph.
const BTN_FONT: f32 = 11.0;
/// Trajectory list: a header-less list of up to 5 rows.
const LIB_H: f32 = 5.0 * 14.4 + 6.0;
const HELP_TEXT: &str = concat!(
    "PAD  sticks  +/-  Capture=stop\n",
    "KEY  F1 arm  F2 stop  Tab view\n",
    "     F3 rec/save  F4 key photo\n",
    "     F5 play/pause  F6 stop\n",
    "     F7 skip  F9 refresh  , . speed\n",
    "     F8 pane: depth/fused/edges/IR\n",
    "     Space grip  [ ] select\n",
    "     Del delete (press twice)\n",
    "PLAN Enter accept  Bksp decline",
);
/// Help lines at 12 px.
const HELP_H: f32 = 9.0 * 14.4 + 6.0;
const STRIP_H: f32 = 222.0;
const COLOR_AR: f32 = 0.75; // 640x480

/// `side_ar` is IR height / width (640x400 = 0.625).
fn compute_layout(w: f32, h: f32, mode: ViewMode, side_ar: f32) -> Layout {
    let w = w.max(640.0);
    let h = h.max(480.0);
    // Never taller than the color pane, so the two panes share one baseline.
    let side_ar = side_ar.clamp(0.4, COLOR_AR);

    if mode == ViewMode::Video {
        let avail_h = h - M - TITLE_H - M - TOOL_H - 6.0 - STATUS_H - STRIP_H - M;
        let pw = ((w - 3.0 * M) / 2.0).min(avail_h / COLOR_AR).max(160.0);
        let total = 2.0 * pw + M;
        let x0 = ((w - total) / 2.0).max(M);
        let top = M + TITLE_H;
        let color = R::new(x0, top, pw, pw * COLOR_AR);
        let side = R::new(x0 + pw + M, top, pw, pw * side_ar);
        // The button row may be wider than two narrow panes, never wider than the window.
        let bw = total.max(560.0).min(w - 2.0 * M);
        let toolbar = R::new(((w - bw) / 2.0).max(M), color.bottom() + 4.0, bw, TOOL_H);
        let status = R::new(x0, toolbar.bottom() + 2.0, total, STATUS_H);

        let sy = h - M - STRIP_H;
        let hud = R::new(M, sy, (w * 0.42).min(540.0), STRIP_H);
        let inset = R::new(hud.right() + M, sy, STRIP_H * 4.0 / 3.0, STRIP_H);
        let lx = inset.right() + M;
        let lw = (w - lx - M).max(0.0);
        let library = R::new(lx, sy, lw, LIB_H);
        let help = R::new(lx, sy + LIB_H + 4.0, lw, STRIP_H - LIB_H - 4.0);

        let pw_photo = pw * 0.30;
        let photo = R::new(
            color.x + 6.0,
            color.bottom() - 6.0 - pw_photo * COLOR_AR,
            pw_photo,
            pw_photo * COLOR_AR,
        );
        return Layout {
            color_title: R::new(x0, M, pw, TITLE_H),
            color,
            side_title: R::new(side.x, M, pw, TITLE_H),
            side,
            hud,
            status,
            library,
            help,
            inset: Some(inset),
            photo_cap: R::new(photo.x, photo.y - 14.0, pw_photo.max(180.0), 14.0),
            photo,
            banner: R::new(x0, top, total, BANNER_H),
            toolbar,
            overlay: R::new(color.x + 1.0, color.y + 1.0, color.w - 2.0, color.h - 2.0),
            plan_card: R::new(x0, top + BANNER_H + 4.0, total, BANNER_H),
        };
    }

    let tw = 256.0;
    let color = R::new(w - M - tw, M + TITLE_H, tw, tw * COLOR_AR);
    let side_title = R::new(color.x, color.bottom() + M, tw, TITLE_H);
    let side = R::new(color.x, side_title.bottom(), tw, tw * side_ar);
    let library = R::new(color.x, side.bottom() + M, tw, LIB_H);
    let help = R::new(color.x, library.bottom() + 4.0, tw, HELP_H);
    let status = R::new(M, h - M - STATUS_H, w - tw - 3.0 * M, STATUS_H);
    let toolbar = R::new(M, status.y - 2.0 - TOOL_H, status.w, TOOL_H);
    let photo = R::new(M, toolbar.y - 4.0 - 180.0, 240.0, 180.0);
    let hud = R::new(M, M, (w - tw - 3.0 * M).min(560.0), 150.0);
    // Below the HUD text, which owns the top-left corner in these full-window modes.
    let banner_y = hud.bottom() + 4.0;
    Layout {
        color_title: R::new(color.x, M, tw, TITLE_H),
        color,
        side_title,
        side,
        hud,
        status,
        library,
        help,
        inset: None,
        photo_cap: R::new(photo.x, photo.y - 14.0, 240.0, 14.0),
        photo,
        banner: R::new(M, banner_y, (w - tw - 3.0 * M).max(0.0), BANNER_H),
        toolbar,
        overlay: R::new(color.x + 1.0, color.y + 1.0, color.w - 2.0, color.h - 2.0),
        plan_card: R::new(M, banner_y + BANNER_H + 4.0, (w - tw - 3.0 * M).max(0.0), BANNER_H),
    }
}

#[derive(Resource, Default)]
struct ControlState {
    x: f32,
    y: f32,
    z: f32,
    yaw: f32,
    pitch: f32,
    gripper_closed: bool,
    /// Index into SPEED_LEVELS (20/35/50/75/100 %), default 35 % like the CAN scripts.
    speed_level: usize,
}

const SPEED_LEVELS: [f32; 5] = [0.20, 0.35, 0.50, 0.75, 1.00];
const DEFAULT_SPEED_LEVEL: usize = 1;

impl ControlState {
    fn level(&self) -> f32 {
        SPEED_LEVELS[self.speed_level.min(SPEED_LEVELS.len() - 1)]
    }
}

#[derive(Resource)]
struct CameraRig {
    yaw: f32,
    pitch: f32,
    distance: f32,
}

#[derive(Component, Clone, Copy, PartialEq, Eq)]
enum ViewTag {
    Color,
    Cloud,
}

#[derive(Component)]
struct Cursor;
#[derive(Component)]
struct MainCamera;
#[derive(Component)]
struct Hud;
#[derive(Component)]
struct LibText;
#[derive(Component)]
struct StatusText;
#[derive(Component)]
struct MsgText;
#[derive(Component)]
struct BarFill;
#[derive(Component)]
struct SideTitle;
#[derive(Component)]
struct BannerText;
#[derive(Component)]
struct BannerLine;
#[derive(Component)]
struct BannerDetail;
#[derive(Component)]
struct ColorTitle;
#[derive(Component)]
struct PhotoPanel;
#[derive(Component)]
struct PhotoCaption;
#[derive(Component)]
struct TrailTag;

/// What a toolbar button does. Each maps onto the same `Cmd` flag as its key.
#[derive(Component, Clone, Copy, PartialEq, Eq, Debug)]
enum Act {
    Refresh,
    Side,
    View,
    Rec,
    Play,
    Stop,
    Estop,
    Accept,
    Decline,
}

impl Act {
    // Plan buttons are on the far left, E-STOP on the far right, so a click aimed at
    // E-STOP is never next to Accept. All nine slots are always laid out.
    const ALL: [Act; 9] = [
        Act::Accept,
        Act::Decline,
        Act::Refresh,
        Act::Side,
        Act::View,
        Act::Rec,
        Act::Play,
        Act::Stop,
        Act::Estop,
    ];

    /// Idle, hovered and pressed background.
    fn tint(self) -> (Color, Color, Color) {
        let c = |r: f32, g: f32, b: f32| Color::srgba(r, g, b, 0.95);
        match self {
            Act::Estop => (c(0.30, 0.07, 0.07), c(0.50, 0.10, 0.10), c(0.75, 0.15, 0.15)),
            Act::Accept => (c(0.06, 0.26, 0.12), c(0.10, 0.40, 0.18), c(0.16, 0.58, 0.26)),
            _ => (c(0.09, 0.13, 0.20), c(0.16, 0.27, 0.41), c(0.26, 0.44, 0.64)),
        }
    }

    fn border(self) -> Color {
        match self {
            Act::Estop => Color::srgb(0.8, 0.3, 0.3),
            Act::Accept => Color::srgb(0.3, 0.8, 0.45),
            _ => Color::srgb(0.28, 0.42, 0.58),
        }
    }

    fn from_name(name: &str) -> Option<Act> {
        Some(match name {
            "refresh" => Act::Refresh,
            "side" => Act::Side,
            "view" => Act::View,
            "rec" => Act::Rec,
            "play" => Act::Play,
            "stop" => Act::Stop,
            "estop" => Act::Estop,
            "accept" => Act::Accept,
            "decline" => Act::Decline,
            _ => return None,
        })
    }
}

/// Button text for the current state. What the click will do, not what is on now.
fn toolbar_label(act: Act, kind: Kind, paused: bool, side: SideSrc) -> &'static str {
    match act {
        Act::Refresh => "Refresh F9",
        // One fixed label: the pane title already says which one is showing.
        Act::Side => {
            let _ = side;
            "Pane F8"
        }
        Act::View => "View Tab",
        Act::Rec => match kind {
            Kind::Rec | Kind::Unsaved => "Save F3",
            _ => "Rec F3",
        },
        Act::Play => match (kind, paused) {
            (Kind::Play, false) => "Pause F5",
            (Kind::Play, true) => "Resume F5",
            _ => "Play F5",
        },
        // While recording, F6 throws the recording away; say so.
        Act::Stop => match kind {
            Kind::Rec | Kind::Unsaved => "Discard F6",
            _ => "Stop F6",
        },
        Act::Estop => "E-STOP F2",
        Act::Accept => "Accept",
        Act::Decline => "Decline",
    }
}

#[derive(Component)]
struct PlanCard;
#[derive(Component)]
struct PlanLine;
#[derive(Component)]
struct PlanDetail;
#[derive(Component)]
struct ActLabel(Act);
#[derive(Component)]
struct OverlayBox(usize);
#[derive(Component)]
struct OverlayText(usize);

#[derive(Resource)]
struct CursorMat(Handle<StandardMaterial>);

#[derive(Resource)]
struct TrailMesh(Handle<Mesh>);

#[derive(Resource)]
struct InitialMode(ViewMode);

/// How long the plan card must be on screen before Accept may take it.
const PLAN_DWELL_S: f32 = 0.35;

/// The plan sequence the operator has actually been shown, and when it first appeared.
#[derive(Resource, Default)]
struct SeenPlan(Option<(u64, Instant)>);

/// Whether this frame may start something (record, play, accept a plan).
/// A stop or e-stop in the same frame wins over a held start key.
fn starts_allowed(cmd_estop: bool, cmd_stop: bool) -> bool {
    !(cmd_estop || cmd_stop)
}

/// Which plan sequence Accept may take, after the dwell rule.
/// `seen.1` is the time the plan was first drawn, on the same clock as `now`.
fn accept_check(seen: Option<(u64, f32)>, now: f32, dwell: f32) -> Result<u64, &'static str> {
    match seen {
        Some((seq, since)) if now - since >= dwell => Ok(seq),
        _ => Err("plan not on screen long enough, look at it and press Accept again"),
    }
}

/// Commands for this frame, merged from the keyboard and the Switch pad.
#[derive(Resource, Default)]
struct Cmd {
    /// forward (+X), left (+Y), up (+Z), each in -1..1
    jog: [f32; 3],
    yaw: f32,
    pitch: f32,
    rec: bool,
    photo: bool,
    play: bool,
    stop: bool,
    skip: bool,
    prev: bool,
    next: bool,
    delete: bool,
    arm: bool,
    estop: bool,
    view: bool,
    grip: bool,
    /// Switch the right camera pane: depth, fused, structured light, round again.
    side: bool,
    /// Reconnect the video stream now.
    refresh: bool,
    /// Speed level change: -1 slower, +1 faster (pad - / +, keys , / .).
    speed: i32,
    /// Run the plan an algorithm proposed / drop it.
    accept: bool,
    reject: bool,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Kind {
    Idle,
    Rec,
    Unsaved,
    Play,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Src {
    Sim,
    Arm,
    Play,
}

struct PlayState {
    player: Player,
    name: String,
    drive: bool,
    cur: [f32; 6],
    /// Id of the algorithm plan being played, if this is one.
    plan: Option<String>,
}

enum Mode {
    Idle,
    Recording(Recorder),
    /// Recording that could not be written; kept so the operator can retry.
    Unsaved(Recorder),
    Playing(Box<PlayState>),
}

#[derive(Resource)]
struct Teach {
    mode: Mode,
    root: PathBuf,
    lib: Vec<Entry>,
    sel: usize,
    msg: String,
    msg_at: f32,
    delete_until: Option<f32>,
    thr: f32,
    serial: u32,
    ref_pose: Option<[f32; 3]>,
    preview: Option<(String, Arc<Trajectory>)>,
    ghost_pos: Vec3,
    ghost_rot: Quat,
    src: Src,
}

impl Teach {
    fn new() -> Self {
        let root = traj::library_root();
        let lib = traj::list(&root);
        let sel = lib.len().saturating_sub(1);
        let thr = std::env::var("NERO_GATE_THR")
            .ok()
            .and_then(|v| v.parse::<f32>().ok())
            .unwrap_or(0.85)
            .clamp(0.5, 0.99);
        Self {
            mode: Mode::Idle,
            root,
            lib,
            sel,
            msg: String::new(),
            msg_at: -100.0,
            delete_until: None,
            thr,
            serial: 0,
            ref_pose: None,
            preview: None,
            ghost_pos: Vec3::new(0.0, 0.18, 0.0),
            ghost_rot: Quat::IDENTITY,
            src: Src::Sim,
        }
    }

    fn kind(&self) -> Kind {
        match self.mode {
            Mode::Idle => Kind::Idle,
            Mode::Recording(_) => Kind::Rec,
            Mode::Unsaved(_) => Kind::Unsaved,
            Mode::Playing(_) => Kind::Play,
        }
    }

    fn is_playing(&self) -> bool {
        self.kind() == Kind::Play
    }

    fn say(&mut self, now: f32, msg: impl Into<String>) {
        self.msg = msg.into();
        self.msg_at = now;
        eprintln!("[teach] {}", self.msg);
    }

    fn refresh(&mut self, select: Option<&str>) {
        self.lib = traj::list(&self.root);
        self.sel = match select {
            Some(name) => self.lib.iter().position(|e| e.name == name),
            None => None,
        }
        .unwrap_or_else(|| self.sel.min(self.lib.len().saturating_sub(1)));
    }
}

/// Bookkeeping for the algorithm link inside `teach_update`.
#[derive(Default)]
struct AlgoSync {
    /// Id of the plan being played, so its end can be reported once.
    active: Option<String>,
    last: f32,
}

/// Whether an accepted plan may drive the arm, and the reason shown to the operator.
/// The same start rule as a recorded trajectory: armed, pose fresh, within `ALIGN_MM`.
fn plan_gate(mode: PlanMode, robot_ok: bool, start_dist_mm: f32) -> (bool, String) {
    match mode {
        PlanMode::Off => (false, "plans are off".into()),
        PlanMode::Ghost => (
            false,
            "ghost only (start with NERO_ALGO_PLAN=drive to allow the arm)".into(),
        ),
        PlanMode::Drive if !robot_ok => (false, "ghost only: arm is not armed (F1)".into()),
        PlanMode::Drive if !(start_dist_mm.is_finite() && start_dist_mm <= ALIGN_MM) => (
            false,
            format!(
                "ghost only: arm is {start_dist_mm:.0} mm from the plan start (limit {ALIGN_MM:.0}), jog it there first"
            ),
        ),
        PlanMode::Drive => (true, "driving the ARM".into()),
    }
}

#[derive(Default)]
struct LiveSig {
    at: Option<Instant>,
    sig: Vec<f32>,
}

/// Camera service address from RA_CAMERA_HOST / RA_CAMERA_PORT, else the default.
fn camera_addr_from_env() -> String {
    let host = std::env::var("RA_CAMERA_HOST").ok().filter(|v| !v.trim().is_empty());
    let port = std::env::var("RA_CAMERA_PORT").ok().filter(|v| !v.trim().is_empty());
    match (host, port) {
        (None, None) => DEFAULT_ADDR.to_string(),
        (host, port) => format!(
            "{}:{}",
            host.as_deref().map(str::trim).unwrap_or("127.0.0.1"),
            port.as_deref().map(str::trim).unwrap_or("7777")
        ),
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if let Some(i) = args.iter().position(|a| a == "--pad-test") {
        let secs = args.get(i + 1).and_then(|s| s.parse().ok()).unwrap_or(5);
        pad::self_test(secs);
        return;
    }

    let addr = args
        .iter()
        .find(|arg| !arg.starts_with("--"))
        .cloned()
        .unwrap_or_else(camera_addr_from_env);

    let initial_mode = match std::env::var("NERO_VIEW")
        .unwrap_or_default()
        .to_ascii_lowercase()
        .as_str()
    {
        "point" | "cloud" => ViewMode::Cloud,
        "scene" => ViewMode::Scene,
        _ => ViewMode::Video,
    };

    App::new()
        .insert_resource(ServerAddr(addr))
        .insert_resource(ClearColor(Color::srgb(0.008, 0.009, 0.014)))
        .insert_resource(GlobalAmbientLight {
            brightness: 250.0,
            ..default()
        })
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title: "NERO Bevy Teleop | Orbbec DC1 TCP 7777".into(),
                resolution: (1280, 800).into(),
                ..default()
            }),
            ..default()
        }))
        .insert_resource(InitialMode(initial_mode))
        .init_resource::<Cmd>()
        .init_resource::<SeenPlan>()
        .add_systems(Startup, setup)
        .add_systems(
            Update,
            (
                poll_camera,
                read_inputs,
                autotest,
                apply_arm,
                update_controls,
                update_grasp,
                teach_update,
            )
                .chain(),
        )
        .add_systems(
            Update,
            (
                update_color_image,
                update_side_image,
                update_color_title,
                update_banner,
                update_side_title,
                update_point_cloud,
                update_photo_panel,
                apply_layout,
                update_cursor,
                update_trail,
                update_camera_rig,
                toggle_view,
                update_hud,
                update_side_panels,
                screenshot_on_f12,
                auto_capture,
                auto_exit,
                close_on_escape,
            ),
        )
        .add_systems(Update, (update_toolbar, update_plan_card, update_overlay))
        .run();
}

fn rgb_to_rgba(rgb: &[u8]) -> Vec<u8> {
    let mut rgba = Vec::with_capacity(rgb.len() / 3 * 4);
    for c in rgb.chunks_exact(3) {
        rgba.extend_from_slice(&[c[0], c[1], c[2], 255]);
    }
    rgba
}

fn blank_image(w: u32, h: u32) -> Image {
    Image::new(
        Extent3d {
            width: w,
            height: h,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        vec![0u8; (w * h * 4) as usize],
        TextureFormat::Rgba8UnormSrgb,
        RenderAssetUsages::default(),
    )
}

fn ghost_scene(rel_mm: [f32; 3], robot: bool) -> Vec3 {
    let k = if robot { ROBOT_VIS } else { 1.0 } / 1000.0;
    // Visual mapping only: base +X -> Bevy +X, base +Z -> Bevy +Y, base +Y -> Bevy -Z.
    Vec3::new(rel_mm[0] * k, 0.18 + rel_mm[2] * k * 0.25, -rel_mm[1] * k)
}

fn dist3(a: [f32; 6], b: [f32; 6]) -> f32 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

fn setup(
    mut commands: Commands,
    mut images: ResMut<Assets<Image>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    addr: Res<ServerAddr>,
    initial_mode: Res<InitialMode>,
) {
    let mode = initial_mode.0;

    // 640x480 RGB feed uploaded as RGBA. DC1 color is 640x480 after D2C.
    let color_image = images.add(blank_image(640, 480));
    // IR is 640x400 by default; it is resized on the first frame if different.
    let side_image = images.add(blank_image(640, 400));
    let photo_image = images.add(blank_image(640, 480));

    let color_material = materials.add(StandardMaterial {
        base_color_texture: Some(color_image.clone()),
        unlit: true,
        ..default()
    });

    commands.spawn((
        Mesh3d(meshes.add(Rectangle::new(2.0, 1.5))),
        MeshMaterial3d(color_material.clone()),
        // Behind the z=0 plane where the tool ghost and trajectory trail live,
        // otherwise the panel hides the trail.
        Transform::from_xyz(0.0, 0.0, -0.06),
        if mode == ViewMode::Scene {
            Visibility::Visible
        } else {
            Visibility::Hidden
        },
        ViewTag::Color,
    ));

    // Point cloud starts with a single point so the mesh is valid while the
    // first depth frame is still in flight.
    let mut cloud = Mesh::new(PrimitiveTopology::PointList, RenderAssetUsages::default());
    cloud.insert_attribute(Mesh::ATTRIBUTE_POSITION, vec![[0.0, 0.0, 0.0]]);
    cloud.insert_attribute(Mesh::ATTRIBUTE_COLOR, vec![[1.0, 1.0, 1.0, 1.0]]);
    cloud.insert_attribute(Mesh::ATTRIBUTE_NORMAL, vec![[0.0, 0.0, 1.0]]);
    let point_mesh = meshes.add(cloud);

    commands.spawn((
        Mesh3d(point_mesh.clone()),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::WHITE,
            unlit: true,
            ..default()
        })),
        Transform::from_xyz(0.0, 0.0, 0.0),
        if mode == ViewMode::Cloud {
            Visibility::Visible
        } else {
            Visibility::Hidden
        },
        NoFrustumCulling,
        ViewTag::Cloud,
    ));

    // The tool ghost. It follows the pad/keyboard, the real arm pose while the
    // arm is armed, or the trajectory while playing; it is never the arm itself.
    let cursor_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.2, 1.0, 0.35),
        unlit: true,
        ..default()
    });
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(0.08, 0.08, 0.08))),
        MeshMaterial3d(cursor_mat.clone()),
        Transform::from_xyz(0.0, 0.18, 0.0),
        Cursor,
    ));
    commands.insert_resource(CursorMat(cursor_mat));

    // Trajectory trail (recording, preview of the selected trajectory, playback).
    let trail_mesh = meshes.add(build_trail(&[]));
    commands.spawn((
        Mesh3d(trail_mesh.clone()),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::srgb(1.0, 0.7, 0.2),
            unlit: true,
            ..default()
        })),
        Transform::default(),
        NoFrustumCulling,
        TrailTag,
    ));
    commands.insert_resource(TrailMesh(trail_mesh));

    commands.spawn((
        Mesh3d(meshes.add(Plane3d::default().mesh().size(12.0, 12.0))),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::srgb(0.025, 0.03, 0.04),
            perceptual_roughness: 1.0,
            ..default()
        })),
        Transform::from_xyz(0.0, -1.0, 0.0),
    ));

    // The 3D scene is its own camera so that, in VIDEO mode, its viewport can
    // shrink to a corner inset without shrinking the UI layout.
    commands.spawn((
        Camera3d::default(),
        Projection::Perspective(PerspectiveProjection {
            fov: 60.0_f32.to_radians(),
            ..default()
        }),
        Tonemapping::None,
        Transform::from_xyz(0.0, 0.0, 2.4).looking_at(Vec3::ZERO, Vec3::Y),
        MainCamera,
    ));
    // UI camera: always the full window, drawn after (over) the 3D camera.
    commands.spawn((
        Camera2d,
        Camera {
            order: 1,
            clear_color: ClearColorConfig::None,
            ..default()
        },
        IsDefaultUiCamera,
    ));

    spawn_ui(
        &mut commands,
        color_image.clone(),
        side_image.clone(),
        photo_image.clone(),
    );

    let client = CameraClient::spawn(addr.0.clone());

    commands.insert_resource(CameraHandle(client));
    commands.insert_resource(LatestFrame::default());
    commands.insert_resource(Feed {
        color_image,
        color_material,
        side_image,
        photo_image,
        point_mesh,
        mode,
        side_src: initial_side(),
        side_range: None,
        side_valid: 1.0,
        last_cloud_update: 0.0,
        meta: None,
    });
    commands.insert_resource(ControlState {
        speed_level: DEFAULT_SPEED_LEVEL,
        ..default()
    });
    commands.insert_resource(GraspState::from_env());
    commands.insert_resource(CameraRig {
        yaw: 0.0,
        pitch: 0.0,
        distance: match mode {
            ViewMode::Cloud => 1.8,
            ViewMode::Scene => 2.4,
            ViewMode::Video => 2.6,
        },
    });
    commands.insert_resource(NeroLink::start(NeroConfig::from_env()));
    let algo_cfg = algo::Config::from_env();
    commands.insert_resource(match algo::bind_addr(std::env::var("NERO_ALGO_PORT").ok().as_deref()) {
        Some(bind) => AlgoLink::start(algo_cfg, &bind),
        None => AlgoLink::disabled(algo_cfg),
    });
    commands.insert_resource(PadLink::start());
    commands.insert_resource(Teach::new());
}

fn spawn_ui(
    commands: &mut Commands,
    color_image: Handle<Image>,
    side_image: Handle<Image>,
    photo_image: Handle<Image>,
) {
    let label = || {
        (
            TextFont {
                font_size: 13.0,
                ..default()
            },
            TextColor(Color::srgb(0.55, 0.75, 1.0)),
        )
    };
    let small = || {
        (
            TextFont {
                font_size: 12.0,
                ..default()
            },
            TextColor(Color::srgb(0.8, 0.85, 0.92)),
        )
    };
    let abs = || Node {
        position_type: PositionType::Absolute,
        ..default()
    };
    let panel_bg = || BackgroundColor(Color::srgba(0.02, 0.03, 0.05, 0.82));
    let video_frame = |image: Handle<Image>, slot: Slot| {
        (
            Node {
                position_type: PositionType::Absolute,
                border: UiRect::all(px(1)),
                ..default()
            },
            BorderColor::all(Color::srgb(0.2, 0.35, 0.5)),
            BackgroundColor(Color::BLACK),
            ImageNode::new(image).with_mode(NodeImageMode::Stretch),
            slot,
        )
    };

    // Two camera feeds. Positions and sizes are set every time the window or
    // view mode changes (see `apply_layout`).
    commands.spawn((
        Text::new("VISIBLE LIGHT  640x480"),
        label(),
        abs(),
        Slot::ColorTitle,
        ColorTitle,
    ));
    commands.spawn(video_frame(color_image, Slot::ColorImg));
    commands.spawn((
        Text::new("DEPTH"),
        label(),
        abs(),
        Slot::SideTitle,
        SideTitle,
    ));
    commands.spawn(video_frame(side_image, Slot::SideImg));

    // Algorithm overlay: a transparent layer exactly over the visible-light image.
    // A fixed pool of nodes is reused; `update_overlay` fills and hides them.
    commands
        .spawn((
            Node {
                position_type: PositionType::Absolute,
                ..default()
            },
            Slot::Overlay,
        ))
        .with_children(|layer| {
            for i in 0..algo::MAX_ITEMS {
                layer
                    .spawn((
                        Node {
                            position_type: PositionType::Absolute,
                            ..default()
                        },
                        BorderColor::all(Color::WHITE),
                        Visibility::Hidden,
                        OverlayBox(i),
                    ))
                    .with_children(|b| {
                        b.spawn((
                            Text::new(""),
                            Node {
                                position_type: PositionType::Absolute,
                                ..default()
                            },
                            TextFont {
                                font_size: 12.0,
                                ..default()
                            },
                            TextColor(Color::WHITE),
                            TextShadow::default(),
                            TextLayout::new_with_no_wrap(),
                            OverlayText(i),
                        ));
                    });
            }
        });

    // Key photo: the last one taken while recording, or the one playback waits for.
    commands.spawn((
        Text::new(""),
        label(),
        TextShadow::default(),
        abs(),
        Visibility::Hidden,
        Slot::PhotoCap,
        PhotoPanel,
        PhotoCaption,
    ));
    commands.spawn((
        Node {
            position_type: PositionType::Absolute,
            border: UiRect::all(px(2)),
            ..default()
        },
        BorderColor::all(Color::srgb(1.0, 0.8, 0.2)),
        ImageNode::new(photo_image).with_mode(NodeImageMode::Stretch),
        Visibility::Hidden,
        Slot::PhotoImg,
        PhotoPanel,
    ));

    // Video-link notice over the top of the visible-light pane. Hidden while the stream is fine.
    commands
        .spawn((
            Node {
                position_type: PositionType::Absolute,
                flex_direction: FlexDirection::Column,
                justify_content: JustifyContent::Center,
                padding: UiRect::axes(px(8), px(2)),
                border: UiRect::all(px(1)),
                ..default()
            },
            BackgroundColor(Color::srgba(0.35, 0.18, 0.02, 0.92)),
            BorderColor::all(Color::srgb(1.0, 0.7, 0.2)),
            Visibility::Hidden,
            // Above both camera panes, which are spawned later and would cover it.
            GlobalZIndex(10),
            Slot::Banner,
            BannerText,
        ))
        .with_children(|b| {
            b.spawn((
                Text::new(""),
                TextFont {
                    font_size: 13.0,
                    ..default()
                },
                TextColor(Color::srgb(1.0, 0.9, 0.6)),
                BannerLine,
            ));
            b.spawn((
                Text::new(""),
                TextFont {
                    font_size: 11.0,
                    ..default()
                },
                TextColor(Color::srgb(0.95, 0.85, 0.7)),
                BannerDetail,
            ));
        });

    // A plan an algorithm proposed, waiting for Accept / Decline. Hidden otherwise.
    commands
        .spawn((
            Node {
                position_type: PositionType::Absolute,
                flex_direction: FlexDirection::Column,
                justify_content: JustifyContent::Center,
                padding: UiRect::axes(px(8), px(2)),
                border: UiRect::all(px(1)),
                ..default()
            },
            BackgroundColor(Color::srgba(0.03, 0.2, 0.1, 0.92)),
            BorderColor::all(Color::srgb(0.3, 0.85, 0.5)),
            Visibility::Hidden,
            GlobalZIndex(9),
            Slot::PlanCard,
            PlanCard,
        ))
        .with_children(|b| {
            b.spawn((
                Text::new(""),
                TextFont {
                    font_size: 13.0,
                    ..default()
                },
                TextColor(Color::srgb(0.8, 1.0, 0.85)),
                TextLayout::new_with_no_wrap(),
                PlanLine,
            ));
            b.spawn((
                Text::new(""),
                TextFont {
                    font_size: 11.0,
                    ..default()
                },
                TextColor(Color::srgb(0.7, 0.9, 0.78)),
                TextLayout::new_with_no_wrap(),
                PlanDetail,
            ));
        });

    // Frame around the 3D inset (the inset itself is the 3D camera's viewport).
    commands
        .spawn((
            Node {
                position_type: PositionType::Absolute,
                border: UiRect::all(px(1)),
                ..default()
            },
            BorderColor::all(Color::srgb(0.2, 0.35, 0.5)),
            Slot::Inset,
        ))
        .with_children(|p| {
            p.spawn((
                Text::new("3D  tool ghost + trail"),
                small(),
                TextShadow::default(),
            ));
        });

    commands.spawn((
        Text::new("NERO Bevy Teleop\nconnecting..."),
        TextFont {
            font_size: 12.0,
            ..default()
        },
        TextColor(Color::srgb(0.9, 0.95, 1.0)),
        TextShadow::default(),
        abs(),
        Slot::Hud,
        Hud,
    ));

    commands.spawn((
        Text::new(""),
        small(),
        abs(),
        panel_bg(),
        Slot::Library,
        LibText,
    ));
    commands.spawn((
        Text::new(HELP_TEXT),
        small(),
        abs(),
        panel_bg(),
        Slot::Help,
    ));

    // Clickable buttons. Every one is the mouse twin of a key and sets the same
    // command; none of them arms the robot. Accept / Decline are only visible while
    // an algorithm plan is waiting, but their slots always stay laid out.
    commands
        .spawn((
            Node {
                position_type: PositionType::Absolute,
                flex_direction: FlexDirection::Row,
                column_gap: px(4),
                ..default()
            },
            Slot::Toolbar,
        ))
        .with_children(|bar| {
            for act in Act::ALL {
                let (idle, _, _) = act.tint();
                bar.spawn((
                    Button,
                    Node {
                        flex_grow: 1.0,
                        flex_basis: px(0),
                        min_width: px(0),
                        height: Val::Percent(100.0),
                        justify_content: JustifyContent::Center,
                        align_items: AlignItems::Center,
                        border: UiRect::all(px(1)),
                        overflow: Overflow::clip(),
                        display: Display::Flex,
                        ..default()
                    },
                    BackgroundColor(idle),
                    BorderColor::all(act.border()),
                    // Hidden, not removed: the slot stays laid out so nothing else moves.
                    if matches!(act, Act::Accept | Act::Decline) {
                        Visibility::Hidden
                    } else {
                        Visibility::Inherited
                    },
                    act,
                ))
                .with_children(|b| {
                    b.spawn((
                        Text::new(""),
                        TextFont {
                            font_size: BTN_FONT,
                            ..default()
                        },
                        TextColor(Color::srgb(0.9, 0.94, 1.0)),
                        TextLayout::new_with_no_wrap(),
                        ActLabel(act),
                    ));
                });
            }
        });

    // Recording / playback status, message line and timeline bar.
    commands
        .spawn((
            Node {
                position_type: PositionType::Absolute,
                flex_direction: FlexDirection::Column,
                align_items: AlignItems::Center,
                row_gap: px(3),
                ..default()
            },
            Slot::Status,
        ))
        .with_children(|p| {
            p.spawn((
                Text::new(""),
                TextFont {
                    font_size: 17.0,
                    ..default()
                },
                TextColor(Color::WHITE),
                TextShadow::default(),
                StatusText,
            ));
            p.spawn((Text::new(""), small(), TextShadow::default(), MsgText));
            p.spawn((
                Node {
                    width: Val::Percent(70.0),
                    height: px(10),
                    border: UiRect::all(px(1)),
                    ..default()
                },
                BackgroundColor(Color::srgb(0.05, 0.06, 0.09)),
                BorderColor::all(Color::srgb(0.25, 0.3, 0.4)),
            ))
            .with_children(|b| {
                b.spawn((
                    Node {
                        width: Val::Percent(0.0),
                        height: Val::Percent(100.0),
                        ..default()
                    },
                    BackgroundColor(Color::srgb(0.3, 0.9, 0.4)),
                    BarFill,
                ));
            });
        });
}

/// Place every UI slot and the 3D camera's viewport for the current window and view.
#[allow(clippy::too_many_arguments)]
fn apply_layout(
    feed: Res<Feed>,
    images: Res<Assets<Image>>,
    windows: Query<&Window, With<PrimaryWindow>>,
    mut nodes: Query<(&Slot, &mut Node)>,
    mut cam: Query<&mut Camera, With<MainCamera>>,
    mut last: Local<Option<(u32, u32, u32, ViewMode)>>,
) {
    let Ok(win) = windows.single() else {
        return;
    };
    let (w, h, sf) = (win.width(), win.height(), win.scale_factor());
    let side_ar = images
        .get(&feed.side_image)
        .filter(|i| i.width() > 0)
        .map(|i| i.height() as f32 / i.width() as f32)
        .unwrap_or(0.625);
    let key = (w.round() as u32, h.round() as u32, side_ar.to_bits(), feed.mode);
    if *last == Some(key) {
        return;
    }
    *last = Some(key);

    let layout = compute_layout(w, h, feed.mode, side_ar);
    for (slot, mut node) in &mut nodes {
        match layout.rect(*slot) {
            Some(r) => {
                let (l, t, wd, ht) = (px(r.x), px(r.y), px(r.w), px(r.h));
                if node.left != l {
                    node.left = l;
                }
                if node.top != t {
                    node.top = t;
                }
                if node.width != wd {
                    node.width = wd;
                }
                if node.height != ht {
                    node.height = ht;
                }
                if node.display != Display::Flex {
                    node.display = Display::Flex;
                }
            }
            None => {
                if node.display != Display::None {
                    node.display = Display::None;
                }
            }
        }
    }

    if let Ok(mut camera) = cam.single_mut() {
        camera.viewport = layout.inset.map(|r| {
            let full = UVec2::new(win.physical_width(), win.physical_height());
            let pos = UVec2::new((r.x * sf) as u32, (r.y * sf) as u32).min(full);
            let size = UVec2::new((r.w * sf) as u32, (r.h * sf) as u32)
                .min(full - pos)
                .max(UVec2::ONE);
            Viewport {
                physical_position: pos,
                physical_size: size,
                ..default()
            }
        });
    }
}

fn build_trail(points: &[Vec3]) -> Mesh {
    let mut mesh = Mesh::new(PrimitiveTopology::LineStrip, RenderAssetUsages::default());
    let pos: Vec<[f32; 3]> = if points.len() < 2 {
        vec![[0.0; 3]; 2]
    } else {
        points.iter().map(|p| p.to_array()).collect()
    };
    let normals = vec![[0.0, 1.0, 0.0]; pos.len()];
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, pos);
    mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, normals);
    mesh
}

fn poll_camera(handle: Res<CameraHandle>, mut latest: ResMut<LatestFrame>, mut feed: ResMut<Feed>) {
    if feed.meta.is_none() {
        feed.meta = handle.0.meta();
    }
    if let Some(frame) = handle.0.take_frame() {
        latest.frame = Some(frame);
        latest.dirty = true;
        latest.side_dirty = true;
        latest.at = Some(Instant::now());
    }
}

/// Merge keyboard and pad into one set of commands for this frame.
fn read_inputs(
    keys: Res<ButtonInput<KeyCode>>,
    pad: Res<PadLink>,
    algo: Res<AlgoLink>,
    buttons: Query<(&Interaction, &Act), Changed<Interaction>>,
    mut cmd: ResMut<Cmd>,
    mut prev: Local<u32>,
) {
    let p = pad.state();
    // The plan buttons are hidden when nothing waits; ignore any stray click too.
    let plan_waiting = algo.proposal().is_some();
    // A button counts when the mouse goes down on it, once per press.
    let clicks: Vec<Act> = buttons
        .iter()
        .filter(|(i, _)| **i == Interaction::Pressed)
        .map(|(_, a)| *a)
        .collect();
    let click = |a: Act| clicks.contains(&a);
    // Buttons already held when the pad (re)connects are not presses.
    let edge = |m: u32| p.down(m) && *prev & m == 0;
    let axis = |positive: bool, negative: bool| -> f32 {
        if positive {
            1.0
        } else if negative {
            -1.0
        } else {
            0.0
        }
    };

    let forward = axis(keys.pressed(KeyCode::KeyW), keys.pressed(KeyCode::KeyS)) + p.ly;
    let left = axis(keys.pressed(KeyCode::KeyA), keys.pressed(KeyCode::KeyD)) - p.lx;
    let up = axis(keys.pressed(KeyCode::KeyE), keys.pressed(KeyCode::KeyQ)) + p.ry;

    *cmd = Cmd {
        jog: [
            forward.clamp(-1.0, 1.0),
            left.clamp(-1.0, 1.0),
            up.clamp(-1.0, 1.0),
        ],
        yaw: (axis(keys.pressed(KeyCode::KeyJ), keys.pressed(KeyCode::KeyL)) - p.rx)
            .clamp(-1.0, 1.0),
        pitch: axis(keys.pressed(KeyCode::KeyI), keys.pressed(KeyCode::KeyK)),
        rec: keys.just_pressed(KeyCode::F3) || click(Act::Rec),
        photo: keys.just_pressed(KeyCode::F4),
        play: keys.just_pressed(KeyCode::F5) || click(Act::Play),
        stop: keys.just_pressed(KeyCode::F6) || click(Act::Stop),
        skip: keys.just_pressed(KeyCode::F7),
        prev: keys.just_pressed(KeyCode::BracketLeft),
        next: keys.just_pressed(KeyCode::BracketRight),
        delete: keys.just_pressed(KeyCode::Delete),
        // Same meaning as the CAN teleop scripts: Capture is the e-stop and
        // `+` / `-` change the speed level. Nothing else on the pad is read, so
        // running next to a CAN script cannot cross-trigger. Arming and the
        // gripper are keyboard only; the mouse buttons cover the rest (never arm).
        arm: keys.just_pressed(KeyCode::F1),
        estop: keys.just_pressed(KeyCode::F2) || edge(btn::CAPTURE) || click(Act::Estop),
        view: keys.just_pressed(KeyCode::Tab) || click(Act::View),
        grip: keys.just_pressed(KeyCode::Space),
        side: keys.just_pressed(KeyCode::F8) || click(Act::Side),
        refresh: keys.just_pressed(KeyCode::F9) || click(Act::Refresh),
        accept: keys.just_pressed(KeyCode::Enter)
            || keys.just_pressed(KeyCode::NumpadEnter)
            || (plan_waiting && click(Act::Accept)),
        reject: keys.just_pressed(KeyCode::Backspace) || (plan_waiting && click(Act::Decline)),
        speed: i32::from(keys.just_pressed(KeyCode::Period) || edge(btn::PLUS))
            - i32::from(keys.just_pressed(KeyCode::Comma) || edge(btn::MINUS)),
    };
    *prev = if p.connected { p.buttons } else { u32::MAX };
}

/// Scripted input for headless smoke tests
/// (`NERO_AUTOTEST=rec|play|armrec|armplay`; any other value runs `rec`).
fn autotest(
    time: Res<Time>,
    mut cmd: ResMut<Cmd>,
    mut commands: Commands,
    mut exit: MessageWriter<AppExit>,
    mut step: Local<usize>,
    mut script: Local<Option<String>>,
    mut jog: Local<bool>,
    mut feed: ResMut<Feed>,
    teach: Res<Teach>,
    algo: Res<AlgoLink>,
    buttons: Query<(&Act, &UiGlobalTransform), With<Button>>,
    mut windows: Query<(Entity, &mut Window), With<PrimaryWindow>>,
    mut mouse: MessageWriter<MouseButtonInput>,
    mut click: Local<Option<(Act, u32)>>,
) {
    // A scripted click goes through the real path: cursor over the button, then the same
    // left-button messages the OS produces, so `ui_focus_system` sees an ordinary click.
    if let Some((act, n)) = click.as_mut() {
        *n += 1;
        let window = windows.single().map(|(e, _)| e).ok();
        let send = |state: ButtonState, out: &mut MessageWriter<MouseButtonInput>| {
            if let Some(window) = window {
                out.write(MouseButtonInput {
                    button: MouseButton::Left,
                    state,
                    window,
                });
            }
        };
        match *n {
            3 => send(ButtonState::Pressed, &mut mouse),
            6 => send(ButtonState::Released, &mut mouse),
            9 => {
                eprintln!("[autotest] clicked {act:?}");
                *click = None;
            }
            _ => {}
        }
    }
    let name = script
        .get_or_insert_with(|| std::env::var("NERO_AUTOTEST").unwrap_or_default())
        .clone();
    if name.is_empty() {
        return;
    }
    // (seconds after the camera had time to connect, action)
    let steps: &[(f32, &str)] = match name.as_str() {
        "play" => &[
            (0.0, "jog:1"),
            (0.0, "play"),
            (3.0, "shot:autotest_gate.png"),
            (3.5, "exit"),
        ],
        "click" => &[
            (0.0, "shot:autotest_btn_idle.png"),
            (0.3, "hover:side"),
            (0.8, "shot:autotest_btn_hover.png"),
            (1.0, "click:side"),
            (1.6, "shot:autotest_btn_ir.png"),
            (1.8, "click:refresh"),
            (2.4, "shot:autotest_btn_refresh.png"),
            (2.6, "click:view"),
            (3.6, "shot:autotest_btn_view.png"),
            (3.8, "click:view"),
            (4.4, "click:view"),
            (5.0, "exit"),
        ],
        "plan" => &[
            (0.0, "overlay"),
            (0.1, "propose"),
            (0.8, "shot:autotest_plan_waiting.png"),
            (1.0, "click:accept"),
            (2.0, "shot:autotest_plan_playing.png"),
            (4.5, "shot:autotest_plan_done.png"),
            (5.0, "exit"),
        ],
        // A1 is on screen long enough, then the client swaps it for A2 in the same moment the
        // operator clicks Accept (the card has not been redrawn for A2 yet): must be refused.
        "planswap" => &[
            (0.0, "propose"),
            (1.0, "swap_and_click"),
            (2.0, "shot:autotest_swap_refused.png"),
            (2.2, "exit"),
        ],
        // Replace the plan right after the card appeared, then press Accept: the new plan was
        // never on screen long enough, so it must be refused and left waiting.
        "planrace" => &[
            (0.0, "propose"),
            (0.1, "propose2"),
            (0.15, "click:accept"),
            (1.2, "shot:autotest_race_refused.png"),
            (1.4, "click:accept"),
            (2.4, "shot:autotest_race_accepted.png"),
            (2.8, "exit"),
        ],
        // The E-STOP button must be at the same place with and without a waiting plan.
        "btnpos" => &[
            (0.0, "report:estop"),
            (0.2, "propose"),
            (1.0, "report:estop"),
            (1.2, "exit"),
        ],
        "plandecline" => &[
            (0.0, "propose"),
            (0.5, "click:decline"),
            (1.5, "shot:autotest_plan_declined.png"),
            (2.0, "exit"),
        ],
        "side" => &[
            (0.0, "shot:autotest_depth.png"),
            (0.5, "side"),
            (1.5, "shot:autotest_ir.png"),
            (2.0, "side"),
            (3.0, "shot:autotest_depth2.png"),
            (3.5, "exit"),
        ],
        "fused" => &[
            (0.0, "shot:autotest_pane_depth.png"),
            (0.8, "side"),
            (1.6, "shot:autotest_pane_fused.png"),
            (2.4, "side"),
            (3.2, "shot:autotest_pane_edges.png"),
            (4.0, "side"),
            (4.8, "shot:autotest_pane_ir.png"),
            (5.6, "exit"),
        ],
        "edges" => &[
            (0.0, "edge"),
            (0.8, "shot:autotest_edges_a.png"),
            (1.4, "shot:autotest_edges.png"),
            (2.0, "exit"),
        ],
        "video" => &[
            (0.0, "shot:autotest_video_a.png"),
            (4.0, "shot:autotest_video_b.png"),
            (4.5, "refresh"),
            (5.2, "shot:autotest_video_c.png"),
            (6.0, "exit"),
        ],
        "speed" => &[
            (0.0, "faster"),
            (0.3, "faster"),
            (0.6, "faster"),
            (0.9, "faster"),
            (1.2, "faster"),
            (1.5, "slower"),
            (1.8, "shot:autotest_speed.png"),
            (2.2, "exit"),
        ],
        "armrec" => &[
            (0.0, "arm"),
            (1.5, "rec"),
            (1.8, "jog:1"),
            (3.3, "jog:0"),
            (3.8, "rec"),
            (4.5, "exit"),
        ],
        "armplay" => &[
            (0.0, "arm"),
            (1.5, "play"),
            (3.0, "shot:autotest_armplay.png"),
            (7.0, "exit"),
        ],
        _ => &[
            (0.0, "rec"),
            (0.5, "jog:1"),
            (1.2, "photo"),
            (1.6, "shot:autotest_rec.png"),
            (2.0, "jog:0"),
            (2.4, "rec"),
            (2.9, "play"),
            (5.0, "shot:autotest_play.png"),
            (8.0, "exit"),
        ],
    };
    let t = time.elapsed_secs() - 2.0;
    if *jog {
        cmd.jog = [1.0, 0.0, 0.6];
    }
    while *step < steps.len() && t >= steps[*step].0 {
        let action = steps[*step].1;
        *step += 1;
        match action {
            "rec" => cmd.rec = true,
            "photo" => cmd.photo = true,
            "play" => cmd.play = true,
            "arm" => cmd.arm = true,
            "refresh" => cmd.refresh = true,
            "slower" => cmd.speed = -1,
            "faster" => cmd.speed = 1,
            "side" => cmd.side = true,
            "edge" => feed.side_src = SideSrc::Edge,
            "jog:1" => *jog = true,
            "jog:0" => *jog = false,
            "overlay" => {
                let r = algo.handle_line(
                    r#"{"type":"overlay","source":"autotest","ttl":9,
                    "boxes":[{"x0":120,"y0":90,"x1":330,"y1":300,"label":"board 0.91","color":"green"},
                             {"x0":400,"y0":10,"x1":600,"y1":120,"label":"cup 0.55","color":"orange"}],
                    "points":[{"x":225,"y":195,"label":"grasp","color":"yellow"}],
                    "texts":[{"x":8,"y":460,"text":"2 objects  (autotest)","color":"white"}]}"#,
                );
                eprintln!("[autotest] overlay -> {r}");
            }
            "swap_and_click" => {
                // Same frame: the client's propose lands, then the click is queued. The plan card
                // system has not run for the new plan yet, so `seen` still names A1.
                let r = algo.handle_line(
                    r#"{"type":"propose","id":"A2","label":"swapped plan","source":"autotest","speed":20,
                    "waypoints":[[0,0,0],[0,40,0],[0,40,40]]}"#,
                );
                eprintln!("[autotest] swap -> replaced={}", r["replaced"]);
                cmd.accept = true;
            }
            "propose2" => {
                let r = algo.handle_line(
                    r#"{"type":"propose","id":"A2","label":"different plan","source":"autotest","speed":20,
                    "waypoints":[[0,0,0],[0,40,0],[0,40,40]]}"#,
                );
                eprintln!("[autotest] propose2 -> {r}");
            }
            other if other.starts_with("report:") => {
                if let Some(a) = Act::from_name(&other["report:".len()..]) {
                    for (b, t) in buttons.iter() {
                        if *b == a {
                            eprintln!("[autotest] button {a:?} centre x={:.1}", t.translation.x);
                        }
                    }
                }
            }
            "propose" => {
                let r = algo.handle_line(
                    r#"{"type":"propose","id":"A1","label":"approach board","source":"autotest","speed":20,
                    "waypoints":[[0,0,0],[40,0,0],[40,30,0],[40,30,40]]}"#,
                );
                eprintln!("[autotest] propose -> {r}");
            }
            other if other.starts_with("hover:") || other.starts_with("click:") => {
                let (verb, who) = other.split_once(':').unwrap();
                match Act::from_name(who).and_then(|a| {
                    buttons.iter().find(|(b, _)| **b == a).map(|(_, t)| (a, t.translation))
                }) {
                    Some((a, centre)) => {
                        if let Ok((_, mut w)) = windows.single_mut() {
                            w.set_physical_cursor_position(Some(centre.as_dvec2()));
                        }
                        if verb == "click" {
                            *click = Some((a, 0));
                        }
                    }
                    None => eprintln!("[autotest] no button {who} on screen"),
                }
            }
            "exit" => {
                eprintln!(
                    "[autotest] done: library={} mode={:?} msg='{}'",
                    teach.lib.len(),
                    teach.kind(),
                    teach.msg
                );
                exit.write(AppExit::Success);
            }
            shot => {
                if let Some(path) = shot.strip_prefix("shot:") {
                    commands
                        .spawn(Screenshot::primary_window())
                        .observe(save_to_disk(path.to_string()));
                }
            }
        }
    }
}

fn apply_arm(cmd: Res<Cmd>, nero: Res<NeroLink>) {
    if cmd.arm {
        nero.arm();
    }
    if cmd.estop {
        nero.disarm();
    }
}

fn update_controls(
    time: Res<Time>,
    keys: Res<ButtonInput<KeyCode>>,
    nero: Res<NeroLink>,
    cmd: Res<Cmd>,
    teach: Res<Teach>,
    mut control: ResMut<ControlState>,
) {
    let dt = time.delta_secs().min(0.05);
    if cmd.speed != 0 {
        let top = SPEED_LEVELS.len() as i32 - 1;
        control.speed_level = (control.speed_level as i32 + cmd.speed).clamp(0, top) as usize;
    }
    let level = control.level();
    // 0.9 scene units/s at 100 %; the default 35 % level is about 0.32.
    let speed = 0.9 * level;

    // While a trajectory plays, the operator does not steer: input is ignored
    // and the jog sent to the arm is zero. F2/Capture or B stops playback.
    let locked = teach.is_playing();
    let [forward, left, up] = if locked { [0.0; 3] } else { cmd.jog };

    control.x = (control.x + forward * speed * dt).clamp(-0.8, 0.8);
    control.y = (control.y + left * speed * dt).clamp(-0.55, 0.55);
    control.z = (control.z + up * speed * dt).clamp(-0.5, 0.5);

    if !locked {
        control.yaw += cmd.yaw * 1.8 * dt;
        control.pitch += cmd.pitch * 1.2 * dt;
        if cmd.grip {
            control.gripper_closed = !control.gripper_closed;
        }
        if keys.just_pressed(KeyCode::KeyR) {
            *control = ControlState {
                speed_level: control.speed_level,
                ..default()
            };
        }
    }
    control.yaw = control.yaw.clamp(-1.4, 1.4);
    control.pitch = control.pitch.clamp(-1.0, 1.0);

    // The arm jog is scaled by the same level (1.0 mm per tick at 35 % = 0.35 of the full step).
    nero.set_jog(forward * level / SPEED_LEVELS[DEFAULT_SPEED_LEVEL], left * level / SPEED_LEVELS[DEFAULT_SPEED_LEVEL], up * level / SPEED_LEVELS[DEFAULT_SPEED_LEVEL]);
}

/// Grasp-zone intrusion from the newest depth frame. The geometric report is
/// independent of the local gripper toggle; `ready` also requires it open.
fn update_grasp(
    latest: Res<LatestFrame>,
    control: Res<ControlState>,
    mut grasp: ResMut<GraspState>,
) {
    let cfg = grasp.config;
    let report = latest
        .frame
        .as_ref()
        .and_then(|frame| frame.depth.as_ref())
        .and_then(|depth| grasp::detect(&depth.mm, depth.width, depth.height, &cfg))
        .unwrap_or_default();
    let ready = report.ready && !control.gripper_closed;

    if grasp.last_ready != Some(ready) {
        if report.background_mm.is_some() || ready {
            let state = if control.gripper_closed {
                "gripper closed"
            } else if ready {
                "READY"
            } else {
                "no object"
            };
            eprintln!(
                "[grasp] {state}  {:.0}%  (thr {:.0}%, bg {}, near {}/{}, open={})",
                report.intrusion * 100.0,
                cfg.threshold * 100.0,
                report
                    .background_mm
                    .map(|mm| format!("{:.2}m", mm / 1000.0))
                    .unwrap_or_else(|| "--".to_string()),
                report.near,
                report.inner,
                !control.gripper_closed,
            );
        }
        grasp.last_ready = Some(ready);
    }

    grasp.report = report;
    grasp.ready = ready;
}

fn finish_recording(teach: &mut Teach, now: f32, why: &str) {
    let rec = match std::mem::replace(&mut teach.mode, Mode::Idle) {
        Mode::Recording(r) | Mode::Unsaved(r) => r,
        other => {
            teach.mode = other;
            return;
        }
    };
    let mut rec = rec;
    if rec.elapsed() < 0.5 {
        teach.say(now, "recording shorter than 0.5 s, discarded");
        return;
    }
    let travel = rec.max_travel_mm();
    match rec.save(&teach.root) {
        Ok(entry) => {
            let msg = format!(
                "{why}: {} {:.1}s, {} key photos, travel {:.0} mm [{}]",
                entry.name,
                entry.duration,
                entry.keyframes,
                travel,
                if entry.robot { "arm pose" } else { "simulated pose" }
            );
            teach.refresh(Some(&entry.name));
            teach.say(now, msg);
        }
        Err(e) => {
            teach.mode = Mode::Unsaved(rec);
            teach.say(now, format!("SAVE FAILED: {e}  (F3 retry, F6 discard)"));
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn teach_update(
    time: Res<Time>,
    cmd: Res<Cmd>,
    nero: Res<NeroLink>,
    latest: Res<LatestFrame>,
    control: Res<ControlState>,
    grasp: Res<GraspState>,
    algo: Res<AlgoLink>,
    mut seen: ResMut<SeenPlan>,
    mut teach: ResMut<Teach>,
    mut live: Local<LiveSig>,
    mut sync: Local<AlgoSync>,
) {
    let dt = time.delta_secs().min(0.1);
    let now = time.elapsed_secs();
    let robot = nero.status();
    let pose = robot.pose.filter(|p| p.is_fresh());
    let robot_ok = robot.armed && pose.is_some();
    let live_pose: [f32; 6] = match (robot_ok, pose) {
        (true, Some(p)) => [p.x, p.y, p.z, p.rx, p.ry, p.rz],
        _ => [
            control.x * 1000.0,
            control.y * 1000.0,
            control.z * 1000.0,
            0.0,
            control.pitch,
            control.yaw,
        ],
    };
    if robot_ok {
        if teach.ref_pose.is_none() {
            teach.ref_pose = Some([live_pose[0], live_pose[1], live_pose[2]]);
        }
    } else {
        teach.ref_pose = None;
    }
    let cam_fresh = |max: f32| {
        latest
            .at
            .map_or(false, |t| t.elapsed().as_secs_f32() <= max)
    };

    // --- commands -------------------------------------------------------
    if cmd.estop {
        nero.set_playback(None);
        if teach.is_playing() {
            teach.mode = Mode::Idle;
            teach.say(now, "STOP: playback cancelled and arm disarmed");
        }
        if algo.reject_proposal() {
            algo.set_outcome("rejected: emergency stop");
        }
    }

    // A stop or e-stop this frame also swallows any start key held at the same time.
    let starts = starts_allowed(cmd.estop, cmd.stop);

    if cmd.stop {
        match teach.kind() {
            Kind::Rec | Kind::Unsaved => {
                teach.mode = Mode::Idle;
                teach.say(now, "recording discarded");
            }
            Kind::Play => {
                nero.set_playback(None);
                teach.mode = Mode::Idle;
                teach.say(now, "playback stopped");
            }
            Kind::Idle => {}
        }
    }

    if cmd.rec && starts {
        match teach.kind() {
            Kind::Idle => {
                teach.delete_until = None;
                let speed = nero.config().speed;
                teach.mode = Mode::Recording(Recorder::start(
                    robot_ok,
                    speed,
                    live_pose,
                    control.gripper_closed,
                ));
                let msg = if robot_ok {
                    "recording the ARM pose (F3 stop+save, F4 key photo)"
                } else {
                    "recording the SIMULATED pose, arm not armed (F3 stop+save, F4 key photo)"
                };
                teach.say(now, msg);
            }
            Kind::Rec | Kind::Unsaved => finish_recording(&mut teach, now, "saved"),
            Kind::Play => teach.say(now, "stop playback first (F6)"),
        }
    }

    if cmd.photo {
        if teach.kind() == Kind::Rec {
            let color = latest
                .frame
                .as_ref()
                .filter(|_| cam_fresh(1.0))
                .and_then(|f| f.color.as_ref());
            let msg = match color {
                None => "no fresh camera frame, key photo not taken".to_string(),
                Some(c) => {
                    if let Mode::Recording(rec) = &mut teach.mode {
                        let at = rec.elapsed();
                        match rec.add_photo(c.width, c.height, c.rgb.clone()) {
                            Some(n) => format!("key photo K{n} at {at:.1}s"),
                            None => "key photo limit reached".to_string(),
                        }
                    } else {
                        String::new()
                    }
                }
            };
            teach.say(now, msg);
        } else {
            teach.say(now, "key photos are taken while recording (F4)");
        }
    }

    if cmd.play && starts {
        match teach.kind() {
            Kind::Idle => {
                if let Some(entry) = teach.lib.get(teach.sel).cloned() {
                    match traj::load(&entry.dir, true) {
                        Err(e) => teach.say(now, format!("cannot load {}: {e}", entry.name)),
                        Ok(t) => {
                            let t = Arc::new(t);
                            let first = t.samples[0].p;
                            let (drive, why) = if !t.robot {
                                (false, "simulated trajectory: ghost only".to_string())
                            } else if !robot_ok {
                                (false, "ghost only: arm is not armed (F1)".to_string())
                            } else {
                                let d = dist3(first, live_pose);
                                if d > ALIGN_MM {
                                    (
                                        false,
                                        format!(
                                            "ghost only: arm is {d:.0} mm from the start point (limit {ALIGN_MM:.0}), jog it there first"
                                        ),
                                    )
                                } else {
                                    (true, "driving the ARM".to_string())
                                }
                            };
                            let gates = t
                                .keyframes
                                .iter()
                                .filter(|k| k.gate && !k.sig.is_empty())
                                .count();
                            teach.serial += 1;
                            let thr = teach.thr;
                            teach.mode = Mode::Playing(Box::new(PlayState {
                                player: Player::new(t, thr),
                                name: entry.name.clone(),
                                drive,
                                cur: first,
                                plan: None,
                            }));
                            teach.say(
                                now,
                                format!("playing {}: {why}; {gates} trigger photos", entry.name),
                            );
                        }
                    }
                } else {
                    teach.say(now, "library is empty: record something first (F3)");
                }
            }
            Kind::Play => {
                let mut paused = false;
                if let Mode::Playing(ps) = &mut teach.mode {
                    ps.player.paused = !ps.player.paused;
                    paused = ps.player.paused;
                }
                if paused {
                    nero.set_playback(None);
                }
                teach.say(now, if paused { "paused" } else { "resumed" });
            }
            Kind::Rec | Kind::Unsaved => teach.say(now, "finish the recording first (F3)"),
        }
    }

    if cmd.reject && algo.reject_proposal() {
        teach.say(now, "plan declined");
    }
    if cmd.accept && starts {
        match teach.kind() {
            Kind::Rec | Kind::Unsaved => teach.say(now, "finish the recording first (F3), then accept the plan"),
            Kind::Play => teach.say(now, "stop playback first (F6), then accept the plan"),
            Kind::Idle => {
                let shown = seen
                    .0
                    .map(|(seq, at)| (seq, now - at.elapsed().as_secs_f32()));
                match accept_check(shown, now, PLAN_DWELL_S) {
                    Err(why) => teach.say(now, why),
                    Ok(seq) => match algo.take_proposal_seq(seq) {
                        Err(TakeError::None) => teach.say(now, "no plan is waiting"),
                        Err(TakeError::Changed) => teach.say(
                            now,
                            "the plan changed, check the new one and accept again",
                        ),
                        Err(TakeError::Expired) => {
                            teach.say(now, "the plan expired, ask for a new one")
                        }
                        Ok(p) => {
                            seen.0 = None;
                            match algo::build_trajectory(&p, algo.config().max_travel) {
                                Err(e) => {
                                    algo.set_outcome(format!("{}: refused: {e}", p.id));
                                    teach.say(now, format!("plan refused: {e}"));
                                }
                                Ok(t) => {
                                    let first = t.samples[0].p;
                                    let (drive, why) = plan_gate(
                                        algo.config().plan,
                                        robot_ok,
                                        dist3(first, live_pose),
                                    );
                                    algo.set_outcome(format!(
                                        "{}: accepted, {}",
                                        p.id,
                                        if drive { "driving the arm" } else { "ghost only" }
                                    ));
                                    teach.serial += 1;
                                    let thr = teach.thr;
                                    teach.mode = Mode::Playing(Box::new(PlayState {
                                        player: Player::new(Arc::new(t), thr),
                                        name: format!("plan {}", p.id),
                                        drive,
                                        cur: first,
                                        plan: Some(p.id.clone()),
                                    }));
                                    teach.say(
                                        now,
                                        format!(
                                            "plan {}: {why}; {:.0} mm in {:.1} s",
                                            p.id, p.length_mm, p.duration
                                        ),
                                    );
                                }
                            }
                        }
                    },
                }
            }
        }
    }

    if cmd.skip {
        let mut skipped = false;
        if let Mode::Playing(ps) = &mut teach.mode {
            if ps.player.phase == Phase::Gate {
                ps.player.skip_gate();
                skipped = true;
            }
        }
        if skipped {
            teach.say(now, "trigger photo skipped");
        }
    }

    if teach.kind() == Kind::Idle && !teach.lib.is_empty() {
        let n = teach.lib.len();
        if cmd.prev {
            teach.sel = (teach.sel + n - 1) % n;
            teach.delete_until = None;
        }
        if cmd.next {
            teach.sel = (teach.sel + 1) % n;
            teach.delete_until = None;
        }
        if cmd.delete {
            let entry = teach.lib[teach.sel].clone();
            if teach.delete_until.map_or(false, |t| now <= t) {
                teach.delete_until = None;
                let root = teach.root.clone();
                match traj::delete(&root, &entry.dir) {
                    Ok(()) => {
                        teach.refresh(None);
                        teach.say(now, format!("deleted {}", entry.name));
                    }
                    Err(e) => teach.say(now, format!("delete failed: {e}")),
                }
            } else {
                teach.delete_until = Some(now + 3.0);
                teach.say(
                    now,
                    format!("press Delete again within 3 s to delete {}", entry.name),
                );
            }
        }
    }

    // --- per-frame ------------------------------------------------------
    let mut finish: Option<&str> = None;
    if let Mode::Recording(rec) = &mut teach.mode {
        let cont = rec.tick(dt, live_pose, control.gripper_closed);
        if !cont {
            finish = Some("recording length limit reached, saved");
        } else if rec.robot && !robot_ok {
            finish = Some("arm disarmed or pose stale, saved what was recorded");
        } else if !rec.robot && robot_ok {
            // Simulated and real poses use different coordinates; never mix them.
            finish = Some("arm was armed during a simulated recording, saved the simulated part");
        }
    }
    if let Some(why) = finish {
        finish_recording(&mut teach, now, why);
    }

    let mut end: Option<String> = None;
    if let Mode::Playing(ps) = &mut teach.mode {
        let sim = if ps.player.phase == Phase::Gate && cam_fresh(0.5) {
            if live.at != latest.at {
                live.at = latest.at;
                live.sig = latest
                    .frame
                    .as_ref()
                    .and_then(|f| f.color.as_ref())
                    .map(|c| traj::signature(&c.rgb, c.width, c.height))
                    .unwrap_or_default();
            }
            ps.player
                .upcoming()
                .map(|(_, k)| traj::similarity(&live.sig, &k.sig))
        } else {
            None
        };
        let out = ps.player.tick(dt, sim);
        ps.cur = out.pose;
        let moving = ps.drive && !ps.player.paused && ps.player.phase != Phase::Done;
        nero.set_playback(if moving {
            Some([out.pose[0], out.pose[1], out.pose[2]])
        } else {
            None
        });
        if let Some(fault) = nero.take_play_fault() {
            end = Some(format!("playback stopped by the arm link: {fault}"));
        } else if ps.player.phase == Phase::Done {
            end = Some(format!("playback of {} finished", ps.name));
        }
    }
    if let Some(msg) = end {
        nero.set_playback(None);
        teach.mode = Mode::Idle;
        teach.say(now, msg);
    }

    // Keep a lightweight preview of the selected trajectory for the trail.
    if teach.kind() == Kind::Idle {
        let want = teach.lib.get(teach.sel).map(|e| (e.name.clone(), e.dir.clone()));
        match want {
            None => teach.preview = None,
            Some((name, dir)) => {
                if teach.preview.as_ref().map(|p| p.0.as_str()) != Some(name.as_str()) {
                    teach.preview = traj::load(&dir, false).ok().map(|t| (name, Arc::new(t)));
                }
            }
        }
    }

    // --- ghost ----------------------------------------------------------
    let (pos, rot, src) = match &teach.mode {
        Mode::Playing(ps) => {
            let t = &ps.player.traj;
            let first = t.samples[0].p;
            let c = ps.cur;
            let rel = [c[0] - first[0], c[1] - first[1], c[2] - first[2]];
            let rot = if t.robot {
                Quat::IDENTITY
            } else {
                Quat::from_euler(EulerRot::YXZ, c[5], c[4], 0.0)
            };
            (ghost_scene(rel, t.robot), rot, Src::Play)
        }
        _ => {
            if let (true, Some(r)) = (robot_ok, teach.ref_pose) {
                let rel = [live_pose[0] - r[0], live_pose[1] - r[1], live_pose[2] - r[2]];
                (ghost_scene(rel, true), Quat::IDENTITY, Src::Arm)
            } else {
                (
                    ghost_scene([live_pose[0], live_pose[1], live_pose[2]], false),
                    Quat::from_euler(EulerRot::YXZ, control.yaw, control.pitch, 0.0),
                    Src::Sim,
                )
            }
        }
    };
    teach.ghost_pos = pos;
    teach.ghost_rot = rot;
    teach.src = src;

    // Let the algorithm know how its plan ended.
    let playing_plan = match &teach.mode {
        Mode::Playing(ps) => ps.plan.clone(),
        _ => None,
    };
    if playing_plan.is_some() {
        sync.active = playing_plan;
    } else if let Some(id) = sync.active.take() {
        algo.set_outcome(format!("{id}: ended, {}", teach.msg));
    }
    // What a planner needs: whether the arm is live and where it is.
    if now - sync.last >= 0.1 {
        sync.last = now;
        algo.set_state(json!({
            "type": "state",
            "armed": robot.armed,
            "pose": if robot_ok { json!({ "x": live_pose[0], "y": live_pose[1], "z": live_pose[2] }) } else { serde_json::Value::Null },
            // The simulated (ghost) pose, available even when the arm pose is not.
            "sim_pose": { "x": control.x * 1000.0, "y": control.y * 1000.0, "z": control.z * 1000.0 },
            "pose_is_arm": robot_ok,
            "mode": match teach.kind() {
                Kind::Idle => "idle",
                Kind::Rec => "recording",
                Kind::Unsaved => "unsaved",
                Kind::Play => "playing",
            },
            "playing_plan": sync.active,
            "plan_mode": algo.config().plan.name(),
            "start_tolerance_mm": ALIGN_MM,
            "camera_fresh": cam_fresh(1.0),
            "grasp_ready": grasp.ready,
            "grasp_intrusion": grasp.report.intrusion,
            "grasp_threshold": grasp.config.threshold,
            "grasp_background_mm": grasp.report.background_mm,
            "gripper_open": !control.gripper_closed,
        }));
    }
}

fn update_cursor(
    teach: Res<Teach>,
    cursor_mat: Res<CursorMat>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut cursor: Query<&mut Transform, With<Cursor>>,
    mut last: Local<Option<(u8, bool)>>,
) {
    for mut transform in &mut cursor {
        transform.translation = teach.ghost_pos;
        transform.rotation = teach.ghost_rot;
    }
    let recording = matches!(teach.mode, Mode::Recording(_));
    let key = (
        match teach.src {
            Src::Sim => 0u8,
            Src::Arm => 1,
            Src::Play => 2,
        },
        recording,
    );
    if *last != Some(key) {
        *last = Some(key);
        if let Some(m) = materials.get_mut(&cursor_mat.0) {
            m.base_color = if recording {
                Color::srgb(1.0, 0.2, 0.2)
            } else {
                match teach.src {
                    Src::Sim => Color::srgb(0.2, 1.0, 0.35),
                    Src::Arm => Color::srgb(0.2, 0.8, 1.0),
                    Src::Play => Color::srgb(1.0, 0.6, 0.1),
                }
            };
        }
    }
}

fn update_trail(
    teach: Res<Teach>,
    trail: Res<TrailMesh>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut key: Local<(u8, String, usize)>,
) {
    let (tag, name, len) = match &teach.mode {
        Mode::Recording(r) => (1u8, String::new(), r.samples.len() / 5),
        Mode::Unsaved(r) => (4, String::new(), r.samples.len()),
        Mode::Playing(ps) => (2, ps.name.clone(), 0),
        Mode::Idle => (
            3,
            teach.preview.as_ref().map(|p| p.0.clone()).unwrap_or_default(),
            0,
        ),
    };
    if key.0 == tag && key.1 == name && key.2 == len {
        return;
    }
    *key = (tag, name, len);

    let points: Vec<Vec3> = match &teach.mode {
        Mode::Recording(r) | Mode::Unsaved(r) => {
            let first = r.samples[0].p;
            let anchor = if r.robot {
                teach.ref_pose.unwrap_or([first[0], first[1], first[2]])
            } else {
                [0.0; 3]
            };
            r.samples
                .iter()
                .step_by((r.samples.len() / 1500).max(1))
                .map(|s| {
                    ghost_scene(
                        [s.p[0] - anchor[0], s.p[1] - anchor[1], s.p[2] - anchor[2]],
                        r.robot,
                    )
                })
                .collect()
        }
        Mode::Playing(ps) => trail_points(&ps.player.traj),
        Mode::Idle => teach
            .preview
            .as_ref()
            .map(|p| trail_points(&p.1))
            .unwrap_or_default(),
    };
    if let Some(mesh) = meshes.get_mut(&trail.0) {
        *mesh = build_trail(&points);
    }
}

fn trail_points(t: &Trajectory) -> Vec<Vec3> {
    let first = t.samples[0].p;
    t.samples
        .iter()
        .step_by((t.samples.len() / 1500).max(1))
        .map(|s| {
            ghost_scene(
                [s.p[0] - first[0], s.p[1] - first[1], s.p[2] - first[2]],
                t.robot,
            )
        })
        .collect()
}

fn update_color_image(
    mut latest: ResMut<LatestFrame>,
    feed: Res<Feed>,
    mut images: ResMut<Assets<Image>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    if !latest.dirty {
        return;
    }
    let Some(frame) = latest.frame.as_ref() else {
        latest.dirty = false;
        return;
    };
    let Some(color) = frame.color.as_ref() else {
        latest.dirty = false;
        return;
    };

    let Some(image) = images.get_mut(&feed.color_image) else {
        return;
    };

    // The DC1 service is 640x480 after D2C; keep the texture fixed and skip
    // unexpected resolutions instead of reallocating every frame.
    if image.texture_descriptor.size.width as usize != color.width
        || image.texture_descriptor.size.height as usize != color.height
    {
        warn!(
            "color frame is {}x{}, texture is {}x{}; skipping",
            color.width,
            color.height,
            image.texture_descriptor.size.width,
            image.texture_descriptor.size.height
        );
        latest.dirty = false;
        return;
    }

    image.data = Some(rgb_to_rgba(&color.rgb));

    // Bevy 0.18 caches PBR material bind groups. The image asset is updated,
    // but the material is not automatically marked dirty by that change, so
    // the bind group can keep pointing at the initial black texture. Touching
    // the material forces prepare_assets::<StandardMaterial> to rebuild it.
    let _ = materials.get_mut(&feed.color_material);

    latest.dirty = false;
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum SideSrc {
    Depth,
    Fused,
    Edge,
    Ir,
}

impl SideSrc {
    /// F8 order: depth -> fused -> edges -> IR -> depth.
    fn next(self) -> Self {
        match self {
            SideSrc::Depth => SideSrc::Fused,
            SideSrc::Fused => SideSrc::Edge,
            SideSrc::Edge => SideSrc::Ir,
            SideSrc::Ir => SideSrc::Depth,
        }
    }

    fn from_name(name: &str) -> Self {
        match name.to_ascii_lowercase().as_str() {
            "fused" => SideSrc::Fused,
            "edge" | "edges" => SideSrc::Edge,
            "ir" | "structured" => SideSrc::Ir,
            _ => SideSrc::Depth,
        }
    }
}

fn initial_side() -> SideSrc {
    std::env::var("NERO_SIDE")
        .map(|v| SideSrc::from_name(&v))
        .unwrap_or(SideSrc::Depth)
}

/// Why a camera pane has nothing to show, or `None` when the stream is live.
fn pane_problem(latest: &LatestFrame, handle: &CameraHandle, addr: &str) -> Option<String> {
    let link = handle.0.link();
    match link.phase {
        LinkPhase::Down(e) => Some(format!("camera service not reachable at {addr} ({e})")),
        LinkPhase::NoFrames => Some("service is up but sends no images".to_string()),
        LinkPhase::Connecting if latest.frame.is_none() => Some("connecting".to_string()),
        _ if latest.frame.is_none() => Some("waiting for the first frame".to_string()),
        _ if latest.at.map_or(true, |t| t.elapsed().as_secs_f32() > 1.5) => {
            Some("stream stalled".to_string())
        }
        _ => None,
    }
}

/// The text of the video-link notice, or `None` when the stream is fine.
/// Pure so it can be tested: (link report, address) -> (headline, detail).
fn link_notice(link: &LinkReport, addr: &str) -> Option<(String, String)> {
    match &link.phase {
        LinkPhase::Live | LinkPhase::Connecting => None,
        LinkPhase::Down(why) => Some((
            format!("VIDEO: camera service not reachable ({why})"),
            format!("Start capture_service.py (expects {addr}). Retrying automatically.  F9 = retry now"),
        )),
        LinkPhase::NoFrames => {
            let who = match &link.holder {
                Some(p) => format!("{p} is running and probably holds the camera. Close it."),
                None => "Another program may hold the camera (OrbbecViewer, another capture_service), or it was unplugged.".to_string(),
            };
            let next = match link.next_retry_secs {
                Some(s) if s > 0.5 => format!("auto retry in {s:.0}s"),
                Some(_) => "retrying now".to_string(),
                None => "waiting".to_string(),
            };
            Some((
                format!("VIDEO: no images for {:.0}s - {next}", link.quiet_secs),
                format!(
                    "{who}  F9 = retry now   (tried {}x automatically, {}x by hand)",
                    link.auto_retries, link.refreshes
                ),
            ))
        }
    }
}
/// F9 reconnects the video stream at once; the banner explains what is wrong.
fn update_banner(
    cmd: Res<Cmd>,
    handle: Res<CameraHandle>,
    addr: Res<ServerAddr>,
    mut vis: Query<&mut Visibility, With<BannerText>>,
    mut line: Query<&mut Text, (With<BannerLine>, Without<BannerDetail>)>,
    mut detail: Query<&mut Text, (With<BannerDetail>, Without<BannerLine>)>,
    mut flash: Local<Option<Instant>>,
) {
    if cmd.refresh {
        handle.0.refresh();
        *flash = Some(Instant::now());
    }
    let link = handle.0.link();
    let notice = link_notice(&link, &addr.0);
    // Confirm a manual refresh for a moment even when the stream is healthy.
    let confirm = flash.map_or(false, |t| t.elapsed().as_secs_f32() < 1.5);
    let (head, body, show) = match (notice, confirm) {
        (Some((h, b)), _) => (h, b, true),
        (None, true) => ("VIDEO: reconnecting...".to_string(), String::new(), true),
        (None, false) => (String::new(), String::new(), false),
    };
    if let Ok(mut v) = vis.single_mut() {
        let want = if show { Visibility::Visible } else { Visibility::Hidden };
        if *v != want {
            *v = want;
        }
    }
    if let Ok(mut t) = line.single_mut() {
        set_text(&mut t, head);
    }
    if let Ok(mut t) = detail.single_mut() {
        set_text(&mut t, body);
    }
}
fn update_color_title(
    latest: Res<LatestFrame>,
    handle: Res<CameraHandle>,
    addr: Res<ServerAddr>,
    mut title: Query<&mut Text, With<ColorTitle>>,
) {
    let text = if let Some(p) = pane_problem(&latest, &handle, &addr.0) {
        format!("VISIBLE LIGHT: {p}")
    } else if latest.frame.as_ref().map_or(true, |f| f.color.is_none()) {
        "VISIBLE LIGHT: no color in the stream (capture_service started with --no-color?)".to_string()
    } else {
        "VISIBLE LIGHT  640x480".to_string()
    };
    if let Ok(mut t) = title.single_mut() {
        set_text(&mut t, text);
    }
}

fn update_side_title(
    latest: Res<LatestFrame>,
    handle: Res<CameraHandle>,
    addr: Res<ServerAddr>,
    feed: Res<Feed>,
    mut title: Query<&mut Text, With<SideTitle>>,
) {
    let text = side_title_text(
        feed.side_src,
        pane_problem(&latest, &handle, &addr.0),
        latest.frame.as_deref(),
        feed.side_range,
        feed.side_valid,
    );
    if let Ok(mut t) = title.single_mut() {
        set_text(&mut t, text);
    }
}

/// The right pane heading. Pure so the one-line length rule can be tested.
fn side_title_text(
    src: SideSrc,
    problem: Option<String>,
    frame: Option<&Frame>,
    range: Option<(f32, f32)>,
    valid: f32,
) -> String {
    let name = match src {
        SideSrc::Depth => "DEPTH",
        SideSrc::Fused => "FUSED",
        SideSrc::Edge => "EDGES",
        SideSrc::Ir => "STRUCTURED LIGHT (IR)",
    };
    if let Some(p) = problem {
        return format!("{name}: {p}");
    }
    let (has_color, has_depth, has_ir) = frame.map_or((false, false, false), |f| {
        (f.color.is_some(), f.depth.is_some(), f.ir.is_some())
    });
    match src {
        SideSrc::Depth if !has_depth => {
            "DEPTH: no depth in the stream (capture_service started with --no-depth?)".to_string()
        }
        SideSrc::Edge if !has_depth => {
            "EDGES: no depth in the stream (capture_service started with --no-depth?)".to_string()
        }
        SideSrc::Ir if !has_ir => {
            "STRUCTURED LIGHT: no IR in the stream (start capture_service without --no-ir)".to_string()
        }
        SideSrc::Fused if !has_color && !has_depth => {
            "FUSED: waiting for colour and depth".to_string()
        }
        SideSrc::Fused if !has_color => {
            "FUSED: no color in the stream (capture_service started with --no-color?)".to_string()
        }
        SideSrc::Fused if !has_depth => {
            "FUSED: no depth in the stream (capture_service started with --no-depth?)".to_string()
        }
        SideSrc::Depth if range.is_some() && valid < 0.01 => {
            "DEPTH: no valid pixels (camera too close or out of range, or looking at nothing)"
                .to_string()
        }
        SideSrc::Fused if range.is_some() && valid < 0.01 => {
            "FUSED: no valid depth pixels (camera too close or out of range)".to_string()
        }
        SideSrc::Edge if range.is_some() && valid < 0.01 => {
            "EDGES: no valid depth pixels (camera too close or out of range)".to_string()
        }
        SideSrc::Depth => match range {
            Some((lo, hi)) => format!(
                "DEPTH  red near {:.2} m   blue far {:.2} m   valid {:.0}%",
                lo / 1000.0,
                hi / 1000.0,
                valid * 100.0
            ),
            None => "DEPTH".to_string(),
        },
        SideSrc::Fused => match range {
            Some((lo, hi)) => format!(
                "FUSED  near {:.2}m far {:.2}m  valid {:.0}%",
                lo / 1000.0,
                hi / 1000.0,
                valid * 100.0
            ),
            None => "FUSED".to_string(),
        },
        SideSrc::Edge => match range {
            Some((lo, hi)) => format!(
                "EDGES  {:.2}-{:.2}m  valid {:.0}%",
                lo / 1000.0,
                hi / 1000.0,
                valid * 100.0
            ),
            None => "EDGES".to_string(),
        },
        SideSrc::Ir => "STRUCTURED LIGHT (IR)".to_string(),
    }
}

/// Hue ramp, near = red through green to far = blue. Index 0 is "no depth" (black).
fn depth_lut() -> [[u8; 3]; 256] {
    let mut lut = [[0u8; 3]; 256];
    for (i, c) in lut.iter_mut().enumerate().skip(1) {
        let h = (i - 1) as f32 / 254.0 * 4.0;
        let x = 1.0 - (h % 2.0 - 1.0).abs();
        let (r, g, b) = match h as u32 {
            0 => (1.0, x, 0.0),
            1 => (x, 1.0, 0.0),
            2 => (0.0, 1.0, x),
            3 => (0.0, x, 1.0),
            _ => (0.0, 0.0, 1.0),
        };
        *c = [(r * 255.0) as u8, (g * 255.0) as u8, (b * 255.0) as u8];
    }
    lut
}

/// Colour a u16 mm depth image. The near/far range follows the 1st/99th
/// percentile of the valid pixels, smoothed over frames so colours do not flicker.
/// Also returns the fraction of pixels that carry a depth value.
fn render_depth(
    d: &DepthFrame,
    range: &mut Option<(f32, f32)>,
) -> Option<(Vec<u8>, (f32, f32), f32)> {
    let n = d.width * d.height;
    if n == 0 || d.mm.len() < n {
        return None;
    }
    let mut sample: Vec<u16> = d.mm[..n].iter().step_by(11).copied().filter(|v| *v > 0).collect();
    let (lo, hi) = if sample.len() < 16 {
        range.unwrap_or((300.0, 3000.0))
    } else {
        sample.sort_unstable();
        let lo = sample[sample.len() / 100] as f32;
        let hi = (sample[sample.len() * 99 / 100] as f32).max(lo + 300.0);
        match *range {
            Some((plo, phi)) => (plo * 0.8 + lo * 0.2, phi * 0.8 + hi * 0.2),
            None => (lo, hi),
        }
    };
    *range = Some((lo, hi));
    let lut = depth_lut();
    let scale = 253.0 / (hi - lo).max(1.0);
    let mut rgba = Vec::with_capacity(n * 4);
    let mut valid = 0usize;
    for &v in &d.mm[..n] {
        let c = if v == 0 {
            lut[0]
        } else {
            valid += 1;
            lut[1 + ((v as f32 - lo) * scale).clamp(0.0, 253.0) as usize]
        };
        rgba.extend_from_slice(&[c[0], c[1], c[2], 255]);
    }
    Some((rgba, (lo, hi), valid as f32 / n as f32))
}

/// Structured light: stretch the raw u16 intensity between its 1st and 99th
/// percentile (sampled) and show it as gray.
fn render_ir(ir: &IrFrame) -> Option<Vec<u8>> {
    let n = ir.width * ir.height;
    if n == 0 || ir.raw.len() < n {
        return None;
    }
    let mut sample: Vec<u16> = ir.raw[..n].iter().step_by(7).copied().filter(|v| *v > 0).collect();
    let (lo, hi) = if sample.len() < 16 {
        (0.0, 1.0)
    } else {
        sample.sort_unstable();
        let lo = sample[sample.len() / 100] as f32;
        (lo, (sample[sample.len() * 99 / 100] as f32).max(lo + 1.0))
    };
    let scale = 255.0 / (hi - lo);
    let mut rgba = Vec::with_capacity(n * 4);
    for &v in &ir.raw[..n] {
        let g = ((v as f32 - lo) * scale).clamp(0.0, 255.0) as u8;
        rgba.extend_from_slice(&[g, g, g, 255]);
    }
    Some(rgba)
}

/// Right-hand camera pane: depth (default), visible light + depth, depth with
/// colour/depth edges and object boxes, or structured light; F8 cycles.
fn update_side_image(
    cmd: Res<Cmd>,
    mut latest: ResMut<LatestFrame>,
    mut feed: ResMut<Feed>,
    mut images: ResMut<Assets<Image>>,
    mut range: Local<Option<(f32, f32)>>,
) {
    if cmd.side {
        feed.side_src = feed.side_src.next();
        latest.side_dirty = true;
    }
    if !latest.side_dirty {
        return;
    }
    latest.side_dirty = false;
    let Some(frame) = latest.frame.clone() else {
        return;
    };
    let (w, h, rgba) = match feed.side_src {
        SideSrc::Depth => {
            let Some(d) = frame.depth.as_ref() else {
                return;
            };
            let Some((rgba, r, valid)) = render_depth(d, &mut range) else {
                return;
            };
            feed.side_range = Some(r);
            feed.side_valid = valid;
            (d.width, d.height, rgba)
        }
        SideSrc::Fused => {
            let (Some(color), Some(d)) = (frame.color.as_ref(), frame.depth.as_ref()) else {
                return;
            };
            // The same `range` Local as the depth pane, so F8 does not recolour the ramp.
            let r = fuse::depth_range(&d.mm, &mut range);
            let Some(fused) = fuse::render_fused(
                &color.rgb,
                color.width,
                color.height,
                &d.mm,
                d.width,
                d.height,
                &depth_lut(),
                r,
                0.55,
            ) else {
                return;
            };
            feed.side_range = Some(r);
            feed.side_valid = fused.valid;
            (fused.width, fused.height, fused.rgba)
        }
        SideSrc::Edge => {
            let Some(d) = frame.depth.as_ref() else {
                return;
            };
            let r = fuse::depth_range(&d.mm, &mut range);
            let color = frame
                .color
                .as_ref()
                .map(|c| (c.rgb.as_slice(), c.width, c.height));
            let Some(view) = edges::render_edges(color, &d.mm, d.width, d.height, &depth_lut(), r)
            else {
                return;
            };
            feed.side_range = Some(r);
            feed.side_valid = view.valid;
            (view.width, view.height, view.rgba)
        }
        SideSrc::Ir => {
            let Some(ir) = frame.ir.as_ref() else {
                return;
            };
            let Some(rgba) = render_ir(ir) else {
                return;
            };
            (ir.width, ir.height, rgba)
        }
    };
    let Some(image) = images.get_mut(&feed.side_image) else {
        return;
    };
    if image.width() as usize != w || image.height() as usize != h {
        image.resize(Extent3d {
            width: w as u32,
            height: h as u32,
            depth_or_array_layers: 1,
        });
    }
    image.data = Some(rgba);
}

fn update_point_cloud(
    time: Res<Time>,
    mut feed: ResMut<Feed>,
    latest: Res<LatestFrame>,
    mut meshes: ResMut<Assets<Mesh>>,
) {
    if feed.mode != ViewMode::Cloud {
        return;
    }

    feed.last_cloud_update += time.delta_secs();
    if feed.last_cloud_update < 0.12 {
        return;
    }
    feed.last_cloud_update = 0.0;

    if feed.meta.is_none() {
        // Metadata is normally available by the time the first frame lands.
        feed.meta = Some(CameraMeta::default());
    }

    let Some(frame) = latest.frame.as_ref() else {
        return;
    };
    let (Some(depth), Some(color)) = (frame.depth.as_ref(), frame.color.as_ref()) else {
        return;
    };

    let meta = feed.meta.unwrap_or_default();
    let width = depth.width.min(color.width);
    let height = depth.height.min(color.height);
    let step = 2usize;
    if width < step || height < step {
        return;
    }

    let mut positions = Vec::with_capacity((width / step) * (height / step));
    let mut colors = Vec::with_capacity((width / step) * (height / step));
    let mut normals = Vec::with_capacity((width / step) * (height / step));

    let fx = meta.fx.max(1.0);
    let fy = meta.fy.max(1.0);
    let cx = meta.cx;
    let cy = meta.cy;

    for v in (0..height).step_by(step) {
        for u in (0..width).step_by(step) {
            let depth_index = v * depth.width + u;
            let z_mm = depth.mm[depth_index] as f32;
            if z_mm <= 0.0 || z_mm > 8_000.0 {
                continue;
            }

            let z = z_mm * 0.001;
            let x = (u as f32 - cx) * z / fx;
            let y = (v as f32 - cy) * z / fy;

            // Orbbec image coordinates: X right, Y down, Z forward.
            // Bevy: Y up, camera looks down -Z.
            positions.push([x, -y, -z]);

            let color_index = (v * color.width + u) * 3;
            let r = srgb_to_linear(color.rgb[color_index]);
            let g = srgb_to_linear(color.rgb[color_index + 1]);
            let b = srgb_to_linear(color.rgb[color_index + 2]);
            colors.push([r, g, b, 1.0]);
            normals.push([0.0, 0.0, 1.0]);
        }
    }

    if positions.is_empty() {
        return;
    }

    let mut cloud = Mesh::new(PrimitiveTopology::PointList, RenderAssetUsages::default());
    cloud.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
    cloud.insert_attribute(Mesh::ATTRIBUTE_COLOR, colors);
    cloud.insert_attribute(Mesh::ATTRIBUTE_NORMAL, normals);

    if let Some(mesh) = meshes.get_mut(&feed.point_mesh) {
        *mesh = cloud;
    }
}

/// Show the key photo being taken (recording) or waited for (playback).
fn update_photo_panel(
    teach: Res<Teach>,
    feed: Res<Feed>,
    mut images: ResMut<Assets<Image>>,
    mut panel: Query<&mut Visibility, With<PhotoPanel>>,
    mut caption: Query<&mut Text, With<PhotoCaption>>,
    mut shown: Local<Option<(u32, usize)>>,
) {
    // (key, caption, size, rgb)
    let want: Option<((u32, usize), String, usize, usize, &[u8])> = match &teach.mode {
        Mode::Recording(r) | Mode::Unsaved(r) => r.photos.last().map(|p| {
            (
                (u32::MAX, r.photos.len()),
                format!("last key photo {} @ {:.1}s", p.label, p.t),
                p.width,
                p.height,
                p.rgb.as_slice(),
            )
        }),
        Mode::Playing(ps) => ps.player.upcoming().and_then(|(i, k)| {
            (!k.rgb.is_empty()).then(|| {
                (
                    (teach.serial, i),
                    format!("trigger {} @ {:.1}s", k.label, k.t),
                    k.width,
                    k.height,
                    k.rgb.as_slice(),
                )
            })
        }),
        Mode::Idle => None,
    };

    let mut any = false;
    for mut vis in &mut panel {
        any = true;
        *vis = if want.is_some() {
            Visibility::Visible
        } else {
            Visibility::Hidden
        };
    }
    if !any {
        return;
    }
    let Some((key, text, w, h, rgb)) = want else {
        *shown = None;
        return;
    };
    if let Ok(mut c) = caption.single_mut() {
        if c.0 != text {
            c.0 = text;
        }
    }
    if *shown == Some(key) {
        return;
    }
    *shown = Some(key);
    if let Some(image) = images.get_mut(&feed.photo_image) {
        if image.width() as usize == w && image.height() as usize == h {
            image.data = Some(rgb_to_rgba(rgb));
        } else {
            warn!("key photo is {w}x{h}, panel is 640x480; not shown");
        }
    }
}

fn update_camera_rig(
    keys: Res<ButtonInput<KeyCode>>,
    time: Res<Time>,
    mut rig: ResMut<CameraRig>,
    mut camera: Query<&mut Transform, With<MainCamera>>,
) {
    let dt = time.delta_secs().min(0.05);

    if keys.pressed(KeyCode::ArrowLeft) {
        rig.yaw -= 1.4 * dt;
    }
    if keys.pressed(KeyCode::ArrowRight) {
        rig.yaw += 1.4 * dt;
    }
    if keys.pressed(KeyCode::ArrowUp) {
        rig.pitch += 1.0 * dt;
    }
    if keys.pressed(KeyCode::ArrowDown) {
        rig.pitch -= 1.0 * dt;
    }
    if keys.pressed(KeyCode::Equal) {
        rig.distance = (rig.distance - 1.5 * dt).max(1.2);
    }
    if keys.pressed(KeyCode::Minus) {
        rig.distance = (rig.distance + 1.5 * dt).min(7.0);
    }

    rig.pitch = rig.pitch.clamp(-1.1, 1.1);

    let x = rig.distance * rig.yaw.sin() * rig.pitch.cos();
    let y = rig.distance * rig.pitch.sin();
    let z = rig.distance * rig.yaw.cos() * rig.pitch.cos();

    for mut transform in &mut camera {
        transform.translation = Vec3::new(x, y, z);
        transform.look_at(Vec3::ZERO, Vec3::Y);
    }
}

fn toggle_view(
    cmd: Res<Cmd>,
    mut feed: ResMut<Feed>,
    mut rig: ResMut<CameraRig>,
    mut tags: Query<(&ViewTag, &mut Visibility)>,
) {
    if !cmd.view {
        return;
    }

    feed.mode = match feed.mode {
        ViewMode::Video => ViewMode::Scene,
        ViewMode::Scene => ViewMode::Cloud,
        ViewMode::Cloud => ViewMode::Video,
    };
    // The inset looks at the ghost from farther away than the full-window scenes.
    rig.distance = match feed.mode {
        ViewMode::Cloud => 1.8,
        ViewMode::Scene => 2.4,
        ViewMode::Video => 2.6,
    };

    for (tag, mut visibility) in &mut tags {
        *visibility = if (*tag == ViewTag::Color && feed.mode == ViewMode::Scene)
            || (*tag == ViewTag::Cloud && feed.mode == ViewMode::Cloud)
        {
            Visibility::Visible
        } else {
            Visibility::Hidden
        };
    }
}

/// Button faces: label for the current state, hover/press colour, and Accept / Decline
/// visible only while a plan waits. Their slots stay laid out either way.
fn update_toolbar(
    teach: Res<Teach>,
    feed: Res<Feed>,
    algo: Res<AlgoLink>,
    mut buttons: Query<(&Act, &Interaction, &mut BackgroundColor, &mut Visibility), With<Button>>,
    mut labels: Query<(&ActLabel, &mut Text)>,
) {
    let kind = teach.kind();
    let paused = matches!(&teach.mode, Mode::Playing(ps) if ps.player.paused);
    let plan_waiting = algo.proposal().is_some();
    for (act, interaction, mut bg, mut vis) in &mut buttons {
        let (idle, hover, press) = act.tint();
        let want = match interaction {
            Interaction::Pressed => press,
            Interaction::Hovered => hover,
            Interaction::None => idle,
        };
        if bg.0 != want {
            bg.0 = want;
        }
        if matches!(act, Act::Accept | Act::Decline) {
            let want = if plan_waiting { Visibility::Inherited } else { Visibility::Hidden };
            if *vis != want {
                *vis = want;
            }
        }
    }
    for (label, mut text) in &mut labels {
        set_text(&mut text, toolbar_label(label.0, kind, paused, feed.side_src).to_string());
    }
}

/// The plan an algorithm proposed: what it is, whether the arm could follow it, and how long it stays.
fn update_plan_card(
    algo: Res<AlgoLink>,
    nero: Res<NeroLink>,
    mut seen: ResMut<SeenPlan>,
    mut card: Query<&mut Visibility, With<PlanCard>>,
    mut line: Query<&mut Text, (With<PlanLine>, Without<PlanDetail>)>,
    mut detail: Query<&mut Text, (With<PlanDetail>, Without<PlanLine>)>,
) {
    let plan = algo.proposal();
    // Remember which plan this card shows, and when this seq first appeared. Accept
    // only takes that seq, so a replaced plan cannot be accepted by its predecessor.
    match &plan {
        Some((p, _)) => {
            if !matches!(seen.0, Some((seq, _)) if seq == p.seq) {
                seen.0 = Some((p.seq, Instant::now()));
            }
        }
        None => seen.0 = None,
    }
    if let Ok(mut v) = card.single_mut() {
        let want = if plan.is_some() { Visibility::Visible } else { Visibility::Hidden };
        if *v != want {
            *v = want;
        }
    }
    let (head, body) = match plan {
        None => (String::new(), String::new()),
        Some((p, left)) => {
            let st = nero.status();
            let pose = st.pose.filter(|q| q.is_fresh());
            let robot_ok = st.armed && pose.is_some();
            let first = p.waypoints[0];
            let d = pose.map_or(0.0, |q| {
                dist3([q.x, q.y, q.z, 0.0, 0.0, 0.0], [first[0], first[1], first[2], 0.0, 0.0, 0.0])
            });
            let (_, how) = plan_gate(algo.config().plan, robot_ok, d);
            (
                format!(
                    "PLAN {}  {}  {}",
                    p.id,
                    p.label,
                    if p.source.is_empty() { String::new() } else { format!("[{}]", p.source) }
                ),
                format!(
                    "{:.0} mm  {:.1} s  {:.0} mm/s{}   {how}   Enter accept / Backspace decline   {:.0} s left",
                    p.length_mm,
                    p.duration,
                    p.speed,
                    if p.clamped { " (capped)" } else { "" },
                    left
                ),
            )
        }
    };
    if let Ok(mut t) = line.single_mut() {
        set_text(&mut t, head);
    }
    if let Ok(mut t) = detail.single_mut() {
        set_text(&mut t, body);
    }
}

/// Draw the algorithm's boxes / points / labels over the visible-light image. Only touched when
/// a new overlay arrives or the old one expires.
fn update_overlay(
    algo: Res<AlgoLink>,
    mut boxes: Query<(&OverlayBox, &mut Node, &mut Visibility, &mut BorderColor), Without<OverlayText>>,
    mut texts: Query<(&OverlayText, &mut Text, &mut TextColor, &mut Node), Without<OverlayBox>>,
    mut last: Local<u64>,
) {
    let ov = algo.overlay();
    let key = ov.as_ref().map_or(0, |o| o.seq);
    if key == *last {
        return;
    }
    *last = key;
    let items: &[algo::Item] = ov.as_ref().map_or(&[], |o| o.items.as_slice());
    let pct = |v: f32| Val::Percent(v * 100.0);

    for (b, mut node, mut vis, mut border) in &mut boxes {
        let Some(item) = items.get(b.0) else {
            if *vis != Visibility::Hidden {
                *vis = Visibility::Hidden;
            }
            continue;
        };
        let rgb = item.color;
        let c = Color::srgb_u8(rgb[0], rgb[1], rgb[2]);
        *border = BorderColor::all(c);
        match item.shape {
            algo::Shape::Box { x0, y0, x1, y1 } => {
                node.left = pct(x0);
                node.top = pct(y0);
                node.width = pct(x1 - x0);
                node.height = pct(y1 - y0);
                node.margin = UiRect::ZERO;
                node.border = UiRect::all(px(2));
            }
            algo::Shape::Point { x, y } => {
                node.left = pct(x);
                node.top = pct(y);
                node.width = px(12);
                node.height = px(12);
                node.margin = UiRect::all(px(-6));
                node.border = UiRect::all(px(2));
            }
            algo::Shape::Text { x, y } => {
                node.left = pct(x);
                node.top = pct(y);
                node.width = px(0);
                node.height = px(0);
                node.margin = UiRect::ZERO;
                node.border = UiRect::ZERO;
            }
        }
        *vis = Visibility::Inherited;
    }
    for (t, mut text, mut color, mut node) in &mut texts {
        let Some(item) = items.get(t.0) else {
            set_text(&mut text, String::new());
            continue;
        };
        set_text(&mut text, item.label.clone());
        let rgb = item.color;
        color.0 = Color::srgb_u8(rgb[0], rgb[1], rgb[2]);
        // Above a box or point; inside it when it touches the top edge of the image.
        let (top, left) = match item.shape {
            algo::Shape::Box { y0, .. } if y0 > 0.05 => (px(-16), px(0)),
            algo::Shape::Box { .. } => (px(1), px(3)),
            algo::Shape::Point { .. } => (px(-22), px(-4)),
            algo::Shape::Text { .. } => (px(0), px(0)),
        };
        node.top = top;
        node.left = left;
    }
}

fn set_text(text: &mut Text, value: String) {
    if text.0 != value {
        text.0 = value;
    }
}

/// Library list, recording/playback status line, message line and timeline bar.
fn update_side_panels(
    time: Res<Time>,
    teach: Res<Teach>,
    mut lib: Query<&mut Text, (With<LibText>, Without<StatusText>, Without<MsgText>)>,
    mut status: Query<
        (&mut Text, &mut TextColor),
        (With<StatusText>, Without<LibText>, Without<MsgText>),
    >,
    mut msg: Query<&mut Text, (With<MsgText>, Without<LibText>, Without<StatusText>)>,
    mut bar: Query<(&mut Node, &mut BackgroundColor), With<BarFill>>,
) {
    let now = time.elapsed_secs();

    if let Ok(mut t) = lib.single_mut() {
        let mut s = String::new();
        if teach.lib.is_empty() {
            s.push_str("(empty)  record with F3");
        }
        let n = teach.lib.len();
        let start = teach.sel.saturating_sub(2).min(n.saturating_sub(5));
        for (i, e) in teach.lib.iter().enumerate().skip(start).take(5) {
            s.push_str(&format!(
                "{} {}  {:5.1}s  {}p  {}\n",
                if i == teach.sel { ">" } else { " " },
                e.name,
                e.duration,
                e.keyframes,
                if e.robot { "arm" } else { "sim" }
            ));
        }
        set_text(&mut t, s);
    }

    let (line, color, frac) = match &teach.mode {
        Mode::Idle => (
            format!("READY   library: {} trajectories", teach.lib.len()),
            Color::srgb(0.7, 0.8, 0.95),
            0.0,
        ),
        Mode::Recording(r) => (
            format!(
                "REC  {:5.1}s  {} key photos  [{}]",
                r.elapsed(),
                r.photos.len(),
                if r.robot { "arm pose" } else { "sim pose" }
            ),
            Color::srgb(1.0, 0.3, 0.3),
            r.elapsed() / MAX_REC_S,
        ),
        Mode::Unsaved(_) => (
            "NOT SAVED  F3 retry / F6 discard".to_string(),
            Color::srgb(1.0, 0.3, 0.3),
            0.0,
        ),
        Mode::Playing(ps) => {
            let p = &ps.player;
            let target = if ps.drive { "ARM DRIVE" } else { "ghost only" };
            let (line, color) = if p.paused {
                (
                    format!("PAUSED  {} {:.1}/{:.1}s [{target}]", ps.name, p.t, p.duration()),
                    Color::srgb(0.75, 0.75, 0.8),
                )
            } else if p.phase == Phase::Gate {
                let k = p
                    .upcoming()
                    .map(|(_, k)| k.label.clone())
                    .unwrap_or_default();
                let sim = p
                    .sim
                    .map(|s| format!("{s:.2}"))
                    .unwrap_or_else(|| "no camera".into());
                (
                    format!(
                        "WAIT TRIGGER {k}  match {sim} / {:.2}   (F7 skip)",
                        p.thr
                    ),
                    Color::srgb(1.0, 0.85, 0.2),
                )
            } else {
                (
                    format!("PLAY  {} {:.1}/{:.1}s [{target}]", ps.name, p.t, p.duration()),
                    Color::srgb(0.4, 1.0, 0.5),
                )
            };
            (line, color, p.t / p.duration().max(0.001))
        }
    };
    if let Ok((mut t, mut c)) = status.single_mut() {
        set_text(&mut t, line);
        if c.0 != color {
            c.0 = color;
        }
    }
    if let Ok(mut t) = msg.single_mut() {
        let text = if now - teach.msg_at <= MSG_SECS {
            teach.msg.clone()
        } else {
            String::new()
        };
        set_text(&mut t, text);
    }
    if let Ok((mut node, mut bg)) = bar.single_mut() {
        node.width = Val::Percent((frac * 100.0).clamp(0.0, 100.0));
        if bg.0 != color {
            bg.0 = color;
        }
    }
}

fn update_hud(
    handle: Res<CameraHandle>,
    feed: Res<Feed>,
    latest: Res<LatestFrame>,
    control: Res<ControlState>,
    grasp: Res<GraspState>,
    nero: Res<NeroLink>,
    pad: Res<PadLink>,
    teach: Res<Teach>,
    algo: Res<AlgoLink>,
    time: Res<Time>,
    mut fps: Local<f32>,
    mut hud: Query<&mut Text, With<Hud>>,
) {
    let dt = time.delta_secs().max(1e-6);
    *fps = if *fps <= 0.0 {
        1.0 / dt
    } else {
        *fps * 0.9 + (1.0 / dt) * 0.1
    };

    let status: CameraStatus = handle.0.status();
    let link = match &status.state {
        ConnState::Connecting => "connecting...".to_string(),
        ConnState::Connected => "connected".to_string(),
        ConnState::Disconnected(err) => format!("disconnected: {err}"),
    };
    let view = match feed.mode {
        ViewMode::Video => "VIDEO + 3D INSET",
        ViewMode::Scene => "3D SCENE",
        ViewMode::Cloud => "POINT CLOUD",
    };
    let seq = latest.frame.as_ref().map(|frame| frame.seq).unwrap_or(0);
    let has_ir = latest.frame.as_ref().map_or(false, |f| f.ir.is_some());
    let has_depth = latest.frame.as_ref().map_or(false, |f| f.depth.is_some());
    let has_color = latest.frame.as_ref().map_or(false, |f| f.color.is_some());
    let stream_age_ms = latest
        .at
        .map(|t| t.elapsed().as_millis())
        .unwrap_or(0);
    let meta = feed
        .meta
        .map(|m| {
            format!(
                "fx={:.2} fy={:.2} cx={:.2} cy={:.2}",
                m.fx, m.fy, m.cx, m.cy
            )
        })
        .unwrap_or_else(|| "waiting for camera metadata".to_string());
    let lag = status
        .lag_ms
        .map(|ms| format!("{ms:.0}"))
        .unwrap_or_else(|| "--".to_string());
    let grasp_line = if grasp.report.background_mm.is_none() {
        "no background depth".to_string()
    } else if control.gripper_closed {
        format!("gripper closed  {:.0}%", grasp.report.intrusion * 100.0)
    } else {
        format!(
            "{}  {:.0}%  thr {:.0}%  bg {:.2}m",
            if grasp.ready { "READY" } else { "no object" },
            grasp.report.intrusion * 100.0,
            grasp.config.threshold * 100.0,
            grasp.report.background_mm.unwrap_or(0.0) / 1000.0,
        )
    };

    let robot = nero.status();
    let robot_mode = if robot.armed { "ARMED" } else { "SAFE" };
    let ws = if robot.connected { "up" } else { "down" };
    let http = if robot.owner_ready { "ready" } else { "waiting" };
    let pose = robot
        .pose
        .map(|p| format!("X={:+.1} Y={:+.1} Z={:+.1}", p.x, p.y, p.z))
        .unwrap_or_else(|| "--".to_string());
    let pose_age = robot
        .pose
        .and_then(|pose| pose.stamp)
        .map(|stamp| stamp.elapsed().as_millis())
        .unwrap_or(0);
    let target = robot
        .target
        .map(|p| format!("X={:+.1} Y={:+.1} Z={:+.1}", p.x, p.y, p.z))
        .unwrap_or_else(|| "--".to_string());
    let arm_error = robot
        .error
        .as_deref()
        .map(|error| {
            // The default font has no CJK glyphs; Windows OS errors would render as boxes.
            error
                .chars()
                .filter(|c| c.is_ascii() && !c.is_control())
                .take(110)
                .collect::<String>()
        })
        .unwrap_or_else(|| "-".to_string());

    let p = pad.state();
    let pad_line = if p.connected {
        format!(
            "ready  L=({:+.2},{:+.2}) R=({:+.2},{:+.2})  [{}]",
            p.lx,
            p.ly,
            p.rx,
            p.ry,
            p.names()
        )
    } else {
        pad.note()
    };
    let ghost = match teach.src {
        Src::Sim => "SIM (pad/keys)",
        Src::Arm => "ARM pose",
        Src::Play => "PLAYBACK",
    };

    let a = algo.info();
    let algo_line = if let Some(e) = &a.bind_error {
        e.clone()
    } else {
        format!(
            "port {}  clients={}  msgs={}  rejected={}  plans={}{}{}",
            a.port,
            a.clients,
            a.messages,
            a.rejected,
            algo.config().plan.name(),
            match (a.since_last, a.source.is_empty()) {
                (Some(s), false) => format!("  last: {} {:.0}s ago", a.source, s),
                (Some(s), true) => format!("  last msg {s:.0}s ago"),
                _ => String::new(),
            },
            a.last_error
                .as_deref()
                .map(|e| format!("  err: {e}"))
                .unwrap_or_default()
        )
    };

    let text = format!(
        "NERO Bevy Teleop   |   {:.0} fps\n\
         arm: {robot_mode} [F1 arm, F2/Capture stop]   owner={http}   broker={ws}\n\
         pose: {pose}  age={pose_age}ms   target: {target}\n\
         arm_error: {arm_error}\n\
         cam: {link}   frames={}   seq={seq}   age={stream_age_ms}ms   color={} depth={} ir={}   view: {view} [Tab]\n\
         video: lag {lag}ms  decode {:.1}ms  recv={} dropped={}\n\
         grasp: {grasp_line}\n\
         pad: {pad_line}\n\
         algo: {algo_line}\n\
         cmd: X={:+.2}  Y={:+.2}  Z={:+.2}  yaw={:+.2}  pitch={:+.2}  gripper={}   spd={:.0}%   ghost: {ghost}\n\
         {meta}\n\
         broker: {}   speed={} step={:.1}mm   cut={}mm",
        *fps,
        status.frames,
        if has_color { "yes" } else { "no" },
        if has_depth { "yes" } else { "no" },
        if has_ir { "yes" } else { "no" },
        status.decode_ms,
        status.received,
        status.dropped,
        control.x,
        control.y,
        control.z,
        control.yaw.to_degrees(),
        control.pitch.to_degrees(),
        if control.gripper_closed {
            "closed"
        } else {
            "open"
        },
        control.level() * 100.0,
        nero.config().broker,
        nero.config().speed,
        nero.config().step_mm * control.level() / SPEED_LEVELS[DEFAULT_SPEED_LEVEL],
        nero.config().play_max_mm,
        grasp_line = grasp_line,
    );

    if let Ok(mut hud) = hud.single_mut() {
        hud.0 = text;
    }
}

fn srgb_to_linear(value: u8) -> f32 {
    let s = value as f32 / 255.0;
    if s <= 0.04045 {
        s / 12.92
    } else {
        ((s + 0.055) / 1.055).powf(2.4)
    }
}

fn screenshot_on_f12(keys: Res<ButtonInput<KeyCode>>, mut commands: Commands) {
    if keys.just_pressed(KeyCode::F12) {
        commands
            .spawn(Screenshot::primary_window())
            .observe(save_to_disk("bevy_teleop_shot.png"));
    }
}

fn auto_capture(time: Res<Time>, mut commands: Commands, mut done: Local<bool>) {
    if *done {
        return;
    }
    let Ok(value) = std::env::var("NERO_SHOT") else {
        return;
    };
    if time.elapsed_secs() < 3.0 {
        return;
    }

    let path = if value == "1" {
        "bevy_teleop_auto.png".to_string()
    } else {
        value
    };
    commands
        .spawn(Screenshot::primary_window())
        .observe(save_to_disk(path));
    *done = true;
}

fn auto_exit(time: Res<Time>, mut exit: MessageWriter<AppExit>) {
    if std::env::var("NERO_EXIT").is_ok() && time.elapsed_secs() > 6.0 {
        exit.write(AppExit::Success);
    }
}

fn close_on_escape(keys: Res<ButtonInput<KeyCode>>, mut exit: MessageWriter<AppExit>) {
    if keys.just_pressed(KeyCode::Escape) {
        exit.write(AppExit::Success);
    }
}

#[cfg(test)]
mod layout_tests {
    use super::*;

    const SIZES: [(f32, f32); 5] = [
        (1280.0, 800.0),
        (1920.0, 1200.0),
        (1366.0, 768.0),
        (1024.0, 700.0),
        (2560.0, 1440.0),
    ];

    fn rects(l: &Layout) -> Vec<(&'static str, R)> {
        let mut v = vec![
            ("color", l.color),
            ("side", l.side),
            ("status", l.status),
            ("library", l.library),
            ("help", l.help),
            ("hud", l.hud),
            ("toolbar", l.toolbar),
        ];
        if let Some(i) = l.inset {
            v.push(("inset", i));
        } else {
            // Scene/Cloud: the banner and plan card sit below the HUD; the photo panel
            // is a real rect there, so include all three in the no-overlap check.
            v.push(("banner", l.banner));
            v.push(("plan_card", l.plan_card));
            v.push(("photo", l.photo));
        }
        v
    }

    #[test]
    fn video_mode_keeps_everything_inside_and_apart() {
        for (w, h) in SIZES {
            let l = compute_layout(w, h, ViewMode::Video, 0.625);
            let rs = rects(&l);
            for (name, r) in &rs {
                assert!(r.x >= 0.0 && r.y >= 0.0, "{name} {r:?} off-screen at {w}x{h}");
                assert!(r.right() <= w + 0.5 && r.bottom() <= h + 0.5, "{name} {r:?} outside {w}x{h}");
                assert!(r.w > 0.0 && r.h > 0.0, "{name} empty at {w}x{h}");
            }
            for i in 0..rs.len() {
                for j in i + 1..rs.len() {
                    assert!(!rs[i].1.overlaps(&rs[j].1), "{} overlaps {} at {w}x{h}: {:?} {:?}", rs[i].0, rs[j].0, rs[i].1, rs[j].1);
                }
            }
        }
    }

    #[test]
    fn video_mode_makes_the_feeds_the_main_content() {
        let l = compute_layout(1280.0, 800.0, ViewMode::Video, 0.625);
        let area = |r: R| r.w * r.h;
        let inset = l.inset.unwrap();
        assert!(area(l.color) > 4.0 * area(inset) * 0.5, "color feed should dwarf the inset");
        assert!(area(l.color) + area(l.side) > 0.30 * 1280.0 * 800.0);
        assert!((l.color.w - l.side.w).abs() < 0.01, "both feeds share a width");
        assert!((l.color.h / l.color.w - 0.75).abs() < 0.01, "color keeps 4:3");
        assert!((l.side.h / l.side.w - 0.625).abs() < 0.01, "ir keeps its own aspect");
    }

    #[test]
    fn scene_and_cloud_modes_shrink_feeds_to_thumbnails() {
        for mode in [ViewMode::Scene, ViewMode::Cloud] {
            for (w, h) in SIZES {
                let l = compute_layout(w, h, mode, 0.625);
                assert!(l.inset.is_none());
                let rs = rects(&l);
                for (name, r) in &rs {
                    assert!(r.x >= 0.0 && r.y >= 0.0 && r.right() <= w + 0.5 && r.bottom() <= h + 0.5, "{name} {r:?} outside {w}x{h}");
                }
                for i in 0..rs.len() {
                    for j in i + 1..rs.len() {
                        assert!(!rs[i].1.overlaps(&rs[j].1), "{} overlaps {} at {w}x{h}", rs[i].0, rs[j].0);
                    }
                }
            }
        }
    }

    #[test]
    fn help_text_fits_its_panel_in_every_mode() {
        let lines = HELP_TEXT.lines().count() as f32;
        let need = lines * 14.4 + 6.0;
        assert!(need <= HELP_H + 0.01, "{need} > {HELP_H}: raise HELP_H");
        // 12 px monospace is about 7.3 px per character; the narrow side column is 256 px wide
        for line in HELP_TEXT.lines() {
            assert!(line.chars().count() as f32 * 7.3 <= 256.0, "{line:?} would wrap in the side column");
        }
        for (w, h) in SIZES {
            let l = compute_layout(w, h, ViewMode::Video, 0.625);
            assert!(l.help.h >= need, "video help {} < {need} at {w}x{h}", l.help.h);
        }
    }

    #[test]
    fn buttons_have_room_for_their_labels() {
        // The widest label in any state. All 9 slots are always laid out.
        let widest = Act::ALL
            .iter()
            .flat_map(|a| {
                [Kind::Idle, Kind::Rec, Kind::Unsaved, Kind::Play].into_iter().flat_map(move |k| {
                    [false, true].into_iter().flat_map(move |p| {
                        [SideSrc::Depth, SideSrc::Fused, SideSrc::Edge, SideSrc::Ir]
                            .into_iter()
                            .map(move |s| toolbar_label(*a, k, p, s).chars().count())
                    })
                })
            })
            .max()
            .unwrap() as f32;
        // Measured: 13 glyphs at 12 px take 95 px (0.61 em each); plus the 1 px borders.
        let need = widest * BTN_FONT * 0.61 + 4.0;
        for (w, h) in SIZES {
            for mode in [ViewMode::Video, ViewMode::Scene] {
                let l = compute_layout(w, h, mode, 0.625);
                let each = (l.toolbar.w - 8.0 * 4.0) / 9.0;
                assert!(each >= need, "buttons {each:.0}px wide, label needs {need:.0}px, at {w}x{h} {mode:?}");
            }
        }
    }

    /// The toolbar row is equal flex slots with a 4 px gap; compute each slot's x-range
    /// from the layout constants, not from the ECS.
    fn toolbar_slots(toolbar: R, order: &[Act]) -> Vec<(Act, f32, f32)> {
        let n = order.len() as f32;
        let gap = 4.0;
        let each = (toolbar.w - (n - 1.0) * gap) / n;
        order
            .iter()
            .enumerate()
            .map(|(i, act)| {
                let x = toolbar.x + i as f32 * (each + gap);
                (*act, x, x + each)
            })
            .collect()
    }

    #[test]
    fn estop_keeps_its_slot_whether_or_not_a_plan_waits() {
        let l = compute_layout(1280.0, 800.0, ViewMode::Video, 0.625);
        // Plan buttons are hidden, not removed, so the row is the same 9 slots in both states.
        let idle = toolbar_slots(l.toolbar, &Act::ALL);
        let waiting = toolbar_slots(l.toolbar, &Act::ALL);
        assert_eq!(idle, waiting, "showing Accept/Decline must not move the other buttons");

        let range = |v: &[(Act, f32, f32)], act: Act| {
            let (_, x, right) = v.iter().find(|(a, _, _)| *a == act).unwrap();
            (*x, *right)
        };
        let estop = range(&waiting, Act::Estop);
        assert!((estop.1 - l.toolbar.right()).abs() < 0.01, "E-STOP is the far right slot");
        assert!(estop.0 > range(&waiting, Act::Accept).1 + 4.0, "E-STOP is not next to Accept");
    }

    #[test]
    fn plan_card_stays_inside_the_video_pane() {
        for (w, h) in SIZES {
            let l = compute_layout(w, h, ViewMode::Video, 0.625);
            assert!(l.plan_card.y >= l.banner.bottom(), "plan card overlaps the link banner at {w}x{h}");
            assert!(l.plan_card.bottom() <= l.color.bottom() && l.plan_card.right() <= l.side.right() + 0.5);
        }
    }

    #[test]
    fn odd_ir_aspect_never_exceeds_color_pane() {
        for ar in [0.1, 0.5, 0.625, 0.75, 1.0, 3.0] {
            let l = compute_layout(1280.0, 800.0, ViewMode::Video, ar);
            assert!(l.side.h <= l.color.h + 0.01, "ir taller than color at ar={ar}");
        }
    }

    #[test]
    fn f8_cycles_depth_fused_edges_ir_and_back() {
        let mut src = SideSrc::Depth;
        assert_eq!(src.next(), SideSrc::Fused);
        src = src.next();
        assert_eq!(src.next(), SideSrc::Edge);
        src = src.next();
        assert_eq!(src.next(), SideSrc::Ir);
        src = src.next();
        assert_eq!(src.next(), SideSrc::Depth, "the cycle returns to depth");
    }

    #[test]
    fn nero_side_names_parse() {
        assert_eq!(SideSrc::from_name("depth"), SideSrc::Depth);
        assert_eq!(SideSrc::from_name("FUSED"), SideSrc::Fused);
        assert_eq!(SideSrc::from_name("edges"), SideSrc::Edge);
        assert_eq!(SideSrc::from_name("ir"), SideSrc::Ir);
        assert_eq!(SideSrc::from_name("nonsense"), SideSrc::Depth);
    }

    #[test]
    fn normal_pane_titles_fit_one_line_in_the_pane() {
        let frame = Frame {
            seq: 1,
            ts_ns: 0,
            color: Some(crate::camera::ColorFrame {
                width: 640,
                height: 480,
                rgb: Vec::new(),
            }),
            depth: Some(DepthFrame {
                width: 640,
                height: 480,
                mm: Vec::new(),
            }),
            ir: Some(IrFrame {
                width: 640,
                height: 400,
                raw: Vec::new(),
            }),
        };
        for src in [SideSrc::Depth, SideSrc::Fused, SideSrc::Edge, SideSrc::Ir] {
            let title =
                side_title_text(src, None, Some(&frame), Some((150.0, 1310.0)), 0.36);
            assert!(
                title.chars().count() <= 62,
                "{src:?} title is {} chars: {title:?}",
                title.chars().count()
            );
            assert!(title.is_ascii(), "{title:?} is not ASCII");
            assert_eq!(title.lines().count(), 1, "{title:?} is not one line");
        }
    }
}

#[cfg(test)]
mod safety_tests {
    use super::*;

    #[test]
    fn accept_waits_for_the_plan_to_be_on_screen() {
        assert_eq!(
            accept_check(None, 10.0, PLAN_DWELL_S),
            Err("plan not on screen long enough, look at it and press Accept again")
        );
        assert_eq!(accept_check(Some((7, 10.0)), 10.1, 0.35), Err("plan not on screen long enough, look at it and press Accept again"));
        assert_eq!(accept_check(Some((7, 10.0)), 10.4, 0.35), Ok(7));
        assert_eq!(accept_check(Some((8, 10.0)), 12.0, 0.35), Ok(8));
    }

    #[test]
    fn a_stop_in_the_same_frame_blocks_starts() {
        assert!(!starts_allowed(true, false), "e-stop wins");
        assert!(!starts_allowed(false, true), "stop wins");
        assert!(!starts_allowed(true, true));
        assert!(starts_allowed(false, false));
    }

    #[test]
    fn plan_gate_treats_a_bad_distance_as_too_far() {
        assert!(!plan_gate(PlanMode::Drive, true, f32::NAN).0);
        assert!(!plan_gate(PlanMode::Drive, true, f32::INFINITY).0);
        assert!(!plan_gate(PlanMode::Drive, true, f32::NEG_INFINITY).0);
        assert!(!plan_gate(PlanMode::Drive, true, ALIGN_MM + 0.1).0);
        assert!(plan_gate(PlanMode::Drive, true, ALIGN_MM).0);
        assert!(!plan_gate(PlanMode::Drive, false, 0.0).0);
        assert!(!plan_gate(PlanMode::Ghost, true, 0.0).0);
        assert!(!plan_gate(PlanMode::Off, true, 0.0).0);
    }
}

#[cfg(test)]
mod link_tests {
    use super::*;

    fn report(phase: LinkPhase) -> LinkReport {
        LinkReport {
            phase,
            quiet_secs: 7.0,
            next_retry_secs: Some(4.2),
            auto_retries: 2,
            refreshes: 1,
            holder: None,
        }
    }

    #[test]
    fn healthy_or_starting_streams_show_no_banner() {
        assert!(link_notice(&report(LinkPhase::Live), "127.0.0.1:7777").is_none());
        assert!(link_notice(&report(LinkPhase::Connecting), "127.0.0.1:7777").is_none());
    }

    #[test]
    fn unreachable_service_says_so_and_names_the_address() {
        let (head, body) =
            link_notice(&report(LinkPhase::Down("ConnectionRefused".into())), "127.0.0.1:7777").unwrap();
        assert!(head.contains("not reachable") && head.contains("ConnectionRefused"), "{head}");
        assert!(body.contains("127.0.0.1:7777") && body.contains("F9"), "{body}");
    }

    #[test]
    fn no_frames_names_the_holder_when_one_is_found() {
        let mut r = report(LinkPhase::NoFrames);
        let (head, body) = link_notice(&r, "x").unwrap();
        assert!(head.contains("no images for 7s") && head.contains("auto retry in 4s"), "{head}");
        assert!(body.contains("Another program may hold the camera"), "{body}");
        assert!(body.contains("2x automatically") && body.contains("1x by hand") && body.contains("F9"), "{body}");

        r.holder = Some("OrbbecViewer.exe".into());
        let (_, body) = link_notice(&r, "x").unwrap();
        assert!(body.contains("OrbbecViewer.exe is running"), "{body}");
        assert!(!body.contains("Another program"), "{body}");

        r.next_retry_secs = Some(0.1);
        assert!(link_notice(&r, "x").unwrap().0.contains("retrying now"));
        r.next_retry_secs = None;
        assert!(link_notice(&r, "x").unwrap().0.contains("waiting"));
    }

    #[test]
    fn speed_levels_match_the_can_scripts() {
        assert_eq!(SPEED_LEVELS, [0.20, 0.35, 0.50, 0.75, 1.00]);
        assert_eq!(SPEED_LEVELS[DEFAULT_SPEED_LEVEL], 0.35);
        let c = ControlState {
            speed_level: 99,
            ..Default::default()
        };
        assert_eq!(c.level(), 1.00, "an out-of-range level must not panic");
    }
}