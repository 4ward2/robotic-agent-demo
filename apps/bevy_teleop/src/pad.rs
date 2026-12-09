//! Nintendo Switch Pro Controller over raw Windows HID (no extra crates).
//!
//! The pad is read from its standard full-mode input report (id 0x30):
//!
//! ```text
//! b0 id  b1 timer  b2 battery  b3 right buttons  b4 shared  b5 left buttons
//! b6..b8 left stick (2 x 12 bit)   b9..b11 right stick (2 x 12 bit)
//! ```
//!
//! WinMM/DirectInput mis-reads this report (the timer shows up as buttons), so
//! the HID device is opened directly. At open the app asks the pad for 0x30
//! mode with subcommand 0x03; a pad that was already switched keeps streaming.
//! Stick centers are sampled at start (keep the sticks released). If the pad
//! goes quiet for more than `STALE`, every input reads as neutral.

use std::ffi::c_void;
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

pub mod btn {
    pub const Y: u32 = 1 << 0;
    pub const X: u32 = 1 << 1;
    pub const B: u32 = 1 << 2;
    pub const A: u32 = 1 << 3;
    pub const R: u32 = 1 << 6;
    pub const ZR: u32 = 1 << 7;
    pub const MINUS: u32 = 1 << 8;
    pub const PLUS: u32 = 1 << 9;
    pub const RSTICK: u32 = 1 << 10;
    pub const LSTICK: u32 = 1 << 11;
    pub const HOME: u32 = 1 << 12;
    pub const CAPTURE: u32 = 1 << 13;
    pub const DOWN: u32 = 1 << 16;
    pub const UP: u32 = 1 << 17;
    pub const RIGHT: u32 = 1 << 18;
    pub const LEFT: u32 = 1 << 19;
    pub const L: u32 = 1 << 22;
    pub const ZL: u32 = 1 << 23;

    pub const NAMES: [(u32, &str); 18] = [
        (Y, "Y"),
        (X, "X"),
        (B, "B"),
        (A, "A"),
        (R, "R"),
        (ZR, "ZR"),
        (MINUS, "-"),
        (PLUS, "+"),
        (RSTICK, "R3"),
        (LSTICK, "L3"),
        (HOME, "Home"),
        (CAPTURE, "Capture"),
        (DOWN, "Down"),
        (UP, "Up"),
        (RIGHT, "Right"),
        (LEFT, "Left"),
        (L, "L"),
        (ZL, "ZL"),
    ];
}

const STALE: Duration = Duration::from_millis(250);
const CENTER_SAMPLES: usize = 40;
const STICK_RANGE: f32 = 1400.0;
const DEADZONE: f32 = 0.12;
const EXPO: f32 = 0.30;

#[derive(Clone, Copy, Debug, Default)]
pub struct PadState {
    pub connected: bool,
    pub buttons: u32,
    /// Sticks in -1..1, +x right, +y up, centered and dead-zoned.
    pub lx: f32,
    pub ly: f32,
    pub rx: f32,
    pub ry: f32,
}

impl PadState {
    pub fn down(&self, mask: u32) -> bool {
        self.buttons & mask != 0
    }

    pub fn names(&self) -> String {
        let v: Vec<&str> = btn::NAMES
            .iter()
            .filter(|(m, _)| self.buttons & m != 0)
            .map(|(_, n)| *n)
            .collect();
        if v.is_empty() {
            "-".to_string()
        } else {
            v.join(",")
        }
    }
}

#[derive(Default)]
struct Inner {
    state: PadState,
    last: Option<Instant>,
    calibrated: bool,
    reports: u64,
    mode_ack: bool,
    note: String,
}

#[derive(Clone, bevy::prelude::Resource)]
pub struct PadLink {
    inner: Arc<Mutex<Inner>>,
}

impl PadLink {
    pub fn start() -> Self {
        let off = matches!(
            std::env::var("NERO_PAD").unwrap_or_default().to_ascii_lowercase().as_str(),
            "off" | "0" | "no" | "false"
        );
        if off {
            // Do not open the HID device at all, so a second program can own the pad.
            return Self {
                inner: Arc::new(Mutex::new(Inner {
                    note: "pad disabled (NERO_PAD=off)".into(),
                    ..Default::default()
                })),
            };
        }
        let inner = Arc::new(Mutex::new(Inner {
            note: "searching for Switch Pro Controller".into(),
            ..Default::default()
        }));
        let t = inner.clone();
        thread::Builder::new()
            .name("nero-pad".to_string())
            .spawn(move || run(t))
            .expect("failed to spawn pad thread");
        Self { inner }
    }

    /// Neutral unless a report arrived in the last 250 ms and the sticks are calibrated.
    pub fn state(&self) -> PadState {
        let g = self.inner.lock().unwrap();
        let fresh = g.calibrated && g.last.map(|t| t.elapsed() <= STALE).unwrap_or(false);
        if fresh {
            PadState {
                connected: true,
                ..g.state
            }
        } else {
            PadState::default()
        }
    }

    pub fn note(&self) -> String {
        self.inner.lock().unwrap().note.clone()
    }

    pub fn reports(&self) -> u64 {
        self.inner.lock().unwrap().reports
    }

    pub fn mode_ack(&self) -> bool {
        self.inner.lock().unwrap().mode_ack
    }
}

/// Same input conditioning as the CAN teleop scripts (`gamepad.py` + `apply_axis`):
/// 50 ms low-pass, resting centre re-learned slowly while the stick is inside the
/// rest band, 0.12 dead zone, then an exponent of 1.30. 30 ms button debounce.
const FILTER_TAU_S: f32 = 0.05;
const CENTER_TAU_S: f32 = 2.0;
const CENTER_BAND: f32 = 0.12;
const BUTTON_DEBOUNCE: Duration = Duration::from_millis(30);
const CENTER_LIMIT: f32 = 700.0;

/// `apply_axis`: dead zone, rescale the remaining travel to 0..1, then an exponent.
fn shape(v: f32) -> f32 {
    let m = v.abs();
    if m <= DEADZONE {
        return 0.0;
    }
    let scaled = ((m - DEADZONE) / (1.0 - DEADZONE)).min(1.0);
    v.signum() * scaled.powf(1.0 + EXPO)
}

struct Conditioner {
    filtered: [f32; 4],
    centers: [f32; 4],
    last: Option<Instant>,
}

impl Conditioner {
    fn new(centers: [f32; 4]) -> Self {
        Self {
            filtered: centers,
            centers,
            last: None,
        }
    }

    /// One report in, four shaped stick values out (-1..1).
    fn step(&mut self, raw: [u16; 4], now: Instant) -> [f32; 4] {
        let dt = self
            .last
            .map_or(0.01, |t| now.saturating_duration_since(t).as_secs_f32().clamp(0.001, 0.2));
        self.last = Some(now);
        let alpha = 1.0 - (-dt / FILTER_TAU_S).exp();
        let center_alpha = 1.0 - (-dt / CENTER_TAU_S).exp();
        let mut out = [0.0; 4];
        for k in 0..4 {
            self.filtered[k] += alpha * (raw[k] as f32 - self.filtered[k]);
            let v = ((self.filtered[k] - self.centers[k]) / STICK_RANGE).clamp(-1.0, 1.0);
            if v.abs() < CENTER_BAND {
                let c = self.centers[k] + (self.filtered[k] - self.centers[k]) * center_alpha;
                self.centers[k] = c.clamp(2048.0 - CENTER_LIMIT, 2048.0 + CENTER_LIMIT);
                out[k] = 0.0;
            } else {
                out[k] = shape(v);
            }
        }
        out
    }
}

/// A button changes state only after it has held its new value for 30 ms.
struct Debounce {
    stable: u32,
    since: [Option<Instant>; 32],
}

impl Debounce {
    fn new() -> Self {
        Self {
            stable: 0,
            since: [None; 32],
        }
    }

    fn step(&mut self, raw: u32, now: Instant) -> u32 {
        for bit in 0..32 {
            let m = 1u32 << bit;
            if raw & m == self.stable & m {
                self.since[bit] = None;
                continue;
            }
            let t0 = *self.since[bit].get_or_insert(now);
            if now.saturating_duration_since(t0) >= BUTTON_DEBOUNCE {
                self.stable = (self.stable & !m) | (raw & m);
                self.since[bit] = None;
            }
        }
        self.stable
    }
}
fn median(v: &mut Vec<u16>) -> f32 {
    v.sort_unstable();
    v[v.len() / 2] as f32
}

fn parse(b: &[u8]) -> Option<(u32, [u16; 4])> {
    if b.len() < 12 {
        return None;
    }
    let buttons = b[3] as u32 | ((b[4] & 0x3F) as u32) << 8 | (b[5] as u32) << 16;
    let lx = b[6] as u16 | ((b[7] as u16 & 0x0F) << 8);
    let ly = (b[7] as u16 >> 4) | ((b[8] as u16) << 4);
    let rx = b[9] as u16 | ((b[10] as u16 & 0x0F) << 8);
    let ry = (b[10] as u16 >> 4) | ((b[11] as u16) << 4);
    Some((buttons, [lx, ly, rx, ry]))
}

fn set_note(inner: &Arc<Mutex<Inner>>, note: impl Into<String>) {
    inner.lock().unwrap().note = note.into();
}

#[repr(C)]
#[derive(Default, Clone, Copy)]
struct Guid {
    d1: u32,
    d2: u16,
    d3: u16,
    d4: [u8; 8],
}

#[repr(C)]
struct SpDeviceInterfaceData {
    cb_size: u32,
    guid: Guid,
    flags: u32,
    reserved: usize,
}

#[repr(C)]
struct HiddAttributes {
    size: u32,
    vendor: u16,
    product: u16,
    version: u16,
}

#[link(name = "hid")]
unsafe extern "system" {
    fn HidD_GetHidGuid(guid: *mut Guid);
    fn HidD_GetAttributes(h: isize, a: *mut HiddAttributes) -> u8;
}

#[link(name = "setupapi")]
unsafe extern "system" {
    fn SetupDiGetClassDevsW(guid: *const Guid, e: *const u16, w: isize, flags: u32) -> isize;
    fn SetupDiEnumDeviceInterfaces(
        set: isize,
        info: *const c_void,
        guid: *const Guid,
        idx: u32,
        d: *mut SpDeviceInterfaceData,
    ) -> i32;
    fn SetupDiGetDeviceInterfaceDetailW(
        set: isize,
        d: *const SpDeviceInterfaceData,
        detail: *mut u8,
        size: u32,
        req: *mut u32,
        info: *mut c_void,
    ) -> i32;
    fn SetupDiDestroyDeviceInfoList(set: isize) -> i32;
}

#[link(name = "kernel32")]
unsafe extern "system" {
    fn CreateFileW(
        name: *const u16,
        access: u32,
        share: u32,
        sec: *const c_void,
        disp: u32,
        flags: u32,
        tmpl: isize,
    ) -> isize;
    fn ReadFile(h: isize, buf: *mut u8, n: u32, read: *mut u32, ov: *mut c_void) -> i32;
    fn WriteFile(h: isize, buf: *const u8, n: u32, written: *mut u32, ov: *mut c_void) -> i32;
    fn CloseHandle(h: isize) -> i32;
    fn GetLastError() -> u32;
}

const INVALID: isize = -1;
const VENDOR_NINTENDO: u16 = 0x057e;
const PRODUCT_PRO: u16 = 0x2009;

fn find_pro() -> Option<Vec<u16>> {
    let mut found = None;
    unsafe {
        let mut g = Guid::default();
        HidD_GetHidGuid(&mut g);
        // DIGCF_PRESENT | DIGCF_DEVICEINTERFACE
        let set = SetupDiGetClassDevsW(&g, std::ptr::null(), 0, 0x12);
        if set == INVALID {
            return None;
        }
        let mut i = 0;
        loop {
            let mut d = SpDeviceInterfaceData {
                cb_size: std::mem::size_of::<SpDeviceInterfaceData>() as u32,
                guid: Guid::default(),
                flags: 0,
                reserved: 0,
            };
            if SetupDiEnumDeviceInterfaces(set, std::ptr::null(), &g, i, &mut d) == 0 {
                break;
            }
            i += 1;
            let mut req = 0u32;
            SetupDiGetDeviceInterfaceDetailW(
                set,
                &d,
                std::ptr::null_mut(),
                0,
                &mut req,
                std::ptr::null_mut(),
            );
            if req < 6 {
                continue;
            }
            let mut buf = vec![0u8; req as usize];
            // cbSize of SP_DEVICE_INTERFACE_DETAIL_DATA_W on 64-bit Windows.
            buf[0..4].copy_from_slice(&8u32.to_le_bytes());
            if SetupDiGetDeviceInterfaceDetailW(
                set,
                &d,
                buf.as_mut_ptr(),
                req,
                &mut req,
                std::ptr::null_mut(),
            ) == 0
            {
                continue;
            }
            let wide: Vec<u16> = buf[4..]
                .chunks_exact(2)
                .map(|c| u16::from_le_bytes([c[0], c[1]]))
                .take_while(|&c| c != 0)
                .chain([0])
                .collect();
            let h = CreateFileW(wide.as_ptr(), 0, 3, std::ptr::null(), 3, 0, 0);
            if h == INVALID {
                continue;
            }
            let mut a = HiddAttributes {
                size: std::mem::size_of::<HiddAttributes>() as u32,
                vendor: 0,
                product: 0,
                version: 0,
            };
            let ok = HidD_GetAttributes(h, &mut a) != 0;
            CloseHandle(h);
            if ok && a.vendor == VENDOR_NINTENDO && a.product == PRODUCT_PRO {
                found = Some(wide);
                break;
            }
        }
        SetupDiDestroyDeviceInfoList(set);
    }
    found
}

fn open(path: &[u16]) -> Option<isize> {
    unsafe {
        // GENERIC_READ|GENERIC_WRITE first (needed for the mode request), then read-only.
        for access in [0xC000_0000u32, 0x8000_0000u32] {
            let h = CreateFileW(path.as_ptr(), access, 3, std::ptr::null(), 3, 0, 0);
            if h != INVALID {
                return Some(h);
            }
        }
    }
    None
}

/// Output report 0x01 with neutral rumble and subcommand 0x03 (input report mode) = 0x30.
/// Windows wants the write to match the device's output report length, which
/// differs between USB and Bluetooth, so a few common sizes are tried in turn.
/// A pad that is already streaming 0x30 does not need this to succeed.
fn request_full_mode(h: isize, counter: &mut u8) -> bool {
    for size in [64usize, 49, 50, 48] {
        let mut buf = vec![0u8; size];
        buf[0] = 0x01;
        buf[1] = *counter & 0x0F;
        buf[2..10].copy_from_slice(&[0x00, 0x01, 0x40, 0x40, 0x00, 0x01, 0x40, 0x40]);
        buf[10] = 0x03;
        buf[11] = 0x30;
        let mut n = 0u32;
        let ok = unsafe {
            WriteFile(h, buf.as_ptr(), buf.len() as u32, &mut n, std::ptr::null_mut()) != 0
        };
        if ok {
            *counter = counter.wrapping_add(1);
            return true;
        }
    }
    false
}

fn run(inner: Arc<Mutex<Inner>>) {
    loop {
        let Some(path) = find_pro() else {
            set_note(&inner, "searching for Switch Pro Controller (press a button)");
            thread::sleep(Duration::from_secs(1));
            continue;
        };
        let Some(h) = open(&path) else {
            set_note(&inner, "Switch Pro found but could not be opened");
            thread::sleep(Duration::from_secs(2));
            continue;
        };
        {
            let mut g = inner.lock().unwrap();
            g.calibrated = false;
            g.mode_ack = false;
        }
        let mut counter = 0u8;
        let sent = request_full_mode(h, &mut counter);
        set_note(
            &inner,
            if sent {
                "Switch Pro open, 0x30 mode requested; keep sticks released"
            } else {
                "Switch Pro open (mode request not accepted); keep sticks released"
            },
        );

        let mut samples: Vec<[u16; 4]> = Vec::new();
        let mut centers = [2048.0f32; 4];
        let mut cond = Conditioner::new(centers);
        let mut deb = Debounce::new();
        let mut last_request = Instant::now();
        let mut buf = [0u8; 64];

        loop {
            let mut n = 0u32;
            let ok = unsafe {
                ReadFile(h, buf.as_mut_ptr(), buf.len() as u32, &mut n, std::ptr::null_mut())
            };
            if ok == 0 || n == 0 {
                let err = unsafe { GetLastError() };
                set_note(&inner, format!("Switch Pro read failed (err {err}); reconnecting"));
                break;
            }
            let b = &buf[..n as usize];
            match b[0] {
                0x21 | 0x30 | 0x31 => {
                    if b[0] == 0x21 && b.len() > 14 && b[14] == 0x03 && b[13] & 0x80 != 0 {
                        inner.lock().unwrap().mode_ack = true;
                    }
                    let Some((buttons, raw)) = parse(b) else {
                        continue;
                    };
                    let mut g = inner.lock().unwrap();
                    g.reports += 1;
                    g.last = Some(Instant::now());
                    if !g.calibrated {
                        samples.push(raw);
                        if samples.len() >= CENTER_SAMPLES {
                            for k in 0..4 {
                                let mut v: Vec<u16> = samples.iter().map(|s| s[k]).collect();
                                centers[k] = median(&mut v);
                            }
                            cond = Conditioner::new(centers);
                            g.calibrated = true;
                            let off = centers.iter().any(|c| (c - 2048.0).abs() > 700.0);
                            g.note = if off {
                                "Switch Pro ready (a stick was off-center at start; restart with sticks released)".into()
                            } else {
                                "Switch Pro ready".into()
                            };
                        }
                        continue;
                    }
                    let now = Instant::now();
                    let sticks = cond.step(raw, now);
                    g.state = PadState {
                        connected: true,
                        buttons: deb.step(buttons, now),
                        lx: sticks[0],
                        ly: sticks[1],
                        rx: sticks[2],
                        ry: sticks[3],
                    };
                }
                other => {
                    // Not in full mode yet (for example 0x3F simple reports): keep asking.
                    if last_request.elapsed() >= Duration::from_secs(1) {
                        last_request = Instant::now();
                        request_full_mode(h, &mut counter);
                        set_note(
                            &inner,
                            format!("Switch Pro sends report 0x{other:02x}; requesting 0x30 mode"),
                        );
                    }
                }
            }
        }
        unsafe {
            CloseHandle(h);
        }
        inner.lock().unwrap().last = None;
        thread::sleep(Duration::from_secs(1));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // A real 0x30 report captured from the connected pad with nothing pressed
    // (byte 4 = 0x80 is the charging-grip flag and must not read as a button).
    const IDLE: [u8; 12] = [
        0x30, 0xf2, 0x81, 0x00, 0x80, 0x00, 0xc9, 0x67, 0x7f, 0xf1, 0xc7, 0x7d,
    ];

    fn at(base: Instant, ms: u64) -> Instant {
        base + Duration::from_millis(ms)
    }

    /// Feed `raw` at 100 Hz for `ms` and return the last output.
    fn run(c: &mut Conditioner, base: Instant, from_ms: u64, ms: u64, raw: [u16; 4]) -> [f32; 4] {
        let mut out = [0.0; 4];
        let mut t = from_ms;
        while t <= from_ms + ms {
            out = c.step(raw, at(base, t));
            t += 10;
        }
        out
    }

    #[test]
    fn idle_report_has_no_buttons_and_centered_sticks() {
        let (buttons, raw) = parse(&IDLE).unwrap();
        assert_eq!(buttons, 0);
        for v in raw {
            assert!((v as i32 - 2048).abs() < 120, "{raw:?}");
        }
        let base = Instant::now();
        let mut c = Conditioner::new([2048.0; 4]);
        assert_eq!(run(&mut c, base, 0, 500, raw), [0.0; 4], "a resting stick must command nothing");
    }
    #[test]
    fn buttons_map_to_the_right_bits() {
        let mut r = IDLE;
        r[3] = 0x08; // A
        r[4] = 0x02 | 0x80; // Plus (+ charging grip flag)
        r[5] = 0x40 | 0x02; // L + Up
        let (b, _) = parse(&r).unwrap();
        assert_eq!(b, btn::A | btn::PLUS | btn::L | btn::UP);
        r[3] = 0x01 | 0x80; // Y + ZR
        r[4] = 0x20 | 0x04; // Capture + R3
        r[5] = 0x80; // ZL
        let (b, _) = parse(&r).unwrap();
        assert_eq!(b, btn::Y | btn::ZR | btn::CAPTURE | btn::RSTICK | btn::ZL);
    }

    #[test]
    fn shape_matches_apply_axis() {
        // gamepad.py: apply_axis(value, deadzone=0.12, expo=0.30)
        assert_eq!(shape(0.0), 0.0);
        assert_eq!(shape(0.12), 0.0);
        assert_eq!(shape(-0.12), 0.0);
        assert!((shape(1.0) - 1.0).abs() < 1e-6);
        assert!((shape(-1.0) + 1.0).abs() < 1e-6);
        assert!((shape(0.56) - 0.5f32.powf(1.3)).abs() < 1e-5);
        assert!((shape(-0.56) + 0.5f32.powf(1.3)).abs() < 1e-5);
        assert!(shape(0.3) > 0.0 && shape(0.3) < shape(0.6));
    }

    #[test]
    fn stick_directions_follow_the_filter() {
        let base = Instant::now();
        let mut c = Conditioner::new([2048.0; 4]);
        let out = run(&mut c, base, 0, 300, [2048 + 1400, 2048, 2048, 2048 - 1400]);
        assert!(out[0] > 0.95, "{out:?}");
        assert_eq!(out[1], 0.0);
        assert_eq!(out[2], 0.0);
        assert!(out[3] < -0.95, "{out:?}");
        assert!(parse(&IDLE[..8]).is_none(), "short report must be rejected");
    }

    #[test]
    fn low_pass_smooths_a_step_over_about_50_ms() {
        let base = Instant::now();
        let mut c = Conditioner::new([2048.0; 4]);
        run(&mut c, base, 0, 100, [2048; 4]);
        let first = c.step([2048 + 1400, 2048, 2048, 2048], at(base, 110))[0];
        assert!(first > 0.0 && first < 0.5, "first sample must not jump to full: {first}");
        let later = run(&mut c, base, 120, 300, [2048 + 1400, 2048, 2048, 2048])[0];
        assert!(later > 0.95, "{later}");
    }

    #[test]
    fn a_resting_offset_is_relearned_but_a_held_stick_is_not() {
        let base = Instant::now();
        let mut c = Conditioner::new([2048.0; 4]);
        let off = [2048 + 150, 2048, 2048, 2048]; // 0.107 of full travel: inside the 0.12 rest band
        let early = run(&mut c, base, 0, 200, off)[0];
        assert_eq!(early, 0.0);
        let before = c.centers[0];
        run(&mut c, base, 210, 6000, off);
        assert!(c.centers[0] > before + 100.0, "centre should drift toward the rest value: {}", c.centers[0]);
        let mut c = Conditioner::new([2048.0; 4]);
        let out = run(&mut c, base, 0, 8000, [2048 + 900, 2048, 2048, 2048]);
        assert!(out[0] > 0.3, "{out:?}");
        assert!((c.centers[0] - 2048.0).abs() < 1.0, "held stick moved the centre: {}", c.centers[0]);
    }

    #[test]
    fn centre_drift_is_limited() {
        let base = Instant::now();
        let mut c = Conditioner::new([2048.0; 4]);
        run(&mut c, base, 0, 60000, [2048 + 160, 2048, 2048, 2048]);
        assert!(c.centers[0] <= 2048.0 + CENTER_LIMIT);
    }

    #[test]
    fn buttons_need_30_ms_to_change() {
        let base = Instant::now();
        let mut d = Debounce::new();
        assert_eq!(d.step(0, at(base, 0)), 0);
        assert_eq!(d.step(btn::A, at(base, 5)), 0);
        assert_eq!(d.step(btn::A, at(base, 25)), 0);
        assert_eq!(d.step(0, at(base, 30)), 0);
        assert_eq!(d.step(btn::A, at(base, 100)), 0);
        assert_eq!(d.step(btn::A, at(base, 135)), btn::A);
        assert_eq!(d.step(0, at(base, 200)), btn::A);
        assert_eq!(d.step(0, at(base, 235)), 0);
        d.step(btn::X | btn::Y, at(base, 300));
        assert_eq!(d.step(btn::X | btn::Y, at(base, 340)), btn::X | btn::Y);
        d.step(btn::X, at(base, 400));
        assert_eq!(d.step(btn::X, at(base, 440)), btn::X);
    }}

/// `bevy_teleop.exe --pad-test [seconds]`: print what the pad reports.
pub fn self_test(seconds: u64) {
    let pad = PadLink::start();
    let start = Instant::now();
    println!("pad-test for {seconds}s: keep sticks released for the first second, then press buttons");
    while start.elapsed() < Duration::from_secs(seconds) {
        let s = pad.state();
        println!(
            "{:5.1}s reports={:<5} ack={} connected={} L=({:+.2},{:+.2}) R=({:+.2},{:+.2}) buttons=[{}]  | {}",
            start.elapsed().as_secs_f32(),
            pad.reports(),
            pad.mode_ack(),
            s.connected,
            s.lx,
            s.ly,
            s.rx,
            s.ry,
            s.names(),
            pad.note(),
        );
        thread::sleep(Duration::from_millis(250));
    }
}
