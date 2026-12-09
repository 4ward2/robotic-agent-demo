//! Image-space grasp-zone intrusion check.
//!
//! The camera is treated as a wrist camera: the gripper gap is a fixed
//! normalised rectangle in the image. The band around that rectangle is the
//! background (table/wall); an object is counted when it lies inside the
//! rectangle, is within `[min_mm, max_mm]`, and is at least `gap_mm` closer than
//! that background. The result is the fraction of the rectangle occupied by
//! such an object; above `threshold` the grasp signal is ready.
//!
//! This is not a camera-to-gripper calibration. Set the ROI to the real gap
//! between the fingers with `NERO_GRASP_ROI`; the detection is reported in the
//! HUD, the `[grasp]` log and the algorithm `state`, with no image overlay.

pub const DEFAULT_ROI: [f32; 4] = [0.30, 0.12, 0.70, 0.88];

#[derive(Clone, Copy, Debug)]
pub struct GraspConfig {
    /// Normalised image rectangle x0, y0, x1, y1: the gap between the fingers.
    pub roi: [f32; 4],
    pub min_mm: f32,
    /// Farthest object that still counts as graspable.
    pub max_mm: f32,
    /// An object must be at least this much closer than the surrounding band.
    pub gap_mm: f32,
    /// Fraction of the rectangle that must be occupied by the object.
    pub threshold: f32,
}

impl Default for GraspConfig {
    fn default() -> Self {
        Self {
            roi: DEFAULT_ROI,
            min_mm: 40.0,
            max_mm: 800.0,
            gap_mm: 60.0,
            threshold: 0.25,
        }
    }
}

impl GraspConfig {
    pub fn from_env() -> Self {
        let mut c = Self::default();
        if let Ok(value) = std::env::var("NERO_GRASP_ROI") {
            if let Some(roi) = parse_roi(&value) {
                c.roi = roi;
            }
        }
        if let Some(v) = env_f32("NERO_GRASP_MIN_MM") {
            c.min_mm = v.clamp(0.0, 5000.0);
        }
        if let Some(v) = env_f32("NERO_GRASP_MAX_MM") {
            c.max_mm = v.clamp(100.0, 8000.0);
        }
        if let Some(v) = env_f32("NERO_GRASP_GAP_MM") {
            c.gap_mm = v.clamp(10.0, 1000.0);
        }
        if let Some(v) = env_f32("NERO_GRASP_THR") {
            c.threshold = v.clamp(0.01, 0.95);
        }
        c
    }
}

fn env_f32(name: &str) -> Option<f32> {
    std::env::var(name)
        .ok()
        .and_then(|v| v.trim().parse::<f32>().ok())
}

/// Parse `x0,y0,x1,y1` as normalised coordinates. Invalid or inverted rectangles
/// are rejected so the caller keeps its default.
pub fn parse_roi(value: &str) -> Option<[f32; 4]> {
    let values: Vec<f32> = value
        .split(',')
        .map(|p| p.trim().parse::<f32>())
        .collect::<Result<_, _>>()
        .ok()?;
    if values.len() != 4 {
        return None;
    }
    let x0 = values[0].clamp(0.0, 1.0);
    let y0 = values[1].clamp(0.0, 1.0);
    let x1 = values[2].clamp(0.0, 1.0);
    let y1 = values[3].clamp(0.0, 1.0);
    if x1 <= x0 || y1 <= y0 {
        return None;
    }
    Some([x0, y0, x1, y1])
}

#[derive(Clone, Copy, Debug)]
pub struct GraspReport {
    /// Fraction of the gap rectangle occupied by a nearer object.
    pub intrusion: f32,
    /// Surrounding band depth used as the background (millimetres).
    pub background_mm: Option<f32>,
    pub ready: bool,
    /// Gap pixels counted as the object, and the gap area in pixels.
    pub near: usize,
    pub inner: usize,
}

impl Default for GraspReport {
    fn default() -> Self {
        Self {
            intrusion: 0.0,
            background_mm: None,
            ready: false,
            near: 0,
            inner: 0,
        }
    }
}

/// Measure the object fraction inside `cfg.roi`. `None` if the ROI is too small
/// or the buffers do not match.
pub fn detect(mm: &[u16], w: usize, h: usize, cfg: &GraspConfig) -> Option<GraspReport> {
    let n = w.checked_mul(h)?;
    if w == 0 || h == 0 || mm.len() < n {
        return None;
    }
    let (x0, x1) = axis(cfg.roi[0], cfg.roi[2], w)?;
    let (y0, y1) = axis(cfg.roi[1], cfg.roi[3], h)?;
    let rw = x1 - x0;
    let rh = y1 - y0;
    let inner = rw * rh;
    if inner < 64 {
        return None;
    }

    // The surrounding band is the background. Sample the far part of it so the
    // gripper fingers (near, invalid, or at the image edge) do not win.
    let pad_x = (rw / 8).max(4);
    let pad_y = (rh / 8).max(4);
    let bx0 = x0.saturating_sub(pad_x);
    let bx1 = (x1 + pad_x).min(w);
    let by0 = y0.saturating_sub(pad_y);
    let by1 = (y1 + pad_y).min(h);
    let mut band: Vec<u16> = Vec::new();
    for y in by0..by1 {
        for x in bx0..bx1 {
            if x >= x0 && x < x1 && y >= y0 && y < y1 {
                continue;
            }
            let d = mm[y * w + x];
            if d > 0 {
                band.push(d);
            }
        }
    }

    let mut gap: Vec<u16> = Vec::new();
    for y in y0..y1 {
        for x in x0..x1 {
            let d = mm[y * w + x];
            if d > 0 {
                gap.push(d);
            }
        }
    }

    let background = if band.len() >= 16 {
        band.sort_unstable();
        percentile(&band, 0.75)
    } else if gap.len() >= 16 {
        gap.sort_unstable();
        percentile(&gap, 0.75)
    } else {
        return Some(GraspReport {
            inner,
            ..Default::default()
        });
    };

    let near = gap
        .iter()
        .filter(|&&d| {
            let d = d as f32;
            d >= cfg.min_mm && d <= cfg.max_mm && d + cfg.gap_mm < background
        })
        .count();
    let intrusion = near as f32 / inner as f32;
    Some(GraspReport {
        intrusion,
        background_mm: Some(background),
        ready: intrusion >= cfg.threshold,
        near,
        inner,
    })
}

fn axis(a: f32, b: f32, n: usize) -> Option<(usize, usize)> {
    let a = a.clamp(0.0, 1.0);
    let b = b.clamp(0.0, 1.0);
    let x0 = (a * n as f32).round() as usize;
    let x1 = (b * n as f32).round() as usize;
    let x0 = x0.min(n);
    let x1 = x1.min(n);
    if x1 <= x0 {
        None
    } else {
        Some((x0, x1))
    }
}

fn percentile(sorted: &[u16], q: f32) -> f32 {
    if sorted.is_empty() {
        return 0.0;
    }
    let idx = ((sorted.len() - 1) as f32 * q.clamp(0.0, 1.0)).round() as usize;
    sorted[idx] as f32
}

#[cfg(test)]
mod tests {
    use super::*;

    fn synthetic(w: usize, h: usize, object: bool) -> Vec<u16> {
        let mut mm = vec![1000u16; w * h];
        if object {
            // A block in the middle of the default ROI.
            for y in 30..70 {
                for x in 40..60 {
                    mm[y * w + x] = 500;
                }
            }
        }
        mm
    }

    #[test]
    fn far_table_is_not_ready() {
        let (w, h) = (100, 100);
        let mm = synthetic(w, h, false);
        let report = detect(&mm, w, h, &GraspConfig::default()).unwrap();
        assert_eq!(report.intrusion, 0.0);
        assert!(!report.ready);
        assert!(report.background_mm.unwrap() > 900.0);
    }

    #[test]
    fn object_in_the_middle_is_ready() {
        let (w, h) = (100, 100);
        let mm = synthetic(w, h, true);
        let report = detect(&mm, w, h, &GraspConfig::default()).unwrap();
        assert!(report.intrusion > 0.2, "intrusion {}", report.intrusion);
        assert!(report.ready);
        assert!(report.near > 0);
    }

    #[test]
    fn a_flat_near_surface_is_not_an_object() {
        let (w, h) = (100, 100);
        let mm = vec![500u16; w * h];
        let report = detect(&mm, w, h, &GraspConfig::default()).unwrap();
        assert_eq!(report.intrusion, 0.0);
        assert!(!report.ready);
    }

    #[test]
    fn max_mm_gap_and_threshold_are_respected() {
        let (w, h) = (100, 100);
        let mm = synthetic(w, h, true);
        let mut cfg = GraspConfig::default();
        cfg.max_mm = 300.0;
        assert!(!detect(&mm, w, h, &cfg).unwrap().ready);
        cfg.max_mm = 800.0;
        cfg.gap_mm = 1000.0;
        assert!(!detect(&mm, w, h, &cfg).unwrap().ready);
        cfg.gap_mm = 60.0;
        cfg.threshold = 0.95;
        assert!(!detect(&mm, w, h, &cfg).unwrap().ready);
    }

    #[test]
    fn no_depth_and_short_buffers_are_safe() {
        let (w, h) = (100, 100);
        let empty = vec![0u16; w * h];
        let report = detect(&empty, w, h, &GraspConfig::default()).unwrap();
        assert_eq!(report.intrusion, 0.0);
        assert!(!report.ready);
        assert!(detect(&empty, 0, h, &GraspConfig::default()).is_none());
        assert!(detect(&empty[..w * h - 1], w, h, &GraspConfig::default()).is_none());
    }

    #[test]
    fn roi_parser_clamps_and_rejects_bad_input() {
        assert_eq!(
            parse_roi("0.2, 0.1, 0.8, 0.9").unwrap(),
            [0.2, 0.1, 0.8, 0.9]
        );
        assert_eq!(parse_roi("-1,0,2,1").unwrap(), [0.0, 0.0, 1.0, 1.0]);
        assert!(parse_roi("0.8,0.1,0.2,0.9").is_none());
        assert!(parse_roi("0.2,0.1,0.8").is_none());
        assert!(parse_roi("x,y,z,w").is_none());
    }

}
