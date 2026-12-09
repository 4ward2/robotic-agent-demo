//! Depth + edge fusion for the right-hand pane.
//!
//! The colour image supplies Canny-style edges (a step in the scene), while the
//! aligned depth image supplies object boundaries (a jump in depth). Both are
//! painted over the depth colour ramp so the edges stand out. Only edges are
//! drawn: per-frame depth-segment boxes flicker and are intentionally not used.

use std::collections::VecDeque;

use crate::fuse::ramp_index;

/// Sobel magnitude thresholds after the 3x3 blur (L1, 0..~2040). High enough
/// to keep wood grain and sensor noise out of the object outlines.
const LOW: i32 = 62;
const HIGH: i32 = 160;
/// Depth jump that counts as an object boundary.
const DEPTH_STEP_MM: i32 = 80;

pub struct EdgeView {
    /// RGBA8, `width * height * 4` bytes.
    pub rgba: Vec<u8>,
    pub width: usize,
    pub height: usize,
    /// Fraction of depth pixels that carry a value.
    pub valid: f32,
}

/// Canny-style edges from an RGB image: 3x3 blur, Sobel, non-maximum
/// suppression, double threshold with hysteresis, then a 1 px dilation so the
/// lines stay visible over the depth ramp. Empty when the buffer is too short.
pub fn color_edges(rgb: &[u8], w: usize, h: usize) -> Vec<u8> {
    let n = w.saturating_mul(h);
    if w < 3 || h < 3 || n == 0 || rgb.len() < n * 3 {
        return Vec::new();
    }

    let mut gray = vec![0u8; n];
    for (px, g) in rgb.chunks_exact(3).zip(gray.iter_mut()) {
        *g = ((px[0] as u32 * 77 + px[1] as u32 * 150 + px[2] as u32 * 29) >> 8) as u8;
    }

    // Separable [1 2 1] blur, borders clamped.
    let mut tmp = vec![0u16; n];
    for y in 0..h {
        let row = y * w;
        for x in 0..w {
            let l = gray[row + x.saturating_sub(1)] as u16;
            let r = gray[row + (x + 1).min(w - 1)] as u16;
            tmp[row + x] = l + 2 * gray[row + x] as u16 + r;
        }
    }
    let mut blur = vec![0u8; n];
    for y in 0..h {
        let up = y.saturating_sub(1) * w;
        let down = (y + 1).min(h - 1) * w;
        let row = y * w;
        for x in 0..w {
            blur[row + x] = ((tmp[up + x] + 2 * tmp[row + x] + tmp[down + x]) / 16) as u8;
        }
    }

    let mut gx = vec![0i16; n];
    let mut gy = vec![0i16; n];
    for y in 1..h - 1 {
        for x in 1..w - 1 {
            let i = y * w + x;
            let a = blur[i - w - 1] as i32;
            let b = blur[i - w] as i32;
            let c = blur[i - w + 1] as i32;
            let d = blur[i - 1] as i32;
            let f = blur[i + 1] as i32;
            let g = blur[i + w - 1] as i32;
            let hh = blur[i + w] as i32;
            let ii = blur[i + w + 1] as i32;
            let sx = -a - 2 * d - g + c + 2 * f + ii;
            let sy = -a - 2 * b - c + g + 2 * hh + ii;
            gx[i] = sx.clamp(i16::MIN as i32, i16::MAX as i32) as i16;
            gy[i] = sy.clamp(i16::MIN as i32, i16::MAX as i32) as i16;
        }
    }

    let mut thin = vec![0u8; n];
    for y in 1..h - 1 {
        for x in 1..w - 1 {
            let i = y * w + x;
            let sx = gx[i] as i32;
            let sy = gy[i] as i32;
            let m = sx.abs() + sy.abs();
            if m < LOW {
                continue;
            }
            let ax = sx.abs();
            let ay = sy.abs();
            let (a, b) = if ax > ay * 2 {
                (i - 1, i + 1)
            } else if ay > ax * 2 {
                (i - w, i + w)
            } else if (sx > 0) == (sy > 0) {
                (i - w - 1, i + w + 1)
            } else {
                (i - w + 1, i + w - 1)
            };
            let ma = (gx[a] as i32).abs() + (gy[a] as i32).abs();
            let mb = (gx[b] as i32).abs() + (gy[b] as i32).abs();
            if m >= ma && m >= mb {
                thin[i] = if m >= HIGH { 2 } else { 1 };
            }
        }
    }

    // Hysteresis: keep weak edges only when they touch a strong one.
    let mut out = vec![0u8; n];
    let mut queue = VecDeque::new();
    for (i, &v) in thin.iter().enumerate() {
        if v == 2 {
            out[i] = 1;
            queue.push_back(i);
        }
    }
    while let Some(i) = queue.pop_front() {
        let x = i % w;
        let y = i / w;
        let y0 = y.saturating_sub(1);
        let y1 = (y + 1).min(h - 1);
        let x0 = x.saturating_sub(1);
        let x1 = (x + 1).min(w - 1);
        for ny in y0..=y1 {
            for nx in x0..=x1 {
                let j = ny * w + nx;
                if thin[j] == 1 && out[j] == 0 {
                    out[j] = 1;
                    queue.push_back(j);
                }
            }
        }
    }

    dilate(&out, w, h)
}

/// Pixels where the aligned depth jumps by more than `DEPTH_STEP_MM`, dilated
/// one pixel. Invalid depth (0) is never an edge by itself.
pub fn depth_edges(mm: &[u16], w: usize, h: usize) -> Vec<u8> {
    let n = w.saturating_mul(h);
    if w < 2 || h < 2 || n == 0 || mm.len() < n {
        return Vec::new();
    }
    let mut raw = vec![0u8; n];
    for y in 0..h {
        for x in 0..w {
            let i = y * w + x;
            let v = mm[i];
            if v == 0 {
                continue;
            }
            if x + 1 < w {
                let r = mm[i + 1];
                if r > 0 && (v as i32 - r as i32).abs() > DEPTH_STEP_MM {
                    raw[i] = 1;
                    raw[i + 1] = 1;
                }
            }
            if y + 1 < h {
                let d = mm[i + w];
                if d > 0 && (v as i32 - d as i32).abs() > DEPTH_STEP_MM {
                    raw[i] = 1;
                    raw[i + w] = 1;
                }
            }
        }
    }
    dilate(&raw, w, h)
}

fn dilate(mask: &[u8], w: usize, h: usize) -> Vec<u8> {
    if w < 3 || h < 3 {
        return mask.to_vec();
    }
    let mut out = vec![0u8; mask.len()];
    for y in 1..h - 1 {
        for x in 1..w - 1 {
            let i = y * w + x;
            if mask[i] == 0 {
                continue;
            }
            for ny in y - 1..=y + 1 {
                for nx in x - 1..=x + 1 {
                    out[ny * w + nx] = 1;
                }
            }
        }
    }
    out
}

/// Fuse colour edges, depth edges and the depth ramp into one RGBA image.
/// `color` is `(rgb, width, height)`; without it, only depth edges are drawn.
pub fn render_edges(
    color: Option<(&[u8], usize, usize)>,
    depth_mm: &[u16],
    dw: usize,
    dh: usize,
    lut: &[[u8; 3]; 256],
    range: (f32, f32),
) -> Option<EdgeView> {
    if dw == 0 || dh == 0 || depth_mm.len() < dw * dh {
        return None;
    }
    let d_edges = depth_edges(depth_mm, dw, dh);
    let c_edges = color.and_then(|(rgb, cw, ch)| {
        if cw == 0 || ch == 0 || rgb.len() < cw * ch * 3 {
            return None;
        }
        let mask = color_edges(rgb, cw, ch);
        if mask.is_empty() {
            None
        } else {
            Some((mask, cw, ch))
        }
    });

    let (lo, hi) = range;
    let mut rgba = vec![0u8; dw * dh * 4];
    let mut valid = 0usize;

    for y in 0..dh {
        let cy = c_edges.as_ref().map(|(_, _, ch)| y * ch / dh);
        for x in 0..dw {
            let i = y * dw + x;
            let v = depth_mm[i];
            let mut c = if v == 0 {
                [0, 0, 0]
            } else {
                valid += 1;
                let lc = lut[ramp_index(v, lo, hi)];
                // Dim the ramp a little so the white edges stand out.
                [
                    (lc[0] as u16 * 205 / 256) as u8,
                    (lc[1] as u16 * 205 / 256) as u8,
                    (lc[2] as u16 * 205 / 256) as u8,
                ]
            };
            // Only fuse an edge where there is depth to fuse it onto.
            let colour_edge = v > 0
                && match (&c_edges, cy) {
                    (Some((mask, cw, _)), Some(cy)) => {
                        let cx = x * cw / dw;
                        mask[cy * cw + cx] != 0
                    }
                    _ => false,
                };
            if colour_edge {
                c = [255, 255, 255];
            } else if d_edges[i] != 0 {
                c = [255, 0, 255];
            }
            let o = i * 4;
            rgba[o] = c[0];
            rgba[o + 1] = c[1];
            rgba[o + 2] = c[2];
            rgba[o + 3] = 255;
        }
    }

    Some(EdgeView {
        rgba,
        width: dw,
        height: dh,
        valid: valid as f32 / (dw * dh) as f32,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn test_lut() -> [[u8; 3]; 256] {
        let mut lut = [[0u8; 3]; 256];
        for (i, c) in lut.iter_mut().enumerate().skip(1) {
            *c = [i as u8, (i / 2) as u8, (255 - i) as u8];
        }
        lut
    }

    fn two_depth_regions(w: usize, h: usize) -> Vec<u16> {
        let mut mm = vec![0u16; w * h];
        let (x0, xm, x1) = (w / 6, w / 2, w * 3 / 4);
        let (y0, y1) = (h / 5, h * 4 / 5);
        for y in y0..y1 {
            for x in x0..xm {
                mm[y * w + x] = 500;
            }
            for x in xm..x1 {
                mm[y * w + x] = 1500;
            }
        }
        mm
    }

    #[test]
    fn flat_colour_has_no_edges() {
        let rgb = vec![128u8; 32 * 24 * 3];
        let e = color_edges(&rgb, 32, 24);
        assert_eq!(e.len(), 32 * 24);
        assert!(e.iter().all(|&v| v == 0));
    }

    #[test]
    fn colour_step_is_an_edge() {
        let (w, h) = (32, 24);
        let mut rgb = vec![0u8; w * h * 3];
        for y in 0..h {
            for x in 16..w {
                let i = (y * w + x) * 3;
                rgb[i..i + 3].copy_from_slice(&[255, 255, 255]);
            }
        }
        let e = color_edges(&rgb, w, h);
        assert!(e.iter().any(|&v| v != 0), "no edge on a black/white step");
    }

    #[test]
    fn depth_step_is_an_edge() {
        let (w, h) = (32, 24);
        let mm = two_depth_regions(w, h);
        let e = depth_edges(&mm, w, h);
        assert!(e.iter().any(|&v| v != 0), "no edge on a depth step");
    }

    #[test]
    fn render_edges_fuses_depth_edges_without_boxes() {
        let (w, h) = (128, 96);
        let mm = two_depth_regions(w, h);
        let lut = test_lut();
        let view = render_edges(None, &mm, w, h, &lut, (0.0, 2000.0)).unwrap();
        assert_eq!((view.width, view.height), (w, h));
        assert!(view.valid > 0.2);
        assert!(
            view.rgba
                .chunks_exact(4)
                .any(|p| p[0] == 255 && p[1] == 0 && p[2] == 255),
            "no magenta depth edge"
        );
    }

    #[test]
    fn render_edges_paints_colour_edges_white() {
        let (w, h) = (32, 24);
        let mm = vec![800u16; w * h];
        let mut rgb = vec![0u8; w * h * 3];
        for y in 0..h {
            for x in 16..w {
                let i = (y * w + x) * 3;
                rgb[i..i + 3].copy_from_slice(&[255, 255, 255]);
            }
        }
        let lut = test_lut();
        let view = render_edges(Some((&rgb, w, h)), &mm, w, h, &lut, (0.0, 2000.0)).unwrap();
        assert!(
            view.rgba
                .chunks_exact(4)
                .any(|p| p[0] == 255 && p[1] == 255 && p[2] == 255),
            "no white colour edge"
        );
    }

    #[test]
    fn render_edges_accepts_no_colour_and_short_buffers() {
        let (w, h) = (32, 24);
        let mm = two_depth_regions(w, h);
        let lut = test_lut();
        assert!(render_edges(None, &mm, 0, h, &lut, (0.0, 2000.0)).is_none());
        assert!(render_edges(None, &mm[..w * h - 1], w, h, &lut, (0.0, 2000.0)).is_none());
        let rgb = vec![0u8; w * h * 3];
        let view = render_edges(Some((&rgb, w, h)), &mm, w, h, &lut, (0.0, 2000.0)).unwrap();
        assert_eq!(view.width, w);
    }

    #[test]
    fn render_edges_speed_640x480() {
        use std::time::{Duration, Instant};
        let (w, h) = (640, 480);
        let rgb: Vec<u8> = (0..w * h * 3)
            .map(|i| ((i * 31 + i / 7) % 256) as u8)
            .collect();
        let mm: Vec<u16> = (0..w * h)
            .map(|i| ((i % 500) * 10 + 200) as u16)
            .collect();
        let lut = test_lut();
        let start = Instant::now();
        for _ in 0..5 {
            let view = render_edges(Some((&rgb, w, h)), &mm, w, h, &lut, (200.0, 5200.0)).unwrap();
            std::hint::black_box(&view.rgba);
        }
        let elapsed = start.elapsed();
        println!("render_edges 640x480 x5: {elapsed:?}");
        assert!(
            elapsed < Duration::from_millis(1500),
            "5 edge frames took {elapsed:?}"
        );
    }
}
