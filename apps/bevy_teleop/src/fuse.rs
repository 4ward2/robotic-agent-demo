//! Fusion of the visible-light image with the aligned depth image.
//!
//! The capture service aligns depth to the colour camera (D2C), so pixel (x, y)
//! of the depth image is the same scene point as pixel (x, y) of the colour
//! image. If the sizes differ, depth is sampled at the proportional position.

/// What `render_fused` produces.
pub struct Fused {
    /// RGBA8, `width * height * 4` bytes, alpha 255.
    pub rgba: Vec<u8>,
    pub width: usize,
    pub height: usize,
    /// Fraction of output (colour) pixels that carry a depth value (0 = nothing
    /// in range).
    pub valid: f32,
}

/// Near / far (mm) of the depth colour ramp for this frame, smoothed against `prev`
/// (which is updated). This is the rule the depth pane has always used, moved here so
/// the depth pane and the fused pane share one ramp.
///
/// Samples every 11th value, ignores 0 (no depth), and needs at least 16 valid
/// samples before it trusts the frame; otherwise the previous range (or a 0.3-3 m
/// default) is reused.
pub fn depth_range(mm: &[u16], prev: &mut Option<(f32, f32)>) -> (f32, f32) {
    let mut sample: Vec<u16> = mm.iter().step_by(11).copied().filter(|v| *v > 0).collect();
    let (lo, hi) = if sample.len() < 16 {
        prev.unwrap_or((300.0, 3000.0))
    } else {
        sample.sort_unstable();
        let lo = sample[sample.len() / 100] as f32;
        let hi = (sample[sample.len() * 99 / 100] as f32).max(lo + 300.0);
        match *prev {
            Some((plo, phi)) => (plo * 0.8 + lo * 0.2, phi * 0.8 + hi * 0.2),
            None => (lo, hi),
        }
    };
    *prev = Some((lo, hi));
    (lo, hi)
}

/// Index into the 256-entry colour table for a depth value: 0 is reserved for "no
/// depth"; valid values map to 1..=254 between `lo` (near) and `hi` (far).
pub fn ramp_index(mm: u16, lo: f32, hi: f32) -> usize {
    if mm == 0 {
        return 0;
    }
    let scale = 253.0 / (hi - lo).max(1.0);
    1 + ((mm as f32 - lo) * scale).clamp(0.0, 253.0) as usize
}

/// Visible light with the depth colour blended onto every pixel that has a depth value.
/// Pixels without depth stay exactly as the camera saw them. `alpha` is the weight of
/// the depth colour (0 = visible only, 1 = depth only). `None` if the inputs are
/// inconsistent (zero size, or fewer elements than the stated size).
#[allow(clippy::too_many_arguments)]
pub fn render_fused(
    color_rgb: &[u8],
    cw: usize,
    ch: usize,
    depth_mm: &[u16],
    dw: usize,
    dh: usize,
    lut: &[[u8; 3]; 256],
    range: (f32, f32),
    alpha: f32,
) -> Option<Fused> {
    if cw == 0 || ch == 0 || dw == 0 || dh == 0 {
        return None;
    }
    // The caller may pass a frame buffer larger than the stated size.
    if color_rgb.len() < cw * ch * 3 || depth_mm.len() < dw * dh {
        return None;
    }

    let (lo, hi) = range;
    let scale = 253.0 / (hi - lo).max(1.0);
    // 0..=256 so the blend is a shift instead of a float multiply per pixel.
    let w = (alpha.clamp(0.0, 1.0) * 256.0).round() as u32;
    let iw = 256 - w;

    let mut rgba = vec![0u8; cw * ch * 4];
    let mut valid = 0usize;

    for y in 0..ch {
        let sy = y * dh / ch;
        let drow = &depth_mm[sy * dw..sy * dw + dw];
        let cbase = y * cw * 3;
        let crow = &color_rgb[cbase..cbase + cw * 3];
        let obase = y * cw * 4;
        let orow = &mut rgba[obase..obase + cw * 4];

        // Bresenham-style proportional x sampling: dx == x * dw / cw, without a
        // division per pixel.
        let mut dx = 0usize;
        let mut acc = 0usize;
        for (cp, op) in crow.chunks_exact(3).zip(orow.chunks_exact_mut(4)) {
            let v = drow[dx];
            if v == 0 {
                op[0] = cp[0];
                op[1] = cp[1];
                op[2] = cp[2];
            } else {
                valid += 1;
                // Same formula as `ramp_index`, inlined because this is per pixel.
                let idx = 1 + ((v as f32 - lo) * scale).clamp(0.0, 253.0) as usize;
                let lc = &lut[idx];
                op[0] = ((cp[0] as u32 * iw + lc[0] as u32 * w + 128) >> 8) as u8;
                op[1] = ((cp[1] as u32 * iw + lc[1] as u32 * w + 128) >> 8) as u8;
                op[2] = ((cp[2] as u32 * iw + lc[2] as u32 * w + 128) >> 8) as u8;
            }
            op[3] = 255;

            acc += dw;
            while acc >= cw {
                acc -= cw;
                dx += 1;
            }
        }
    }

    Some(Fused {
        rgba,
        width: cw,
        height: ch,
        valid: valid as f32 / (cw * ch) as f32,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{Duration, Instant};

    /// Index 0 stays black ("no depth"); the rest is a ramp distinct per index.
    fn test_lut() -> [[u8; 3]; 256] {
        let mut lut = [[0u8; 3]; 256];
        for (i, c) in lut.iter_mut().enumerate().skip(1) {
            *c = [(i / 2) as u8, (i * 3 / 4) as u8, (255 - i) as u8];
        }
        lut
    }

    fn solid_color(w: usize, h: usize, px: [u8; 3]) -> Vec<u8> {
        px.iter().copied().cycle().take(w * h * 3).collect()
    }

    fn pixel(rgba: &[u8], w: usize, x: usize, y: usize) -> [u8; 4] {
        let i = (y * w + x) * 4;
        [rgba[i], rgba[i + 1], rgba[i + 2], rgba[i + 3]]
    }

    /// Weight-1/2 blend matches `render_fused`'s 128/256 integer path.
    fn half(c: u8, l: u8) -> u8 {
        ((c as u32 + l as u32 + 1) / 2) as u8
    }

    #[test]
    fn zero_depth_leaves_colour_identical() {
        let lut = test_lut();
        let color = solid_color(2, 2, [10, 20, 30]);
        let depth = [0u16; 4];
        let f = render_fused(&color, 2, 2, &depth, 2, 2, &lut, (0.0, 1000.0), 1.0).unwrap();
        for y in 0..2 {
            for x in 0..2 {
                assert_eq!(pixel(&f.rgba, 2, x, y), [10, 20, 30, 255]);
            }
        }
        assert_eq!(f.valid, 0.0);
    }

    #[test]
    fn alpha_zero_leaves_everything_identical() {
        let lut = test_lut();
        let color = solid_color(2, 1, [40, 80, 120]);
        let depth = [500u16, 900];
        let f = render_fused(&color, 2, 1, &depth, 2, 1, &lut, (0.0, 1000.0), 0.0).unwrap();
        assert_eq!(pixel(&f.rgba, 2, 0, 0), [40, 80, 120, 255]);
        assert_eq!(pixel(&f.rgba, 2, 1, 0), [40, 80, 120, 255]);
        // valid counts depth regardless of alpha.
        assert_eq!(f.valid, 1.0);
    }

    #[test]
    fn alpha_one_is_exact_lut_colour() {
        let lut = test_lut();
        let color = solid_color(1, 1, [40, 80, 120]);
        let depth = [600u16];
        let range = (0.0, 1000.0);
        let f = render_fused(&color, 1, 1, &depth, 1, 1, &lut, range, 1.0).unwrap();
        let expected = lut[ramp_index(depth[0], range.0, range.1)];
        assert_eq!(pixel(&f.rgba, 1, 0, 0), [expected[0], expected[1], expected[2], 255]);
    }

    #[test]
    fn alpha_half_is_rounded_mean() {
        let lut = test_lut();
        let color = [10u8, 11, 12];
        let depth = [700u16];
        let range = (0.0, 1000.0);
        let f = render_fused(&color, 1, 1, &depth, 1, 1, &lut, range, 0.5).unwrap();
        let lc = lut[ramp_index(depth[0], range.0, range.1)];
        assert_eq!(
            pixel(&f.rgba, 1, 0, 0),
            [half(color[0], lc[0]), half(color[1], lc[1]), half(color[2], lc[2]), 255]
        );
    }

    #[test]
    fn alpha_is_clamped() {
        let lut = test_lut();
        let color = solid_color(1, 1, [40, 80, 120]);
        let depth = [600u16];
        let range = (0.0, 1000.0);
        let full = render_fused(&color, 1, 1, &depth, 1, 1, &lut, range, 2.0).unwrap();
        let one = render_fused(&color, 1, 1, &depth, 1, 1, &lut, range, 1.0).unwrap();
        assert_eq!(full.rgba, one.rgba);
        let none = render_fused(&color, 1, 1, &depth, 1, 1, &lut, range, -1.0).unwrap();
        let zero = render_fused(&color, 1, 1, &depth, 1, 1, &lut, range, 0.0).unwrap();
        assert_eq!(none.rgba, zero.rgba);
    }

    #[test]
    fn valid_fraction_and_output_size() {
        let lut = test_lut();
        let color = solid_color(4, 2, [0, 0, 0]);
        let depth = [0u16, 5, 0, 7, 0, 0, 0, 9];
        let f = render_fused(&color, 4, 2, &depth, 4, 2, &lut, (0.0, 100.0), 1.0).unwrap();
        assert_eq!((f.width, f.height), (4, 2));
        assert_eq!(f.rgba.len(), 4 * 2 * 4);
        assert_eq!(f.valid, 3.0 / 8.0);
        for i in (3..f.rgba.len()).step_by(4) {
            assert_eq!(f.rgba[i], 255);
        }
    }

    #[test]
    fn rejects_inconsistent_and_zero_sizes() {
        let lut = test_lut();
        let color = solid_color(2, 2, [1, 2, 3]);
        let depth = [1u16; 4];
        let r = (0.0, 1000.0);
        // Zero width / height on either image.
        assert!(render_fused(&color, 0, 2, &depth, 2, 2, &lut, r, 1.0).is_none());
        assert!(render_fused(&color, 2, 0, &depth, 2, 2, &lut, r, 1.0).is_none());
        assert!(render_fused(&color, 2, 2, &depth, 0, 2, &lut, r, 1.0).is_none());
        assert!(render_fused(&color, 2, 2, &depth, 2, 0, &lut, r, 1.0).is_none());
        // Buffers shorter than the stated size.
        assert!(render_fused(&color[..color.len() - 1], 2, 2, &depth, 2, 2, &lut, r, 1.0).is_none());
        assert!(render_fused(&color, 2, 2, &depth[..3], 2, 2, &lut, r, 1.0).is_none());
        // Buffers longer than the stated size are fine.
        assert!(render_fused(&color, 1, 1, &depth, 1, 1, &lut, r, 1.0).is_some());
    }

    #[test]
    fn depth_smaller_than_colour_samples_proportionally() {
        let lut = test_lut();
        let range = (0.0, 2600.0);
        let color = solid_color(8, 6, [0, 0, 0]);
        // 4x3 depth: source row 0 ends at colour row 1, source (1,1) covers the
        // colour middle, source (3,2) covers the bottom-right corner.
        let mut depth = [1u16; 12];
        depth[0] = 100;
        depth[1 * 4 + 1] = 1000;
        depth[2 * 4 + 3] = 2500;
        let f = render_fused(&color, 8, 6, &depth, 4, 3, &lut, range, 1.0).unwrap();
        assert_eq!((f.width, f.height), (8, 6));

        let check = |x: usize, y: usize, v: u16| {
            let lc = lut[ramp_index(v, range.0, range.1)];
            assert_eq!(
                pixel(&f.rgba, 8, x, y),
                [lc[0], lc[1], lc[2], 255],
                "output ({x},{y}) should sample depth ({}, {})",
                x * 4 / 8,
                y * 3 / 6
            );
        };
        check(0, 0, 100);
        check(1, 1, 100);
        check(2, 2, 1000);
        check(3, 3, 1000);
        check(4, 3, 1);
        check(6, 4, 2500);
        check(7, 5, 2500);
    }

    #[test]
    fn ramp_index_edges_and_clamping() {
        let (lo, hi) = (500.0, 2500.0);
        assert_eq!(ramp_index(0, lo, hi), 0);
        assert_eq!(ramp_index(500, lo, hi), 1);
        // Exactly at `hi` can land on 253 from f32 rounding; above it is 254.
        assert!(ramp_index(2500, lo, hi) >= 253);
        assert_eq!(ramp_index(3000, lo, hi), 254);
        assert_eq!(ramp_index(1, lo, hi), 1);
        assert_eq!(ramp_index(100, lo, hi), 1);
        assert_eq!(ramp_index(65535, lo, hi), 254);

        let near = ramp_index(1000, lo, hi);
        let far = ramp_index(2000, lo, hi);
        assert!(near > 1 && near < far && far < 254);

        // Never outside the colour table for any value or a degenerate range.
        for v in (0..=u16::MAX).step_by(97) {
            assert!(ramp_index(v, lo, hi) <= 254);
            assert!(ramp_index(v, 1000.0, 1000.0) <= 254);
            assert!(ramp_index(v, 3000.0, 300.0) <= 254);
        }
    }

    #[test]
    fn depth_range_percentiles_and_default() {
        // 200 samples at 11 px stride -> 19 samples, all 1000 mm.
        let flat = vec![1000u16; 200];
        let mut prev = None;
        let (lo, hi) = depth_range(&flat, &mut prev);
        assert_eq!((lo, hi), (1000.0, 1300.0));
        assert_eq!(prev, Some((1000.0, 1300.0)));
    }

    #[test]
    fn depth_range_needs_16_samples() {
        // Fewer than 16 non-zero samples: previous range (or the default).
        let sparse = vec![0u16; 400];
        let mut prev = None;
        assert_eq!(depth_range(&sparse, &mut prev), (300.0, 3000.0));
        assert_eq!(prev, Some((300.0, 3000.0)));

        let mut prev = Some((111.0, 222.0));
        assert_eq!(depth_range(&sparse, &mut prev), (111.0, 222.0));
        assert_eq!(prev, Some((111.0, 222.0)));

        // All-zero input with no previous range must not panic.
        let mut prev = None;
        assert_eq!(depth_range(&[], &mut prev), (300.0, 3000.0));
    }

    #[test]
    fn depth_range_smooths_against_previous() {
        // 19 samples of 2000 -> p1 = 2000, hi = max(2300, 2000 + 300) = 2300.
        let flat = vec![2000u16; 200];
        let mut prev = Some((1000.0, 3000.0));
        let (lo, hi) = depth_range(&flat, &mut prev);
        assert!((lo - (1000.0 * 0.8 + 2000.0 * 0.2)).abs() < 1e-3);
        assert!((hi - (3000.0 * 0.8 + 2300.0 * 0.2)).abs() < 1e-3);
        assert_eq!(prev, Some((lo, hi)));
    }

    #[test]
    fn render_fused_speed_640x480() {
        let cw = 640usize;
        let ch = 480usize;
        let lut = test_lut();
        let color = solid_color(cw, ch, [120, 60, 30]);
        let depth: Vec<u16> = (0..cw * ch).map(|i| (i % 4000 + 1) as u16).collect();
        let range = (500.0, 3000.0);

        let start = Instant::now();
        for _ in 0..20 {
            let f = render_fused(&color, cw, ch, &depth, cw, ch, &lut, range, 0.6).unwrap();
            std::hint::black_box(&f.rgba);
        }
        let elapsed = start.elapsed();
        println!("render_fused 640x480 x20: {elapsed:?}");
        assert!(
            elapsed < Duration::from_millis(1500),
            "20 fused frames took {elapsed:?}, expected under 1.5 s"
        );
    }
}
