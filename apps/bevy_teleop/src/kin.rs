//! NERO 7-DoF kinematics for the broker link: forward kinematics of the URDF
//! `link7` frame and a small damped-least-squares inverse kinematics.
//!
//! Port of `robot_agent/arm/kinematics.py` (pure-Python FK). Units:
//! joint angles in radians, positions in millimetres, orientation as
//! fixed-axis XYZ roll/pitch/yaw in radians (URDF `Rz @ Ry @ Rx`).
//!
//! The IK is meant for the small Cartesian steps this app sends (jog ticks of
//! a few millimetres, playback targets within the 25 mm cut): it starts from
//! the measured joints, keeps the measured orientation and refuses a solution
//! that would move any joint by more than `MAX_STEP_RAD`.

type M4 = [[f64; 4]; 4];

/// URDF joint chain: (origin xyz [m], origin rpy [rad]); each joint rotates about local Z.
const CHAIN: [([f64; 3], [f64; 3]); 7] = [
    ([0.0, 0.0, 0.138], [0.0, 0.0, 0.0]),
    ([0.0, 0.0, 0.0], [std::f64::consts::FRAC_PI_2, std::f64::consts::PI, 0.0]),
    ([0.0, -0.31, 0.0], [-std::f64::consts::FRAC_PI_2, 0.0, std::f64::consts::PI]),
    ([0.0, 0.0, 0.0], [-std::f64::consts::FRAC_PI_2, 0.0, std::f64::consts::PI]),
    ([0.0, -0.27001, 0.0], [std::f64::consts::FRAC_PI_2, -std::f64::consts::FRAC_PI_2, 0.0]),
    ([0.0, 0.0, 0.0], [std::f64::consts::FRAC_PI_2, -std::f64::consts::FRAC_PI_2, 0.0]),
    ([0.0, -0.0235, 0.0], [std::f64::consts::FRAC_PI_2, 0.0, 0.0]),
];

/// Conservative NERO joint limits (degrees), same table as the Python driver.
pub const LIMITS_DEG: [(f64, f64); 7] = [
    (-155.0, 155.0),
    (-150.0, 100.0),
    (-158.0, 158.0),
    (-58.0, 123.0),
    (-158.0, 158.0),
    (-42.0, 55.0),
    (-90.0, 90.0),
];
const LIMIT_MARGIN_DEG: f64 = 3.0;

/// Largest joint change one IK solution may request (about 8.6 degrees).
pub const MAX_STEP_RAD: f64 = 0.15;

const IDENTITY: M4 = [
    [1.0, 0.0, 0.0, 0.0],
    [0.0, 1.0, 0.0, 0.0],
    [0.0, 0.0, 1.0, 0.0],
    [0.0, 0.0, 0.0, 1.0],
];

fn mul(a: &M4, b: &M4) -> M4 {
    let mut out = [[0.0; 4]; 4];
    for i in 0..4 {
        for j in 0..4 {
            out[i][j] = (0..4).map(|k| a[i][k] * b[k][j]).sum();
        }
    }
    out
}

fn rpy_matrix(r: f64, p: f64, y: f64) -> M4 {
    let (sr, cr) = r.sin_cos();
    let (sp, cp) = p.sin_cos();
    let (sy, cy) = y.sin_cos();
    [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, 0.0],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, 0.0],
        [-sp, cp * sr, cp * cr, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
}

fn fixed(origin: [f64; 3], rpy: [f64; 3]) -> M4 {
    let mut m = rpy_matrix(rpy[0], rpy[1], rpy[2]);
    m[0][3] = origin[0];
    m[1][3] = origin[1];
    m[2][3] = origin[2];
    m
}

fn rot_z(a: f64) -> M4 {
    let (s, c) = a.sin_cos();
    [
        [c, -s, 0.0, 0.0],
        [s, c, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
}

/// 4x4 pose of `link7` in the base frame (translation in metres).
pub fn fk(q: &[f64; 7]) -> M4 {
    let mut m = IDENTITY;
    for (i, (origin, rpy)) in CHAIN.iter().enumerate() {
        m = mul(&m, &fixed(*origin, *rpy));
        m = mul(&m, &rot_z(q[i]));
    }
    m
}

/// Fixed-axis XYZ roll/pitch/yaw (radians) of a rotation matrix.
fn rpy_from(m: &M4) -> [f64; 3] {
    let pitch = (-m[2][0].clamp(-1.0, 1.0)).asin();
    if pitch.cos().abs() > 1e-8 {
        [m[2][1].atan2(m[2][2]), pitch, m[1][0].atan2(m[0][0])]
    } else {
        [0.0, pitch, (-m[0][1]).atan2(m[1][1])]
    }
}

/// `[x, y, z]` in millimetres and `[roll, pitch, yaw]` in radians of `link7`.
pub fn pose(q: &[f64; 7]) -> ([f64; 3], [f64; 3]) {
    let m = fk(q);
    (
        [m[0][3] * 1000.0, m[1][3] * 1000.0, m[2][3] * 1000.0],
        rpy_from(&m),
    )
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn column(m: &M4, j: usize) -> [f64; 3] {
    [m[0][j], m[1][j], m[2][j]]
}

/// 6-D error from `from` to `to`: position [m] and small-angle orientation [rad].
fn pose_error(from: &M4, to: &M4) -> [f64; 6] {
    let mut w = [0.0; 3];
    for j in 0..3 {
        let c = cross(column(from, j), column(to, j));
        for k in 0..3 {
            w[k] += 0.5 * c[k];
        }
    }
    [
        to[0][3] - from[0][3],
        to[1][3] - from[1][3],
        to[2][3] - from[2][3],
        w[0],
        w[1],
        w[2],
    ]
}

/// Solve `a x = b` for a 6x6 system (Gaussian elimination, partial pivoting).
fn solve6(mut a: [[f64; 6]; 6], mut b: [f64; 6]) -> Option<[f64; 6]> {
    for col in 0..6 {
        let pivot = (col..6).max_by(|&i, &j| a[i][col].abs().total_cmp(&a[j][col].abs()))?;
        if a[pivot][col].abs() < 1e-12 {
            return None;
        }
        a.swap(col, pivot);
        b.swap(col, pivot);
        for row in (col + 1)..6 {
            let f = a[row][col] / a[col][col];
            for k in col..6 {
                a[row][k] -= f * a[col][k];
            }
            b[row] -= f * b[col];
        }
    }
    let mut x = [0.0; 6];
    for row in (0..6).rev() {
        let mut s = b[row];
        for k in (row + 1)..6 {
            s -= a[row][k] * x[k];
        }
        x[row] = s / a[row][row];
    }
    Some(x)
}

fn within_limits(q: &[f64; 7]) -> bool {
    q.iter().zip(LIMITS_DEG.iter()).all(|(value, (lo, hi))| {
        let deg = value.to_degrees();
        deg >= lo + LIMIT_MARGIN_DEG && deg <= hi - LIMIT_MARGIN_DEG
    })
}

/// Joint angles (radians) that put `link7` at `xyz_mm` with orientation `rpy`,
/// starting from the measured joints `q0`. Returns `Err` with a reason when
/// the solve does not converge, leaves the soft limits or needs a large jump.
pub fn ik(q0: &[f64; 7], xyz_mm: [f64; 3], rpy: [f64; 3]) -> Result<[f64; 7], String> {
    let mut target = rpy_matrix(rpy[0], rpy[1], rpy[2]);
    target[0][3] = xyz_mm[0] / 1000.0;
    target[1][3] = xyz_mm[1] / 1000.0;
    target[2][3] = xyz_mm[2] / 1000.0;

    const LAMBDA: f64 = 0.02;
    const H: f64 = 1e-6;
    const POS_TOL_M: f64 = 5e-5; // 0.05 mm
    const ROT_TOL: f64 = 1e-4; // ~0.006 degrees

    let mut q = *q0;
    for _ in 0..60 {
        let current = fk(&q);
        let e = pose_error(&current, &target);
        let pos_err = (e[0] * e[0] + e[1] * e[1] + e[2] * e[2]).sqrt();
        let rot_err = (e[3] * e[3] + e[4] * e[4] + e[5] * e[5]).sqrt();
        if pos_err < POS_TOL_M && rot_err < ROT_TOL {
            let step = q
                .iter()
                .zip(q0.iter())
                .map(|(a, b)| (a - b).abs())
                .fold(0.0, f64::max);
            if step > MAX_STEP_RAD {
                return Err(format!(
                    "IK needs a {:.1} deg joint jump",
                    step.to_degrees()
                ));
            }
            if !within_limits(&q) {
                return Err("IK solution leaves the joint soft limits".to_string());
            }
            return Ok(q);
        }

        // Numerical Jacobian, 6 x 7.
        let mut jac = [[0.0; 7]; 6];
        for j in 0..7 {
            let mut qp = q;
            qp[j] += H;
            let d = pose_error(&current, &fk(&qp));
            for r in 0..6 {
                jac[r][j] = d[r] / H;
            }
        }
        // Damped least squares: dq = J^T (J J^T + lambda^2 I)^-1 e.
        let mut jjt = [[0.0; 6]; 6];
        for r in 0..6 {
            for c in 0..6 {
                jjt[r][c] = (0..7).map(|k| jac[r][k] * jac[c][k]).sum();
            }
            jjt[r][r] += LAMBDA * LAMBDA;
        }
        let y = solve6(jjt, e).ok_or_else(|| "IK: singular system".to_string())?;
        let mut dq = [0.0; 7];
        for k in 0..7 {
            dq[k] = (0..6).map(|r| jac[r][k] * y[r]).sum();
        }
        let biggest = dq.iter().fold(0.0f64, |m, v| m.max(v.abs()));
        let scale = if biggest > 0.1 { 0.1 / biggest } else { 1.0 };
        for k in 0..7 {
            q[k] += dq[k] * scale;
        }
        if q.iter().any(|v| !v.is_finite()) {
            return Err("IK diverged".to_string());
        }
    }
    Err("IK did not converge".to_string())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64, tol: f64) -> bool {
        (a - b).abs() <= tol
    }

    #[test]
    fn fk_matches_python_reference() {
        let (p, _) = pose(&[0.0; 7]);
        assert!(close(p[0], 0.0, 1e-3) && close(p[1], -23.5, 1e-3) && close(p[2], 718.01, 1e-3));

        let (p, rpy) = pose(&[0.3, -0.4, 0.2, 1.1, -0.5, 0.3, 0.1]);
        assert!(close(p[0], -34.643655, 1e-3), "{p:?}");
        assert!(close(p[1], -83.272831, 1e-3), "{p:?}");
        assert!(close(p[2], 624.943542, 1e-3), "{p:?}");
        assert!(close(rpy[0], -1.791829, 1e-5) && close(rpy[1], -0.892568, 1e-5));
        assert!(close(rpy[2], -3.06061, 1e-5), "{rpy:?}");
    }

    #[test]
    fn ik_recovers_a_small_cartesian_step() {
        let q0 = [0.3, -0.4, 0.2, 1.1, -0.5, 0.3, 0.1];
        let (p, rpy) = pose(&q0);
        let goal = [p[0] + 2.0, p[1] - 1.0, p[2] + 3.0];
        let q = ik(&q0, goal, rpy).expect("ik");
        let (p2, rpy2) = pose(&q);
        for k in 0..3 {
            assert!(close(p2[k], goal[k], 0.1), "{p2:?} vs {goal:?}");
            assert!(close(rpy2[k], rpy[k], 1e-3), "{rpy2:?} vs {rpy:?}");
        }
    }

    #[test]
    fn ik_refuses_a_large_jump() {
        let q0 = [0.3, -0.4, 0.2, 1.1, -0.5, 0.3, 0.1];
        let (p, rpy) = pose(&q0);
        assert!(ik(&q0, [p[0] + 200.0, p[1], p[2] - 200.0], rpy).is_err());
    }
}
