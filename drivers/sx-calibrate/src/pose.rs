//! Rigid poses and a planar target's pose from its corners in one image.

use nalgebra::{DVector, Isometry3, Matrix3, Point3, Rotation3, SMatrix, Translation3, Vector3};
use sx_jaw::lens::Lens;

use crate::solve::levenberg;

/// `a_from_b`: takes a point in frame `b` to frame `a`.
pub type Pose = Isometry3<f64>;

/// A pose from a rotation vector and a translation.
#[must_use]
pub fn pose_of(rotation: Vector3<f64>, translation: Vector3<f64>) -> Pose {
    Isometry3::from_parts(
        Translation3::from(translation),
        Rotation3::new(rotation).into(),
    )
}

/// A pose from a row-major 4x4.
#[must_use]
pub fn pose_from_rows(rows: &[[f64; 4]; 4]) -> Pose {
    let rotation = Matrix3::new(
        rows[0][0], rows[0][1], rows[0][2], rows[1][0], rows[1][1], rows[1][2], rows[2][0],
        rows[2][1], rows[2][2],
    );
    Isometry3::from_parts(
        Translation3::new(rows[0][3], rows[1][3], rows[2][3]),
        Rotation3::from_matrix(&rotation).into(),
    )
}

/// A pose as a row-major 4x4.
#[must_use]
pub fn pose_to_rows(pose: &Pose) -> [[f64; 4]; 4] {
    let m = pose.to_homogeneous();
    let mut rows = [[0.0; 4]; 4];
    for i in 0..4 {
        for j in 0..4 {
            rows[i][j] = m[(i, j)];
        }
    }
    rows
}

/// The angle between two poses' rotations, rad, and the distance between their origins.
#[must_use]
pub fn apart(a: &Pose, b: &Pose) -> (f64, f64) {
    (
        a.rotation.angle_to(&b.rotation),
        (a.translation.vector - b.translation.vector).norm(),
    )
}

/// The homography taking `from` to `to` (both planar, at least four pairs), by the
/// normalised direct linear transform.
#[must_use]
pub fn homography(from: &[[f64; 2]], to: &[[f64; 2]]) -> Option<Matrix3<f64>> {
    if from.len() < 4 || from.len() != to.len() {
        return None;
    }
    let normaliser = |points: &[[f64; 2]]| {
        let n = points.len() as f64;
        let (cx, cy) = points
            .iter()
            .fold((0.0, 0.0), |(x, y), p| (x + p[0] / n, y + p[1] / n));
        let spread = points
            .iter()
            .map(|p| ((p[0] - cx).powi(2) + (p[1] - cy).powi(2)).sqrt())
            .sum::<f64>()
            / n;
        let s = if spread > 1e-12 {
            std::f64::consts::SQRT_2 / spread
        } else {
            1.0
        };
        Matrix3::new(s, 0.0, -s * cx, 0.0, s, -s * cy, 0.0, 0.0, 1.0)
    };
    let (ta, tb) = (normaliser(from), normaliser(to));
    let mut normal = SMatrix::<f64, 9, 9>::zeros();
    for (p, q) in from.iter().zip(to) {
        let a = ta * Vector3::new(p[0], p[1], 1.0);
        let b = tb * Vector3::new(q[0], q[1], 1.0);
        let rows = [
            [-a.x, -a.y, -1.0, 0.0, 0.0, 0.0, b.x * a.x, b.x * a.y, b.x],
            [0.0, 0.0, 0.0, -a.x, -a.y, -1.0, b.y * a.x, b.y * a.y, b.y],
        ];
        for row in rows {
            let row = SMatrix::<f64, 9, 1>::from_column_slice(&row);
            normal += row * row.transpose();
        }
    }
    let eigen = normal.symmetric_eigen();
    let smallest = (0..9).min_by(|a, b| {
        eigen.eigenvalues[*a]
            .partial_cmp(&eigen.eigenvalues[*b])
            .unwrap_or(std::cmp::Ordering::Equal)
    })?;
    let h = eigen.eigenvectors.column(smallest);
    let h = Matrix3::new(h[0], h[1], h[2], h[3], h[4], h[5], h[6], h[7], h[8]);
    let h = tb.try_inverse()? * h * ta;
    (h[(2, 2)].abs() > 1e-15).then(|| h / h[(2, 2)])
}

/// Apply a homography to a point.
#[must_use]
pub fn through(h: &Matrix3<f64>, point: [f64; 2]) -> [f64; 2] {
    let p = h * Vector3::new(point[0], point[1], 1.0);
    [p.x / p.z, p.y / p.z]
}

/// One target's pose in a camera, with how well its corners reproject.
#[derive(Clone, Debug)]
pub struct Sighted {
    pub camera_from_target: Pose,
    /// Root mean square reprojection error, pixels.
    pub rms_px: f64,
}

fn reprojection(lens: &Lens, pose: &Pose, target: &[[f64; 3]], pixels: &[[f64; 2]]) -> f64 {
    let sum: f64 = target
        .iter()
        .zip(pixels)
        .map(|(point, pixel)| {
            let p = pose * Point3::new(point[0], point[1], point[2]);
            lens.project([p.x, p.y, p.z]).map_or(1e6, |q| {
                (q[0] - pixel[0]).powi(2) + (q[1] - pixel[1]).powi(2)
            })
        })
        .sum();
    (sum / target.len() as f64).sqrt()
}

fn refine(lens: &Lens, start: &Pose, target: &[[f64; 3]], pixels: &[[f64; 2]]) -> Sighted {
    // Six parameters about the start: a rotation vector applied before it and a shift.
    let mut x = DVector::zeros(6);
    let at = |x: &DVector<f64>| {
        Isometry3::from_parts(
            Translation3::from(start.translation.vector + Vector3::new(x[3], x[4], x[5])),
            (Rotation3::new(Vector3::new(x[0], x[1], x[2])) * start.rotation.to_rotation_matrix())
                .into(),
        )
    };
    levenberg(&mut x, 2 * target.len(), 40, |x, out| {
        let pose = at(x);
        for (i, (point, pixel)) in target.iter().zip(pixels).enumerate() {
            let p = pose * Point3::new(point[0], point[1], point[2]);
            let q = lens.project([p.x, p.y, p.z]).unwrap_or([1e6, 1e6]);
            out[2 * i] = q[0] - pixel[0];
            out[2 * i + 1] = q[1] - pixel[1];
        }
    });
    let pose = at(&x);
    Sighted {
        rms_px: reprojection(lens, &pose, target, pixels),
        camera_from_target: pose,
    }
}

/// A planar target's pose in the camera from at least four of its points (`z = 0` in the
/// target's frame) and their pixels. A plane seen from afar has two poses that reproject
/// almost alike; both are refined and the better one is the answer.
#[must_use]
pub fn planar_pose(lens: &Lens, target: &[[f64; 3]], pixels: &[[f64; 2]]) -> Option<Sighted> {
    if target.len() < 4 || target.len() != pixels.len() {
        return None;
    }
    let flat: Vec<[f64; 2]> = target.iter().map(|p| [p[0], p[1]]).collect();
    let ideal: Vec<[f64; 2]> = pixels
        .iter()
        .map(|pixel| lens.normalized(*pixel))
        .collect::<Option<_>>()?;
    let h = homography(&flat, &ideal)?;
    let (h1, h2, h3) = (h.column(0), h.column(1), h.column(2));
    let scale = 2.0 / (h1.norm() + h2.norm());
    let sign = if h3[2] * scale < 0.0 { -1.0 } else { 1.0 };
    let (r1, r2) = (h1 * scale * sign, h2 * scale * sign);
    let translation: Vector3<f64> = h3 * scale * sign;
    let raw = Matrix3::from_columns(&[r1, r2, r1.cross(&r2)]);
    let svd = raw.svd(true, true);
    let mut rotation = svd.u? * svd.v_t?;
    if rotation.determinant() < 0.0 {
        rotation = -rotation;
    }
    let first = Isometry3::from_parts(
        Translation3::from(translation),
        Rotation3::from_matrix_unchecked(rotation).into(),
    );
    // The other pose: the target's normal mirrored about the line of sight to its middle.
    let n = flat.len() as f64;
    let middle = flat.iter().fold(Point3::origin(), |m, p| {
        Point3::new(m.x + p[0] / n, m.y + p[1] / n, 0.0)
    });
    let sight = (first * middle).coords.normalize();
    let normal = first.rotation * Vector3::z();
    let mirrored = 2.0 * normal.dot(&sight) * sight - normal;
    let turn = Rotation3::rotation_between(&normal, &mirrored).unwrap_or_else(Rotation3::identity);
    let at_middle = first * middle;
    let second_rotation = turn * first.rotation.to_rotation_matrix();
    let second = Isometry3::from_parts(
        Translation3::from(at_middle.coords - second_rotation * middle.coords),
        second_rotation.into(),
    );
    let a = refine(lens, &first, target, pixels);
    let b = refine(lens, &second, target, pixels);
    let best = if b.rms_px < a.rms_px { b } else { a };
    let ahead = (best.camera_from_target * middle).z > 0.0;
    (ahead && best.rms_px.is_finite()).then_some(best)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lens() -> Lens {
        Lens::new(
            1280,
            720,
            [645.0, 0.0, 649.0, 0.0, 644.0, 356.0, 0.0, 0.0, 1.0],
            "plumb_bob",
            &[-0.054, 0.064, -0.001, 0.0, -0.021],
        )
        .expect("a lens")
    }

    #[test]
    fn a_tilted_board_is_recovered_from_its_pixels() {
        let lens = lens();
        let truth = pose_of(
            Vector3::new(0.5, -0.3, 0.2),
            Vector3::new(0.02, -0.03, 0.35),
        );
        let target: Vec<[f64; 3]> = (0..24)
            .map(|i| {
                [
                    0.025 * f64::from(i % 4 + 1),
                    0.025 * f64::from(i / 4 + 1),
                    0.0,
                ]
            })
            .collect();
        let pixels: Vec<[f64; 2]> = target
            .iter()
            .map(|p| {
                let q = truth * Point3::new(p[0], p[1], p[2]);
                lens.project([q.x, q.y, q.z]).expect("in front")
            })
            .collect();
        let sighted = planar_pose(&lens, &target, &pixels).expect("a pose");
        let (angle, distance) = apart(&sighted.camera_from_target, &truth);
        assert!(sighted.rms_px < 1e-3, "{}", sighted.rms_px);
        assert!(angle < 1e-4 && distance < 1e-5, "{angle} {distance}");
    }

    #[test]
    fn a_homography_maps_its_points() {
        let from = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0], [0.5, 0.2]];
        let truth = Matrix3::new(1.2, 0.1, 3.0, -0.2, 0.9, 1.0, 0.001, 0.002, 1.0);
        let to: Vec<[f64; 2]> = from.iter().map(|p| through(&truth, *p)).collect();
        let h = homography(&from, &to).expect("a homography");
        for (p, q) in from.iter().zip(&to) {
            let got = through(&h, *p);
            assert!((got[0] - q[0]).abs() < 1e-9 && (got[1] - q[1]).abs() < 1e-9);
        }
    }
}
