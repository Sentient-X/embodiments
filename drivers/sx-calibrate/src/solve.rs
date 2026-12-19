//! Levenberg-Marquardt on a residual function, its Jacobian by forward differences: small and
//! dense, for a board pose (6 parameters) and for the whole calibration (tens of parameters,
//! a few thousand residuals).

use nalgebra::{DMatrix, DVector};

/// How a fit ended.
#[derive(Clone, Debug)]
pub struct Fit {
    /// Half the sum of squared residuals at the answer.
    pub cost: f64,
    pub iterations: usize,
    /// `J^T J` at the answer, for the parameters' covariance.
    pub normal: DMatrix<f64>,
    pub residuals: usize,
}

impl Fit {
    /// Each parameter's standard deviation, from the residual variance and `(J^T J)^-1`;
    /// `None` where the normal matrix is singular (a parameter the data cannot see).
    #[must_use]
    pub fn deviations(&self) -> Option<Vec<f64>> {
        let n = self.normal.nrows();
        let freedom = self.residuals.checked_sub(n).filter(|f| *f > 0)?;
        let variance = 2.0 * self.cost / freedom as f64;
        let inverse = self.normal.clone().try_inverse()?;
        Some(
            (0..n)
                .map(|i| (variance * inverse[(i, i)]).max(0.0).sqrt())
                .collect(),
        )
    }
}

/// Minimise `|residual(x)|^2` from `x`, in place. `residual` fills its output, whose length
/// is `residuals` every call.
pub fn levenberg(
    x: &mut DVector<f64>,
    residuals: usize,
    max_iterations: usize,
    mut residual: impl FnMut(&DVector<f64>, &mut DVector<f64>),
) -> Fit {
    let n = x.len();
    let mut r = DVector::zeros(residuals);
    let mut trial = DVector::zeros(residuals);
    let mut jacobian = DMatrix::zeros(residuals, n);
    residual(x, &mut r);
    let mut cost = 0.5 * r.norm_squared();
    let mut damping = 1e-3;
    let mut normal = DMatrix::zeros(n, n);
    let mut iterations = 0;
    for _ in 0..max_iterations {
        iterations += 1;
        for j in 0..n {
            let step = 1e-6 * x[j].abs().max(1e-2);
            let kept = x[j];
            x[j] = kept + step;
            residual(x, &mut trial);
            x[j] = kept;
            for i in 0..residuals {
                jacobian[(i, j)] = (trial[i] - r[i]) / step;
            }
        }
        normal = jacobian.transpose() * &jacobian;
        let gradient = jacobian.transpose() * &r;
        if gradient.amax() < 1e-12 {
            break;
        }
        let mut improved = false;
        for _ in 0..12 {
            let mut damped = normal.clone();
            for i in 0..n {
                damped[(i, i)] += damping * normal[(i, i)].max(1e-12);
            }
            let Some(step) = damped.cholesky().map(|c| c.solve(&(-&gradient))) else {
                damping *= 10.0;
                continue;
            };
            let candidate = &*x + &step;
            residual(&candidate, &mut trial);
            let next = 0.5 * trial.norm_squared();
            if next.is_finite() && next < cost {
                let gain = cost - next;
                *x = candidate;
                std::mem::swap(&mut r, &mut trial);
                cost = next;
                damping = (damping * 0.3).max(1e-12);
                improved = gain > 1e-12 * (1.0 + cost) && step.amax() > 1e-12;
                break;
            }
            damping *= 10.0;
        }
        if !improved {
            break;
        }
    }
    Fit {
        cost,
        iterations,
        normal,
        residuals,
    }
}

/// The soft-L1 robust residual: as `r` near zero, growing as `sqrt(2|r|)` far out, so one
/// bad sighting cannot own the fit (scipy's `soft_l1`).
#[must_use]
pub fn soft_l1(r: f64) -> f64 {
    (2.0 * ((1.0 + r * r).sqrt() - 1.0)).sqrt().copysign(r)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_line_is_recovered_with_its_uncertainty() {
        let xs: Vec<f64> = (0..20).map(f64::from).collect();
        let ys: Vec<f64> = xs
            .iter()
            .enumerate()
            .map(|(i, x)| 2.0 * x - 3.0 + if i % 2 == 0 { 0.01 } else { -0.01 })
            .collect();
        let mut x = DVector::from_vec(vec![0.0, 0.0]);
        let fit = levenberg(&mut x, xs.len(), 50, |p, out| {
            for (i, (x, y)) in xs.iter().zip(&ys).enumerate() {
                out[i] = p[0] * x + p[1] - y;
            }
        });
        assert!(
            (x[0] - 2.0).abs() < 1e-3 && (x[1] + 3.0).abs() < 1e-2,
            "{x}"
        );
        let deviations = fit.deviations().expect("observable");
        assert!(deviations[0] < 1e-3 && deviations[1] < 1e-2);
    }

    #[test]
    fn soft_l1_is_the_residual_near_zero_and_grows_slower_far_out() {
        assert!((soft_l1(1e-3) - 1e-3).abs() < 1e-8);
        assert!(soft_l1(100.0) < 15.0 && soft_l1(-100.0) > -15.0);
    }
}
