//! The solver's transcendental functions, the same bits on every machine.
//!
//! `f64::exp`, `ln`, `acos`, `sin_cos`, `atan` and `tan` call the platform's C library
//! (Apple's libm on a Mac, glibc in the Library's image, bionic on the Quest). Each rounds its
//! last bit its own way, and the solver's thresholds and its smoother turn one bit into a
//! different marker accepted, a different reference fitted and a different spool. These are
//! musl's routines ported to Rust (the `libm` crate; where a dependency turns on its `arch` feature it swaps in only
//! the hardware's correctly rounded `sqrt`, `fma` and `rint`, the same bits):
//! they use only IEEE `+ - * /` and `sqrt`, which every machine rounds alike, and Rust never
//! contracts a multiply and an add into one FMA. `powi` is the compiler's, unspecified across
//! platforms: [`powi`] multiplies in a fixed order instead.
//!
//! Nothing in this crate calls a float method outside this file
//! (`tests::no_platform_float_function_is_called`).

/// e to the `x`.
pub fn exp(x: f64) -> f64 {
    libm::exp(x)
}

/// The natural logarithm of `x`.
pub fn ln(x: f64) -> f64 {
    libm::log(x)
}

/// The arc cosine of `x`, radians.
pub fn acos(x: f64) -> f64 {
    libm::acos(x)
}

/// The arc tangent of `x`, radians.
pub fn atan(x: f64) -> f64 {
    libm::atan(x)
}

/// The tangent of `x` radians.
pub fn tan(x: f64) -> f64 {
    libm::tan(x)
}

/// The sine of `x` radians.
pub fn sin(x: f64) -> f64 {
    libm::sin(x)
}

/// The sine and cosine of `x` radians.
pub fn sin_cos(x: f64) -> (f64, f64) {
    libm::sincos(x)
}

/// `x` to the power `n` (at least 1), multiplied left to right: `x * x * ... * x`.
pub fn powi(x: f64, n: u32) -> f64 {
    let mut out = x;
    for _ in 1..n {
        out *= x;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The bits each function gives, written down once on an arm64 Mac; the Library's amd64
    /// image and the Quest must give the very same.
    #[test]
    // 2.718_281_828 is a probe input near e whose output bits are pinned below, not e itself;
    // changing it would discard the bits recorded across machines.
    #[allow(clippy::approx_constant)]
    fn every_machine_reads_the_same_bits() {
        let cases: [(&str, f64, u64); 9] = [
            ("exp", -0.734_582_195_301, exp(-0.734_582_195_301).to_bits()),
            ("ln", 3.172_093_582_614, ln(3.172_093_582_614).to_bits()),
            ("acos", 0.412_903_771_25, acos(0.412_903_771_25).to_bits()),
            ("atan", 0.915_203_448, atan(0.915_203_448).to_bits()),
            ("tan", 0.701_334_9, tan(0.701_334_9).to_bits()),
            ("sin", 1.234_567_890_123, sin(1.234_567_890_123).to_bits()),
            (
                "sin_cos.0",
                2.718_281_828,
                sin_cos(2.718_281_828).0.to_bits(),
            ),
            (
                "sin_cos.1",
                2.718_281_828,
                sin_cos(2.718_281_828).1.to_bits(),
            ),
            ("powi", 1.000_000_1, powi(1.000_000_1, 4).to_bits()),
        ];
        let expected: [u64; 9] = [
            0x3fde_b380_2020_223f,
            0x3ff2_7863_8adc_4a81,
            0x3ff2_528f_6e10_10d6,
            0x3fe7_b783_8514_84c6,
            0x3feb_06bd_bc54_1536,
            0x3fee_354b_7e89_c6fd,
            0x3fda_4a3d_9c94_3d19,
            0xbfed_2cec_9a3b_5568,
            0x3ff0_0000_6b5f_cb7a,
        ];
        let wrong: Vec<String> = cases
            .iter()
            .zip(expected)
            .filter(|((_, _, got), want)| got != want)
            .map(|((name, x, got), want)| format!("{name}({x}) = {got:#018x}, want {want:#018x}"))
            .collect();
        assert!(wrong.is_empty(), "{wrong:#?}");
    }

    #[test]
    fn powi_is_repeated_multiplication() {
        let x = 0.3_f64;
        assert_eq!(powi(x, 1).to_bits(), x.to_bits());
        assert_eq!(powi(x, 2).to_bits(), (x * x).to_bits());
        assert_eq!(powi(x, 3).to_bits(), (x * x * x).to_bits());
        assert_eq!(powi(x, 4).to_bits(), (x * x * x * x).to_bits());
    }

    /// Every float function the solver calls goes through this file: one platform call left in
    /// (`.exp()`, `.powi(2)`, ...) is a spool that differs between the Quest and the Library.
    #[test]
    fn no_platform_float_function_is_called() {
        // Each of these is the platform C library's (or the compiler's) on some target; a
        // call as a method (`x.atan2(y)`) or by path (`f64::atan2(x, y)`) is found alike, in
        // every source file below `src/` (refute 2026-11-29). `sqrt`, `abs`, `mul_add` and
        // the like are IEEE-exact and stay.
        const PLATFORM: [&str; 30] = [
            "exp", "exp2", "exp10", "exp_m1", "ln", "ln_1p", "log", "log2", "log10", "sin", "cos",
            "tan", "sin_cos", "asin", "acos", "atan", "atan2", "sinh", "cosh", "tanh", "asinh",
            "acosh", "atanh", "powi", "powf", "hypot", "cbrt", "gamma", "ln_gamma", "erf",
        ];
        let calls: Vec<String> = PLATFORM
            .iter()
            .flat_map(|name| [format!(".{name}("), format!("::{name}(")])
            .collect();
        let mut stack = vec![std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src")];
        let mut found = Vec::new();
        let mut scanned = 0;
        while let Some(dir) = stack.pop() {
            for entry in std::fs::read_dir(&dir).expect("src") {
                let path = entry.expect("entry").path();
                if path.is_dir() {
                    stack.push(path);
                    continue;
                }
                if path.extension().is_none_or(|e| e != "rs") || path.ends_with("src/num.rs") {
                    continue;
                }
                scanned += 1;
                let text = std::fs::read_to_string(&path).expect("source");
                for (number, line) in text.lines().enumerate() {
                    let code = line.split("//").next().unwrap_or_default();
                    // `crate::num::atan(` is this file's portable routine, not a platform call.
                    let code = code.replace("crate::num::", "").replace("num::", "");
                    if let Some(call) = calls.iter().find(|call| code.contains(call.as_str())) {
                        found.push(format!("{}:{}: {call}", path.display(), number + 1));
                    }
                }
            }
        }
        assert!(scanned >= 8, "scanned {scanned} files");
        assert!(
            found.is_empty(),
            "call these through sx_jaw::num: {found:#?}"
        );
    }
}
