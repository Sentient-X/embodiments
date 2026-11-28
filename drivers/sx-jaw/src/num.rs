//! The solver's transcendental functions, the same bits on every machine.
//!
//! `f64::exp`, `ln`, `acos`, `sin_cos`, `atan` and `tan` call the platform's C library
//! (Apple's libm on a Mac, glibc in the Library's image, bionic on the Quest). Each rounds its
//! last bit its own way, and the solver's thresholds and its smoother turn one bit into a
//! different marker accepted, a different reference fitted and a different spool. These are
//! musl's routines ported to Rust (the `libm` crate, without its per-architecture paths):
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
        const PLATFORM: [&str; 20] = [
            ".exp(",
            ".exp2(",
            ".exp_m1(",
            ".ln(",
            ".ln_1p(",
            ".log(",
            ".log2(",
            ".log10(",
            ".sin(",
            ".cos(",
            ".tan(",
            ".sin_cos(",
            ".asin(",
            ".acos(",
            ".atan(",
            ".atan2(",
            ".powi(",
            ".powf(",
            ".hypot(",
            ".cbrt(",
        ];
        let source = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src");
        let mut found = Vec::new();
        for entry in std::fs::read_dir(&source).expect("src") {
            let path = entry.expect("entry").path();
            if path.extension().is_none_or(|e| e != "rs") || path.ends_with("num.rs") {
                continue;
            }
            let text = std::fs::read_to_string(&path).expect("source");
            for (number, line) in text.lines().enumerate() {
                let code = line.split("//").next().unwrap_or_default();
                if let Some(call) = PLATFORM.iter().find(|call| code.contains(**call)) {
                    found.push(format!("{}:{}: {call}", path.display(), number + 1));
                }
            }
        }
        assert!(
            found.is_empty(),
            "call these through sx_jaw::num: {found:#?}"
        );
    }
}
