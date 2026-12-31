//! `Dynamics` against `MuJoCo`'s `mj_inverse` on the static upper body, design and calibrated
//! (`fixtures/dynamics-parity.json`, minted by `tools/mint_dynamics_parity.py`), and a tick
//! that allocates nothing.

use serde_json::Value;
use sx_embodiment_drivers::{
    BAM_KIND, Dynamics, DynamicsCalibration, DynamicsError, JointFriction, Tree,
};

const URDF: &str =
    include_str!("../../../assets/sentient_static_upper_body/sentient_static_upper_body.urdf");

fn fixture() -> Value {
    serde_json::from_str(include_str!("fixtures/dynamics-parity.json")).expect("fixture")
}

fn vector(value: &Value) -> Vec<f64> {
    value
        .as_array()
        .expect("array")
        .iter()
        .map(|v| v.as_f64().expect("number"))
        .collect()
}

fn gravity(fixture: &Value) -> [f64; 3] {
    let g = vector(&fixture["gravity"]);
    [g[0], g[1], g[2]]
}

#[test]
fn inverse_dynamics_is_mujocos_within_a_micro_newton_metre() {
    let fixture = fixture();
    let tree = Tree::parse(URDF).expect("tree");
    let axes: Vec<&str> = tree.joints().iter().map(|a| a.name.as_str()).collect();
    let expected_axes: Vec<String> = fixture["axes"]
        .as_array()
        .expect("axes")
        .iter()
        .map(|a| a.as_str().expect("name").to_owned())
        .collect();
    assert_eq!(axes, expected_axes);
    let design = Dynamics::new(tree.clone(), gravity(&fixture));
    let record = fixture["calibration"].to_string();
    let calibration = DynamicsCalibration::parse(&record).expect("calibration");
    let calibrated = Dynamics::of(URDF, gravity(&fixture))
        .expect("dynamics")
        .calibrated(&calibration)
        .expect("calibrated");
    let mut worst: f64 = 0.0;
    for sample in fixture["samples"].as_array().expect("samples") {
        let (q, qd, qdd) = (
            vector(&sample["position"]),
            vector(&sample["velocity"]),
            vector(&sample["acceleration"]),
        );
        for (dynamics, key) in [(&design, "design"), (&calibrated, "calibrated")] {
            let torque = dynamics.inverse(&q, &qd, &qdd).expect("torque");
            for (got, want) in torque.iter().zip(vector(&sample[key])) {
                worst = worst.max((got - want).abs());
            }
        }
    }
    assert!(worst < 1e-6, "worst disagreement {worst} N·m");
}

#[test]
fn a_tick_through_scratch_allocates_nothing() {
    let fixture = fixture();
    let dynamics = Dynamics::new(Tree::parse(URDF).expect("tree"), gravity(&fixture));
    let sample = &fixture["samples"][0];
    let (q, qd, qdd) = (
        vector(&sample["position"]),
        vector(&sample["velocity"]),
        vector(&sample["acceleration"]),
    );
    let mut scratch = dynamics.scratch();
    let mut torque = vec![0.0; q.len()];
    let mut held = vec![0.0; q.len()];
    let counted = allocation_counter::measure(|| {
        for _ in 0..100 {
            dynamics
                .inverse_into(&q, &qd, &qdd, &mut scratch, &mut torque)
                .expect("torque");
            dynamics
                .gravity_torque_into(&q, &mut scratch, &mut held)
                .expect("gravity");
        }
    });
    assert_eq!(counted.count_total, 0);
    assert!(torque.iter().all(|t| t.is_finite()));
}

#[test]
fn a_calibration_for_another_description_is_refused() {
    let fixture = fixture();
    let calibration =
        DynamicsCalibration::parse(&fixture["calibration"].to_string()).expect("calibration");
    let dynamics = Dynamics::of(URDF, gravity(&fixture)).expect("dynamics");
    assert!(dynamics.clone().calibrated(&calibration).is_ok());
    let mut elsewhere = calibration.clone();
    elsewhere.description_sha256 = "0".repeat(64);
    assert!(dynamics.calibrated(&elsewhere).is_err());
    // A tree read without its bytes takes no calibration.
    let bare = Dynamics::new(Tree::parse(URDF).expect("tree"), gravity(&fixture));
    assert!(bare.calibrated(&calibration).is_err());
    let mut document = fixture["calibration"].clone();
    document["links"][0]["mass"] = Value::from(-1.0);
    assert!(DynamicsCalibration::parse(&document.to_string()).is_err());
    let mut document = fixture["calibration"].clone();
    document["extra"] = Value::from(1);
    assert!(DynamicsCalibration::parse(&document.to_string()).is_err());
}

/// Median and worst time of one steady-state call on the static upper body (25 axes, 36 links),
/// printed with `--nocapture`; bounded loosely so a debug build passes.
#[test]
fn a_tick_is_bounded_in_time() {
    let fixture = fixture();
    let dynamics = Dynamics::new(Tree::parse(URDF).expect("tree"), gravity(&fixture));
    let sample = &fixture["samples"][1];
    let (q, qd, qdd) = (
        vector(&sample["position"]),
        vector(&sample["velocity"]),
        vector(&sample["acceleration"]),
    );
    let mut scratch = dynamics.scratch();
    let mut torque = vec![0.0; q.len()];
    let mut times: Vec<std::time::Duration> = Vec::with_capacity(2000);
    for _ in 0..2000 {
        let start = std::time::Instant::now();
        dynamics
            .inverse_into(&q, &qd, &qdd, &mut scratch, &mut torque)
            .expect("torque");
        times.push(start.elapsed());
    }
    times.sort();
    let (median, worst) = (times[times.len() / 2], times[times.len() - 1]);
    eprintln!("inverse_into over 2000 calls: median {median:?}, worst {worst:?}");
    // The work is fixed by the tree; the bound is loose so a debug build on a busy host passes.
    assert!(median < std::time::Duration::from_millis(5));
}

/// The fixture's calibration with every joint entry naming its friction's kind, as Python
/// writes it. The fixture itself holds the flat entry stored before.
fn named(flat: &Value) -> Value {
    let mut document = flat.clone();
    for entry in document["joints"].as_array_mut().expect("joints") {
        let mut terms = entry.as_object().expect("entry").clone();
        let joint = terms.remove("joint").expect("joint");
        let armature = terms.remove("armature").expect("armature");
        let deadband = terms.remove("velocity_deadband");
        *entry = serde_json::json!({
            "joint": joint,
            "armature": armature,
            "friction": {"kind": BAM_KIND, "parameters": terms},
        });
        if let Some(deadband) = deadband {
            entry["velocity_deadband"] = deadband;
        }
    }
    document
}

#[test]
fn a_flat_joint_entry_and_a_named_one_are_the_same_torque_to_the_bit() {
    let fixture = fixture();
    let mut flat = fixture["calibration"].clone();
    // Every M5 term on, so each one is carried across.
    let joints = flat["joints"].as_array_mut().expect("joints");
    for (i, entry) in (0_u32..).zip(joints) {
        let scale = 1.0 + 0.1 * f64::from(i);
        for (name, value) in [
            ("stribeck", 0.11),
            ("stribeck_velocity", 0.07),
            ("stribeck_exponent", 1.3),
            ("load_motor", 0.013),
            ("load_external", 0.017),
            ("load_motor_stribeck", 0.019),
            ("load_external_stribeck", 0.023),
            ("velocity_deadband", 0.003),
        ] {
            entry[name] = Value::from(value * scale);
        }
    }
    let of = |document: &Value| {
        let calibration = DynamicsCalibration::parse(&document.to_string()).expect("calibration");
        Dynamics::of(URDF, gravity(&fixture))
            .expect("dynamics")
            .calibrated(&calibration)
            .expect("calibrated")
    };
    let (before, after) = (of(&flat), of(&named(&flat)));
    for sample in fixture["samples"].as_array().expect("samples") {
        let (q, qd, qdd) = (
            vector(&sample["position"]),
            vector(&sample["velocity"]),
            vector(&sample["acceleration"]),
        );
        let bits = |dynamics: &Dynamics| -> Vec<u64> {
            let torque = dynamics.inverse(&q, &qd, &qdd).expect("torque");
            torque.into_iter().map(f64::to_bits).collect()
        };
        assert_eq!(bits(&before), bits(&after));
    }
}

#[test]
fn friction_this_driver_cannot_evaluate_is_refused_at_load() {
    let flat = fixture()["calibration"].clone();
    let mut document = named(&flat);
    let joint = document["joints"][0]["joint"]
        .as_str()
        .expect("joint")
        .to_owned();
    document["joints"][0]["friction"] =
        serde_json::json!({"kind": "lugre", "parameters": {"sigma0": 1.0}});
    assert_eq!(
        DynamicsCalibration::parse(&document.to_string()).expect_err("unknown"),
        DynamicsError::UnknownFriction {
            joint,
            kind: "lugre".to_owned()
        }
    );
    let refused = |edit: &dyn Fn(&mut Value)| {
        let mut document = named(&flat);
        edit(&mut document["joints"][0]);
        DynamicsCalibration::parse(&document.to_string()).expect_err("refused")
    };
    let document = |error: DynamicsError| matches!(error, DynamicsError::Document(_));
    // A term the kind does not have, a term it requires, a flat term beside a named friction.
    assert!(document(refused(&|entry| {
        entry["friction"]["parameters"]["gain"] = Value::from(1.0);
    })));
    assert!(document(refused(&|entry| {
        entry["friction"]["parameters"] = serde_json::json!({"viscous": 0.1});
    })));
    assert!(document(refused(
        &|entry| entry["coulomb"] = Value::from(0.1)
    )));
    // M6 fades with speed, so it needs the Stribeck curve.
    assert!(matches!(
        refused(&|entry| {
            entry["friction"]["parameters"] =
                serde_json::json!({"coulomb": 0.1, "viscous": 0.0, "load_motor_quadratic": 0.01});
        }),
        DynamicsError::Unphysical(_)
    ));
}

#[test]
fn a_key_written_twice_is_refused_wherever_a_joint_writes_it() {
    let flat = fixture()["calibration"].clone();
    let twice = |document: &Value, before: &str, key: &str, value: &str| {
        let text = document.to_string();
        assert!(DynamicsCalibration::parse(&text).is_ok());
        // Ahead of the object's own, so keeping the last would hide it.
        let repeated = text.replacen(before, &format!("{before}\"{key}\":{value},"), 1);
        assert_ne!(repeated, text);
        let refused = DynamicsCalibration::parse(&repeated).expect_err("refused");
        assert!(
            matches!(&refused, DynamicsError::Document(why)
                if why.contains(&format!("duplicate field `{key}`"))),
            "{refused}"
        );
    };
    let named = named(&flat);
    let friction = r#"{"kind":"bam","parameters":{"coulomb":9.0,"viscous":9.0}}"#;
    twice(&flat, r#""joints":[{"#, "coulomb", "9.0");
    twice(&flat, r#""joints":[{"#, "armature", "9.0");
    twice(&named, r#""joints":[{"#, "armature", "9.0");
    twice(&named, r#""joints":[{"#, "friction", friction);
    twice(&named, r#""friction":{"#, "kind", r#""lugre""#);
    twice(&named, r#""parameters":{"#, "coulomb", "9.0");
}

/// One BAM parameter file (`sx_embodiments/bam-identified.json`) as this crate's friction: a
/// load key without a side is both sides', and a key the model lacks is zero.
fn bam_friction(file: &Value) -> JointFriction {
    let term = |key: &str| file.get(key).map_or(0.0, |v| v.as_f64().expect("number"));
    let side = |own: &str, both: &str| term(if file.get(own).is_some() { own } else { both });
    JointFriction {
        coulomb: term("friction_base"),
        viscous: term("friction_viscous"),
        armature: term("armature"),
        stribeck: term("friction_stribeck"),
        stribeck_velocity: term("dtheta_stribeck"),
        stribeck_exponent: term("alpha"),
        load_motor: side("load_friction_motor", "load_friction_base"),
        load_external: side("load_friction_external", "load_friction_base"),
        load_motor_stribeck: side("load_friction_motor_stribeck", "load_friction_stribeck"),
        load_external_stribeck: side("load_friction_external_stribeck", "load_friction_stribeck"),
        load_motor_quadratic: term("load_friction_motor_quad"),
        load_external_quadratic: term("load_friction_external_quad"),
        velocity_deadband: 0.0,
    }
}

/// Every motor BAM ships, M1 to M6, against what BAM's own `Model.compute_frictions` returns
/// (`fixtures/bam-parity.json`, minted by `tools/mint_bam_parity.py`).
#[test]
fn joint_friction_is_bam_s_for_every_motor_it_ships() {
    let shipped: Value =
        serde_json::from_str(include_str!("../../../sx_embodiments/bam-identified.json"))
            .expect("files");
    let fixture: Value =
        serde_json::from_str(include_str!("fixtures/bam-parity.json")).expect("fixture");
    assert_eq!(fixture["commit"], shipped["commit"]);
    let grid: Vec<Vec<f64>> = fixture["grid"]
        .as_array()
        .expect("grid")
        .iter()
        .map(vector)
        .collect();
    let cases = fixture["cases"].as_object().expect("cases");
    assert_eq!(cases.len(), 78);
    for (name, case) in cases {
        let friction = bam_friction(&shipped["files"][name]);
        let damping = case["damping"].as_f64().expect("damping");
        assert_eq!(friction.viscous.to_bits(), damping.to_bits(), "{name}");
        let budgets = vector(&case["budget"]);
        assert_eq!(budgets.len(), grid.len());
        for (point, want) in grid.iter().zip(budgets) {
            let got = friction.budget(point[2], point[0], point[1]);
            assert!(
                (got - want).abs() < 1e-12,
                "{name} {point:?}: {got} != {want}"
            );
        }
    }
}

/// The evaluator takes any positive exponent; a calibration is read only with one of at least
/// 1, which two of BAM's files are below. `check_dynamics_set` refuses to assign such a fit.
#[test]
fn a_stribeck_exponent_below_one_is_refused_at_load() {
    let shipped: Value =
        serde_json::from_str(include_str!("../../../sx_embodiments/bam-identified.json"))
            .expect("files");
    let flat = fixture()["calibration"].clone();
    let mut refused = Vec::new();
    for (name, file) in shipped["files"].as_object().expect("files") {
        let friction = bam_friction(file);
        let mut document = named(&flat);
        document["joints"][0]["friction"]["parameters"] = serde_json::json!({
            "coulomb": friction.coulomb,
            "viscous": friction.viscous,
            "stribeck": friction.stribeck,
            "stribeck_velocity": friction.stribeck_velocity,
            "stribeck_exponent": friction.stribeck_exponent,
            "load_motor": friction.load_motor,
            "load_external": friction.load_external,
            "load_motor_stribeck": friction.load_motor_stribeck,
            "load_external_stribeck": friction.load_external_stribeck,
            "load_motor_quadratic": friction.load_motor_quadratic,
            "load_external_quadratic": friction.load_external_quadratic,
        });
        match DynamicsCalibration::parse(&document.to_string()) {
            Ok(_) => {}
            Err(DynamicsError::Unphysical(_)) => refused.push(name.as_str()),
            Err(other) => panic!("{name}: {other}"),
        }
    }
    refused.sort_unstable();
    assert_eq!(refused, ["mx64/m6.json", "xl320/m5.json"]);
}

/// M6's budgets as `sx_embodiments.friction.BamFriction` gives them: drive over load, load over
/// drive, and together, where the quadratic terms are off.
#[test]
fn the_quadratic_load_terms_are_the_python_model_s() {
    let m6 = JointFriction {
        coulomb: 0.7,
        viscous: 0.3,
        stribeck: 0.4,
        stribeck_velocity: 0.08,
        stribeck_exponent: 1.6,
        load_motor: 0.06,
        load_external: 0.09,
        load_motor_stribeck: 0.15,
        load_external_stribeck: 0.02,
        load_motor_quadratic: 0.004,
        load_external_quadratic: 0.007,
        ..JointFriction::default()
    };
    let m5 = JointFriction {
        load_motor_quadratic: 0.0,
        load_external_quadratic: 0.0,
        ..m6
    };
    for (motor, external, budget, quadratic) in [
        (-9.0, 4.0, 2.812_032_065_010_609_6, 0.069_900_922_389_901_42),
        (4.0, -9.0, 2.526_399_530_830_689_2, 0.039_943_384_222_801_19),
        (4.0, 9.0, 1.781_774_610_354_634_4, 0.0),
    ] {
        let got = m6.budget(0.05, motor, external);
        assert!((got - budget).abs() < 1e-12, "{got} != {budget}");
        assert!((got - m5.budget(0.05, motor, external) - quadratic).abs() < 1e-12);
    }
}

/// BAM-family friction (`fixtures/friction-parity.json`, every term on) is the Python model's,
/// which fits it and drives the simulator's motors.
#[test]
fn joint_friction_is_the_fitted_and_simulated_model() {
    let fixture: Value =
        serde_json::from_str(include_str!("fixtures/friction-parity.json")).expect("fixture");
    let stiction = fixture["stiction_velocity"].as_f64().expect("stiction");
    for case in fixture["cases"].as_array().expect("cases") {
        let friction: sx_embodiment_drivers::JointFriction =
            serde_json::from_value(case["friction"].clone()).expect("friction");
        let (speed, acceleration, motor, external, torque) = (
            vector(&case["speed"]),
            vector(&case["acceleration"]),
            vector(&case["motor"]),
            vector(&case["external"]),
            vector(&case["torque"]),
        );
        for i in 0..speed.len() {
            let got = friction.torque(speed[i], acceleration[i], motor[i], external[i], stiction);
            assert!((got - torque[i]).abs() < 1e-12, "{got} != {}", torque[i]);
        }
    }
}
