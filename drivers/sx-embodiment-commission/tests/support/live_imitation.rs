use super::*;
use sx_damiao_can::sim::Sim;
use sx_embodiment_bodies::{OpenError, Port, damiao_motors};

struct Bridge(Sim);
impl PortSource for Bridge {
    fn open(&mut self, _: &str) -> Result<Port, OpenError> {
        Ok(Box::new(self.0.clone()))
    }
}

#[test]
#[ignore = "Run tests/support/live_imitation.py with SX_LI_ASSIGNMENT and a learner release"]
fn disarmed_actor_handshake() -> Result<(), String> {
    let dir = PathBuf::from(std::env::var_os("SX_LI_ASSIGNMENT").unwrap());
    let root = std::env::var("SX_LI_SOCKET_DIR").unwrap();
    let exo: serde_json::Value =
        serde_json::from_str(&read(&dir.join("exooperation.json"))?).unwrap();
    let joints = exo["joints"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v.as_str().unwrap())
        .collect::<Vec<_>>()
        .join(",");
    let mut options = vec!["--check-config".to_owned()];
    for (flag, file) in [
        ("--drive", "drive.json"),
        ("--commissioning", "commissioning.json"),
        ("--body", "body.json"),
        ("--urdf", "body.urdf"),
        ("--guidance", "guidance.verified.json"),
    ] {
        options.extend([flag.into(), dir.join(file).display().to_string()]);
    }
    options.extend(
        [
            "--joints",
            &joints,
            "--exclude",
            "torso_joint",
            "--share",
            "1",
            "--speed",
            "1",
            "--out-dir",
            &root,
        ]
        .map(str::to_owned),
    );
    let args = parse(options.into_iter())?.unwrap();
    run_args(&args)?;
    let snapshot = inputs(&args)?;
    let motors = damiao_motors(&snapshot.drive, "can").unwrap();
    let bus = Sim::for_axes(&motors);
    for motor in &motors {
        let axis = &motor.axis;
        let q = f64::midpoint(axis.lower, axis.upper);
        bus.state().motors.get_mut(&axis.binding.bus_id).unwrap().q = axis.actuator_from_joint(q);
    }
    let (controller, axes) = prepare(snapshot, &args, [0, 0], &mut Bridge(bus))?;
    assert_eq!(axes.len(), 16);
    live::serve(
        controller,
        axes,
        &args.out_dir,
        &AtomicBool::new(false),
        &AtomicBool::new(false),
        false,
    )
}
