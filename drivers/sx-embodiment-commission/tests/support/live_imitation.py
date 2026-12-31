"""Run with SX_LI_ASSIGNMENT=/path/to/assignment python3 live_imitation.py RELEASE_DIR."""

import json
import os
import socket
import subprocess
import sys
import tempfile
import time
from pathlib import Path

release = Path(sys.argv[1]).resolve()
sys.path.insert(0, str(release))
import allisa_native_pb2 as wire  # noqa: E402

assignment = Path(os.environ["SX_LI_ASSIGNMENT"]).resolve()
joints = json.loads((release / "policy-profile.json").read_text())["joint_names"]
with (
    tempfile.TemporaryDirectory() as root,
    socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as actor,
):
    actor.bind(f"{root}/actor")
    actor.settimeout(5)
    # Keep stdin open without issuing a terminal command.
    with subprocess.Popen(
        [
            "cargo",
            "test",
            "--locked",
            "--features",
            "live-imitation",
            "--bin",
            "sx-live-imitation",
            "--",
            "--ignored",
            "--exact",
            "tests::disarmed_actor_handshake",
            "--nocapture",
        ],
        cwd=Path(__file__).resolve().parents[2],
        env=dict(os.environ, SX_LI_ASSIGNMENT=str(assignment), SX_LI_SOCKET_DIR=root),
        stdin=subprocess.PIPE,
    ) as test:
        controller = f"{root}/controller"
        while not Path(controller).exists():
            if test.poll() is not None:
                raise RuntimeError("Controller did not start")
            time.sleep(0.01)
        actor.connect(controller)
        actor.send(wire.Response(intent=wire.OBSERVE).SerializeToString())
        obs = wire.Observation.FromString(actor.recv(4096))
        actor.send(wire.Response(intent=wire.STOP, tick=obs.tick).SerializeToString())
        assert test.wait(timeout=5) == 0
        assert obs.state == wire.DISARMED and obs.tick == 1 and obs.measured_ns > 0
        assert list(obs.joints) == joints
        assert len(obs.position) == len(obs.velocity) == 16
