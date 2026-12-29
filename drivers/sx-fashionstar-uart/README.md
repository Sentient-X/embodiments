# sx-fashionstar-uart

FashionStar UART servos read only, translated from `fashionstar-uart-sdk` 1.3.12 (MIT, see
`LICENSE-THIRD-PARTY`), and the StarArm102-LD leader built of them, ported from the bench
recorder's `StarArmLeader` (`fleet/human-demonstrations/station_demonstrations/drivers/
stararm102.py` in sx).

Consumer: the sx station's leader-follower bench session, which maps each read to a follower
target. Not yet qualified on hardware; sx's `robot-bench` bring-up is.

| Item | Path |
|---|---|
| Packets | `protocol::sync_monitor_request`, `protocol::Packets` (resynchronising stream parser), `protocol::Monitor`. The monitor query is the only request this crate can build: no position, damping, unlock, zero-reset or origin write exists here |
| Leader | `StarArmLeader::new(port, clock, StarArmCalibration, maximum_read_s)` over any `SerialPort` at 1 Mbaud; `read()` returns a `LeaderSample` (seven calibrated radians and the host span of the exchange) only when all seven servos answered for themselves within the budget |
| Simulation | `sim::leader(degrees)` (feature `sim`) |

Each read clears unread input first, so an answer from an earlier exchange is never taken (the
recorder quarantined the SDK's cached angles for the same reason). A servo's no-reading sentinel
counts as no answer. With `EncoderTurns::StartupModelRange` each encoder's whole-turn offset is
the one turn that puts it in its joint's range, chosen from the first complete read and never
recomputed; two fitting turns refuse. A coordinate past its range by more than its margin
refuses; inside the margin it is bounded onto the range.

One departure: a servo still silent when the budget runs out is named (`MissingReply`); the
recorder waited the SDK's own 0.1 s and then reported the read late. Both refuse the read.
