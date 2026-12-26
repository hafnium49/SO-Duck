# Stop and recovery review

Simulated devices and [fall model](REPORT.md) at SO-Duck `47a00f3` with the gamepad fixes here. Physical Engineering `7df7a41` traced the model and fault inputs. No SO-Duck has been built.

| Fault | Expected response | Result |
| --- | --- | --- |
| ID 22, 42 or 46 silent during park or unpark | Stop the path immediately even with more commands queued. | All six simulated cases held one set of goals for 14 cycles. Missing IDs were logged. Only 22 prevented the leg observation. |
| IMU absent, zero or nonfinite | Stop the same motions and prevent walking on bad IMU data. | All six motion cases held. The separate walk check paused the policy. The watch also detects frozen samples. |
| Gamepad disconnected or sample older than 0.3 s | Hold, reject stale input and require fresh centred A. | A delayed release previously cleared the loss. The corrected controller discarded it and rejected unpark. Fresh centred press and release restored the link. A stale held B did nothing. |
| Loss in Park | Keep explicit terminal shutdown available on the pad. | Previously ignored after link loss. Both link cases now halted with all 17 simulated torque enables off. With missing feedback the test verifies only responding servos. |
| Fall after standing | Latch the hold, suppress policy output and cap all seven arm limits at 150 of 1000 without raising a lower setting. | At 30° the simulated controller continued. At 50° it latched. Jaw settings 500 and 100 became 150 and 100. Returning upright and requesting start did not restart motion. A simulated power cycle restored servo limits. |

Run `python -m pytest robot/tests -q` and `python spikes/falls/falls.py` from the repository root. The latter writes the [results](falls.json). The 64-case MuJoCo run of this review matched the JSON saved then, for the 75.1 g comparison mount; the file was written again on 2026-12-25 with the parts as printed now ([figures](REPORT.md)). The 35° trigger and torque settings match the program. With the lowered limits the six arm axes of that review still reached 5.52 times stall torque in default contacts and 9.65 times stall with stiffer contacts. The gripper limit is applied, but these peaks exclude its gears.

The controller checks establish software responses only. A silent servo may ignore the hold. Physical response time, radio behaviour, actual torque, gear survival and the independent stop remain unverified under [bring-up](../../BRINGUP.md). The walking policy and stop circuit are unchanged.
