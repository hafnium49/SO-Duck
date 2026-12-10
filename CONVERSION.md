# Converting an existing Duck into the SO-Duck

This is the conversion guide of DESIGN 7.9: what comes off an Open Duck Mini v2, what moves into its body, what stays, and how to go back. It expands [BUILD_PLAN.md](BUILD_PLAN.md) section 7, the owner's step ([OWNER_TASKS.md](OWNER_TASKS.md#4-convert-the-body)).

**No Duck has been converted yet.** Every place and length here comes from the model and the spikes it names. Where the body itself decides, this guide says so.

## Before starting

- **The record.** Every row of [BRINGUP.md](BRINGUP.md)'s table "Before the conversion" passes (BUILD_PLAN section 2, the owner's sitting: [OWNER_TASKS.md](OWNER_TASKS.md#1-one-sitting-with-the-duck-as-it-is)):
  - the SD card copied;
  - `~/duck_config.json` and the IMU's calibration file copied;
  - the capture and the bus probe run;
  - the BNO055 reporting no system error;
  - the legs' calibration registers read, which the way back relies on;
  - the Duck weighed, and its walk recorded.
- **The program.** The SO-Duck's program passes its tests against the simulated bus (BUILD_PLAN section 1). Once the head is off, the Duck no longer walks on its old program.
- **The battery** is disconnected for the whole conversion.
- **To hand:**
  - stand-offs and screws to hold the Pi's expansion board down;
  - the independent stop of decision 9 with its lead;
  - cable ties;
  - labels for every plug.

## What comes off

| Part | IDs | Afterwards |
| --- | --- | --- |
| The head, with its servos | 31 to 33 | Kept whole, so the conversion can be undone. The arm's seventh servo is a new one (decision 6). One of the four servos freed here, 30 to 33, is the fallback for it. |
| The neck servo, its two horns and the neck parts | 30 | Kept with the head. Its four screws are reused only if they are thread-forming M2 × 10. |
| The antennas and their two 9 g servos | — | Retired (decision 5), kept with the head. |
| The eyes, the projector and the speaker | — | Into the body (decision 5). |
| The Raspberry Pi with its expansion board, and the 5 V regulator | — | Into the body. |
| The cables that ran up the neck | — | Replaced by cables for the body, or rerouted: the USB cable to the servo board (15 cm now), the IMU's four wires, the foot switches' wires and the regulator's feed. The originals are kept uncut and labelled, with the head. |

Weigh the head and the neck once they are off. The model counts 0.582 kg for the head that the arm and mount replace, and 0.683 kg for the arm and mount.

## Steps

1. **Label and photograph** every plug before it comes out: which port, which chain, which way round.
   - Photograph the inside of the body, and read three labels to the builder: the cells, the protection board and the regulator, with their current ratings. The builder checks them against [WIRING.md](WIRING.md)'s budget while you go on. Only if one is short does the builder name a part to fit before step 7.
   - If the front of the body is not free for the arm's cable once the shell is off (step 3), the cable takes the rear gap instead ([cable spike](spikes/cables/REPORT.md)).
2. **The legs out, each with its hip yaw servo first.** This is the reverse of upstream's "Assemble the hips"; note how each leg went in. The neck servo's two rear screws are reached only this way. In the model, each hip yaw servo's case stands 0.7 to 2.3 mm from the socket wall on those screws' axes ([mount spike](spikes/mount_access/REPORT.md)).
3. **The shell off.** The neck servo's front screws need it off, or lifted by at least 11.5 mm.
4. **The head and the neck off.** Take out the neck servo and the neck parts, as `hollow/BUILD.md` step 1 says.
5. **The Pi and the parts kept into the body.**
   - The provisional place is the pocket behind the hips: 32 × 67 × 12 mm, centred at x −78 mm in the trunk frame ([WIRING.md](WIRING.md)). Up to 90 g there loses no stored posture; spread further back, 60 g already costs one.
   - Try the Pi with its expansion board in the pocket before anything is fixed. Only if it does not fit, send a photograph: the builder gives another place from step 1's photographs ([OWNER_TASKS.md](OWNER_TASKS.md#only-if-something-is-found)).
   - Hold the expansion board down with stand-offs and screws, never by its header alone: it once worked 5 mm loose and cut off the IMU.
   - The regulator feeds the Pi and the kept parts. Its rating is the label read at step 1 (WIRING.md).
6. **The cables in the body.** Measure each along its new route with 20 mm of slack at each end, and fit a new cable of that length. Never cut an original: the way back needs it. The IMU stays where it is in the body; only its wires change.
7. **The independent stop.** Fit it in the servos' supply, where it cuts every servo and nothing else depends on it (decision 9, WIRING.md).
8. **The mount, only in the fallback.**
   - Normally the arm is built and tested on the bench first (stage 2), and the mount goes on afterwards, with the battery disconnected (BUILD_PLAN section 8). The legs then come out once more for it, since its rear screws need the hip yaw servos out. All four screws are driven with the shell lifted 12 mm in place, the arm through it (`hollow/BUILD.md` steps 1 and 3; [mount spike](spikes/mount_access/REPORT.md), checked on 2026-12-09).
   - The fallback applies if the shell cannot lift 12 mm in place with the mount through it. Which order is used is settled in CAD by the builder, so that nobody has to look at the shell ([BUILD_PLAN.md](BUILD_PLAN.md) section 4, [OWNER_TASKS.md](OWNER_TASKS.md#taken-off-on-2026-12-10)). In the fallback the mount's holder wall is trimmed by 1.3 mm, and the mount goes into the neck socket now, while the legs are still out. The arm is later built on it, on the robot.
9. **The legs back in**, as noted in step 2, and the shell back on.
10. **Bring-up begins.** Nothing is powered during the conversion. The first power is stage 1 of [BRINGUP.md](BRINGUP.md): the Pi alone, the robot on its stand. Its IMU rows check the BNO055 after the move.

## What stays

- **The legs:** their ten servos (IDs 10 to 14 and 20 to 24), their chains and the servo board.
- **Power:** the battery, its protection board and the power switch.
- **Sensors:** the IMU, in its place, with its calibration file, and the foot switches.
- **The body:** the trunk and the shell.
- **The configuration:** `~/duck_config.json`, extended for the arm.
- **The seller's program on the Pi:** left as it is. The SO-Duck's program is installed beside it, and only the automatic start of the old one is switched off.

## What is added

- **The arm:**
  - the mount in the neck socket;
  - the arm's seven servos, IDs 40 to 46 ([hollow/BUILD.md](hollow/BUILD.md));
  - the arm's own lead from the servo board (WIRING.md).
- **The parking pad,** glued to the roof.
- **The independent stop.**
- **The SO-Duck's program**, a fork of upstream's runtime (decision 7).

## Going back

- **The hardware, in reverse.**
  - The mount and the arm come off.
  - The head and the neck servo go back with their own IDs, 30 to 33, which the arm never used.
  - The Pi and the kept parts go back into the head with their original cables, as the photographs and labels of step 1 show.
  - If a head servo became the arm's seventh, it is set back to its old ID first.
- **The program.** The robot program's install steps have the way back to the seller's program: its automatic start switched on again, and the SO-Duck's program left idle. The SD card copy from section 2 is the last resort.
- **The legs' calibration** is unchanged by the conversion, unless section 2 found none and calibrated them.

## Not settled yet

- **The Pi's final place** and the cable lengths in the body: tried and measured at steps 5 and 6.
- **Shell or mount first:** the builder is settling this in CAD: the mount's holder wall trimmed by 1.3 mm, so that the mount goes on first, with the legs out once and no look at the shell (BUILD_PLAN section 4).
- **The ratings:** the stop is bought for the worst case; the cells', protection board's and regulator's are the labels read at step 1 (WIRING.md).
