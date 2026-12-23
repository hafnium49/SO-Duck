# Wiring and power

The wiring document of [DESIGN.md](DESIGN.md) 7.3 and BUILD_PLAN section 4 ("Power" and "The Pi's place"): the diagram with the independent stop, stage 2's supply, the current and 5 V budgets, the voltage drop to the arm, the battery thresholds, the Pi's place and the purchase list. No SO-Duck has been built.

Each figure is marked as one of:
- **computed**, from the model, with its script in [spikes/electrical](spikes/electrical);
- **assumed**, from a datasheet or upstream's parts list, until a measurement in bring-up confirms it. Nothing is read off a label ([OWNER_TASKS.md](OWNER_TASKS.md#taken-off-on-2026-12-10));
- **measured**, in bring-up, with the stage named.

Where BUILD_PLAN section 0 leaves a decision open, its recommended option is used and marked *(decision n)*.

## Parts

As upstream's parts list gives them (DESIGN section 5). Their ratings are not read: bring-up measures whether each carries its load (below).

| Part | Count | Role |
| --- | --- | --- |
| 18650 Li-ion cell | 2, in series (2S, 7.4 V nominal, 8.4 V full) | Battery. Its continuous rating is not read: stage 3's recording shows whether it holds the load. |
| 2S protection board, USB-C charger, power switch | 1 each | Cuts the battery off on over-current and under-voltage. Its ratings are not read: a trip at stage 3 or 4 would show it short. |
| 5 V regulator | 1 | Feeds the Pi and the kept expression parts. Its rating is not read: stage 1's voltage shows whether it holds. |
| Waveshare bus servo adapter (A) | 1 | USB to the servo bus; passes the battery to the servos. |
| STS3215, 7.4 V, 1/345 | 10 legs + 7 arm | The four head servos come off (DESIGN 7.3). |
| Raspberry Pi Zero 2 W with the seller's expansion board | 1 | Moves from the head into the body (below). |
| BNO055 IMU, two foot switches | 1, 2 | Stay where they are. |
| Independent stop *(decision 9)* | 1 | New: a push button on a lead in the servos' supply ([below](#the-independent-stop)). |
| Speaker with its amplifier *(decision 5)* | as fitted | Into the body, beside the Pi ([below](#the-speaker-the-eyes-and-the-projector)). |
| Eyes, projector and antennas | as fitted | Stay in the head, unplugged. |

## Diagram

```mermaid
flowchart LR
  BAT["2 x 18650 in series<br/>7.4 V nominal"] --> PROT["2S protection board<br/>+ power switch"]
  PROT --> STOP["Independent stop<br/>push button on a lead"]
  PROT --> REG["5 V regulator"]
  STOP --> SB["Servo board<br/>(bus servo adapter A)"]
  REG --> PI["Pi Zero 2 W<br/>+ expansion board"]
  REG --> EXP["Speaker<br/>amplifier"]
  PI -- "USB (data)" --> SB
  PI -- "I2C" --> IMU["BNO055"]
  PI -- "GPIO" --> FS["Foot switches"]
  SB -- "lead" --> L["Left leg<br/>20 to 24"]
  SB -- "lead" --> R["Right leg<br/>10 to 14"]
  SB -- "own lead (recommended)" --> ARM["Arm<br/>40 to 46"]
```

- **The independent stop** sits between the protection board and the servo board, so it cuts all seventeen servos and nothing else. The Pi stays powered and records why everything went limp.
- **One bus, 17 servos, 1 Mbaud**, return delay 0 on every servo ([spikes/bus_timing](spikes/bus_timing/REPORT.md)).
  - IDs: legs 10 to 14 and 20 to 24 as now, arm 40 to 46 from the trunk outward.
  - The head's IDs, 30 to 33, must no longer answer.
- **The arm on its own lead from the servo board.**
  - If the arm plugs into the end of a leg's chain, the arm's current also crosses that leg's five hops, and the drop at the gripper servo is two to three times larger (voltage drop, below).
  - The board has two ports, and each leg has one. So the arm's lead joins one leg's at the board ([the arm's lead](#the-arms-lead)). It does not matter which.
  - Electrically it is still one bus, so nobody needs to find out which chain is on which port.

## Converted bus map

This is the planned harness at SO-Duck `a093e25`, reviewed with Physical Engineering `7df7a41`. The diagram above gives the power paths. The servo supply goes through the stop to the adapter. The Pi and expression circuits remain on the regulator branch. USB carries bus data. The existing adapter and a separate arm lead suffice in the plan. Actual routing, voltage drop and isolation await [bring-up](BRINGUP.md).

Rows follow the stored posture order, then the jaw. The policy inserts the four head targets between the legs in software. Their old IDs 30 through 33 are absent on this bus. The [work order](docs/PHYSICAL_ENGINEERING_BUILD_WORK_ORDER.md#acceptance-tests-on-the-simulated-bus) links the upstream leg table at `c1876c5`. The [assembly table](hollow/BUILD.md#assembly) assigns the arm IDs and calls forearm pitch the elbow.

| Branch | ID | Joint |
| --- | --- | --- |
| Left leg | 20 | `left_hip_yaw` |
| Left leg | 21 | `left_hip_roll` |
| Left leg | 22 | `left_hip_pitch` |
| Left leg | 23 | `left_knee` |
| Left leg | 24 | `left_ankle` |
| Right leg | 10 | `right_hip_yaw` |
| Right leg | 11 | `right_hip_roll` |
| Right leg | 12 | `right_hip_pitch` |
| Right leg | 13 | `right_knee` |
| Right leg | 14 | `right_ankle` |
| Arm | 40 | `shoulder_yaw` |
| Arm | 41 | `shoulder_pitch` |
| Arm | 42 | `forearm_pitch` |
| Arm | 43 | `forearm_roll` |
| Arm | 44 | `wrist_flex` |
| Arm | 45 | `wrist_roll` |
| Arm | 46 | `gripper` |

[HWI](robot/soduck/hwi.py) commands sign × model angle + offset in radians. For both legs the sign is +1 in software. Leg zeros come from the existing `joints_offset` or `joints_offsets` calibration. Stage 3 reads and files them before the return delay is written, and checks them before the arm moves. For every arm row including the jaw, +1 and zero are provisional [simulation defaults](robot/soduck/config.py). Stage 2 measures `arm_signs` and `arm_offsets` for each, separately from the servos' register settings. There are no measured values here.

Run `python -m pytest robot/tests/test_wiring.py -q` for simulated writes, independent reads, a deliberate 42/43 swap and three missing replies. With `SODUCK_UPSTREAM_RUNTIME` pointing to the pinned checkout it also compares the upstream assignments.

## Power for stage 2

At stage 2 and in the arm's preparation the arm runs from the follower arm's own servo board, and the Duck's servos have no power.

- **The arm's supply: 7.5 V, 6 A DC**, MEAN WELL GST60A07-P1J, into the board's barrel jack (5.5 × 2.1 mm, centre positive).
  - **Not the 5 V supply** that the [SO-101's documents](https://github.com/TheRobotStudio/SO-ARM100) name for the 7.4 V arm. The program stops the arm below 6.6 V, on purpose: that is the battery's second threshold, and the arm has to pass stage 2 at a voltage it will really have. At 7.5 V the predicted stop figures, which are worked out at 6.6 and 7.4 V, hold as they are.
  - **Not a 12 V one either:** the commands refuse more than 8.8 V, and the servos themselves let go above 9.0 V.
  - **6 A is enough.** The arm's largest motor current with 100 g and the gripper squeezing is 4.4 A, and what it draws from the supply is less ([below](#current-at-the-battery)).
- **The Pi's supply: the Duck's own battery and regulator, as always.** The independent stop's lead is unplugged from the Duck, which leaves the Duck's servo board without power. The follower board's USB cable goes into the Pi in place of the Duck's.
- **The stop is the same push button.** Its lead unplugs from the Duck and plugs into the short adapter that sits between the 7.5 V supply and the follower's board.

[`robot/tests/test_armprep.py`](robot/tests/test_armprep.py) runs the stage at 7.5 V and at 6.6 V on the simulated bus, and refuses it at 5 V and at 12 V. Nothing has been powered.

## The independent stop

**What it is.** A 40 A circuit breaker with a push button: Mechanical Products series 17, 175-S0-040-2R. Pushing the button opens it, and it stays open until its lever is set again by hand. It is a DC part (48 V), made to break 3,000 A at 14 V, which covers whatever the two cells can give in a short. It also opens by itself above its 40 A. It is screwed to an offcut of the stand's timber as a handle, the button up.

| Part of the path | Rated | Against 18.7 A |
| --- | --- | --- |
| The breaker | 40 A | 2.1 times |
| Silicone wire, 12 AWG (3.3 mm²), 1.5 m each way | about 33 A continuous in free air | 1.8 times |
| XT60 plug | 30 A continuous, 60 A for a short time | 1.6 times |
| WAGO 221-612 lever connector | 41 A | 2.2 times |

The whole loop drops an estimated 0.15 to 0.25 V at the 14.9 A budget, from the wire's 5.2 mΩ a metre and typical contacts. It comes off the servos' voltage, not the Pi's.

**How it goes in without cutting an original wire.** The stop is a loop in the + wire alone. The two poles of one XT60 are the loop's two ends, "from the battery" and "to the servos".

1. The battery is disconnected.
2. At the Duck's servo board, the original + wire comes out of the screw terminal and goes into one side of a WAGO 221-612. If the feed ends in a barrel plug instead, the plug goes into a jack with screw terminals (SparkFun PRT-10288), and wires run on from there.
3. One wire of an XT60 pigtail goes into the other side of that connector. Its other wire goes into the board's + terminal, where the original was. The − wire is not touched.
4. The pigtail leaves the body at the roof opening beside the arm's lead, with a cable tie as strain relief 30 mm inside.
5. The stop's own lead has the matching XT60. Unplugged, or pushed, it cuts all seventeen servos and nothing else.

Going back is the original wire back in its terminal.

**For stage 2,** a second pigtail of the same kind sits between a barrel jack (PRT-10288) and a barrel plug (PRT-10287): + from the jack to one pole, the other pole to the plug's +, and − straight across. The stop plugs in there.

**It is tested before it is trusted:** stage 3 starts by pushing it, and all seventeen servos must stop answering ([BRINGUP.md](BRINGUP.md#stage-3-the-whole-robot-on-its-stand)).

## The arm's lead

The arm's current must not cross a leg's chain ([below](#voltage-drop-to-the-arm)), and the board has only two ports, one for each leg. So one leg and the arm share a port through a three-way joint right at the board. It is made from two of the 40 cm servo cables on the purchase list. No original is cut.

1. Cut one 40 cm cable 10 cm from an end. The short piece goes to the board's port, the 30 cm piece to the shoulder yaw servo.
2. Cut the other to the length of that leg's own cable from the board, and use it in that cable's place. The original is kept with the head.
3. Join the three + wires in one WAGO 221-413, the three − in a second, the three signal wires in a third. The wire is 26 AWG, a little thinner than the connector takes, so strip 22 mm and fold it in half first. Pull at each wire.
4. The colours at both ends of these cables are the same: check + against + on the plugs before the power comes on.

The joint is tied to the servo board's bracket with a cable tie. [Stage 3](BRINGUP.md#stage-3-the-whole-robot-on-its-stand) measures the drop along the lead with the arm at its heaviest posture.

## The speaker, the eyes and the projector

**The speaker and its amplifier** go into the body beside the Pi, on an adhesive pad, with their own wires as they are: the amplifier's five wires to the Pi's expansion board are the ones that reached it in the head, and now they are nearer. The sound comes out at the roof opening. Nothing is lengthened and nothing printed.

**The eyes and the projector stay in the head, unplugged.** In a closed body their light would need a hole in the shell, and each needs a holder. Both places come out equal for the robot's work, since nothing reads them. Leaving them saves unscrewing three parts and refitting them, and 15 to 20 g near the balance limit is not added. In the program the projector's button then does nothing, and says nothing. They can come back with a holder of their own, which would be a fourth printed part ([OWNER_TASKS.md](OWNER_TASKS.md#only-if-something-is-found)).

## Current at the battery

The servos run straight from the battery through the servo board, so their current is the battery's.

| Load | Current | Source |
| --- | --- | --- |
| Arm holding its heaviest covered posture (target 66), motor current | 2.21 A empty, 3.19 A with 100 g | **Computed:** [`arm_current.py`](spikes/electrical/arm_current.py) ([output](spikes/electrical/arm_current.txt)), static gravity torque / Kt; Kt 8 kg·cm/A at 7.4 V (STS3215 specification) |
| The same, median over the 85 covered postures | 0.95 A empty, 1.21 A with 100 g | Computed |
| Shoulder pitch alone, at its worst | 1.09 A empty, 1.47 A with 100 g | Computed |
| The pickup, every frame | at most 1.07 A empty, 1.28 A with 100 g | Computed |
| Gripper squeezing at its torque limit (Torque_Limit 500 of 1000) | up to 1.25 A | Half the 2.5 A stall current (specification) |
| Arm moving at the program's 30°/s | up to 0.9 A more | No-load 150 mA a servo at 52 rpm (specification), six servos. At these speeds the dynamic torque is 2.4 % of the shoulder's limit (robot/README.md). |
| Legs walking | **I_walk: 8.6 A, estimated in simulation** (99th percentile 15.8 A, largest 17.4 A) | **Computed:** [`walk_current.py`](spikes/electrical/walk_current.py) ([output](spikes/electrical/walk_current.txt)). The official walking policy drives upstream's model with the SO-Duck's trunk and its arm held in the carry posture, for 20 s at each of upstream's commands. The ten leg servos' torques, less the damping that stands for back-EMF, are divided by the specification's Kt, as for the arm above. The figure is the mean of the worst command, turning at 1.0 rad/s. The stock Duck's worst is 7.9 A for its ten leg servos. Through the measured motor model (BAM, kt 1.28 N m/A) the same walk takes 5.3 A of motor current and 2.0 A from the supply, so 8.6 A is an upper bound. The policy was not trained for this body: forward, the SO-Duck drifts 1.6 m sideways in 20 s. Stages 3 to 5 measure I_walk with Present_Current (address 69, 6.5 mA a count). Before the conversion the walking program holds the bus, so it cannot be read then. |
| Legs standing | **I_stand: 2.5 A, estimated in simulation** | The same way, standing with no command (0.2 A from the supply through the motor model); measured from stage 3 on |
| 5 V regulator input | up to 0.6 A | About 3 W at 5 V for the Pi and the expression parts, through a regulator of at least 70 % from 7.4 V. *Assumed*. The regulator's own current is not measured: stage 1 reads its voltage under load. |

**These servo figures are motor currents.** At standstill they are an upper bound on what the battery gives. The servo's H-bridge drives the motor at a duty d, and the supply carries d times the motor current. Holding still needs d = I·R/V, so the supply gives I²·R/V:
- 0.58 A for the heaviest posture empty, and 1.09 A with 100 g (R 2.5 Ω);
- this assumes sign-magnitude drive, which is not confirmed for this servo.

The budget keeps the bound.

**The budget DESIGN 7.3 asks for:** the legs walking, plus the arm at its heaviest stored posture with 100 g, squeezing and moving:

  I_walk × 1.05 + 3.19 A + 1.25 A + 0.9 A + 0.6 A (5 V) = **I_walk × 1.05 + 5.9 A**, which is **14.9 A** with the simulated 8.6 A.

The 5 % was an allowance for the SO-Duck's extra 2.9 % of mass (2.168 kg against 2.107 kg) before the walking model gave the torques. The simulated I_walk already has that mass in it, so the 5 % is now margin.

This never happens all at once. In Walk the arm holds a carry posture with the jaw open *(decision 3)*, and in Arm the legs stand. It is the figure to rate against, with 25 % margin:

- **The protection board's and the cells' continuous rating: at least 1.25 × (I_walk × 1.05 + 5.9 A), which is 18.7 A with the simulated I_walk.**
- **The independent stop's rating:** 40 A DC ([the part](#the-independent-stop)), chosen for the worst case so that nothing is read first. It must carry 1.25 × (I_walk × 1.05 + 5.3 A), the servos' share without the 5 V, which 40 A covers for any I_walk below 25 A; the simulated 8.6 A needs 17.9 A. It must also break the protection board's trip current. A board for two 18650 cells is sized for those cells, whose continuous ratings stay below 40 A (*assumed*: the highest-rated 18650 cells are rated about 35 A), so this is not read either.

The board's and the cells' ratings are not read, and I_walk is the simulated estimate above until stage 3 measures it. Stage 3 records the current and the bus voltage with the arm moving and the robot on its stand: a trip, or a sag past the thresholds below on a full pack, shows one of them short ([OWNER_TASKS.md](OWNER_TASKS.md#only-if-something-is-found)). The fix is a 2S board, or cells, of the next rating with the same connections. A trip only cuts power: it drops the arm wherever it is, as the independent stop does (DESIGN section 8), and at stage 3 the robot is on its stand.

## Voltage drop to the arm

Each hop between servos is one three-wire cable with a plug at each end. Its power path is two wires and four contacts, R = 2·r_wire·L + 4·r_contact, and each hop carries the current of every servo beyond it.
- The arm's hop lengths come from the [cable spike](spikes/cables/REPORT.md).
- The other lengths and every resistance are assumed, so the drop is given over a range of them ([`voltage_drop.py`](spikes/electrical/voltage_drop.py), [output](spikes/electrical/voltage_drop.txt)).
- The arm is at target 66 with 100 g, and the gripper is squeezing.

| Feed | Supply current, holding still (1.6 A) | Motor current, the bound (4.4 A) |
| --- | --- | --- |
| Through the left leg's chain (five hops of 150 mm, then 300 mm to the yaw servo) | 0.67 to 1.76 V | 1.84 to 4.79 V |
| On its own lead from the servo board (300 mm to the yaw servo) | 0.31 to 0.79 V | 0.83 to 2.12 V |

The ranges span 24 and 26 AWG wire and 5 to 20 mΩ a contact. Torque falls in proportion to the voltage, so 0.74 V is 10 %. The leg servos' own current on the leg hops comes on top.

### Recording under load

Both runners with `--record FILE` extend the position read from 8 to 15 bytes (addresses 56–70) once per 50 Hz cycle. Each JSON line has the monotonic time `t` in seconds, `voltage_by_id` in V, `current_raw` in register counts and `missing` IDs. Silent devices are absent from both maps. The battery watch still uses the median `voltage`. An unrecorded run keeps the original read. A current estimate uses 0.0065 A per count, subject to verification. A leg total needs all ten IDs 10–14 and 20–24. Motor current cannot establish battery current on its own.

The board has no voltage channel in this driver. The [stage 3 comparison](OWNER_TASKS.md#5-bring-up) pairs the independent board meter and ID 46 over the same steady hold. The drop is board volts minus gripper volts. Missing readings or a missing reference leave this check open. The servo median cannot replace the board meter.

At 1 Mbaud the extra 119 response bytes for 17 devices cost 1.19 ms on the wire. The [timing model](spikes/bus_timing/model.py) with its default assumptions gives 8.98 ms at minimum return delay and 17.31 ms at factory delay. The latter exceeds the 15 ms criterion. The [stage 3 probe](BRINGUP.md#stage-3-the-whole-robot-on-its-stand) times the longer read and policy inference with a modelled write. Its result is distinct from the actual controller cycle with watches and writes.

**So the arm gets its own lead**, and stage 3 measures the drop: the gripper servo's voltage register against an independent meter at the board, with the arm holding target 66 with 100 g. If the drop exceeds 0.5 V even then, the arm's own lead is made heavier: shorter, 24 AWG, crimped rather than plugged at the board.

## The 5 V budget

| Load | Current at 5 V |
| --- | --- |
| Pi Zero 2 W, busy, Wi-Fi on | up to 0.6 A, *assumed*; its recommended supply is 2.5 A |
| Speaker amplifier *(decision 5)* | *assumed* to fit; stage 1 reads the voltage with it connected |
| BNO055, foot switches | under 0.02 A |

The regulator's rating is not read. It feeds the same Pi as now, less the antennas', the eyes' and the projector's load, so its load does not rise. The Pi's under-voltage flag shows nothing here: [no Pi of the Zero range has the circuit](https://github.com/raspberrypi/documentation/blob/master/documentation/asciidoc/computers/raspberry-pi/power-supplies.adoc). Stage 1 passes if the Pi's 5 V stays at or above 4.75 V under load, read on a voltmeter.

## Battery thresholds

The program reads the bus voltage once a second, as the median of the seventeen servos' voltage registers (0.1 V a count), so one bad reading does not trip it ([robot/soduck/watches.py](robot/soduck/watches.py)). The reading is taken under load and after the cables' drop, so it is lower than the cells' resting voltage.

| Threshold | Per cell | At the bus (2S) | What the program does |
| --- | --- | --- | --- |
| First | 3.5 V | 7.0 V | Says so; starts no new reach |
| Second | 3.3 V | 6.6 V | In Arm: back to the hub, then park. In Walk: warns; the operator stops and parks (Y held). |

**Reason.**
- Li-ion cells give most of their charge above 3.5 V and fall quickly below 3.3 V under load.
- The protection board cuts off lower, typically 2.5 to 3.0 V a cell (*assumed*; the second threshold is above the highest of these, so the board's figure is not needed), and a cut drops the arm. The second threshold leaves time to park: about 10 s, the longest park path at the motion limits.
- The recordings of stages 3 and 4 show how far the bus sags under load. If it sags below 7.0 V on a full pack, the first threshold moves down by that sag.

## The Pi's place

The model has no Pi. It went with the head, whose 0.582 kg the arm and mount replace. The Pi, its expansion board, the regulator and the kept expression parts therefore go into the body. The heavier they are, the more their place matters to balance.

- **Provisional place.** The pocket that [`pi_space.py`](spikes/ready-to-build/pi_space.py) found in the modelled shell. It is 32 × 67 × 12 mm, centred at x −78 mm, in the trunk frame, behind the hips. A 65 × 30 mm board fits flat.
  - The Duck's own boards and cells are not in that model, and the pocket is 12 mm tall.
  - Whether the Pi with the expansion board on its header fits there, and where the servo board and the IMU actually sit, is tried at the conversion's step 5 with the body open. Only if it does not fit does the builder give another place ([OWNER_TASKS.md](OWNER_TASKS.md#only-if-something-is-found)).
- **Weight there.** [`pi_place.py`](spikes/electrical/pi_place.py) ([output](spikes/electrical/pi_place.txt)) checks a point mass at the pocket and at slab centres along the body. This sensitivity study covers 91 targets and 81 pickup frames without the extra cables.
  - At the pocket centre (−78, 1, −11) mm, the planned 61 g leaves 5.063 mm at target 75. With 90 g this falls to 4.696 mm, below the 5 mm requirement.
  - Further back at x −105 mm, 60 g loses target 75. At x −135 mm even 30 g loses it. The [installation check](spikes/mount_access/INSTALLATION.md) assumes the pocket centre.
  - **Exported paths.** The [support simulations](spikes/handoff/REPORT.md) pass with all 61 g of electronics at the pocket and with either or both of the regulator and lighting group forward. The optional front centres are (22, 31, −11) mm for the regulator and (22, −31, −11) mm for the lights. Each point is at least 12.88 mm from the nearest model mesh surface on the sampled outbound paths. Board dimensions, clearance to unmodelled equipment, fastening and cable reach remain unknown ([conversion gate](OWNER_TASKS.md#4-convert-the-body)).
- **Cables in the body.** The USB cable to the servo board (15 cm now), the IMU's four wires, the foot switches' wires and the regulator's feed all ran up the neck. Step 6 of the conversion keeps the originals uncut, with slack tied. Reach to the optional front locations has not been verified.
- **Hold-down.** The expansion board once worked 5 mm loose and cut off the IMU (DESIGN section 5). It is held down with stand-offs and screws, never by its header alone.

## Purchase list

Everything the build needs that is not on the Duck, on the follower arm or in the print job. **It is one list in five orders,** because no shop has all of it. Prices, stock and codes were read on the shops' own pages between October and 2026-12-23. They will have moved, so an item is bought by its specification when its code is gone. *Not confirmed* marks what a shop's page did not say.

**DigiKey Japan** (ships free above ¥6,000)

| Item | Count | Part number, or what it must be |
| --- | --- | --- |
| The arm's supply for stage 2 | 1 | MEAN WELL GST60A07-P1J: 7.5 V, 6 A, plug 5.5 × 2.1 mm, centre + |
| The independent stop *(decision 9)* | 1 | Mechanical Products 175-S0-040-2R: 40 A, 48 V DC, surface mount, push to trip, manual reset. About $26. Shipping to Japan *not confirmed*. Otherwise the 50 A 175-P0-050-2R, or any DC breaker of 40 to 50 A for 12 V or more that opens by a push button and stays open |
| Lever connectors for the thick wire | 6 | WAGO 221-612 (0.5 to 6 mm², 41 A) |
| Lever connectors for the servo wire | 4 | WAGO 221-413 (three wires, 0.14 to 4 mm²) |
| Barrel jack, and barrel plug, with screw terminals | 1 each, and 1 jack to spare | SparkFun PRT-10288 (jack) and PRT-10287 (plug), both 5.5 × 2.1 mm. Akizuki has the same as 108849 and 108847 |

**MonotaRO** (ships free above ¥3,500)

| Item | Count | Order code, or what it must be |
| --- | --- | --- |
| Power cord for that supply | 1 | 01410908 or 72054947: Japanese plug to IEC C13, with earth |
| Silicone wire, 12 AWG, a red and black pair | 3 m | 61453300 |
| XT60 pigtails, 12 AWG | 1 of one sex for the stop, 2 of the other | 68820188 and 68820179 |
| Ring terminals for the breaker | 1 pack | 57555759: for 5.5 mm², M6 |
| Wire, 18 AWG, red and black, for stage 2's adapter | 0.5 m each | Any stranded hook-up wire of 0.75 to 1.0 mm² |
| Screws for the three parts: 4 × M2 × 10 thread-forming, 10 × M2 × 6, 12 × M3 × 6 | 1 pack of each | 41718047, 41718022 and 49279413 (two packs of 10). [Assembly breakdown](hollow/BUILD.md#screws-for-the-three-printed-parts). M3 heads at most 5.4 mm wide. Stock joints and horn centre screws are separate |
| Stand-offs for the Pi's expansion board | 4 | 11115475: M2.5 × 5 mm, with M2.5 screws |
| Thread-locker, removable, that its maker states is safe on plastics | 1 | Vibra-Tite VC-3, or Loctite 425. Every screw into a servo or a horn, none into the printed parts ([MAINTENANCE.md](MAINTENANCE.md)) |
| Glue for the parking pad | 1 | 01476642: gel superglue, for PLA |
| Cable ties, 100 × 2.5 mm | 1 pack | 57789245 |
| Weight, 100 g, with a hook or an eye | 1 | 02989926. Hung in the gripper at stage 3 |
| Cord, 5 mm, for the tether, and for that weight one strand of it | 1 roll | 88627262 |
| Hook-and-loop tape with strong adhesive, 25 mm, hooks and loops | 0.5 m | 06364106 |
| Board for the stand, 360 × 300 × 12 mm | 1 | 05089493: MDF cut to size |
| Timber 2×2, 910 mm; timber 2×4, 910 mm | 1 each | 68436725; 75456703 (cut to length). [Cut list](spikes/stand/REPORT.md#to-make-it); a home centre sells both and makes the eight cuts |
| Wood screws and rubber feet for the stand | 1 pack of each | 54701107, 54701003, 05516813; 35844882 |

**Akizuki**

| Item | Count | Order code, or what it must be |
| --- | --- | --- |
| STS3215, 7.4 V, 1/345 *(decision 6)* | 1 | 116312 (STS3215-C001). The arm's seventh servo, forearm roll, with its horn. One of the four freed head servos is the same kind and is the fallback; using it makes the conversion harder to undo |
| Voltmeter, unless one is at hand | 1 | 101287, a multimeter. The Pi's 5 V at stage 1 and the servo board at stage 3 |
| Test leads that hold by themselves | 1 pair | Leads with small clips, for 4 mm sockets: both readings are taken with the hands free |
| Heatsink for the Pi | 1 | 131489 |

**ArmDojo** (ships to Japan from $14.99)

| Item | Count | What it must be |
| --- | --- | --- |
| Servo cables, 3-pin 5264, as the SO-101's, 26 AWG | 6, and 2 spares; and 2 of 40 cm | [Its mixed pack](https://armdojo.com/products/feetech-servo-cable-set-3-pin-5264), about $20: four each of 15, 20 and 40 cm. The [cable spike](spikes/cables/REPORT.md) asks for at least 140, 160, 150, 150, 80 and 120 mm from the trunk outward: 15 cm for all but the second, which takes 20 cm. The four of 15 cm are filled up from the follower arm, whose servos came with 15 cm ones. The two of 40 cm make [the arm's lead](#the-arms-lead), 300 mm to the yaw servo |

At about 5 g a metre and 0.4 g a plug, those six weigh 9.6 g, what the [model](spikes/cables/cables.txt) has. The last two hops are 0.3 g heavier than there and the first three lighter, which moves the balance by less than 0.1 mm by hand calculation. Longer cables than these do not go in.

**A printer that takes A3** (a convenience store does)

| Item | Count | What it must be |
| --- | --- | --- |
| [`print_a3.pdf`](spikes/stand/print_a3.pdf), both pages | 1 | A3, one side, 100 %, no fit to page. Page 1 is the floor template of stages 4 to 6, page 2 the stand's sheet. Both 100 mm bars are measured before use |

**Anywhere:** a wooden cube with 20 mm sides, for the pickup at stage 6. Craft shops sell them by the bag.

The spares that are worth keeping are in [MAINTENANCE.md](MAINTENANCE.md#spares-worth-keeping), and are not needed to start. Nothing is bought until the [roadmap's gate](ROADMAP.md#gates) opens. What to do about a supply that turns out short is in [OWNER_TASKS.md](OWNER_TASKS.md#only-if-something-is-found).

## What the first records settle

- **Stage 1:** whether the regulator holds the Pi (its 5 V under load).
- **The records of stages 3 to 5:** I_walk and I_stand, the bus voltage's sag under load, and so whether the protection board and the cells hold it.
- **The conversion's step 5:** the Pi's place.

Each changes a figure above, and nothing else.
