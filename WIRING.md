# Wiring and power

The wiring document of [DESIGN.md](DESIGN.md) 7.3 and BUILD_PLAN section 4 ("Power" and "The Pi's place"): the diagram with the independent stop, stage 2's supply, the current and 5 V budgets, the voltage drop to the arm, the battery thresholds, the Pi's place and the purchase list. No SO-Duck has been built.

Each figure is marked as one of:
- **computed**, from the model, with its script in [spikes/electrical](spikes/electrical);
- **assumed**, from a datasheet or upstream's parts list, until a measurement in bring-up confirms it. Nothing is read off a label but the print on the cells, from a photograph ([OWNER_TASKS.md](OWNER_TASKS.md#taken-off-on-2026-12-10));
- **measured**, in bring-up, with the stage named.

Where BUILD_PLAN section 0 leaves a decision open, its recommended option is used and marked *(decision n)*.

## Parts

As upstream's parts list gives them (DESIGN section 5). Their ratings are not read: bring-up measures whether each carries its load (below).

| Part | Count | Role |
| --- | --- | --- |
| 18650 Li-ion cell | 2, in series (2S, 7.4 V nominal, 8.4 V full) | Battery. Its continuous rating is not read: stage 3's recording shows how far it sags, and stage 5 is its first full load. The servos' datasheet ends at 7.4 V; a full pack gives them 8.4 V, as it always has in the Duck, and now in the arm too. |
| 2S protection board, USB-C charger, power switch | 1 each | Cuts the battery off on over-current and under-voltage. Its ratings are not read: a trip would show it short, at stage 5 at the latest. |
| 5 V regulator | 1 | Feeds the Pi and the kept expression parts. Its rating is not read: stage 1 loads it and sees whether it holds. |
| Waveshare bus servo adapter (A) | 1 | USB to the servo bus; passes the battery to the legs' servos. |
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
  PROT -- "+" --> STOP["Independent stop<br/>push button on a lead"]
  PROT --> REG["5 V regulator"]
  STOP -- "+" --> J["Lever connectors<br/>+ and −"]
  PROT -- "−" --> J
  J -- "− and, through a 10 A fuse, +" --> SB["Servo board<br/>(bus servo adapter A)"]
  REG --> PI["Pi Zero 2 W<br/>+ expansion board"]
  PI -- "USB (data)" --> SB
  PI -- "I2C" --> IMU["BNO055"]
  PI -- "GPIO" --> FS["Foot switches"]
  PI -- "its own five wires" --> EXP["Speaker<br/>amplifier"]
  SB -- "lead" --> L["Left leg<br/>20 to 24"]
  SB -- "lead" --> R["Right leg<br/>10 to 14"]
  J -- "own lead: − and, through a 5 A fuse, +" --> ARM["Arm<br/>40 to 46"]
  SB -- "signal only" --> ARM
```

- **The independent stop** sits between the protection board and both the servo board and the arm's lead, so it cuts all seventeen servos and nothing else. The Pi stays powered and records why everything went limp.
- **One bus, 17 servos, 1 Mbaud**, return delay 0 on every servo ([spikes/bus_timing](spikes/bus_timing/REPORT.md)).
  - IDs: legs 10 to 14 and 20 to 24 as now, arm 40 to 46 from the trunk outward.
  - The head's IDs, 30 to 33, must no longer answer.
- **The arm on its own lead,** its + and − taken after the stop and before the servo board.
  - If the arm plugs into the end of a leg's chain, the arm's current also crosses that leg's five hops, and the drop at the gripper servo is two to three times larger (voltage drop, below).
  - The board has two ports, and each leg has one. So the arm's signal wire joins one leg's at the board ([the arm's lead](#the-arms-lead)). It does not matter which.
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
  - **If all seven servos go silent and the supply's light is out,** it has switched itself off, as it does at a rise of its voltage, and stays so: support the arm, press the stop, pull the mains plug, wait a minute, plug it in again.
  - **Not the 5 V supply** that the [SO-101's documents](https://github.com/TheRobotStudio/SO-ARM100) name for the 7.4 V arm. The program stops the arm below 6.6 V, on purpose: that is the battery's second threshold, and the arm has to pass stage 2 at a voltage it will really have. At 7.5 V the predicted stop figures, which are worked out at 6.6 and 7.4 V, hold as they are.
  - **Not a 12 V one either,** whatever is printed on the servo board: some say 9 to 12.6 V there, which is meant for the 12 V kind of servo. The commands refuse more than 8.8 V, but do not count on a servo to switch itself off for its voltage.
  - **6 A is enough.** The arm's largest motor current with 100 g and the gripper squeezing is 4.4 A, and what it draws from the supply is less ([below](#current-at-the-battery)).
- **The Duck is switched off.** Stage 2's program runs on the owner's PC, and the follower board's USB cable goes there. If the arm's lead from the Duck is plugged into the shoulder yaw servo, it is unplugged there first. Then the board reaches that servo through one of the pack's 40 cm cables. That reaches only from a box about 15 cm high beside the stand. No plug inside the closed body is touched.
- **The stop is the same push button.** Its lead unplugs from the Duck and plugs into the short adapter that sits between the 7.5 V supply and the follower's board. It switches the arm's supply in the preparation and in stage 2: no other switch is needed.

[`robot/tests/test_armprep.py`](robot/tests/test_armprep.py) runs the stage at 7.5 V and at 6.6 V on the simulated bus, and refuses it at 5 V and at 12 V. Nothing has been powered.

## The independent stop

**The red button pressed = power off. The yellow lever pushed in = power on.** On these pages the first is "press the stop", the second "release the stop".

**What it is.** A 40 A circuit breaker with a push button: Blue Sea Systems 7182, of their 285 series. [Pushing its red button opens it, and it stays open until its yellow lever is pressed back in by hand](https://www.12volt.com.au/blue-sea-7185-285-series-circuit-breaker-surface-m) (a dealer's words, on the same series' 70 A one). It also opens by itself above its 40 A. [Its maker](https://www.bluesea.com/products/7182/285-Series_Circuit_Breaker_-_Surface_Mount_40A) gives it 48 V DC and **3,000 A of interrupting capacity at 48 V.** A short of the two cells is estimated at 280 A at most (8.4 V across 30 mΩ of cells and wire, *assumed*), a tenth of that. The maker warns against switching high inrush currents with it; here the lever closes onto servos that are not driven. It is screwed to an offcut of the stand's timber as a handle, the button up, with two of the 38 mm wood screws, each through an M4 washer (55 mm ones, if less than 20 mm of the shorter would go into the wood).

| Part of the path | Rated | Against 21.0 A |
| --- | --- | --- |
| The breaker | 40 A | 1.9 times |
| Silicone wire, 12 AWG (3.3 mm²), 2 m each way | about 33 A continuous in free air | 1.6 times |
| XT60 plug | 30 A continuous, 60 A for a short time | 1.4 times |
| WAGO 221-612 and 221-613 lever connectors | 41 A | 2.0 times |
| The − tail and the fuse holder's leads into the servo board, 16 AWG (1.3 mm²), at most 100 mm | about 22 A continuous in free air | The legs' part only: the arm leaves before them |
| The servo board's own terminal, and its two plugs for the legs | Not known. They carry only the legs, as before, but the legs take more now: 3.0 A on average in the worst walk against 1.6 A for the Duck as it was, 9.4 A at the most against 6.7 A ([simulated](spikes/walking/leg_load.txt)) | Stage 5 is their first full load, and asks for a hand on the body after the first walks |
| The battery's own wires, protection board and power switch | Not read. They now carry the arm too. Stage 3 loads them with about 1.1 A, walking takes 3.0 A on average and 6.6 A at its peaks (99th percentile): stage 5 is their first full load, on the tether | — |

**The arm's own wires are not in that table, for the breaker does not protect them.** They are 26 AWG, and the breaker lets 40 A pass. A cable pinched bare at the yaw servo would take some 27 to 52 A, one at the gripper only 8 to 16 A (*computed*, with 60 to 150 mΩ of cells and wire and 5 to 20 mΩ a contact *assumed*): the wire would glow beside the plastic until a hand is on the stop. So the arm's + wire has a **5 A blade fuse** of its own ([the arm's lead](#the-arms-lead)). The arm's supply current is 1.6 A at its heaviest, and at most 0.9 A more in motion. At the gripper it may take a good part of a minute to blow, and the wire is too hot to touch by then, so the stop is pressed at the first smell or smoke here too. The contacts of the servos' plugs are made for 3 A. When the fuse blows, the arm goes limp and the program says that its seven servos do not answer. **The legs' cables get a fuse too, of 10 A,** in the board's + wire. They bend at every step and are fallen on, and as thin as the arm's, which nobody has read, they would take as much: some 27 to 52 A at the first plug, 11 to 21 A at the ankle, five cables on, and the breaker would not open at that. In the simulation the legs take 3.0 A on average in the worst walk and 9.4 A at the most. [Such a fuse](https://www.mouser.com/catalog/specsheets/littelfuse_littelfuse_atof_datasheet.pdf) carries 11 A for good, and opens within 5 s at 20 A; at 13.5 A it may take ten minutes, so the stop is needed here too. When it blows, the legs go limp as at the stop, and the arm does not: it holds where it is. The servo board loses the battery too, so the program may name the legs' ten, or say that no servo answers. Either way: one hand holds the robot by its body, the other presses the stop, and the arm drops. If it blows in a walk, every cable of both legs is looked at along its whole length, and bent, before another 10 A one goes in. If none is bare and it blows a second time, no more walks: start a session, with the recording. **Never a larger one:** a 15 A fuse may carry a short at the ankle for good. The regulator's wire has been without a fuse in the Duck from the start, and stays so. It is live with the stop pressed too: it goes where no screw or edge presses on it.

The whole loop drops an estimated 0.47 to 0.58 V at the 16.8 A budget: 0.45 V in 4 m of wire and four pigtails of 0.3 m at 5.2 mΩ a metre, and the rest in the contacts, *assumed*. The budget is an upper bound, and in the measured motor model the supply gives about a quarter to a third of it. It comes off the servos' voltage, not the Pi's.

**How it goes in without cutting an original wire,** but for a barrel plug's. The stop is a loop in the + wire alone. The two poles of one XT60 are the loop's two ends, "from the battery" and "to the servos". **The robot's half has the sockets, the stop's half the pins,** because one pole of the robot's half is the battery's + while the stop is unplugged. Both of its wires are +, so the pigtail's black wire is marked with red tape, and the plug with "stop loop, not a battery". When the stop's lead is unplugged from the robot, as in stage 2, the cap goes onto the robot's half.

**For the servos' preparation only step 7 and the paragraph "For stage 2 and the preparation" are done,** with the strip lengths of step 2. Steps 1 to 6 are done in the Duck, at step 7 of the [conversion](CONVERSION.md#steps), and not before.

1. The battery is disconnected.
2. At the Duck's servo board, the original + wire comes out of the screw terminal and goes into one side of a WAGO 221-612. One wire of the XT60 pigtail goes into the other side. If *two* wires come out of that terminal, or a plug sits in the board's round jack, one of them feeds the regulator: then the spare 221-613 takes the place of the 221-612, and into it go the two original wires and that **one** wire of the pigtail. The pigtail's other wire never goes in there, or the stop would switch nothing off. The Pi has to stay on when the stop is pressed, and the [conversion](CONVERSION.md#steps) measures that at step 7 and tries it with the Pi at step 9, before the body is closed.
   Every wire into a 221-612 or 221-613 is stripped 12 to 14 mm, into a 221-413 11 mm. Pull at each one, and at each in the board's terminals: a − that slips out sends the servos' current home through the USB cable and the Pi.
3. The pigtail's other wire goes into a WAGO 221-613. From there **the legs' fuse holder, with a 10 A fuse in it,** goes into the board's + terminal, where the original was, one of its leads at each end; the third place is for the arm's lead (below). Its leads are cut to what it takes to have the connectors at the place of step 5: 50 to 100 mm in all with the board where upstream's CAD has it, the holder in it. If the holder does not find room there, keep more of its leads and tie it beside the connectors. In the board's terminals a wire is stripped 6 mm and twisted, and no strand stands out: + and − are a few millimetres apart.
4. The original − wire comes out of its terminal and goes into a second 221-613. From there a short piece of 16 AWG wire, as long as the fuse holder with its leads, goes to the board's − terminal. The third place is for the arm's lead. If *two* wires come out there, one is the regulator's: the battery's goes into the connector, the regulator's back into the board's − terminal together with the short 16 AWG piece, for the connector has no place left. The battery's is the one that comes from the protection board at the rear of the body: follow it by hand. If one of the two comes from a round plug (below), the same holds, whichever of them that is. Without its − the Pi stays dark.
5. **The connectors are tied within 40 mm fore and aft of the neck socket,** not in the Pi's pocket: loosely at first, and for good at step 9.1 of the conversion. If an original wire does not reach there, lengthen it with 16 AWG and one of the two 221-612 that are kept for it. There their weight, an estimated 45 g with the wires (and some 8 g for the legs' fuse, which came later), helps the balance, and there the walking trials had it. In the pocket the arm's stored motions would still keep the 5 mm rule, but no walk was tried with it there ([`extra_mass.py`](spikes/electrical/extra_mass.py), [output](spikes/electrical/extra_mass.txt)).
6. The pigtail leaves the body through the rear of the roof opening, behind the mount, where the gap is 14 mm: the plug goes through with its flat side to the mount; the arm's lead takes the front ([mount spike](spikes/mount_access/REPORT.md)). It is fed through when the shell is lowered. A cable tie 30 mm inside, round the pigtail and the mount's foot, is its strain relief: it goes on before the roof does, and outside it lies flat over the roof's right rear, where the tether's cord goes. *Not checked on the model:* the plug itself beside the turning arm. It is seen in the build's first hand sweep. In upstream's CAD the board lies 50 mm below that opening and 60 to 110 mm behind the socket; a bought Duck may differ. A pigtail that is too short is lengthened with the 12 AWG wire and two more 221-612.
7. The stop's own lead has the matching XT60, joined to its 2 m wires with two 221-612; a ring terminal goes on each of the breaker's two studs, one wire on each and never both on one, the ring flat on the stud's foot, washer and nut above it, the nuts firm (the maker gives 5.6 N·m, some 6 kg of pull 10 cm from the nut, and no more: the studs strip), and red tape over both studs. **A crimp, on a scrap end first:** strip as much as the ring's metal barrel is long, some 8 mm, twist it, and push it in until the copper just shows at the ring and the insulation sits inside the coloured sleeve; press it once, fully, over the barrel, in the pliers' place for 5.5 mm²; then hold the ring in pliers and pull hard at the wire. It must not move: a loose one passes every measurement here and gets hot on a walk. There are 50 in the pack, so a bad one is cut off. The pair is cut at 2 m, and the metre that is left is for the conversion. Tape both wires to the handle, three turns, 5 cm from the studs, with a little slack in between, so that a pull meets the wood and not the rings. **Both wires of this lead are +,** the black one too: red tape at both ends of it. The person behind the robot holds the lead up with the tether: of its weight, 24 g hanging from the roof's rear edge would cost 1.3 mm of balance. Unplugged, or pushed, it cuts all seventeen servos and nothing else.

If the battery's cable to the servo board ends in a barrel plug instead of bare wires, **that plug does not stay.** Such plugs are made for about 5 A. Walking's peaks alone are 6.6 A in the simulation, the arm comes on top, and once the body is closed no hand feels whether it gets warm. With the cells out, this one cable is cut, 5 cm behind the plug, the only original one that is, and the two ends on the battery's side are stripped. Before they go into any connector, find which of them is +. The cut-off plug says it: the multimeter's dial on Ω, one tip in the middle of the plug, the other on one of its two cut wires. Near 0 it is the + one, and the wire of the same colour or mark on the battery's side is + too. Now + goes into the connector of step 2, and − into that of step 4. The plug with its 5 cm is kept for the way back, and joins on with two 221-612.

Going back is the two original wires back in their terminals, or the barrel plug joined on again.

**For stage 2 and the preparation,** a second pigtail of the same kind as the robot's sits between a barrel jack (PRT-10288) and a barrel plug (PRT-10287), with 18 AWG wire, in their screw terminals stripped 6 mm and twisted, no strand out, the + at the terminal marked +: + from the jack through a 221-612 to one pole, the other pole through a second 221-612 to the plug's +, and − straight across. That takes two red pieces of 10 cm and one black of 25 cm; the rest of the black is kept for the arm's lead. Both wires of this pigtail are + too: red tape round the black one, at both ends, so that it is not taken for the −. The stop plugs in there. **Before the plug goes into the servo board for the first time, it is measured,** for a reversed one ends the servo and perhaps the board. The barrel plug lies free on the table, the stop's lead is in, the supply's plug in its jack and in the wall, and the stop released, its yellow lever in. [The multimeter](#the-multimeter) on DC volts, the red tip in the middle of the barrel plug (if it does not go in, a bit of bare wire does, held by the tip), the black one on its outside, the tips not touching each other: it shows +7.1 to +7.9 V. Then press the stop: it goes to 0. **At anything else the supply comes out of the wall first.** With a minus sign two wires have changed places, and with 0 V the stop is still off, its yellow lever not in, a wire does not sit, or a strand bridges two terminals and the supply has switched itself off: look at each joint, leave the supply out of the wall for a minute, and measure again. **If it still shows its 7.5 V with the stop pressed, pressing cuts nothing, and nothing goes on this plug:** both rings are on one stud, or two wires share a connector that belong in different ones. Each of the adapter's two connectors holds one wire of 18 AWG and one of the pigtail, each of the stop's two one of the pigtail and one of the 2 m wires. And look once that both connectors sit on the + side, with one black wire from the jack's − to the plug's − and nothing in it. **Once all of it is right, the stop stays pressed and the supply comes out of the wall.** Only then does the plug go into the board, and `prepare` says when the power comes on.

**It is tested before it is trusted:** stage 3 starts by pushing it, and all seventeen servos must stop answering ([BRINGUP.md](BRINGUP.md#stage-3-the-whole-robot-on-its-stand)).

## The multimeter

The black lead in the socket COM, the red one in the socket marked V, **never in the one marked A or 10A:** there the meter is a short circuit, and a bare cell drives tens of amperes through it. The dial on DC volts (V with a straight line), 20 if it has ranges. The two tips never touch each other. Before every use look at the dial: after a measurement on Ω it goes back to volts. It is needed at stage 2's plug (above), at the connectors before a servo hangs on them ([CONVERSION.md](CONVERSION.md#steps), step 7), and at the cells whenever they lay for long, were changed or travelled.

**A cell** is measured alone, out of the holder, on something that is not metal: red on its + end, black on the other. A sound one shows +3.0 to +4.2 V, and the two of a pair are within 0.1 V of each other. Between 2.5 and 3.0 V a cell that was in use is only empty: both go in, and are charged with you in the room. Under 2.5 V: [Charging](MAINTENANCE.md#charging). A pack with a wire instead of two cells is measured at its plug: +6.0 to +8.4 V. With a minus sign the ends are the other way round from what you thought: mark the + end now.

**A blade fuse** is pulled out of its holder with the switch off and the cells out. A sound one has a metal strip from blade to blade in its clear window, and shows near 0 on Ω between them. A blown one has the strip broken or the window black, and shows no connection. First find and mend the cause: a bare wire, or + and − exchanged. Only then put in a new fuse with the same number.

## The arm's lead

The arm's current must not cross a leg's chain ([below](#voltage-drop-to-the-arm)), nor share the few centimetres of thin wire and the one small plug at a port of the board with a leg. So its + and − come from the two lever connectors of the stop's step 3 and 4, and only its signal wire comes from the board. The board has two ports, one for each leg, so the signal is joined in there. One 40 cm servo cable of the purchase list is cut, and one of 20 or 40 cm, and no original.

1. **The arm's lead.** Cut one 40 cm cable to 30 cm. Its plug goes to the shoulder yaw servo, out through the front of the roof opening. 111 mm of it stay outside. The rest is tied loosely now, and for good at step 9.1 of the [conversion](CONVERSION.md#steps), when the hips are in and before the body is closed.
2. **Its + and −.** From the third place of the − 221-613 a 100 mm black wire of 18 AWG goes to a WAGO 221-413. From the third place of the + 221-613 the fuse holder, with the 5 A fuse in it, goes to a second WAGO 221-413, one of its two leads in each connector. The arm's lead: its − wire goes into the first 221-413, to the black wire, and its + wire into the second, to the fuse holder. On the servo itself the contacts are −, + and signal, + in the middle ([data sheet](https://akizukidenshi.com/goodsaffix/ST-3215-C044%20SEPC.pdf)), and the cables that came with the follower have them **black, red and white**. No shop says so of a new cable: before it is cut, lay it beside one of the follower's, all four plugs the same way up. Each end has to show the same order as there. If black and white have changed places at one end, it is of the crossed kind: do not use it.
3. **Its signal.** In place of one leg's cable from the board, use a cable of the pack that reaches: 20 cm, or the second one of 40 cm. Cut only its signal wire, 100 mm from the board's end. The two ends and the lead's signal wire go into a third 221-413. The original is kept with the head. Either leg will do, but if one leg's cable was plugged into the neck servo and not into the board, take that leg. The cable's other plug goes into that leg's hip yaw servo, before the bracket is set down over it.
4. The servo wire is 26 AWG, a little thinner than the connector takes, so strip 22 mm and fold it in half first. Pull at each wire.
5. The colours at both ends of these cables are the same. Look at every connector once more before the body is closed: red with red, black with black, white with white, and no bare wire outside a connector. Turned round, + and − would end all seven servos at once: this lead does not pass the servo board, which might have stopped it. So the first servo on it is the neck's old one, for half a minute, before the body is closed ([CONVERSION.md](CONVERSION.md#steps), step 9).

The connectors are tied where the stop's are (step 5 there). [Stage 3](BRINGUP.md#stage-3-the-whole-robot-on-its-stand) measures the drop along the lead as the arm lifts a weight out of its heaviest posture.

## The speaker, the eyes and the projector

**The speaker and its amplifier** go into the body beside the Pi, on a patch of the hook-and-loop tape, with their own wires as they are: the amplifier's five wires to the Pi's expansion board are the ones that reached it in the head, and now they are nearer. The sound comes out at the roof opening. Nothing is lengthened and nothing printed.

**The eyes and the projector stay in the head, unplugged.** In a closed body their light would need a hole in the shell, and each needs a holder. Both places come out equal for the robot's work, since nothing reads them. Leaving them saves unscrewing three parts and refitting them, and their weight near the balance limit is not added (the [support simulations](spikes/handoff/REPORT.md) count 5 g for the lights with their holders). In the program the projector's button then does nothing, and says nothing. They can come back with a holder of their own, which would be a fourth printed part ([OWNER_TASKS.md](OWNER_TASKS.md#only-if-something-is-found)).

## Current at the battery

The servos run straight from the battery through the servo board, so their current is the battery's.

| Load | Current | Source |
| --- | --- | --- |
| Arm holding its heaviest covered posture (target 66), motor current | 2.23 A empty, 3.21 A with 100 g | **Computed:** [`arm_current.py`](spikes/electrical/arm_current.py) ([output](spikes/electrical/arm_current.txt)), static gravity torque / Kt; Kt 8 kg·cm/A at 7.4 V (STS3215 specification) |
| The same, median over the 85 covered postures | 0.96 A empty, 1.22 A with 100 g | Computed |
| Shoulder pitch alone, at its worst | 1.10 A empty, 1.48 A with 100 g | Computed |
| The pickup, every frame | at most 1.09 A empty, 1.30 A with 100 g | Computed |
| Gripper squeezing at its torque limit (Torque_Limit 500 of 1000) | up to 1.25 A | Half the 2.5 A stall current (specification) |
| Arm moving at the program's 30°/s | up to 0.9 A more | No-load 150 mA a servo at 52 rpm (specification), six servos. At these speeds the dynamic torque is 2.4 % of the shoulder's limit (robot/README.md). |
| Legs walking | **I_walk: 10.3 A, estimated in simulation** (99th percentile 16.6 A, largest 21.7 A) | **Computed:** [`leg_load.py`](spikes/walking/leg_load.py) ([output](spikes/walking/leg_load.txt)). The walking policy that the SO-Duck will use walks the robot as it will be built, for 20 s at each of the commands that the program allows. The ten leg servos' torques, less the damping that stands for back-EMF, are divided by the specification's Kt, as for the arm above. The figure is the mean of the worst command, backward; the peaks are those of turning, the largest on a robot with every fault at once. The stock Duck's worst is 7.5 A at the same speeds. Through the measured motor model (BAM, kt 1.28 N m/A) the same walk takes 6.3 A of motor current and 3.0 A from the supply, so 10.3 A is an upper bound. With upstream's policy it was 8.6 A ([`walk_current.py`](spikes/electrical/walk_current.py)). Stages 3 to 5 measure I_walk with Present_Current (address 69, 6.5 mA a count). Before the conversion the walking program holds the bus, so it cannot be read then. |
| Legs standing | **I_stand: 2.5 A, estimated in simulation** | The same way, standing with no command (0.2 A from the supply through the motor model); measured from stage 3 on |
| 5 V regulator input | up to 0.6 A | About 3 W at 5 V for the Pi and the expression parts, through a regulator of at least 70 % from 7.4 V. *Assumed*. Nothing of the regulator is measured: stage 1 loads it with every core of the Pi and sees whether the Pi and the IMU hold. |

**These servo figures are motor currents.** At standstill they are an upper bound on what the battery gives. The servo's H-bridge drives the motor at a duty d, and the supply carries d times the motor current. Holding still needs d = I·R/V, so the supply gives I²·R/V:
- 0.59 A for the heaviest posture empty, and 1.10 A with 100 g (R 2.5 Ω; with the datasheet's stall current, 2.5 A at 7.4 V, R would be 2.96 Ω and these 0.69 and 1.32 A);
- this assumes sign-magnitude drive, which is not confirmed for this servo.

The budget keeps the bound.

**The budget DESIGN 7.3 asks for:** the legs walking, plus the arm at its heaviest stored posture with 100 g, squeezing and moving:

  I_walk × 1.05 + 3.21 A + 1.25 A + 0.9 A + 0.6 A (5 V) = **I_walk × 1.05 + 6.0 A**, which is **16.8 A** with the simulated 10.3 A.

The 5 % was an allowance for the SO-Duck's extra mass (in the walking model 2.33 kg against 2.11 kg, its electronics and cables counted) before that model gave the torques. The simulated I_walk already has that mass in it, so the 5 % is now margin.

This never happens all at once. In Walk the arm holds a carry posture with the jaw open *(decision 3)*, and in Arm the legs stand. It is the figure to rate against, with 25 % margin:

- **The protection board's and the cells' continuous rating: at least 1.25 × (I_walk × 1.05 + 6.0 A), which is 21.0 A with the simulated I_walk.**
- **The independent stop's rating:** 40 A DC ([the part](#the-independent-stop)), chosen for the worst case so that nothing is read first. It must carry 1.25 × (I_walk × 1.05 + 5.4 A), the servos' share without the 5 V, which 40 A covers for any I_walk below 25 A; the simulated 10.3 A needs 20.3 A. It must also break the protection board's trip current. A board for two 18650 cells is sized for those cells, whose continuous ratings stay below 40 A (*assumed*: the highest-rated 18650 cells are rated about 35 A), so this is not read either.

The board's and the cells' ratings are not read, and I_walk is the simulated estimate above until stage 3 measures it. Stage 3 records the current and the bus voltage with the arm moving and the robot on its stand: a trip, or a sag past its limit, shows one of them short. That is a sixth of what walking takes at its peaks, so the stage also says how far the pack would sag then, and a pack or board that is too weak for walking can still show only at stage 5 ([OWNER_TASKS.md](OWNER_TASKS.md#only-if-something-is-found)). The fix is a 2S board, or cells, of the next rating with the same connections. A trip only cuts power: it drops the arm wherever it is, as the independent stop does (DESIGN section 8), and at stage 3 the robot is on its stand.

## Voltage drop to the arm

Each hop between servos is one three-wire cable with a plug at each end. Its power path is two wires and four contacts, R = 2·r_wire·L + 4·r_contact, and each hop carries the current of every servo beyond it.
- The arm's hop lengths come from the [cable spike](spikes/cables/REPORT.md).
- The other lengths and every resistance are assumed, so the drop is given over a range of them ([`voltage_drop.py`](spikes/electrical/voltage_drop.py), [output](spikes/electrical/voltage_drop.txt)).
- The arm is at target 66 with 100 g. The gripper squeezes at its torque limit, as it can on something large, or is closed on nothing, as at stage 3, where the weight's thread is tied to it.

| Feed | Supply current, holding still (1.6 A) | Motor current, the bound (4.4 A) |
| --- | --- | --- |
| Through the left leg's chain (five hops of 150 mm, then 300 mm to the yaw servo) | 0.67 to 1.76 V | 1.83 to 4.78 V |
| On its own lead (300 mm to the yaw servo, the cables as bought), without its fuse, which adds some 0.04 V at 1.6 A | 0.32 to 0.76 V | 0.87 to 2.04 V |
| The same, the gripper not squeezing (1.1 A; the bound 3.2 A) | 0.14 to 0.30 V | 0.43 to 0.96 V |

The ranges span 24 and 26 AWG wire and 5 to 20 mΩ a contact. Torque falls in proportion to the voltage, so 0.74 V is 10 %. The leg servos' own current on the leg hops comes on top.

### Recording under load

Both runners with `--record FILE` extend the position read from 8 to 15 bytes (addresses 56–70) once per 50 Hz cycle. Each JSON line has the monotonic time `t` in seconds, `voltage_by_id` in V, `current_raw` in register counts and `missing` IDs. Silent devices are absent from both maps. The battery watch still uses the median `voltage`. An unrecorded run keeps the original read. A current estimate uses 0.0065 A per count, subject to verification. A leg total needs all ten IDs 10–14 and 20–24. Motor current cannot establish battery current on its own.

**No meter is needed.** Every servo reads its own supply, in steps of 0.1 V. Stage 3 takes each one's average with nothing drawing current, when all stand at one voltage, again just before and just after the load, and over the two seconds of the way back in which the arm draws the most. What a servo has lost between the two does not depend on its own reading's error. The legs hang free and draw next to nothing, so what they lose under the load is the battery's sag, and what the arm's servos lose beyond it, the gripper (ID 46) at its end the most as a rule, is the drop along the arm. The absolute value comes from stage 2, where the arm's seven servos read a regulated 7.5 V supply. A missing reading stops the stage.

At 1 Mbaud the extra 119 response bytes for 17 devices cost 1.19 ms on the wire. The [timing model](spikes/bus_timing/model.py) with its default assumptions gives 8.98 ms at minimum return delay and 17.31 ms at factory delay. The latter exceeds the 15 ms criterion. The [stage 3 probe](BRINGUP.md#stage-3-the-whole-robot-on-its-stand) times the longer read and policy inference with a modelled write. Its result is distinct from the actual controller cycle with watches and writes.

**So the arm gets its own lead**, and stage 3 measures the drop over the whole way back from target 66 with 100 g, its worst second: a plug can give way wherever the arm stretches the lead. At rest there the gears' friction holds up to half of the load, and the motors draw a third as much. Good plugs give 0.2 to 0.35 V in the lift, the fuse included, so more than 0.45 V means a bad plug or joint, and the stage says so. If it stays with every plug pressed home, the lead is made anew from a spare cable ([inside the body](MAINTENANCE.md#inside-the-body)).

## The 5 V budget

| Load | Current at 5 V |
| --- | --- |
| Pi Zero 2 W, busy, Wi-Fi on | up to 0.6 A, *assumed*; its recommended supply is 2.5 A |
| Speaker amplifier *(decision 5)* | *assumed* to fit; it is connected when stage 1 loads the Pi |
| BNO055, foot switches | under 0.02 A |

The regulator's rating is not read. It feeds the same Pi as now, less the antennas', the eyes' and the projector's load, so its load does not rise. The Pi's under-voltage flag shows nothing here: [no Pi of the Zero range has the circuit](https://github.com/raspberrypi/documentation/blob/master/documentation/asciidoc/computers/raspberry-pi/power-supplies.adoc). So stage 1 loads the regulator with more than the program ever asks, every core busy for 20 s, and passes if the Pi stays up and the IMU on its 3.3 V keeps answering. That shows that it holds at the pack's charge of that hour, not by how much, and not that it holds at 6.6 V, where a walk is ended: a regulator of this kind can want 1 to 1.5 V more than it gives. Should the Pi ever go off in a walk on a low pack, it is the first to look at ([inside the body](MAINTENANCE.md#inside-the-body)). The voltage itself is not read, because two wires would have to come out of the closed body for it.

## Battery thresholds

The program reads the bus voltage once a second, as the median of the seventeen servos' voltage registers (0.1 V a count), so one bad reading does not trip it ([robot/soduck/watches.py](robot/soduck/watches.py)). The reading is taken under load and after the cables' drop, so it is lower than the cells' resting voltage.

| Threshold | Per cell | At the bus (2S) | What the program does |
| --- | --- | --- | --- |
| First | 3.5 V | 7.0 V | Says so; starts no new reach |
| Second | 3.3 V | 6.6 V | In Arm: back to the hub, then park. In Walk: warns, ends the walk after some five seconds of it, and walks no further. Single dips do not count; the operator parks (Y held). |

**Reason.**
- Li-ion cells give most of their charge above 3.5 V and fall quickly below 3.3 V under load.
- The protection board cuts off lower, typically 2.5 to 3.0 V a cell (*assumed*; the second threshold is above the highest of these, so the board's figure is not needed), and a cut drops the arm. The second threshold leaves time to park. That takes 20 s from the hub, and up to two minutes more from the furthest reach, at the 12° a second of the motions. By hand calculation some 5 % of the cells' charge is left at 3.3 V under load (*assumed*): with cells of 2.5 Ah and the 1.1 A of standing with the arm, some seven minutes.
- The recordings of stages 3 and 4 show how far the bus sags under load. If it sags below 7.0 V on a full pack, the first threshold moves down by that sag.

## The Pi's place

The model has no Pi. It went with the head, whose 0.582 kg the arm and mount replace. The Pi, its expansion board, the regulator and the kept expression parts therefore go into the body. The heavier they are, the more their place matters to balance.

- **Provisional place.** The pocket that [`pi_space.py`](spikes/ready-to-build/pi_space.py) found in the modelled shell. It is 32 × 67 × 12 mm, centred at x −78 mm, in the trunk frame, behind the hips. A 65 × 30 mm board fits flat.
  - **It is far higher than the 12 mm that the search asked for.** With upstream's cells, boards and IMU where [upstream's CAD](stock/robot.xml) has them, a board of that size lying across the body has 62 mm from the shell's floor up to the IMU, and 3 mm beside it all the way up ([`pi_room.py`](spikes/ready-to-build/pi_room.py), [output](spikes/ready-to-build/pi_room.txt)). So height is no obstacle to the expansion board on its header, as long as that board is no larger than the Pi, which is not known. Cables, the regulator and the speaker are not in that model, and the owner's Duck may differ from it.
  - Whether it fits on the real robot, and where the servo board and the IMU actually sit, is tried at the conversion's step 3 with the body open. Only if it does not fit does the builder give another place ([OWNER_TASKS.md](OWNER_TASKS.md#only-if-something-is-found)).
- **Weight there.** [`pi_place.py`](spikes/electrical/pi_place.py) ([output](spikes/electrical/pi_place.txt)) checks a point mass at the pocket and at slab centres along the body. This sensitivity study covers 91 targets and 81 pickup frames without the extra cables.
  - At the pocket centre (−78, 1, −11) mm, the planned 61 g alone leaves at least 5.15 mm at the targets, against the 5 mm requirement, and 90 g would leave 5.07 mm. With all cables and electronics aboard the targets keep at least 5.24 mm and every stored path at least 10.77 mm ([replay](hollow/PRINT_REPLAY.md#the-chosen-profile)).
  - Further back, at x −105 mm, 60 g loses targets 60 and 75. The [installation check](spikes/mount_access/INSTALLATION.md) assumes the pocket centre.
  - **Exported paths.** The [support simulations](spikes/handoff/REPORT.md) pass with all 61 g of electronics at the pocket and with either or both of the regulator and lighting group forward. The optional front centre for the regulator is (22, 31, −11) mm. The one simulated for the lights, (22, −31, −11) mm, is not used: they stay in the head. Each point is at least 12.88 mm from the nearest model mesh surface on the sampled outbound paths. Board dimensions, clearance to unmodelled equipment, fastening and cable reach remain unknown ([conversion gate](OWNER_TASKS.md#4-convert-the-body)).
- **Cables in the body.** The USB cable to the servo board (15 cm now), the IMU's four wires, the foot switches' wires and the regulator's feed all ran up the neck. Step 6 of the conversion keeps the originals uncut, with slack tied. Reach to the optional front locations has not been verified.
- **Hold-down.** The expansion board once worked 5 mm loose and cut off the IMU (DESIGN section 5). It is held down with spacers and screws, never by its header alone. A cable tie round both boards holds them together, and a patch of the hook-and-loop tape under the Pi holds it to the shell's floor. Insulating tape covers its solder side first.

## Purchase list

Everything the build needs that is not on the Duck, on the follower arm or in the print job. **It is one list: five orders, one mat, a trip to a home centre, a print at a convenience store, and from anywhere the filament and a cube,** because no shop has all of it. Prices, stock and codes were read on the shops' own pages between October and 2026-12-28, some of them from stored copies of those pages; on 2026-12-28 none of the codes was gone. They will have moved, so an item is bought by its specification when its code is gone. *Not confirmed* marks what a shop's page did not say.

**Before anything is ordered,** the [two looks at the Duck](OWNER_TASKS.md#3-print-and-buy). Then look at one servo of the follower arm: its label has to say 7.4 V, and C001 if it names a type: C044 and C046, made for an arm that a hand moves, are 7.4 V too and weaker ([types](https://huggingface.co/docs/lerobot/so101)). A 12 V kind is too weak on this robot, and then the list would be another one: send a photograph. And look at the follower's servo board: the list's barrel plug is for a round jack of 5.5 × 2.1 mm, the size that the label or the plug of its present supply gives. A board with another one needs that plug instead.

**A shop on Yahoo, and first of all:** the arm's servos are prepared through these plugs, and everything after waits for them

| Item | Count | What it must be |
| --- | --- | --- |
| XT60 pigtails, 12 AWG | 1 with pins for the stop; 2 with sockets, for the robot and for stage 2's adapter | [Two pairs with 15 cm of silicone wire](https://store.shopping.yahoo.co.jp/a-ru2/arutsuf8fdec91e2.html), two halves with pins and two with sockets, ¥1,466 with freight on 2026-12-26. Or two of [Kaito Denshi's extension 6181](https://www.kaitodenshi.jp/view/item/000000014129), ¥830 each, 30 cm with pins at one end and sockets at the other, cut in two. MonotaRO's 68820179 (pins) and two of 68820188 (sockets), 30 cm each, would do as well, but on 2026-12-25 it gave mid-January for both. Half a plug with *pins* has two bare metal pins inside its housing |

**DigiKey Japan** (ships free above ¥6,000)

| Item | Count | Part number, or what it must be |
| --- | --- | --- |
| The arm's supply for stage 2 | 1 | MEAN WELL GST60A07-P1J: 7.5 V, 6 A, plug 5.5 × 2.1 mm, centre + |
| Lever connectors for the thick wire, two places | 10 | WAGO 221-612 (0.5 to 6 mm², 41 A): one at the battery's + wire, two at the stop's plug, two in stage 2's adapter, two if the robot's pigtail is too short, two if an original wire is, one spare |
| The same, three places | 3 | WAGO 221-613: + and − at the servo board, one spare |
| Lever connectors for the servo wire | 4 | WAGO 221-413 (three wires, 0.14 to 4 mm²): the arm's +, − and signal, one spare |
| Holders for a blade fuse, in the wire, with a lead on each side, one for the arm and one for the legs; and fuses for them, whatever fuse comes in them | 2; 3 of 5 A, 3 of 10 A | Littelfuse 0FHA0001ZXJ (16 AWG, leads of 10 cm, for ATO fuses up to 20 A; about ¥2,400 each with tax), and 0287005.PXCN and 0287010.PXCN (ATOF, 32 V). Any for full-size blade fuses with leads of 0.75 to 2 mm² does: 平型ヒューズホルダー, コード付き, and 平型ヒューズ 5A and 10A, from any car shop, for much less |
| Barrel jack, and barrel plug, with screw terminals | 1 each | SparkFun PRT-10288 (jack) and PRT-10287 (plug), at DigiKey 1568-10288-ND and 1568-10287-ND, both 5.5 × 2.1 mm. Akizuki has the same as 108849 and 108847 |

**MonotaRO** (ships free above ¥3,500, but for the wood, which has a freight of its own: buy that at a home centre). About ¥53,000 with tax on 2026-12-28, a third of it the stop. The 100 g weight comes within nine days, the stop within five. What the table below gives a code for, as code and count:

```
12670650 1
61453300 1
57555759 1
23755436 1
41718047 1
41718056 1
41718031 1
41718022 1
49279413 2
64543378 1
05236217 1
67366434 1
21371525 1
37152315 1
17078687 1
59134857 1
02989926 1
70813645 1
88627262 1
77459865 1
54701107 1
54701028 1
05516813 1
35844882 1
```

Without a code, any will do, there or from a drawer: crimping pliers for insulated terminals, 18 AWG and 16 AWG wire in red and black, wood glue and a glue stick, a paint marker, red insulating tape, a cap for the XT60, two M4 washers, two clamps, sewing thread, an AAA cell for the angle gauge, and the tools of the last row. What each has to be:

| Item | Count | Order code, or what it must be |
| --- | --- | --- |
| Power cord for that supply | 1 | 23755436 (Sanwa KB-D3315A, 2 m, with an earth wire at its two-pin plug) or 72054947 (1.8 m, with an earth wire too): Japanese plug to IEC C13. The earth wire is left insulated where the socket has no screw for it |
| Silicone wire, 12 AWG, a red and black pair | 3 m | 61453300, 3 m, about ¥5,700: 2 m for the stop's lead, the rest to lengthen the pigtail. The page names neither the colours nor the number of cores. In one colour that is as good: both wires of the stop's lead are +, and get red tape at their ends. **As a single wire of 3 m it is half of what is needed:** the stop's lead is two wires of 2 m, so a second one is bought |
| The independent stop *(decision 9)* | 1 | 12670650: Blue Sea Systems 7182, 40 A, 48 V DC, surface mount, 3,000 A interrupting capacity, red button opens it, lever sets it again, M6 studs, 81 × 48 mm. ¥16,980 without tax, sent within 5 days, on 2026-12-25. The shop writes 24 V at most, the maker 48 V: it switches 8.4 V here. No mounting screws are with it. Cheaper, if DigiKey's checkout sends it to Japan (*not confirmed*): Mechanical Products 175-S0-040-2R, about $26, [3,000 A at 14 V and 1,500 A at 48 V](https://www.mechprod.com/hubfs/_2017/Data%20Sheets/MP%20Series%2017%20Datasheet%20QC-4000-C.pdf). **Not a replacement as it stands:** Marintec CB1-40A (64059924, ¥3,198 in a copy of the page saved on 2026-10-20). No interrupting capacity for it was found, on the shop's page or the maker's, and the shop calls its current rating inexact |
| Ring terminals for the breaker | 1 pack | 57555759: for 5.5 mm², M6, insulated, 50 in a pack. The barrel takes 12 AWG, which is 3.3 mm² |
| Crimping pliers for them, unless at hand | 1 | Any for **insulated** ring terminals (絶縁被覆付圧着端子) that include 5.5 mm². Those for bare ones cut through the sleeve. Pull hard at each crimp: it must not move |
| Wire, 18 AWG, red and black, for stage 2's adapter and the arm's lead | 0.5 m each | Any stranded hook-up wire of 0.75 to 1.0 mm². In other colours: red tape round both ends of each + piece as it is cut |
| Wire, 16 AWG, red and black: the black for the − tail into the servo board, both to lengthen an original wire that is too short | 0.3 m each | Any stranded hook-up wire of 1.25 to 1.5 mm² |
| Screws for the printed parts: 8 × M2 × 10, 8 × M2 × 12, 2 × M2 × 8 and 10 × M2 × 6, all thread-forming, and 12 × M3 × 6 | 1 pack of each length of M2, **2 packs of the M3** | 41718047, 41718056, 41718031 and 41718022 (all four thread-forming with a flat end, ¥593 a pack with tax: 50 in it, of the M2 × 12 34; heads 3.5 mm wide, and a wider one does not go into the seats' recesses) and 49279413 (low socket heads: **two packs of 10**, ¥1,978 each with tax). [Assembly breakdown](hollow/BUILD.md#screws-for-the-printed-parts). M3 heads at most 5.4 mm wide. Stock joints and horn centre screws are separate |
| Screwdriver, cross No. 1, shaft 3.0 to 3.5 mm thick and 70 to 150 mm long | 1 | 64543378: Esco EA552AM-6, +1 × 80, shaft 3.5 mm, about ¥1,730. A No. 1 usually has a shaft of 4 or 5 mm, which jams: the M2 seat screws of the printed and the stock parts lie in recesses 3.7 to 4.0 mm wide in the model, and the mount's bores to the yaw servo's rear screws are 4.5 mm wide. It turns the SO-101 kit's M3 screws too |
| Hexagon driver, 1.5 mm, straight shaft of at least 75 mm | 1 | 05236217: Engineer DH-15, shaft 90 mm, about ¥200. For the low M3 screws above, four of them 67 mm down the wrist link's bores, where a bent key does not reach |
| Flat ratchet with a short cross No. 1 bit, at most 25 mm high with the bit in it | 1 | 67366434: SK11 SRD-210, 13 mm head and 12 mm bits No. 1 and 2, about ¥1,650. Buy it early: another shop lists it as discontinued. For four screws only: those that go up into the shoulder yaw servo's idler, the horn on its back that turns freely, between the mount and the arm's first part ([hollow/BUILD.md](hollow/BUILD.md#assembly), step 10). The shell's roof leaves 29 mm under them |
| Spacers for the Pi's expansion board | 1 set | 21371525: Sunhayato MPS-M2611, made to stack a board on a Raspberry Pi: four 11 mm spacers with their screws and nuts, M2.6, ¥450. They stand between the two boards at the four corners. *Not confirmed:* that the seller's board stands 11 mm over the Pi, as one on the usual header does ([CONVERSION.md](CONVERSION.md) says what to do if not) |
| Thread-locker, removable, that its maker states is safe on plastics | 1 | 37152315: Loctite 425, 20 g, about ¥3,500. It is made [for plastic screws, and comes loose again with a screwdriver](https://www.mcmaster.com/loctite-425). Vibra-Tite VC-3 does too, but it is brushed on and dries for 10 to 30 minutes *before* the screw goes in. Every screw into a servo or a horn, none into the printed parts ([MAINTENANCE.md](MAINTENANCE.md)) |
| Glue for the parking pad | 1 | 17078687: gel superglue, 20 g, for hard plastics |
| Glue for the stand's joints and blocks, and for its paper | 1 each | Any wood glue, and any glue stick |
| Paint marker | 1 | Any fine one, white or yellow: a line across each screw head shows whether it has turned ([MAINTENANCE.md](MAINTENANCE.md)) |
| Cable ties, 200 × 2.5 mm; a 100 mm one goes round no link of the arm | 1 pack, of at least 50 | 59134857 |
| Insulating tape, red | 1 roll | Any for electrical work: the black wire's mark, the breaker's studs, and the template's corners |
| Caps for an XT60 half with sockets | 1 | Any; a finger of tape folded over does as well |
| Weight, 100 g, with a hook or an eye; and a thread for it | 1 each | Any 100 g one. 02989926 is a plain cylinder without a hook: the thread is tied round it and held with a strip of tape. The thread: any sewing thread. On it the weight is the plumb line of stage 2's marks; tied to the fixed jaw at stage 3 |
| Digital angle gauge, 0.1° steps, at most 30 mm deep, to stand on a link's 25 mm face | 1 | Four of the seven zeros of stage 2 are set with it. 70813645: 59 × 59 × 27 mm, 0.1° steps, ±0.2°, ¥3,198 without tax. **It takes one AAA cell, not included: buy that too.** Shinwa's 18768514 is larger and dearer |
| Cord, 5 mm, 80 m: for the tether (about 5 m) and the stand's hold-down (1.5 m) | 1 roll | 88627262 |
| Hook-and-loop tape with strong adhesive, 25 mm, hooks and loops | 1 m of each | 77459865 holds both: the stand's plate and shelf, the Pi and the speaker |
| Board for the stand, 12 mm thick: 390 × 300 mm, and 84 × 70 mm for its belly plate | 1 of each | **At a home centre,** sawn from one piece of 12 mm plywood or MDF, 910 × 300 mm or larger, which gives the next row's board too. The robot is placed by the plate's edges, so the plate has to be right to 1 mm. MonotaRO's 05089493 is cut to 5 mm only, costs some ¥4,200 of freight and does not come to a home without a business name |
| Board under the feet at stages 4 to 6, 12 mm thick: 300 × 420 mm | 1 | At the same home centre, from the same plywood or MDF. The floor template is taped onto it, on the mat |
| Timber 2×2, 910 mm; timber 2×4, 910 mm | 1 each | **At the same home centre,** which makes the cuts: [cut list](spikes/stand/REPORT.md#to-make-it). What is left of the 2×4 is the stop's handle. MonotaRO's 68436725 and 75456703 cost ¥1,800 and ¥2,100 of freight more, and the second may not come to a home |
| Wood screws for the stand: 6 × 3.8 × 55 mm, 4 × 3.8 × 75 mm, 6 × 3.8 × 38 mm; and rubber feet | 1 pack of each | 54701107 (55 mm), 54701028 (75 mm), 05516813 (38 mm); 35844882 is one 100 × 200 × 3 mm sheet of rubber: cut four squares from it and glue them on with the parking pad's superglue. Two more screws hold the breaker to its handle, 38 mm long, or 55 mm if less than 20 mm of the shorter ones would go into the wood, each through an M4 washer: the breaker's holes are 6.4 mm wide, hardly less than a screw's head. Two M4 washers for that |
| Clamps for the stand's board, opening of 100 mm or more, unless at hand | 2 | Any (クランプ). They hold its back corners to the table |
| Tools, unless at hand | 1 each | A drill with bits of 2, 2.5, 3 and 4 mm and a countersink; a fine file; scissors; a wire stripper for 12 to 26 AWG (3.3 to 0.13 mm²); side cutters; a small flat screwdriver for screw terminals; an adjustable spanner for the nuts on the breaker's studs; a cross No. 2 screwdriver for the stand's wood screws; safety glasses; a multimeter, the simplest will do (+ and − before the first servos, the cells; it needs DC volts and Ω); flat pliers for the prints' supports; a hammer and a nail at least 50 mm long, to mark the stand's holes; a pencil; a hand saw, if the home centre does not cut a piece as short as 70 mm; a tape measure, and a ruler with millimetres; for the Duck's own screws the drivers and hexagon keys that [upstream's guide](https://github.com/apirrone/Open_Duck_Mini/blob/v2/docs/assembly_guide.md) uses. For stage 2, a box about 15 cm high for the follower's board |

**Akizuki**

| Item | Count | Order code, or what it must be |
| --- | --- | --- |
| STS3215, 7.4 V, 1/345 *(decision 6)* | 1 | 116312 (STS3215-C001). The arm's seventh servo, forearm roll. The page does not say that a horn is with it. If none is, the neck's old servo gives its own once the head is off ([step 1](hollow/BUILD.md#assembly) of the assembly), and step 7 there waits for that. One of the four freed head servos is the same kind and is the fallback; using it makes the conversion harder to undo |
| Heatsink for the Pi | 1 | 131489, ¥100, with its adhesive tape |

**ArmDojo** (ships to Japan from $14.99, **and takes longest:** by its page one to three business days until it leaves Singapore and 5 to 14 more on the way, so up to three weeks. Order it first, with the XT60 plugs)

| Item | Count | What it must be |
| --- | --- | --- |
| Servo cables, 3-pin 5264, as the SO-101's, 26 AWG | **1 mixed pack of 12:** with one of the follower's 15 cm ones, whatever its gauge, it makes the arm's six and the signal cable, and has three of 40 cm | [Its mixed pack](https://armdojo.com/products/feetech-servo-cable-set-3-pin-5264), about $20: four each of 15, 20 and 40 cm. The [cable spike](spikes/cables/REPORT.md) asks for at least 140, 160, 150, 150, 80 and 120 mm from the trunk outward: 15 cm for all but the second, which takes 20 cm. The four of 15 cm are filled up from the follower arm, whose servos came with 15 cm ones. Of the four of 40 cm, one or two make [the arm's lead](#the-arms-lead), 300 mm to the yaw servo, and one joins the follower's board to that servo at stage 2 |

At about 5 g a metre and 0.4 g a plug, those six weigh 9.6 g, what the [model](spikes/cables/cables.txt) has. The last two hops are 0.3 g heavier than there and the first three lighter, which moves the balance by less than 0.1 mm by hand calculation. Longer cables than these do not go in.

**A printer that takes A3** (a convenience store does)

| Item | Count | What it must be |
| --- | --- | --- |
| [`print_a3.pdf`](spikes/stand/print_a3.pdf), both pages | 1 | A3, one side, 100 %, no fit to page. Page 1 is the floor template of stages 4 to 6, page 2 the stand's sheet. All three 100 mm bars, two on page 1 and one on page 2, are measured before use |

**Measure the room first.** Stages 4 and 6 want the mat, 180 × 200 cm, with a metre free all round, about 3.8 × 4 m. Beside the mat the stand takes another half metre on one side. Stage 5 wants two metres clear on a hard, level, bare floor, 1.5 m at most from the mat's middle; the mat is taken up and the stand pushed aside for the walks.

**A play mat to fall on,** for stages 4 and 6 and for stage 5's first stand; stage 5 walks on the bare floor: folding, 180 × 200 cm, **4 cm thick**, with a core of polyethylene foam (EPE). Tansu no Gen's [31800139](https://www.tansu-gen.jp/products/31800139), about ¥17,000 with its freight, on 2026-12-24; the page names no stiffness. Not a joint mat of 1 or 2 cm, which is too thin, and no mattress ([why](BRINGUP.md#stage-4-standing-on-the-floor-on-a-tether)). A gymnastics or play mat of the same size, thickness and kind that is at hand does as well.

**From the house:** a smoke alarm in the robot's room that is heard where you sleep (if there is none, a battery one from the home centre, 住宅用火災警報器), a folded towel, a dry soft brush, plastic tweezers, a USB disk for the copies, printer paper and thin card for packing, a lamp, a kitchen scale if there is one (what 1 kg feels like under the thumb), a phone that takes pictures, a sewing needle (the prints' 1.8 mm holes), a craft knife (the paper out of the post's outline on the stand's board, and the mount's inner wall scraped smooth), the Duck's charger, a bucket, a closed box that is not of metal for the two cells, a small one for the neck's old servo, the Duck's gamepad with a set of fresh batteries, and a PC with a free USB port.

**Anywhere:** a wooden cube with 20 mm sides, for the pickup at stage 6. Craft shops sell them by the bag. And PLA filament for the printed parts, two spools of 1 kg, unless as much is at hand, **plain and dark, fresh or dried, no silk, matte, foaming or fibre-filled kind** ([why](hollow/BUILD.md#printing)): the [two plates](OWNER_TASKS.md#3-print-and-buy) take about 520 g, and every two hours of walking another 264 g. One spool ends with the first change.

## When the parcels come

**Each is opened on the day it comes, and nothing in it is plugged in.** One look at these catches what would cost a week later, or a servo. The rest shows itself as it is used.

| What | It says or shows | If not |
| --- | --- | --- |
| The arm's supply | 7.5 V and 6 A on its label, and the sign with the + in the middle | It is never plugged in. Order it again |
| The seventh servo, and the follower's six | STS3215 with 7.4 V on the bag or the case, and C001 if it names a type. A 12 V kind looks the same and is too weak here. `prepare` notices only the 12 V kind by itself. And whether a horn with its centre screw is in the new one's bag | Without a horn it takes the neck servo's, and [step 7](hollow/BUILD.md#assembly) waits for the conversion. Of the wrong voltage, or a C044 or C046: the new one goes back. If it is one of the follower's, send a photograph |
| XT60 halves | One with pins and two with sockets | Order the missing one: the servos' preparation waits for it |
| The 12 AWG wire | Two cores of 3 m, or two wires | A second one |
| The blade fuses | A **5** on the fuse in the arm's holder, a **10** on the one in the legs', and they sit firmly. A strip of tape with the word on each holder | Another fuse, never a larger one: the wires behind it would glow |
| The servo cables | Held beside one of the follower's own, all plugs the same way up, both ends of each show the same order of colours as that one, and a plug clicks into one of the follower's servos | They are not used. Order others |
| The M2 screws | 6, 8, 10 and 12 mm on a ruler, each length back into its own bag. The 10 and the 12 are easily taken for each other. And one of the M3 screws: its head goes into the seat's recess in a printed part, and the 1.5 mm driver into its head | Order the missing length, an M3 screw with a head of at most 5.4 mm, or the hexagon driver that fits it, mostly 2 mm, with as long and straight a shaft |
| The barrel plug | It goes into the follower's board, nothing powered, and sits firmly | Order the other size, 5.5 × 2.5 mm mostly |
| The breaker | Its red button makes the lever jump out, the lever can be pushed in again and stays in, and an M6 ring goes over its studs | Order it again |

**Before each plate is printed,** the slicer's own figure for the filament: 251 g for the first and 264 g for the second, within 4 g. **About 222 g and 228 g mean that it has dropped the solid zones** (both sliced so to see): walking would crack those parts within minutes, so nothing is printed with it then ([what to do](hollow/BUILD.md#printing)).

**Nothing has to wait for the last parcel:**
- **With nothing from the shops but the filament:** both plates, the two A3 pages, the room measured.
- **The follower arm taken apart** needs a cross No. 1 driver as thin as the one on the list, unless the one that built it is at hand. One of its bare servos goes into each printed seat, once the supports are out: the flat pliers, the glasses, the craft knife and the fine file.
- **The stand** needs the home centre's wood, and from MonotaRO its screws, the rubber and the superglue that holds it, the tapes, the cord, wood glue and a glue stick, two clamps, the drill with its 2.5 and 4 mm bits and countersink, the No. 2 driver, the nail and hammer and the glasses, **the angle gauge with its AAA cell,** which levels the post while the glue is wet, and page 2 of the A3 print.
- **The servos' preparation** needs the seventh servo, the supply with its cord, the XT60 halves, the breaker with its ring terminals, the 12 and the 18 AWG wire, the 221-612 connectors, and the barrel jack and plug; and [the stop](#the-independent-stop)'s small things: the red tape, two M4 washers, two of the 38 mm wood screws, a piece of 2×4, the crimping pliers, the wire stripper, the multimeter, the spanner, the side cutters, the small flat screwdriver for the terminals of the barrel jack and plug, the drill with its 2.5 mm bit, the No. 2 driver and the glasses; the paint marker, for a number on each servo, and tape for a flag on its shaft; and the full bucket by the door.
- **The mount with its servo, and the arm on the table** (steps 2 and 4 to 9 of the [assembly](hollow/BUILD.md#assembly)) then need the servo cables, the cable ties, the tape, the screws, the thread-locker, the paint marker, the fine file, the craft knife and the drivers, the 1.5 mm hexagon one too. Step 7 needs the seventh servo's horn: if none came with it, it waits for the neck servo's.
- **The head comes off only when all of the [conversion](CONVERSION.md) is there:** all of [its own list](CONVERSION.md#before-starting), the mount with its servo, and the stand. From then on the Duck does not walk until stage 5.
- **Later still:** the flat ratchet for the arm's way onto the Duck, the 100 g weight and its thread for stage 2, the mat for stage 4, the cube for stage 6.

The spares that are worth keeping are in [MAINTENANCE.md](MAINTENANCE.md#spares-worth-keeping), and are not needed to start. The [roadmap's gate](ROADMAP.md#gates) for buying is open: nothing on this list waits for anything. What to do about a supply that turns out short is in [OWNER_TASKS.md](OWNER_TASKS.md#only-if-something-is-found).

## What the first records settle

- **Stage 1:** whether the regulator holds the Pi with every core busy.
- **The records of stages 3 to 5:** I_walk and I_stand, the bus voltage's sag under load, and so whether the protection board and the cells hold it.
- **The conversion's steps 3 and 5:** the Pi's place.

Each changes a figure above, and nothing else.
