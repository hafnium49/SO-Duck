# What the arm does when the robot falls

BRINGUP.md's rules leave one choice open, to be made before stage 4. When the robot falls, does the arm:
1. hold its posture at a lowered torque limit, so that an impact back-drives the joints rather than stripping gears; or
2. go limp?

The choice is the owner's. This spike gives the evidence for it from simulation, rerun on 2026-12-27 with MuJoCo 3.17.0 and the printed parts as they are now, with the stronger forearm link and shoulder part. No SO-Duck exists.

## What was simulated

[`falls.py`](falls.py) uses the converted robot of `hollow/robot.xml` (2.215 kg).

**The stances.** The robot stands on the floor, its two soles flat, the way the study places its stances. It stands in two ways:
- **walking:** upstream's initial posture of the legs (`rustypot_position_hwi.py` at `c1876c5`), with the arm parked (`hollow/park.csv`);
- **reaching:** the study's stance and arm for target 66, its heaviest covered posture.

**The push.** A 25 N push at the trunk for 0.15 s tips it forward, backward, left or right. It falls in every case.

**The servos.** Every servo is the STS3215 as the program drives it:
- the firmware's P controller gives a duty cycle, capped by the servo's `Torque_Limit`;
- the motor turns that duty into torque, `kt/R (duty V − kt speed)`, with Rhoban's BAM m6 figures (the same as `spikes/accuracy` and `robot/tools/saturation.py`);
- the legs hold at P 32;
- the arm holds at P 16 with the program's torque limits. The yaw servo's was 473; with the parts of 2026-12-27 it is 479, 1.3 % more, and the falls were not run again for that.

**The options.** When the trunk has tilted 35° (the fall watch, an assumed figure), the arm does one of four things:

| Option | What the arm does |
| --- | --- |
| `hold` | Goes on holding as before. No rule: the baseline. |
| `hold_low` | Holds, with all seven limits capped at 15 %, including the gripper (option 1). |
| `limp` | Torque off. The motor coasts (option 2). |
| `damping` | `Torque_Enable` = 2, which Waveshare's ST memory table lists: the motor's windings shorted, a torque of −kt²/R times the speed. Whether the firmware of the servos in hand has this mode is checked in stage 2, so it is a third option to check, not one assumed. |

**What breaks a servo in a fall** is the torque through its gear train. The rotor is geared to the link, and its inertia (the joint's armature, 0.027 kg·m² at the output) has to stop when the link stops. So the gears carry the motor's torque less the torque that decelerates the rotor:

`gear = motor − armature × acceleration`

That is reported for the six arm axes, against the stall torque (1.91 N·m). Also reported:
- the fastest an arm joint turns. A back-driven motor makes `kt × speed`, 1.28 V per rad/s, and above the battery's voltage that flows into the bus;
- the largest contact force on the arm's links.

**Two contact models.** The peaks depend on how soft the contact is. The cases run with MuJoCo's default contact time constant, 0.02 s, and with one twice as stiff, 0.01 s.

## Results

These simulations use the parts of 2026-12-27 ([print files](../../hollow/BUILD.md)). The historical walking label uses the parked arm. The [hub study](../../hollow/PRINT_STRENGTH.md) also covers the exported walking pose.

[`falls.txt`](falls.txt) has every case; [`falls.json`](falls.json) has the figures. Over both stances and four directions, the largest torque through an arm servo's gears, as a multiple of stall:

| Contacts | Option | Worst | Median | Fastest joint | Largest arm contact |
| --- | --- | --- | --- | --- | --- |
| default | hold | 5.64 | 3.29 | 3.1 rad/s | 101 N |
| default | hold_low | 5.64 | 3.32 | 3.2 rad/s | 101 N |
| default | limp | 6.17 | 4.27 | 5.0 rad/s | 89 N |
| default | damping | 5.87 | 3.27 | 3.3 rad/s | 94 N |
| stiffer | hold | 10.60 | 7.49 | 4.3 rad/s | 179 N |
| stiffer | hold_low | 10.60 | 7.04 | 4.3 rad/s | 179 N |
| stiffer | limp | 10.87 | 7.36 | 5.0 rad/s | 146 N |
| stiffer | damping | 11.50 | 6.76 | 4.3 rad/s | 167 N |

- **Limp is the worst option by speed with either contact model, and by gear torque with the default one.**
  - **Gear torque.** Case by case, limp gives the largest gear torque in 7 of 8 falls with the default contacts and in 4 of 8 with the stiffer ones. With the default contacts its median and its largest single case are the largest too. With the stiffer ones damping has the largest single case and holding the largest median, as with the parts of 2026-12-23, so there the order is not firm.
  - **Speed.** An unheld arm swings faster before it lands: up to 5.0 rad/s, against 4.3 held.
  - **Voltage.** At that speed a back-driven motor makes 6.4 V in simulation.
- **Lowering the torque limit barely changes the impact.** Holding at 15 % is no worse than holding at the program's limits in 7 of 8 falls with either contact model. Its median changes by 1 % to 6 %, and its worst cases are the same. Most of the peak is the rotor being stopped, which no setting of the motor changes. The lowered limit still matters afterwards: a robot lying on its arm would otherwise have the arm servos pushing at their full limit against the floor until the operator stops them.
- **Damping, if the firmware has it, is close to holding.** Its worst case is 4 % higher with the default contacts and 8 % higher with the stiffer ones; its median is 1 % and 10 % lower.
- **Every option puts several times the stall torque through the gears**, up to 6.17× (11.50× with stiffer contacts). Whether the STS3215's metal gears survive that is not known from any source read here. A fall is therefore a reason to check the arm, whatever the rule.
- **There is no time to fold the arm.** The arm meets the floor a median 0.2 s after the watch acts, 0.07 s at the soonest. At the program's 30°/s that is a few degrees.

## The rule: option 1, unless the owner changes it ([OWNER_TASKS.md](../../OWNER_TASKS.md#decisions-that-wait-on-no-one))

**Option 1:** when the fall watch acts, the arm holds where it is, with every arm servo's `Torque_Limit` capped at 15 % of full duty or its lower startup limit (written with the lock on, so a power cycle restores the servo's own). The walking policy stops, the legs hold where they are, and no new motion starts until the operator has used the stop. Then, before the stage goes on:
- the robot is lifted and inspected as [MAINTENANCE.md](../../MAINTENANCE.md#inspection) says, with each joint's backlash checked by hand and the servo off;
- stage 2 is run again first, and then stage 3, which takes every arm joint through the stored postures ([BRINGUP.md](../../BRINGUP.md)). (Until 2026-12-23 this was stage 2's step test of each servo.)

The program's side, the fall watch, is in the robot program (BUILD_PLAN section 5).

## Limits

- **Contacts.** Only between the robot and the floor, on the meshes' convex hulls, so the arm striking the body does not show. The absolute peaks depend on the contact's stiffness, as the two models show. The comparison between the options is the result, because every option uses the same contacts.
- **Legs.** They hold their posture through the fall. The real walking policy, still running until the watch acts, may move them.
- **Push and fall watch.** The push, the 35° watch and the 15 % limit are assumed figures.
- **Gear strength.** No figure for the gears' strength was found, so no option is shown to be safe. Only their order is.

## Reproduce

```
python spikes/falls/falls.py > spikes/falls/falls.txt
```

This needs MuJoCo (3.17 here) and NumPy, as the study does. It takes about 30 s on one core.
