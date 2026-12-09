# Maintenance

The maintenance page of DESIGN 7.9: thread-locker, what to inspect and when, and which parts to keep as spares. **Nothing here has been tried on a robot.** The interval below is a starting point, to be changed by what the first inspections find.

## Thread-locker

Upstream's Duck asks for thread-locker on screws that go metal into metal, because walking shakes screws loose. The SO-Duck keeps that rule and adds its other half:
- **No thread-locker on any screw into plastic.** Some thread-lockers crack plastics, and a thread-forming screw holds in plastic by its own thread.
- **The grade.** Use a medium-strength, removable grade, a small drop on the screw's thread. Every joint here must come apart again.

What each of the arm's screws goes into ([hollow/BUILD.md](hollow/BUILD.md), screws):

| Screws | Threads in | Thread-locker |
| --- | --- | --- |
| 4 × M2 × 10, thread-forming: the mount in the neck socket | The printed tabs of the mount's plug | **None** |
| 2 × M2 × 6: the mount's shelf into the shoulder yaw servo | The servo case's threaded holes | Only if those threads are metal. Look before fitting. |
| 8 × M2 × 6: the two seats into the forearm roll and wrist flex servos | The servo cases' threaded holes | The same |
| 12 × M3 × 6: the two printed links onto horns and idlers | The horn and the idler | Only if the horn is metal. On a plastic horn, none. |
| Each horn's centre screw | The servo's output shaft | Only if the shaft's thread is metal |
| The stock SO-101 joints | As the SO-101 guide gives them | By the same rule |
| The legs | As upstream's guide gives them | As upstream asks |

None of these materials is recorded in the repository, so each row says what to look at. Write down what was found in the owner's sheet, so the next person does not have to look.

**Paint marks.** After tightening, draw a paint line across each screw head and the part beside it. A broken line shows a screw that has turned, without a tool.

## Inspection

**When:**
- **After the first hour of walking.**
- **Then every 5 hours of walking,** and before any session that follows a fall or a transport.
- **Adjusting the interval.** If the first two inspections find nothing loose and no new play, the interval may double. If either finds something, halve it.
- **Counting the hours.** The program's recordings (`--record`) give the time walked.

**What,** with the robot off, the battery disconnected, and the arm supported by hand where a servo is off:

1. **Screws.**
   - Every paint mark is unbroken.
   - Check first the mount's four M2 × 10 in the neck socket, which hold the whole arm, and the screws of the six arm joints.
   - Tighten any screw that turned, and find out why before walking again.
2. **Play at each horn.** With each servo off, move its link gently by hand. Write down each joint's play the first time, in stage 2 ([BRINGUP.md](BRINGUP.md)), and compare with that each time. More play than at first is a loose horn screw, a worn spline, or a cracked horn.
3. **Cables where they bend.**
   - Check the loop beside each joint, each tie 20 mm from a plug, and each plug: no worn insulation, no pull on a plug, no tie moved.
   - Check the arm's lead where it passes the roof opening.
   - Check the cables in the body where they were rerouted ([CONVERSION.md](CONVERSION.md)).
4. **Printed parts.** No crack and no white stress mark at these places:
   - the mount's upright and its plug's tabs;
   - the round ends of `elbow_to_forearm_roll`;
   - the bridge and round end of `forearm_roll_to_wrist`.
5. **The parking pad.** It is still glued, and still where the fixed finger meets it.
6. **The battery.** No cell is swollen. The last recordings show no voltage stop that went unexplained.
7. **The recordings.**
   - Look at the servos' temperatures and any watch trips since the last inspection.
   - A servo that runs hotter, or trips more often, than before is looked at before the next session.

**After any fall:** BRINGUP.md's rule applies. The stage stops, each arm servo gets stage 2's step test and is listened to for a gear sound, and each joint's backlash is checked by hand with the servo off.

## Spares worth keeping

| Spare | Why |
| --- | --- |
| One of each printed part: `neck_socket_mount`, `elbow_to_forearm_roll`, `forearm_roll_to_wrist` | 136 g of PLA in all. Printed with the same settings and weighed, as `hollow/BUILD.md` says. The mount carries the whole arm, and replacing it needs the legs out, so a spare saves a reprint at a bad time. The links are what a fall loads (below). |
| The parking pad | Glued, so it is replaced rather than moved |
| One STS3215 of the 7.4 V kind (1/345), with its horn | Any of the arm's seven joints, or a leg's, takes it: the Duck's fourteen are all of that kind (DESIGN, "The original Duck"). The servos freed from the head are spares already, unless one became the arm's seventh (decision 6). Set its ID and centre it before fitting ([hollow/BUILD.md](hollow/BUILD.md)). |
| One cable of each length in `hollow/BUILD.md` | The two hops over the forearm roll stage need cables of their own |
| The screws of the screw table | Small and easily lost |
| The follower arm's five unused parts | Already kept, so the follower can be rebuilt (BUILD_PLAN section 6) |

**Why spares at the joints.** In the falls simulated ([spikes/falls](spikes/falls/REPORT.md)), the largest torque through an arm servo's gears lies at a different joint from fall to fall. Over 64 falls it peaks at 23.9 N·m at the forearm pitch, about 12 times the stall torque. Shoulder pitch, forearm roll, forearm pitch, wrist flex and shoulder yaw are each the worst in some fall. No strength figure for the gears is known. So no single servo is singled out, and one spare covers any joint.
