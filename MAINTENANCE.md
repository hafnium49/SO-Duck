# Maintenance

The maintenance page of DESIGN 7.9: thread-locker, what to inspect and when, and which parts to keep as spares. **Nothing here has been tried on a robot.** The interval below is a starting point, to be changed by what the first inspections find.

## Thread-locker

Upstream's Duck asks for thread-locker on screws that go metal into metal, because walking shakes screws loose. Whether the servo cases' threads, the horns and the output shafts are metal is recorded nowhere, and the rule below does not need to know:
- **Every metal screw into a servo or a horn gets one thread-locker:** a removable grade whose maker states it is safe on plastics. It holds on metal and does not crack plastic, so nobody has to look at what each thread is in. A small drop on the screw's thread; every joint here must come apart again.
- **No thread-locker on a screw into the printed parts.** A thread-forming screw holds in plastic by its own thread.

What each of the arm's screws goes into ([hollow/BUILD.md](hollow/BUILD.md), screws):

| Screws | Threads in | Thread-locker |
| --- | --- | --- |
| 4 × M2 × 10, thread-forming: the mount in the neck socket | The printed tabs of the mount's plug | **None** |
| 2 × M2 × 6: the mount's shelf into the shoulder yaw servo | The servo case's threaded holes | The plastic-safe one |
| 8 × M2 × 6: the two seats into the forearm roll and wrist flex servos | The servo cases' threaded holes | The plastic-safe one |
| 12 × M3 × 6: the two printed links onto horns and idlers | The horn and the idler | The plastic-safe one |
| Each horn's centre screw | The servo's output shaft | The plastic-safe one |
| The stock SO-101 joints | As the SO-101 guide gives them | The plastic-safe one, where a screw goes into a servo or a horn |
| The legs | As upstream's guide gives them | As upstream asks |

**Paint marks.** After tightening, draw a paint line across each screw head and the part beside it. A broken line shows a screw that has turned, without a tool.

## Inspection

**When:**
- **After the first hour of walking.**
- **Then every 5 hours of walking,** and before any session that follows a fall or a transport.
- **Adjusting the interval.** If the first two inspections find nothing loose, the interval may double. If either finds something, halve it.
- **Counting the hours.** The walking script counts the time the policy runs, in `~/soduck_hours.json`, whether or not the run is recorded: a recording keeps only its last two minutes. At start-up it says how long the robot has walked since the last inspection, and `INSPECTION DUE` once the interval is walked or after a fall that its fall watch found. It does not refuse to start. After an inspection, `bash robot/stage.sh inspected` on the owner's PC records it; `inspected 10` or `inspected 2.5` when the rule above doubles or halves the interval. A transport is not seen by the program, so inspect after one without being told ([`robot/soduck/upkeep.py`](robot/soduck/upkeep.py)).

**What,** with the robot off, the battery disconnected, and the arm supported by hand where a servo is off:

1. **Screws.**
   - Every paint mark is unbroken.
   - Check first the mount's four M2 × 10 in the neck socket, which hold the whole arm, and the screws of the six arm joints.
   - Tighten any screw that turned, and find out why before walking again.
2. **Looseness at each horn.** With each servo off, rock its link gently by hand and look where it meets the horn. The link must not move against its horn, nor the horn on its shaft: that is a loose screw, a worn spline or a cracked horn. The small play that turns the horn with the link is the gears' own. Stage 2 looks at the same for the first time ([BRINGUP.md](BRINGUP.md#stage-2-the-arm-on-the-robot-on-its-stand)).
3. **Cables where they bend.**
   - Check the loop beside each joint, each tie 20 mm from a plug, and each plug: no worn insulation, no pull on a plug, no tie moved.
   - Check the arm's lead where it passes the roof opening.
   - Check the cables in the body where they were rerouted ([CONVERSION.md](CONVERSION.md)).
4. **Printed parts.** No crack and no white stress mark at these places:
   - the mount's upright and its plug's tabs;
   - the round ends of `elbow_to_forearm_roll`;
   - the bridge and round end of `forearm_roll_to_wrist`.
5. **The parking pad.** It is still glued, and still where the fixed finger meets it.
6. **The battery.** No cell is swollen.

**The program sums up its own runs** since the last inspection. `bash robot/stage.sh inspection` on the owner's PC shows it ([OWNER_TASKS.md](OWNER_TASKS.md#6-maintenance)), before the robot is opened: the hours, the warmest servo, each time a watch stopped the arm, and each time the battery's voltage did, beside what the inspection before had. It says `LOOK AT THIS FIRST` for a servo that ran 5 °C hotter than before (call), for a watch that stopped it more often, and for a voltage stop. The walking script keeps the figures as it runs, whether or not a run is recorded, and `inspected` files them and starts anew. It counts runs of the walking script only.

**After any fall:** BRINGUP.md's rule applies. The stage stops, the robot is inspected, and stage 3 is run again. In the inspection, the mount comes first: its six screws, and the corners where the holder's walls and the neck meet the collar. In the strength check a fall can crack the mount there and overload its screws ([hollow/STRENGTH.md](hollow/STRENGTH.md), simulation only).

## Spares worth keeping

| Spare | Why |
| --- | --- |
| One of each printed part: `neck_socket_mount`, `elbow_to_forearm_roll`, `forearm_roll_to_wrist` | 151 g of PLA in all. Printed with the same settings, as `hollow/BUILD.md` says. The mount carries the whole arm, and replacing it needs the legs out, so a spare saves a reprint at a bad time. The links are what a fall loads (below). |
| The parking pad | Glued, so it is replaced rather than moved |
| One STS3215 of the 7.4 V kind (1/345), with its horn | Any of the arm's seven joints, or a leg's, takes it: the Duck's fourteen are all of that kind (DESIGN, "The original Duck"). The servos freed from the head are spares already, unless one became the arm's seventh (decision 6). Set its ID and centre it before fitting ([hollow/BUILD.md](hollow/BUILD.md)). |
| One cable of each length in `hollow/BUILD.md` | The two hops over the forearm roll stage need cables of their own |
| The screws of the screw table | Small and easily lost |
| The follower arm's five unused parts | Already kept, so the follower can be rebuilt (BUILD_PLAN section 6) |

**Why spares at the joints.** In the falls simulated ([spikes/falls](spikes/falls/REPORT.md)), the largest torque through an arm servo's gears lies at a different joint from fall to fall. Over 64 falls it peaks at 23.9 N·m at the forearm pitch, about 12 times the stall torque. Shoulder pitch, forearm roll, forearm pitch, wrist flex and shoulder yaw are each the worst in some fall. No strength figure for the gears is known. So no single servo is singled out, and one spare covers any joint.
