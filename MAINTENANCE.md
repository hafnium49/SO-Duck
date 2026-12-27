# Maintenance

The maintenance page of DESIGN 7.9: thread-locker, what to inspect and when, and which parts to keep as spares. **Nothing here has been tried on a robot.** The interval below is a starting point, to be changed by what the first inspections find.

## Thread-locker

Upstream's Duck asks for thread-locker on screws that go metal into metal, because walking shakes screws loose. Whether the servo cases' threads, the horns and the output shafts are metal is recorded nowhere, and the rule below does not need to know:
- **Every metal screw into a servo or a horn gets one thread-locker:** a removable grade whose maker states it is safe on plastics. It holds on metal and does not crack plastic, so nobody has to look at what each thread is in. A small drop on the screw's thread; every joint here must come apart again. The kinds that are safe on plastic are mostly superglues: a window open, glasses on, none on the skin.
- **No thread-locker on a screw into the printed parts.** A thread-forming screw holds in plastic by its own thread.

What each of the arm's screws goes into ([hollow/BUILD.md](hollow/BUILD.md), screws):

| Screws | Threads in | Thread-locker |
| --- | --- | --- |
| 4 × M2 × 10, thread-forming: the mount in the neck socket | The printed tabs of the mount's plug | **None** |
| 4 × M2 × 12: the trunk's two brackets into the mount | The mount's printed saddle | **None** |
| 4 × M2 × 12 and 4 × M2 × 10: the brackets through the trunk's plate into the hip yaw servos | The servo cases' holes, the same as below | The plastic-safe one |
| 2 × M2 × 8 from below and 2 × M2 × 6 from above: the mount into the shoulder yaw servo | The servo case's holes, which the thread-forming screws cut themselves | The plastic-safe one |
| 8 × M2 × 6: the two seats into the forearm roll and wrist flex servos | The servo cases' holes, the same | The plastic-safe one |
| 12 × M3 × 6: the two printed links onto horns and idlers | The horn and the idler | The plastic-safe one |
| Each horn's centre screw | The servo's output shaft | The plastic-safe one |
| The stock SO-101 joints | As the SO-101 guide gives them | The plastic-safe one, where a screw goes into a servo or a horn |
| The legs | As upstream's guide gives them | On the screws where upstream's guide puts its thread-locker, this one in place of the one it names, which is not made for plastics |

**Paint marks.** After tightening, draw a paint line across each screw head and the part beside it. Eight heads lie too deep in their bores for a line: the four of the mount into its servo and the four of the wrist link onto the roll horn. For those, rocking the link shows it. A broken line shows a screw that has turned, without a tool.

## Inspection

**When:**
- **The neck mount, much oftener:** before each walk, after a new mount's first three minutes of walking, then after every five, and when the walk is over. The walking program (`bash robot/stage.sh walk`, [a walk](robot/OPERATOR.md#a-walk)) asks for each. The robot on its stand first, since the stop lets go of the legs, then everything off. One minute, nothing taken apart ([picture](hollow/mount_look.png)):
  1. **Look** from behind, with a lamp, at the two upper corners of the opening that the shoulder servo went in through, the two smaller corners at its very top, and the edge above the servo. No crack, no white line, and the paint lines whole.
  2. **Press.** Lay a fingernail across one upper corner, half on the bar over the opening and half on the wall beside it. With the other thumb press the bar forward right beside that corner, with about 1 kg (try it once on a kitchen scale), three times. Then the other corner. Nothing may move under the nail.
  3. **Rock.** One hand on the body, the other at the servo in the mount: push it gently from side to side. It may give a little, like a spring, but not knock or click.
  4. **The forearm link and the shoulder part,** when the walk is over. The arm in its walking posture: look at the round end on the elbow servo's horn and at the lower arm that leaves it. Walking cracks the link there first, as a fine line along the arm, which breaks the [paint lines](hollow/BUILD.md#assembly). With the lamp: from the front and above, between the two arms of the fork, at the short front wall; from the front and below, at the lower arm's inner side and the foot of its cable clip; from behind and below, at the edge where the lower arm leaves the round end; and from the right, into the round end's holes. Then at the link's two inner corners, where the lower and the upper arm of its fork meet the servo's holder. Look at the lower one while a thumb pushes the end of the lower arm towards the servo: a crack opens there. Then look at the shoulder part from above and behind, at the flat top of its upper round end, round the screws into the shoulder yaw servo's horn: walking cracks it there first, forward from the tip of a screw's well, which breaks the paint line in front of the wells. When that end is cracked through, the yaw servo no longer holds the arm. A crack or a white line: the robot does not walk with that part again. The forearm link's spare from the second plate goes in, and the plate is printed again after; the shoulder part is printed again ([how it is changed](hollow/BUILD.md#changing-the-forearm-link-and-the-shoulder-part)).
- **If the bar moves, or there is a crack, a white line or a broken paint line,** the robot does not walk on, and the second mount goes in ([how](hollow/BUILD.md#changing-the-mount)). **If it knocks,** a screw's hole has worn, a screw is loose, or one of the trunk's brackets has cracked: nothing of these is seen from outside, and this rocking is what finds them. A crack in the Duck's neck socket hardly shows in it, and until it is found the brackets carry the arm alone. It does not walk until the brackets with their twelve screws and the four neck screws have been [looked at](#inside-the-body), the two rear ones too.
- **After two hours of walking the mount is changed even if it passes.** The script says `NEW PARTS DUE`. Bend the old one's bar hard by hand at both corners. If it is whole, the next mount may stay in for four hours; if it cracks there, for one. After a mount that cracked while the robot walked the next one gets one hour too. **Each time the mount is out, look into the Duck's neck socket with a lamp,** at its two front corners low down, where the floor meets the side walls: a line or a white seam there is a crack ([what then](OWNER_TASKS.md#only-if-something-is-found)). **The forearm link and the shoulder part have their own hours, four each, whichever mount is in, and are changed even if they look whole:** a link's first crack is a fine line that is easily missed, so the clock is the second guard. The line names each part that is due. For each new one type its name on the PC: `bash robot/stage.sh changed mount`, or `changed mount 4`, or `changed mount 1`; `changed forearm`; `changed shoulder`. `changed all` is for all three. The Duck is switched on for it, and the stop pressed.
- **The legs rest too.** The first walks are three minutes at a time, as long as the new mount walks to its first look, with five to ten minutes between them. The knees' servos warm most, by hand to 35 to 52 °C in that time ([why](spikes/walking/REPORT.md#what-it-asks-of-the-leg-servos)). A leg's servo at 45 °C or more starts no walk, and the program says which one.
- **Why the mount:** each step rocks the arm, and in the simulation that uses up the mount's design life in about four hours of walking, good to a factor of two, and in three quarters of an hour on the worst robot tried. Half of all mounts would last some 15 times longer ([strength](hollow/STRENGTH.md#walking-tires-it)). A crack there lies along a layer line and is closed at rest, so the thumb finds it better than the eye. A bar that has cracked through still holds the arm for some more minutes of walking, which is why every five minutes is often enough. All of this is computed, not measured.
- **Why the other two:** the same calculation gives the forearm link 8 to 15 hours and the shoulder part 5 to 8 as designed, 6 to 10 and about one on the worst robot tried. The ones before 2026-12-27, hollow all through, had minutes ([LINK_STRENGTH.md](hollow/LINK_STRENGTH.md)). **On a robot as bad as the worst one the clock is too slow** for the mount and for the shoulder part: by the same curves some two in ten of such mounts have a crack by two hours, and some three in ten of such shoulder parts by four. The looks are what finds those.
- **After the first hour of walking.**
- **Then every 5 hours of walking,** and before any session that follows a fall or a transport.
- **Adjusting the interval.** If the first two inspections find nothing loose, the interval may double. If either finds something, halve it. The looks at the mount stay as they are, whatever the interval.
- **Counting the hours.** The walking script counts the time the policy runs, in `~/soduck_hours.json`, whether or not the run is recorded: a recording keeps only its last two minutes. At start-up it says how long the robot has walked since the last inspection, and `INSPECTION DUE` once the interval is walked or after a fall that its fall watch found. It does not refuse to start. After an inspection, `bash robot/stage.sh inspected` on the owner's PC records it; `inspected 10` or `inspected 2.5` when the rule above doubles or halves the interval. A transport is not seen by the program, so inspect after one without being told ([`robot/soduck/upkeep.py`](robot/soduck/upkeep.py)).

**What,** with the robot off, the battery disconnected, and the arm supported by hand where a servo is off:

1. **Screws.**
   - Every paint mark is unbroken.
   - Check the screws of the six arm joints. The mount's four M2 × 10 in the neck socket hold the whole arm but sit inside the body: they are looked at after a fall, and whenever the body is open.
   - Tighten any screw that turned, and find out why before walking again. The two M2 × 6 in the holder's rear only until their heads touch, no further: turned firm, they pull so hard at the thin plastic there that it can crack without any fall ([hollow/BUILD.md](hollow/BUILD.md#assembly), step 2). The same goes for two of the four in each link's seat: at the forearm roll servo the two on the side of the elbow servo's idler, at the wrist flex servo the two nearer to the round end (steps 5 and 8).
2. **Looseness at each horn.** With each servo off, rock its link gently by hand and look where it meets the horn. The link must not move against its horn, nor the horn on its shaft: that is a loose screw, a worn spline or a cracked horn. The small play that turns the horn with the link is the gears' own. Stage 2 looks at the same for the first time ([BRINGUP.md](BRINGUP.md#stage-2-the-arm-on-the-robot-on-its-stand)).
3. **Cables where they bend.**
   - Check the loop beside each joint, each tie 20 mm from a plug, and each plug: no worn insulation, no pull on a plug, no tie moved.
   - Check the arm's lead where it passes the roof opening.
4. **Printed parts.** No crack and no white stress mark at these places:
   - the upper corners of the mount's opening behind the servo;
   - the mount's upright, and the saddle with its hook behind the neck (its plug's tabs are inside, and looked at with its screws);
   - the round ends, the fork's two arms and the web of `elbow_to_forearm_roll`, above all the inner corners between the arms, the web and the servo's holder;
   - the top of the upper round end of `Rotation_Pitch_SO101`, round the horn's screws, and its neck;
   - the arm and round end of `forearm_roll_to_wrist`.
5. **The parking pad.** It is still glued, and still where the fixed finger meets it.
6. **The battery.** No cell is swollen.

**The program sums up its own runs** since the last inspection. `bash robot/stage.sh inspection` on the owner's PC shows it ([OWNER_TASKS.md](OWNER_TASKS.md#6-maintenance)), before the robot is opened. For this and for `inspected` afterwards the Duck is switched on, the stop pressed. It shows the hours, the warmest servo, how often each watch stopped the arm, beside how often before the last inspection, and each time the battery's voltage did. It says `LOOK AT THIS FIRST` for a servo that ran 5 °C hotter than before (call), for a watch that stopped it more often, and for a voltage stop. The walking script keeps the figures as it runs, whether or not a run is recorded, and `inspected` files them and starts anew. It counts runs of the walking script only.

**After any fall:** BRINGUP.md's rule applies. The stage stops, the robot is inspected, and stages 2 and 3 are run again, since the inspection takes the arm off its horn, and stage 1 before them if a foot switch's plug was pulled, the IMU moved or the mount taken out. In the inspection, the mount comes first ([inside the body](#inside-the-body)): its four neck screws and the two in the holder's rear, whether the servo moves in the holder (the two under it are reached only with the mount off, so the mount comes off if it does), the rear upper edge of the holder, the corners of the servo's opening beside its screws, the sides of the upright just above the saddle, the plug round the front neck screws, and the saddle behind the socket with its hook. In the strength check a hard fall can crack the mount there and stretch its screw holes ([hollow/STRENGTH.md](hollow/STRENGTH.md), simulation only).

- **A crack, a white mark, or a neck screw that turns without gripping:** the robot does not go on. The spare mount goes in ([how](hollow/BUILD.md#changing-the-mount)) with its own two brackets, four new M2 × 10 and four new M2 × 12, and the second plate is printed again ([spares](#spares-worth-keeping)). A stretched hole is not filled and not given a thicker screw.
- **The forearm link after every fall, even a soft one.** In simulation about one ordinary fall in seven cracks it, at one of the two inner corners where the fork's arms meet the servo's holder, the lower one first. Look along both with a lamp, the lower one while a thumb pushes the end of the lower arm towards the servo, which opens a crack there. How far the arms give says nothing: cracked right through, the link gives a sixth more than whole.
- **A crack in one of the two links or in the shoulder part:** the same. The forearm link has a spare ([how](hollow/BUILD.md#changing-the-forearm-link-and-the-shoulder-part)), and then the second plate is printed again. Of the wrist link there is none, and of the shoulder part none before that: such a part is printed first, from its plate's file with the rest deleted.
- **Nothing of the kind:** the screws are tightened as above. If the legs were out for the two rear neck screws, or a plug at the Pi was pulled, stage 1 comes now, the arm still off. Then the arm on, stages 2 and 3, and those after them: the walking program asks for all up to 5.

## Inside the body

The shell cannot pass the built arm, so whatever is inside is reached in this order. A stage's STOP that names a part inside sends you here.

1. Switch off and disconnect the 7.5 V supply or the stop's lead. With the robot on its stand, clamped and held down by its cord, take the arm off at the shoulder yaw servo, one hand on the arm until the last screw is out, and its two plugs out of that servo: the four M3 screws into the servo's horn from above, and the four into its idler from below with the flat ratchet of the [purchase list](WIRING.md#purchase-list). Then a strip of tape across that idler onto the servo's case: nothing else holds it, and it would fall into the body. The mount with that servo stays on the trunk. Last the cord comes off: it lies over the roof and the tail, and nothing may be opened or lifted under it.
2. The power switch off, open the tail and take both cells out of their holder, tape over their ends. Then the front off, and the roof, straight up. Off the stand now, on its side on a folded towel. For the Pi, take `body_middle_bottom` off as well, downward: the Pi lies on its floor.
3. Do what the STOP says. While it is open, look at the mount's four screws and its plug's tabs, at the trunk's two brackets (a crack would start beside a rear screw, most likely the inner one, where the upright leaves the base) with the plate under them, and at the rerouted cables. The mount's rear screws need the legs and the hips out ([CONVERSION.md](CONVERSION.md) step 4): only after a fall, or when the mount knocks.
4. The same pieces back in reverse, the two leads fed through the roof. The power switch off and the stop pressed, put the cells back as they were, their tape off, then close the tail and the front. If nothing comes on afterwards, or it goes off again: the cells out, and look along every wire that you touched, for a short makes the protection board cut off at once. Then the cells in and the charger for a few seconds: many boards stay off until then once the cells were out. If the Pi, the IMU or the foot switches were touched, run stage 1 now, with the arm still off: it tips the robot.
5. The arm back on its horn, as in [hollow/BUILD.md](hollow/BUILD.md) step 10. Then stages 2 and 3, because the shoulder yaw's zero is a new one.

## Calibrating the IMU again

Only if a start or a stage says that the IMU's calibration is missing. It means turning the robot over every side, which the built arm forbids. Take the arm off as [above](#inside-the-body), the shell staying on, and run stage 1. Then the arm goes back on, and stages 2 and 3 follow.

## Charging

When a stage or the program says "Charge the battery": the arm on its pad, the robot on its stand, the power switch off and the stop pressed. Then the Duck's own charger, at the socket where it always went in. The stand's cord may not lie over that socket or over the charger: loosen it there and lay it beside. If the charger's light stays dark, it sits behind the switch on this Duck: switch on, the stop still pressed. Stay in the room while it charges, and pull the cord tight again before the next stage. **Overnight** the robot stays on its clamped stand, the arm on its pad, the switch off, the stop pressed and its lead plugged in: unplugged, one pole at the robot is the battery's +.

**When the cells age** they give way more under the same load. If the voltage stops walks again and again on a full charge, they are due: the same kind of cell, both at once (DESIGN, "The original Duck"). Then stage 3 again and those after it, for it measures what a walk needs of the battery.

## The Pi: another address, another PC, a dead card

- **Another address.** The command that no longer finds the Duck says which of three things it is and what to type. The address is a line in `~/.so-duck/sitting.env` on the PC; the new one is in your router's list of devices.
- **Another PC.** The repository, Python and a key for the Duck are all it needs: a stage asks for the address once and fetches from the Duck what has passed. The walking policy's two files have to be copied there by hand ([OWNER_TASKS.md](OWNER_TASKS.md#5-bring-up)), and `so-duck-record` in your home folder is worth copying too: it holds the copy of the card, and the count of the parts' hours. What stage 2 found is on the Duck as well.
- **A newer version of this repository.** A stage from 3 on says before it changes the program on the Duck, and names the stages that would come again; Enter alone keeps the one that is there. `stage.sh walk` never changes it.
- **A dead card.** The program and the passes on it are gone, the hours of the printed parts are not: the PC has their count since the last command, and puts it back by itself.
  1. The arm off and the body open, as in steps 1 and 2 of [Inside the body](#inside-the-body), and `body_middle_bottom` off too: the Pi lies on its floor.
  2. On the PC, Raspberry Pi Imager: "Use custom", the file `sd_card.img.gz` in `~/so-duck-record/card-…`, a new card of the same size or larger. If there is only a `fallback-…` folder, the Duck's user could not read the whole card: start a session on this repository and say so.
  3. The card in, the body closed as in step 4 there, **the stop pressed and left pressed:** this is the card as it was before stage 1, and the seller's program starts by itself on it.
  4. All the stages from 1 on. Stage 1 finds the copy of the card and does not make another.

## Spares worth keeping

| Spare | Why |
| --- | --- |
| `neck_socket_mount` with `trunk_bracket_left` and `trunk_bracket_right`, and `elbow_to_forearm_roll` | On the [second plate](hollow/BUILD.md#printing), so they are there from the start. Walking uses the mount up, and a fall cracks the link most easily. When either goes in, the second plate is printed again: after four hours of walking in all the link and the shoulder part `Rotation_Pitch_SO101` on it are due as well |
| `forearm_roll_to_wrist` | 27 g, from the first plate's file with the rest deleted. What a fall loads (below) |
| The parking pad | Glued, so it is replaced rather than moved |
| One STS3215 of the 7.4 V kind (1/345), with its horn | Any of the arm's seven joints, or a leg's, takes it: the Duck's fourteen are all of that kind (DESIGN, "The original Duck"). The servos freed from the head are spares already, unless one became the arm's seventh (decision 6). Its number and its middle, before it is fitted, on the arm's own board as [the seven](BRINGUP.md#the-arm-prepared-off-the-robot) had them: `bash robot/stage.sh prepare left_knee`, or whichever joint it is for (`shoulder_yaw`, `shoulder_pitch`, `forearm_pitch`, `forearm_roll`, `wrist_flex`, `wrist_roll`, `gripper`; `left_` or `right_` with `hip_yaw`, `hip_roll`, `hip_pitch`, `knee`, `ankle`). A leg takes one of the head's old servos or a new one, not one that was prepared for the arm. Its horn goes on the tooth that brings the joint nearest to its place, for a leg nearest to its twin. Then its zero is a new one: stage 3 finds and stores a leg's when you say there that the servo is new, stage 2 the arm's; those after them follow. |
| One cable of each length in `hollow/BUILD.md` | The two hops over the forearm roll stage need cables of their own |
| Two blade fuses, 5 A | For the arm's lead. One that has blown means a cable that is bare somewhere: find that first. The holder is [inside the body](#inside-the-body) |
| The screws of the screw table | Small and easily lost |
| The follower arm's six unused parts | Already kept, so the follower can be rebuilt (BUILD_PLAN section 6) |

**Why spares at the joints.** In the falls simulated ([spikes/falls](spikes/falls/REPORT.md)), the largest torque through an arm servo's gears lies at a different joint from fall to fall. Over 64 falls it peaks at 22 N·m at the forearm pitch, about 11 times the stall torque. Shoulder pitch, forearm roll, forearm pitch, wrist flex and shoulder yaw are each the worst in some fall. No strength figure for the gears is known. So no single servo is singled out, and one spare covers any joint.
