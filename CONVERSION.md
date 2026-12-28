# Converting an existing Duck into the SO-Duck

This is the conversion guide of DESIGN 7.9: what comes off an Open Duck Mini v2, what moves into its body, what stays, and how to go back. It expands [BUILD_PLAN.md](BUILD_PLAN.md) section 7, the owner's step ([OWNER_TASKS.md](OWNER_TASKS.md#4-convert-the-body)).

**No Duck has been converted yet.** Every place and length here comes from the model and the spikes it names. Where the body itself decides, this guide says so.

## Before starting

- **No record is needed first.** The Pi's card, the leg servos' settings and the IMU are read afterwards, at stages 1 and 3 ([BRINGUP.md](BRINGUP.md#before-the-conversion-the-duck-as-it-is)). Take the Pi out with its card in it, and keep the card in. A check of the Duck as it walks now is optional ([what is lost without it](OWNER_TASKS.md#decisions-that-wait-on-no-one)).
- **The mount, with its servo.** All seven of the arm's servos are prepared now, in one go, as [BRINGUP.md](BRINGUP.md)'s "The arm, prepared off the robot" gives. The shoulder yaw servo (ID 40, its settings, 2048) then goes into the mount (`hollow/BUILD.md` step 2): it slides in from behind without its horn, which goes on afterwards, and the two screws under it are reached only while the mount is off the robot.
- **The program.** The SO-Duck's program passes its tests against the simulated bus ([gates](ROADMAP.md#gates)). Once the head is off, the Duck no longer walks on its old program.
- **The Pi switched off properly,** and this PC known to it while it is still easy to reach: `bash robot/stage.sh off`, with the Duck on and on its feet as always. It asks once for the Duck's user name and address, and changes nothing on it. The Duck has no stop yet, so where it says to press the stop, hold the robot by its body: the legs give way when its power goes off.
- **The battery** is disconnected for the whole conversion: the power switch off now, the two cells out of their holder at step 1. In upstream's design the holder is in the tail, behind `body_back`, with the protection board, the charger's socket and the switch. A robot that was bought may differ.
- **What this guide calls the shell** is upstream's four pieces: `body_middle_top` (the roof), `body_middle_bottom`, `body_front` and `body_back` (the tail).
- **To hand:**
  - the set of spacers to hold the Pi's expansion board down;
  - for the [independent stop](WIRING.md#the-independent-stop) of decision 9: its lead, already made for the servos' preparation, the XT60 pigtail with sockets, a WAGO 221-612, two 221-613 and the 16 AWG tails; and for a feed that is wired otherwise the spare 221-613, a further 221-612 and the round jack PRT-10288;
  - for [the arm's lead](WIRING.md#the-arms-lead): the servo cables, three WAGO 221-413, black 18 AWG wire, and the fuse holder with a 5 A fuse in it;
  - the hook-and-loop tape, for the Pi, the regulator and the speaker;
  - the heatsink for the Pi, and insulating tape;
  - the Duck's own charger, and a phone for the photographs;
  - for the mount and the trunk's two brackets: the brackets, eight M2 × 10 and eight M2 × 12, the thin cross No. 1 driver, the fine file (two ribs and two pads may need a stroke) and a folded towel, for the robot has no head to stand on and lies on its side or its back while it is open;
  - the plastic-safe thread-locker ([which](WIRING.md#purchase-list)), for the brackets' eight screws into the servos and for the leg screws that upstream's guide puts one on; and the paint marker, for the lines on those eight heads, which nobody reaches with the roof on;
  - the wire stripper, side cutters, a small flat screwdriver and cable ties;
  - a lamp, to look into the neck's socket; a strip of thin card 70 mm wide, for the tube that props the trunk; a box beside the opening, for the old neck servo; and the full bucket, by the door;
  - drivers for the Duck's own screws, as [upstream's assembly guide](https://github.com/apirrone/Open_Duck_Mini/blob/v2/docs/assembly_guide.md) uses them.

## What comes off

| Part | IDs | Afterwards |
| --- | --- | --- |
| The head, with its servos | 31 to 33 | Kept whole, so the conversion can be undone. The arm's seventh servo is a new one (decision 6). One of the four servos freed here, 30 to 33, is the fallback for it. |
| The neck servo, its two horns and the neck parts | 30 | Kept with the head. Its four screws are reused only if they are thread-forming M2 × 10. The eight that hold the two hip yaw servos from above are kept too: they are too short for the trunk's brackets. |
| The antennas with their two 9 g servos, the eyes and the projector | — | Stay in the head, unplugged at the Pi's expansion board (decision 5). |
| The speaker with its amplifier | — | Into the body (decision 5). |
| The Raspberry Pi with its expansion board, and the 5 V regulator | — | Into the body. |
| The cables that ran up the neck | — | Rerouted to the Pi's new place, uncut, their slack tied: the USB cable to the servo board (15 cm now), the IMU's four wires, the foot switches' wires and the regulator's feed. They reach, since the new place is nearer than the head was. |

The model counts 0.582 kg for the head that the arm and mount replace, and 0.745 kg for the arm, the mount and the two brackets. Nothing is weighed: the SO-Duck walking training scales the arm's mass, and every other body's, by 0.9 to 1.1 (DESIGN 7.12).

## Steps

1. **The cells out, and one phone photograph** of each place that is opened, before anything in it is unplugged: here the tail, at step 2 the head, at step 3 the body. The way back follows them. Open the tail, photograph the cells in their holder, which shows which way round they go, mark each + end's place in the holder with the paint marker, and only then take them out. **If it is a pack with a wire and not two loose cells,** which nobody has read of this Duck: unplug it, tape its plug, and wherever these pages say "the cells out", unplug it. If it has no plug, stop here, close the tail and say so: the wires cannot be changed on a live pack. Otherwise put insulating tape over both ends of each and lay them in a closed box of their own, away from metal and out of a child's or a pet's reach, as the small screws and the glue whenever you leave the table: a loose cell across a key or a screw burns. The two stay a pair: neither is ever used with another cell. No plug is labelled: the servo board's ports are interchangeable and every plug is keyed. Nothing is read for the builder ([OWNER_TASKS.md](OWNER_TASKS.md#taken-off-on-2026-12-10)).
   - If the front of the body is not free for the arm's cable once the shell is off (step 3), the cable takes the rear gap instead ([cable spike](spikes/cables/REPORT.md)).
2. **The head off its neck.** Open it, photograph it and unplug three groups: at the Pi's expansion board the antennas, the eyes and the projector, which stay in the head; at the Pi the cables that come up the neck, for the USB, the IMU, the foot switches and the regulator's feed, so that the roof passes over them; and the servo cable between the neck servo and the head's. Take out the Pi, the regulator and the speaker with its amplifier. The roof does not go over the head, so the head comes off first, at the horns of its pitch servo at the neck's upper end. The bare neck may stay on: in upstream's CAD it passes the opening in the roof with 1.8 mm on its left and 3.3 mm on its right.
3. **The shell off,** in the reverse of upstream's order: `body_front` and the tail, the roof straight up over the neck, then `body_middle_bottom`. The neck servo's front screws need the roof off, or lifted by at least 11.5 mm. The photograph of the open body is taken here. **Now look at the trunk's top plate before anything else comes off:** the mount and its brackets are made for upstream's `trunk_top`, one piece without a seam, 126 mm long, 101 mm wide and 41 mm high, with a square neck socket. Variants of it exist, one of them in two pieces. If this one has a seam across it, or holes and ribs round the socket that the [blueprint](blueprint/README.md) does not show, stop here and send the photograph. Nothing has been changed for good yet: with steps 3, 2 and 1 backward, by the photographs, the Duck walks as before. **So three more tries belong here:**
   - The roof over the mount with its servo, on the table, straight down: it passes with about a millimetre a side.
   - `body_middle_bottom` held up in its place with the Pi and its expansion board lying in it, behind the hips, as step 5 has it: nothing of the Duck's own is in their way.
   - The servo board: its two supply wires sit in screw terminals, or come from a round plug. Step 7 needs one of the two.

   If one of them does not hold, stop here too and send the photograph.
4. **The legs out, then the hips, and then the neck.** Lay the trunk on a folded towel. Both legs first, then the hips one after the other; a photograph before each step. In one piece a leg does not come out: below the hip a stub sits in the bearing of `trunk_bottom` ([worked out on upstream's CAD, not tried](spikes/mount_access/leg_out.txt)).
   - **The leg off its hip first.** Unplug the leg's cable at the hip roll servo, the upright one under the trunk's plate. **Draw a line with the paint marker across the fork and the horn in front of that servo:** the shaft can turn from now on, the fork fits its horn four ways round, and only the old one keeps the leg's zero. Then the four screws in front of the servo and the four behind it, which hold the fork to its two horns. The leg comes off outward, its foot switch's wires with it; ease the fork's two arms apart by hand if they catch on a screw's head. The front horn stays on its shaft. The one behind only sits there: a strip of tape across it.
   - **Two small screws at the back** of the hip roll servo, low down, 18 mm above that servo's lower edge: they hold it to `roll_motor_bottom`, which stays in its bearing. If the driver meets the battery's holder, lean it 5° outward. If that part comes out of the bearing later, push it back in, its two ears to the rear.
   - **The four screws of the hip yaw servo from above.** Look from below too: the pocket's floor has holes for four more, and whoever built the Duck may have used the two at the back. Nothing drops: the servo stands in a pocket of the trunk that is open to the front.
   - **Both plugs out of the hip yaw servo,** from above through the slot in the plate: the slot is closed in front, and the servo does not pass with a plug in it.
   - **The two servos, one on the other, straight out to the front,** the hip turned straight ahead first, or the lower one catches. On the left the bare neck's side plate stands in the way by half a millimetre: ease the hip outward there. The upper servo's back horn only sits there too: tape across it.
   - Then the other side. The neck servo's two rear screws are reached only this way. In the model, each hip yaw servo's case stands 0.7 to 2.3 mm from the socket wall on those screws' axes ([mount spike](spikes/mount_access/REPORT.md)). Then take out the neck servo and the neck parts, as `hollow/BUILD.md` step 1 says, **and with the servo the cable that fed it, at its other end too**: a plug left hanging there would be live in the closed body. **Now look into the empty neck socket and at the plate round it, with a light:** a crack there is easy to see today and hidden by the mount and its brackets later. If there is one, the arm does not go on ([what then](OWNER_TASKS.md#only-if-something-is-found)). If a leg's cable was plugged into the neck servo, that leg goes straight into the servo board at step 9.
5. **The Pi and the parts kept into the body.**
   - The provisional place is the pocket behind the hips: 32 × 67 × 12 mm, centred at x −78 mm in the trunk frame ([WIRING.md](WIRING.md)). The [support replay](spikes/handoff/REPORT.md) passes with the electronics centred there. The alternative front location for the regulator is optional; the lights stay in the head. See [the conversion gate](OWNER_TASKS.md#4-convert-the-body).
   - It lies on the shell's floor, `body_middle_bottom`, where step 3 tried it. In upstream's CAD it has 62 mm of height. Only if it did not fit, send a photograph: the builder gives another place from it and the earlier ones ([OWNER_TASKS.md](OWNER_TASKS.md#only-if-something-is-found)).
   - Stick the heatsink on the Pi's processor, the largest black chip, while the expansion board is off. If the board then does not sit on its header, leave the heatsink off: stage 1 loads the Pi and says whether it is needed. Probably not: the policy uses one of the Pi's cores now, where the seller's program kept two busy and the Pi reached 82 °C.
   - Then the Pi is fixed to that piece, on the table, and goes up with it at step 9.2. Its cables are plugged in at step 9.1.
   - Hold the expansion board down on the Pi with the four spacers and their screws at the corners, never by its header alone: it once worked 5 mm loose and cut off the IMU. If the 11 mm spacers keep it from going right down on its header, leave them out, and put folded card between the boards at the corners instead. A cable tie round both boards holds them together either way, and tape under the Pi holds it to the shell ([WIRING.md](WIRING.md#the-pis-place)).
   - The regulator, the speaker and its amplifier go beside the Pi, each on a patch of the same tape, their own wires as they are, and tape over any bare terminal of theirs: the Pi's pins are 10 mm away ([WIRING.md](WIRING.md#the-speaker-the-eyes-and-the-projector)).
   - The regulator feeds the Pi, and through its expansion board the speaker, as before. Stage 1 loads it harder than the program does (WIRING.md).
6. **The cables in the body.** Route the originals to the Pi's new place. Their slack is tied at step 9.1, once they are plugged in; the foot switches' wires are out with the legs and follow at step 9.1. Never cut one: the way back needs it. The IMU stays where it is in the body; only its wires change.
7. **The independent stop and the arm's lead,** at the servo board. WIRING.md has both step by step: [the stop](WIRING.md#the-independent-stop) in the board's + wire, where it cuts every servo and nothing else, and [the arm's lead](WIRING.md#the-arms-lead) from the same connectors. No original wire is cut. Their connectors come near the neck socket, below the trunk's plate and not in the Pi's pocket. Tie them loosely for now, and for good after step 9.1, when the mount, the hips and their plugs show what room is left; what is over of the arm's lead too. Leave the two ends that go outside loose.
8. **The mount, with its servo, into the neck socket** (`hollow/BUILD.md` step 3, its first part), while the legs and the shell are still out: straight down until the saddle behind the plug lies on the trunk's block, then four M2 × 10, the rear pair reached only with the hip yaw servos out. The rest of the arm is built on the table and goes onto it later, after stage 1 has passed (`hollow/BUILD.md` step 10). The mount's holder wall was trimmed in CAD on 2026-12-11 so that the shell goes over it: 1.0 mm a side for a straight move, computed only ([BUILD_PLAN.md](BUILD_PLAN.md) section 4, [mount spike](spikes/mount_access/REPORT.md)). The shell itself goes on at step 9, after the legs. The [installation check](spikes/mount_access/INSTALLATION.md) gives the modelled tool, cable and Pi clearances for this sequence.
9. **The legs back in, and the shell.**
   1. The hips and the legs, step 4 backward, and with them the trunk's two brackets: the four screws that hold each hip yaw servo from above now go through a bracket first, and two more go from it sideways into the mount (`hollow/BUILD.md` step 3, its second part). Nothing is forced: with all of them home the mount does not move when it is pushed by hand, and the trunk with it does. Then what the legs left open: both legs' servo cables, one of them the cut one with the arm's signal. **At the Pi all four groups that step 2 unplugged,** with `body_middle_bottom` held or propped close under the trunk, for the USB cable is 15 cm long: the USB, the IMU, wire by wire as in the photograph, the regulator's feed, and both foot switches, left to left. **Then tie for good what was left loose:** the lever connectors near the neck socket, what is over of the arm's lead, and the slack of the Pi's cables and of the foot switches' wires, clear of the hips as they turn, with enough of it left for the shell's floor to come down a hand's breadth again. And tie the stop's pigtail to the foot of the mount, 30 mm below where the roof's opening will be, its plug free above: once the roof is on, no hand gets there.
   2. `body_middle_bottom` with the Pi, up from below.
   3. **One minute of power before the roof goes on,** for what would otherwise mean opening it all again. Plug the stop's lead in, press the stop, and leave it pressed, so that no servo gets power. Look at the lever connectors once more (WIRING.md). **Pull the servo board's USB plug at the Pi:** the Pi still starts the seller's walking program by itself, and that takes hold of the legs. The [bucket and the rule for smoke](BRINGUP.md#rules-for-every-stage) count from here on. Take the tape off the two cells, put them in as the photograph shows them, and the power switch on.
   4. The Pi's light has to come on, and to stay on. If nothing comes, or it comes and goes off again: the switch off, the cells out, and look along every wire that you touched, for a short makes the board cut off at once. Then the cells in again, each + at its mark, the switch on, the stop still pressed, and the charger for a few seconds: many protection boards give nothing after the cells were out until they have seen one. Cells that lay for some weeks are [measured before that](MAINTENANCE.md#charging). If the light goes off once more, it is a short, and the charger stays out until it is found. If it never comes, the wire to the regulator comes after the stop. **First the switch off and both cells out,** for the battery's + is live with the stop pressed too. Then put that wire before the stop, as WIRING.md's step 2 of the stop says, and begin again at 3.
   5. **Half a minute of the arm's lead,** with the neck's old servo on its end, on a box beside the opening, its horns free. Hands off the legs, release the stop: nothing moves, and that servo stays cold and does not smell. Then press the stop. A lead with + and − turned round ends this one, which is needed only on the way back, and not the arm's seven. If it gets warm or smells: the switch off, the cells out, and the lead put right.
   6. The switch off again, as the Duck always was, the cells out, taped, **the stop's lead unplugged,** the old servo off the arm's lead, and the USB plug back in the Pi. **Look at the 5 A fuse:** blown, the lead was turned round or shorted, however cold the servo stayed. A wire of it that is only loose shows at stage 3.
   7. The roof straight down over the mount. As it comes down, feed the two loose ends through its opening: the arm's lead in front of the mount's upright, 111 mm of it outside, and the stop's plug behind the mount.
   8. Plug the stop's lead in again, the stop pressed. See that the power switch is off, put the two cells back, their tape off, then close the tail and the front. From here on nothing inside the body is touched: every plug that bring-up moves is outside it.
10. **Bring-up begins.** Nothing but that minute of the Pi and that half minute of the lead is powered during the conversion. The arm gets its first power in the stages, the Pi's is stage 1 of [BRINGUP.md](BRINGUP.md): the Pi alone, the robot on its [stand](spikes/stand/REPORT.md), made before this. Its IMU rows check the BNO055 after the move.

## What stays

- **The legs:** their ten servos (IDs 10 to 14 and 20 to 24), their chains and the servo board.
- **Power:** the battery, its protection board and the power switch.
- **Sensors:** the IMU, in its place, with its calibration file, and the foot switches.
- **The body:** the trunk and the shell.
- **The configuration:** `~/duck_config.json`, extended for the arm.
- **The seller's program on the Pi:** left as it is. The SO-Duck's program is installed beside it, and only the automatic start of the old one is switched off.

## What is added

- **The arm:**
  - the mount in the neck socket, and the trunk's two brackets that carry its load;
  - the arm's seven servos, IDs 40 to 46 ([hollow/BUILD.md](hollow/BUILD.md));
  - the arm's own lead, its power taken after the stop and its signal from the servo board (WIRING.md).
- **The parking pad,** glued to the roof.
- **The independent stop.**
- **The SO-Duck's program**, a fork of upstream's runtime (decision 7).

## Going back

- **The hardware, in reverse.**
  - The arm, the mount and the trunk's two brackets come off. The legs and the hips have to come out for that, as in step 4, and get their own eight screws back.
  - The head and the neck servo go back with their own IDs, 30 to 33, which the arm never used.
  - The leg's original cable and the original + and − wires go back in their places at the servo board.
  - The Pi and the speaker go back into the head with their original cables, as the photographs show.
  - If a head servo became the arm's seventh, it is set back to its old ID first.
- **The program.** The robot program's [install steps](robot/INSTALL.md) have the way back to the seller's program: its automatic start switched on again, and the SO-Duck's program left idle. Stage 1's copy of the SD card is the last resort.
- **The legs' calibration** is unchanged by the conversion and by the bring-up, as long as each leg went back line to line onto its horn (step 4), but for the zero of a leg joint whose servo or horn you changed. Stage 3 files the leg servos' settings before it writes the return delay, so that can be set back too.

## Not settled yet

See the [roadmap](ROADMAP.md#gates), under what only hardware can settle.
