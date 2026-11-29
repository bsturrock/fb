# 16. Blocking

Status (2026-11-17): the rough first slice is in the lab (palm push, block controller with its engaged state, the `BL`
scenes), the base and the punch are built; what was built, the owner's rulings, the tracked defects and the lab links
are in the [handoff](../handoff/plan16.md). The contest decides movement and the men stand flat-footed (2026-11-18);
outstanding is the user's lab look, then item 3.

## What a viewer should see (user, 2026-11-17, after the first lab look: "as a start this looks ok")

- **Load low, explode up and forward**, the punch leading that effort. Arms in at the chest, loaded, then both hands
  explode out together, low to high, aimed at the centre of the chest (the chest pads), and drive in and up. The punch
  is the main weapon of the block.
- **The punch is timed.** "Can't extend and then make contact, needs to extend and hit chest with high impact": the
  hands land while the arms are still extending, never straight arms first that then close.
- **Inside control wins.** Whoever gets the centre, inside hand position has the leverage and generally wins. Inside
  leverage should "meaningfully push back the opponent and sort of lift them up off their feet (not literally) so
  they are easier to push": the loser is stood up and driven up and back.
- **Violent.** "They are punching in the chest and trying to drive their opponent up and back."
- **Feet behind him, leaning in** (third look, 2026-11-18: "the stance is really the problem... they need their
  feet under them to support, particularly the 'losing' man; in real life no way they would be standing"). His
  drawing: each man's line runs from the helmet down the back to the hips, then away from the other man to feet
  planted behind the hips; the two men make an A, heads and hands meeting, feet far apart. Not hips back with the
  feet out in front. Built (`LEAN_IN_V1`), but shallow and tall: see the handoff.
- **Feet flat on the ground, an athletic base** (second look, 2026-11-18: "a real problem"). No standing on the toes
  with the heels up, no tiptoe foot behind. Helmets touching is fine. Forearms through each other: better, still a
  problem.
- **A stronger base, not a wide one.** Close legs with bent knees right under the hips cannot withstand a block; but
  feet under the hips is good, "maybe slightly wider, not super wide". A foot goes back to brace when the push calls
  for it, not as the standing pose.
- **Two entries.** From a three-point stance (very low to high); and from running (the play developing, next-level
  blocks): still load low with the legs and explode low to high, less pronounced, since he is already moving and more
  upright.
- A man with both feet off the ground can be right in a situation but generally should not happen.
- **Dynamic, later.** Several punches, re-punching for inside position, sweeping the other man's hands,
  re-establishing position; a block sustains, but it is not one move into a static hold. Not to be built yet; the
  block must not be designed as a single action that cannot be re-punched.

Nobody falls unless genuinely overpowered. Not yet: shed moves, getting round, pass-rush choices, a ball.

## Direction

- **Rough and end to end first**, then polish what looks worst in the lab, together with the parked footwork queue
  (plan 15) and the parked tackle list.
- **Legs stay posed** (user). Where a pushed man must resist from his feet, a rule reads the planted feet.
- **A behaviour a brain can pick** (user: each player eventually gets an internal state machine). Own controller kind,
  small request, simulation rules keyed on the player's own state. No selection logic until asked.
- Arms in the existing three stages (authored source pose, one task, one final pass); no per-case guards.
- The men are held apart at arm's length by their hands, not chest to chest (from the probe).

## Left

1. **The base: done** (`BASE_V1`, `BASE_V2` on `BL`; see the handoff). A man resists what his planted feet give and
   steps a foot back when the push needs it.
2. **The punch as a strike: done** (`BLOCK_STRIKE_V1` on `BL`; see the handoff). Load, a strike timed to land on bent
   arms mid-extension, then the drive; restartable. Its poses still come from the stance, hinge and ready-hands
   requests; the user's animations replace them when they arrive.
   **Next: flat feet and an athletic base** (user's second look). Bar (user): a man "can be on the balls of their
   feet but can't read as tippy toes"; and the stepping is "tons of tiny tip toe steps", so: no step when he is not
   displaced, then committed steps of real length. `FLAT_V1` is in, flag off (feet placed so the shin stays inside
   the ankle's range, a block-scoped step trigger with a dead zone); its flip for `BL` is **parked** (worktree
   `.scratch/p34/parked/`) for two reasons, which are the two steps left here:
   a. **Done, flag off** (`e3720a7`): `BASE_V3` holds the centre of pressure inside the touching soles plus the
      ground point under his centre of mass (a heel up to 3 cm and 10 deg counts as bearing), and `ATHLETIC_V1` is a
      stance derived from the leg geometry (load thigh 45 deg, shin 23 deg, trunk 30 deg, hips 0.82 m, hips 1.23 m
      apart). In the probe the even scenes stand flat 98-100 % of the time with 0-1 steps in 9 s.
   b. **Left: giving ground.** The flip of flat + athletic + `BASE_V3` is parked (worktree `.scratch/p35/parked/`):
      a flat base gives 70-140 N m behind him, a hard push asks 650-1200, and a man whose weight goes behind his rear
      heel has no backward step (the flat rule keeps the foot's home ahead of where it stands), so he leans back
      40 deg like a plank for 0.7 s and falls (`-F7` A, `-F2` A, `-F3` both, `-F4` A). The rule is right: he cannot
      hold that from where he stands; he must give ground. So: when the needed pressure leaves his soles backward he
      is stood up (hips rise) and takes committed steps back, pushing off and landing on the ball then settling
      flat, until his feet are under him again, then anchors. He falls only when the steps cannot catch him.
      **Decision:** `-F7`'s bar changes from "stands where he is" to "is driven back on his feet and stays up";
      standing still against a push four times his base was only ever possible on the old toe brace.
   c. **Third attempt parked too** (`37182f8` flag off: `GIVE_V1`, a 0..1 level of how far the demand is past the
      base, raising the hips and cutting his drive; worktree `.scratch/p36/parked/`). No variant passes: with the
      rise, the even scenes fall; with stepping experiments, heels go back to 17-20 cm. What blocks it is the
      tipping model, not a parameter: the supported body rotates about its centre of mass, so a hit swings the hips
      forward over planted feet, the heel lifts, and the sole base reads 0; the striker's own reaction (about 900 N
      for 0.1 s above his centre of mass) is more than a flat base returns; a flat rear foot behind the hips needs
      an almost straight leg; and the shared pose and stepping keep a toe landing on tiptoe, re-step it, and block
      the foot that must re-anchor.
   d. **Change of approach, agreed by the user 2026-11-18: the contest decides movement.** A planted, flat man in
      his stance is anchored upright; what the punch and push do to him is move him (hips driven back, a burst at
      the first collision, then he anchors), not tip him; how far and fast comes from a contest rule (the hit, effort,
      who is lower; inside hands in item 3); his feet follow his hips with the flat step rule; he falls only when
      the contest overpowers him or his steps cannot keep up. Legs stay posed. `BASE_V3`'s tipping clamp is not
      used for this. **Done and on for `BL`** (`CONTEST_V1`, with flat feet and `ATHLETIC_V2`; see the handoff).
      Outstanding: the user's lab look.
3. **Inside hands and the contest.** The winner gets under and stands the loser up: the loser's posture rises and
   what he can resist drops, so he is driven up and back. The big move happens at the first collision (user): the
   loser is knocked up and back in a burst, then anchors and fights back; later pushing is usually slower and
   smaller, sometimes large in a mismatch. Not a constant-speed push for the whole scene. Both men aim for the centre of the chest, so they compete for the inside lane:
   who is inside is decided by who got there (timing, reach), not set per fixture as `under|over` is now. This is
   also the answer to forearm through forearm: one man's hands inside, the other's outside. The contest's advantage
   comes from inside hands and being lower; push strength from effort rather than requested speed; the loser gives
   ground in choppy steps and, overpowered, leans to a real fall. **Done in part, p45, on for `-F9`/`-F10`** (see the
   handoff): the lane goes to whoever's palm is nearer as they close, the inside man's hands go inside with the
   elbows in and the other's go onto his shoulders; forearms no longer cross. The outside man loses a third of his
   capacity, so the inside man wins the hit: the loser is stood up, knocked back in a burst, anchors and gives a
   little more. **p46, same two scenes:** the winner stays low under the stood-up loser while his hands are on,
   both men's hands stay on, the knock-back is a burst that ends (anchor by 1.3 s, about 0.6 m). **p47:** the
   outside palms ride up onto the shoulder tops. **p48, flag off:** the lane called once a strike is thrown, folded arms
   holding as a frame, a hit held only while the palms push, a strike from the load's gap; **p49:** six of the older eight
   flipped to that set (the handoff's p49 entry). Open: `-F3`/`-F4` under the full
   set (a steady 2.4 m drive with no anchor; parked, see item 7); a re-arm from folded arms; what an inside man's hands do when the man who beat him holds him off
   past his reach (`-F11`, a question for the user); give-ground steps and the lean to a fall.
4. **Entries** (the three-point start comes **before item 3**, at the user's request: "from three point stance into
   load => explode, really getting that low to high action into the chest"): a three-point stance start (very low
   to high) and a run-in (less pronounced load, more upright), as scenes. "Stances are different for offense vs
   defense" (user): stance is a per-player request with a side. Offense three-point: wide flat base, small stagger,
   knees about 90 deg out over the toes, hips about level with the shoulders, back flat, head up, straight down arm
   with fingertips under the facemask and a light hand, off forearm across the thigh. Defense three-point:
   sprinter-like, hips above the shoulders, weight forward on the hand (front knee about 90 deg, not past: he must
   be able to lift the hand), heel-to-toe stagger, narrower, heels up, off hand cocked. Set two-point (offense):
   wide, flat, knees out over the toes, hips sunk, chest and head up, hands ready in front. Fire-out: stay low,
   hands straight to the chest plate inside the shoulders, a short first step (overstriding stands him up), hips
   roll forward and up at contact, then short choppy steps with the feet kept under and behind him. References:
   the handoff's "To resume" 3. These poses need the knee well over the toe on a flat foot, more than the ankle's
   25 deg: the same limit that keeps the lean-in tall. Done through p44 (see the handoff): both three-points, the
   two-point's own feet, the fire-out, the hit, from p45 the landing on a pitched trunk, from p47 the run-in (`BL-F11-runIn`); left: knees out over the
   toes (p49: the two-point and the defense three-point toed out; the offense three-point needs an ankle roll), the defense front knee at 90, weight on the down hand.
5. **Polish** in the handoff's defect order, with the footwork and tackle queues.
6. **Milestone:** lab review by the user after 1 and 2, again after 3 and 4.

7. **The continuous hand fight** (user, 2026-11-22: research first, then design agreed, pass-rush scenes first).
   Today one hit decides a block. Research: main checkout `.scratch/research/block-shedding.md` (techniques;
   sub-second timings there are estimates) and `.scratch/research/film/blocks-frame-log.md` (six one-on-one reps
   at 10 fps from one practice video; private reference, never commit). What they give: the rusher defeats the
   hands first (swipe, chop, club), then clears (rip under, swim over); each move answers a blocker's state (lean,
   hands wide or high, feet stopped); a punch takes 0.1-0.2 s, a swipe takes the hands off 0.1-0.4 s, a re-fit
   about 0.1 s, arm-over to clear 0.3-0.5 s; exchanges cluster in the first 0.5 s and again at 1.5-2 s with a
   lock between; no static lock lasts past about 2 s; the loss comes from the arm going over the shoulder, not
   from a lost push. Design:
   - Each hand has its own state: on or off; where (chest inside, shoulder outside, on an arm); pushing or not.
   - The defender beats a hand, then clears past that shoulder. The blocker re-fits a knocked hand inside, keeps
     one hand home while the other strikes, sinks and hops back against a bull rush, re-punches to win the inside.
   - A beaten blocker turns his hips and rides his man past; he is lost for good bent past about 45 deg with his
     hips behind his feet and his hands trailing. A rep ends on separation or with the blocker still on.
   - Moves are requested per scene; choosing them waits for the player brains.
   - **Space, not a man-lock (user, 2026-11-24).** The defender is trying to get to a point in space (the
     quarterback's spot, a gap, the ball); the blocker is defending that space from him, staying between him and
     the point. Engagement follows from that; it is not the premise. A rep is won or lost by whether the defender
     gets to the point. Every scene today pairs two men on one line with each other as the only target. This comes
     in with step c ("past him" needs a where; the blocker's mirror footwork) and the pass set after it; the user
     chose the re-punch (b) first and no pass-protection set before angles exist.
   - The swipe (user, 2026-11-24, after p50): "a bit robotic and short: more fluid, larger motions". Done in p51;
     the same bar applies to every later hand move (wind-up, long eased arc, follow-through, the body in it).
   - **The two sides want different things from their hands (user, 2026-11-24, after p52).** The defense's
     re-punch is to push the lineman back and break his grip; the offense's is to re-establish a good hold on the
     inside of the chest. p52's re-punch is symmetric (either man "wins the inside"); p53 gives the hands a side
     (`HANDS_V7`: the offense's holds, the defense's strike; `-F13-rePunch`).
   - **How much a lineman may hold** (NFL Rule 12-1-3, 12-1-6, 12-1-7; the video rulebook's wording, the rest from
     officiating guides). The test is *material restriction*, not hand position: a blocker may not use hands or
     arms to restrict a defender or change his path (grab or tackle, hook, jerk, twist, turn, pull to the ground),
     inside the frame or outside it. In practice a grip on the chest plate with the hands inside the frame, the
     blocker's feet staying in front and the defender still square to him, is the legal, normal block; cloth in
     the hands is not a foul by itself. It becomes holding when the defender gets off the blocker's centre (a
     shoulder past, turning away, separating) and the hands keep him: so the hold must let go, or be re-fitted
     inside, the moment he is leaving. Not holding: a defender's rip that pins the blocker's arm; no effort to get
     away. The defender may push, pull and ward off a blocker with his hands on the way to the ball or runner
     (push-pull, club, arm-over are legal); he may not hold a blocker who is not in his way. Neither side may
     thrust or keep a hand on the face, neck or helmet (so the outside palm beside the neck, parked in p52, is a
     foul as well as a look).
     For the sim: the offense's inside hand *has a hold* (it resists the defender separating or slipping off, as
     well as pushing); a hold exists only inside the frame with the defender in front, is broken by the defender's
     hands (chop, club, a strike that stands the blocker up), and is given up when the defender is past; a hold
     kept outside those conditions is recorded as holding, for the rules later. The defense's hands never hold:
     they strike to move him back and to break holds.
   Steps: (a) per-hand states, a swipe and a re-fit, straight on, in a pass-rush scene (p50-p51); (b) the
   re-punch, the inside changing hands (p52; it stops the drive, turning it back needs (d)), then with sides: the
   defense's strikes the blocker back and breaks his holds, the offense's re-establishes them inside (p53,
   `-F13-rePunch`); (c) rip and swim around a shoulder (the defender off the blocker's centre line: the first of
   blocking from angles; the hold's front rule and the `holding` meter first matter here); (d) the beaten
   blocker's recovery and the final loss. It should also give `-F11`'s beaten inside man and `-F2`'s folded arms
   something to do, and the mismatch drive (`-F3`/`-F4`, parked in p49) its time structure.

   **Step c design (2026-11-28; the user is away and gave the go to build it unseen and judge it in the lab:
   rip before swim, the point a quarterback's spot about 7 yd behind the blocker, the rusher shaded outside, one
   scene the rusher wins and one he loses, falls shown to him).** What the code assumes today (mapped at
   `6b3f4cd`): each man's facing, drive, strike gap, lane and contest line are all the centre-to-centre line to
   his man; the only sideways motion is matching the other man's sideways speed; a target is a player, never a
   place; `squareInFront` cannot fail while both men turn to face each other; a lost block has the man chase his
   man again; there is no result of a rep.
   - *c1, the point.* A block request may carry a ground point. The rusher (defense) with a point drives at the
     point, not at the blocker's centre: the blocker is what is in his way. The blocker (offense) with a point
     keeps himself on the line from the rusher to the point, at his set depth off the rusher, by sliding
     (a position servo across the line, committed flat lateral steps, no crossing feet, no skate), facing the
     rusher. The centre-to-centre contest line stays; it is the sideways part that is new. Two facts per pair,
     read against the blocker-to-point line: how far the rusher is *off the blocker's centre* (half-man is about
     a shoulder's half width) and whether he is *past* (his hips level with the blocker's along that line). A
     hold's front rule reads them: off the centre or past, the hold is given up within its 0.12 s or counts as
     holding. A rusher who is past or free runs to the point and stops there; he does not turn back to chase the
     blocker. The summary gets the rep's result when a point is set: when the rusher was past, when he reached
     the point (within 1 m), his closest approach. Scene `BL-F14-edgeRush`: no hand moves; the rusher works the
     outside edge at speed, the blocker mirrors and stays in front.
   - *c2, the rip.* A per-scene request like the swipe and the re-punch, thrown from half-man: the far hand
     chops or clubs the blocker's near arm (the existing swipe), the near shoulder dips under his pad level, the
     near arm drives low to high up through his armpit (the path built on the blocker's seen shoulder and elbow,
     wound up, eased, followed through, the body turning toward the point: the p51 bar), lifting his arm: that
     push ends and its hold breaks. Then the rusher's shoulder goes past the blocker's and he runs to the point.
     Fails against a blocker still square on him (no half-man: the arm has no armpit to go through) or one who
     re-fits inside and slides in front again. Scenes: `BL-F15-rip` (the blocker's slide is late; the rusher
     clears and reaches the point; `holding` near 0) and `BL-F16-ripStopped` (the blocker mirrors, re-fits, the
     rusher is still in front at the end).
     **c1 and c2 built, p55** (the handoff's Now section). As built: the rusher's sideways drive is his drive
     at the point plus a pull toward the edge; the rip is the inside arm, the chop the outside hand; the blocker
     who stops it reads the rip and slides harder (no one slide setting gave both scenes).
   - *c3, the swim,* the same over the shoulder after a chop that drops the near arm; costs the rusher his
     low position while his arm is up.
   - Not in c: what a beaten blocker does about it (turn and ride, step d); choosing a move from the blocker's
     state (brains); a pass set; more than two men.

   **What the film changes (2026-11-28; 46 clips cut by the user, all rusher wins, read frame by frame; main
   checkout `.scratch/research/film/passrush/SYNTHESIS.md`; distances about +-30 %).** After the snap, in film
   against `-F15`: first contact 0.7-1.1 s (sim 1.5); a rip past the blocker 1.2-2.1 s (sim 2.9); the
   quarterback reached 2.4-3.5 s at 5-7 m/s after the clear (sim 4.75 s at about 3.5 m/s); a chop or club
   0.15 s from load to hit (sim 0.6); the rip arm up in 0.15-0.3 s.
   - *The rip is a dip and a turn,* not a chop first: 0.1-0.7 s after contact, from 0.3-0.7 m outside the
     blocker's centre (the sim's offsets are in range), the near shoulder drops 15-40 cm to about his belt line
     while the trunk turns 60-90 deg toward the quarterback in 0.15-0.3 s; the near arm rises from belt height
     under his arm to head height or over his shoulder; the far arm swipes or stabs wide just before (0.2 s) or
     only balances. He passes 0.2-0.4 m from the blocker's shoulder and runs straight at the quarterback.
   - *The slide:* outside foot first, 2-5 lateral steps of 0.3-0.6 m, one every 0.2-0.45 s, feet never crossed,
     base 1-2 hip widths, little depth. He loses square, weight on the outside foot, hands low, late or one
     straight arm, leaning over his toes, feet stopped on his punch; an overset tackle is crossed inside.
   - *Hands do not sit on a chest for seconds* except in a true lock (1-3 s, three clips). The first punch is one
     hand about as often as two; hands are stripped in 0.15-0.45 s or slide from chest to waist.
   - *The beaten blocker* (step d) turns 45-90 deg within 0.2-0.4 s and runs with the rusher, riding him with a
     hand on his shoulder, back or hip for 0.3-2 s and trailing 0.5-1.5 m; often folded at the waist; sometimes
     lunges. He almost never falls (one of 46, one more to a knee).
   - *The bull rush* (not built): elbows bent, helmet at the blocker's chest, the blocker walked back 1-4 m at
     1-2.5 m/s in 3-5 stumbling steps with his trunk 10-25 deg back, never anchoring; usually the end of a
     1-2 s path. This is `-F3`/`-F4`'s missing time structure for the losing case.
   - *The swim* in film is an upright arm laid over at shoulder height in 0.25-0.4 s against a blocker already
     lunging, the near hand pressing his arm, shoulder or helmet down first; no chop seen. Spins: 270 deg in
     0.4 s, 0.1 s after the first punch.
   - For the line and the play, later: help arrives 0.5-1.0 s after a man is beaten; double teams, chips and
     twists are common; the quarterback is 5-7 yd deep and steps up or aside; a sack is 0.4-0.6 s from first
     hand to stopped and 0.8-1.0 s to the ground, usually a wrap from behind or the side.
   Order from here: (1) done, p57: the rip scenes at the film's pace; (2) done in part, p57: the beaten blocker
   turns, rides for 0.3 s and trails (left: his fold at the waist, a longer ride, a rusher who passes under the
   arm, not beside it; the slide's cadence is the shared stepping model's); (3) the swim as filmed; (4) the bull
   as the losing mismatch.

   **What a blocker's win looks like** (second study, 2026-11-28: a sample of about 60 of 657 further clips;
   tackle and guard wins, the whole line from fixed high cameras, sacks; `passpro/SYNTHESIS.md`, see the handoff).
   - The set depends on when contact comes: a hand-down rusher 1.7-3 m away arrives in 0.35-0.75 s and is met
     with 0-2 steps or none; only a stand-up rusher about 3 m wide (contact 1.1-1.3 s) gets the 3-4 step kick
     slide (0.3-0.5 m a step, 1.5-2 m of depth in 0.8 s). A guard never slides: 0-1 step, contact 0.1-0.5 s.
   - Hands are a staggered jab, the near hand first and the other 0.05-0.3 s after, on the chest or near
     shoulder, arms 70-90 % out, never locked, re-placed at most once.
   - He gives 0.3-0.6 m in the first 0.3-0.7 s, then sits and widens and gives under 0.3 m in the next 2.5 s. No
     hop back. (Open: whole-line clips have interiors bulled back 2-4 yd; not seen on the two watched blockers.)
   - The lock lasts 1.2-3.4 s and is ended by the BALL, not by a rusher stopped for good: out in 1.1-1.5 s
     (quick), 1.8-2.6 s (normal), 3.1-3.4 s (deep). Late in a long rep he turns his hips 25-60 deg and rides the
     rusher wide. He almost never puts him on the ground.
   - The line: a shallow, lopsided cup (tackles 2-4 yd back at 2 s, about 1 yd deeper than the guards; one end
     often sinks 3-5 yd while the interior holds within 1-2 yd); doubles come after a stalemate at 1.4-1.8 s;
     backs chip at 0.5-1.0 s; pockets fail to twists and extra rushers, not to edge speed. A shotgun quarterback
     stands 4.3-5.8 yd deep and barely drops.
   - The sack: from behind or the side, no gather, a lunge; first hand to the ball arm, then a wrap. A wrap at
     the hips or legs has him down in 0.3-0.8 s, one around the upper body leaves him up 1.6-2.4 s; he folds,
     never stiff; a second man arrives 0.2-1.5 s later; the beaten blocker stands by.
   What this adds to the order, after (3) and (4) or before them if the user prefers: (5) a scene the blocker
   wins as filmed (staggered punch, give half a metre and sit, lock, ride wide) ended by a throw clock per scene
   (no quarterback is needed for the clock itself); BL-F16 is the nearest now and ends with nothing deciding it.
   Still missing from film: a clean bull rush anchored by a tackle (unread `1v1s` 014 and 101 are candidates),
   foot detail (high cameras do not show it), run blocking (two folders, unread).

   **User's lab review of p54-p57 (2026-11-29).** (1) The club is OK but too small: the arm does not get out.
   It is a wide swipe or punch that knocks the lineman to the side, and should read as one. (2) BL-F16 (the rip
   stopped) looks good, but the blocker regains the rusher only with his position, never with his arms: his
   hands stay wide around the rusher and do not come back onto him. (3) BL-F14 is not a helpful rep: a strafe
   in contact, nothing more. (4) The re-punch (BL-F13) is OK, still robotic, moving the right way.
   Decided from it: p58 = the club's wider arc with the blocker visibly knocked aside (1), and the blocker's
   hands re-fitted inside after a stopped move (2). p59 = BL-F14 rebuilt as the blocker's win as filmed (item
   (5) above: staggered punch, give and sit, lock, ride wide, a throw clock ending it), which answers (3).
   Then the rip under the arm and the chaser's fold, the swim, the bull.
   **p58 built (1) and (2)** and a club that wins alone (`BL-F17-clubWin`; the user: a club can win a rep
   outright, more often it is a setup): the handoff's Now section.

   **Third film batch (2026-11-29, 50 clips; `batch3/SYNTHESIS.md`).** The user: where film and his words
   differ, the film wins; and compare the lab with the film after each round (a ranked gap list sets the next
   step).
   - The blocker's first punch is one-armed: the outside hand at 0.6-1.5 s, 80-90 % out, on the near shoulder
     or chest; the second hand 0.1-0.2 s later in some reps, 0.4-1.2 s in others. After a stopped move the
     same hand comes back in 0.1-0.3 s, one hand at a time, never a two-hand reset.
   - Model for the blocker's win (`1v1s` 014): a stand-up rusher on a speed arc leaning 40 deg, held on
     straight arms for 2.7 s, the tackle giving under 0.5 m, no sit or hop, the ball out at 4.6 s.
   - *The bull* (user: "basically push them back into the qb; they will never really beat their man in the
     traditional sense", then "they might shed also"; the film decides). Its win is the blocker walked back
     into the quarterback's spot, the rusher still on his chest; sometimes a late shed. So a rep needs a second
     result: the blocker driven back to the point. Build from how `pass rush references` 14, 16, 20, 23, 31,
     42 and 03 each end; re-read those endings first. Not on film yet: a bull a tackle anchors.
     Re-read (`bull/notes-bull-endings.md`): of seven, four end with the rusher still on and the blocker's
     back driven into the quarterback (14, 16, 42; in 23 he peels inside at the end and wraps him), two with a
     late shed 1.1-1.6 s after contact taking about 0.4 s (31 a near-arm swat and hip turn, 03 push-pull then
     rip), one stopped only by a double team (20). From contact: a drive at 1.3-2 m/s for about 2 s, the
     blocker's back at the quarterback at 1.7-2.1 s, the hit at 2.1-2.6 s. Hands and helmet land together
     inside the blocker's arms, trunk 25-45 deg, pads below his; the blocker goes back in 4-6 short
     heel-dragging steps, trunk back 10-35 deg, hands up on the rusher, never both feet off the ground.
   - Sacks: low wrap on a still quarterback down in 0.6-0.7 s, on a moving one 1.0-1.3 s, an upper-body hug
     1.5-1.6 s; an arm to the ball arm first, the wrap 0.2-0.5 s later; a second man 0.3-0.8 s after.
   - Run blocking, both folders: figures too small for hands, pad level or feet. Timing only: inside contact
     0.1-0.5 s, edge 0.55-1.4 s; defenders moved 0.5-1 m in 2 s; edge blocks are upright two-hand stalemates
     with the defender turned, not driven; a double has a man down in about 1 s. Needs tighter film.

   **The lab against the film (2026-11-29, first pass; `compare/p58.md`, stills and reusable scripts beside
   it).** Gaps, worst first: (1) every rep started face to face 2.4 m apart with a 1-2 m/s shuffle, where film
   has a diagonal charge from 1.5-3 m wide at 3-6 m/s; (2) `-F14` a lockstep sidestep; (3) the rusher is slow
   through the move (`-F17` past 0.72 s after the club; film 0.25-0.3 s at 5-7 m/s); (4) no dip: his shoulder
   is 4-8 cm under the blocker's when the rip arm rises, film 15-40 cm and before the arm; (5) first contact a
   symmetric two-hand clinch on bent arms, both trunks 31-35 deg, film one hand first on a long arm; (6) the
   blocker's base 0.25-0.4 m, film 0.7-1.0; (7) `-F16`'s winning blocker walked 3 m back, film under 0.5 m;
   (8) `-F16` a bear hug with nothing ending it. Right already: the club on a reaching arm, the rip's own
   speed, the beaten blocker's turn, the hands coming back one at a time.
   **p59** rebuilt `-F14` against (1), (2), (5), (6), (7) and added the throw clock for (8) (the handoff).
   **p60** did (3) and (4) on `-F15`/`-F17` (wide charge, pace through the move, the dip) and gave `-F14`'s
   kick slide its steps; `-F14`'s long, low hold is parked (the handoff).
   **p61** fixed the elbow flip as the rip ends and built the bull (`-F18`) with the rep's second result (the
   blocker driven to the point); the handoff has what is wrong in it.
   **Second pass (after p60):** closed: the approach, the base, the kick back, the dip, the time past after the
   club. Worst now: (a) `-F14`'s hold is frozen 5.5-7.9 s: no counter, the rusher's legs neither trail nor
   churn; (b) `-F16` not rebuilt: head-on start, the blocker walked 3.15 m back (film under 0.6), torsos merged
   4.6-5.35 s; (c) the snap stance: the blocker in a 43 deg run-block crouch, the rusher his mirror (a pass set
   is upright); (d) first contact and the club still read as a clinch (helmets touching, bent arms); (e) the
   rusher stays pitched 41-51 deg for 0.6 s after he is clear; (f) the beaten blocker trails 1.85-2.3 m, a
   hand on 0.15-0.23 s (film 0.5-1.5 m, 0.3-2 s); (g) reps end with both men slack, no release or peel-off;
   (h) no quarterback or pocket.
   **The club must move the man** (user, 2026-11-29, from the lab: the blocker is not knocked; "should sort of
   knock them to the side / off balance, even if it's just slightly"). As built the struck arm is carried
   0.45 m and the shoulder turned 30 deg for 0.3 s, the body shoved 600 N for 0.12 s; his hips and feet do not
   react. Wanted: his hips and trunk shifted to the side by a visible amount, one recovery step with the near
   foot, a larger and longer turn; the body's shift at the club measured before and after.
   **Order from here:** p62 = the club's knock on the blocker's body (small; `-F15` and `-F17` both gain);
   then `-F16` from wide with its anchor (b); life in `-F14`'s hold (a); the pass-set stance (c); the bulled
   blocker stood up (parked patch) and the late shed; a longer ride (f); the swim; a first counter. The
   comparison is rerun every second round (cost). Builders: effort high; extra-high only for a stuck cause.

Later (user, 2026-11-22): blocking from angles, not always straight on (every scene now has the two men square to
each other on one line). And, from an earlier version of the sim: a blocker engaged on one man reaches a hand out
to another defender who comes near; double teams; switching off one man to block another. These need angles and
the player brains.

Each is flag off first, then on, full-checked (`CLAUDE.md`). Later, when blocking meets a ball carrier: a blocker role
and the rules (`progressStopped`).

## Acceptance (viewer rules)

- Hands on the other man's chest or shoulders, not through him; elbows and shoulders anatomically possible.
- Feet: plan 15's rules (short steps, no gallop, a foot down when pushed, no foot inside the other man).
- An even match stays up for the whole run; the overpowered man gives ground before he falls, and falls as a ragdoll.
- No skate, snap or energy from nowhere; G, L1, L2 and RH byte-identical; existing L3, L4 and HC summaries
  byte-identical until a flip step says otherwise.
