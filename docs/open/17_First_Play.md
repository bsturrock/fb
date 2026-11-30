# Plan 17: the first play (ruled 2026-11-29, see the end; step 0 next)

## Why

Plan 16 polished one rusher against one blocker to film numbers while no play exists: no snap, no quarterback, no
throw, no catch. At that depth per feature a game is years away (user, 2026-11-29: "the scope of this is so
massive, it's going to take forever to get a working game"). `CLAUDE.md` already says it: build rough and end to
end first, polish what looks worst afterwards. This plan goes back to that. Plan 16 is frozen where p61 left it
(its "Order from here" is the polish backlog, not the next work).

## Goal

One pass play that runs from the snap to the whistle, rough, small-sided, watchable in the lab as football:
5 blockers, a quarterback and 1 receiver against 4 rushers and 1 defender (11 men). Every outcome reachable:
complete and tackled, incomplete, sack.

## What exists to build on (step 0 map, 2026-11-29; file:line evidence in MAIN `.scratch/p62/map.md`)

- **Movement:** supported players run, stop and turn in place by velocity requests from time-keyed script
  segments. No "go to a point" outside the block controller. A back-pedal exists only at 0.8 m/s (procedural
  gait; the run clip plays within 30 deg of travel); a cut at speed has no fixture. Neither has been looked at.
- **The ball is a drawing, not a thing:** the carry pose on the right forearm of whoever has role `runner`
  (`pose-runtime.ts:102`), cosmetic, no state, no holder, no fumble. Step 2 is new state.
- **The referee judges one fixed `runnerId`** (ground contact under defensive influence, progress stopped,
  sideline). It can whistle a tackle after a catch and a sack once the runner id follows the ball holder and
  the man really goes down. Incomplete has no code. A play module beside `rules.ts` is simpler than bending it.
- **`Role` (`runner` | `defender`) is four jobs in one bit:** carry pose, brace and contact prep against the
  other role, the referee's opponents, the lab palette. A play needs team and ball holder as separate things.
- **Controllers** (script, coachedEntry, wrapAttempt, block) are fixed at build, as is each man's `focus`.
  Nothing changes a controller mid-play; the wrap starts at t=0 with no start gate. Needed: a composite
  controller (block until the rep is won, then wrap; trail until the catch, then wrap).
- **Tackling** reads no role and pursues a live target, but no fixture takes a standing man to the ground with
  a pursuing tackle (`L3-F6-hold`: a standing wrap holds, nobody falls). A sack is unproven.
- **Block reps** are pair-by-target with no `A`/`B` in sim code (only in the BL scene builder). The point and
  the throw clock are fixed request fields rebuilt each tick, and each man's rep state is in the snapshot: a
  moving point (the quarterback) and a clock from a real release are small edits. After a rep the men only
  stand or run to the point.
- **Scale:** the largest fixture is 3 men. Closest-surface observation runs every player pair, all colliders,
  every substep: 1 pair now, 10 at 5 men, 55 at 11. No tick-time evidence above 3 men
  (`scripts/probe/p13-ticktime.ts`).
- **Traps for a new family:** about 20 assertions in 12 test files pin the opted-in families by regex, and
  `ball-carry.test.ts` rejects a carry profile outside L3/L4/BL (mechanical edits); any unconditional new field
  on `Simulation`, `PlayerRuntime` or a controller breaks all 73 state captures (`declare` and assign only in
  PL); the default 8 x 6 m practice area ends a deep play as out of bounds; no wide camera.

## Faked on purpose

- The ball in the hand is attached, not gripped. A throw is a release on a ballistic arc to a spot; no throwing
  motion beyond a posed arm. A catch is the ball within reach of the receiver's hands at the right time: it
  attaches. No hand physics, no tips, no interceptions.
- One route (run to a spot and turn), one coverage (trail the receiver), one drop (straight back). No play calls,
  no penalties, no audibles, no film study.
- Each rusher is paired with one blocker for the whole play. No stunts, doubles or switches.

## Steps (one builder, one step per round, each a lab link)

0. **Map**: done (above).
0b. **The skeleton and the two unknowns**: done, p62 (`docs/handoff/plan17.md`). Found: five men cost about
   twice a two-man rep and fit a frame, barely; the existing wrap drops a standing man only sometimes (step 6
   needs its own finish); the back-pedal and the throw gesture read poorly (polish list). It was: the `PL` family registered; `PL-F1`, five men
   moving through the whole play with no ball (the rep with a fixed point, the quarterback's scripted drop and
   set, the receiver's run to a spot and turn, the defender trailing), a wide camera, tick time measured; and a
   probe scene: does the existing wrap take a standing man to the ground. Shows how the drop, the route and
   five men read before anything is built on them.
1. **Eleven men and a snap** (after step 7, by the ruling below). A formation fixture: everyone set, one snap time, everyone starts. Linemen run
   their existing reps side by side. Finds the many-men problems first (speed, reps colliding).
2. **The ball as its own thing.** States: held (by whom, which hand), in flight, loose, dead. Flight is an arc
   under gravity. The carried ball that exists becomes the `held` state.
3. **Quarterback.** Takes the snap, drops back, sets, releases at the throw clock to a target spot. The throw
   clock that ends block reps becomes the real release.
4. **Receiver and catch.** Runs to the spot; ball within reach attaches, he becomes the runner. Else incomplete,
   ball dead on the ground.
5. **Defender.** Trails the receiver, tackles him after the catch with the tackle that exists.
6. **Sack.** A rusher whose rep is won (past his blocker, or the blocker driven to the point) runs at the
   quarterback and tackles him. The point of every block rep becomes the quarterback, not a spot.
7. **Whistle.** The referee ends the play on tackle, sack or incompletion; the result is in the summary.
8. **Brains.** The per-role scripts above gathered into one small state machine per role (the user's player
   brains, 2026-11-17), so a play is a formation plus roles, not a hand-written script.

Then, each its own plan: a run play (handoff, run blocks); downs and a drive; a user-controlled player; 22 men.

## Process for this plan

- Old families stay as they are: G, L1, L2, RH byte-identical; L3, L4, HC and BL untouched unless a step says so.
  The play is a new fixture family (`PL`), opt-in, so nothing old moves.
- Lighter steps for new play code: one full check per step when it lands (not flag off then on as two rounds),
  since no old fixture can reach it. Rules 5-11 of `CLAUDE.md` stand (twins for failures, visible bar, storage,
  one headless browser).
- The bar for this plan is "reads as a football play", not film numbers. Anything that looks wrong but does not
  stop the play goes on a list; polish starts when step 7 runs.
- Cost (user, 2026-11-29): one Opus builder at high effort, no parallel agents, no film reading, no
  lab-against-film comparison until the play runs. A fresh session per round.

## Risks

- **Many men.** Nothing has run more than 4. Tick cost and contact chaos with 11 are unknown: step 1 exists to
  find out early. If 11 is too slow, the first play is 3 against 2 (blocker, quarterback, receiver; rusher,
  defender).
- **Block reps assume two men alone.** Lanes, the point and the charge are per pair; neighbours may collide.
- **A sack is a tackle on a standing man who is not a runner.** The tackle code may assume a moving carrier.
- **Size.** Guess: 8-12 rounds to step 7. Re-estimated after steps 0 and 1.

## Rulings (user, 2026-11-29)

1. Go: plan 16 polish is frozen, the play is built. Individual parts are polished later, from what looks worst
   in the play.
2. **3 against 2 first** (blocker, quarterback, receiver; rusher, defender): the whole chain snap to whistle
   with five men, steps 2-7 in that scene. Step 1 (11 men) moves after step 7, as the widening.
3. Lighter checks for the new play family, as under "Process".
