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

## What exists to build on (to be confirmed by step 0)

- Supported players that run, cut and stop from clips; ragdoll tackles and falls (G, L1-L4, HC).
- A carried ball: the carry pose and placement (`src/sim/carry.ts`, `src/lab/football.ts`), rules and a referee
  that ends a play on a tackle (`src/sim/rules.ts`).
- Blocking one on one (`src/sim/controllers/block.ts`): rip, club, bull, the edge hold, a throw clock, two rep
  results (ball out, blocker driven to the point).
- Roles `runner` and `defender`; controllers scripted per fixture. No ball in flight, no throw, no catch, no
  quarterback, no formation, no per-player decisions. Fixtures so far hold 2-4 men.

## Faked on purpose

- The ball in the hand is attached, not gripped. A throw is a release on a ballistic arc to a spot; no throwing
  motion beyond a posed arm. A catch is the ball within reach of the receiver's hands at the right time: it
  attaches. No hand physics, no tips, no interceptions.
- One route (run to a spot and turn), one coverage (trail the receiver), one drop (straight back). No play calls,
  no penalties, no audibles, no film study.
- Each rusher is paired with one blocker for the whole play. No stunts, doubles or switches.

## Steps (one builder, one step per round, each a lab link)

0. **Map** (read only, cheap): what a play needs against what exists; whether two block reps side by side
   interfere; cost per tick with 11 men. Output: this section corrected, and the step sizes.
1. **Eleven men and a snap.** A formation fixture: everyone set, one snap time, everyone starts. Linemen run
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
