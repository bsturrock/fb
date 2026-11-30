# Plan 17 handoff: the first play (in progress)

Plan: `docs/open/17_First_Play.md`. Branches `prereq-ladder` and `model-integration`, both pushed.

## Now (2026-11-29, after p62)

- **p62 (`82b5551`, `024c72f`, `7915873`): the `PL` family, five men through the shape of the play with no
  ball, and the sack probe.** Not yet seen by the user. Checks MAIN `.scratch/p62/{s1,s2c,s3b}`, all PASS
  (781 tests; `s3b` is the baseline; `final-compare.txt`: every older fixture byte-identical, only PL 3/3
  new). Nobody falls in the skeleton.
  - *The family:* `src/sim/fixtures/play.ts`, appended last in `allFixtures()`; `PL` gets the layers `BL`
    gets (`OPT_IN`, `FALLS`), its own rows in the check (`scripts/check/lib.ts`), and is scoped into the
    tests that list families. Lab: `cosmetic.teams` (offense red, defense blue), `cam=wide`, `follow=<id>`.
  - *`PL-F1-skeleton`* (snap 3.3 s; tests `tests/play.test.ts`): the tackle and the end run `BL-F14`'s rep
    (wide charge, kick slide, hands at 4.0 s, the blocker holds to the end) with the rep's point where the
    quarterback sets and its clock at his release time; the quarterback back-pedals 3.2 m/s for 1.45 s, set
    by 5.1 s about 6.4 m deep, his right arm gestures 5.3-6.3 s; the receiver runs 5.5 m/s to 10.75 m, stops
    at 6.0 s and has turned by 6.75 s; the corner back-pedals 0.4 s, turns and trails about 1 m inside.
    Every man has role `defender` (no carry pose, brace or contact prep; no ball drawn).
  - *Wrong in it, worst first:* (1) the throw is not a throw (the forearm comes up in front of the chest);
    (2) the back-pedal is choppy, about 7 steps a second of 0.42 m, arms hanging (the procedural gait above
    0.8 m/s; a turn-and-run drop was tried and rejected: his back to the defense, a 180 deg spin in place);
    (3) the receiver's turn is a pivot in place; (4) the corner runs alongside, he does not react.
  - *`PL-F2-sackProbe-side` and `-behind`* (a standing man with the runner role, a tackler on the registered
    wrap from 4 m at 4.5 m/s): from the side he goes down (contact 0.68 s, ragdoll 1.78 s, down 2.75 s:
    pulled forward and down, the tackler on top); from behind the wrap holds and the pair spins, nobody down
    by 5 s; from the front (not registered) the tackler bounces off. At 4.0 m/s side and behind both go
    down, at 5.0 both hold. **A sack happens sometimes, not reliably: it needs its own finish** (a pull down
    from the side or behind) before step 6.
  - *Cost:* five men 14.2 ms a tick mean, 16.9 p95 (a two-man rep 6.8 / 9.3; real time is 16.7); shape
    queries 1728 mean, 2170 max of the 4000 budget. A long locked wrap is the dear case: `-behind` reversed
    reaches 4493 in one tick (over budget, tracked). Eleven men will not run in real time as things are.
  - Lab: `?fixture=PL-F1-skeleton&cam=wide&speed=0.5&t=3.0`; the throw
    `?fixture=PL-F1-skeleton&cam=wide&follow=QB&speed=0.25&t=5.3`;
    `?fixture=PL-F2-sackProbe-side&cam=oblique&speed=0.25&t=0.6`;
    `?fixture=PL-F2-sackProbe-behind&cam=oblique&speed=0.25&t=0.6`.

## To resume

Next is step 2 of the plan, the ball as its own state (held by a holder id, in flight on an arc, dead),
separate from role; the quarterback is the holder from before the snap; one release time feeds the arm, the
ball's launch and the rep's clock. New fields `declare`d and assigned only in PL (the state captures). One
Opus builder at high effort, one step a round, one full check per commit that changes sim, fixtures or lab.
