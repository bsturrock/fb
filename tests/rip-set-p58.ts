// Plan 16 (p60): BL-F15-rip's and BL-F17-clubWin's scenes as registered from p58 to p59 (B in the three-point 0.35 m
// outside A and 2 m apart, both firing out at the snap at 3.3 s), on which the p55-p58 tests of the rip, the club, the
// pace, the ride and the club's tracked defects (tests/block-defects.test.ts, their captures) are built. p60 put both
// registered scenes on the wide start and the charge; these keep the tests on the set they were built on.
import type { FixtureDef } from '../src/sim/fixture';
import { blockScene, contested, LATE_SLIDE_RIDE, MID_SLIDE_RIDE, NEWER_SET, type BlockMan, type BlockSceneOpts } from '../src/sim/fixtures/blocking';
import { registered } from '../src/sim/fixtures';
import { BLOCK_STRIKE_V5, GAZE_V1, HANDS_V10, LEAN_IN_V5, LEAN_IN_V6, withGaze } from '../src/sim/controllers/block';
import { CONTEST_V2 } from '../src/sim/block-base';

const SNAP = 3.3;
/** A in the two-point set, holding at 0.5 (as the BL scenes' `setIn(hold(0.5, 'under', undefined, BLOCK_STRIKE_V5, CONTEST_V2), 'two-point', 'offense', 3.3)`) */
const A: BlockMan = { effort: 0.5, intent: 'hold', hands: 'under', profile: withGaze(contested(undefined, BLOCK_STRIKE_V5, CONTEST_V2), GAZE_V1), leanIn: LEAN_IN_V6, stance: { kind: 'two-point', side: 'offense' }, fromS: SNAP };
/** B in the three-point, rushing at 0.6 (as `setIn(drive(0.6, 'over', undefined, BLOCK_STRIKE_V5, CONTEST_V2), 'three-point', 'defense', 3.3)`) */
const B: BlockMan = { effort: 0.6, intent: 'drive', hands: 'over', profile: withGaze(contested(undefined, BLOCK_STRIKE_V5, CONTEST_V2), GAZE_V1), leanIn: LEAN_IN_V5, stance: { kind: 'three-point', side: 'defense' }, fromS: SNAP };

/** BL-F15-rip as registered p58-p59 (the rip at 4.0 s, HANDS_V10, LATE_SLIDE_RIDE, 10 s). */
export const RIP_P58: BlockSceneOpts = {
  id: 'BL-F15-rip',
  title:
    "Rip, the slide late, at the film's pace: the edge rush's set (A holds at 0.5, B rushes at 0.6 shaded 0.35 m to A's outside, the snap at 3.3 s, the point 6.4 m behind A; 10 s) on HANDS_V10, A's slide held to 0.4 m/s (LATE_SLIDE_V2), so B gets a man outside him; from 3.9 s B winds his right up 40 cm out of his shoulder and over it and clubs A's left arm at 4.15 s, knocking A about 0.2 m to his right and his left shoulder about 15 deg forward; B dips his left shoulder and runs the corner at 4 m/s, rips his left up through A's left armpit, lifting the arm, is past at 4.48 s; A beaten turns and chases him (LATE_SLIDE_RIDE), his left hand on B's side for a moment, then trails and loses touch; B runs on at up to 6 m/s over the point (5.52 s) and on, braking (p58; p57 the club 21 cm out, past 4.65 s, the point 5.79 s 0.6 m wide of it; p55 at 4.6 s, past 6.2 s, the point 8.05 s)",
  A,
  B: { ...B, rips: [{ atS: 4.0, hand: 'left' }] },
  sepM: 2,
  offsetX: 0.35,
  durationS: 10,
  ...NEWER_SET,
  toeOut: true,
  handFight: HANDS_V10,
  point: { x: 0, behindM: 6.4, space: LATE_SLIDE_RIDE, roomM: 8 },
};

/** BL-F17-clubWin as registered p58-p59 (the club and run at 4.0 s, HANDS_V10, MID_SLIDE_RIDE, 10 s). */
export const CLUB_WIN_P58: BlockSceneOpts = {
  id: 'BL-F17-clubWin',
  title:
    "Club and run, the club wins alone: BL-F15's set (A holds at 0.5, B rushes at 0.6 shaded 0.35 m to A's outside, the snap at 3.3 s, the point 6.4 m behind A; 10 s) on HANDS_V10 against a quicker slide (MID_SLIDE_RIDE: A slides at up to 1 m/s, where BL-F15's rip is stopped); from 3.9 s B winds his right up wide and clubs A's left arm at 4.15 s, his left shoulder dipped, and runs the corner off it with no rip (RipRequest.clubRun): past at 4.87 s, at the point at 5.83 s; A knocked aside, beaten, turns and chases; nobody falls (p58)",
  A,
  B: { ...B, rips: [{ atS: 4.0, hand: 'left', clubRun: true }] },
  sepM: 2,
  offsetX: 0.35,
  durationS: 10,
  ...NEWER_SET,
  toeOut: true,
  handFight: HANDS_V10,
  point: { x: 0, behindM: 6.4, space: MID_SLIDE_RIDE, roomM: 8 },
};

/**
 * A capture taken on one of these scenes as registered p58-p59 (`<fixture>~p58@<tick>`): `asCaptured(cap, asP58)`, the
 * scene as then registered (with the registry's layers, `registered`) in place of the definition `d` is of.
 */
export function asP58(d: FixtureDef): FixtureDef {
  const o = d.id === 'BL-F15-rip' ? RIP_P58 : d.id === 'BL-F17-clubWin' ? CLUB_WIN_P58 : null;
  if (!o) throw new Error(`asP58: ${d.id} was not moved by p60`);
  return registered(blockScene(o));
}
