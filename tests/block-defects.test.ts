// Plan 16 (p58), tracked defects (rule 5) the club's flip reached: mechanisms its moved trajectories run into, each on a
// full-state capture a little before it (tests/data/state; how to capture: tests/README.md). Each test pins the defect
// present in its captured state and fails once the defect is gone from it (it then becomes the fix's test, with its fault
// twin). The twins: the same state under HANDS_V9 (the rip's own chop in place of the club).
import { describe, expect, it } from 'vitest';
import type { FixtureDef } from '../src/sim/fixture';
import { HANDS_V9, type BlockHandFight } from '../src/sim/controllers/block';
import { BL_SCENES, blockScene, type BlockSceneOpts } from '../src/sim/fixtures/blocking';
import { registered } from '../src/sim/fixtures';
import { asP58, CLUB_WIN_P58 } from './rip-set-p58';
import { asCaptured } from './runs';
import type { Simulation } from '../src/sim/simulation';
import { pace } from './runs';
import { loadState, resumeState } from './state';
import { jointQuats, qAngle, SNAP_RADPS } from './visible';

/** B's joints turning faster than the visible meter's snap (rad/s between ticks), to `toS`: each as `t joint rad/s`. */
async function snaps(sim: Simulation, toS: number): Promise<string[]> {
  const B = sim.byId.get('B')!;
  const out: string[] = [];
  let prev: { rep: string; q: ReturnType<typeof jointQuats> } | null = null;
  while (!sim.done && sim.t < toS - 1e-9) {
    sim.stepTick();
    await pace();
    if (!B.pose) continue;
    const Q = jointQuats(B.pose);
    if (prev && prev.rep === B.representation)
      for (const [jn, q] of Object.entries(Q)) {
        const w = qAngle(prev.q[jn], q) / sim.def.solver.outerTickS;
        if (w > SNAP_RADPS) out.push(`${sim.t.toFixed(3)} ${jn} ${w.toFixed(0)}`);
      }
    prev = { rep: B.representation, q: Q };
  }
  return out;
}

/** `snaps`, and when B's rip ended (s; NaN if it did not) */
async function snapsEnd(sim: Simulation, toS: number): Promise<{ snaps: string[]; endT: number }> {
  let endT = NaN;
  const ev0 = sim.events.length;
  const out = await snaps(sim, toS);
  for (const e of sim.events.slice(ev0)) if (e.type === 'handRipEnd' && e.playerId === 'B' && Number.isNaN(endT)) endT = e.t;
  return { snaps: out, endT };
}

/** BL-F15-rip as registered */
const F15 = BL_SCENES.find((s) => s.id === 'BL-F15-rip')!;

/** A BL scene (as registered, or as p58-p59 registered it: tests/rip-set-p58.ts) with the registry's layers (`registered`), both men's hand fight `F` in place of its own. */
const withHands = (F: BlockHandFight, o: BlockSceneOpts): FixtureDef => {
  const R = registered(blockScene(o));
  return {
    ...R,
    players: R.players.map((p) => {
      const c = p.controller as { profile: { id: string; handFight: BlockHandFight } };
      return { ...p, controller: { ...p.controller, profile: { ...c.profile, id: c.profile.id.replace(c.profile.handFight.id, F.id), handFight: F } } } as typeof p;
    }),
  };
};

describe('plan 16 (p58), the club: tracked defects (rule 5)', () => {
  // RIP_END_REST_ELBOW_FLIP. BL-F15-rip (p60: from wide, HANDS_V13 with the dip): B's rip lifts A's arm at 4.525 s and his
  // palm is over A's shoulder at 4.650; he is past at 4.746 and his rip ends with the block at 4.750 while his left hand
  // is still high from the lift (palm 1.24 m up); his left arm goes from the rip's reach to the arm's rest and in its
  // fourth tick there its elbow swings round 0.47 m (shoulder 90 rad/s at 4.817 s, the visible meter's one supported snap
  // in the scene). Without the dip (HANDS_V12) it swung round in the first tick (119 and 65 rad/s at 4.750 and 4.767 s);
  // p58's run (from 0.35 m outside: 83 and 81 rad/s at 4.517 and 4.533 s, its rip ended at 4.479) was the same. Reached
  // by the moved trajectory: on HANDS_V9 (p57) he ran 0.2 s past the lift before his rip ended and his hand was down.
  // Twin: the same state (captured at 4.667 s, the arm lifted, 0.08 s before the rip ends) under HANDS_V9 (the rip's own
  // chop in place of the club, its run at 4 m/s, no dip): its own rip end at 4.754 and the same flip (153 rad/s at 4.817).
  it('RIP_END_REST_ELBOW_FLIP present (BL-F15-rip from 4.667 s): B\'s left shoulder snaps within 0.12 s of his rip\'s end, as registered and under HANDS_V9 (twin: not the club, not the run\'s pace, not the dip)', { timeout: 120000 }, async () => {
    const cap = loadState('tests/data/state/BL-F15-rip@280.json.gz');
    const flip = (o: { snaps: string[]; endT: number }): void => {
      expect(o.snaps.filter((x) => x.includes('leftShoulder')).length).toBeGreaterThanOrEqual(1);
      // (within 0.12 s of the rip's end, as p58's pin had it: 4.48-4.6 s, the end at 4.479)
      expect(o.snaps.every((x) => x.includes('leftShoulder') && Number(x.split(' ')[0]) > o.endT && Number(x.split(' ')[0]) < o.endT + 0.12)).toBe(true);
    };
    flip(await snapsEnd(await resumeState(cap), 5.4));
    flip(await snapsEnd(await resumeState(cap, { def: withHands(HANDS_V9, F15), variant: ['players.0.controller.profile', 'players.1.controller.profile'] }), 5.4));
  });

  // WIND_UP_ELBOW_WHIP. BL-F17-clubWin as registered p58-p59 (HANDS_V10; tests/rip-set-p58.ts; p60 moved the scene to the
  // wide start, where B's right shoulder turns at most 44 rad/s in the club, and BL-F15-rip's under 36: no registered
  // scene reaches the whip now, the mechanism is unchanged, and this capture keeps it pinned): the club's wind-up goes
  // from B's palm in front of his chest to 40 cm out beside his shoulder along the swipe's curve, which passes within about 22 cm of the shoulder; his arm folds and its
  // elbow swings round 0.40 m in one frame (his right shoulder 74 rad/s at 4.000 s, the visible meter's one supported snap
  // in the scene). The same whip in BL-F15-rip (0.26 m, 51 rad/s at 4.000 s) stays under the meter. Twin: the same state
  // (captured at 3.85 s, before the wind-up) under HANDS_V9, the rip's own chop (7 cm wound up, 0.07 s): his right
  // shoulder at most 35 rad/s, no snap. A fix, the wind-up swept round the shoulder (parked: its moved trajectories make a
  // man fall), takes it to 24 rad/s.
  it('WIND_UP_ELBOW_WHIP present (BL-F17-clubWin from 3.85 s): B\'s right shoulder snaps in the club\'s wind-up, not under HANDS_V9\'s chop (twin)', { timeout: 120000 }, async () => {
    const cap = loadState('tests/data/state/BL-F17-clubWin~p58@231.json.gz');
    const on = await snaps(await resumeState(cap, { def: asCaptured(cap, asP58) }), 4.4);
    expect(on.filter((x) => x.includes('rightShoulder')).length).toBeGreaterThanOrEqual(1);
    expect(on.every((x) => Number(x.split(' ')[0]) > 3.95 && Number(x.split(' ')[0]) < 4.1)).toBe(true);
    const v9 = await snaps(await resumeState(cap, { def: withHands(HANDS_V9, CLUB_WIN_P58), variant: ['players.0.controller.profile', 'players.1.controller.profile'] }), 4.4);
    expect(v9).toEqual([]);
  });
});
