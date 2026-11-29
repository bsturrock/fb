// Plan 16 (p58), tracked defects (rule 5) the club's flip reached: mechanisms its moved trajectories run into, each on a
// full-state capture a little before it (tests/data/state; how to capture: tests/README.md). Each test pins the defect
// present in its captured state and fails once the defect is gone from it (it then becomes the fix's test, with its fault
// twin). The twin shows the club is not the cause: the same state under HANDS_V9 (the club over by then).
import { describe, expect, it } from 'vitest';
import type { FixtureDef } from '../src/sim/fixture';
import { HANDS_V9, type BlockHandFight } from '../src/sim/controllers/block';
import type { Simulation } from '../src/sim/simulation';
import { FIX, pace } from './runs';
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

/** BL-F15-rip as registered, both men's hand fight `F` in place of its own. */
const withHands = (F: BlockHandFight): FixtureDef => {
  const R = FIX('BL-F15-rip');
  return {
    ...R,
    players: R.players.map((p) => {
      const c = p.controller as { profile: { id: string; handFight: BlockHandFight } };
      return { ...p, controller: { ...p.controller, profile: { ...c.profile, id: c.profile.id.replace(c.profile.handFight.id, F.id), handFight: F } } } as typeof p;
    }),
  };
};

describe('plan 16 (p58), the club: tracked defects (rule 5)', () => {
  // RIP_END_REST_ELBOW_FLIP. BL-F15-rip (HANDS_V10): B's rip lifts A's arm at 4.321 s, he runs at 4.446 and is past at
  // 4.475, and his rip ends with the block at 4.479 while his left hand is still high from the lift (palm 1.3-1.4 m up);
  // his left arm goes from the rip's reach to the arm's rest and its elbow swings round 0.38 m in one tick (shoulder 83
  // and 81 rad/s at 4.517 and 4.533 s, the visible meter's two supported snaps). Reached by the moved trajectory: on
  // HANDS_V9 (p57) he ran 0.2 s past the lift before his rip ended and his hand was down. Twin: the same state (captured
  // at 4.4 s, the club over) under HANDS_V9: the same flip.
  it('RIP_END_REST_ELBOW_FLIP present (BL-F15-rip from 4.4 s): B\'s left shoulder snaps at the rip\'s end, as registered and under HANDS_V9 (twin: not the club)', { timeout: 120000 }, async () => {
    const cap = loadState('tests/data/state/BL-F15-rip@264.json.gz');
    const on = await snaps(await resumeState(cap), 5.2);
    expect(on.filter((x) => x.includes('leftShoulder')).length).toBeGreaterThanOrEqual(1);
    expect(on.every((x) => Number(x.split(' ')[0]) > 4.48 && Number(x.split(' ')[0]) < 4.6)).toBe(true);
    const v9 = await snaps(await resumeState(cap, { def: withHands(HANDS_V9), variant: ['players.0.controller.profile', 'players.1.controller.profile'] }), 5.2);
    expect(v9).toEqual(on);
  });
});
