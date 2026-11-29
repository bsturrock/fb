// Plan 16 (p61), the rip arm's way down (`HandRip.down`, `RipDown`, DOWN_V1; HANDS_V14): from the rip's finish (the palm
// high over the blocker's shoulder, behind the rusher's own, the forearm folded behind his head) the palm is swept
// forward round his shoulder, over the top and down in front, its reach kept long, to the arm's rest, along a
// minimum-jerk ease over 0.4 s. BL-F15-rip (from wide, the dip; HANDS_V14 from p61) captured at 4.667 s (BL-F15-rip@280:
// A's arm lifted, the rip's drive ending, 0.08 s before it ends with the block; the state as under HANDS_V13, the way down
// acting only from the drive's end), resumed under HANDS_V14 and, the twin, HANDS_V13 (no way down:
// RIP_END_REST_ELBOW_FLIP, the palm on the straight line to the rest through his shoulder).
import { describe, expect, it } from 'vitest';
import type { FixtureDef } from '../src/sim/fixture';
import { HANDS_V13, HANDS_V14, type BlockHandFight } from '../src/sim/controllers/block';
import { BL_SCENES, blockScene } from '../src/sim/fixtures/blocking';
import { registered } from '../src/sim/fixtures';
import { add, len, qRot, sub } from '../src/sim/vec';
import { loadState, resumeState } from './state';
import { pace } from './runs';
import { jointQuats, qAngle, SNAP_RADPS } from './visible';

const F15 = BL_SCENES.find((s) => s.id === 'BL-F15-rip')!;
/** BL-F15-rip with the registry's layers, both men's hand fight `F` in place of its own */
const withHands = (F: BlockHandFight): FixtureDef => {
  const R = registered(blockScene(F15));
  return {
    ...R,
    players: R.players.map((p) => {
      const c = p.controller as { profile: { id: string; handFight: BlockHandFight } };
      return { ...p, controller: { ...p.controller, profile: { ...c.profile, id: c.profile.id.replace(c.profile.handFight.id, F.id), handFight: F } } } as typeof p;
    }),
  };
};
const VARIANT = ['players.0.controller.profile', 'players.1.controller.profile'];

interface Out {
  /** B's joints over the visible meter's snap (`t joint rad/s`) */
  snaps: string[];
  /** when B's rip ended (s) */
  endT: number;
  /** B's left palm's least distance from his left shoulder (m), his left elbow's largest move in one tick (m) */
  minReachM: number;
  maxElbowM: number;
  /** B's left palm off his shoulder at 5.2 s, from the arm's rest (m: the way done) */
  restOffM: number;
  falls: string[];
}

async function run(F: BlockHandFight): Promise<Out> {
  const s = await resumeState(loadState('tests/data/state/BL-F15-rip@280.json.gz'), { def: withHands(F), variant: VARIANT });
  const B = s.byId.get('B')!;
  const o: Out = { snaps: [], endT: NaN, minReachM: Infinity, maxElbowM: 0, restOffM: NaN, falls: [] };
  let prev: ReturnType<typeof jointQuats> | null = null;
  const arms = s.arms!;
  let elbow = arms.obs('B')!.left!.elbowWorld;
  let ev = s.events.length;
  while (!s.done && s.t < 5.4 - 1e-9) {
    s.stepTick();
    await pace();
    for (; ev < s.events.length; ev++) {
      const e = s.events[ev];
      if (e.type === 'handRipEnd' && e.playerId === 'B' && Number.isNaN(o.endT)) o.endT = e.t;
      if (e.type === 'lossOfSupport') o.falls.push(`${e.playerId}@${e.t.toFixed(2)}`);
    }
    if (!B.pose || B.representation !== 'proxy') continue;
    const Q = jointQuats(B.pose);
    if (prev)
      for (const [jn, q] of Object.entries(Q)) {
        const w = qAngle(prev[jn], q) / s.def.solver.outerTickS;
        if (w > SNAP_RADPS) o.snaps.push(`${s.t.toFixed(3)} ${jn} ${w.toFixed(0)}`);
      }
    prev = Q;
    const a = arms.obs('B')!.left!;
    o.minReachM = Math.min(o.minReachM, len(sub(a.palmContactWorld, a.shoulderWorld)));
    o.maxElbowM = Math.max(o.maxElbowM, len(sub(a.elbowWorld, elbow)));
    elbow = a.elbowWorld;
    if (Number.isNaN(o.restOffM) && s.t >= 5.2 - 1e-9) {
      // (the rest's palm: the arm profile's, on his body)
      const rb = B.proxy!.body;
      o.restOffM = len(sub(a.palmContactWorld, add(rb.translation(), qRot(rb.rotation(), arms.restLocal('left')))));
    }
  }
  s.dispose();
  return o;
}

describe('plan 16 (p61), the rip arm\'s way down', () => {
  it('resumed with the way down (HANDS_V14): no joint of B\'s over the snap, his left palm never nearer his shoulder than 0.35 m, his elbow at most 0.12 m in a tick, at the rest by 5.2 s, nobody falls; without it (HANDS_V13), his left shoulder snaps within 0.12 s of the rip\'s end, the palm folded to under 0.15 m and the elbow round 0.4 m or more in a tick (twin)', { timeout: 120000 }, async () => {
    const on = await run(HANDS_V14);
    expect(on.endT).toBeGreaterThan(4.7);
    expect(on.snaps).toEqual([]);
    expect(on.minReachM).toBeGreaterThanOrEqual(0.35);
    expect(on.maxElbowM).toBeLessThanOrEqual(0.12);
    expect(on.restOffM).toBeLessThan(0.05);
    expect(on.falls).toEqual([]);
    const off = await run(HANDS_V13);
    expect(off.snaps.filter((x) => x.includes('leftShoulder')).length).toBeGreaterThanOrEqual(1);
    expect(off.snaps.every((x) => x.includes('leftShoulder') && Number(x.split(' ')[0]) > off.endT && Number(x.split(' ')[0]) < off.endT + 0.12)).toBe(true);
    expect(off.minReachM).toBeLessThan(0.15);
    expect(off.maxElbowM).toBeGreaterThanOrEqual(0.4);
    expect(off.falls).toEqual([]);
  });
});
