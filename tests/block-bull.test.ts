// Plan 16 (p61), the bull rush (`BlockSpace.bull`, `SpaceBull`, BULL_V1; `BlockRequest.bull`; `ContestState.bulled`;
// `advanceContest`'s `giving`): the rusher asked for it charges at the blocker's chest with his hands carried, takes the
// inside, lands on bent arms and drives at the bull's pace; the blocker bulled (the rusher's hands on him inside, lower,
// driving) gives the ground: his stood level held, no anchor, no overpowered clock, holding where he is with his hands up
// on the rusher. The contest's rule on constructed motion, then the bull scene (BL_F18_BULL_RUSH, BL-F18-bullRush from
// p61: BULL_SPACE, B asked for the bull) and its twin without the request.
import { describe, expect, it } from 'vitest';
import { advanceContest, CONTEST_V1, newContest } from '../src/sim/block-base';
import { BL_F18_BULL_RUSH, blockScene } from '../src/sim/fixtures/blocking';
import { registered } from '../src/sim/fixtures';
import { create, pace } from './runs';

/** A contest knocked back to 1.5 m/s over 0.3 s, then walked back at it for a second (margin 2: his man pushes three times what he holds with). */
function knocked(giving: boolean): { level: number; down?: string; peak: number } {
  const st = newContest();
  const dt = 1 / 240;
  let peak = 0;
  for (let i = 0; i <= 312; i++) {
    const t = i * dt;
    const v = -1.5 * Math.min(1, t / 0.3);
    advanceContest(st, CONTEST_V1, { v, behindM: 0, margin: 2, leanRad: 0 }, t, dt, giving);
    peak = Math.max(peak, st.level);
  }
  return { level: st.level, down: st.down, peak };
}

interface Rep {
  /** `spaceDriven` and `ballOut` events (`type id t won`), and every fall (`id t reason`) */
  over: string[];
  falls: string[];
  lanes: Record<string, string>;
  /** engaged (s), A's first tick bulled (s), the rep over (s) */
  contactT: number;
  bulledT: number;
  overT: number;
  /** the share of ticks from A's first bulled tick to the rep's end with A bulled; ticks bulled and anchored */
  bulledShare: number;
  anchoredBulled: number;
  /** ticks bulled with B's hips not under A's */
  notLow: number;
  /** A's ground from contact to the rep's end (m) */
  movedM: number;
}

async function rep(bull: boolean, toS: number): Promise<Rep> {
  const o = bull ? BL_F18_BULL_RUSH : { ...BL_F18_BULL_RUSH, B: { ...BL_F18_BULL_RUSH.B, bull: undefined } };
  const sim = await create(registered(blockScene(o)), {});
  const A = sim.byId.get('A')!;
  const B = sim.byId.get('B')!;
  const hipY = (p: typeof A): number => (p.pose ? (p.pose.jointLandmarksWorld.leftHip.y + p.pose.jointLandmarksWorld.rightHip.y) / 2 : NaN);
  const r: Rep = { over: [], falls: [], lanes: {}, contactT: NaN, bulledT: NaN, overT: NaN, bulledShare: NaN, anchoredBulled: 0, notLow: 0, movedM: NaN };
  let ev = 0;
  let zC = NaN;
  let n = 0;
  let nB = 0;
  while (!sim.done && sim.t < toS - 1e-9) {
    sim.stepTick();
    await pace();
    for (; ev < sim.events.length; ev++) {
      const e = sim.events[ev];
      const d = e.data as { to?: string; lane?: string; won?: string; reason?: string } | undefined;
      if (e.type === 'blockPhase' && e.playerId === 'A' && d?.to === 'engaged' && Number.isNaN(r.contactT)) r.contactT = e.t;
      if (e.type === 'blockLane') r.lanes[e.playerId!] = d!.lane!;
      if (e.type === 'spaceDriven' || e.type === 'ballOut') {
        r.over.push(`${e.type} ${e.playerId} ${e.t.toFixed(3)} ${d?.won}`);
        if (Number.isNaN(r.overT)) r.overT = e.t;
      }
      if (e.type === 'lossOfSupport') r.falls.push(`${e.playerId} ${e.t.toFixed(3)} ${d?.reason}`);
    }
    if (A.representation !== 'proxy' || B.representation !== 'proxy') continue;
    const z = A.proxy.body.translation().z;
    if (!Number.isNaN(r.contactT) && Number.isNaN(zC)) zC = z;
    if (!Number.isNaN(r.overT) && Number.isNaN(r.movedM)) r.movedM = zC - z;
    const c = A.block?.contest;
    if (c?.bulled && Number.isNaN(r.bulledT)) r.bulledT = sim.t;
    if (!Number.isNaN(r.bulledT) && Number.isNaN(r.overT)) {
      n++;
      if (c?.bulled) {
        nB++;
        if (c.anchored) r.anchoredBulled++;
        if (!(hipY(B) < hipY(A))) r.notLow++;
      }
    }
  }
  r.bulledShare = n ? nB / n : 0;
  sim.dispose();
  return r;
}

describe('plan 16 (p61), the bull rush', () => {
  it('the contest giving the ground: knocked back and walked back at 1.5 m/s with his man three times over him, his stood level held at its peak and never down; without `giving` (twin) the level runs down and he is overpowered', () => {
    const on = knocked(true);
    expect(on.peak).toBeGreaterThan(0.9);
    expect(on.level).toBe(on.peak);
    expect(on.down).toBeUndefined();
    const off = knocked(false);
    expect(off.peak).toBeGreaterThan(0.9);
    expect(off.level).toBeLessThan(0.1);
    expect(off.down).toBe('overpowered');
  });

  it('the bull scene (BL_F18_BULL_RUSH): B takes the inside, A is bulled from B\'s hands on until the rep ends (never anchored, B\'s hips under his), walked back 3.5 m or more at 1.2 m/s or more, the rep decided for the rusher by the drive (the ball out after decides nothing), nobody falls; without the request (twin) A is never bulled and nothing drives him to the point', { timeout: 240000 }, async () => {
    const on = await rep(true, 7.3);
    expect(on.lanes).toEqual({ A: 'outside', B: 'inside' });
    expect(on.over.map((x) => x.split(' ').filter((_, i) => i !== 2).join(' '))).toEqual(['spaceDriven A rusher', 'spaceDriven B rusher']);
    expect(on.bulledT - on.contactT).toBeLessThan(1);
    expect(on.bulledShare).toBeGreaterThan(0.95);
    expect(on.anchoredBulled).toBe(0);
    expect(on.notLow).toBe(0);
    expect(on.movedM).toBeGreaterThanOrEqual(3.5);
    expect(on.movedM / (on.overT - on.contactT)).toBeGreaterThanOrEqual(1.2);
    expect(on.falls).toEqual([]);
    const off = await rep(false, 7.3);
    expect(Number.isNaN(off.bulledT)).toBe(true);
    expect(off.over).toEqual([]);
  });
});
