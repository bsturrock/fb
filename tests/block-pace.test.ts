// Plan 16 (p57), the rip at the film's pace (HANDS_V9, SPACE_V2): the rip's chop on its own quick arc
// (`HandRip.chop`), the corner the rusher's own from the throw (`HandRip.free`: neither man contests, his engaged state
// does not hold his feet), the block over for both the moment he is past (`BlockSpace.free`), and the run on through the
// point at speed on a runner's curve (`BlockSpace.run.through`). Constructed: the chop's timing, the run's curve and its
// way on past the point, the release, the free rip. Resumed from a capture of a constructed rip (BL-F15's set on
// HANDS_V9 and SPACE_V2 with A's slide late, B ripping with his left at 4.0 s): the club lands within 0.15 s of the
// throw, B is at 3 m/s 0.3 s into the corner, past 1.35 s after the snap, on his own feet as he is past, at the point at
// near 6 m/s and on through it without turning back; nobody falls, nobody holds. Fault twins: each of the four off.
import { describe, expect, it } from 'vitest';
import type { FixtureDef } from '../src/sim/fixture';
import { allFixtures } from '../src/sim/fixtures';
import { blockScene, LATE_SLIDE } from '../src/sim/fixtures/blocking';
import { RIP_P58 } from './rip-set-p58';
import { advanceBlockState, arcOf, BLOCK_V1, HANDS_V8, HANDS_V9, nextHand, ripFree, SPACE_V1, SPACE_V2, throughVelocity, toPointVelocity, withSpace, type BlockHandFight, type BlockSpace, type BlockState, type HandIntent, type HandState } from '../src/sim/controllers/block';
import { Simulation, type PlayerRuntime } from '../src/sim/simulation';
import { dot, len, norm, v3 } from '../src/sim/vec';
import { captureState, resumeState, type StateCapture } from './state';
import { FIX } from './helpers';
import { pace } from './runs';

const F = HANDS_V9;
const RR = F.rip!;
const home = (o: Partial<HandState> = {}): HandState => ({ doing: 'home', since: 0, on: true, pushing: true, where: 'chest', lane: 'inside', ...o });
const off = (i: HandIntent): HandState => ({ ...i, on: false, pushing: false, where: null, lane: 'inside' });

describe('plan 16 (p57), the rip at the film pace', () => {
  it("the rip's chop on its own quick arc: wound up in 0.07 s, through in 0.12 s; a swipe that is not a rip's chop keeps the swipe's arc; constructed; twin: a rip without its own chop (HANDS_V8), the swipe's 0.14 s and 0.18 s", () => {
    const A = RR.chop!;
    const S = F.swipe!.arc!;
    expect(A.windS + A.chopS).toBeLessThan(0.2);
    expect(arcOf(F, { chop: true })).toBe(A);
    expect(arcOf(F, {})).toBe(S);
    expect(arcOf(HANDS_V8, { chop: true })).toBe(HANDS_V8.swipe!.arc);
    // the chop's stages from home, a swipe due as a rip's chop
    const stages = (fight: BlockHandFight) => {
      const t0 = 4;
      const a = nextHand(home(), undefined, t0, { fight, due: { n: 0, at: 'left', chop: true } });
      expect(a.doing).toBe('swiping');
      let h: HandIntent = a;
      let chopT = NaN;
      let endT = NaN;
      for (let t = t0 + 1 / 240; t < t0 + 0.6 && Number.isNaN(endT); t += 1 / 240) {
        h = nextHand(off(h), undefined, t, { fight });
        if (Number.isNaN(chopT) && h.swipe?.stage === 'chop') chopT = t - t0;
        if (h.doing !== 'swiping') endT = t - t0;
      }
      return { chop: !!a.swipe?.chop, chopT, endT };
    };
    const q = stages(F);
    expect(q.chop).toBe(true);
    expect(q.chopT).toBeCloseTo(A.windS, 2);
    expect(q.endT).toBeCloseTo(A.windS + A.chopS, 2);
    // (twin: HANDS_V8, no chop of its own: not marked, the swipe's arc)
    const w = stages(HANDS_V8);
    expect(w.chop).toBe(false);
    expect(w.chopT).toBeCloseTo(S.windS, 2);
    expect(w.endT).toBeCloseTo(S.windS + S.chopS, 2);
  });

  it('the run to the point on a curve: at full speed, at most acrossMps across his travel, from a stand straight at it; constructed; twin: the braked run (no through) turns at once and brakes short of it', () => {
    const T = SPACE_V2.run.through!;
    const mps = SPACE_V2.run.mps;
    // running along -z at 5 m/s, the point straight out to his side (+x, 4 m)
    const v = v3(0, 0, -5);
    const to = v3(4, 0, 0);
    const w = throughVelocity(T, mps, v, to);
    expect(len(w)).toBeCloseTo(mps, 9);
    expect(w.x).toBeGreaterThan(0);
    // turned from his travel by atan(acrossMps / mps), toward it
    expect(Math.atan2(w.x, -w.z)).toBeCloseTo(Math.atan2(T.acrossMps, mps), 9);
    // ahead of him, it is his way at full speed
    const ahead = throughVelocity(T, mps, v, v3(0, 0, -6));
    expect(ahead.z).toBeCloseTo(-mps, 9);
    // from a stand (under 0.5 m/s), straight at the point
    const st = throughVelocity(T, mps, v3(0.1, 0, 0), to);
    expect(norm(st).x).toBeCloseTo(1, 9);
    // (twin: SPACE_V1's run, toward the point at once and braked to stop short of it)
    const b = toPointVelocity(SPACE_V1.run, v3(), to);
    expect(norm(b).x).toBeCloseTo(1, 9);
    expect(len(b)).toBeLessThan(SPACE_V1.run.mps);
    expect(len(toPointVelocity(SPACE_V1.run, v3(), v3(0.2, 0, 0)))).toBe(0);
  });

  it('the block over for both the moment the rusher is past (space.free): engaged and still touching, lost; not past, engaged; constructed; twin: SPACE_V1, engaged while anything touches', () => {
    const req = (S: BlockSpace) => ({ request: { target: 'B' as const, intent: 'hold' as const, effort: 0.5 }, profile: withSpace(BLOCK_V1, S) });
    const st = (pastT?: number): BlockState => ({ target: 'B', phase: 'engaged', since: 3.8, lastOnT: 4.9, hinge: BLOCK_V1.hinge, space: { offM: -0.9, aheadM: 0.1, toPointM: 6, side: -1, closestM: 6, ...(pastT !== undefined ? { pastT } : {}) } });
    const past = advanceBlockState(st(4.9), req(SPACE_V2), true, 4.95);
    expect(past.st!.phase).toBe('lost');
    expect(past.change).toEqual({ from: 'engaged', to: 'lost' });
    // (not past: as before)
    expect(advanceBlockState(st(), req(SPACE_V2), true, 4.95).st!.phase).toBe('engaged');
    // (lost stays lost while touching)
    expect(advanceBlockState({ ...st(4.9), phase: 'lost' }, req(SPACE_V2), true, 5).st!.phase).toBe('lost');
    // (twin: SPACE_V1, engaged while anything touches)
    expect(advanceBlockState(st(4.9), req(SPACE_V1), true, 4.95).st!.phase).toBe('engaged');
  });

  it('the corner his own from the throw (rip.free): any stage of a rip under a rip that has it; constructed; twin: HANDS_V8, only once lifted (ripRunning)', () => {
    const ripping = (stage: 'load' | 'drive' | 'run'): Partial<Record<'left' | 'right', HandIntent>> => ({ left: { doing: 'ripping', since: 4, rip: { n: 0, stage, stageT: 4 } }, right: { doing: 'home', since: 0 } });
    for (const s of ['load', 'drive', 'run'] as const) expect(ripFree(ripping(s), F)).toBe(true);
    expect(ripFree({ left: { doing: 'home', since: 0 }, right: { doing: 'swiping', since: 4 } }, F)).toBe(false);
    expect(ripFree(undefined, F)).toBe(false);
    // (twin)
    expect(ripFree(ripping('load'), HANDS_V8)).toBe(false);
  });

  // BL-F15's set on HANDS_V9 and SPACE_V2 with A's slide late, B ripping with his left at 4.0 s
  // (p60: BL-F15-rip's set as registered p58-p59, tests/rip-set-p58.ts)
  const s15 = RIP_P58;
  const LATE: BlockSpace = { ...SPACE_V2, id: 'space-v2-late', slide: LATE_SLIDE.slide };
  const scene = (fight: BlockHandFight = F, space: BlockSpace = LATE): FixtureDef =>
    blockScene({ ...s15, id: 'BL-T-pace', durationS: 8, handFight: fight, B: { ...s15.B, rips: [{ atS: 4.0, hand: 'left' as const }] }, point: { x: 0, behindM: 6.4, space } }, FIX('L3-F6-hold'));
  const VARIANT = ['players.0.controller.profile', 'players.1.controller.profile'];
  let cap: StateCapture | null = null;
  async function captured(): Promise<StateCapture> {
    if (!cap) {
      const sim = await Simulation.create(scene());
      while (sim.t < 3.95 - 1e-9) {
        sim.stepTick();
        await pace();
      }
      cap = captureState(sim);
      sim.dispose();
    }
    return cap;
  }
  interface Out {
    ripT: number | null;
    chopHitT: number | null;
    /** B's speed 0.3 s after the throw (m/s) */
    cornerMps: number;
    pastT: number | null;
    reachedT: number | null;
    reachMps: number;
    /** from 0.05 s after he was past, how long B's feet were still on the block's footwork (s) */
    contactAfterPastS: number;
    /** after he reached the point, the most his heading turned (deg) and his least speed along his heading then (m/s) */
    turnAfterDeg: number;
    alongMinMps: number;
    holdingA: number;
    falls: string[];
  }
  async function run(def: FixtureDef, endS: number): Promise<Out> {
    const s = await resumeState(await captured(), { def, variant: VARIANT });
    const P = Object.fromEntries(s.players.map((p) => [p.id, p])) as Record<'A' | 'B', PlayerRuntime>;
    const o: Out = { ripT: null, chopHitT: null, cornerMps: NaN, pastT: null, reachedT: null, reachMps: NaN, contactAfterPastS: 0, turnAfterDeg: 0, alongMinMps: Infinity, holdingA: 0, falls: [] };
    let ev = s.events.length;
    let fwd0: { x: number; z: number } | null = null;
    while (!s.done && s.t < endS - 1e-9) {
      s.stepTick();
      await pace();
      for (; ev < s.events.length; ev++) {
        const e = s.events[ev];
        if (e.type === 'handRip' && o.ripT === null) o.ripT = e.t;
        if (e.type === 'handKnock' && e.playerId === 'B' && o.chopHitT === null) o.chopHitT = e.t;
        if (e.type === 'lossOfSupport') o.falls.push(`${e.playerId}@${e.t.toFixed(2)}`);
      }
      const b = s.coreBody(P.B);
      const v = b.linvel();
      const sp = P.A.block?.space ?? P.A.spaceRep;
      if (o.ripT !== null && Number.isNaN(o.cornerMps) && s.t >= o.ripT + 0.3 - 1e-9) o.cornerMps = Math.hypot(v.x, v.z);
      if (sp?.pastT !== undefined && o.pastT === null) o.pastT = sp.pastT;
      if (o.pastT !== null && s.t >= o.pastT + 0.05 && P.B.loco?.mode === 'contact') o.contactAfterPastS += 1 / 60;
      if (sp?.reachedT !== undefined && o.reachedT === null) {
        o.reachedT = sp.reachedT;
        o.reachMps = Math.hypot(v.x, v.z);
      }
      if (o.reachedT !== null) {
        const q = b.rotation();
        const yaw = Math.atan2(2 * (q.w * q.y + q.x * q.z), 1 - 2 * (q.y * q.y + q.x * q.x));
        const f = { x: Math.sin(yaw), z: Math.cos(yaw) };
        fwd0 ??= f;
        o.turnAfterDeg = Math.max(o.turnAfterDeg, (Math.acos(Math.min(1, f.x * fwd0.x + f.z * fwd0.z)) * 180) / Math.PI);
        o.alongMinMps = Math.min(o.alongMinMps, dot(v3(v.x, 0, v.z), v3(fwd0.x, 0, fwd0.z)));
      }
    }
    o.holdingA = P.A.block?.holdingS ?? 0;
    s.dispose();
    return o;
  }

  it("resumed: the club lands within 0.15 s of the throw, B at 3 m/s 0.3 s into the corner, past within 2.1 s of the snap, on his own feet as he is past, at the point at 5 m/s or more within 3.5 s of the snap and on through it, never turned back; nobody falls or holds", { timeout: 120000 }, async () => {
    const o = await run(scene(), 6.6);
    expect(o.ripT).toBeCloseTo(4.0, 2);
    expect(o.chopHitT! - o.ripT!).toBeLessThan(0.16);
    expect(o.cornerMps).toBeGreaterThan(2.7);
    expect(o.pastT! - 3.3).toBeLessThan(2.1);
    expect(o.contactAfterPastS).toBe(0);
    expect(o.reachedT! - 3.3).toBeLessThan(3.5);
    expect(o.reachMps).toBeGreaterThan(5);
    expect(o.turnAfterDeg).toBeLessThan(15);
    expect(o.alongMinMps).toBeGreaterThan(0.5);
    expect(o.falls).toEqual([]);
    expect(o.holdingA).toBe(0);
  });

  it('fault twins, resumed from the same capture: the rip without its own chop clubs late; the corner not his own (contested, his feet the block\'s) is slow; the block not over as he is past keeps his feet on its footwork; the braked run (no through) arrives slowly', { timeout: 120000 }, async () => {
    const noChop = await run(scene({ ...F, id: 'hands-v9-nochop', rip: { ...RR, chop: undefined } }), 4.6);
    expect(noChop.chopHitT! - noChop.ripT!).toBeGreaterThan(0.18);
    const noFree = await run(scene({ ...F, id: 'hands-v9-unfree', rip: { ...RR, free: undefined } }), 4.6);
    expect(noFree.cornerMps).toBeLessThan(2.5);
    const held = await run(scene(F, { ...LATE, id: 'space-v2-late-held', free: undefined }), 5.6);
    expect(held.pastT).not.toBeNull();
    expect(held.contactAfterPastS).toBeGreaterThan(0.15);
    const braked = await run(scene(F, { ...LATE, id: 'space-v2-late-braked', run: { ...LATE.run, through: undefined } }), 7.2);
    expect(braked.reachMps).toBeLessThan(3);
  });

  it('the pace only where a scene asks for it: a rip with its own chop or a free corner, and a free block or a run through the point, only in the BL family', () => {
    for (const d of allFixtures()) {
      const ps = d.players.map((p) => (p.controller as { profile?: { handFight?: BlockHandFight; space?: BlockSpace } }).profile);
      const uses = ps.some((p) => !!p?.handFight?.rip?.chop || !!p?.handFight?.rip?.free || !!p?.space?.free || !!p?.space?.run.through);
      // (plan 17: and the PL plays, whose reps are the BL scenes')
      if (uses) expect(d.id).toMatch(/^(BL|PL)-/);
    }
    // (twin: the constructed scene uses it)
    const t = scene();
    expect(t.players.some((p) => !!(p.controller as { profile?: { handFight?: BlockHandFight } }).profile?.handFight?.rip?.free)).toBe(true);
  });
});
