// Plan 16 (p57), the beaten blocker turns and rides (`BlockSpace.beaten`, RIDE_V1): once the rusher is past him, the
// blocker turns and chases him, slower than he runs, his near hand on the rusher's side for a moment, pushing him wide
// and a little back while it touches (the rusher's drive against it dropped: a shove from behind and the side moves a
// running man), never a hold; he trails and loses touch. Resumed from a capture of BL-F15's rep (the rip at the film's
// pace, A's slide late) at 4.55 s, just before B is past, with the ride on and off: on, A chases at up to 4 m/s, his
// hand on B 0.2 s or more while he trails him by under 1.5 m, nobody holds or falls, and B reaches the point later and crosses
// its depth wide of it; off, A holds where he is and B runs over the point. Fault twins: the ride without its push (n 0)
// and with the rusher's drive fighting it (`rideFought`), B over the point as off.
import { describe, expect, it } from 'vitest';
import type { FixtureDef } from '../src/sim/fixture';
import { allFixtures } from '../src/sim/fixtures';
import { blockScene } from '../src/sim/fixtures/blocking';
import { RIP_P58 } from './rip-set-p58';
import { HANDS_V9, RIDE_V1, type BeatenRide, type BlockSpace } from '../src/sim/controllers/block';
import { Simulation, type PlayerRuntime, type SimOptions } from '../src/sim/simulation';
import { captureState, resumeState, type StateCapture } from './state';
import { FIX } from './helpers';
import { pace } from './runs';

describe('plan 16 (p57), the beaten blocker turns and rides', () => {
  // BL-F15's rep as registered at p57, its space with the ride (on) or without it (off)
  // (p60: BL-F15-rip's set as registered p58-p59, tests/rip-set-p58.ts)
  const s15 = RIP_P58;
  const SPACE = s15.point!.space!;
  const space = (beaten?: BeatenRide): BlockSpace => {
    const { beaten: _b, ...rest } = SPACE;
    return beaten ? { ...rest, id: `${SPACE.id}-ride`, beaten } : { ...rest, id: `${SPACE.id}-unridden` };
  };
  // (p58: on HANDS_V9, the rep as registered at p57; the registered rep's club now knocks A aside, HANDS_V10)
  const scene = (beaten?: BeatenRide): FixtureDef => blockScene({ ...s15, id: 'BL-T-ride', handFight: HANDS_V9, point: { ...s15.point!, space: space(beaten) } }, FIX('L3-F6-hold'));
  const VARIANT = ['players.0.controller.profile', 'players.1.controller.profile'];
  let cap: StateCapture | null = null;
  async function captured(): Promise<StateCapture> {
    if (!cap) {
      const sim = await Simulation.create(scene());
      while (sim.t < 4.55 - 1e-9) {
        sim.stepTick();
        await pace();
      }
      cap = captureState(sim);
      sim.dispose();
    }
    return cap;
  }
  interface Out {
    pastT: number | null;
    reachedT: number | null;
    /** how far wide of the point B crosses its depth (m, + out to his side of A) */
    wideM: number;
    /** after he was past: the time A's hand touched B (s), and how far A trailed B along B's way while it did (m) */
    touchS: number;
    trailM: [number, number];
    /** after he was past: A's top speed and B's (m/s); A's speed 0.3-1 s after it */
    aMaxMps: number;
    bMaxMps: number;
    aLateMps: number;
    ridePhase: boolean;
    holdingA: number;
    falls: string[];
  }
  async function run(def: FixtureDef, opts: Partial<SimOptions> = {}): Promise<Out> {
    const s = await resumeState(await captured(), { def, variant: VARIANT, ...(opts.debug ? { faults: opts.debug } : {}) });
    const P = Object.fromEntries(s.players.map((p) => [p.id, p])) as Record<'A' | 'B', PlayerRuntime>;
    const o: Out = { pastT: null, reachedT: null, wideM: NaN, touchS: 0, trailM: [Infinity, -Infinity], aMaxMps: 0, bMaxMps: 0, aLateMps: 0, ridePhase: false, holdingA: 0, falls: [] };
    let ev = s.events.length;
    let side = 0;
    let pt: { x: number; z: number } | undefined;
    while (!s.done && s.t < 6.4 - 1e-9) {
      s.stepTick();
      await pace();
      for (; ev < s.events.length; ev++) {
        const e = s.events[ev];
        if (e.type === 'spacePast' && o.pastT === null) o.pastT = e.t;
        if (e.type === 'spaceReached' && o.reachedT === null) o.reachedT = e.t;
        if (e.type === 'lossOfSupport') o.falls.push(`${e.playerId}@${e.t.toFixed(2)}`);
      }
      const a = s.coreBody(P.A);
      const b = s.coreBody(P.B);
      const pa = a.translation();
      const pb = b.translation();
      const va = a.linvel();
      const vb = b.linvel();
      o.holdingA = Math.max(o.holdingA, P.A.block?.holdingS ?? 0);
      if (o.pastT === null) continue;
      if (side === 0) side = Math.sign(pb.x - pa.x);
      if (P.A.intent.debug?.phase === 'block:ride') o.ridePhase = true;
      o.aMaxMps = Math.max(o.aMaxMps, Math.hypot(va.x, va.z));
      o.bMaxMps = Math.max(o.bMaxMps, Math.hypot(vb.x, vb.z));
      if (s.t >= o.pastT + 0.3 && s.t <= o.pastT + 1) o.aLateMps = Math.max(o.aLateMps, Math.hypot(va.x, va.z));
      const arms = s.arms?.obs('A');
      if (arms && (['left', 'right'] as const).some((sd) => arms[sd]?.touchingTarget === 'B')) {
        o.touchS += 1 / 60;
        const sv = Math.hypot(vb.x, vb.z);
        const trail = sv > 0.3 ? ((pb.x - pa.x) * vb.x + (pb.z - pa.z) * vb.z) / sv : 0;
        o.trailM = [Math.min(o.trailM[0], trail), Math.max(o.trailM[1], trail)];
      }
      pt ??= P.B.intent.block?.request.point;
      if (pt && Number.isNaN(o.wideM) && pb.z <= pt.z) o.wideM = (pb.x - pt.x) * side;
    }
    s.dispose();
    return o;
  }

  it('resumed with the ride on: A chases slower than B, his hand on B 0.2 s or more while he trails him by under 1.5 m; nobody holds or falls; B at the point later than off and over its depth 0.3 m or more wide of it; off, A holds where he is and B runs over the point', { timeout: 120000 }, async () => {
    const on = await run(scene(RIDE_V1));
    const off = await run(scene());
    expect(on.pastT).toBeCloseTo(off.pastT!, 3);
    expect(on.ridePhase).toBe(true);
    expect(on.aMaxMps).toBeLessThan(RIDE_V1.mps + 0.2);
    expect(on.aMaxMps).toBeLessThan(on.bMaxMps - 1);
    expect(on.aLateMps).toBeGreaterThan(2);
    expect(on.touchS).toBeGreaterThan(0.2);
    expect(on.trailM[0]).toBeGreaterThan(0);
    expect(on.trailM[1]).toBeLessThan(1.5);
    expect(on.holdingA).toBe(0);
    expect(on.falls).toEqual([]);
    expect(on.reachedT).not.toBeNull();
    expect(on.reachedT! - off.reachedT!).toBeGreaterThan(0.05);
    expect(on.wideM).toBeGreaterThan(0.3);
    // off: he holds where he is, and B runs over the point
    expect(off.ridePhase).toBe(false);
    expect(off.aLateMps).toBeLessThan(0.5);
    expect(Math.abs(off.wideM)).toBeLessThan(0.15);
    expect(off.falls).toEqual([]);
  });

  it('fault twins, resumed from the same capture: the ride without its push (n 0), and with the rusher\'s drive fighting it (rideFought), B runs over the point as off, though A chases and touches as on', { timeout: 120000 }, async () => {
    const pushless = await run(scene({ ...RIDE_V1, n: 0 }));
    expect(pushless.ridePhase).toBe(true);
    expect(pushless.touchS).toBeGreaterThan(0.2);
    expect(Math.abs(pushless.wideM)).toBeLessThan(0.15);
    const fought = await run(scene(RIDE_V1), { debug: { block: { rideFought: true } } });
    expect(fought.touchS).toBeGreaterThan(0.2);
    expect(Math.abs(fought.wideM)).toBeLessThan(0.15);
  });

  it('the ride only where a scene asks for it, in the BL family', () => {
    for (const d of allFixtures()) {
      const ps = d.players.map((p) => (p.controller as { profile?: { space?: BlockSpace } }).profile);
      if (ps.some((p) => !!p?.space?.beaten)) expect(d.id).toMatch(/^BL-/);
    }
    // (twin: the constructed scene uses it)
    expect(scene(RIDE_V1).players.some((p) => !!(p.controller as { profile?: { space?: BlockSpace } }).profile?.space?.beaten)).toBe(true);
  });
});
