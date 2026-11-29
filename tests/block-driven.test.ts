// Plan 16 (p61), the rep's second result (`BlockSpace.driven`, `SpaceDriven`, DRIVEN_V1; `SpaceState.drivenT`,
// `repOverT`): the blocker driven back to the point, the rusher still on him, ends the rep as the ball out does, and
// whichever comes first decides. The space state's rule on constructed facts, then BL-F16-ripStopped (the blocker back in
// front of the rusher, his hands on him; the ball out at 6.7 s) resumed from its capture at 4.5 s with a driven result
// whose reach takes in where the blocker stands (so it decides at once), and the twin without it (the ball decides).
import { describe, expect, it } from 'vitest';
import { DRIVEN_V1, nextSpace, repOverT, SPACE_V2, type BlockRequest, type BlockSpace, type SpaceFacts, type SpaceState } from '../src/sim/controllers/block';
import type { FixtureDef } from '../src/sim/fixture';
import { summaryOf } from '../src/sim/sim-evidence';
import { FIX, pace } from './runs';
import { loadState, resumeState } from './state';
import { jointQuats, qAngle, SNAP_RADPS } from './visible';

const S: BlockSpace = { ...SPACE_V2, id: 'space-v2-driven', driven: DRIVEN_V1 };
/** the rusher 0.7 m in front of the blocker, on him, 1.4 m from the point */
const ON: SpaceFacts = { offM: 0.1, aheadM: -0.7, toPointM: 1.4 };
/** `nextSpace` from `was` over a list of substeps, each its facts, time, the ball's clock and the blocker's distance to the point */
const run = (Sp: BlockSpace, steps: [SpaceFacts, number, number | undefined, number | undefined][], was?: SpaceState): SpaceState => steps.reduce<SpaceState | undefined>((w, [f, t, out, b]) => nextSpace(w, f, t, Sp, out, b), was)!;

describe('plan 16 (p61), the rep\'s second result: the blocker driven to the point', () => {
  it('the space state: the blocker within reach of the point with the rusher on him decides it for the rusher, and the ball out after decides nothing; a ball out first decides as before; not past, not off him, not short of the point; without `driven` (twin) nothing', () => {
    // (driven at 1.0 s: the blocker 0.7 m from the point)
    const d = run(S, [[ON, 0.9, 1.2, 1.1], [ON, 1.0, 1.2, 0.7], [ON, 1.2, 1.2, 0.6]]);
    expect(d.drivenT).toBe(1.0);
    expect(d.won).toBe('rusher');
    expect(d.ballOutT).toBeUndefined();
    expect(repOverT({ ballOutT: 1.2 } as BlockRequest, d, 1.3)).toBe(1.0);
    // (the ball out first: as before, the blocker's)
    const b = run(S, [[ON, 1.0, 1.0, 1.1], [ON, 1.1, 1.0, 0.7]]);
    expect(b.ballOutT).toBe(1.0);
    expect(b.won).toBe('blocker');
    expect(b.drivenT).toBeUndefined();
    expect(repOverT({ ballOutT: 1.0 } as BlockRequest, b, 1.1)).toBe(1.0);
    // (past him, off him, short of the point: no result)
    expect(run(S, [[{ ...ON, aheadM: 0.05 }, 1.0, undefined, 0.7]]).drivenT).toBeUndefined();
    expect(run(S, [[{ ...ON, aheadM: -1.3 }, 1.0, undefined, 0.7]]).drivenT).toBeUndefined();
    expect(run(S, [[ON, 1.0, undefined, 0.9]]).drivenT).toBeUndefined();
    // (twin: the same steps without `driven`)
    const off = run(SPACE_V2, [[ON, 0.9, undefined, 1.1], [ON, 1.0, undefined, 0.7]]);
    expect(off.drivenT).toBeUndefined();
    expect(off.won).toBeUndefined();
    expect(repOverT({} as BlockRequest, off, 1.1)).toBeUndefined();
  });

  /** BL-F16-ripStopped with both men's space given `driven` (none: as registered) */
  const withDriven = (D: BlockSpace['driven']): FixtureDef => {
    const d = FIX('BL-F16-ripStopped');
    if (!D) return d;
    return {
      ...d,
      players: d.players.map((p) => {
        const c = p.controller as { profile: { id: string; space: BlockSpace } };
        const Sp = { ...c.profile.space, id: `${c.profile.space.id}+driven`, driven: D };
        return { ...p, controller: { ...p.controller, profile: { ...c.profile, id: c.profile.id.replace(c.profile.space.id, Sp.id), space: Sp } } } as typeof p;
      }),
    };
  };
  interface Out {
    rep: Record<string, Record<string, unknown>>;
    events: string[];
    snaps: string[];
    /** both men's largest speed (m/s) from 1.2 s after the rep was over */
    stillMps: number;
    /** both men's phases (`debug.phase`) 0.7 s after the rep was over */
    phases: string[];
  }
  async function resumed(D: BlockSpace['driven'], toS: number): Promise<Out> {
    const sim = await resumeState(loadState('tests/data/state/BL-F16-ripStopped@270.json.gz'), { def: withDriven(D), variant: ['players.0.controller.profile', 'players.1.controller.profile'] });
    const o: Out = { rep: {}, events: [], snaps: [], stillMps: 0, phases: [] };
    const prev: Record<string, { rep: string; q: ReturnType<typeof jointQuats> }> = {};
    let ev = sim.events.length;
    let overT = Infinity;
    while (!sim.done && sim.t < toS - 1e-9) {
      sim.stepTick();
      await pace();
      for (; ev < sim.events.length; ev++) {
        const e = sim.events[ev];
        if (/spaceDriven|ballOut|lossOfSupport/.test(e.type)) o.events.push(`${e.type} ${e.playerId} ${e.t.toFixed(3)}`);
        if ((e.type === 'spaceDriven' || e.type === 'ballOut') && overT === Infinity) overT = e.t;
      }
      for (const pl of sim.players) {
        if (!pl.pose) continue;
        const Q = jointQuats(pl.pose);
        const was = prev[pl.id];
        if (was && was.rep === pl.representation)
          for (const [jn, q] of Object.entries(Q)) {
            const w = qAngle(was.q[jn], q) / sim.def.solver.outerTickS;
            if (w > SNAP_RADPS) o.snaps.push(`${pl.id} ${sim.t.toFixed(3)} ${jn} ${w.toFixed(0)}`);
          }
        prev[pl.id] = { rep: pl.representation, q: Q };
        const v = pl.proxy.body.linvel();
        if (sim.t >= overT + 1.2) o.stillMps = Math.max(o.stillMps, Math.hypot(v.x, v.z));
      }
      if (!o.phases.length && sim.t >= overT + 0.7 - 1e-9) o.phases = sim.players.map((p) => String((p.intent as { debug?: { phase?: string } }).debug?.phase));
    }
    o.rep = (summaryOf(sim as never) as { rep: Out['rep'] }).rep;
    sim.dispose();
    return o;
  }

  it('resumed with a driven result that takes in where the blocker stands (BL-F16-ripStopped from 4.5 s): it decides for the rusher at once, both men ease off and stand (no snap, nobody falls), and the ball out at 6.7 s decides nothing; without it (twin) the ball out decides for the blocker', { timeout: 120000 }, async () => {
    const on = await resumed({ reachM: 20, onM: 1.2 }, 7.2);
    expect(on.events.filter((e) => e.startsWith('spaceDriven')).map((e) => e.split(' ')[2])).toEqual(['4.500', '4.500']);
    expect(on.events.some((e) => e.startsWith('ballOut') || e.startsWith('lossOfSupport'))).toBe(false);
    for (const id of ['A', 'B']) {
      expect(on.rep[id].drivenT).toBe(4.5);
      expect(on.rep[id].won).toBe('rusher');
      expect(on.rep[id].ballOutT).toBeUndefined();
    }
    expect(on.phases).toEqual(['block:driven', 'block:driven']);
    expect(on.stillMps).toBeLessThan(0.15);
    expect(on.snaps).toEqual([]);
    const off = await resumed(undefined, 7.2);
    expect(off.events.filter((e) => e.startsWith('ballOut')).map((e) => e.split(' ')[2])).toEqual(['6.700', '6.700']);
    expect(off.events.some((e) => e.startsWith('spaceDriven') || e.startsWith('lossOfSupport'))).toBe(false);
    for (const id of ['A', 'B']) {
      expect(off.rep[id].won).toBe('blocker');
      expect(off.rep[id].drivenT).toBeUndefined();
    }
  });
});
