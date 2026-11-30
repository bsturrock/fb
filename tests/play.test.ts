// Plan 17 (step 0b), the PL family: PL-F1-skeleton (five men through the shape of a pass play, no ball: the tackle and
// the edge rusher on BL-F14's rep, the quarterback's back-pedal drop, the receiver's route, the defender's trail). Its
// fault twin: a quarterback dropping 1.6 m too deep, a receiver converted (labelled) and a rep clock off the release.
// PL-F2-sackProbe (does the registered wrap take a standing man to the ground), as observed: its twins the tackler with
// no arms from the side, and the approach from behind at 4 m/s, which takes him down.
import { describe, expect, it } from 'vitest';
import { registered } from '../src/sim/fixtures';
import { PL_F1, PL_F2, plF2, SNAP_S } from '../src/sim/fixtures/play';
import type { FixtureDef } from '../src/sim/fixture';
import type { ScriptSpec } from '../src/sim/controllers/base';
import type { BlockSpec } from '../src/sim/controllers/block';
import { v3 } from '../src/sim/vec';
import { create, FIX, pace } from './runs';

interface Run {
  result: string;
  /** each man's first tick off his feet (ragdoll, or no longer supported; s) */
  down: Record<string, number>;
  /** each man's centre at the end (x, z) */
  end: Record<string, { x: number; z: number }>;
  /** the first contact between two men (s) */
  contactT: number;
  /** each block man's rep: when the ball was out (s) */
  ballOutT: Record<string, number | null>;
}

async function run(def: FixtureDef): Promise<Run> {
  const sim = await create(def);
  const down: Record<string, number> = {};
  while (!sim.done) {
    sim.stepTick();
    await pace();
    for (const p of sim.players) if ((p.representation === 'ragdoll' || p.controlMode !== 'supported') && !(p.id in down)) down[p.id] = sim.t;
  }
  const s = sim.summary() as { result: string; players: Record<string, { p: number[] }>; rep?: Record<string, { ballOutT: number | null }> };
  const out: Run = {
    result: s.result,
    down,
    end: Object.fromEntries(Object.entries(s.players).map(([k, v]) => [k, { x: v.p[0], z: v.p[2] }])),
    contactT: sim.events.find((e) => e.type === 'contactBegin')?.t ?? NaN,
    ballOutT: Object.fromEntries(Object.entries(s.rep ?? {}).map(([k, v]) => [k, v.ballOutT])),
  };
  sim.dispose();
  return out;
}

/** Where the skeleton's script puts each scripted man at the end. */
const SPOTS: Record<string, { x: number; z: number }> = { QB: PL_F1.qbSet, WR: PL_F1.wrSpot, CB: PL_F1.cbEnd };
const RELEASE_T = SNAP_S + PL_F1.releaseS;

/** The skeleton's faults: a man down, a scripted man more than 1 m from his spot at the end, a rep clock off the release. */
function skeletonFaults(r: Run): string[] {
  const f: string[] = [];
  if (r.result !== 'duration') f.push(`ended ${r.result}`);
  for (const [id, t] of Object.entries(r.down)) f.push(`${id} down at ${t.toFixed(2)}`);
  for (const [id, at] of Object.entries(SPOTS)) {
    const e = r.end[id];
    const d = Math.hypot(e.x - at.x, e.z - at.z);
    if (d > 1) f.push(`${id} ends ${d.toFixed(2)} m from his spot`);
  }
  for (const id of ['LT', 'DE']) if (r.ballOutT[id] === null || Math.abs(r.ballOutT[id]! - RELEASE_T) > 1 / 60) f.push(`${id}'s ball out at ${r.ballOutT[id]}`);
  return f;
}

const reg = FIX;

describe('plan 17 step 0b: the PL family', () => {
  it("PL-F1-skeleton: the rep's clock is the quarterback's release (the block requests and his throwing arm)", () => {
    const d = reg('PL-F1-skeleton');
    const block = d.players.filter((p) => p.controller.kind === 'block').map((p) => [p.id, (p.controller as BlockSpec).request.ballOutT]);
    expect(block).toEqual([
      ['LT', RELEASE_T],
      ['DE', RELEASE_T],
    ]);
    // (his right arm reaches forward through the release: the last reach before it begins within 0.2 s of it)
    const arms = (d.players.find((p) => p.id === 'QB')!.controller as ScriptSpec).arms!.filter((a) => a.side === 'right' && a.action === 'reach' && a.fromS <= RELEASE_T);
    expect(RELEASE_T - arms[arms.length - 1].fromS).toBeLessThanOrEqual(0.2);
  });

  it('PL-F1-skeleton runs to its scripted end with nobody down, every scripted man within 1 m of his spot and the ball out at the release; (twin) a deeper drop, a labelled fall and a late clock are each seen', { timeout: 240000 }, async () => {
    expect(skeletonFaults(await run(reg('PL-F1-skeleton')))).toEqual([]);
    const d = reg('PL-F1-skeleton');
    const twin: FixtureDef = {
      ...d,
      diagnostics: { conversions: [{ playerId: 'WR', atS: 6 }] },
      players: d.players.map((p) => {
        const c = p.controller;
        if (p.id === 'QB' && c.kind === 'script') return { ...p, controller: { ...c, segments: c.segments.map((g) => (g.fromS === SNAP_S + PL_F1.dropS ? { ...g, fromS: g.fromS + 0.5 } : g)) } };
        if (c.kind === 'block') return { ...p, controller: { ...c, request: { ...c.request, ballOutT: RELEASE_T + 1 } } };
        return p;
      }),
    };
    const f = skeletonFaults(await run(twin));
    expect(f.some((x) => x.startsWith('QB ends'))).toBe(true);
    expect(f.some((x) => x.startsWith('WR down at 6.0'))).toBe(true);
    expect(f.filter((x) => / ball out at /.test(x)).length).toBe(2);
  });

  it(`PL-F2-sackProbe at ${PL_F2.mps} m/s, as observed (p62): from the side the wrap takes the standing man down within 1.5 s of contact (the referee's groundDown); from behind it holds him standing to the end; (twins) without arms nobody goes down from the side, at 4 m/s from behind he goes down`, { timeout: 240000 }, async () => {
    const side = await run(reg('PL-F2-sackProbe-side'));
    expect(side.result).toBe('groundDown');
    expect(side.down.R - side.contactT).toBeLessThan(1.5);
    const behind = await run(reg('PL-F2-sackProbe-behind'));
    expect([behind.result, behind.down]).toEqual(['duration', {}]);
    // twins: the side tackle with no arms (nothing takes him down); the approach from behind at 4 m/s (the check sees a takedown)
    const s0 = plF2('side');
    const noArms = await run(registered({ ...s0, players: s0.players.map((p) => (p.controller.kind === 'wrapAttempt' ? { ...p, controller: { ...p.controller, armsOffAfterS: 0 } } : p)) }));
    expect(noArms.result).not.toBe('groundDown');
    expect(noArms.down.R).toBeUndefined();
    const b0 = plF2('behind');
    const slow = await run(
      registered({
        ...b0,
        players: b0.players.map((p) => (p.controller.kind === 'wrapAttempt' ? { ...p, initial: { ...p.initial, velocity: v3(-4, 0, 0) }, controller: { ...p.controller, approachSpeedMps: 4, driveInMps: 4, approachVelocityWorld: v3(-4, 0, 0), finish: { ...p.controller.finish!, speedMps: 4 } } } : p)),
      }),
    );
    expect([slow.result, slow.down.R !== undefined]).not.toEqual(['duration', false]);
  });
});
