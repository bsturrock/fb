// Plan 16 (p58), the blocker's regain (`HandRegain`; the user, 2026-11-29: in BL-F16 the blocker regains his man only
// with his position, never with his arms: his hands stay wide around the rusher and never come back onto him). Why they
// stay wide: his lane is called outside at contact and stays outside all rep (LANES_ARM: the outside palms on the outside
// of the rusher's upper arms), and once his left is off it reaches for its ready point, which the rusher's body blocks.
// The film (the second tackle-win study): once the move is stopped the hands come back one at a time, the knocked one
// first within about 0.3 s, the other 0.1-0.9 s later, both on within about 1.2 s, never a two-hand reset.
// BL-F16-ripStopped as registered (HANDS_V11) captured at 4.5 s, while B's rip is on (it ends unlifted at 4.621 s; up
// to there the same as at p57 on HANDS_V9); resumed as registered and with twins: on HANDS_V9 (no regain), and the
// regain with no stagger (both hands at once).
import { describe, expect, it } from 'vitest';
import type { FixtureDef } from '../src/sim/fixture';
import { allFixtures } from '../src/sim/fixtures';
import { HANDS_V11, HANDS_V9, type BlockHandFight } from '../src/sim/controllers/block';
import type { Simulation } from '../src/sim/simulation';
import { qInvRot, sub, type Vec3 } from '../src/sim/vec';
import { FIX, pace } from './runs';
import { loadState, resumeState } from './state';

const ID = 'BL-F16-ripStopped';
const CAP = `tests/data/state/${ID}@270.json.gz`;
const VARIANT = ['players.0.controller.profile', 'players.1.controller.profile'];
type Side = 'left' | 'right';
const SIDES: Side[] = ['left', 'right'];
const across = (s: Side): Side => (s === 'left' ? 'right' : 'left');

/** The registered fixture, both men's hand fight `F` in place of its own. */
const withHands = (F: BlockHandFight): FixtureDef => {
  const R = FIX(ID);
  return {
    ...R,
    players: R.players.map((p) => {
      const c = p.controller as { profile: { id: string; handFight: BlockHandFight } };
      return { ...p, controller: { ...p.controller, profile: { ...c.profile, id: c.profile.id.replace(c.profile.handFight.id, F.id), handFight: F } } } as typeof p;
    }),
  };
};

interface Out {
  ripEndT: number | null;
  /** A's regain punches (`handRePunch` with `regain`), each hand's first */
  regainT: Partial<Record<Side, number>>;
  /**
   * each of A's palms first on B inside his arms: touching B, on the front of his trunk between its lowest and highest
   * push heights, nearer B's midline than B's shoulder and elbow across from it, and no further out than B's hand there
   */
  onT: Partial<Record<Side, number>>;
  /** each of A's palms' push first born there */
  pushT: Partial<Record<Side, number>>;
  pastT: number | null;
  falls: string[];
  holding: number;
}

async function run(sim: Simulation, toS = 6.4): Promise<Out> {
  const A = sim.byId.get('A')!;
  const B = sim.byId.get('B')!;
  const o: Out = { ripEndT: null, regainT: {}, onT: {}, pushT: {}, pastT: null, falls: [], holding: 0 };
  let ev = sim.events.length;
  while (!sim.done && sim.t < toS - 1e-9) {
    sim.stepTick();
    await pace();
    for (; ev < sim.events.length; ev++) {
      const e = sim.events[ev] as { type: string; t: number; playerId?: string; data?: { arm?: string; hand?: string; regain?: boolean } };
      if (e.type === 'handRipEnd' && e.playerId === 'B' && o.ripEndT === null) o.ripEndT = e.t;
      if (e.type === 'handRePunch' && e.playerId === 'A' && e.data?.regain) {
        const s = (e.data.hand ?? e.data.arm) as Side;
        o.regainT[s] ??= e.t;
      }
      if (e.type === 'spacePast' && o.pastT === null) o.pastT = e.t;
      if (e.type === 'lossOfSupport') o.falls.push(`${e.playerId}@${e.t.toFixed(2)}`);
    }
    o.holding = Math.max(o.holding, A.block?.holdingS ?? 0, B.block?.holdingS ?? 0);
    if (o.ripEndT === null) continue;
    const oa = sim.arms?.obs('A');
    const ob = sim.arms?.obs('B');
    const core = sim.coreBody(B);
    const p = core.translation();
    const q = core.rotation();
    const loc = (w: Vec3): Vec3 => qInvRot(q, sub(w, p));
    for (const s of SIDES) {
      const a = oa?.[s];
      const b = ob?.[across(s)];
      if (!a || !b) continue;
      const palm = loc(a.palmContactWorld);
      const x = Math.abs(palm.x);
      const inside = a.touchingTarget === 'B' && palm.z > 0 && palm.y > 0.3 && palm.y < 0.66 && x < Math.min(Math.abs(loc(b.shoulderWorld).x), Math.abs(loc(b.elbowWorld).x)) - 0.02 && x <= Math.abs(loc(b.wristWorld).x) + 0.03;
      if (inside) o.onT[s] ??= sim.t;
      if (inside && a.pushId) o.pushT[s] ??= sim.t;
    }
  }
  sim.dispose();
  return o;
}

describe('plan 16 (p58), the blocker\'s regain', () => {
  const cap = loadState(CAP);
  const resumed = (F: BlockHandFight): Promise<Simulation> => resumeState(cap, { def: withHands(F), variant: VARIANT });

  it('resumed under HANDS_V11: once B\'s rip is stopped A\'s knocked left goes back onto B\'s chest inside his arms within 0.35 s, his right 0.1-0.9 s after it and pushing, both on within 1.2 s; nobody holds, falls or is past', { timeout: 120000 }, async () => {
    const on = await run(await resumed(HANDS_V11));
    expect(on.ripEndT).not.toBeNull();
    expect(Object.keys(on.regainT).sort()).toEqual(['left', 'right']);
    expect(on.regainT.left!).toBeLessThan(on.regainT.right!);
    expect(on.onT.left! - on.ripEndT!).toBeLessThan(0.35);
    const lag = on.onT.right! - on.onT.left!;
    expect(lag).toBeGreaterThanOrEqual(0.1);
    expect(lag).toBeLessThanOrEqual(0.9);
    expect(Math.max(on.onT.left!, on.onT.right!) - on.ripEndT!).toBeLessThan(1.2);
    expect(on.pushT.right! - on.ripEndT!).toBeLessThan(1.2);
    expect(on.pastT).toBeNull();
    expect(on.falls).toEqual([]);
    expect(on.holding).toBe(0);
  });

  it('twins from the same capture: on HANDS_V9 (as at p57) neither palm is on B inside his arms within 1.2 s of the stop; the regain with no stagger puts both hands in at once', { timeout: 120000 }, async () => {
    const v9 = await run(await resumed(HANDS_V9));
    expect(v9.regainT).toEqual({});
    for (const s of SIDES) expect(v9.onT[s] === undefined || v9.onT[s]! - v9.ripEndT! >= 1.2).toBe(true);
    const together = await run(await resumed({ ...HANDS_V11, id: `${HANDS_V11.id}-together`, regain: { ...HANDS_V11.regain!, secondS: HANDS_V11.regain!.firstS } }));
    expect(Math.abs(together.regainT.left! - together.regainT.right!)).toBeLessThan(0.1);
  });

  it('the regain only in the BL family', () => {
    const has = (d: FixtureDef): boolean => d.players.some((p) => !!(p.controller as { profile?: { handFight?: BlockHandFight } }).profile?.handFight?.regain);
    for (const d of allFixtures()) if (has(d)) expect(d.id).toMatch(/^BL-/);
    // (twin: the rep it is for has it)
    expect(has(FIX(ID))).toBe(true);
  });
});
