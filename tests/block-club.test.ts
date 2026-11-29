// Plan 16 (p58), the club (`HandClub`, HANDS_V10; user, 2026-11-29: "a wide swipe or punch that knocks the lineman to the
// side, and should read as one"): a rip's chop is a club. The clubbing arm is wound up out wide of his own shoulder and
// sweeps through his man's upper arm, his trunk in it; the hit pushes his man across the line between them toward the
// club's way (a force pair, him as much back) and turns his man's struck shoulder forward as his arm is carried off.
// Resumed from a capture of BL-F15's rep (HANDS_V9 as registered) at 3.85 s, before either chop is begun, under HANDS_V10
// and twins: the knockless club (no shove, no struck body, no carry) for what the knock does; V9 (the rip's own chop)
// for the arc. Fault twins: the shove off (n 0), A not moved sideways; the struck body off, A not turned at the hit.
import { describe, expect, it } from 'vitest';
import type { FixtureDef } from '../src/sim/fixture';
import { allFixtures } from '../src/sim/fixtures';
import { blockScene } from '../src/sim/fixtures/blocking';
import { RIP_P58 } from './rip-set-p58';
import { HANDS_V9, HANDS_V10, type BlockHandFight, type HandClub } from '../src/sim/controllers/block';
import { Simulation, type PlayerRuntime } from '../src/sim/simulation';
import { captureState, resumeState, type StateCapture } from './state';
import { FIX } from './helpers';
import { pace } from './runs';

describe('plan 16 (p58), the club', () => {
  // (p60: BL-F15-rip's set as registered p58-p59, tests/rip-set-p58.ts)
  const s15 = RIP_P58;
  const scene = (F: BlockHandFight): FixtureDef => blockScene({ ...s15, id: 'BL-T-club', handFight: F }, FIX('L3-F6-hold'));
  const club = (o: Partial<Omit<HandClub, 'struck'>> & { struck?: Partial<HandClub['struck']> }): BlockHandFight => {
    const C = HANDS_V10.club!;
    return { ...HANDS_V10, id: `${HANDS_V10.id}-twin`, club: { ...C, ...o, struck: { ...C.struck, ...o.struck } } };
  };
  const KNOCKLESS = club({ shove: { ...HANDS_V10.club!.shove, n: 0 }, struck: { carryM: 0, turnDeg: 0, rollDeg: 0 } });
  const VARIANT = ['players.0.controller.profile', 'players.1.controller.profile'];
  const CAP_T = 3.85;
  let cap: StateCapture | null = null;
  async function captured(): Promise<StateCapture> {
    if (!cap) {
      const sim = await Simulation.create(scene(HANDS_V9));
      while (sim.t < CAP_T - 1e-9) {
        sim.stepTick();
        await pace();
      }
      cap = captureState(sim);
      sim.dispose();
    }
    return cap;
  }
  interface Row {
    t: number;
    mid: { x: number; z: number };
    yawDeg: number;
  }
  interface Out {
    hitT: number | null;
    club: boolean;
    /** from the chop's start (the wind-up over) to the hit (s) */
    loadToHitS: number;
    /** the clubbing palm's most out from his own shoulder along his shoulder line while it swipes (m), and its height over the shoulder then (m) */
    outM: number;
    upM: number;
    pastT: number | null;
    reachedT: number | null;
    falls: string[];
    holding: number;
    rows: Row[];
  }
  async function run(F: BlockHandFight, toS = 6): Promise<Out> {
    const s = await resumeState(await captured(), { def: scene(F), variant: VARIANT });
    const P = Object.fromEntries(s.players.map((p) => [p.id, p])) as Record<'A' | 'B', PlayerRuntime>;
    const o: Out = { hitT: null, club: false, loadToHitS: NaN, outM: -Infinity, upM: NaN, pastT: null, reachedT: null, falls: [], holding: 0, rows: [] };
    let ev = s.events.length;
    let chopT = NaN;
    while (!s.done && s.t < toS - 1e-9) {
      s.stepTick();
      await pace();
      for (; ev < s.events.length; ev++) {
        const e = s.events[ev] as { type: string; t: number; playerId?: string; data?: { club?: boolean } };
        if (e.type === 'handKnock' && e.playerId === 'B' && o.hitT === null) {
          o.hitT = e.t;
          o.club = !!e.data?.club;
          o.loadToHitS = e.t - chopT;
        }
        if (e.type === 'spacePast' && o.pastT === null) o.pastT = e.t;
        if (e.type === 'spaceReached' && o.reachedT === null) o.reachedT = e.t;
        if (e.type === 'lossOfSupport') o.falls.push(`${e.playerId}@${e.t.toFixed(2)}`);
      }
      o.holding = Math.max(o.holding, P.A.block?.holdingS ?? 0, P.B.block?.holdingS ?? 0);
      if (P.A.rag || P.B.rag) continue;
      const w = P.B.block?.hands?.right;
      if (w?.doing === 'swiping' && w.swipe?.stage === 'chop' && Number.isNaN(chopT)) chopT = w.swipe.stageT;
      const LB = P.B.pose!.jointLandmarksWorld;
      const rx = LB.rightShoulder.x - LB.leftShoulder.x;
      const rz = LB.rightShoulder.z - LB.leftShoulder.z;
      const rl = Math.hypot(rx, rz);
      const out = ((LB.rightPalm.x - LB.rightShoulder.x) * rx + (LB.rightPalm.z - LB.rightShoulder.z) * rz) / rl;
      if (w?.doing === 'swiping' && out > o.outM) {
        o.outM = out;
        o.upM = LB.rightPalm.y - LB.rightShoulder.y;
      }
      const LA = P.A.pose!.jointLandmarksWorld;
      o.rows.push({ t: s.t, mid: { x: (LA.leftShoulder.x + LA.rightShoulder.x) / 2, z: (LA.leftShoulder.z + LA.rightShoulder.z) / 2 }, yawDeg: (Math.atan2(LA.rightShoulder.x - LA.leftShoulder.x, LA.rightShoulder.z - LA.leftShoulder.z) * 180) / Math.PI });
    }
    s.dispose();
    return o;
  }
  /**
   * A's shoulders against the twin's from the hit to `toS` after it: the most moved toward his right (the club's way:
   * along the twin's shoulder line, m) and the most turned with his struck (left) shoulder forward (the shoulder line
   * turned to his right, deg, +).
   */
  function knock(on: Out, twin: Out, sideS: number, turnS: number): { sideM: number; turnDeg: number } {
    let sideM = -Infinity;
    let turnDeg = -Infinity;
    for (const r of on.rows) {
      const dt = r.t - on.hitT!;
      if (dt < 0 || dt > Math.max(sideS, turnS) + 1e-9) continue;
      const b = twin.rows.find((x) => Math.abs(x.t - r.t) < 1e-6)!;
      const y = (b.yawDeg * Math.PI) / 180;
      if (dt <= sideS + 1e-9) sideM = Math.max(sideM, (r.mid.x - b.mid.x) * Math.sin(y) + (r.mid.z - b.mid.z) * Math.cos(y));
      let d = b.yawDeg - r.yawDeg;
      while (d > 180) d -= 360;
      while (d < -180) d += 360;
      if (dt <= turnS + 1e-9) turnDeg = Math.max(turnDeg, d);
    }
    return { sideM, turnDeg };
  }

  it('resumed under HANDS_V10: the club wound up 0.35 m or more out of his own shoulder and over it (V9: under 0.25 m), the hit 0.15 s or less after the wind-up; A knocked 0.12 m or more toward his right in 0.45 s and turned 10 deg or more, his struck shoulder forward, in 0.35 s (against the knockless club); B past and at the point; nobody holds or falls', { timeout: 180000 }, async () => {
    const on = await run(HANDS_V10);
    const twin = await run(KNOCKLESS);
    const v9 = await run(HANDS_V9);
    expect(on.club).toBe(true);
    expect(on.hitT).not.toBeNull();
    expect(on.loadToHitS).toBeLessThanOrEqual(0.15);
    expect(on.outM).toBeGreaterThan(0.35);
    expect(on.upM).toBeGreaterThan(0);
    expect(v9.club).toBe(false);
    expect(v9.outM).toBeLessThan(0.25);
    // the knockless club meets the arm on the same tick
    expect(twin.hitT).toBeCloseTo(on.hitT!, 6);
    const k = knock(on, twin, 0.45, 0.35);
    expect(k.sideM).toBeGreaterThan(0.12);
    expect(k.turnDeg).toBeGreaterThan(10);
    expect(on.pastT).not.toBeNull();
    expect(on.reachedT).not.toBeNull();
    expect(on.falls).toEqual([]);
    expect(on.holding).toBe(0);
  });

  it('fault twins from the same capture: the club without its shove (n 0), A moved under 0.05 m toward his right; without the struck body (no turn, no roll), A turned under 8 deg in 0.35 s', { timeout: 180000 }, async () => {
    const twin = await run(KNOCKLESS);
    const shoveless = await run(club({ shove: { ...HANDS_V10.club!.shove, n: 0 } }));
    expect(shoveless.hitT).toBeCloseTo(twin.hitT!, 6);
    expect(knock(shoveless, twin, 0.45, 0.35).sideM).toBeLessThan(0.05);
    const bodiless = await run(club({ struck: { turnDeg: 0, rollDeg: 0 } }));
    expect(bodiless.hitT).toBeCloseTo(twin.hitT!, 6);
    expect(knock(bodiless, twin, 0.45, 0.35).turnDeg).toBeLessThan(8);
  });

  it('the club only where a scene asks for it, in the BL family', () => {
    for (const d of allFixtures()) {
      const ps = d.players.map((p) => (p.controller as { profile?: { handFight?: BlockHandFight } }).profile);
      if (ps.some((p) => !!p?.handFight?.club)) expect(d.id).toMatch(/^BL-/);
    }
    // (twin: the constructed scene uses it)
    expect(scene(HANDS_V10).players.some((p) => !!(p.controller as { profile?: { handFight?: BlockHandFight } }).profile?.handFight?.club)).toBe(true);
  });
});
