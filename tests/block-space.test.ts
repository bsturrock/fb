// Plan 16 (p55), space, not a man-lock (`BlockSpace`, SPACE_V1, `withSpace`, `BlockRequest.point`; `spaceFacts`,
// `nextSpace`, `spaceFront`, `slideAcross`, `rushAcross`, `toPointVelocity`; the simulation's `advanceSpace`, the hold's
// front, the summary's `rep`): a block request may carry a point on the ground. The rusher (defense) drives at it off the
// blocker's centre, for the edge; the blocker (offense) slides to stay on the line from the rusher to it. The pair's facts
// are read against the blocker's line to the point: how far the rusher is off his centre, whether he is past. A hold on a
// rusher off centre or past is given up (or counted as holding); a rusher past, or free, runs to the point and stops
// there. The rules on constructed inputs, then a constructed edge rush (the pass-rush set of BL-F13-rePunch without its
// re-punches, B 0.35 m to the outside, the point 6.4 m behind A) resumed from captures. Fault twins: no slide (the rusher
// past and at the point), a man-locked rusher (never at the point), a front that does not read the facts (the hold kept,
// nothing counted).
import { describe, expect, it } from 'vitest';
import type { FixtureDef } from '../src/sim/fixture';
import { allFixtures } from '../src/sim/fixtures';
import { BL_SCENES, blockScene } from '../src/sim/fixtures/blocking';
import { nextSpace, rushAcross, slideAcross, spaceFacts, spaceFront, SPACE_V1, toPointVelocity, type BlockSpace } from '../src/sim/controllers/block';
import { sideSignX } from '../src/sim/profiles';
import { Simulation, type PlayerRuntime } from '../src/sim/simulation';
import { summaryOf } from '../src/sim/sim-evidence';
import { dot, len, qRot, sub, v3, vc } from '../src/sim/vec';
import { captureState, resumeState, type StateCapture } from './state';
import { SLIDE_M } from './l3-pass';
import { FIX } from './helpers';
import { pace } from './runs';

const S = SPACE_V1;
const NO_SLIDE: BlockSpace = { ...S, id: 'space-no-slide', slide: { gainPerS: 0, maxMps: 0 } };

describe('plan 16 (p55), space: a point to rush for and to protect', () => {
  it("the pair's facts against the blocker's line to the point: off his centre across it, past once his hips are level along it; latched past, side, reached, closest; the front by space", () => {
    // the blocker at the origin, the point 6 m behind him (-z), the rusher 1.2 m in front (+z) and 0.1 m to +x
    const B = v3(0, 0, 0);
    const P = v3(0, 0, -6);
    const f = spaceFacts(B, v3(0.1, 0.9, 1.2), P);
    // (the line's left, (n.z, 0, -n.x) of n = -z, is -x: +x is off to the right, negative)
    expect(f.offM).toBeCloseTo(-0.1, 9);
    expect(f.aheadM).toBeCloseTo(-1.2, 9);
    expect(f.toPointM).toBeCloseTo(Math.hypot(0.1, 7.2), 9);
    // level with him along the line, and beyond: past
    expect(spaceFacts(B, v3(-0.5, 0, 0), P).aheadM).toBeCloseTo(0, 9);
    expect(spaceFacts(B, v3(-0.5, 0, -0.3), P).aheadM).toBeGreaterThan(0);
    // latched: past once, and stays; his side from the first read; reached within reach; the closest kept
    const a = nextSpace(undefined, f, 4, S);
    expect(a).toEqual({ ...f, side: -1, closestM: f.toPointM });
    const b = nextSpace(a, { offM: 0.6, aheadM: 0.01, toPointM: 5 }, 5, S);
    expect(b).toEqual({ offM: 0.6, aheadM: 0.01, toPointM: 5, side: -1, pastT: 5, closestM: 5 });
    const c = nextSpace(b, { offM: 0.2, aheadM: -0.4, toPointM: 0.8 }, 6, S);
    expect(c).toEqual({ offM: 0.2, aheadM: -0.4, toPointM: 0.8, side: -1, pastT: 5, reachedT: 6, closestM: 0.8 });
    expect(nextSpace(c, { offM: 0, aheadM: 1, toPointM: 3 }, 7, S)).toMatchObject({ pastT: 5, reachedT: 6, closestM: 0.8 });
    // the front: in front within half a man of his centre and not past; (twins) half a man off, past, either way
    expect(spaceFront(S, { offM: S.halfManM - 0.01 })).toBe(true);
    expect(spaceFront(S, { offM: -(S.halfManM - 0.01) })).toBe(true);
    expect(spaceFront(S, { offM: S.halfManM })).toBe(false);
    expect(spaceFront(S, { offM: -S.halfManM })).toBe(false);
    expect(spaceFront(S, { offM: 0, pastT: 5 })).toBe(false);
    // without space (no profile, no state) the rule says nothing
    expect(spaceFront(undefined, { offM: 1, pastT: 5 })).toBe(true);
    expect(spaceFront(S, undefined)).toBe(true);
  });

  it("the blocker's slide onto the rusher's line to the point, the rusher's rush for the edge, the run to the point; constructed", () => {
    const dir = v3(0, 0, 1);
    const P = v3(0, 0, -6);
    // the blocker at the origin facing the rusher 1.2 m in front of him; the rusher on the line: the slide is his speed across it
    const on = slideAcross(S.slide, v3(0, 0, 0), v3(0, 0, 1.2), v3(0.5, 0, -0.3), P, dir);
    expect(on.x).toBeCloseTo(0.5, 9);
    expect(on.z).toBeCloseTo(0, 9);
    // the rusher 0.2 m to +x: the line from him to the point passes 0.2 * 6 / 7.2 m to +x at the blocker; he slides toward it
    const off = slideAcross(S.slide, v3(0, 0, 0), v3(0.2, 0, 1.2), v3(), P, dir);
    expect(off.x).toBeGreaterThan(0);
    expect(off.x).toBeCloseTo(S.slide.gainPerS * (0.2 * 6) / Math.hypot(0.2, 7.2) * Math.cos(Math.atan2(0.2, 7.2)), 2);
    // (twin: no gain, a man still) and capped
    expect(len(slideAcross({ gainPerS: 0, maxMps: 0 }, v3(0, 0, 0), v3(0.2, 0, 1.2), v3(1, 0, 0), P, dir))).toBe(0);
    expect(len(slideAcross(S.slide, v3(0, 0, 0), v3(3, 0, 1.2), v3(2, 0, 0), P, dir))).toBeCloseTo(S.slide.maxMps, 9);
    // the rusher (at +z facing the blocker, dir -z) square in front, his side +x (offM < 0 on that side: side -1): out at
    // the edge servo's speed, capped; at the edge only his drive at the point across his line (none on the line)
    const rdir = v3(0, 0, -1);
    const sq = rushAcross(S.rush, v3(0, 0, 1.2), v3(0, 0, 0), P, -1, rdir);
    expect(sq.x).toBeCloseTo(Math.min(S.rush.mps, S.rush.gainPerS * S.rush.edgeM), 9);
    const other = rushAcross(S.rush, v3(0, 0, 1.2), v3(0, 0, 0), P, 1, rdir);
    expect(other.x).toBeCloseTo(-sq.x, 9);
    const edge = rushAcross(S.rush, v3(S.rush.edgeM, 0, 1.2), v3(0, 0, 0), P, -1, rdir);
    expect(len(edge)).toBeLessThan(0.5 * S.rush.mps);
    expect(len(edge)).toBeGreaterThan(0);
    // the run: full speed far off, braked near, stopped short of it by `stopM`
    expect(len(toPointVelocity(S.run, v3(0, 0, 4), P))).toBeCloseTo(S.run.mps, 9);
    expect(len(toPointVelocity(S.run, v3(0, 0, -5), P))).toBeCloseTo(Math.sqrt(2 * S.run.brakeMps2 * (1 - S.run.stopM)), 9);
    expect(len(toPointVelocity(S.run, v3(0, 0, -6 + S.run.stopM * 0.9), P))).toBe(0);
    expect(toPointVelocity(S.run, v3(0, 0, -4), P).z).toBeLessThan(0);
  });

  // the edge rush: BL-F13-rePunch's pass-rush set without its re-punches (A two-point offense holds at 0.5, his hands
  // inside on HANDS_V7; B three-point defense drives at 0.6), B 0.35 m to A's outside, the point 6.4 m behind A (as p55 built
  // it: the outside palms on the shoulder tops, the clause as he is; BL-F13 is on his arms since p56)
  const s13 = BL_SCENES.find((x) => x.id === 'BL-F13-rePunch')!;
  const edge = (space: BlockSpace | null, rusher: BlockSpace | null = space, durationS = 8): FixtureDef => {
    const d = blockScene({ ...s13, id: 'BL-T-edge', durationS, outsideOnArm: false, overSet: false, offsetX: 0.35, A: { ...s13.A, rePunches: undefined }, B: { ...s13.B, rePunches: undefined }, ...(space ? { point: { x: 0, behindM: 6.4, space } } : {}) }, FIX('L3-F6-hold'));
    if (space && !rusher) {
      // (the rusher man-locked: his profile without space, his point ignored)
      const c = d.players[1].controller as { profile: { id: string; space?: BlockSpace } };
      const { space: _, ...p } = c.profile;
      c.profile = { ...p, id: p.id.replace(`+${space.id}`, '') };
    }
    return d;
  };
  const VARIANT = ['players.0.controller.profile', 'players.1.controller.profile'];
  const caps = new Map<string, StateCapture>();
  async function captured(at: number, plain = false): Promise<StateCapture> {
    const k = `${at}${plain ? ' plain' : ''}`;
    if (!caps.has(k)) {
      const sim = await Simulation.create(edge(plain ? null : S));
      while (sim.t < at - 1e-9) {
        sim.stepTick();
        await pace();
      }
      caps.set(k, captureState(sim));
      sim.dispose();
    }
    return caps.get(k)!;
  }
  interface Out {
    /** after the first contact and its settling (0.3 s), the most the rusher was off the blocker's centre (m) */
    maxOffM: number;
    pastT: number | null;
    reachedT: number | null;
    /** the rusher's distance to the point and speed at the end */
    endToPointM: number;
    endMps: number;
    /** after he first came within reach of it, the most his distance to the point grew from its least (m) */
    awayM: number;
    /** the blocker's travel across the field (m) */
    slidM: number;
    /** the most a planted foot of the blocker's slid from its anchor (m); the least gap between his feet across his body (m, negative: crossed) */
    driftM: number;
    minSepM: number;
    holding: number;
    givenUp: number[];
    falls: string[];
    rep: unknown;
  }
  async function run(def: FixtureDef, at: number, endS: number, faults?: Record<string, boolean>, plain = false): Promise<Out> {
    const s = await resumeState(await captured(at, plain), { def, variant: VARIANT, ...(faults ? { faults: { block: faults } } : {}) });
    const P = Object.fromEntries(s.players.map((p) => [p.id, p])) as Record<'A' | 'B', PlayerRuntime>;
    const pt = def.players[0].controller!.kind === 'block' ? (def.players[0].controller as { request: { point?: { x: number; z: number } } }).request.point : undefined;
    const n0 = s.events.length;
    const x0 = P.A.proxy.body.translation().x;
    const o: Out = { maxOffM: 0, pastT: null, reachedT: null, endToPointM: NaN, endMps: NaN, awayM: 0, slidM: 0, driftM: 0, minSepM: Infinity, holding: 0, givenUp: [], falls: [], rep: null };
    let onT: number | null = null;
    let least = Infinity;
    const lx = sideSignX(def.players[0].body, 'left');
    while (!s.done && s.t < endS - 1e-9) {
      s.stepTick();
      await pace();
      const sp = P.A.block?.space;
      if (onT === null && P.A.block?.phase === 'engaged') onT = s.t;
      if (sp && onT !== null && s.t > onT + 0.3 && sp.pastT === undefined) o.maxOffM = Math.max(o.maxOffM, Math.abs(sp.offM));
      const r = P.B.spaceRep;
      if (r?.reachedT !== undefined) {
        least = Math.min(least, r.toPointM);
        o.awayM = Math.max(o.awayM, r.toPointM - least);
      }
      if (!P.A.rag && P.A.feet) {
        for (const side of ['left', 'right'] as const) {
          const f = P.A.feet.feet[side];
          if (f.mode === 'planted' && !f.tentative) o.driftM = Math.max(o.driftM, f.driftM);
        }
        const xw = qRot(P.A.proxy.body.rotation(), v3(1, 0, 0));
        o.minSepM = Math.min(o.minSepM, lx * dot(sub(P.A.feet.feet.left.ankleW, P.A.feet.feet.right.ankleW), xw));
      }
    }
    for (const e of s.events.slice(n0)) {
      if (e.type === 'lossOfSupport') o.falls.push(`${e.playerId}@${e.t.toFixed(2)}`);
      if (e.type === 'handHoldEnd' && (e.data as { why: string }).why === 'givenUp') o.givenUp.push(e.t);
    }
    const r = P.B.spaceRep;
    o.pastT = r?.pastT ?? null;
    o.reachedT = r?.reachedT ?? null;
    if (pt) o.endToPointM = len(sub(v3(pt.x, 0, pt.z), { ...vc(P.B.proxy.body.translation()), y: 0 }));
    o.endMps = len({ ...vc(P.B.proxy.body.linvel()), y: 0 });
    o.slidM = Math.abs(P.A.proxy.body.translation().x - x0);
    o.holding = P.A.block?.holdingS ?? 0;
    o.rep = (summaryOf(s as never) as { rep?: unknown }).rep ?? null;
    s.dispose();
    return o;
  }

  it('the edge rush: the blocker slides with the rusher and stays in front of him, his feet planted and apart; fault twin: without the slide the rusher gets past him, runs to the point and stops there', async () => {
    const on = await run(edge(S), 3.3, 8);
    expect(on.falls, 'on: nobody falls').toEqual([]);
    expect(on.pastT, 'on: never past').toBeNull();
    expect(on.maxOffM, 'on: within half a man of his centre').toBeLessThan(S.halfManM);
    expect(on.slidM, 'on: the blocker slid across the field with him').toBeGreaterThan(2);
    expect(on.driftM, 'on: no skate').toBeLessThan(SLIDE_M);
    expect(on.minSepM, 'on: his feet never cross').toBeGreaterThan(0.08);
    expect(on.rep, 'on: the summary has the rep').toMatchObject({ B: { pastT: null, reachedT: null } });
    const off = await run(edge(NO_SLIDE, NO_SLIDE, 10), 3.3, 10);
    expect(off.falls, 'off: nobody falls').toEqual([]);
    expect(off.maxOffM, 'off: off his centre').toBeGreaterThan(S.halfManM);
    expect(off.pastT, 'off: past him').not.toBeNull();
    expect(off.reachedT, 'off: at the point').not.toBeNull();
    expect(off.reachedT!).toBeGreaterThan(off.pastT!);
    expect(off.endToPointM, 'off: stopped at the point').toBeLessThan(S.run.stopM + 0.1);
    expect(off.endMps, 'off: stopped').toBeLessThan(0.1);
    expect(off.awayM, 'off: does not turn back').toBeLessThan(0.1);
  });

  it('fault twin: a man-locked rusher (no space) against the same still blocker never gets to the point', async () => {
    const lock = await run(edge(NO_SLIDE, null, 10), 3.3, 10);
    expect(lock.falls).toEqual([]);
    expect(lock.reachedT).toBeNull();
    expect(lock.endToPointM).toBeGreaterThan(5);
  });

  it("a hold on a rusher who goes off the blocker's centre is given up after its let-go time and counted as holding; fault twin: a front that does not read the facts keeps it and counts nothing", async () => {
    // (captured with the slide on, A's hands holding B; resumed with A no longer sliding: B works off his centre)
    const on = await run(edge(NO_SLIDE), 3.85, 4.6);
    expect(on.givenUp.length, 'given up').toBeGreaterThanOrEqual(1);
    expect(on.holding).toBeGreaterThan(0.1);
    expect(on.holding).toBeLessThan(0.13);
    const twin = await run(edge(NO_SLIDE), 3.85, 4.6, { spaceFrontless: true });
    expect(twin.givenUp).toEqual([]);
    expect(twin.holding).toBe(0);
  });

  it('space only where a scene asks for it: outside the BL family no man has a point or space; in it a man has a point exactly when his profile has space and his scene a point; no summary has a rep without one; (twin) the constructed scene with one has it', async () => {
    for (const d of allFixtures()) {
      const scene = BL_SCENES.find((x) => x.id === d.id);
      for (const p of d.players) {
        const c = p.controller as { kind?: string; request?: { point?: unknown }; profile?: { space?: unknown } } | undefined;
        const has = c?.request?.point !== undefined;
        expect(c?.profile?.space !== undefined, `${d.id} ${p.id}: space with the point`).toBe(has);
        // (plan 17: and every block man of a PL play, his point the quarterback's spot)
        expect(has, `${d.id} ${p.id}: a point only in a BL scene that asks for one, or a PL play's block man`).toBe((d.milestone === 'BL' && !!scene?.point) || (d.milestone === 'PL' && c?.kind === 'block'));
      }
    }
    const plain = await run(edge(null), 3.3, 3.5, undefined, true);
    expect(plain.rep).toBeNull();
    const pointed = await run(edge(S), 3.3, 3.5);
    expect(pointed.rep).toMatchObject({ A: { pastT: null }, B: { pastT: null } });
  });
});
