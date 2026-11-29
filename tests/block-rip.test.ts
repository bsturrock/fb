// Plan 16 (p55), the rip (`HandRip`, HANDS_V8, `BlockRequest.rips`): the rusher's inside arm driven low to high up
// through the blocker's armpit on that side, his other hand chopping that arm (a swipe), the corner turned from the rip's
// start; lifted (off the blocker's centre by half a man, not past), he runs on past to the point. Constructed: the
// geometry, the hand's stages, the body, the lift opening nothing. Resumed from captures of a constructed edge rush
// (BL-F14's set on HANDS_V8, B ripping with his left at 4.6 s, the point 6.4 m behind A): against a late slide the arm
// is lifted and B gets past and reaches the point; against a square blocker nothing is lifted; against a blocker sliding
// back in front after the lift the run ends as he is back in front; square, it is not thrown; against a blocker who reads
// it and slides back in front as it loads, it is not driven. Fault twins: no rip (never past), thrown square (driven,
// nothing lifted), the lift ungated too (lifted square in front), the run blind to the blocker back in front (runs on to
// its time), the blocker not reading it (lifted, past), driven whatever (driven, nothing lifted).
import { describe, expect, it } from 'vitest';
import type { FixtureDef } from '../src/sim/fixture';
import { allFixtures } from '../src/sim/fixtures';
import { BL_SCENES, blockScene } from '../src/sim/fixtures/blocking';
import { RIP_P58 } from './rip-set-p58';
import { easeMinJerk, handsBody, HANDS_V8, nextHand, openedBy, ripPass, ripRunVelocity, ripThrough, SPACE_V1, type BlockSpace, type HandIntent, type HandKnockFact, type HandRip, type HandState } from '../src/sim/controllers/block';
import { Simulation, type PlayerRuntime } from '../src/sim/simulation';
import { v3 } from '../src/sim/vec';
import { captureState, resumeState, type StateCapture } from './state';
import { depth, drawnShapes, VIS_M } from './visible';
import { FIX } from './helpers';
import { pace } from './runs';

const F = HANDS_V8;
const RR = F.rip!;
const home = (o: Partial<HandState> = {}): HandState => ({ doing: 'home', since: 0, on: true, pushing: true, where: 'chest', lane: 'inside', ...o });

describe('plan 16 (p55), the rip', () => {
  it('the pass point under his upper arm and out from his trunk, the follow-through over the outside of his shoulder, the run past along his line out at the edge; constructed', () => {
    // his left shoulder 0.2 m to +x of his centre, his upper arm straight ahead (+z)
    const sh = v3(0.2, 1.4, 0);
    const el = v3(0.2, 1.4, 0.3);
    const root = v3(0, 1, 0);
    const p = ripPass(RR, sh, el, root);
    expect(p.x).toBeCloseTo(0.2 + RR.pass.outM, 9);
    expect(p.y).toBeCloseTo(1.4 - RR.pass.underM, 9);
    expect(p.z).toBeCloseTo(0.3 * RR.pass.alongF, 9);
    // (twin: his other side, out the other way)
    expect(ripPass(RR, v3(-0.2, 1.4, 0), v3(-0.2, 1.4, 0.3), root).x).toBeCloseTo(-0.2 - RR.pass.outM, 9);
    const T = ripThrough(RR, sh, root);
    expect(T.x).toBeCloseTo(0.2 + RR.thru.outM, 9);
    expect(T.y).toBeCloseTo(1.4 + RR.thru.upM, 9);
    // the blocker at the origin, the point 6 m behind him (-z): the line's left (n.z, 0, -n.x) is -x; the rusher 0.3 m
    // off on it (side +1): along the line at the run's speed, out at the edge servo's (short of the edge by 0.16 m)
    const P = v3(0, 0, -6);
    const v = ripRunVelocity(RR.run, SPACE_V1, v3(-0.3, 0, 1), v3(0, 0, 0), P, 1);
    expect(v.z).toBeCloseTo(-RR.run.mps, 9);
    expect(v.x).toBeCloseTo(-SPACE_V1.rush.gainPerS * (SPACE_V1.rush.edgeM - 0.3), 9);
    // past the edge: never back in; (twin) the other side, out the other way
    const wide = ripRunVelocity(RR.run, SPACE_V1, v3(-0.7, 0, 1), v3(0, 0, 0), P, 1);
    expect(wide.x).toBeCloseTo(0, 9);
    expect(ripRunVelocity(RR.run, SPACE_V1, v3(0.3, 0, 1), v3(0, 0, 0), P, -1).x).toBeCloseTo(-v.x, 9);
  });

  it("the hand's stages: the load held while he closes, the drive, the lift taken, the run past until the blocker is back in front or its time is up, a failed rip back on him; the chop stays home while the rip is on; constructed", () => {
    const t0 = 4;
    const from = v3(0.05, -0.1, 0.5);
    const a = nextHand(home(), undefined, t0, { fight: F, ripDue: { n: 0 }, palmL: from });
    expect(a).toEqual({ doing: 'ripping', since: t0, rips: 1, rip: { n: 0, stage: 'load', stageT: t0, fromL: from } });
    const off = (i: HandIntent, o: Partial<HandState> = {}): HandState => ({ ...i, on: false, pushing: false, where: null, lane: 'inside', ...o });
    // the load's time over, not in reach: held, closing, up to the close's time; in reach: the drive
    const tl = t0 + RR.loadS;
    expect(nextHand(off(a), undefined, tl + 0.1, { fight: F }).rip!.stage).toBe('load');
    expect(nextHand(off(a), undefined, tl + RR.closeS, { fight: F, palmL: from }).rip!.stage).toBe('drive');
    const d = nextHand(off(a), undefined, tl, { fight: F, ripReach: true, palmL: from });
    expect(d.rip).toEqual({ n: 0, stage: 'drive', stageT: tl, fromL: from });
    // (twin: the load's own time is not cut short by reach)
    expect(nextHand(off(a), undefined, tl - 0.01, { fight: F, ripReach: true }).rip!.stage).toBe('load');
    // square in front of him again as it would drive: not driven, back on him (re-fitting from where it is)
    expect(nextHand(off(a), undefined, tl, { fight: F, ripReach: true, ripSquare: true, palmL: from })).toEqual({ doing: 'refitting', since: tl, rips: 1, rippedT: tl, fromL: from });
    expect(nextHand(off(a), undefined, tl + RR.closeS, { fight: F, ripSquare: true }).doing).toBe('refitting');
    // the drive meets his arm: the lift taken, the pass point held
    const pw = v3(1, 1.3, 2);
    const m = nextHand(off(d, { hit: tl + 0.1 }), undefined, tl + 0.11, { fight: F, passW: pw });
    expect(m.rip).toEqual({ n: 0, stage: 'drive', stageT: tl, fromL: from, liftT: tl + 0.1, passW: pw });
    // (a hit from before this drive is not its lift)
    expect(nextHand(off(d, { hit: tl - 0.5 }), undefined, tl + 0.11, { fight: F, passW: pw }).rip!.liftT).toBeUndefined();
    // the drive's time over: lifted, the run; not lifted, back on him (re-fitting from where it is), the body's way back from then
    const td = tl + RR.driveS;
    const r = nextHand(off(m), undefined, td, { fight: F });
    expect(r.rip).toEqual({ n: 0, stage: 'run', stageT: td, liftT: tl + 0.1 });
    const pl = v3(0.1, 0.2, 0.4);
    expect(nextHand(off(d), undefined, td, { fight: F, palmL: pl })).toEqual({ doing: 'refitting', since: td, rips: 1, rippedT: td, fromL: pl });
    // the run: on while the blocker is not back in front; back in front, or its time up, back on him
    expect(nextHand(off(r), undefined, td + 0.5, { fight: F }).doing).toBe('ripping');
    expect(nextHand(off(r), undefined, td + 0.5, { fight: F, ripBack: true }).doing).toBe('refitting');
    expect(nextHand(off(r), undefined, td + RR.run.s, { fight: F }).doing).toBe('refitting');
    // the chop: a swipe ending while the other hand rips stays home; (twin) without, it re-fits as ever
    const sw: HandIntent = { doing: 'swiping', since: t0, swipes: 1, swipe: { n: 0, at: 'left', stage: 'chop', stageT: t0 + 0.14 } };
    const te = t0 + 0.14 + F.swipe!.arc!.chopS;
    expect(nextHand(off(sw), undefined, te, { fight: F, ripOn: true }).doing).toBe('home');
    expect(nextHand(off(sw), undefined, te, { fight: F }).doing).toBe('refitting');
  });

  it('the body: over and down on the rip side as it loads, that shoulder through as it drives, held in the run, back to none after; a lift opens nothing; constructed', () => {
    const B = RR.body!;
    const at = (rip: HandIntent['rip'], t: number) => handsBody(F, { left: { doing: 'ripping', since: 4, rips: 1, rip }, right: { doing: 'home', since: 0 } }, undefined, t);
    const l = at({ n: 0, stage: 'load', stageT: 4 }, 4 + RR.loadS / 2);
    expect(l.dipDeg).toBeCloseTo(B.dipDeg * easeMinJerk(0.5), 9);
    // (his left: down to his left is a negative roll; through, his left shoulder forward, a negative turn)
    expect(l.rollDeg).toBeCloseTo(-B.rollDeg * easeMinJerk(0.5), 9);
    expect(l.turnDeg).toBeCloseTo(0, 9);
    const close = (x: { dipDeg: number; rollDeg: number; turnDeg: number }, y: { dipDeg: number; rollDeg: number; turnDeg: number }) => {
      expect(x.dipDeg).toBeCloseTo(y.dipDeg, 6);
      expect(x.rollDeg).toBeCloseTo(y.rollDeg, 6);
      expect(x.turnDeg).toBeCloseTo(y.turnDeg, 6);
    };
    close(at({ n: 0, stage: 'drive', stageT: 4.2 }, 4.2 + RR.driveS), { dipDeg: B.dipDeg, rollDeg: -B.rollDeg, turnDeg: -B.turnDeg });
    close(at({ n: 0, stage: 'run', stageT: 4.5, liftT: 4.4 }, 5), { dipDeg: B.dipDeg, rollDeg: -B.rollDeg, turnDeg: -B.turnDeg });
    const back = F.refit!.path!.s;
    const after = (t: number) => handsBody(F, { left: { doing: 'refitting', since: 5, rippedT: 5 }, right: { doing: 'home', since: 0 } }, undefined, t);
    close(after(5 + back / 2), { dipDeg: B.dipDeg * 0.5, rollDeg: -B.rollDeg * 0.5, turnDeg: -B.turnDeg * 0.5 });
    close(after(5 + back + 0.01), { dipDeg: 0, rollDeg: 0, turnDeg: 0 });
    // a lifted hand off him opens nothing to the man who lifted it; (twin) a chop's knock does
    const k: HandKnockFact = { t: 5, dirW: v3(0, 1, 0), palmW: v3(), by: 'B', ended: true };
    const his = (kn: HandKnockFact): Record<'left' | 'right', HandState> => ({ left: home({ on: false, pushing: false, where: null, knock: kn }), right: home() });
    expect(openedBy('B', his({ ...k, lift: true }), F)).toBe(false);
    expect(openedBy('B', his(k), F)).toBe(true);
  });

  // the edge rush on HANDS_V8, B ripping with his (inside) left at A's left at 4.6 s; `slide` A's (p59: the edge rush's
  // set as BL-F14 had it until p59, BL-F15's, its rips, hand fight, point and length set here)
  // (p60: BL-F15-rip's set as registered p58-p59, tests/rip-set-p58.ts)
  const s14 = RIP_P58;
  const LATE: BlockSpace = { ...SPACE_V1, id: 'space-late', slide: { gainPerS: SPACE_V1.slide.gainPerS, maxMps: 0.4 } };
  // (no rip: asked for after the end, so a capture's request still has one)
  const scene = (slide: BlockSpace, rip: HandRip = RR, rips = true, durationS = 9): FixtureDef =>
    blockScene({ ...s14, id: 'BL-T-rip', durationS, handFight: { ...F, rip }, B: { ...s14.B, rips: [{ atS: rips ? 4.6 : 99, hand: 'left' as const }] }, point: { x: 0, behindM: 6.4, space: slide } }, FIX('L3-F6-hold'));
  const VARIANT = ['players.0.controller.profile', 'players.1.controller.profile'];
  const caps = new Map<string, StateCapture>();
  async function captured(slide: BlockSpace, at: number): Promise<StateCapture> {
    const k = `${slide.id}@${at}`;
    if (!caps.has(k)) {
      const sim = await Simulation.create(scene(slide));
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
    throws: number;
    drives: number;
    lifts: { t: number; offM: number; pushEnded: boolean }[];
    ends: { t: number; lifted: boolean; ran: boolean }[];
    pastT: number | null;
    reachedT: number | null;
    /** as the lift is taken, A's hand on that side on B or holding him */
    heldAtLift: boolean | null;
    /** the most B's ripping arm (upper arm, forearm, palm) went into A's trunk or head while it ripped (m) */
    intoTrunkM: number;
    /** after the lift, when the rusher was first back within half a man of A's centre (s) */
    backT: number | null;
    endOffM: number;
    /** after the rip's end, when A's left hand (the one chopped) was first back on B (s) */
    aLeftBackT: number | null;
    holdingA: number;
    falls: string[];
  }
  async function run(cap: StateCapture, def: FixtureDef, endS: number, faults?: Record<string, boolean>, liftedBefore = false): Promise<Out> {
    const s = await resumeState(cap, { def, variant: VARIANT, ...(faults ? { faults: { block: faults } } : {}) });
    const P = Object.fromEntries(s.players.map((p) => [p.id, p])) as Record<'A' | 'B', PlayerRuntime>;
    const o: Out = { throws: 0, drives: 0, aLeftBackT: null, lifts: [], ends: [], pastT: null, reachedT: null, heldAtLift: null, intoTrunkM: 0, backT: null, endOffM: NaN, holdingA: 0, falls: [] };
    const n0 = s.events.length;
    let ev = n0;
    const R = def.ragdoll!;
    while (!s.done && s.t < endS - 1e-9) {
      s.stepTick();
      await pace();
      for (; ev < s.events.length; ev++) {
        const e = s.events[ev];
        const d = e.data as Record<string, unknown>;
        if (e.type === 'handRip') o.throws++;
        if (e.type === 'handRipDrive') o.drives++;
        if (e.type === 'handRipLift') o.lifts.push({ t: e.t, offM: d.offM as number, pushEnded: d.pushEnded as boolean });
        if (e.type === 'handRipEnd') o.ends.push({ t: e.t, lifted: d.lifted as boolean, ran: d.ran as boolean });
        if (e.type === 'lossOfSupport') o.falls.push(`${e.playerId}@${e.t.toFixed(2)}`);
      }
      const sp = P.A.block?.space ?? P.A.spaceRep;
      if (sp) {
        o.pastT = sp.pastT ?? null;
        o.reachedT = sp.reachedT ?? null;
        o.endOffM = sp.offM;
        if ((liftedBefore || o.lifts.length) && o.backT === null && Math.abs(sp.offM) < SPACE_V1.halfManM) o.backT = s.t;
      }
      const lh = P.A.block?.hands?.left;
      if (o.ends.length && o.aLeftBackT === null && lh?.on) o.aLeftBackT = s.t;
      if (o.lifts.length && o.heldAtLift === null) o.heldAtLift = !!(lh?.hold || lh?.on);
      if (P.B.block?.hands?.left.doing === 'ripping' && P.A.pose && P.B.pose) {
        const mine = drawnShapes(P.B.pose, P.B.setup.body, R).filter((x) => /^left(UpperArm|Forearm|Palm)$/.test(x.key));
        const his = drawnShapes(P.A.pose, P.A.setup.body, R).filter((x) => x.cls === 'trunk' || x.cls === 'head');
        for (const a of mine) for (const b of his) o.intoTrunkM = Math.max(o.intoTrunkM, depth(a, b));
      }
    }
    o.holdingA = P.A.block?.holdingS ?? 0;
    s.dispose();
    return o;
  }

  it('against a late slide the rip lifts the arm off him half a man outside, his shoulder gets past and he reaches the point; the rip arm stays out of his trunk; nobody falls; twin: no rip, never past', { timeout: 120000 }, async () => {
    const cap = await captured(LATE, 4.5);
    const on = await run(cap, scene(LATE), 8.3);
    expect(on.lifts.length, 'lifted once').toBe(1);
    expect(Math.abs(on.lifts[0].offM), 'lifted from half a man outside').toBeGreaterThanOrEqual(SPACE_V1.halfManM);
    expect(on.ends[0]).toMatchObject({ lifted: true, ran: true });
    expect(on.heldAtLift, 'nothing of his on that side on him or holding').toBe(false);
    expect(on.pastT, 'past').not.toBeNull();
    expect(on.pastT!).toBeLessThan(on.lifts[0].t + 1.2);
    expect(on.reachedT, 'at the point').not.toBeNull();
    expect(on.intoTrunkM, 'the rip arm out of his trunk and head').toBeLessThan(VIS_M);
    expect(on.falls, 'nobody falls').toEqual([]);
    const no = await run(cap, scene(LATE, RR, false), 8.3);
    expect(no.lifts.length).toBe(0);
    expect(no.pastT, 'twin, no rip: never past').toBeNull();
  });

  it('against a square blocker the rip is not thrown and he is still in front; twins: thrown whatever (throwF 0), it is driven and lifts nothing; the lift ungated too, it lifts', { timeout: 120000 }, async () => {
    const cap = await captured(SPACE_V1, 4.5);
    const sq = await run(cap, scene(SPACE_V1), 6.6);
    expect(sq.throws, 'not thrown').toBe(0);
    expect(sq.pastT, 'not past').toBeNull();
    expect(Math.abs(sq.endOffM), 'still in front').toBeLessThan(SPACE_V1.halfManM);
    expect(sq.falls).toEqual([]);
    const any: HandRip = { ...RR, throwF: 0 };
    const th = await run(cap, scene(SPACE_V1, any), 6.6);
    expect(th.throws, 'twin, thrown whatever: thrown').toBe(1);
    expect(th.drives, 'and driven').toBe(1);
    expect(th.lifts.length, 'nothing lifted square in front').toBe(0);
    expect(th.ends[0]).toMatchObject({ lifted: false, ran: false });
    expect(th.pastT).toBeNull();
    expect(th.intoTrunkM).toBeLessThan(VIS_M);
    const un = await run(cap, scene(SPACE_V1, any), 6.6, { ripUngated: true });
    expect(un.lifts.length, 'twin, the lift ungated too: lifted square in front').toBe(1);
    expect(Math.abs(un.lifts[0].offM)).toBeLessThan(SPACE_V1.halfManM);
  });

  it('against a blocker who reads the rip (his slide up to SPACE_V1\'s from its start) and slides back in front as it loads, it is not driven, his chopped hand is back on him and he is still in front at the end; twins: his slide late throughout, lifted and past; driven whatever (throwF 0), driven and nothing lifted', { timeout: 180000 }, async () => {
    const READ: BlockSpace = { ...LATE, id: 'space-late-read', slide: { ...LATE.slide, recoverMps: SPACE_V1.slide.maxMps } };
    const cap = await captured(READ, 4.5);
    const rd = await run(cap, scene(READ), 8);
    expect(rd.throws, 'thrown (half a man outside)').toBe(1);
    expect(rd.drives, 'not driven').toBe(0);
    expect(rd.ends[0]).toMatchObject({ lifted: false, ran: false });
    expect(rd.lifts.length).toBe(0);
    expect(rd.pastT, 'not past').toBeNull();
    expect(Math.abs(rd.endOffM), 'still in front at the end').toBeLessThan(SPACE_V1.halfManM);
    expect(rd.aLeftBackT, 'his chopped hand back on him').not.toBeNull();
    expect(rd.aLeftBackT! - rd.ends[0].t, 'as the rip is given up').toBeLessThan(0.1);
    expect(rd.intoTrunkM).toBeLessThan(VIS_M);
    expect(rd.falls).toEqual([]);
    const late = await run(cap, scene(LATE), 8);
    expect(late.lifts.length, 'twin, not reading it: lifted').toBe(1);
    expect(late.pastT, 'and past').not.toBeNull();
    const forced = await run(cap, scene(READ, { ...RR, throwF: 0 }), 8);
    expect(forced.drives, 'twin, driven whatever: driven').toBe(1);
    expect(forced.lifts.length, 'nothing lifted').toBe(0);
  });

  it('lifted, against a blocker sliding back in front the run ends as he is back within half a man, and he is not past; twin: blind to it, the run goes on to its time', { timeout: 120000 }, async () => {
    // (the lift at 5.39 s against the late slide; A's slide from just after it as SPACE_V1's)
    const cap = await captured(LATE, 5.4);
    const strong = (rip: HandRip): FixtureDef => {
      const d = scene(LATE, rip);
      const c = d.players[0].controller as { profile: { space?: BlockSpace } };
      c.profile = { ...c.profile, space: SPACE_V1 };
      return d;
    };
    const back = await run(cap, strong(RR), 7.6, undefined, true);
    expect(back.ends.length).toBe(1);
    expect(back.ends[0]).toMatchObject({ lifted: true, ran: true });
    expect(back.backT, 'he slides back within half a man').not.toBeNull();
    expect(Math.abs(back.ends[0].t - back.backT!), 'the run ends as he is back').toBeLessThan(0.05);
    expect(back.pastT, 'not past').toBeNull();
    expect(back.falls).toEqual([]);
    const blind = await run(cap, strong({ ...RR, run: { ...RR.run, backF: 0 } }), 7.6, undefined, true);
    expect(blind.ends[0].t - back.ends[0].t, 'twin: the run goes on').toBeGreaterThan(0.5);
  });

  it('the same in either order: the lift and the rusher past within a substep or two of each other', { timeout: 120000 }, async () => {
    const out = async (rev: boolean) => {
      const sim = await Simulation.create(scene(LATE, RR, true, 6.4), { reverseOrder: rev });
      let lift = NaN;
      let past = NaN;
      let ev = 0;
      while (!sim.done) {
        sim.stepTick();
        await pace();
        for (; ev < sim.events.length; ev++) if (sim.events[ev].type === 'handRipLift' && Number.isNaN(lift)) lift = sim.events[ev].t;
        const sp = sim.players.find((p) => p.id === 'A')!.block?.space;
        if (sp?.pastT !== undefined && Number.isNaN(past)) past = sp.pastT;
      }
      sim.dispose();
      return { lift, past };
    };
    const f = await out(false);
    const r = await out(true);
    expect(Number.isNaN(f.lift) || Number.isNaN(f.past)).toBe(false);
    expect(Math.abs(f.lift - r.lift)).toBeLessThan(0.02);
    expect(Math.abs(f.past - r.past)).toBeLessThan(0.02);
  });

  it('the rip only where a scene asks for one: a man asks for a rip only in a BL scene that gives him one, under a hand fight with a rip and a point; (twin) the constructed scene does', () => {
    const c = scene(LATE).players[1].controller as { request: { rips?: unknown[] }; profile: { handFight?: { rip?: unknown } } };
    expect(c.request.rips?.length).toBe(1);
    expect(c.profile.handFight?.rip).toBeDefined();
    for (const d of allFixtures()) {
      const sc = BL_SCENES.find((x) => x.id === d.id);
      for (const p of d.players) {
        const k = p.controller as { request?: { rips?: unknown[]; point?: unknown }; profile?: { handFight?: { rip?: unknown }; space?: unknown } } | undefined;
        const asked = !!(sc && d.milestone === 'BL' && sc[p.id as 'A' | 'B'].rips?.length);
        expect(!!k?.request?.rips?.length, `${d.id} ${p.id}: rips only as asked`).toBe(asked);
        if (asked) {
          expect(k!.profile!.handFight?.rip, `${d.id} ${p.id}: under a hand fight with a rip`).toBeDefined();
          expect(k!.request!.point, `${d.id} ${p.id}: with a point`).toBeDefined();
          expect(k!.profile!.space, `${d.id} ${p.id}: and space`).toBeDefined();
        }
      }
    }
  });
});
