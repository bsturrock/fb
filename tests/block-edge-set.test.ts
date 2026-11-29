// Plan 16 (p59), the edge rep from wide (`1v1s` 014): the rusher's charge (`SpaceCharge`: a straight diagonal at the
// blocker's outside shoulder, braked into him, then pitched onto his arms) and the blocker's kick slide (`SpaceSet`: back
// toward the point on a wide base, his outside hand first). A constructed scene (both men in the two-point, A holding at
// 0.5 and B rushing at 0.5, B 2.2 m outside A and 1.6 m apart, the snap at 3.3 s, the point 6.4 m behind A; EDGE_SET),
// captured at 3.25 s, before the snap; resumed as built and with twins: without the charge, without the set, with both
// of A's hands thrown at once, and with B's press flat.
import { describe, expect, it } from 'vitest';
import type { FixtureDef } from '../src/sim/fixture';
import { BLOCK_STRIKE_V5_SPACE, blockScene, contested, CONTEST_V2_CHARGE, EDGE_SET, NEWER_SET, type BlockMan } from '../src/sim/fixtures/blocking';
import { GAZE_V1, HANDS_V7, LEAN_IN_V6, withGaze, type BlockSpace } from '../src/sim/controllers/block';
import { CONTEST_V1, type BlockContest } from '../src/sim/block-base';
import { Simulation, type PlayerRuntime } from '../src/sim/simulation';
import { captureState, resumeState, type StateCapture } from './state';
import { FIX } from './helpers';
import { pace } from './runs';

const SNAP = 3.3;
const man = (intent: 'hold' | 'drive', side: 'offense' | 'defense', C: BlockContest): BlockMan => ({
  effort: 0.5,
  intent,
  hands: intent === 'hold' ? 'under' : 'over',
  profile: withGaze(contested(undefined, BLOCK_STRIKE_V5_SPACE, C), GAZE_V1),
  leanIn: LEAN_IN_V6,
  stance: { kind: 'two-point', side },
  fromS: SNAP,
});
const edgeScene = (S: BlockSpace): FixtureDef =>
  blockScene(
    {
      id: 'BL-T-edgeSet',
      title: 'p59 edge set',
      A: man('hold', 'offense', CONTEST_V1),
      B: man('drive', 'defense', CONTEST_V2_CHARGE),
      sepM: 1.6,
      offsetX: 2.2,
      durationS: 8,
      ...NEWER_SET,
      toeOut: true,
      handFight: HANDS_V7,
      point: { x: 0, behindM: 6.4, space: S },
    },
    FIX('L3-F6-hold'),
  );

type XZ = { x: number; z: number };
const dist = (p: XZ, q: XZ): number => Math.hypot(p.x - q.x, p.z - q.z);
const mean = (xs: number[]): number => xs.reduce((a, b) => a + b, 0) / Math.max(1, xs.length);
/** His trunk's pitch off upright (deg): his shoulders' midpoint over his hips'. */
const trunkDeg = (P: PlayerRuntime): number => {
  const M = P.pose!.jointLandmarksWorld!;
  const x = (M.leftShoulder.x + M.rightShoulder.x - M.leftHip.x - M.rightHip.x) / 2;
  const y = (M.leftShoulder.y + M.rightShoulder.y - M.leftHip.y - M.rightHip.y) / 2;
  const z = (M.leftShoulder.z + M.rightShoulder.z - M.leftHip.z - M.rightHip.z) / 2;
  return (Math.atan2(Math.hypot(x, z), y) * 180) / Math.PI;
};

describe('plan 16 (p59), the edge rep from wide: the charge and the kick slide', () => {
  const VARIANT = ['players.0.controller.profile', 'players.1.controller.profile'];
  let cap: StateCapture | null = null;
  async function captured(): Promise<StateCapture> {
    if (!cap) {
      const sim = await Simulation.create(edgeScene(EDGE_SET));
      while (sim.t < SNAP - 0.05 - 1e-9) {
        sim.stepTick();
        await pace();
      }
      cap = captureState(sim);
      sim.dispose();
    }
    return cap;
  }
  interface Out {
    /** each palm's first push on (`<id>.<arm>`, s) */
    on: Record<string, number>;
    /** the first palm on, either man's (s) */
    contactT: number | null;
    /** B's top speed before contact (m/s, over 0.02 s or more) */
    peakB: number;
    /** B's line from the snap to contact off straight up A's facing (deg) */
    lineDeg: number;
    /** A's depth from the snap to contact (m) and his base there (ankle to ankle, m) */
    depthA: number;
    baseA: number;
    /** A's ground given in the first 0.5 s after contact and from then to the end (m) */
    give05: number;
    giveOn: number;
    /** B's trunk pitch, mean from 0.5 to 2 s after contact (deg) */
    trunkB: number;
    falls: string[];
    holding: number;
  }
  const runs = new Map<string, Out>();
  async function run(S: BlockSpace, toS = 6.5): Promise<Out> {
    const k = `${S.id}:${toS}`;
    if (runs.has(k)) return runs.get(k)!;
    const s = await resumeState(await captured(), { def: edgeScene(S), variant: VARIANT });
    const P = Object.fromEntries(s.players.map((p) => [p.id, p])) as Record<'A' | 'B', PlayerRuntime>;
    const o: Out = { on: {}, contactT: null, peakB: 0, lineDeg: NaN, depthA: NaN, baseA: NaN, give05: NaN, giveOn: NaN, trunkB: NaN, falls: [], holding: 0 };
    let A0: XZ | null = null, B0: XZ | null = null, Ac: XZ | null = null, A5: XZ | null = null, Aend: XZ | null = null;
    let prevB: XZ | null = null, prevT = s.t;
    const pitch: number[] = [];
    let ev = s.events.length;
    while (!s.done && s.t < toS - 1e-9) {
      s.stepTick();
      await pace();
      for (; ev < s.events.length; ev++) {
        const e = s.events[ev] as { type: string; t: number; playerId?: string; data?: { arm?: string } };
        if (e.type === 'pushBegin') {
          o.on[`${e.playerId}.${e.data?.arm}`] ??= e.t;
          o.contactT ??= e.t;
        }
        if (e.type === 'lossOfSupport') o.falls.push(`${e.playerId}@${e.t.toFixed(2)}`);
      }
      o.holding = Math.max(o.holding, P.A.block?.holdingS ?? 0, P.B.block?.holdingS ?? 0);
      const a = s.coreBody(P.A).translation(), b = s.coreBody(P.B).translation();
      if (Math.abs(s.t - SNAP) < 1e-6) [A0, B0] = [{ x: a.x, z: a.z }, { x: b.x, z: b.z }];
      if (o.contactT === null) {
        if (prevB && s.t - prevT > 0.02 - 1e-9) {
          o.peakB = Math.max(o.peakB, dist(b, prevB) / (s.t - prevT));
          [prevB, prevT] = [{ x: b.x, z: b.z }, s.t];
        }
        prevB ??= { x: b.x, z: b.z };
      } else if (Number.isNaN(o.depthA) && A0 && B0) {
        Ac = { x: a.x, z: a.z };
        o.depthA = dist(a, A0);
        o.lineDeg = (Math.atan2(Math.abs(b.x - B0.x), Math.abs(b.z - B0.z)) * 180) / Math.PI;
        const M = P.A.pose!.jointLandmarksWorld!;
        o.baseA = Math.hypot(M.leftAnkle.x - M.rightAnkle.x, M.leftAnkle.z - M.rightAnkle.z);
      }
      if (o.contactT !== null && !A5 && s.t + 1e-9 >= o.contactT + 0.5) A5 = { x: a.x, z: a.z };
      if (o.contactT !== null && s.t + 1e-9 >= o.contactT + 0.5 && s.t <= o.contactT + 2 + 1e-9) pitch.push(trunkDeg(P.B));
      Aend = { x: a.x, z: a.z };
    }
    s.dispose();
    if (Ac && A5) o.give05 = dist(A5, Ac);
    if (A5 && Aend) o.giveOn = dist(Aend, A5);
    o.trunkB = mean(pitch);
    runs.set(k, o);
    return o;
  }
  it('as built: B charges from wide on a diagonal at A, quick (peak 3.5 m/s or more, his line 25-50 deg off straight up), contact 0.7-1.3 s after the snap; nobody holds or falls. Twin without the charge: a straight shuffle, contact 2 s after the snap', { timeout: 120000 }, async () => {
    const on = await run(EDGE_SET);
    expect(on.contactT).not.toBeNull();
    expect(on.contactT! - SNAP).toBeGreaterThanOrEqual(0.7);
    expect(on.contactT! - SNAP).toBeLessThanOrEqual(1.3);
    expect(on.peakB).toBeGreaterThanOrEqual(3.5);
    expect(on.lineDeg).toBeGreaterThanOrEqual(25);
    expect(on.lineDeg).toBeLessThanOrEqual(50);
    expect(on.falls).toEqual([]);
    expect(on.holding).toBe(0);
    const off = await run({ ...EDGE_SET, id: 'edge-set-no-charge', charge: undefined });
    expect(off.contactT! - SNAP).toBeGreaterThan(1.3);
    expect(off.lineDeg).toBeLessThan(25);
  });

  it('the set: A kick-slides 1.4-2.1 m back by contact, on a base 0.7-1.0 m. Twin without the set: under 0.6 m back by contact, on his stance\'s base', { timeout: 120000 }, async () => {
    const on = await run(EDGE_SET);
    expect(on.depthA).toBeGreaterThanOrEqual(1.4);
    expect(on.depthA).toBeLessThanOrEqual(2.1);
    expect(on.baseA).toBeGreaterThanOrEqual(0.7);
    expect(on.baseA).toBeLessThanOrEqual(1.0);
    const off = await run({ ...EDGE_SET, id: 'edge-set-no-set', set: undefined });
    expect(off.depthA).toBeLessThan(0.6);
    expect(off.baseA).toBeLessThan(0.7);
  });

  it('one hand first: A\'s outside hand (his left) lands first, his right 0.1-0.9 s later. Twin with no wait for the second: both within 0.05 s', { timeout: 120000 }, async () => {
    const on = await run(EDGE_SET);
    expect(on.on['A.left']).toBeDefined();
    expect(on.on['A.right']).toBeDefined();
    expect(on.on['A.right'] - on.on['A.left']).toBeGreaterThanOrEqual(0.1);
    expect(on.on['A.right'] - on.on['A.left']).toBeLessThanOrEqual(0.9);
    const off = await run({ ...EDGE_SET, id: 'edge-set-both-hands', set: { ...EDGE_SET.set!, secondS: 0 } });
    expect(Math.abs(off.on['A.right'] - off.on['A.left'])).toBeLessThan(0.05);
  });

  it('the hold at arm\'s length: B pitched onto A\'s arms (his trunk 35-50 deg, 0.5-2 s after contact); A gives 0.3-0.6 m in the first 0.5 s after contact, then under 0.4 m to 6.5 s. Twin with B\'s press flat: his trunk under 30 deg', { timeout: 120000 }, async () => {
    const on = await run(EDGE_SET);
    expect(on.trunkB).toBeGreaterThanOrEqual(35);
    expect(on.trunkB).toBeLessThanOrEqual(50);
    expect(on.give05).toBeGreaterThanOrEqual(0.3);
    expect(on.give05).toBeLessThanOrEqual(0.6);
    expect(on.giveOn).toBeLessThan(0.4);
    const off = await run({ ...EDGE_SET, id: 'edge-set-press-flat', charge: { ...EDGE_SET.charge!, press: { leanDeg: 0, hingeDeg: 0 } } });
    expect(off.trunkB).toBeLessThan(30);
  });
});
