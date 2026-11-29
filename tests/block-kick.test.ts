// Plan 16 (p60), the kick slide's steps (`SpaceSet.kick`, `SetKick`, KICK_V1): passpro film, the tackle against a
// stand-up edge, outside foot first, 3-4 steps of 0.3-0.5 m, 0.2-0.25 s apart, never crossed, the base 0.7-1.0 m. p59's
// set opened with a lunge (each foot's first step 1.2-1.35 m, the feet 1.4 m apart): the contact stepping sized a step from
// the set's 2.2 m/s and stepped every 0.16 s. A constructed scene (p59's edge set: both men in the two-point, A holding at
// 0.5 and B rushing at 0.5, B 2.2 m outside A and 1.6 m apart, the snap at 3.3 s, the point 6.4 m behind A; EDGE_SET)
// captured at 3.25 s, before the snap; resumed with the kick (EDGE_SET's set with KICK_V1) and twins: without the kick
// (EDGE_SET), and with the kick's steps unread by the stepping model (`FootDebug.stepsKickBlind`).
import { describe, expect, it } from 'vitest';
import type { FixtureDef } from '../src/sim/fixture';
import type { SimOptions } from '../src/sim/simulation';
import { BLOCK_STRIKE_V5_SPACE, blockScene, contested, CONTEST_V2_CHARGE, EDGE_SET, NEWER_SET, type BlockMan } from '../src/sim/fixtures/blocking';
import { GAZE_V1, HANDS_V7, KICK_V1, LEAN_IN_V6, withGaze, type BlockSpace } from '../src/sim/controllers/block';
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
    { id: 'BL-T-edgeSet', title: 'p59 edge set', A: man('hold', 'offense', CONTEST_V1), B: man('drive', 'defense', CONTEST_V2_CHARGE), sepM: 1.6, offsetX: 2.2, durationS: 8, ...NEWER_SET, toeOut: true, handFight: HANDS_V7, point: { x: 0, behindM: 6.4, space: S } },
    FIX('L3-F6-hold'),
  );
const KICK: BlockSpace = { ...EDGE_SET, id: 'edge-set-kick', set: { ...EDGE_SET.set!, kick: KICK_V1 } };

let cap: StateCapture | null = null;
/** p59's constructed edge scene at 3.25 s, before the snap. */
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

type XZ = { x: number; z: number };
interface Plant extends XZ {
  side: 'left' | 'right';
  t: number;
  /** from this foot's last plant (its stance's at the snap for the first) (m, horizontal) */
  stepM: number;
  /** ankle to ankle with the other foot's last plant (m, horizontal) */
  baseM: number;
  /** this foot on the other's side of it, across A's facing (A faces +z: his left is +x) */
  crossed: boolean;
}

describe('plan 16 (p60), the kick slide\'s steps', () => {
  const VARIANT = ['players.0.controller.profile', 'players.1.controller.profile'];
  const runs = new Map<string, { plants: Plant[]; contactT: number | null; falls: string[] }>();
  /** A's plants from the snap until 0.05 s after the first palm is on (either man's). */
  async function run(S: BlockSpace, faults?: SimOptions['debug']): Promise<{ plants: Plant[]; contactT: number | null; falls: string[] }> {
    const k = `${S.id}:${JSON.stringify(faults ?? {})}`;
    if (runs.has(k)) return runs.get(k)!;
    const s = await resumeState(await captured(), { def: edgeScene(S), variant: VARIANT, ...(faults ? { faults } : {}) });
    const A = s.players.find((p) => p.id === 'A') as PlayerRuntime;
    const last: Partial<Record<'left' | 'right', XZ & { at: number }>> = {};
    const plants: Plant[] = [];
    let contactT: number | null = null;
    const falls: string[] = [];
    let ev = s.events.length;
    while (!s.done && (contactT === null || s.t < contactT + 0.05 - 1e-9) && s.t < 6) {
      s.stepTick();
      await pace();
      for (; ev < s.events.length; ev++) {
        const e = s.events[ev] as { type: string; t: number; playerId?: string };
        if (e.type === 'pushBegin') contactT ??= e.t;
        if (e.type === 'lossOfSupport') falls.push(`${e.playerId}@${e.t.toFixed(2)}`);
      }
      for (const side of ['left', 'right'] as const) {
        const F = A.feet!.feet[side];
        if (F.mode !== 'planted' || !F.heelW) continue;
        const was = last[side];
        if (s.t <= SNAP + 1e-9 || !was) {
          last[side] = { x: F.heelW.x, z: F.heelW.z, at: F.plantedAtS };
          continue;
        }
        if (was.at === F.plantedAtS) continue;
        const o = side === 'left' ? last.right : last.left;
        const p: Plant = { side, t: F.plantedAtS, x: F.heelW.x, z: F.heelW.z, stepM: Math.hypot(F.heelW.x - was.x, F.heelW.z - was.z), baseM: o ? Math.hypot(F.heelW.x - o.x, F.heelW.z - o.z) : NaN, crossed: !!o && (side === 'left' ? F.heelW.x < o.x : F.heelW.x > o.x) };
        plants.push(p);
        last[side] = { x: F.heelW.x, z: F.heelW.z, at: F.plantedAtS };
      }
    }
    s.dispose();
    const o = { plants, contactT, falls };
    runs.set(k, o);
    return o;
  }

  it('with the kick: from the snap to contact A steps outside foot first (his left), feet in turn, every step 0.3-0.55 m, none sooner than 0.19 s after the last, never crossed, the base 0.6-1.05 m; nobody falls. Twin without the kick: a step over 1 m (the lunge)', { timeout: 120000 }, async () => {
    const on = await run(KICK);
    expect(on.contactT).not.toBeNull();
    expect(on.falls).toEqual([]);
    expect(on.plants.length).toBeGreaterThanOrEqual(3);
    expect(on.plants[0].side).toBe('left');
    for (let i = 0; i < on.plants.length; i++) {
      const p = on.plants[i];
      expect(p.stepM).toBeGreaterThanOrEqual(0.3);
      expect(p.stepM).toBeLessThanOrEqual(0.55);
      expect(p.crossed).toBe(false);
      if (!Number.isNaN(p.baseM)) {
        expect(p.baseM).toBeGreaterThanOrEqual(0.6);
        expect(p.baseM).toBeLessThanOrEqual(1.05);
      }
      if (i > 0) {
        expect(p.side).not.toBe(on.plants[i - 1].side);
        expect(p.t - on.plants[i - 1].t).toBeGreaterThanOrEqual(0.19);
      }
    }
    const off = await run(EDGE_SET);
    expect(Math.max(...off.plants.map((p) => p.stepM))).toBeGreaterThan(1);
  });

  it('the cadence is the kick\'s: plants 0.19-0.25 s apart. Twin with the kick unread by the stepping model (FootDebug.stepsKickBlind): its own quickest, under 0.18 s apart', { timeout: 120000 }, async () => {
    const on = await run(KICK);
    const gaps = on.plants.slice(1).map((p, i) => p.t - on.plants[i].t);
    expect(Math.min(...gaps)).toBeGreaterThanOrEqual(0.19);
    expect(Math.max(...gaps)).toBeLessThanOrEqual(0.25);
    const blind = await run(KICK, { foot: { stepsKickBlind: true } });
    const bg = blind.plants.slice(1).map((p, i) => p.t - blind.plants[i].t);
    expect(Math.min(...bg)).toBeLessThan(0.18);
  });
});
