// Plan 16 (p60), the charge of a rusher with a move (`SpaceCharge` without `edgeMps` and `press`, CHARGE_MOVE_V1): he
// charges from wide to the blocker's outside shoulder as p59's charge does, and engaged works the edge from there (the
// rush's own pull) on the block's own trunk, where p59's charge holds his pull for the edge and pitches him onto the
// blocker's arms. p59's constructed edge scene (both men in the two-point, A holding at 0.5 and B rushing at 0.5, B 2.2 m
// outside A and 1.6 m apart, the snap at 3.3 s, the point 6.4 m behind A; EDGE_SET) captured at 3.25 s, before the snap,
// resumed with A's kick slide's steps (KICK_V1) and his slide held to 0.4 m/s (a late set, as a move's rep has it) and the move's charge; twins from the same
// capture with the charge's held edge (CHARGE_V1's `edgeMps`) and with its press (CHARGE_V1's `press`).
import { describe, expect, it } from 'vitest';
import type { FixtureDef } from '../src/sim/fixture';
import { BLOCK_STRIKE_V5_SPACE, blockScene, contested, CONTEST_V2_CHARGE, EDGE_SET, NEWER_SET, type BlockMan } from '../src/sim/fixtures/blocking';
import { CHARGE_MOVE_V1, CHARGE_V1, GAZE_V1, HANDS_V7, KICK_V1, LEAN_IN_V6, withGaze, type BlockSpace } from '../src/sim/controllers/block';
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
/** EDGE_SET with A's kick slide's steps (KICK_V1), his slide late (0.4 m/s), and the charge `C` */
const late = (id: string, C: BlockSpace['charge']): BlockSpace => ({ ...EDGE_SET, id, set: { ...EDGE_SET.set!, kick: KICK_V1 }, slide: { ...EDGE_SET.slide, maxMps: 0.4 }, charge: C });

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

/** His trunk's pitch off upright (deg): his shoulders' midpoint over his hips'. */
const trunkDeg = (P: PlayerRuntime): number => {
  const M = P.pose!.jointLandmarksWorld!;
  const x = (M.leftShoulder.x + M.rightShoulder.x - M.leftHip.x - M.rightHip.x) / 2;
  const y = (M.leftShoulder.y + M.rightShoulder.y - M.leftHip.y - M.rightHip.y) / 2;
  const z = (M.leftShoulder.z + M.rightShoulder.z - M.leftHip.z - M.rightHip.z) / 2;
  return (Math.atan2(Math.hypot(x, z), y) * 180) / Math.PI;
};

describe('plan 16 (p60), the charge of a rusher with a move', () => {
  const VARIANT = ['players.0.controller.profile', 'players.1.controller.profile'];
  interface Out {
    contactT: number | null;
    /** B off A's line to the point (m, the space's `offM`, unsigned) 1 s after contact */
    offM: number;
    /** B's trunk pitch, mean from 0.3 to 1 s after contact (deg) */
    trunkB: number;
    falls: string[];
  }
  const runs = new Map<string, Out>();
  async function run(S: BlockSpace): Promise<Out> {
    if (runs.has(S.id)) return runs.get(S.id)!;
    const s = await resumeState(await captured(), { def: edgeScene(S), variant: VARIANT });
    const P = Object.fromEntries(s.players.map((p) => [p.id, p])) as Record<'A' | 'B', PlayerRuntime>;
    const o: Out = { contactT: null, offM: NaN, trunkB: NaN, falls: [] };
    const pitch: number[] = [];
    let ev = s.events.length;
    while (!s.done && (o.contactT === null || s.t < o.contactT + 1 - 1e-9) && s.t < 6) {
      s.stepTick();
      await pace();
      for (; ev < s.events.length; ev++) {
        const e = s.events[ev] as { type: string; t: number; playerId?: string };
        if (e.type === 'pushBegin') o.contactT ??= e.t;
        if (e.type === 'lossOfSupport') o.falls.push(`${e.playerId}@${e.t.toFixed(2)}`);
      }
      if (o.contactT !== null && s.t + 1e-9 >= o.contactT + 0.3) pitch.push(trunkDeg(P.B));
    }
    o.offM = Math.abs(P.A.block?.space?.offM ?? NaN);
    o.trunkB = pitch.reduce((a, b) => a + b, 0) / Math.max(1, pitch.length);
    s.dispose();
    runs.set(S.id, o);
    return o;
  }

  it('against a late set, B charges to the corner and works the edge: 1 s after contact a man off A\'s line (0.5 m or more), his trunk his block\'s own (under 30 deg); nobody falls. Twins: with the charge\'s held edge he is squared up on A (under 0.4 m off); with its press he is pitched onto A\'s arms (35 deg or more)', { timeout: 120000 }, async () => {
    const on = await run(late('charge-move', CHARGE_MOVE_V1));
    expect(on.contactT).not.toBeNull();
    expect(on.falls).toEqual([]);
    expect(on.offM).toBeGreaterThanOrEqual(0.5);
    expect(on.trunkB).toBeLessThan(30);
    const held = await run(late('charge-move-held', { ...CHARGE_MOVE_V1, edgeMps: CHARGE_V1.edgeMps }));
    expect(held.offM).toBeLessThan(0.4);
    const pressed = await run(late('charge-move-pressed', { ...CHARGE_MOVE_V1, press: CHARGE_V1.press }));
    expect(pressed.trunkB).toBeGreaterThanOrEqual(35);
  });
});
