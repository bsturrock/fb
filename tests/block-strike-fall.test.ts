// Plan 16 (p56): the defense's strike (`HandStrike`, HANDS_V7) felling the blocker it knocks back, an existing mechanism
// reached by BL-F13-rePunch on the outside palms on his arms (`outsideOnArm`, p54). A state captured in that scene at
// 4.95 s, just before B's first re-punch: A (offense) holds B with both hands inside, B beaten past 0.9 by A's hit and
// pushed back 1.1 m from his set (on the shoulder tops 0.38 and 0.7 m: the outside palms on A's arms carry next to
// nothing, so A's hit drove B further). Resumed as it is, B's right re-punch lands on A's chest at 5.33 s and strikes:
// A is stood up past 0.9, both his holds broken, and driven back at up to 1 m/s; his contest's overpowered clause (stood
// up past 0.3, moved away faster than 0.5 m/s, B's push more than twice what A pushes and holds with) holds its 0.3 s
// and he goes down `contest:overpowered` at 5.71 s. Twins: the strike off from the capture on (the fault `strikeFree`),
// he is neither stood up nor falls; the same state on the shoulder tops (LANES_TOPS), he falls as on the arms, so the
// fall follows the state reached by 4.95 s, not the arm aim after it. The fix (`BlockContest.overSet`, `withOverSet`,
// `overMargin`, `ContestState.setN`): the clause reads B's push against what A would push and hold with set, not stood
// up (the stood level, the clause's own first condition, cuts his push by 0.8 and his hold by 0.9, so read as he is
// any push from his man is past twice it). From the same state on it: the strike, the knock-back and the run to 5.70 s
// unchanged, nobody down, A's re-punch inside holds B again; and the clause's own constructed case (a man at effort 0
// run over at 3 m/s by a hard drive) still goes down overpowered on it.
import { describe, expect, it } from 'vitest';
import { CONTEST_V1, CONTEST_V2, contestCapacity, overMargin, withOverSet } from '../src/sim/block-base';
import { ATHLETIC_V1, BLOCK_STRIKE_V1, LANES_TOPS } from '../src/sim/controllers/block';
import type { FixtureDef } from '../src/sim/fixture';
import { BL_SCENES, BLOCK_V1_HARD, blockScene, contested, type BlockMan } from '../src/sim/fixtures/blocking';
import type { SimDebug } from '../src/sim/debug';
import { Simulation } from '../src/sim/simulation';
import { captureState, resumeState, type StateCapture } from './state';
import { FIX, pace } from './helpers';

describe('plan 16 (p56), the strike felling the man it knocks back', () => {
  const CAPTURE_S = 4.95;
  const END_S = 6.3;
  const s13 = BL_SCENES.find((x) => x.id === 'BL-F13-rePunch')!;
  // BL-F13 on his arms (the outside palms on the inside man's upper arms), as p54 turned every other newer-set scene
  // (`set`: the overpowered clause against his set capacity, `overSet`)
  const onArm = (set = false): FixtureDef => blockScene({ ...s13, id: 'BL-T-strikeFall', durationS: END_S + 0.1, outsideOnArm: true, overSet: set }, FIX('L3-F6-hold'));
  const PROFILES = ['players.0.controller.profile', 'players.1.controller.profile'];
  // (the twin: the outside lane on the tops of his shoulders, as BL-F13 is registered; nothing else)
  const tops = (): FixtureDef => {
    const d = onArm();
    return { ...d, players: d.players.map((p) => (p.controller?.kind === 'block' ? { ...p, controller: { ...p.controller, profile: { ...p.controller.profile!, lanes: { ...p.controller.profile!.lanes!, outside: LANES_TOPS.outside } } } } : p)) } as FixtureDef;
  };
  const LANES = ['players.0.controller.profile.lanes', 'players.1.controller.profile.lanes'];
  let cap: StateCapture | undefined;
  async function captured(): Promise<StateCapture> {
    if (cap) return cap;
    const sim = await Simulation.create(onArm());
    while (sim.t < CAPTURE_S - 1e-9) {
      sim.stepTick();
      await pace();
    }
    cap = captureState(sim);
    sim.dispose();
    return cap;
  }
  interface Out {
    falls: string[];
    fallT: number | null;
    strikeT: number | null;
    /** A's stood level, most; his speed away from B, most (m/s); his longest overpowered clock (s) */
    aLevelMax: number;
    aBackMps: number;
    aOverS: number;
    /** A's centre at 5.70 s and how far he is driven back from the capture to the end (m); his holds begun after the strike */
    aZ570: number;
    aBackM: number;
    aHolds: number;
  }
  async function run(def: FixtureDef, o: { variant?: string[]; faults?: SimDebug } = {}): Promise<Out> {
    const sim = await resumeState(await captured(), { def, ...(o.variant ? { variant: o.variant } : {}), ...(o.faults ? { faults: o.faults } : {}) });
    const n0 = sim.events.length;
    const a = sim.players.find((p) => p.id === 'A')!;
    const out: Out = { falls: [], fallT: null, strikeT: null, aLevelMax: 0, aBackMps: 0, aOverS: 0, aZ570: NaN, aBackM: 0, aHolds: 0 };
    const z0 = a.proxy.body.translation().z;
    while (!sim.done && sim.t < END_S - 1e-9) {
      sim.stepTick();
      await pace();
      const c = a.block?.contest;
      if (Math.abs(sim.t - 5.7) < 1e-6) out.aZ570 = a.proxy.body.translation().z;
      if (a.rag || !c) continue;
      out.aBackM = z0 - a.proxy.body.translation().z;
      out.aLevelMax = Math.max(out.aLevelMax, c.level);
      // (A faces +z: away from B is -z)
      out.aBackMps = Math.max(out.aBackMps, -a.proxy.body.linvel().z);
      if (c.overT != null) out.aOverS = Math.max(out.aOverS, sim.t - c.overT);
    }
    for (const e of sim.events.slice(n0)) {
      if (e.type === 'lossOfSupport') {
        out.falls.push(`${e.playerId}:${(e.data as { reason?: string }).reason}`);
        out.fallT ??= e.t;
      }
      if (e.type === 'handStrike' && e.playerId === 'B') out.strikeT ??= e.t;
      if (e.type === 'handHold' && e.playerId === 'A' && out.strikeT !== null) out.aHolds++;
    }
    sim.dispose();
    return out;
  }

  it("the captured state: A holds B with both hands inside, B beaten past 0.9 by A's hit and well back, nobody stood up, nobody down", async () => {
    const c = await captured();
    const sim = await resumeState(c, { def: onArm() });
    const a = sim.players.find((p) => p.id === 'A')!;
    const b = sim.players.find((p) => p.id === 'B')!;
    expect(a.block?.hands?.left.hold && a.block?.hands?.right.hold, "A's two holds").toBeTruthy();
    expect(b.block?.contest?.beaten ?? 0, 'B beaten').toBeGreaterThan(0.9);
    expect(a.block?.contest?.level ?? 1, "A's stood level").toBeLessThan(0.05);
    // (B set 1.0 m from the centre, facing -z)
    expect(b.proxy.body.translation().z, "B's centre (m)").toBeGreaterThan(1.05);
    expect(!!a.rag || !!b.rag, 'a ragdoll').toBe(false);
    sim.dispose();
  }, 120_000);

  it("resumed: B's strike stands A up and knocks him back, and his overpowered clause takes him down within 0.45 s of it; twin, the strike off: neither stood up nor down; twin, the same state on the shoulder tops: down as on his arms", async () => {
    const on = await run(onArm());
    expect(on.strikeT, "B's strike").not.toBeNull();
    expect(on.aLevelMax, "A's stood level, most").toBeGreaterThan(0.9);
    expect(on.aBackMps, "A's speed back, most (m/s)").toBeGreaterThan(0.8);
    expect(on.falls, 'A down').toEqual(['A:contest:overpowered']);
    expect(on.fallT! - on.strikeT!, 'his fall after the strike (s)').toBeLessThan(0.45);
    // (twin: the strike off, B's re-punch landing as a push only)
    const free = await run(onArm(), { faults: { block: { strikeFree: true } } });
    expect(free.strikeT, 'strike off: the re-punch lands').not.toBeNull();
    expect(free.aLevelMax, "strike off: A's stood level, most").toBeLessThan(0.3);
    expect(free.falls, 'strike off: nobody down').toEqual([]);
    // (twin: the shoulder tops from the same state)
    const top = await run(tops(), { variant: LANES });
    expect(top.falls, 'shoulder tops: A down').toEqual(['A:contest:overpowered']);
  }, 300_000);

  it("on `overSet`, from the same state: B's strike, A stood up and knocked back as before and the run to 5.70 s the same, but nobody down (his clause's clock at most 0.2 s), and A's re-punch inside holds B again; fault twin, the clause as he is (off): down", async () => {
    const off = await run(onArm());
    const on = await run(onArm(true), { variant: PROFILES });
    expect(on.strikeT, "B's strike").toBeCloseTo(off.strikeT!, 9);
    expect(on.aZ570, "A's centre at 5.70 s (m)").toBeCloseTo(off.aZ570, 9);
    expect(on.aLevelMax, "A's stood level, most").toBeGreaterThan(0.9);
    expect(on.aBackMps, "A's speed back, most (m/s)").toBeGreaterThan(0.8);
    expect(on.falls, 'on: nobody down').toEqual([]);
    expect(on.aOverS, "on: A's longest overpowered clock (s)").toBeLessThanOrEqual(0.2);
    expect(on.aBackM, 'on: A driven back by the end (m)').toBeGreaterThan(0.4);
    expect(on.aHolds, "on: A's holds after the strike").toBeGreaterThanOrEqual(1);
    expect(off.falls, 'fault twin, off: A down').toEqual(['A:contest:overpowered']);
  }, 300_000);

  it("the margin under `overSet`: his man's push against what he would push and hold with set; without it (fault twin) against his capacity as it is, so a man stood up near 1 reads overpowered by any push", () => {
    const st = { pushN: 14, holdN: 8, setN: 190 };
    const K = withOverSet(CONTEST_V2);
    expect(overMargin(K, 300, st), 'set').toBeCloseTo(300 / 190 - 1, 9);
    expect(overMargin(K, 300, st), 'set: not overpowered').toBeLessThan(CONTEST_V2.fall.overMargin);
    expect(overMargin(K, 500, st), 'set: a push past twice his set capacity').toBeGreaterThan(CONTEST_V2.fall.overMargin);
    expect(overMargin(K, 300, { pushN: 14, holdN: 8 }), 'set, not yet kept: as he is').toBeCloseTo(300 / 22 - 1, 9);
    expect(overMargin(CONTEST_V2, 300, st), 'fault twin: as he is').toBeGreaterThan(CONTEST_V2.fall.overMargin);
    // (his set capacity: the capacity at stood level 0, never less than stood)
    const inp = { effort: 0.5, lowM: 0.03, feet: 1, anchored: true, leverage: 0.57, driveCapN: 2000, burstN: 0 };
    const at = (level: number) => contestCapacity(K, { ...inp, level });
    expect(at(0).pushN + at(0).holdN, 'set against stood (N)').toBeGreaterThan(4 * (at(1).pushN + at(1).holdN));
  });

  it("on `overSet`, a man truly outmatched still goes down: at effort 0 run over at 3 m/s by a hard drive (the clause's own case, tests/block-contest.test.ts (f)), down overpowered as without it", async () => {
    const man = (effort: number, intent: 'hold' | 'drive', hands: 'under' | 'over', more: Partial<BlockMan> = {}, hard = false): BlockMan => ({ effort, intent, hands, profile: contested(hard ? BLOCK_V1_HARD : undefined, BLOCK_STRIKE_V1, withOverSet(CONTEST_V1)), athletic: ATHLETIC_V1, ...more });
    const def = blockScene({ id: 'BL-T-overSet-runOver', title: 'plan 16 p56 run over (test)', A: man(1, 'drive', 'under', { walkInMps: 3 }, true), B: man(0, 'hold', 'over'), durationS: 4, sepM: 3.5 }, FIX('L3-F6-hold'));
    const sim = await Simulation.create(def);
    while (!sim.done) {
      sim.stepTick();
      await pace();
    }
    const falls = sim.events.filter((e) => e.type === 'lossOfSupport').map((e) => `${e.playerId}:${(e.data as { reason?: string }).reason}`);
    sim.dispose();
    expect(falls, 'B down').toEqual(['B:contest:overpowered']);
  }, 300_000);
});
