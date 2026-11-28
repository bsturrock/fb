// Plan 16 (p56): the defense's strike (`HandStrike`, HANDS_V7) felling the blocker it knocks back, an existing mechanism
// reached by BL-F13-rePunch on the outside palms on his arms (`outsideOnArm`, p54). A state captured in that scene at
// 4.95 s, just before B's first re-punch: A (offense) holds B with both hands inside, B beaten past 0.9 by A's hit and
// pushed back 1.1 m from his set (on the shoulder tops 0.38 and 0.7 m: the outside palms on A's arms carry next to
// nothing, so A's hit drove B further). Resumed as it is, B's right re-punch lands on A's chest at 5.33 s and strikes:
// A is stood up past 0.9, both his holds broken, and driven back at up to 1 m/s; his contest's overpowered clause (stood
// up past 0.3, moved away faster than 0.5 m/s, B's push more than twice what A pushes and holds with) holds its 0.3 s
// and he goes down `contest:overpowered` at 5.71 s. Twins: the strike off from the capture on (the fault `strikeFree`),
// he is neither stood up nor falls; the same state on the shoulder tops (LANES_TOPS), he falls as on the arms, so the
// fall follows the state reached by 4.95 s, not the arm aim after it.
import { describe, expect, it } from 'vitest';
import { LANES_TOPS } from '../src/sim/controllers/block';
import type { FixtureDef } from '../src/sim/fixture';
import { BL_SCENES, blockScene } from '../src/sim/fixtures/blocking';
import type { SimDebug } from '../src/sim/debug';
import { Simulation } from '../src/sim/simulation';
import { captureState, resumeState, type StateCapture } from './state';
import { FIX, pace } from './helpers';

describe('plan 16 (p56), the strike felling the man it knocks back', () => {
  const CAPTURE_S = 4.95;
  const END_S = 6.3;
  const s13 = BL_SCENES.find((x) => x.id === 'BL-F13-rePunch')!;
  // BL-F13 on his arms (the outside palms on the inside man's upper arms), as p54 turned every other newer-set scene
  const onArm = (): FixtureDef => blockScene({ ...s13, id: 'BL-T-strikeFall', durationS: END_S + 0.1, outsideOnArm: true }, FIX('L3-F6-hold'));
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
  }
  async function run(def: FixtureDef, o: { variant?: string[]; faults?: SimDebug } = {}): Promise<Out> {
    const sim = await resumeState(await captured(), { def, ...(o.variant ? { variant: o.variant } : {}), ...(o.faults ? { faults: o.faults } : {}) });
    const n0 = sim.events.length;
    const a = sim.players.find((p) => p.id === 'A')!;
    const out: Out = { falls: [], fallT: null, strikeT: null, aLevelMax: 0, aBackMps: 0, aOverS: 0 };
    while (!sim.done && sim.t < END_S - 1e-9) {
      sim.stepTick();
      await pace();
      const c = a.block?.contest;
      if (a.rag || !c) continue;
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
});
