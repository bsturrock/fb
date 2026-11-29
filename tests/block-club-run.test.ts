// Plan 16 (p58), the club and run (`RipRequest.clubRun`; user, 2026-11-29: a club can win a rep outright, though more
// often it sets up the rip): the rusher's inside hand loads as a rip's (his shoulder dipped) and once his other hand's
// club has met his man's arm he runs the corner off it, with no rip. A constructed scene, BL-F15's set on HANDS_V10
// against a quicker slide (MID_SLIDE_RIDE, 1 m/s, where BL-F15's rip is stopped), captured at 3.85 s, before the club's
// wind-up; resumed as asked and with twins: the same rep's rip (no club and run), stopped; the club and run with the
// knockless club (no shove, no struck body, no carry), later past; and with a club that never meets his arm, no run.
import { describe, expect, it } from 'vitest';
import type { FixtureDef } from '../src/sim/fixture';
import { allFixtures } from '../src/sim/fixtures';
import { blockScene, MID_SLIDE_RIDE } from '../src/sim/fixtures/blocking';
import { RIP_P58 } from './rip-set-p58';
import { HANDS_V10, type BlockHandFight, type HandClub, type RipRequest } from '../src/sim/controllers/block';
import { Simulation, type PlayerRuntime } from '../src/sim/simulation';
import { captureState, resumeState, type StateCapture } from './state';
import { FIX } from './helpers';
import { pace } from './runs';

describe('plan 16 (p58), the club and run', () => {
  // (p60: BL-F15-rip's set as registered p58-p59, tests/rip-set-p58.ts)
  const s15 = RIP_P58;
  const RUN: RipRequest = { atS: 4.0, hand: 'left', clubRun: true };
  const RIP: RipRequest = { atS: 4.0, hand: 'left' };
  const scene = (F: BlockHandFight, rip: RipRequest): FixtureDef =>
    blockScene({ ...s15, id: 'BL-T-clubRun', handFight: F, B: { ...s15.B, rips: [rip] }, point: { ...s15.point!, space: MID_SLIDE_RIDE } }, FIX('L3-F6-hold'));
  const club = (o: Partial<Omit<HandClub, 'struck'>> & { struck?: Partial<HandClub['struck']> }): BlockHandFight => {
    const C = HANDS_V10.club!;
    return { ...HANDS_V10, id: `${HANDS_V10.id}-twin`, club: { ...C, ...o, struck: { ...C.struck, ...o.struck } } };
  };
  const KNOCKLESS = club({ shove: { ...HANDS_V10.club!.shove, n: 0 }, struck: { carryM: 0, turnDeg: 0, rollDeg: 0 } });
  const MISSING = club({ hitTolM: -1 });
  const VARIANT = ['players.0.controller.profile', 'players.1.controller.profile', 'players.1.controller.request.rips'];
  const CAP_T = 3.85;
  let cap: StateCapture | null = null;
  async function captured(): Promise<StateCapture> {
    if (!cap) {
      const sim = await Simulation.create(scene(HANDS_V10, RUN));
      while (sim.t < CAP_T - 1e-9) {
        sim.stepTick();
        await pace();
      }
      cap = captureState(sim);
      sim.dispose();
    }
    return cap;
  }
  interface Out {
    hitT: number | null;
    /** B's rip events (`handRip*`) as `type` or `type:club` */
    rip: string[];
    runT: number | null;
    pastT: number | null;
    reachedT: number | null;
    falls: string[];
    holding: number;
  }
  async function run(F: BlockHandFight, rip: RipRequest, toS = 7): Promise<Out> {
    const s = await resumeState(await captured(), { def: scene(F, rip), variant: VARIANT });
    const P = Object.fromEntries(s.players.map((p) => [p.id, p])) as Record<'A' | 'B', PlayerRuntime>;
    const o: Out = { hitT: null, rip: [], runT: null, pastT: null, reachedT: null, falls: [], holding: 0 };
    let ev = s.events.length;
    while (!s.done && s.t < toS - 1e-9) {
      s.stepTick();
      await pace();
      for (; ev < s.events.length; ev++) {
        const e = s.events[ev] as { type: string; t: number; playerId?: string; data?: { club?: boolean } };
        if (e.type === 'handKnock' && e.playerId === 'B' && o.hitT === null) o.hitT = e.t;
        if (e.type.startsWith('handRip') && e.playerId === 'B') o.rip.push(e.data?.club ? `${e.type}:club` : e.type);
        if (e.type === 'handRipRun' && e.playerId === 'B' && o.runT === null) o.runT = e.t;
        if (e.type === 'spacePast' && o.pastT === null) o.pastT = e.t;
        if (e.type === 'spaceReached' && o.reachedT === null) o.reachedT = e.t;
        if (e.type === 'lossOfSupport') o.falls.push(`${e.playerId}@${e.t.toFixed(2)}`);
      }
      o.holding = Math.max(o.holding, P.A.block?.holdingS ?? 0, P.B.block?.holdingS ?? 0);
    }
    s.dispose();
    return o;
  }

  it('resumed as asked: the club meets his arm and he runs the corner off it with no rip (no drive, no lift), past within 0.85 s of the hit and at the point; nobody holds or falls', { timeout: 120000 }, async () => {
    const on = await run(HANDS_V10, RUN);
    expect(on.hitT).not.toBeNull();
    expect(on.rip).toContain('handRipRun:club');
    expect(on.rip).not.toContain('handRipDrive');
    expect(on.rip).not.toContain('handRipLift');
    expect(on.runT! - on.hitT!).toBeLessThan(0.05);
    expect(on.pastT).not.toBeNull();
    expect(on.pastT! - on.hitT!).toBeLessThan(0.85);
    expect(on.reachedT).not.toBeNull();
    expect(on.falls).toEqual([]);
    expect(on.holding).toBe(0);
  });

  it('twins from the same capture: the same rep\'s rip is stopped (never lifted, B not past); the club and run with the knockless club is past 0.85 s or more after the hit, or never; with a club that never meets his arm he does not run', { timeout: 120000 }, async () => {
    const rip = await run(HANDS_V10, RIP);
    expect(rip.rip).not.toContain('handRipLift');
    expect(rip.pastT).toBeNull();
    const knockless = await run(KNOCKLESS, RUN, 5.6);
    expect(knockless.hitT).not.toBeNull();
    expect(knockless.pastT === null || knockless.pastT - knockless.hitT! >= 0.85).toBe(true);
    const missing = await run(MISSING, RUN, 5.6);
    expect(missing.hitT).toBeNull();
    expect(missing.runT).toBeNull();
  });

  it('the club and run only where a scene asks for it, in the BL family', () => {
    for (const d of allFixtures()) {
      const B = d.players.map((p) => (p.controller as { request?: { rips?: RipRequest[] } }).request);
      if (B.some((r) => r?.rips?.some((w) => w.clubRun))) expect(d.id).toMatch(/^BL-/);
    }
    // (twin: the constructed scene asks for it)
    expect(scene(HANDS_V10, RUN).players.some((p) => (p.controller as { request?: { rips?: RipRequest[] } }).request?.rips?.some((w) => w.clubRun))).toBe(true);
  });
});
