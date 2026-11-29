// Plan 16 (p60), the dip before the rip arm (`HandRip.dip`, `RipDip`, DIP_V1; HANDS_V13): as the rip's hand loads the
// rusher's trunk goes to the dip's pitch and his hips down, at the dip's own hinge pace, and the drive waits until he is
// down. BL-F15-rip (from wide, the blocker late; the club at 4.42 s and the rip with it) captured at 4.1 s, before the
// rip's load (4.154 s), resumed under HANDS_V13 (the dip) and its twins from the same capture: HANDS_V12 (no dip), the
// dip at the block's own hinge pace without its wait, and with it.
import { describe, expect, it } from 'vitest';
import type { FixtureDef } from '../src/sim/fixture';
import { DIP_V1, HANDS_V12, HANDS_V13, type BlockHandFight, type RipDip } from '../src/sim/controllers/block';
import { BL_SCENES, blockScene } from '../src/sim/fixtures/blocking';
import { registered } from '../src/sim/fixtures';
import type { PlayerRuntime } from '../src/sim/simulation';
import { loadState, resumeState } from './state';
import { pace } from './runs';

const F15 = BL_SCENES.find((s) => s.id === 'BL-F15-rip')!;
/** BL-F15-rip with the registry's layers, both men's hand fight `F` in place of its own */
const withHands = (F: BlockHandFight): FixtureDef => {
  const R = registered(blockScene(F15));
  return {
    ...R,
    players: R.players.map((p) => {
      const c = p.controller as { profile: { id: string; handFight: BlockHandFight } };
      return { ...p, controller: { ...p.controller, profile: { ...c.profile, id: c.profile.id.replace(c.profile.handFight.id, F.id), handFight: F } } } as typeof p;
    }),
  };
};
const VARIANT = ['players.0.controller.profile', 'players.1.controller.profile'];
/** HANDS_V13 with the dip `D` in place of DIP_V1 */
const dip = (id: string, D: Partial<RipDip>): BlockHandFight => ({ ...HANDS_V13, id, rip: { ...HANDS_V13.rip!, dip: { ...DIP_V1, ...D } } });
/** the block's own hinge pace (BLOCK_V1: 120 deg/s, 300 deg/s2; the drop 0.2 m/s) */
const OWN_PACE = { rateDegPerS: 120, accelDegPerS2: 300, dropRateMps: 0.2 };

/** His trunk's pitch off upright (deg): his shoulders' midpoint over his hips'. */
const trunkDeg = (P: PlayerRuntime): number => {
  const M = P.pose!.jointLandmarksWorld!;
  const x = (M.leftShoulder.x + M.rightShoulder.x - M.leftHip.x - M.rightHip.x) / 2;
  const y = (M.leftShoulder.y + M.rightShoulder.y - M.leftHip.y - M.rightHip.y) / 2;
  const z = (M.leftShoulder.z + M.rightShoulder.z - M.leftHip.z - M.rightHip.z) / 2;
  return (Math.atan2(Math.hypot(x, z), y) * 180) / Math.PI;
};

interface Out {
  driveT: number;
  /** at the drive: B's trunk (deg) and how far his inside (left) shoulder is down from where it was at 4.1 s (m) */
  trunk: number;
  dropM: number;
  /** when B's rip palm first got over A's shoulder on that side (s) */
  upT: number;
  clubT: number;
  pastT: number;
  falls: string[];
}
async function run(F: BlockHandFight): Promise<Out> {
  const s = await resumeState(loadState('tests/data/state/BL-F15-rip@246.json.gz'), { def: withHands(F), variant: VARIANT });
  const P = Object.fromEntries(s.players.map((p) => [p.id, p])) as Record<'A' | 'B', PlayerRuntime>;
  const o: Out = { driveT: NaN, trunk: NaN, dropM: NaN, upT: NaN, clubT: NaN, pastT: NaN, falls: [] };
  const sh0 = P.B.pose!.jointLandmarksWorld!.leftShoulder.y;
  let ev = s.events.length;
  while (!s.done && s.t < 5.0 - 1e-9) {
    s.stepTick();
    await pace();
    for (; ev < s.events.length; ev++) {
      const e = s.events[ev];
      if (e.type === 'handRipDrive' && e.playerId === 'B' && Number.isNaN(o.driveT)) {
        o.driveT = e.t;
        o.trunk = trunkDeg(P.B);
        o.dropM = sh0 - P.B.pose!.jointLandmarksWorld!.leftShoulder.y;
      }
      if (e.type === 'handKnock' && e.playerId === 'B' && Number.isNaN(o.clubT)) o.clubT = e.t;
      if (e.type === 'spacePast' && Number.isNaN(o.pastT)) o.pastT = e.t;
      if (e.type === 'lossOfSupport') o.falls.push(`${e.playerId}@${e.t.toFixed(2)}`);
    }
    if (!Number.isNaN(o.driveT) && Number.isNaN(o.upT) && P.B.pose!.jointLandmarksWorld!.leftWrist.y >= P.A.pose!.jointLandmarksWorld!.leftShoulder.y) o.upT = s.t;
  }
  s.dispose();
  return o;
}

describe('plan 16 (p60), the dip before the rip arm', () => {
  it('resumed with the dip (HANDS_V13): at the drive his trunk is 40-50 deg over and his inside shoulder 0.2 m or more down, the arm over A\'s shoulder within 0.3 s of the drive, past within 0.35 s of the club; without it (HANDS_V12), 36 deg or less and under 0.16 m; nobody falls', { timeout: 120000 }, async () => {
    const on = await run(HANDS_V13);
    expect(on.trunk).toBeGreaterThanOrEqual(40);
    expect(on.trunk).toBeLessThanOrEqual(50);
    expect(on.dropM).toBeGreaterThanOrEqual(0.2);
    expect(on.upT - on.driveT).toBeLessThanOrEqual(0.3);
    expect(on.pastT - on.clubT).toBeLessThanOrEqual(0.35);
    expect(on.falls).toEqual([]);
    const off = await run(HANDS_V12);
    expect(off.trunk).toBeLessThanOrEqual(36);
    expect(off.dropM).toBeLessThan(0.16);
    expect(off.falls).toEqual([]);
  });

  it('twins from the same capture: the dip at the block\'s own hinge pace without its wait drives with his trunk under 40 deg; with the wait the drive is held 0.05 s or more, until he is down (38 deg or more)', { timeout: 120000 }, async () => {
    const slow = await run(dip('hands-v13-own-pace-no-wait', { pace: OWN_PACE, tolDeg: 90 }));
    expect(slow.trunk).toBeLessThan(40);
    const wait = await run(dip('hands-v13-own-pace', { pace: OWN_PACE }));
    expect(wait.driveT - slow.driveT).toBeGreaterThanOrEqual(0.05);
    expect(wait.trunk).toBeGreaterThanOrEqual(38);
  });
});
