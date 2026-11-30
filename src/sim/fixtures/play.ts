// Plan 17 (the first play): the PL family. Small-sided pass plays on the player model, built from what exists (the BL
// family's block reps, scripted men, the L3 tackle). Registered at the end of the registry; `registered`
// (fixtures/index.ts) gives it the layers L3 and BL take. The offense faces +z (downfield), the line at z = 0; its left
// is +x.
import type { ArmScriptSegment, ScriptSegment } from '../controllers/base';
import type { FixtureDef, PlayerSetup } from '../fixture';
import type { PlayerId } from '../contracts';
import { shoulderLocal, sideSignX } from '../profiles';
import { add, norm, v3, type Vec3 } from '../vec';
import { BL_SCENES, blockScene, EDGE_KICK, type BlockSceneOpts } from './blocking';
import { l3f19, l3f6 } from './transitions';

/** A fixture's players and focus with their ids renamed (`map`: old to new), the block requests' targets with them. */
export function renamed(d: FixtureDef, map: Record<PlayerId, PlayerId>): FixtureDef {
  const to = (id: PlayerId): PlayerId => map[id] ?? id;
  return {
    ...d,
    focus: d.focus && Object.fromEntries(Object.entries(d.focus).map(([k, v]) => [to(k), to(v)])),
    players: d.players.map((p) => ({ ...p, id: to(p.id), controller: p.controller.kind === 'block' ? { ...p.controller, request: { ...p.controller.request, target: to(p.controller.request.target) } } : p.controller })),
  };
}

/** The snap (s): the BL scenes' (the block men set in their stance from the reset, as BL-F14 to BL-F18). */
export const SNAP_S = 3.3;

/**
 * PL-F1's layout (world, m; the line at z = 0, downfield +z): the left tackle and the edge rusher as BL-F14-edgeRush
 * (1.6 m apart, the rusher 2.2 m outside); the quarterback 1 m inside the tackle and 1 m off the line, dropping straight
 * back to his set spot (the rep's point); the receiver split wide right on the line, the defender off him.
 */
export const PL_F1 = {
  /** the quarterback's start and set spot (x, z) */
  qbStart: { x: -1, z: -1.8 },
  qbSet: { x: -1, z: -6.6 },
  /** his drop: back-pedal at this speed from the snap, then stop (s after the snap) */
  dropMps: 3.2,
  dropS: 1.45,
  /** the release (s after the snap): the rep's throw clock */
  releaseS: 2.6,
  /** the receiver: start, the spot he turns at, his speed and how far short of the spot he brakes (m) */
  wrStart: { x: -7, z: -0.8 },
  wrSpot: { x: -7, z: 10.5 },
  wrMps: 5.5,
  wrBrakeM: 1.6,
  /** the defender: start (2 m off the receiver and 1 m inside him), his speed behind him (of the receiver's), where he stops */
  cbStart: { x: -6, z: 1.2 },
  cbOfWr: 0.85,
  cbEnd: { x: -6, z: 9.6 },
};

const facingTo = (from: { x: number; z: number }, to: { x: number; z: number }): Vec3 => norm(v3(to.x - from.x, 0, to.z - from.z), v3(0, 0, 1));

/** A scripted man from the package's template, at (x, z) facing `yawDeg`, on `segments` (and arm segments). */
function scripted(template: PlayerSetup, id: PlayerId, at: { x: number; z: number }, yawDeg: number, segments: ScriptSegment[], arms?: ArmScriptSegment[]): PlayerSetup {
  return {
    ...template,
    id,
    role: 'defender',
    initial: { x: at.x, z: at.z, yawDeg },
    controller: { kind: 'script', segments, ...(arms ? { arms } : {}) },
  };
}

/**
 * PL-F1-skeleton: five men from the snap to the end, no ball (plan 17 step 0b). The left tackle (LT) and the edge rusher
 * (DE) run BL-F14-edgeRush's rep (the wide charge, the kick slide; the blocker's rep) with its point at the quarterback's
 * set spot and its throw clock at his release; the quarterback (QB) back-pedals 4.8 m and sets facing downfield, a rough
 * throwing gesture of his right arm at the release; the receiver (WR) runs 11 m downfield and turns to face the
 * quarterback; the defender (CB) backpedals, turns and trails him 1-2 m off. Every man a `defender` (the BL pair's role:
 * no carry pose, no brace, no contact prep between them).
 */
export function plF1(): FixtureDef {
  const L = PL_F1;
  const edge = BL_SCENES.find((o) => o.id === 'BL-F14-edgeRush')!;
  // the rep's point at the quarterback's set spot: behind the tackle's start along his facing, and across
  const sep = edge.sepM!;
  const opts: BlockSceneOpts = { ...edge, id: 'PL-F1-skeleton', title: '', durationS: 8.5, point: { x: L.qbSet.x, behindM: -L.qbSet.z - sep / 2, space: EDGE_KICK, ballOutS: L.releaseS, roomM: 3 } };
  const rep = renamed(blockScene(opts), { A: 'LT', B: 'DE' });
  const base = l3f6().find((d) => d.id === 'L3-F6-hold')!;
  const D = base.players.find((p) => p.id === 'D')!;
  const snap = SNAP_S;
  const Z = v3(0, 0, 1);
  const mZ = v3(0, 0, -1);
  // the quarterback: stands; at the snap back-pedals facing downfield; stops at his set spot; the throw
  const qbSegs: ScriptSegment[] = [
    { fromS: 0, velocity: v3(), facing: Z },
    { fromS: snap, velocity: v3(0, 0, -L.dropMps), facing: Z },
    { fromS: snap + L.dropS, velocity: v3(), facing: Z },
  ];
  // (his right arm: cocked up by his ear 0.6 s before the release, forward and up through it, then down; the arm's own
  // reach speed and range make it a rough gesture, not a throw. A cock behind the shoulder plane, 0.3 m back, turned
  // the upper arm about 77 degrees past its range for half a second on the visible meter; level with it, none)
  const S = shoulderLocal(D.body, 'right');
  const out = sideSignX(D.body, 'right');
  const self = (p: Vec3) => ({ frame: 'self' as const, point: p });
  const rel = snap + L.releaseS;
  const qbArms: ArmScriptSegment[] = [
    { fromS: 0, side: 'right', action: 'rest' },
    { fromS: rel - 0.6, side: 'right', action: 'reach', target: self(add(S, v3(out * 0.25, 0.35, 0))) },
    { fromS: rel - 0.15, side: 'right', action: 'reach', target: self(add(S, v3(out * 0.02, 0.2, 0.62))) },
    { fromS: rel + 0.4, side: 'right', action: 'rest' },
  ];
  // the receiver: on the line, runs downfield, brakes to his spot, turns to face the quarterback (his run: about 0.6 s
  // lost to the start, the brake `wrBrakeM` short of the spot)
  const wrRunS = (L.wrSpot.z - L.wrStart.z - L.wrBrakeM) / L.wrMps + 0.6 - L.wrBrakeM / L.wrMps;
  const wrSegs: ScriptSegment[] = [
    { fromS: 0, velocity: v3(), facing: Z },
    { fromS: snap, velocity: v3(0, 0, L.wrMps), facing: Z },
    { fromS: snap + wrRunS, velocity: v3(), facing: Z },
    { fromS: snap + wrRunS + 0.5, velocity: v3(), facing: facingTo(L.wrSpot, L.qbSet) },
  ];
  // the defender: off the receiver facing the offense; backpedals at the snap, turns as the receiver comes by and runs
  // behind him, brakes as he does
  const cbSegs: ScriptSegment[] = [
    { fromS: 0, velocity: v3(), facing: mZ },
    { fromS: snap, velocity: v3(0, 0, 0.8), facing: mZ },
    { fromS: snap + 0.4, velocity: v3(0, 0, L.wrMps * L.cbOfWr), facing: Z },
    { fromS: snap + wrRunS + 0.1, velocity: v3(), facing: Z },
    { fromS: snap + wrRunS + 0.6, velocity: v3(), facing: facingTo(L.cbEnd, L.qbSet) },
  ];
  const qb = scripted(D, 'QB', L.qbStart, 0, qbSegs, qbArms);
  const wr = scripted(D, 'WR', L.wrStart, 0, wrSegs);
  const cb = scripted(D, 'CB', L.cbStart, 180, cbSegs);
  return {
    ...rep,
    id: 'PL-F1-skeleton',
    milestone: 'PL',
    title: `The skeleton of a pass play, no ball: the left tackle and the edge rusher run BL-F14's rep (the point at the quarterback's set spot, the ball out at his release, ${L.releaseS} s after the snap at ${snap} s); the quarterback back-pedals ${(L.dropMps * L.dropS).toFixed(1)} m and sets; the receiver runs ${(L.wrSpot.z - L.wrStart.z).toFixed(0)} m and turns; the defender trails him; ${opts.durationS} s`,
    notes: 'Plan 17 step 0b: five men, one snap, no ball, no rules. The rep is BL-F14-edgeRush (the blocker wins) on renamed men; the quarterback, the receiver and the defender are scripts on the L3-F6-hold package template; every man a defender.',
    area: { halfX: 12, halfZ: 16 },
    focus: { ...rep.focus, QB: 'DE', WR: 'QB', CB: 'WR' },
    players: [...rep.players, qb, wr, cb],
    cosmetic: { teams: { LT: 'offense', QB: 'offense', WR: 'offense', DE: 'defense', CB: 'defense' } },
  };
}

/** PL-F2's tackler: his speed (m/s, from the start, the approach and the finish's drive) and start (m from the standing man). */
export const PL_F2 = { mps: 4.5, fromM: 4 };

/**
 * PL-F2-sackProbe (plan 17 step 0b): does the existing wrap take a standing man to the ground? L3-F19-front's pair (the
 * runner R, the tackler D on `wrapAttempt` with the registered wrap, WRAP_V13) with the runner standing still, as a
 * quarterback who has set, facing `face` of the tackler: `behind` (facing away, the blind side), `side` (his left to him)
 * or `front`; the tackler 4 m off at 4.5 m/s, a committed line through him and the finish driving on along it at the
 * same speed. R keeps the runner's role (the carry pose, the brace, the referee's runner: a fall under the tackle ends
 * the trial as `groundDown`). Registered: `side` (the wrap takes him down) and `behind` (it holds him standing to the
 * end). p62 also ran `front` at this speed: the tackler comes off him at contact and runs on out of bounds.
 */
export function plF2(face: 'behind' | 'side' | 'front'): FixtureDef {
  const src = l3f19().find((d) => d.id === 'L3-F19-front')!;
  const dir = v3(-1, 0, 0);
  const v = v3(-PL_F2.mps, 0, 0);
  const id = `PL-F2-sackProbe-${face}`;
  const [yawDeg, facing] = face === 'behind' ? [-90, dir] : face === 'side' ? [0, v3(0, 0, 1)] : [90, v3(1, 0, 0)];
  return {
    ...src,
    id,
    milestone: 'PL',
    title: `Sack probe, ${face}: a standing man (a set quarterback, ${face === 'behind' ? 'facing away from' : face === 'side' ? 'side-on to' : 'facing'} the tackler) and a tackler on the wrap from ${PL_F2.fromM} m at ${PL_F2.mps} m/s, driving on through him; 5 s`,
    notes: "Plan 17 step 0b: L3-F19-front's pair, the runner standing still; does the registered wrap (its finish along the tackler's line) take a standing man to the ground.",
    durationS: 5,
    players: src.players.map((p): PlayerSetup => {
      if (p.id === 'R') return { ...p, initial: { x: 0, z: 0, yawDeg }, controller: { kind: 'script', segments: [{ fromS: 0, velocity: v3(), facing, effort: 1 }] } };
      if (p.controller.kind !== 'wrapAttempt') throw new Error(`${id}: ${p.id} is not the tackler`);
      const c = p.controller;
      return { ...p, initial: { ...p.initial, x: PL_F2.fromM, z: 0, yawDeg: -90, velocity: v, leanDirWorld: dir }, controller: { ...c, approachSpeedMps: PL_F2.mps, driveInMps: PL_F2.mps, approachVelocityWorld: v, finish: { ...c.finish!, dirWorld: dir, speedMps: PL_F2.mps } } };
    }),
  };
}

/** The PL family (registered at the end of the registry). */
export const playFixtures = (): FixtureDef[] => [plF1(), plF2('side'), plF2('behind')];
