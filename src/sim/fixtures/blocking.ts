// Plan 16 (blocking), design item 3: the BL family. Two `defender`s on the player model block each other with the block
// controller (controllers/block.ts) and the palm push (PALM_PUSH_BLOCK); no ball, no rules. Built from L3-F6-hold's package
// as its fixture file makes it (the model body, motor, solver, balance, suspension, the composed feet and clips, the
// ragdoll and the family base profiles); `registered` (fixtures/index.ts) names the layers the family takes on top.
// A is at -z facing +z, B at +z facing -z (B's lateral offset on world x).
import type { FixtureDef, PlayerSetup } from '../fixture';
import { BLOCK_STRIKE_V1, BLOCK_STRIKE_V2, BLOCK_STRIKE_V5, GAZE_V1, RUN_IN_V1, withRunIn, LEAN_IN_V2, LEAN_IN_V5, LEAN_IN_V6, BLOCK_V1, chestShiftM, preSnapKey, withAimThrough, withAthletic, withFollowThrough, withFrame, withLanes, LANES_V1, LANES_TOPS, LANES_ARM, SHOULDER_TOPS_HIGH_M, LANE_TIE_V1, withLaneTie, withLaneOnStrike, withStrikeAtLoadGap, STRIKE_AT_LOAD_GAP_M, withToeOut, TOE_OUT_DEG, withHandFight, HANDS_V1, HANDS_V5, HANDS_V7, HANDS_V11, HANDS_V12, HANDS_V14, withSpace, BULL_V1, DRIVEN_V1, SPACE_V1, SPACE_V2, RIDE_V1, RIDE_V2, CHARGE_V1, CHARGE_V2, CHARGE_MOVE_V1, SET_V1, KICK_V1, BALL_OUT_V1, type BlockSpace, withUnder, UNDER_V1, withBase, withContest, withGaze, withLeanIn, withStrike, type AthleticStance, type BlockHandFight, type BlockHands, type RePunchRequest, type RipRequest, type SwipeRequest, type BlockIntent, type BlockProfile, type BlockStrike, type LeanGeometry, type LeanInStance, type PreSnapStance } from '../controllers/block';
import { BASE_V2, CONTEST_V1, CONTEST_V2, INSIDE_LEVERAGE, BURST_TAPER_BEATEN, withArmsGive, withBurstTaper, withHeldByPush, withInsideLeverage, withLegsHold, withLowUnheld, withOverSet, type BlockContest } from '../block-base';
import { PALM_PUSH_V1, withUpperArmClearance, type PalmPushProfile } from '../profiles';
import { v3 } from '../vec';
import { mirrorZ } from './handoff-contact';
import { l3f6 } from './transitions';

export interface BlockMan {
  effort: number;
  intent: BlockIntent;
  hands?: BlockHands;
  /** He starts blocking at this time (s; default 0: set in his stance from the reset). */
  fromS?: number;
  /** He walks in: his speed at t = 0 toward the other (m/s). */
  walkInMps?: number;
  profile?: BlockProfile;
  /** Plan 16 (p35): his profile on this athletic stance (`withAthletic`), derived on the scene's leg (`legOf`). */
  athletic?: AthleticStance;
  /** Plan 16 (p38): his profile on this lean-in stance (`withLeanIn`), derived on the scene's leg (`legOf`; in place of `athletic`). */
  leanIn?: LeanInStance;
  /**
   * Plan 16 (p39): his pre-snap stance (`BlockRequest.stance`), held from the reset until `fromS` (the snap). Set in it from
   * the reset when his profile has it (`BlockProfile.preSnap`).
   */
  stance?: PreSnapStance;
  /** Plan 16 (p50): the swipes asked of him (`BlockRequest.swipes`; under the scene's `handFight` with a swipe). */
  swipes?: SwipeRequest[];
  /** Plan 16 (p52): the re-punches asked of him (`BlockRequest.rePunches`; under the scene's `handFight` with a re-punch). */
  rePunches?: RePunchRequest[];
  /** Plan 16 (p55): the rips asked of him (`BlockRequest.rips`; under the scene's `handFight` with a rip, and a point). */
  rips?: RipRequest[];
  /** Plan 16 (p61): the bull rush asked of him (`BlockRequest.bull`; under a point whose space has `bull`). */
  bull?: true;
}

/**
 * Plan 16 (p35): a scene's body for the athletic stance (`StanceGeometry`): the ragdoll profile's thigh, shin and sole, the
 * body's hip and torso box, the joint range's ankle; for the lean-in (p38, `LeanGeometry`) the shoe's toe tip ahead of the
 * ankle and its length.
 */
export function legOf(def: FixtureDef, body: PlayerSetup['body']): LeanGeometry {
  const R = def.ragdoll!;
  if (body.kind === 'legacyCapsule') throw new Error('the athletic stance needs the compound body');
  const c = body.compound.torso.center;
  return { thighM: R.lengths.thigh, shinM: R.lengths.shin, soleM: R.shoe.belowAnkleM + R.shoe.halfExtents.y, hipUpM: body.hipRight.y, chestUpM: c.y, chestAheadM: c.z, dorsiDeg: def.jointRange!.ankle.dorsiDeg, toeM: R.shoe.forwardM + R.shoe.halfExtents.z, shoeM: 2 * R.shoe.halfExtents.z, thighRM: R.radii.thigh, palmRM: R.radii.palm, ...(def.armProfile ? { reachM: def.armProfile.maxReachM } : {}) };
}

/** A man's block profile: his own (default BLOCK_V1), on his lean-in or athletic stance when he has one. */
export const profileOf = (m: BlockMan, def: FixtureDef, body: PlayerSetup['body']): BlockProfile =>
  m.leanIn ? withLeanIn(m.profile ?? BLOCK_V1, m.leanIn, legOf(def, body)) : m.athletic ? withAthletic(m.profile ?? BLOCK_V1, m.athletic, legOf(def, body)) : (m.profile ?? BLOCK_V1);

/** The set stance's trunk pitch of a man's own stance (lean-in or athletic; none: his profile's). */
const setTrunkDeg = (m: BlockMan): number | null => (m.leanIn ? m.leanIn.set.trunkDeg : m.athletic ? m.athletic.set.trunkDeg : null);

export interface BlockSceneOpts {
  id: string;
  title: string;
  A: BlockMan;
  B: BlockMan;
  /** Origin to origin at t = 0 (m; default 1.1: 0.67 m between the torso boxes' fronts, inside the punch gap) and B's lateral offset (m). */
  sepM?: number;
  offsetX?: number;
  durationS: number;
  /** Plan 16 (p44): the palm push's patch where the shown palm rests on his surface (`PalmPushProfile.seat`; absent: the landmark's projection). */
  seat?: boolean;
  /**
   * Plan 16 (p44): the upper arm in the arms' self-clearance (`withUpperArmClearance`), and his own body never ending a
   * held push (`PalmPushProfile.ownBodyKeeps`: under the upper arm's clearance an elbow the push presses against his ribs
   * would otherwise release it).
   */
  upperArm?: boolean;
  /**
   * Plan 16 (p45): the palm push's arm line judged against his chest as it stands in his engaged stance
   * (`PalmPushProfile.stanceCone`, `refDeg` the men's set trunk, the shallower of the two): fired out pitched deeper, his
   * man's palms meet his chest as they would at that stance.
   */
  stanceCone?: boolean;
  /** Plan 16 (p45): both men's palms aimed through their point on his man's chest, along the arm's line (`BlockProfile.aimThrough`). */
  aimThrough?: boolean;
  /**
   * Plan 16 (p45): both men following through (`BlockProfile.followThrough`), the hit's punch parting them only while
   * the striker's arms extend (`ContestHit.untilStraight`): `withFollowThrough`.
   */
  followThrough?: boolean;
  /** Plan 16 (p45): both men on the inside lane, won by who gets there (`BlockProfile.lanes`, LANES_V1), in place of their hands. */
  lanes?: boolean;
  /** Plan 16 (p45): both men's contests with the inside lane's leverage (`BlockContest.inside`, INSIDE_LEVERAGE). */
  insideLeverage?: boolean;
  /** Plan 16 (p46): both men's winner of the hit staying low and the man it beat staying up (`BlockProfile.under`, UNDER_V1, on a man's lean-in). */
  stayLow?: boolean;
  /** Plan 16 (p46): with `lanes`, the outside palms on the tops of his shoulders (LANES_TOPS), the palm push's band raised to them (SHOULDER_TOPS_HIGH_M). */
  shoulderTops?: boolean;
  /**
   * Plan 16 (p54): with `lanes`, the outside palms on the outside of the inside man's upper arms (LANES_ARM, in place of
   * LANES_TOPS or LANES_V1), the palm push held there (`PalmPushProfile.onArm`, ON_ARM).
   */
  outsideOnArm?: boolean;
  /** Plan 16 (p46): a palm push folded past its collapse kept on, at no force, to FOLD_KEEPS_DEG (`PalmPushProfile.foldKeeps`). */
  foldKeeps?: boolean;
  /** Plan 16 (p46): both men's arms giving as they are stood up (`BlockContest.armsGive`, `withArmsGive`). */
  armsGive?: boolean;
  /** Plan 16 (p46): with `lanes`, the lane's call with a tie (LANE_TIE_V1, `withLaneTie`): level reach and height, the man driving has the inside. */
  laneTie?: boolean;
  /** Plan 16 (p46): both men's burst tapering once the hit has beaten his man (`BlockContest.burstTaper`, BURST_TAPER_BEATEN, `withBurstTaper`). */
  burstTaper?: boolean;
  /** Plan 16 (p46): how low each man is read without the beaten man's held lift (`BlockContest.lowUnheld`, `withLowUnheld`). */
  lowUnheld?: boolean;
  /** Plan 16 (p47): a held palm's patch sliding on to its aim (`PalmPushProfile.slide`, PALM_SLIDE). */
  palmSlide?: boolean;
  /** Plan 16 (p48): with `lanes`, the lane called only once a strike is thrown, with a true tie's stated rule (`BlockLanes.onStrike`, `withLaneOnStrike`). */
  laneOnStrike?: boolean;
  /** Plan 16 (p48): both men's arms against his man holding them there as their hands on (`BlockProfile.frame`, `withFrame`). */
  frame?: boolean;
  /** Plan 16 (p48): both men's contests holding the hit's outcome only while his man's palms push (`BlockContest.heldByPush`, `withHeldByPush`). */
  heldByPush?: boolean;
  /** Plan 16 (p56): both men's overpowered clauses read against what they would push and hold with set (`BlockContest.overSet`, `withOverSet`). */
  overSet?: boolean;
  /** Plan 16 (p48): both men striking from the load's close gap within their engaged reach (`BlockStrike.strike.atLoadGapM`, `withStrikeAtLoadGap`, STRIKE_AT_LOAD_GAP_M). */
  strikeAtLoadGap?: boolean;
  /** Plan 16 (p49): both men's pre-snap stances toeing their plants out by TOE_OUT_DEG (`withToeOut`, `FlatStance.toeOutDeg`), the reset's plants too. */
  toeOut?: boolean;
  /** Plan 16 (p50): both men's hands each with its own state in the hand fight (`BlockProfile.handFight`, `withHandFight`): true, HANDS_V1; or the hand fight given. */
  handFight?: boolean | BlockHandFight;
  /**
   * Plan 16 (p55): space (`BlockRequest.point`, `BlockProfile.space`, `withSpace`): both men's point, `behindM` behind A's
   * start (the offense man's, along his facing) and `x` across; the space given (default SPACE_V1).
   */
  /** (p57) `roomM`: the area this far past the point (m; absent 3): room for a rusher running on through it to stop */
  /** (p59) `ballOutS`: the throw clock, the ball out this long after each man's snap (`BlockRequest.ballOutT`; absent, none) */
  point?: { x: number; behindM: number; space?: BlockSpace; roomM?: number; ballOutS?: number };
}

/** Plan 16 (p47): the BL palms' slide (`PalmPushProfile.slide`): 1 m/s (a palm landed 8-11 cm under its aim is there in 0.1 s), off the face past 5 mm. */
export const PALM_SLIDE: NonNullable<PalmPushProfile['slide']> = { mps: 1, seatTolM: 0.005 };

/** Plan 16 (p46): the elbow's flexion a folded palm push is kept to (deg; the elbow folds to about 145): past it his forearm is against his upper arm, his palms at his own shoulders. */
export const FOLD_KEEPS_DEG = 130;

/**
 * The palm push the BL men use: PALM_PUSH_V1 with a wider cone for the arm line (born from 0.6, kept to 0.45; V1 0.8 and
 * 0.65). Under hands on a man pitched forward in his stance meet his chest 45-50 deg off its normal (facing 0.64-0.66),
 * which V1 refuses: a palm come off could not go back on (p31).
 */
export const PALM_PUSH_BLOCK: PalmPushProfile = { ...PALM_PUSH_V1, bornFacingDot: 0.6, keepFacingDot: 0.45 };
/**
 * Plan 16 (p54): a palm push onto his upper arm (`PalmPushProfile.onArm`): born as the palm ball comes within 3 cm of
 * resting at its place there.
 */
export const ON_ARM: NonNullable<PalmPushProfile['onArm']> = { bornTolM: 0.03 };

/**
 * The palm push of a scene (p35): PALM_PUSH_BLOCK, its arm line cone widened (born and kept) by however much deeper the
 * athletic men's set stance pitches the chest than their profile's own (each man's chest the other's palms meet).
 */
const palmWidenDeg = (o: BlockSceneOpts): number =>
  Math.max(...[o.A, o.B].map((m) => (setTrunkDeg(m) !== null ? setTrunkDeg(m)! - ((m.profile ?? BLOCK_V1).stance.leanDeg + (m.profile ?? BLOCK_V1).stance.hingeDeg) : 0)));
/** The men's set trunk (deg from vertical; the shallower of the two): a man's own stance's, or his profile's lean and hinge. */
const setTrunkOf = (o: BlockSceneOpts): number => Math.min(...[o.A, o.B].map((m) => setTrunkDeg(m) ?? (m.profile ?? BLOCK_V1).stance.leanDeg + (m.profile ?? BLOCK_V1).stance.hingeDeg));
function palmPushOf(o: BlockSceneOpts): PalmPushProfile {
  const more = palmWidenDeg(o);
  const P = { ...PALM_PUSH_BLOCK, ...(o.seat ? { seat: true } : {}), ...(o.upperArm ? { ownBodyKeeps: true } : {}), ...(o.stanceCone ? { stanceCone: { refDeg: setTrunkOf(o) } } : {}), ...(o.shoulderTops ? { band: { ...PALM_PUSH_BLOCK.band, highM: SHOULDER_TOPS_HIGH_M } } : {}), ...(o.foldKeeps ? { foldKeeps: { maxFlexDeg: FOLD_KEEPS_DEG } } : {}), ...(o.palmSlide ? { slide: PALM_SLIDE } : {}), ...(o.outsideOnArm ? { onArm: ON_ARM } : {}) };
  if (more <= 0) return P;
  const wider = (dot: number) => Math.cos(Math.acos(dot) + (more * Math.PI) / 180);
  return { ...P, bornFacingDot: wider(P.bornFacingDot), keepFacingDot: wider(P.keepFacingDot) };
}

const source = (): FixtureDef => l3f6().find((d) => d.id === 'L3-F6-hold')!;

function man(id: 'A' | 'B', o: BlockSceneOpts, m: BlockMan, template: PlayerSetup, def: FixtureDef): PlayerSetup {
  const sign = id === 'A' ? 1 : -1;
  const sep = o.sepM ?? sepOf(o, def, template.body);
  const P0 = profileOf(m, def, template.body);
  const P1 = o.aimThrough ? withAimThrough(P0) : P0;
  const P2f = o.followThrough ? withFollowThrough(P1) : P1;
  const P2 = o.frame ? withFrame(P2f) : P2f;
  const L0 = o.outsideOnArm ? LANES_ARM : o.shoulderTops ? LANES_TOPS : LANES_V1;
  const L1 = o.laneTie ? withLaneTie(L0, LANE_TIE_V1) : L0;
  const P3 = o.lanes ? withLanes(P2, o.laneOnStrike ? withLaneOnStrike(L1) : L1) : P2;
  const P4 = o.insideLeverage && P3.contest ? { ...P3, id: `${P3.id}+inside-x${INSIDE_LEVERAGE}`, contest: withInsideLeverage(P3.contest, INSIDE_LEVERAGE) } : P3;
  const P5 = o.stayLow && m.leanIn ? withUnder(P4, UNDER_V1, m.leanIn, legOf(def, template.body)) : P4;
  const P6 = o.armsGive && P5.contest ? { ...P5, id: `${P5.id}+arms-give`, contest: withArmsGive(P5.contest) } : P5;
  const P7 = o.burstTaper && P6.contest ? { ...P6, id: `${P6.id}+burst-taper`, contest: withBurstTaper(P6.contest, BURST_TAPER_BEATEN) } : P6;
  const P8 = o.lowUnheld && P7.contest ? { ...P7, id: `${P7.id}+low-unheld`, contest: withLowUnheld(P7.contest) } : P7;
  const P9 = o.heldByPush && P8.contest ? { ...P8, id: `${P8.id}+held-by-push`, contest: withHeldByPush(P8.contest) } : P8;
  const P9s = o.overSet && P9.contest ? { ...P9, id: `${P9.id}+over-set`, contest: withOverSet(P9.contest) } : P9;
  const P10 = o.strikeAtLoadGap && P9s.strike ? { ...P9s, id: `${P9s.id}+at-load-gap`, strike: withStrikeAtLoadGap(P9s.strike, STRIKE_AT_LOAD_GAP_M) } : P9s;
  const P11 = o.toeOut ? withToeOut(P10, TOE_OUT_DEG) : P10;
  const P12 = o.handFight ? withHandFight(P11, o.handFight === true ? HANDS_V1 : o.handFight) : P11;
  const P = o.point ? withSpace(P12, o.point.space ?? SPACE_V1) : P12;
  const point = o.point ? { point: v3(o.point.x, 0, -sep / 2 - o.point.behindM), ...(o.point.ballOutS !== undefined ? { ballOutT: (m.fromS ?? 0) + o.point.ballOutS } : {}) } : {};
  const set = (m.fromS ?? 0) <= 0 && !m.walkInMps;
  // (p39: a man in a pre-snap stance is set in it from the reset)
  const pre = m.stance && !m.walkInMps ? P.preSnap?.[preSnapKey(m.stance)] : undefined;
  const S0 = pre ?? (set ? P.stance : undefined);
  // (p49, `toeOut`: a pre-snap stance toed out is his reset's flat feet, so the reset's plants are toed out as it asks)
  const flat0 = pre?.flat?.toeOutDeg ? pre.flat : P.flat;
  return {
    ...template,
    id,
    role: 'defender',
    initial: {
      x: id === 'B' ? (o.offsetX ?? 0) : 0,
      z: (-sign * sep) / 2,
      yawDeg: id === 'A' ? 0 : 180,
      ...(m.walkInMps ? { velocity: v3(0, 0, sign * m.walkInMps) } : {}),
      // set in his stance's height, feet square: a reset into the stagger slides the rear plant 5.8 cm on the first
      // substep (p31); the stance request staggers them from there
      ...(S0 ? { stance: { heightM: S0.heightM, staggerM: 0, ...(S0.widthAddM ? { widthAddM: S0.widthAddM } : {}), ...(flat0 ? { flat: flat0 } : {}) } } : {}),
    },
    arms: { enabled: { left: true, right: true }, mode: { left: 'forearmClamp', right: 'forearmClamp' }, acquisition: false, closeEffortScale: 1 },
    controller: {
      kind: 'block',
      request: { target: id === 'A' ? 'B' : 'A', effort: m.effort, intent: m.intent, ...(m.hands ? { hands: m.hands } : {}), ...(m.stance ? { stance: m.stance } : {}), ...(m.swipes ? { swipes: m.swipes } : {}), ...(m.rePunches ? { rePunches: m.rePunches } : {}), ...(m.rips ? { rips: m.rips } : {}), ...(m.bull ? { bull: true as const } : {}), ...point },
      ...(m.fromS ? { fromS: m.fromS } : {}),
      ...(m.profile || m.athletic || m.leanIn || o.aimThrough || o.followThrough || o.lanes || o.insideLeverage || o.stayLow || o.armsGive || o.burstTaper || o.lowUnheld || o.frame || o.heldByPush || o.overSet || o.strikeAtLoadGap || o.toeOut || o.handFight ? { profile: P } : {}),
    },
  };
}

/**
 * The scene's start separation (`BlockSceneOpts.sepM`; default 1.1): with athletic men, wider by what their set stance's
 * deeper pitch brings each chest nearer than the profile's own (`chestShiftM`), so the pitched chests meet as before.
 */
function sepOf(o: BlockSceneOpts, def: FixtureDef, body: PlayerSetup['body']): number {
  const more = (m: BlockMan) => {
    const t = setTrunkDeg(m);
    if (t === null) return 0;
    const G = legOf(def, body);
    const p = m.profile ?? BLOCK_V1;
    return chestShiftM(G, t) - chestShiftM(G, p.stance.leanDeg + p.stance.hingeDeg);
  };
  return 1.1 + more(o.A) + more(o.B);
}

/** One BL scene from L3-F6-hold's package: two blocking defenders, no ball, no rules, no wrap. */
export function blockScene(o: BlockSceneOpts, base: FixtureDef = source()): FixtureDef {
  const D = base.players.find((p) => p.id === 'D')!;
  const { brace: _brace, carry: _carry, rules: _rules, wrap: _wrap, diagnostics: _diag, ...rest } = base;
  return {
    ...rest,
    id: o.id,
    milestone: 'BL',
    title: o.title,
    notes: 'Plan 16 blocking: two defenders on the player model, the block controller (block-v1, on a base when its profile has one) and the palm push (palm-push-v1, its arm line cone widened for a pitched chest); no ball, no rules.',
    // the arm profile's id names the widened cone, the seat and the hold over his own body (one id, one set of values)
    armProfile: { ...base.armProfile!, id: `${base.armProfile!.id}+palm-push-block${palmWidenDeg(o) > 0 ? `+wider${Math.round(palmWidenDeg(o) * 10) / 10}` : ''}${o.seat ? '+seat' : ''}${o.upperArm ? '+own-body-keeps' : ''}${o.stanceCone ? `+stance-cone${setTrunkOf(o)}` : ''}${o.shoulderTops ? `+band-top${SHOULDER_TOPS_HIGH_M}` : ''}${o.foldKeeps ? `+fold-keeps${FOLD_KEEPS_DEG}` : ''}${o.palmSlide ? `+slide${PALM_SLIDE.mps}` : ''}${o.outsideOnArm ? '+on-arm' : ''}`, palmPush: palmPushOf(o) },
    ...(o.upperArm ? { selfClearance: withUpperArmClearance(rest.selfClearance!) } : {}),
    durationS: o.durationS,
    // (p55: a point behind the blocker, the area long enough past it for the rusher's stop there; p57, `roomM`: or for his
    // stop running on through it)
    area: { halfX: 8, halfZ: o.point ? Math.max(8, (o.sepM ?? 1.1) / 2 + o.point.behindM + (o.point.roomM ?? 3)) : 8 },
    focus: { A: 'B', B: 'A' },
    players: [man('A', o, o.A, D, base), man('B', o, o.B, D, base)],
  };
}

/** The harder scenes' block: the drive asks 1 m/s more engaged (1.4 m/s at effort 1). */
export const BLOCK_V1_HARD: BlockProfile = { ...BLOCK_V1, id: 'block-v1-hard', driveMps: 1 };
/** The same without the hip hinge (the trunk over the hips, 8 deg of lean): the push at shoulder height tips a man back (p30). */
export const BLOCK_V1_HARD_NO_HINGE: BlockProfile = { ...BLOCK_V1_HARD, id: 'block-v1-hard-no-hinge', stance: { ...BLOCK_V1.stance, hingeDeg: 0, dropM: 0 } };

/**
 * The BL men's base (p32): BASE_V2 (the stance covers the pressure the balance asks for; the balance holds what the
 * planted feet give) with the stance 3 cm wider per foot (the owner, 2026-11-17: feet under the hips, "maybe slightly
 * wider, not super wide").
 */
export const based = (p: BlockProfile = BLOCK_V1): BlockProfile => withBase(p, BASE_V2, 0.03);
/**
 * Plan 16 (p37): a BL man's block on the contest (CONTEST_V1: his push and hold decide who moves; no base, so his balance
 * is the supported model's own), punching with the strike (`K`, default BLOCK_STRIKE_V1), the stance 3 cm wider per foot
 * as on the base; p42: on the contest `C` (default CONTEST_V1).
 */
export const contested = (p: BlockProfile = BLOCK_V1, K: BlockStrike = BLOCK_STRIKE_V1, C: BlockContest = CONTEST_V1): BlockProfile => withContest(withStrike({ ...p, stance: { ...p.stance, widthAddM: 0.03 } }, K), C);
/**
 * A BL man (p39): his block on the contest (`contested`), on the low lean-in (LEAN_IN_V2: the ankle's 38 deg in a block,
 * hips 0.82 m set, 0.75 loaded; p38's LEAN_IN_V1 stood him at 0.90), striking with BLOCK_STRIKE_V2 (p40: engaged and held
 * off at arm's length he strikes from there; on V1 he stayed loaded), or the strike `K` (p41: the men set before the snap
 * on BLOCK_STRIKE_V3, the fire-out; p42 on BLOCK_STRIKE_V4 with CONTEST_V2, the hit; p43 on BLOCK_STRIKE_V5, the load
 * on his shoulders), on the contest `C` (default CONTEST_V1).
 */
const hold = (effort: number, hands: 'under' | 'over', profile?: BlockProfile, K: BlockStrike = BLOCK_STRIKE_V2, C: BlockContest = CONTEST_V1): BlockMan => ({ effort, intent: 'hold', hands, profile: contested(profile, K, C), leanIn: LEAN_IN_V2 });
const drive = (effort: number, hands: 'under' | 'over', profile?: BlockProfile, K: BlockStrike = BLOCK_STRIKE_V2, C: BlockContest = CONTEST_V1): BlockMan => ({ effort, intent: 'drive', hands, profile: contested(profile, K, C), leanIn: LEAN_IN_V2 });
/**
 * A BL man set before the snap (p40): on LEAN_IN_V4 (LEAN_IN_V2 with its two-point set and three-point stances), set in
 * `stance` from the reset, his block from the snap at `snapS`; p43: his eyes on his man (GAZE_V1); p44: on LEAN_IN_V5
 * (a three-point's down hand reaching the turf in front of his knee), and a man in the two-point on LEAN_IN_V6 (V5 with
 * the two-point set on its own feet).
 */
const setIn = (m: BlockMan, kind: 'two-point' | 'three-point', side: 'offense' | 'defense', snapS: number): BlockMan => ({ ...m, profile: withGaze(m.profile ?? BLOCK_V1, GAZE_V1), leanIn: kind === 'two-point' ? LEAN_IN_V6 : LEAN_IN_V5, stance: { kind, side }, fromS: snapS });
/**
 * Plan 16 (p47): a man set in his stance who steps up into a man running at him: BLOCK_STRIKE_V5 with its fire-out at
 * 0.7 m/s (a short step and the punch, not the line's 2 m/s charge out of his stance).
 */
export const BLOCK_STRIKE_STEP_UP: BlockStrike = { ...BLOCK_STRIKE_V5, id: 'strike-v5-step-up', fire: { ...BLOCK_STRIKE_V5.fire!, mps: 0.7 } };
/** Plan 16 (p47): a BL man running in (RUN_IN_V1) from `fromS`, on the lean-in V6, his eyes on his man. */
const runningIn = (m: BlockMan, fromS: number): BlockMan => ({ ...m, profile: withGaze(withRunIn(m.profile ?? BLOCK_V1, RUN_IN_V1), GAZE_V1), leanIn: LEAN_IN_V6, fromS });

/** Plan 16 (p55): SPACE_V1 with the blocker's slide held to 0.4 m/s (a late slide: the rusher gets half a man outside him). */
export const LATE_SLIDE: BlockSpace = { ...SPACE_V1, id: 'space-late-slide', slide: { ...SPACE_V1.slide, maxMps: 0.4 } };
/** Plan 16 (p55): LATE_SLIDE, but the blocker reads a rip: once his man has begun one, his slide up to SPACE_V1's (2 m/s). */
export const LATE_READS_RIP: BlockSpace = { ...LATE_SLIDE, id: 'space-late-reads-rip', slide: { ...LATE_SLIDE.slide, recoverMps: SPACE_V1.slide.maxMps } };
/** Plan 16 (p57): LATE_SLIDE at the film's pace (SPACE_V2: the edge a man off, the run on through the point at 6 m/s, the block over once he is past). */
export const LATE_SLIDE_V2: BlockSpace = { ...SPACE_V2, id: 'space-v2-late-slide', slide: { ...SPACE_V2.slide, maxMps: 0.4 } };
/** Plan 16 (p57): LATE_READS_RIP at the film's pace (on SPACE_V2). */
export const LATE_READS_RIP_V2: BlockSpace = { ...LATE_SLIDE_V2, id: 'space-v2-late-reads-rip', slide: { ...LATE_SLIDE_V2.slide, recoverMps: SPACE_V2.slide.maxMps } };
/** Plan 16 (p59): LATE_READS_RIP_V2 held to the ball (BALL_OUT_V1: once it is out both men ease off and stand). */
export const LATE_READS_RIP_OUT: BlockSpace = { ...LATE_READS_RIP_V2, id: 'space-v2-late-reads-rip-out', ballOut: BALL_OUT_V1 };
/** Plan 16 (p57): LATE_SLIDE_V2 with the blocker beaten turning and riding the rusher (`BlockSpace.beaten`, RIDE_V1). */
export const LATE_SLIDE_RIDE: BlockSpace = { ...LATE_SLIDE_V2, id: 'space-v2-late-slide-ride', beaten: RIDE_V1 };
/** Plan 16 (p58): SPACE_V2 with the blocker's slide held to 1 m/s (half SPACE_V2's) and the beaten man's ride (RIDE_V1): quick enough to stop BL-F15's rip (A back in front of B as it would drive), not a club and run. */
export const MID_SLIDE_RIDE: BlockSpace = { ...SPACE_V2, id: 'space-v2-mid-slide-ride', slide: { ...SPACE_V2.slide, maxMps: 1 }, beaten: RIDE_V1 };
/**
 * Plan 16 (p59): the edge rep from wide (`1v1s` 014): SPACE_V2 with the rusher's charge at the blocker's outside shoulder
 * (CHARGE_V1) and the blocker's kick slide toward the point (SET_V1).
 */
export const EDGE_SET: BlockSpace = { ...SPACE_V2, id: 'space-v2-edge-set', charge: CHARGE_V1, set: SET_V1 };
/**
 * Plan 16 (p59): CONTEST_V2 for a rusher who charges into his man (`SpaceCharge`): knocked back read from 3 m/s2 to 12 (V2's
 * 0.5 to 2.5). His own braking into his man (up to 8 m/s2, `meet`) read as a knock stood him fully up as the arms met
 * him: his push cut, he gave his ground back and his own legs fell back under him.
 */
export const CONTEST_V2_CHARGE: BlockContest = { ...CONTEST_V2, id: 'contest-v2-charge', stood: { ...CONTEST_V2.stood, knockMps2: [3, 12] } };
/** Plan 16 (p59): BLOCK_STRIKE_V5 without its fire-out (a man whose space moves him from the snap: the set, the charge). */
export const BLOCK_STRIKE_V5_SPACE: BlockStrike = { ...BLOCK_STRIKE_V5, id: 'strike-v5-space', fire: undefined };
/** Plan 16 (p59): the edge rep held to the ball (`1v1s` 014): EDGE_SET with the ball out ending it (BALL_OUT_V1). */
export const EDGE_HELD: BlockSpace = { ...EDGE_SET, id: 'space-v2-edge-held', ballOut: BALL_OUT_V1 };
/**
 * Plan 16 (p60): EDGE_HELD with the kick slide's own steps (KICK_V1: 0.5 m steps, none quicker than 0.2 s) and the
 * charge's corner at arm's length in front of the blocker (CHARGE_V2).
 */
export const EDGE_KICK: BlockSpace = { ...EDGE_HELD, id: 'space-v2-edge-kick', charge: CHARGE_V2, set: { ...SET_V1, kick: KICK_V1 } };
/**
 * Plan 16 (p60): LATE_SLIDE_RIDE from the wide start: the rusher's charge with a move (CHARGE_MOVE_V1) and the blocker's
 * kick slide's steps (SET_V1 with KICK_V1), his slide late (0.4 m/s), so the rusher arrives a man outside him; beaten, the
 * blocker's hand for the rusher's hip (RIDE_V2).
 */
export const LATE_KICK_RIDE: BlockSpace = { ...LATE_SLIDE_RIDE, id: 'space-v2-late-kick-ride', charge: CHARGE_MOVE_V1, set: { ...SET_V1, kick: KICK_V1 }, beaten: RIDE_V2 };
/**
 * Plan 16 (p60): MID_SLIDE_RIDE from the wide start, as LATE_KICK_RIDE (the move's charge, the kick slide's steps, the ride
 * for the hip), the blocker's slide at up to 1 m/s (in time for a rip, not for a club and run).
 */
export const MID_KICK_RIDE: BlockSpace = { ...MID_SLIDE_RIDE, id: 'space-v2-mid-kick-ride', charge: CHARGE_MOVE_V1, set: { ...SET_V1, kick: KICK_V1 }, beaten: RIDE_V2 };

/**
 * Plan 16 (p49): the set the newer scenes run (BL-F9-threePoint, BL-F10-twoPointVsThree, BL-F11-runIn: every flag of p44 to
 * p48), and the older scenes as each is turned onto it: the palm seated, aimed through, judged at the stance, followed
 * through; the inside lane, its leverage and its tie, called on the strike; the winner low, the outside palms on the
 * shoulder tops (from p54 on the outside of his upper arms, `outsideOnArm`; the band still raised for the tops), the
 * beaten man's arms giving and kept on, the knock-back ended, the held palms sliding; the folded arms a frame, the hit
 * held only while the palms push, the strike from the load's gap; the upper arm in the self-clearance.
 */
export const NEWER_SET = {
  seat: true,
  aimThrough: true,
  stanceCone: true,
  followThrough: true,
  lanes: true,
  insideLeverage: true,
  stayLow: true,
  shoulderTops: true,
  outsideOnArm: true,
  foldKeeps: true,
  armsGive: true,
  laneTie: true,
  burstTaper: true,
  lowUnheld: true,
  palmSlide: true,
  laneOnStrike: true,
  frame: true,
  heldByPush: true,
  strikeAtLoadGap: true,
  upperArm: true,
} as const satisfies Partial<BlockSceneOpts>;

/** Plan 16 (p61): EDGE_KICK (the kick slide, the ball out's ease) with the bull rush (BULL_V1) and the rep's driven result (DRIVEN_V1). */
export const BULL_SPACE: BlockSpace = { ...EDGE_KICK, id: 'space-v2-edge-kick-bull', driven: DRIVEN_V1, bull: BULL_V1 };

/**
 * Plan 16 (p61): the bull rush (bull-rush film: from 1.5-3 m, head-up or a little shaded, the rusher runs at the blocker's
 * chest, lands hands and helmet inside together and walks him back 1.3-2 m/s into the quarterback about 2 s after
 * contact). A in the two-point holds at 0.5 (BL-F15-rip's A), B stand-up 2.5 m in front of him and 0.3 m outside asked
 * for the bull at effort 1, the snap at 3.3 s, the point 5 m behind A; the ball out 5 s after the snap, late (the drive
 * to the point decides first).
 */
export const BL_F18_BULL_RUSH: BlockSceneOpts = {
  id: 'BL-F18-bullRush',
  title: "Bull rush to the point (bull-rush film): A in the two-point holds at 0.5, B stand-up 2.5 m in front and 0.3 m outside bulls at 1, the snap at 3.3 s, the point 5 m behind A; B lands hands inside and drives A back onto the point (BULL_SPACE), 9 s",
  A: setIn(hold(0.5, 'under', undefined, BLOCK_STRIKE_V5_SPACE, CONTEST_V1), 'two-point', 'offense', 3.3),
  B: { ...setIn(drive(1, 'over', undefined, BLOCK_STRIKE_V5_SPACE, CONTEST_V2_CHARGE), 'two-point', 'defense', 3.3), bull: true },
  sepM: 2.5,
  offsetX: 0.3,
  durationS: 9,
  ...NEWER_SET,
  toeOut: true,
  handFight: HANDS_V14,
  point: { x: 0, behindM: 5, space: BULL_SPACE, roomM: 4, ballOutS: 5 },
};

/**
 * The BL scenes (A's hands under, B's over, in every one; every man on the contest, `contested`, striking with
 * BLOCK_STRIKE_V2 (before p40 V1), on the low lean-in LEAN_IN_V2, his feet behind his hips; the two set before the snap,
 * F9 and F10, on BLOCK_STRIKE_V5 and CONTEST_V2 from p43, the load on his shoulders, from p44 the landing palm seated
 * on his chest (`seat`), from p45 the palms aimed through their point on his chest (`aimThrough`), the arm line
 * judged against a pitched chest as at the stance (`stanceCone`), the follow-through (`followThrough`) and the inside
 * lane won by who gets there (`lanes`, in place of A's under and B's over hands) and its leverage (`insideLeverage`), from p46
 * the winner driving from under once his hit is through (`stayLow`) and the outside palms on the tops of the shoulders
 * (`shoulderTops`), the beaten man's arms giving and kept on (`foldKeeps`, `armsGive`)
 * and the lane's call with a tie (`laneTie`), the knock-back ended (`burstTaper`, `lowUnheld`), from p47 the held palms sliding on to
 * their aim (`palmSlide`), from p48 the lane called only once a strike is thrown (`laneOnStrike`), from p49 the folded arms against
 * his man a frame (`frame`), the hit held only while the palms push (`heldByPush`) and the strike from the load's gap
 * (`strikeAtLoadGap`) and, set, their plants toed out (`toeOut`): `NEWER_SET` but the toe-out, from p49 on BL-F1-even, BL-F2-walkIn, BL-F5-offCentre (so BL-F6), BL-F7-hard and BL-F8-hardNoHinge too; from p54 the outside
 * palms on the outside of the inside man's upper arms (`outsideOnArm`), in BL-F13 from p56 (until then on the tops: on
 * his arms the rusher's first re-punch overpowered the blocker, who fell at 5.7 s), there with the overpowered clause
 * read against what each man would push and hold with set (`overSet`); from p44
 * every scene with the upper arm in the arms' self-clearance and a held push kept over his own body (`upperArm`); p42 on BLOCK_STRIKE_V4, the hit
 * taken by the hands; before p42 on BLOCK_STRIKE_V3 and CONTEST_V1). Before p39 on the tall lean-in LEAN_IN_V1, before p38 on the athletic stance ATHLETIC_V2 with flat feet, before p37 on BASE_V2 (`based`) with no athletic stance.
 */
export const BL_SCENES: BlockSceneOpts[] = [
  { id: 'BL-F1-even', title: 'Even match, standing: both hold at effort 0.5 from 1.1 m apart, 9 s', A: hold(0.5, 'under'), B: hold(0.5, 'over'), durationS: 9, ...NEWER_SET },
  { id: 'BL-F2-walkIn', title: 'Even match, A walks in at 1.5 m/s from 3 m onto B, who sets at 1 s; both hold at effort 0.5, 9 s', A: { ...hold(0.5, 'under'), walkInMps: 1.5 }, B: { ...hold(0.5, 'over'), fromS: 1 }, sepM: 3, durationS: 9, ...NEWER_SET },
  { id: 'BL-F3-blockerDrives', title: 'Blocker stronger: A drives at effort 1, B holds at effort 0.4, 9 s', A: drive(1, 'under'), B: hold(0.4, 'over'), durationS: 9, upperArm: true },
  { id: 'BL-F4-defenderStronger', title: 'Defender stronger: B drives at effort 1, A drives at effort 0.4, 9 s', A: drive(0.4, 'under'), B: drive(1, 'over'), durationS: 9, upperArm: true },
  { id: 'BL-F5-offCentre', title: 'Off centre by half a man: B 0.25 m to the side, both hold at effort 0.5, 9 s', A: hold(0.5, 'under'), B: hold(0.5, 'over'), offsetX: 0.25, durationS: 9, ...NEWER_SET },
  { id: 'BL-F7-hard', title: 'Harder: both drive at effort 1 asking 1.4 m/s, 9 s (the stance holds it)', A: drive(1, 'under', BLOCK_V1_HARD), B: drive(1, 'over', BLOCK_V1_HARD), durationS: 9, ...NEWER_SET },
  { id: 'BL-F8-hardNoHinge', title: 'Harder without the hip hinge: both drive at effort 1 asking 1.4 m/s, 9 s (the push at shoulder height tips them)', A: drive(1, 'under', BLOCK_V1_HARD_NO_HINGE), B: drive(1, 'over', BLOCK_V1_HARD_NO_HINGE), durationS: 9, ...NEWER_SET },
  {
    id: 'BL-F9-threePoint',
    title: 'Three-point against three-point: A on offense, B on defense, set from the reset 2 m apart, the snap at 3.3 s (about 1 s set), both firing out at it; A drives, B holds, both at effort 0.5, 8 s',
    A: setIn(drive(0.5, 'under', undefined, BLOCK_STRIKE_V5, CONTEST_V2), 'three-point', 'offense', 3.3),
    B: setIn(hold(0.5, 'over', undefined, BLOCK_STRIKE_V5, CONTEST_V2), 'three-point', 'defense', 3.3),
    sepM: 2,
    durationS: 8,
    ...NEWER_SET,
    toeOut: true,
  },
  {
    id: 'BL-F10-twoPointVsThree',
    title: 'Two-point set against a three-point defender: A in the two-point set, B in the three-point defense, 2 m apart, the snap at 3.3 s, both firing out at it; A drives, B holds, both at effort 0.5, 8 s',
    A: setIn(drive(0.5, 'under', undefined, BLOCK_STRIKE_V5, CONTEST_V2), 'two-point', 'offense', 3.3),
    B: setIn(hold(0.5, 'over', undefined, BLOCK_STRIKE_V5, CONTEST_V2), 'three-point', 'defense', 3.3),
    sepM: 2,
    durationS: 8,
    ...NEWER_SET,
    toeOut: true,
  },
  {
    id: 'BL-F11-runIn',
    title: 'Run-in: A starts 8 m from B at 1.5 s and runs in at up to 3 m/s; B, set in the two-point from the reset, steps up into him at the snap (3.3 s); A drives, B holds, both at effort 0.5, 8 s',
    A: runningIn(drive(0.5, 'under', undefined, BLOCK_STRIKE_V5, withLegsHold(CONTEST_V2)), 1.5),
    B: setIn(hold(0.5, 'over', undefined, BLOCK_STRIKE_STEP_UP, withLegsHold(CONTEST_V2)), 'two-point', 'defense', 3.3),
    sepM: 8,
    durationS: 8,
    ...NEWER_SET,
    toeOut: true,
  },
  {
    id: 'BL-F12-passRush',
    title: "Pass rush with the hand fight: A in the two-point set, B in the three-point defense, 2 m apart, the snap at 3.3 s; A holds at effort 0.5, B rushes at 0.55 and swipes at A's arms (his right at A's left at 4.25 s, his left at A's right at 5.55 s), A re-fitting each knocked hand (p51: each swipe a wound-up chop with the body in it); 8 s",
    A: setIn(hold(0.5, 'under', undefined, BLOCK_STRIKE_V5, CONTEST_V2), 'two-point', 'offense', 3.3),
    B: { ...setIn(drive(0.55, 'over', undefined, BLOCK_STRIKE_V5, CONTEST_V2), 'three-point', 'defense', 3.3), swipes: [{ atS: 4.25, hand: 'right' }, { atS: 5.55, hand: 'left' }] },
    sepM: 2,
    durationS: 8,
    ...NEWER_SET,
    toeOut: true,
    handFight: HANDS_V5,
  },
  {
    id: 'BL-F13-rePunch',
    title: "Re-punch with sides: the pass-rush set (A in the two-point set holds at effort 0.5, B in the three-point defense rushes at 0.6, 2 m apart, the snap at 3.3 s; 10 s), A's hands inside on B's chest holding him; B (defense) re-punches his right at 5.0 s through A's left arm onto his chest, breaking that hold, and the strike stands A up, breaks his other hold and drives him back; A (offense) re-punches his right at 5.7 s and his left at 6.3 s inside B's arms onto his chest, both holds back, and B stops; again, B's left at 7.2 s, A's left at 7.9 s and right at 8.5 s (p53; p56 the outside palms on his arms)",
    A: { ...setIn(hold(0.5, 'under', undefined, BLOCK_STRIKE_V5, CONTEST_V2), 'two-point', 'offense', 3.3), rePunches: [{ atS: 5.7, hand: 'right' }, { atS: 6.3, hand: 'left' }, { atS: 7.9, hand: 'left' }, { atS: 8.5, hand: 'right' }] },
    B: { ...setIn(drive(0.6, 'over', undefined, BLOCK_STRIKE_V5, CONTEST_V2), 'three-point', 'defense', 3.3), rePunches: [{ atS: 5.0, hand: 'right' }, { atS: 7.2, hand: 'left' }] },
    sepM: 2,
    durationS: 10,
    ...NEWER_SET,
    toeOut: true,
    handFight: HANDS_V7,
    // (p56: the overpowered clause against what he would push and hold with set: on his arms, read as he is, the blocker
    // fell at 5.7 s, the strike's knock-back standing him up being enough; p54-p55 on the tops of his shoulders)
    overSet: true,
  },
  {
    id: 'BL-F14-edgeRush',
    title: "Edge rush from wide, the blocker wins, as filmed (1v1s 014): A in the two-point holds at 0.5, B stand-up 2.2 m outside him and 1.6 m apart rushes at 0.5, the snap at 3.3 s, the point 6.4 m behind A (EDGE_KICK); B charges on a diagonal at A's outside shoulder at up to 4 m/s while A kick-slides back, outside foot first, three steps of 0.3-0.5 m 0.2 s apart on a base of 0.8-1.0 m (0.55 m of depth, the film's 1.5-2 given for the steps' look); A's outside (left) hand lands first at 4.03 s, his right 0.4 s later; B is pitched 41-47 deg onto A's straight arms and held there, A giving 0.35 m and then little; the ball is out at 7.9 s (4.6 s after the snap), the blocker's rep: both ease off and come upright; nobody falls (p60; p59 A's slide a lunge, each foot's first step 1.2-1.35 m, 1.7 m back; p55 B in the three-point shuffled at the edge from 0.35 m outside, no hand moving)",
    A: setIn(hold(0.5, 'under', undefined, BLOCK_STRIKE_V5_SPACE, CONTEST_V1), 'two-point', 'offense', 3.3),
    B: setIn(drive(0.5, 'over', undefined, BLOCK_STRIKE_V5_SPACE, CONTEST_V2_CHARGE), 'two-point', 'defense', 3.3),
    sepM: 1.6,
    offsetX: 2.2,
    durationS: 9.5,
    ...NEWER_SET,
    toeOut: true,
    handFight: HANDS_V7,
    // (the ball out 4.6 s after the snap, as in 1v1s 014; the scene ends 1.6 s after, both men standing)
    point: { x: 0, behindM: 6.4, space: EDGE_KICK, ballOutS: 4.6 },
  },
  {
    id: 'BL-F15-rip',
    title: "Rip, the blocker late, from wide at the film's pace (pass-rush film, the club and the rip): A in the two-point holds at 0.5, B stand-up 2.2 m outside him and 1.6 m apart rushes at 0.6, the snap at 3.3 s, the point 6.4 m behind A (LATE_KICK_RIDE); B charges on a diagonal 46 deg off A's line at up to 4 m/s for a man outside A while A kick-slides back late (0.4 m/s), steps of 0.45-0.6 m on a base of 0.75-0.9 m; the hands meet at 4.03 s (0.73 s after the snap); as his left loads for the rip B dips (HANDS_V13's dip: his trunk from 22 to 44 deg and his hips 10 cm down, his inside shoulder 0.26 m lower) and clubs A's left arm at 4.43 s; then his left arm drives at 4.47 s, up through A's left armpit, lifting the arm at 4.53 s, his palm over A's shoulder 0.18 s after the drive and his inside shoulder 0.18 m from A's as he goes by; from the drive's end his left arm is swept forward over his shoulder and down to his side in 0.4 s (HANDS_V14's way down); he runs the corner at 5 m/s and is past at 4.75 s at 4.1 m/s, 0.32 s after the club; A beaten turns and chases him, his left hand on B's hip for 0.2 s (RIDE_V2), then trails and loses touch; B runs on at up to 5.8 m/s over the point (5.67 s) and on, braking; nobody falls (p61; p60 the arm's way down a straight line through his shoulder, the elbow swung round in a frame; p58 from 0.35 m outside, the hands met 0.45 s after the snap, the club at 4.15 s, past 4.48 s, the point 5.52 s; p57 the club 21 cm out, past 4.65 s, the point 5.79 s 0.6 m wide of it; p55 at 4.6 s, past 6.2 s, the point 8.05 s)",
    A: setIn(hold(0.5, 'under', undefined, BLOCK_STRIKE_V5_SPACE, CONTEST_V1), 'two-point', 'offense', 3.3),
    B: { ...setIn(drive(0.6, 'over', undefined, BLOCK_STRIKE_V5_SPACE, CONTEST_V2_CHARGE), 'two-point', 'defense', 3.3), rips: [{ atS: 4.0, hand: 'left' }] },
    sepM: 1.6,
    offsetX: 2.2,
    durationS: 10,
    ...NEWER_SET,
    toeOut: true,
    // (p61: HANDS_V14, the rip arm's way down; p60: HANDS_V13, the dip before the rip arm and the corner run at 5 m/s; p58: HANDS_V10, the chop a club wound up wide and knocking A aside; p57, at
    // the film's pace: HANDS_V9's quick club and free corner, SPACE_V2's edge a man off and run on through the point, the rip
    // at 4.0 s, 0.23 s after the palms first land; p55: HANDS_V8 and LATE_SLIDE, the rip at 4.6 s)
    handFight: HANDS_V14,
    // (the area 8 m past the point: he arrives at 6 m/s and runs on through it braking)
    point: { x: 0, behindM: 6.4, space: LATE_KICK_RIDE, roomM: 8 },
  },
  {
    id: 'BL-F16-ripStopped',
    title: "Rip, stopped, at the film's pace: BL-F15's rip against a blocker who reads it (LATE_READS_RIP_V2: A's slide late, 0.4 m/s, until B begins the rip, then up to 2 m/s; 8 s); at 4.0 s B clubs A's left arm and dips to rip, but A slides back across him as he loads and the rip is driven into nothing under A's arm and given up (4.62 s); A stays in front of him, and his hands come back onto B inside one at a time (HANDS_V11): his knocked left on B's chest at 4.90 s, washing B's right arm out, his right on and pushing at 5.35; the ball out at 6.7 s (3.4 s after the snap), the blocker's rep: both ease off and stand by 7.8 s (p59 the throw clock; p58; p57 his hands stayed wide around B; p55 at 4.6 s, given up undriven)",
    A: setIn(hold(0.5, 'under', undefined, BLOCK_STRIKE_V5, CONTEST_V2), 'two-point', 'offense', 3.3),
    B: { ...setIn(drive(0.6, 'over', undefined, BLOCK_STRIKE_V5, CONTEST_V2), 'three-point', 'defense', 3.3), rips: [{ atS: 4.0, hand: 'left' }] },
    sepM: 2,
    offsetX: 0.35,
    durationS: 8,
    ...NEWER_SET,
    toeOut: true,
    // (p58: HANDS_V11, A's hands back onto B inside one at a time once the rip is stopped; p57: BL-F15's rusher at the
    // film's pace against LATE_READS_RIP on SPACE_V2; p55: HANDS_V8, the rip at 4.6 s)
    handFight: HANDS_V11,
    // (p59: the ball out 3.4 s after the snap, the film's latest; the scene ends 1.3 s after, both men standing)
    point: { x: 0, behindM: 6.4, space: LATE_READS_RIP_OUT, ballOutS: 3.4 },
  },
  {
    id: 'BL-F17-clubWin',
    title: "Club and run, the club wins alone, from wide at the film's pace (pass-rush film, the club): BL-F15-rip's start and charge (A in the two-point holds at 0.5, B stand-up 2.2 m outside him and 1.6 m apart rushes at 0.6, the snap at 3.3 s, the point 6.4 m behind A) against a quicker kick slide (MID_KICK_RIDE: A slides at up to 1 m/s, steps of 0.45-0.55 m on a base of 0.8-0.95 m); B charges on a diagonal 45 deg off A's line at up to 4 m/s for a man outside him, the hands meet at 4.01 s (0.71 s after the snap); B winds his right up wide and clubs A's left arm at 4.40 s, his left shoulder dipped, and runs the corner off it at 5 m/s with no rip (RipRequest.clubRun, HANDS_V12): past at 4.81 s (0.41 s after the club) at 4.3 m/s, 5.5 m/s 0.8 s after the club, at the point at 5.69 s; A knocked aside, beaten, turns and chases, his left hand on B's hip for 0.23 s (RIDE_V2), then trails; nobody falls (p60; p58 from 0.35 m outside, the hands met 0.45 s after the snap, the club at 4.15 s, past at 4.87 s at 2.7-2.8 m/s, the point 5.83 s)",
    A: setIn(hold(0.5, 'under', undefined, BLOCK_STRIKE_V5_SPACE, CONTEST_V1), 'two-point', 'offense', 3.3),
    B: { ...setIn(drive(0.6, 'over', undefined, BLOCK_STRIKE_V5_SPACE, CONTEST_V2_CHARGE), 'two-point', 'defense', 3.3), rips: [{ atS: 4.0, hand: 'left', clubRun: true }] },
    sepM: 1.6,
    offsetX: 2.2,
    durationS: 10,
    ...NEWER_SET,
    toeOut: true,
    handFight: HANDS_V12,
    point: { x: 0, behindM: 6.4, space: MID_KICK_RIDE, roomM: 8 },
  },
  BL_F18_BULL_RUSH,
];

/** The BL family: the scenes, and the off-centre one mirrored (BL-F6). */
export const blockingFixtures = (base?: FixtureDef): FixtureDef[] => {
  const defs = BL_SCENES.map((o) => blockScene(o, base));
  const off = defs.find((d) => d.id === 'BL-F5-offCentre')!;
  return [...defs.slice(0, 5), { ...mirrorZ(off), id: 'BL-F6-offCentreMirror', title: 'Off centre by half a man, mirrored (B 0.25 m to the side), both hold at effort 0.5, 9 s' }, ...defs.slice(5)];
};
