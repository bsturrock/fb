// Simulation: fixed time, players, events, reset and fixture lifecycle. One physical-state authority (Rapier via
// PhysicsWorld); controllers only read snapshots and emit intents; motors apply bounded forces once per substep.
import type {
  BalanceState, BodySnapshot, ControlMode, PlayerContactObs, PlayerId, PlayerIntent, Representation, SegmentId, SimEvent, Snapshot, ContactRec,
} from './contracts';
import type { Controller } from './controllers/base';
import { makeController } from './controllers/index';
import type { FixtureDef, PlayerSetup } from './fixture';
import { cullGeom, FLOOR_HALF_M, geomNear, initPhysics, isSupportedLeg, PhysicsWorld, RAPIER, segmentDistanceSq, solvedImpulses, type MassReport, type ProxyBody } from './physics';
import {
  ARM_G2, BALANCE_G3, DEFAULT_POSE_PROFILE, SUPPORT_LEGACY, hipLocal, sideSignX, torsoHalf, validateMotorBraking, withJointRange, type ArmProfile, type BalanceProfile, type BodyProfile, type MotorProfile, type RagdollProfile,
  type SupportProfile, type SuspensionSupport,
} from './profiles';
import {
  clipHeightModel, composeTarget, newSuspensionRuntime, runHeight, stanceFloorM, type ClipHeightModel, type RunHeight,
  type HeightCalibration, type SuspensionRuntime,
} from './support';
import { advanceGait, armShapes, type GaitState, type PhysicalPose, type PoseClearance, type PoseMemory, type ProxyPoseInput } from './pose';
import { newCarrierBrace, stepBrace, type BraceBody, type BraceSelf, type CarrierBraceState } from './brace';
import { advanceIdle, advanceLoco, IDLE_POSE_RECORD, idlePhase, idleTarget, newLocoState, sampleIdle, type LocoState } from './locomotion';
import { type SimDebug } from './debug';
import { clipJoin, newFootPlan, type FootPlan, type FootPlanInput } from './footwork';
import { heldOff } from './foot-compose';
import { footUnder, legsBound, standsNowhere } from './contact-steps';
import {
  applyEnvelope, applyHipApproaches, auditEnvelope, bulkOf, easeLimpFeet, limitGradients, poseOfRb, ratchetHipStops, ratchetKneeStops, releaseSelfLegs, SEGMENTS, SELF_ARM_KEY, SELF_LEG_KEY, SELF_TRUNK_KEY, selfLegNear, selfLegPair,
  selfLegPairs, type CandidateEdit, type CandidateReport, type ExternalShape, type Ragdoll, type RagdollCollider, type TransferAudit,
} from './ragdoll';
import {
  envelopeStep, measureLean, projectedLean,
} from './balance';
import { ArmSystem, type ArmHost, type ArmHostPlayer, type WrapStatus } from './arms';
import { FallResponse, type ArmTask, type BraceState, type FallEpisode } from './fall-response';
import {
  advanceRunPlayback, followClipWeight, joinPhase, newRunPlayback, retargetSample, validateRunClipProfile, type RunPlayback,
} from './run-clip';
import { RuleObserver, type EndingKind, type RuleEnding, type RuleTraceRow } from './rules';
import type { ArmSide } from './contracts';
import { type Pose, type Vec3, v3, vc, rad, qFromYaw, isFiniteVec, round, rv, horiz, len, type Quat, add, addScaled, cross, norm, qFromAxisAngle, qMul, qRot, sub, forwardOf, dot, clamp, UP, deg, scale, toWorld, clampLen, neg, qInvRot, levelForwardOf } from './vec';
import { fixtureExport, limitReportOf, recordTrace, summaryOf } from './sim-evidence';
import { auditPlayback } from './transition-audit';
import type { AuditPrev, TransitionDelta } from './transition-audit';
import { observeRules } from './rule-wiring';
import { applySupport, prepDropM, supportTargets, updateProbes } from './support-runtime';
import { advanceHinge, legOmega, legRotation, type HingeState } from './hinge';
import { advanceBlockState, advanceHands, blockSide, decideLane, inFrame, nextHold, nextSpace, ripFree, spaceFacts, spaceFront, squareInFront, type BlockRequest, type HandRip, type BlockSpace, type BlockState, type SpaceFacts, type SpaceState, type HandRePunch, type HandClub, type HandSides, type HandState, type LaneTouch } from './controllers/block';
import { bornHeld, convertPlayers, releaseBornPairs, separateBornPairs, takedownHold } from './conversion';
import { observeContacts } from './contact-observation';
import type { Part } from './free-ground';
import { carrySideOf, disablePhysicalLegs, footInputOf, legMeets, legPointMove, observePhysicalLegs, poseClearanceOf, publishedLimbs, sampledLimbsOf, updatePoses, type LegLedger, type PhysicalLegs } from './pose-runtime';
import { EMPTY_APPLIED, applyMotors } from './motor-step';
export type { AuditLeg, TransitionDelta } from './transition-audit';

/**
 * Trial labels. Referee endings (rule observer) are distinct from non-success stops: duration (timeout), the
 * practice safety edge, numerical failure, an invalid (rejected) runner handoff, and an invalid transfer (a switched
 * player whose momentum/energy transfer audit failed: its physical evidence is invalid, so no referee completion).
 */
export type TrialResult = 'running' | 'duration' | 'practiceOutOfBounds' | 'numericalFailure' | 'invalidHandoff' | 'invalidTransfer' | EndingKind;

/**
 * Why a trial stopped (exported as `stop`). `result` keeps its labels, which fold conditions in (an out-of-bounds or
 * duration stop after a failed transfer is `invalidTransfer`; a duration stop with the rule observer disabled by a
 * rejected runner handoff is `invalidHandoff`); `reason` is the stop itself and `flags` the conditions folded in.
 */
export interface StopRecord {
  reason: 'ruleEnding' | 'practiceOutOfBounds' | 'duration' | 'numericalFailure';
  result: TrialResult;
  tick: number;
  t: number;
  /** The ending kind for a rule ending. */
  ending?: string;
  /** The player whose COM left the area, or whose state went non-finite. */
  playerId?: PlayerId;
  flags: { invalidTransfer: boolean; invalidHandoff: boolean };
}

export interface AppliedRecord {
  requestedVelocity: Vec3;
  drive: Vec3;
  driveCap: number;
  driveSaturated: boolean;
  /** Yaw torque requested by the capped yaw motor (before the combined support ceiling). */
  yawTorque: number;
  yawCap: number;
  yawError: number;
  /** Gate 3: balance torque requested (uncapped), after the balance cap, and the actually applied support torque. */
  balanceRequested: Vec3;
  balanceCapped: Vec3;
  balanceCap: number;
  balanceSaturated: boolean;
  /** Applied support torque (yaw + balance after the combined ceiling) and the ceiling scale. */
  supportTorque: Vec3;
  supportScale: number;
  /** Drive reduction from lean. */
  leanScale: number;
}

/** Per-player Gate 3 runtime balance state. */
export interface BalanceRuntime {
  theta: number;
  axis: Vec3;
  outwardRate: number;
  projected: number;
  counter: number;
  /** Rate-limited desired body up (posture request). */
  desiredUp: Vec3;
  /** Loss queued for the next controlled boundary. */
  pendingLoss: boolean;
  lossT: number | null;
  /** COM-to-support-hemisphere-centre distance (m), from the engine COM and the support shape (posture gravity hold). */
  leverM: number;
}

export interface PlayerRuntime {
  id: PlayerId;
  setup: PlayerSetup;
  /** Plan 08: the ramped walking request and the controller's request it advances toward (see rampWalkRequest). */
  walkRequest?: Vec3;
  walkWant?: Vec3;
  /**
   * Plan 13e: the idle cycle's hips sway this substep (world, horizontal, m/s), added to the drive's request only: the
   * referee, the braking stance and the clip playback read the controller's request.
   */
  sway?: Vec3;
  /**
   * Plan 13e: the body's intended sway displacement (world, horizontal, m): the sway request integrated while it plays,
   * unwound at IDLE_SWAY_UNWIND_MPS once it stops. The foot planner's home is taken without it, so the sway is not read
   * as creep (the feet stay; the legs follow the body).
   */
  swayM?: Vec3;
  body: BodyProfile;
  motor: MotorProfile;
  proxy: ProxyBody;
  mass: MassReport;
  controller: Controller;
  intent: PlayerIntent;
  grounded: boolean;
  supportPoint: Vec3 | null;
  controlMode: ControlMode;
  representation: Representation;
  applied: AppliedRecord;
  balance: BalanceRuntime;
  /** Gate 4: active ragdoll (null while the proxy is the representation). */
  rag: Ragdoll | null;
  /** Sim-owned physical pose after the last solve (presentation, candidate source, rule queries). */
  pose: PhysicalPose | null;
  gait: GaitState;
  /** Plan 08: locomotion mode and composition weights (pose and bounded height request only; reset with the player). */
  loco: LocoState | null;
  /** Plan 06: run-clip playback (phase, weight) when the fixture has a run-clip profile; reset with the player. */
  run: RunPlayback | null;
  /**
   * Contact motion M2 (`FixtureDef.brace`): the ball carrier's brace decision and weight, set at the intent composition
   * point each substep (advanceBrace). Absent for every other player and without the profile.
   */
  brace?: CarrierBraceState;
  /**
   * Contact motion polish 1.1 (`WrapProfile.strike`): the hip hinge of a striking tackler, from his posture request
   * (advanceHinge, hinge.ts). Absent while he has none, for every other player and without the profile.
   */
  hinge?: HingeState;
  /**
   * Plan 16: a blocking player's engaged state (controllers/block.ts `BlockState`), kept each substep from his block
   * request (`PlayerIntent.block`) and what holds between him and his man (advanceBlock). Absent while he is not blocking.
   */
  block?: BlockState;
  /**
   * Plan 16 (p55, `BlockSpace`): his space state as it last was (`BlockState.space`), kept when his block state is not (a
   * fall, a block over): the rep's result for the summary. Absent: he never had one.
   */
  spaceRep?: SpaceState;
  /**
   * Contact motion polish 1.2, the ride-down's come-down (`WrapRideDown`): since when (s) the riding tackler has had no
   * foot to stand on, no contact with the carrier and no hold of him, the carrier off his support (`rideUnsupported`).
   * Absent otherwise.
   */
  rideLooseT?: number;
  /**
   * Contact motion polish 1.4, the bound-legs fall (`WrapBind`): each clause's clock on a supported carrier (since when
   * its condition has held, and when it last held), and the holder of the last secure hold; `l`, the hanging holder's
   * clause (a) (polish 2.3, `WrapBind.linked`; absent without it). Absent without the profile, and for every player until
   * the first evaluation of him under it.
   */
  bind?: { a: { since: number | null; lastT: number }; b: { since: number | null; lastT: number }; l?: { since: number | null; lastT: number }; c?: { since: number | null; lastT: number }; holder: PlayerId | null };
  /** Plan 06a: suspension support state (probe, height target, force, work); null under the legacy support. */
  sus: SuspensionRuntime | null;
  /** Bulk vertical velocity before the last solve (RH-F7 extremum conversions: [prevVy, lastVy] spans the last solve). */
  prevVy: number;
  /** Bulk vertical velocity after the last solve (diagnostic `when` conversions). */
  lastVy: number;
  poseMemory: PoseMemory;
  /**
   * Plan 07: per-foot plant / swing state (pose only; never read by support, drive, balance, friction or rules); null
   * without a footwork profile or the suspension. Reset with the player.
   */
  feet: FootPlan | null;
  /** Gate 4 handoff outcome (accepted with audits, or rejected with reasons). */
  handoff: HandoffRecord | null;
  /**
   * Ladder rung 8j (`RagdollProfile.conversionRetry`): a conversion deferred on an overlap, tried again at every substep
   * boundary while this is set (no handoff yet: the player can still convert). Absent otherwise.
   */
  deferred?: DeferredConversion;
  /** Ragdoll running audits (max joint anchor separation, max floor penetration) since the handoff. */
  ragStats: RagStats | null;
  /** Plan 09: active fall response of an accepted ragdoll (null otherwise). */
  fall: FallEpisode | null;
  /**
   * Contact motion prerequisite (`LegGuardProfile.physicalLegs`): the supported proxy's physical leg colliders, made on
   * its first live pose (pose-runtime `syncPhysicalLegs`), dropped with the proxy at a conversion. Absent otherwise.
   */
  legs?: PhysicalLegs;
}

/** Ragdoll runtime extremes since the handoff (presentation/integrity evidence, not gates). */
export interface RagStats {
  maxAnchorErrM: number;
  maxFloorPenM: number;
  maxSpeed: number;
  /** Largest hinge excursion past the upper (flexion) limit, deg. */
  maxHingeOverDeg: number;
  hingeOverJoint: string | null;
  /** Largest hinge excursion below the lower limit (reverse bending), deg. */
  maxHingeReverseDeg: number;
  hingeReverseJoint: string | null;
}

export interface HandoffRecord {
  /** Candidate validated, switched and its transfer audit passed (a valid handoff). */
  accepted: boolean;
  /**
   * accepted; rejected (candidate failed validation, proxy kept); transferFailed (the candidate was switched in but the
   * transfer audit failed: the assembly stays as diagnostic state, the trial is labelled invalidTransfer).
   */
  outcome: 'accepted' | 'rejected' | 'transferFailed';
  t: number;
  step: number;
  reason: 'lossOfSupport' | 'diagnostic' | 'takedown';
  report: CandidateReport;
  audit?: TransferAudit;
  activeBodies?: { before: number; after: number; proxyRemoved: boolean };
  /** Ladder rung 8j: the conversion was deferred first (when, and how many tries were rejected before this outcome). */
  deferred?: { t: number; step: number; tries: number };
}

/** Ladder rung 8j: a conversion deferred on an overlap (`RagdollProfile.conversionRetry`), tried again each substep. */
export interface DeferredConversion {
  reason: HandoffRecord['reason'];
  edit?: CandidateEdit;
  /** The first rejected try's time and substep count (the window runs from it). */
  t: number;
  step: number;
  /** Rejected tries so far. */
  tries: number;
}

export interface PlayerTraceRow {
  p: [number, number, number];
  com: [number, number, number];
  v: [number, number, number];
  w: [number, number, number];
  yaw: number;
  drive: [number, number, number];
  cap: number;
  req: [number, number];
  yawT: number;
  g: 0 | 1;
  c: string[];
  ph?: string;
  mode: ControlMode;
  /**
   * Gate 3: lean (deg), outward rate (rad/s), projected lean (deg), applied balance torque |tau| (N m), lean scale,
   * envelope counter, rate-limited desired posture lean (deg) and actual-vs-desired up deviation (deg).
   */
  lean?: { deg: number; rate: number; proj: number; tauB: number; tauReq: number; s: number; cnt: number; post: number; dev: number };
  /** Arms (Gate 2): phase, retention id, actual force magnitude, clamp normal, clamp tangential, palm. */
  arm?: Partial<Record<ArmSide, { ph: string; id: string | null; F: number; N: number; Ft: number; palm: [number, number, number]; ok: 0 | 1 }>>;
  wrap?: WrapStatus;
  /**
   * Plan 09 fall response: effort window e, arm task and brace state (l, r), positive and negative work so far (J),
   * realized positive power (W), applied joint torque (N m). `lim`: largest envelope excursion so far (deg).
   */
  fall?: { e: number; l: [ArmTask, BraceState]; r: [ArmTask, BraceState]; W: number; Wn: number; P: number; T: Record<string, number> };
  lim?: number;
  /** Gate 4: representation (absent = proxy), max joint anchor separation (m), hinge angles (deg). */
  rep?: Representation;
  jsep?: number;
  hinge?: Record<string, number>;
  /**
   * Plan 07 feet (left l, right r): mode m (P planted, S planner step, F following the request, A airborne), anchor a
   * (contact feature x/z), feature error e and drift d (m), leg residual res (m), step progress p, target speeds v / vy
   * (m/s), ankle target tg, achieved feature height fy, last release reason why; tn: a touchdown proposal not yet
   * confirmed by a solve (initial row only).
   */
  ft?: Record<'l' | 'r', Record<string, unknown>>;
  /**
   * Plan 06 run-clip playback: clip (or blend) label, phase u (0 = left touchdown), applied weight w and its target wt,
   * playback rate r, clip blend b, solved travel speed v (m/s), sampled-request residuals (m) of the pose.
   */
  run?: { clip: string; u: number; w: number; wt: number; r: number; b: number; v: number; s?: number; res: Record<string, number> };
  /** Plan 08 locomotion mode m, why it changed, preparation and contact weights p c, arm swing s, height drop d (m). */
  loco?: { m: string; why: string; p: number; c: number; s: number; d: number };
  /** Contact motion M2 (`FixtureDef.brace`, the carrier): brace weight w, threat th (null: none), its predicted contact tc (s). */
  br?: { w: number; th: PlayerId | null; tc: number | null };
  /** Plan 16: a blocking player's engaged state: phase ph and his man t; his punch's phase pu and number pn (a strike). */
  blk?: { ph: string; t: PlayerId; pu?: string; pn?: number; /** Plan 16 (p37): the contest's level, force along the line (N) and anchored. */ lv?: number; F?: number; an?: number };
  /**
   * Plan 06a suspension support (last substep of the tick): probed root height h, target ht and its rate vt, stance
   * request req (before the range clamp), clip-derived running height run (null when no clip plays) and its bob scale s,
   * applied and commanded force F/Fc (N), saturation sat (0 none, 1 at zero, 2 at the ceiling), load authority a, probe
   * ok and status st, target feedforward acceleration at (m/s^2), lever lev (m), cumulative work W (J) and vertical impulse J (N s), power P (W), guard bottom-out bot, clip flight fl (both clip
   * feet up while the suspension still supports: visual flight, not ballistic). Force split (profile application): pivot
   * share Fp (N, at the turf point below the pivot) and COM share Fm (N, through the COM; Fp + Fm = F), and the pivot
   * share's torque about the COM T (N m, world; the COM share adds none).
   */
  sup?: {
    h: number | null; ht: number; vt: number; at: number; req: number; run: number | null; s: number; F: number; Fc: number; Fp: number; Fm: number; T: [number, number, number]; sat: 0 | 1 | 2; a: number;
    ok: 0 | 1; st: string; lev: number; W: number; J: number; P: number; bot: 0 | 1; fl: 0 | 1;
    /** Plan 07 recovery (repaired profile): upward approach limit (m/s) when it bound the spring term; absent otherwise. */
    vl?: number;
    /** Plan 07 item 4 braking stance (profiles with `brakingStance`): blend b and this substep's braking demand. */
    bk?: number;
    /** Braking demand; null while unsupported (the blend holds). */
    bkw?: number | null;
  };
}

export interface TraceRow {
  tick: number;
  t: number;
  players: Record<PlayerId, PlayerTraceRow>;
  /** Gate 4 rule observer row (absent without a rule profile). */
  rule?: RuleTraceRow;
}

export interface SimOptions {
  /** Create players (and iterate them) in reverse fixture order. */
  reverseOrder?: boolean;
  /** Record a trace row every outer tick (default true). */
  trace?: boolean;
  /**
   * Plan 08 evidence: at every locomotion transition boundary (foot mode or source, locomotion mode, planner hold) also
   * build the pose of the previous composition at the same solved root from copied memory, and record the largest
   * landmark difference (`transitionDeltas`). Read-only: the copy never touches the live pose memory or foot plan.
   */
  transitionAudit?: boolean;
  /** Evidence: called after every physics substep (solved state, poses, foot plans); read-only. */
  onSubstep?: (sim: Simulation) => void;
  /**
   * Plan 10c (C7): keep the per-substep arm force, arm effort and joint effort ledgers (default `SIM_DEFAULTS.ledgers`).
   * Off, nothing is pushed, so a long lab session does not grow them; the running totals stay in the stats either way.
   */
  ledgers?: boolean;
  /**
   * Plan 10f (F2): debug switches for this simulation only (footwork and pose A/B switches, read-only pose diagnostics).
   * Every switch that is on is recorded in the export (`debug`); the diagnostics are not.
   */
  debug?: SimDebug;
}

/**
 * Process-wide option defaults. Ledgers are off (the lab); the test setup turns them on for every test file, so a test
 * reading a ledger never reads an empty one by omission.
 */
export const SIM_DEFAULTS: { ledgers: boolean } = { ledgers: false };

const EMPTY_BALANCE = (): BalanceRuntime => ({
  theta: 0,
  axis: v3(1, 0, 0),
  outwardRate: 0,
  projected: 0,
  counter: 0,
  desiredUp: { ...UP },
  pendingLoss: false,
  lossT: null,
  leverM: 0,
});


/**
 * One limb geometry contract: the arm queries (ArmSystem), the physical pose, candidate bodies and ground-region
 * classification all read the same lengths and radii. A fixture pairing an arm profile with a ragdoll/pose profile of
 * different geometry is rejected at construction.
 */
export function checkLimbContract(A: ArmProfile, R: RagdollProfile): void {
  const bad = limbContractBreaks(A, R);
  if (bad.length) throw new Error(`limb contract: arm profile ${A.id} and ragdoll profile ${R.id} differ (${bad.map(([k, a, r]) => `${k} ${a} vs ${r}`).join(', ')})`);
}

function limbContractBreaks(A: ArmProfile, R: RagdollProfile): [string, number, number][] {
  const pairs: [string, number, number][] = [
    ['upperArm', A.upperArmM, R.lengths.upperArm],
    ['forearm', A.forearmM, R.lengths.forearm],
    ['palmExtension', A.palmExtensionM, R.lengths.palmExtension],
    ['upperArmRadius', A.upperArmRadiusM, R.radii.upperArm],
    ['forearmRadius', A.forearmRadiusM, R.radii.forearm],
    ['palmRadius', A.palmRadiusM, R.radii.palm],
  ];
  return pairs.filter(([, a, r]) => Math.abs(a - r) > 1e-9);
}

/**
 * The arm profile the arm system runs: the fixture's. Contact motion M4: a fixture whose players have no supported arms
 * has an arm system only for its fall response's shared falling budget (plan 09), which reads the arm lengths alone;
 * where the fixture's profile does not fit its ragdoll (an L3 or HC model ragdoll without arms), it takes the ragdoll's
 * limb lengths and radii, as `asL4` fits an L4 one in its definition. A fixture with supported arms keeps its profile
 * and the contract's check.
 */
export function armSystemProfile(def: FixtureDef): ArmProfile {
  const A = def.armProfile ?? ARM_G2;
  const R = def.ragdoll ?? DEFAULT_POSE_PROFILE;
  if (def.players.some((p) => p.arms) || !limbContractBreaks(A, R).length) return A;
  const chain = (a: number, b: number, c: number): number => a + b + c;
  const L = R.lengths;
  return {
    ...A,
    id: `${A.id}+limbs:${R.id}`,
    upperArmM: L.upperArm,
    forearmM: L.forearm,
    palmExtensionM: L.palmExtension,
    maxReachM: chain(L.upperArm, L.forearm, L.palmExtension) - (chain(A.upperArmM, A.forearmM, A.palmExtensionM) - A.maxReachM),
    upperArmRadiusM: R.radii.upperArm,
    forearmRadiusM: R.radii.forearm,
    palmRadiusM: R.radii.palm,
  };
}

/**
 * Plan 12: how near (m) another player a limp shoe may turn toward (Simulation.shoeDeeper). 2 cm left D's thigh in
 * L3-F9-noProbe-contact 1.5 cm inside R's turned shoe at D's conversion, 5 cm D's thigh in HC-F3-phase75 2.3 cm (both
 * rejected, D left a rigid falling proxy).
 */
export const LIMP_SHOE_CLEARANCE_M = 0.08;
/** Plan 13e: how fast the sway displacement the foot planner's home leaves out unwinds once the sway stops (m/s). */
const IDLE_SWAY_UNWIND_MPS = 0.05;

export class Simulation {
  physics!: PhysicsWorld;
  players: PlayerRuntime[] = [];
  byId = new Map<PlayerId, PlayerRuntime>();
  /** Completed outer ticks. */
  tick = 0;
  /** Completed physics substeps since t = 0. */
  steps = 0;
  result: TrialResult = 'running';
  events: SimEvent[] = [];
  trace: TraceRow[] = [];
  contacts: ContactRec[] = [];
  contactObs: Record<PlayerId, PlayerContactObs[]> = {};
  /** Plan 08 evidence (SimOptions.transitionAudit). */
  transitionDeltas: TransitionDelta[] = [];
  auditPrev = new Map<PlayerId, AuditPrev>();
  /** Plan 08 audit: the achieved landmarks of the last two substeps in the body frame. */
  auditHist = new Map<PlayerId, Record<string, Vec3>[]>();
  auditRun = new Map<PlayerId, RunPlayback>();
  pairGap: Record<string, number> = {};
  pairClosest: Record<string, { gap: number; points: Record<PlayerId, Vec3> }> = {};
  private history: Snapshot[] = [];
  episodes = new Map<string, { since: number; seen: Set<string> }>();
  tickContactClasses: Record<PlayerId, Set<string>> = {};
  /** True while stepTick runs its substeps (stampTick). */
  private building = false;
  /** Why the trial stopped, with the conditions `result` folds in (exported; `result` keeps its labels). */
  stop: StopRecord | null = null;
  minPairGap = Infinity;
  /** Arm authority (Gate 2); null when no player has arms. */
  arms: ArmSystem | null = null;
  fall: FallResponse | null = null;
  /** Diagnostic conversion requests already issued (index into def.diagnostics.conversions). */
  private diagDone = new Set<number>();
  /** Diagnostic static obstacles (cuboid colliders on the fixed floor body). */
  obstacleColliders: RAPIER.Collider[] = [];
  /** Gate 4 rule observer (null without a rule profile). */
  rules: RuleObserver | null = null;
  /** After a referee ending: physics settles until this time, then the trial stops with the ending's label. */
  settleUntil: number | null = null;
  /** First failed transfer audit (review finding 2): the trial ends labelled invalidTransfer, never a completion. */
  invalidTransfer: { playerId: PlayerId; reasons: string[]; t: number } | null = null;
  /** Plan 06a: static colliders the suspension probe may hit (turf, obstacles), and which of them are turf. */
  probeTargets: RAPIER.Collider[] = [];
  turf = new Set<number>();
  /** Plan 06a: clip pelvis-height models (shared by the players; null without suspension and run clips). */
  heightModels: ClipHeightModel[] | null = null;
  /**
   * Contact motion prerequisite (`LegGuardProfile.physicalLegs`): each player's leg ledger (observation only, pose-runtime
   * `observePhysicalLegs`), made by the first solve of a physical-legs profile; never present otherwise.
   */
  declare legLedger?: Map<PlayerId, LegLedger>;

  static async create(def: FixtureDef, opts: SimOptions = {}): Promise<Simulation> {
    await initPhysics();
    // plan 12: under a joint-range profile the ragdoll's shoulder envelope is the profile's (recorded as such)
    return new Simulation(def.jointRange && def.ragdoll ? { ...def, ragdoll: withJointRange(def.ragdoll, def.jointRange) } : def, opts);
  }

  constructor(readonly def: FixtureDef, readonly opts: SimOptions = {}) {
    if (def.runClips) validateRunClipProfile(def.runClips, def.ragdoll ?? DEFAULT_POSE_PROFILE);
    validateMotorBraking(def.motor, `fixture ${def.id} motor`);
    for (const p of def.players) if (p.motor) validateMotorBraking(p.motor, `fixture ${def.id} player ${p.id} motor`);
    this.build();
  }

  get dt(): number {
    return this.physics.dt;
  }
  get t(): number {
    return this.steps * this.physics.dt;
  }
  get tickS(): number {
    return this.def.solver.outerTickS;
  }
  get done(): boolean {
    return this.result !== 'running';
  }
  /** Gate 3 balanced profile active (free rotation + finite upright motor). */
  get balanced(): boolean {
    return this.def.stance.rotation === 'free';
  }
  get balanceProfile(): BalanceProfile {
    return this.def.balance ?? BALANCE_G3;
  }
  get ragdollProfile(): RagdollProfile | undefined {
    return this.def.ragdoll;
  }
  /** Plan 06a vertical support profile (the named legacy capsule-floor support when the fixture declares none). */
  get supportProfile(): SupportProfile {
    return this.def.support ?? SUPPORT_LEGACY;
  }
  /** The suspension profile, or null under the legacy capsule-floor support. */
  get suspension(): SuspensionSupport | null {
    const S = this.def.support;
    return S && S.kind === 'suspension' ? S : null;
  }

  // ------------------------------------------------------------------ representation helpers
  /** The body that carries the player's frame: the proxy, or the ragdoll core. */
  coreBody(pl: PlayerRuntime): RAPIER.RigidBody {
    return pl.rag ? pl.rag.bodies.core : pl.proxy.body;
  }
  activeBodies(pl: PlayerRuntime): RAPIER.RigidBody[] {
    return pl.rag ? SEGMENTS.map((id) => pl.rag!.bodies[id]) : [pl.proxy.body];
  }
  activeColliders(pl: PlayerRuntime): RAPIER.Collider[] {
    return pl.rag ? pl.rag.colliders.map((c) => c.collider) : pl.proxy.colliders;
  }
  /** Assembly mass, COM, COM velocity (P/M) and angular velocity (core body) of the active representation. */
  bulk(pl: PlayerRuntime): { massKg: number; com: Vec3; v: Vec3; w: Vec3 } {
    if (!pl.rag) {
      const b = pl.proxy.body;
      return { massKg: b.mass(), com: vc(b.worldCom()), v: vc(b.linvel()), w: vc(b.angvel()) };
    }
    const k = bulkOf(this.activeBodies(pl));
    return { massKg: k.massKg, com: k.com, v: scale(k.P, 1 / k.massKg), w: vc(pl.rag.bodies.core.angvel()) };
  }
  /** Enabled engine bodies / impulse joints owned by a player (lifecycle counts). */
  bodyCount(id?: PlayerId): number {
    let n = 0;
    this.physics.world.bodies.forEach((b) => {
      const u = b.userData as { playerId?: string } | undefined;
      if (b.isEnabled() && u?.playerId !== undefined && (id === undefined || u.playerId === id)) n++;
    });
    return n;
  }
  counts(): { bodies: number; joints: number; colliders: number; grips: number; clamps: number; tags: number } {
    let clamps = 0;
    if (this.arms) for (const pl of this.players) for (const sd of ['left', 'right'] as ArmSide[]) if (this.arms.clampOf(pl.id, sd)) clamps++;
    return {
      bodies: this.physics.world.bodies.len(),
      joints: this.physics.world.impulseJoints.len(),
      colliders: this.physics.world.colliders.len(),
      grips: this.arms?.grips.size ?? 0,
      clamps,
      tags: this.physics.tags.size,
    };
  }

  // ------------------------------------------------------------------ lifecycle
  private build(): void {
    const def = this.def;
    // plan 14: the floor covers the practice area with 10 m to spare (40 m for every area up to 30 m)
    this.physics = new PhysicsWorld(def.solver, Math.max(FLOOR_HALF_M, def.area.halfX + 10, def.area.halfZ + 10));
    const S = this.suspension;
    // Gate 4: same-owner self pairs never generate contact (owner identity, not a per-player collision bit). Plan 06a:
    // a suspension guard ball touches static ground only (never a player collider).
    if (def.ragdoll || S) {
      const sameOwner = !!def.ragdoll;
      // ladder 17 (`RagdollProfile.bornOverlap`): a pair a ragdoll was switched in overlapping meets nothing until released
      const born = !!def.ragdoll?.bornOverlap;
      this.physics.setContactFilter((a, b, h1, h2) => {
        // ladder rung 9a (`RagdollProfile.selfLegs`): a leg's self shape meets its pairs of the same ragdoll
        // (`selfLegPair`) unless the pair is left out since the switch, and nothing else
        if (a.key.startsWith(SELF_LEG_KEY) || b.key.startsWith(SELF_LEG_KEY)) {
          const k = selfLegPair(a, b);
          const S = k === null ? undefined : this.byId.get(a.playerId!)?.rag?.selfLegs;
          return !!S && !S.off.includes(k!);
        }
        // arm self-clearance colliders (ragdoll): a forearm's self shape meets its own trunk piece, and nothing else
        const ta = a.key.startsWith(SELF_TRUNK_KEY);
        const tb = b.key.startsWith(SELF_TRUNK_KEY);
        if (ta || tb || a.key.startsWith(SELF_ARM_KEY) || b.key.startsWith(SELF_ARM_KEY))
          return a.playerId !== null && a.playerId === b.playerId && ta !== tb && (ta ? b : a).key.startsWith(SELF_ARM_KEY);
        if (sameOwner && a.playerId !== null && a.playerId === b.playerId) return false;
        if ((a.key === 'supportGuard' && b.playerId !== null) || (b.key === 'supportGuard' && a.playerId !== null)) return false;
        // contact motion (`LegGuardProfile.physicalLegs`): a physical leg meets exactly what `legMeets` states, another
        // player's ragdoll segment colliders: not the floor or an obstacle (GROUP_STATIC covers them only where a suspension
        // marks them static), not another player's proxy (supported or falling), not another physical leg (its collision
        // groups exclude those too) or a self-clearance shape; its own body never meets it (PhysicsWorld.addLegCollider)
        if (isSupportedLeg(a)) return legMeets(b, a.playerId!);
        if (isSupportedLeg(b)) return legMeets(a, b.playerId!);
        if (born && bornHeld(this, a.playerId, b.playerId, h1, h2)) return false;
        return true;
      });
    }
    this.probeTargets = [this.physics.floorCollider];
    this.turf = new Set([this.physics.floorCollider.handle]);
    if (S) this.physics.markStatic(this.physics.floorCollider);
    for (const o of def.obstacles ?? []) {
      let q = qFromYaw(rad(o.yawDeg ?? 0));
      if (o.rollDeg) q = qMul(q, qFromAxisAngle(v3(0, 0, 1), rad(o.rollDeg)));
      const c = this.physics.world.createCollider(
        RAPIER.ColliderDesc.cuboid(o.halfExtents.x, o.halfExtents.y, o.halfExtents.z)
          .setTranslation(o.center.x, o.center.y + 0.5, o.center.z)
          .setRotation(q)
          .setFriction(def.solver.passiveFriction),
        this.physics.floorBody,
      );
      this.physics.tags.set(c.handle, { playerId: null, part: 'floor', region: 'floor', key: `obstacle:${o.id}` });
      if (S) this.physics.markStatic(c);
      this.obstacleColliders.push(c);
      this.probeTargets.push(c);
      if (o.surface === 'turf') this.turf.add(c.handle);
    }
    this.heightModels = S && def.runClips ? def.runClips.clips.map((c) => clipHeightModel(c, S.run.bobHarmonics)) : null;
    const order = this.opts.reverseOrder ? [...def.players].reverse() : [...def.players];
    for (const setup of order) {
      const motor = setup.motor ?? def.motor;
      const q0 = qFromYaw(rad(setup.initial.yawDeg));
      const run = def.runClips && setup.body.kind === 'upperBodyCompound' ? newRunPlayback(setup.initial.runPhase ?? (setup.role === 'runner' ? 0 : 0.25)) : null;
      let sus: SuspensionRuntime | null = null;
      let y0 = setup.body.restOriginY;
      if (S) {
        // Reset placement: the root at its height target over the ground below the spawn point (stance request in
        // force at reset, blended with the clip height when the clip plays from t = 0).
        const st0 = setup.initial.stance;
        const h0 = clamp(st0?.heightM ?? S.standingHeightM, stanceFloorM(S, st0), S.targetRangeM[1]);
        sus = newSuspensionRuntime(h0);
        sus.staggerM = st0?.staggerM ?? 0;
        if (st0?.widthAddM) sus.widthAddM = st0.widthAddM;
        if (st0?.flat) sus.flat = st0.flat;
        const cal = this.heightCalibration(setup.body);
        let runM: RunHeight | null = null;
        if (run && def.runClips && this.heightModels) {
          const v0 = setup.initial.velocity ?? v3();
          advanceRunPlayback(run, def.runClips, { coreP: v3(setup.initial.x, 0, setup.initial.z), forward: forwardOf(q0), supported: true, dt: 0, initSpeed: len(horiz(v0)), initDir: v0, legM: cal.legM });
          if (run.w > 0) runM = runHeight(S, def.runClips, this.heightModels, run, cal, def.solver.gravityY);
        }
        composeTarget(sus, S, runM, run?.w ?? 0, 0, 0, stanceFloorM(S, st0));
        const gnd = this.physics.groundProbe(v3(setup.initial.x, 50, setup.initial.z), 100, this.probeTargets);
        y0 = (gnd ? gnd.pointWorld.y : 0) + sus.targetM;
      }
      const pose = { p: v3(setup.initial.x, y0, setup.initial.z), q: q0 };
      const proxy = this.physics.createProxy(setup.id, setup.body, def.stance, pose, S ?? undefined);
      const controller = makeController(setup.controller, setup, motor, this.def.wrap, this.opts.debug?.wrap);
      const pl: PlayerRuntime = {
        id: setup.id,
        setup,
        body: setup.body,
        motor,
        proxy,
        mass: this.physics.massReport(proxy.body),
        controller,
        intent: { locomotion: { desiredVelocityWorld: v3(), desiredFacingWorld: v3(0, 0, 1), effort: 0 } },
        grounded: false,
        supportPoint: null,
        controlMode: 'supported',
        representation: 'proxy',
        applied: EMPTY_APPLIED(),
        balance: EMPTY_BALANCE(),
        rag: null,
        pose: null,
        gait: { phase: setup.initial.runPhase !== undefined ? 2 * Math.PI * (((setup.initial.runPhase % 1) + 1) % 1) : setup.role === 'runner' ? 0 : Math.PI / 2 },
        run,
        sus,
        prevVy: 0,
        lastVy: 0,
        poseMemory: {},
        feet: def.footwork && S && setup.body.kind === 'upperBodyCompound' ? newFootPlan(def.footwork, def.ragdoll ?? DEFAULT_POSE_PROFILE) : null,
        loco: def.locomotion ? newLocoState() : null,
        handoff: null,
        ragStats: null,
        fall: null,
      };
      proxy.body.userData = { playerId: setup.id, segment: 'proxy' };
      const supLocal = sub(vc(proxy.support.translation()), pose.p);
      const hc = sub(qRot({ x: -pose.q.x, y: -pose.q.y, z: -pose.q.z, w: pose.q.w }, supLocal), v3(0, proxy.supportShape.halfHeight, 0));
      pl.balance.leverM = len(sub(pl.mass.localCom, hc));
      // plan 06a: the suspension's pivot is the same calibrated legacy pivot (support capsule's lower hemisphere centre)
      if (pl.sus) pl.sus.pivotLocal = hc;
      this.players.push(pl);
      this.byId.set(pl.id, pl);
    }
    // Passive settling (no application forces; under the suspension profile its support force only, at the constant
    // reset target), then the reset-time initial state.
    const settleSteps = Math.round(def.settleS / this.physics.dt);
    if (S) updateProbes(this, true);
    for (let i = 0; i < settleSteps; i++) {
      if (S)
        for (const pl of this.players) {
          pl.proxy.body.resetForces(true);
          pl.proxy.body.resetTorques(true);
          applySupport(this, pl, S, this.physics.dt, true);
        }
      this.physics.step();
      if (S) updateProbes(this, false);
    }
    for (const pl of this.players) {
      const ini = pl.setup.initial;
      const b = pl.proxy.body;
      if (S) {
        b.resetForces(true);
        b.resetTorques(true);
        // no support force acts on the reset state yet (the settle force is not carried into t = 0)
        if (pl.sus) Object.assign(pl.sus, { commandedN: 0, appliedN: 0, pivotN: 0, comN: 0, tipTorqueNm: v3(), saturated: 'none', authority: 0, powerW: 0, workJ: 0, impulseNs: 0, active: false });
      }
      if (ini.lift) {
        const p = b.translation();
        b.setTranslation({ x: p.x, y: p.y + ini.lift, z: p.z }, true);
      }
      if (ini.leanDeg) this.applyInitialLean(pl, ini.leanDeg, ini.leanDirWorld);
      // suspension: a playing clip's bob starts at its steady-state vertical rate (the reset target's own rate)
      const vy0 = pl.sus ? pl.sus.targetVMps : 0;
      b.setLinvel(add(ini.velocity ? vc(ini.velocity) : v3(), v3(0, vy0, 0)), true);
      b.setAngvel(ini.angularVelocity ? vc(ini.angularVelocity) : v3(), true);
      if (ini.diagnosticImpulse) {
        const pose = this.poseOf(pl);
        const pt = add(pose.p, qRot(pose.q, ini.diagnosticImpulse.pointLocal));
        b.applyImpulseAtPoint(vc(ini.diagnosticImpulse.impulse), pt, true);
        this.emit('diagnosticImpulse', pl.id, { impulse: rv(ini.diagnosticImpulse.impulse), point: rv(pt) });
      }
    }
    // Colliders follow bodies only during a step; publish the reset-time placement to queries now.
    this.physics.world.propagateModifiedBodyPositionsToColliders();
    if (def.fallResponse || def.players.some((p) => p.arms)) {
      const A = armSystemProfile(def);
      checkLimbContract(A, def.ragdoll ?? DEFAULT_POSE_PROFILE);
      this.arms = new ArmSystem(this.armHost(), A, this.balanced ? this.balanceProfile.fallingArmBudgetFraction : 1, def.ragdoll?.passiveGrip, def.selfClearance, def.jointRange);
      // contact motion polish 1.2, the ride hold (`WrapRide.hold`): a riding tackler's clamp on the fallen carrier
      const RH = def.wrap?.ride?.hold;
      if (RH) this.arms.rideHold = { ...RH, ...(this.opts.debug?.wrap?.rideHoldNoBreak ? { noBreak: true } : {}) };
      // contact motion polish 2.1, the fall link (`WrapProfile.fallLink`): a tackler's clamps carried through his switch
      const FL = def.wrap?.fallLink;
      if (FL) this.arms.fallLink = { ...FL, ...(this.opts.debug?.wrap?.fallLinkNoBreak ? { noBreak: true } : {}) };
      // plan 16: the palm push's fault switches
      if (this.opts.debug?.arm) this.arms.debug = { ...this.opts.debug.arm };
    }
    // contact motion M3 (WRAP_V3's `commit.hold`): on a fixture without a fall response, the one a takedown starts
    const hold = takedownHold(def);
    const fallP = def.fallResponse ?? hold;
    if (fallP) {
      const sim = this;
      // contact motion M4: the hips take a soft envelope (L4) or the hard stops (L3, HC: a shoulder-only envelope)
      if (def.fallResponse && !(def.ragdoll?.envelope?.shoulder && (def.ragdoll.envelope.hip || def.ragdoll.hipStops))) throw new Error(`fixture ${def.id}: a fall response needs a ragdoll profile with a shoulder envelope and a hip envelope or hip stops`);
      if (hold && ((hold.enable.arms && !def.ragdoll?.envelope?.shoulder) || (hold.enable.hip && !def.ragdoll?.envelope?.hip))) throw new Error(`fixture ${def.id}: the takedown's hold ${hold.id} needs a ragdoll envelope for every ball joint it drives`);
      this.fall = new FallResponse(fallP, {
        get dt() {
          return sim.physics.dt;
        },
        get t() {
          return sim.t;
        },
        get steps() {
          return sim.steps;
        },
        gravity: Math.abs(def.solver.gravityY),
        emit: (type, id, data) => sim.emit(type, id, data),
        closingSpeeds: (rag, lookaheadS, predictionM, skinM, jointResidual, manifoldPoints, selfTrunk) => sim.closingSpeeds(rag, lookaheadS, predictionM, skinM, jointResidual, manifoldPoints, selfTrunk),
        carriedImpacts: (rag, segs, lookaheadS, predictionM, skinM, landMPerS, closeMPerS) => sim.carriedImpacts(rag, segs, lookaheadS, predictionM, skinM, landMPerS, closeMPerS),
        selfImpulses: (rag) => sim.selfImpulses(rag),
      });
      if (this.arms) this.arms.holdMemoryS = fallP.arms.holdMemoryS;
      // contact motion M3: a hold that presses keeps the patch of the clamp it was carried from
      if (this.arms && fallP.arms.holdPressN) this.arms.pressCarried = true;
    }
    const keep = this.opts.ledgers ?? SIM_DEFAULTS.ledgers;
    if (this.arms) this.arms.keepLedger = keep;
    if (this.fall) this.fall.keepLedger = keep;
    this.rules = def.rules ? new RuleObserver(def.rules, def.ragdoll ?? DEFAULT_POSE_PROFILE, (type, id, data) => this.emit(type, id, data)) : null;
    this.settleUntil = null;
    observeContacts(this, true);
    if (this.balanced) this.evaluateBalance(true);
    if (S) for (const pl of this.players) this.advanceLocomotion(pl, 0);
    updatePoses(this, 0);
    for (const pl of this.players) pl.prevVy = pl.lastVy = this.bulk(pl).v.y;
    if (this.opts.trace !== false) recordTrace(this);
  }

  /** Player calibration of the clip heights (leg length, flat-shoe ankle height, hip landmark height). */
  heightCalibration(body: BodyProfile): HeightCalibration {
    const R = this.def.ragdoll ?? DEFAULT_POSE_PROFILE;
    return { legM: R.lengths.thigh + R.lengths.shin, soleM: R.shoe.belowAnkleM + R.shoe.halfExtents.y, hipLocalY: hipLocal(body, 'right').y };
  }

  /** Tilt a settled body by `leanDeg` toward `dir`, rotating about its support hemisphere so floor contact stays. */
  private applyInitialLean(pl: PlayerRuntime, leanDeg: number, dir?: Vec3): void {
    const b = pl.proxy.body;
    const q0 = { ...b.rotation() };
    const p0 = vc(b.translation());
    const d = norm(horiz(dir ?? forwardOf(q0)), v3(0, 0, 1));
    const axis = norm(cross(UP, d));
    const q = qMul(qFromAxisAngle(axis, rad(leanDeg)), q0);
    if (pl.sus) {
      // suspension: lean about the support pivot, keeping the probed root height (the reset target): the pivot (profile
      // application: the calibrated legacy pivot, or the body-axis point at probe depth) stays at its x/z and the root
      // stays at its height
      const h = Number.isFinite(pl.sus.probe.heightM) ? pl.sus.probe.heightM : p0.y;
      const local = this.suspension!.application.pivot === 'legacyHemisphere' ? pl.sus.pivotLocal : v3(0, -h, 0);
      const pivot = add(p0, qRot(q0, local));
      const off = qRot(q, local);
      b.setRotation(q, true);
      b.setTranslation(v3(pivot.x - off.x, p0.y, pivot.z - off.z), true);
      this.emit('initialLean', pl.id, { leanDeg, dir: rv(d), pivot: rv(pivot) });
      return;
    }
    const sup = pl.proxy.support;
    const sl = sup.translation();
    const hcLocal = sub(qRot({ x: -q0.x, y: -q0.y, z: -q0.z, w: q0.w }, sub(vc(sl), p0)), v3(0, pl.proxy.supportShape.halfHeight, 0));
    const hcWorld = add(p0, qRot(q0, hcLocal));
    const p = sub(hcWorld, qRot(q, hcLocal));
    b.setRotation(q, true);
    b.setTranslation(p, true);
    this.emit('initialLean', pl.id, { leanDeg, dir: rv(d) });
  }

  reset(): void {
    this.physics.dispose();
    this.players = [];
    this.byId.clear();
    this.tick = 0;
    this.steps = 0;
    this.result = 'running';
    this.events = [];
    this.trace = [];
    this.contacts = [];
    this.contactObs = {};
    this.transitionDeltas = [];
    this.auditPrev.clear();
    this.auditHist.clear();
    this.auditRun.clear();
    this.pairGap = {};
    this.pairClosest = {};
    this.history = [];
    this.episodes.clear();
    this.minPairGap = Infinity;
    this.arms = null;
    this.fall = null;
    this.diagDone.clear();
    this.obstacleColliders = [];
    this.rules = null;
    this.settleUntil = null;
    this.invalidTransfer = null;
    this.stop = null;
    this.clearTickScratch();
    this.build();
  }

  /** Per-tick scratch: cleared at the start of every tick and by reset(), before trace row 0 is recorded. */
  private clearTickScratch(): void {
    this.tickContactClasses = {};
  }

  dispose(): void {
    this.physics.dispose();
  }

  private armHost(): ArmHost {
    const sim = this;
    return {
      players(): ArmHostPlayer[] {
        return sim.players.map((pl) => ({
          id: pl.id,
          body: pl.body,
          rb: sim.coreBody(pl),
          colliders: sim.activeColliders(pl),
          arms: pl.setup.arms,
          armIntent: pl.intent.arms,
          falling: pl.controlMode === 'falling',
          ...((pl.intent.ride || sim.opts.debug?.wrap?.rideHoldUnridden) && pl.controlMode === 'supported' ? { riding: true } : {}),
          ...(pl.intent.leaveSupport === 'takedown' && pl.controlMode === 'supported' ? { leaving: true } : {}),
          ragdoll: pl.rag,
          armEffort: pl.fall?.armDemand,
        }));
      },
      regionOf: (c) => {
        const t = sim.physics.tags.get(c.handle);
        return t ? { playerId: t.playerId, region: t.region } : undefined;
      },
      get dt() {
        return sim.physics.dt;
      },
      get tick() {
        return sim.stampTick;
      },
      get steps() {
        return sim.steps;
      },
      get t() {
        return sim.t;
      },
      emit: (type, id, data) => sim.emit(type, id, data),
      reverseOrder: !!this.opts.reverseOrder,
      contacts: () => sim.contacts,
    };
  }

  // ------------------------------------------------------------------ stepping
  /** Advance exactly one outer tick (all substeps). */
  stepTick(): void {
    if (this.done) return;
    this.clearTickScratch();
    this.building = true;
    try {
      for (let s = 0; s < this.def.solver.substeps; s++) {
        this.stepSubstep(s);
        if (this.result === 'numericalFailure') break;
      }
    } finally {
      this.building = false;
    }
    this.tick++;
    if (this.opts.trace !== false) recordTrace(this);
    this.checkStop();
  }

  /**
   * The tick number stamped on events, ledgers and rule frames: the trace row being built. Inside stepTick that is
   * `tick + 1` (the row recorded when the tick completes); outside it (build, reset, checkStop) it is `tick`. So an
   * event's `tick` equals the `tick` of the trace row that carries its state.
   */
  get stampTick(): number {
    return this.building ? this.tick + 1 : this.tick;
  }

  runToEnd(maxTicks = Infinity): void {
    let n = 0;
    while (!this.done && n < maxTicks) {
      this.stepTick();
      n++;
    }
  }

  private stepSubstep(substep: number): void {
    // 1. queued control-mode / representation transitions at the controlled boundary (one batch)
    const converting: { pl: PlayerRuntime; reason: HandoffRecord['reason']; edit?: CandidateEdit }[] = [];
    const diag = this.def.diagnostics?.conversions ?? [];
    for (const pl of this.players) {
      let reason: HandoffRecord['reason'] | null = null;
      let edit: CandidateEdit | undefined;
      if (pl.balance.pendingLoss && pl.controlMode === 'supported') reason = 'lossOfSupport';
      // contact motion M3: the committed finish's request, decided on the last substep (never after the referee's ending)
      // (polish 1.2, the ride-down's come-down: a riding tackler's, after it too; he is mid-takedown)
      if (!reason && pl.controlMode === 'supported' && pl.intent.leaveSupport === 'takedown' && this.def.wrap?.commit && (!this.rules?.ending || this.def.wrap.ride?.down)) reason = 'takedown';
      // contact motion polish 1.2, the ride-down: a tackler riding the carrier down at the referee's ending goes down with him
      // (with the come-down, he rides on down to him: `WrapRideDown`)
      if (!reason && pl.controlMode === 'supported' && pl.intent.ride && this.def.wrap?.ride && !this.def.wrap.ride.down && this.rules?.ending) reason = 'takedown';
      // (the come-down: riding with the carrier off his support, no planted foot, no contact with him and no hold of him: he
      // has no support at all and goes down, never posed)
      // (the drive's grace, `commit.graceS`, as a hold's flicker or a stride's flight is not a fall)
      if (this.def.wrap?.ride?.down && !this.opts.debug?.wrap?.noRideLoose) {
        if (pl.controlMode === 'supported' && pl.intent.ride && this.rideUnsupported(pl)) pl.rideLooseT ??= this.t;
        else delete pl.rideLooseT;
        if (!reason && pl.rideLooseT !== undefined && this.t - pl.rideLooseT > (this.def.wrap.commit?.graceS ?? 0) - 1e-9) reason = 'takedown';
      }
      diag.forEach((d, i) => {
        if (d.playerId === pl.id && !this.diagDone.has(i) && this.t >= d.atS - 1e-9 && this.conversionCondition(pl, d.when)) {
          this.diagDone.add(i);
          if (!pl.rag) {
            reason = reason ?? 'diagnostic';
            edit = d.edit;
            this.emit('diagnosticConversionRequest', pl.id, { atS: d.atS, edit: d.edit ?? null });
          }
        }
      });
      // ladder rung 8j: a deferred conversion is tried again with its own trigger
      if (!reason && pl.deferred && !pl.rag && !pl.handoff) {
        reason = pl.deferred.reason;
        edit = pl.deferred.edit;
      }
      if (!reason) continue;
      if (pl.controlMode === 'supported') {
        pl.controlMode = 'falling';
        pl.balance.pendingLoss = false;
        // Support capabilities stop: traction returns to passive Coulomb friction on the same proxy. Plan 06a: the
        // suspension is disabled before any falling force (it requires the supported control mode).
        this.physics.setSupportFriction(pl.proxy.support, false);
        if (pl.proxy.guard) this.physics.setSupportFriction(pl.proxy.guard, false);
        // contact motion: the physical legs are a supported proxy's only, out of the solve from this boundary on (a
        // conversion starts from the pose; a rejected one leaves a falling proxy)
        disablePhysicalLegs(pl);
        if (pl.sus) Object.assign(pl.sus, { active: false, commandedN: 0, appliedN: 0, pivotN: 0, comN: 0, tipTorqueNm: v3(), saturated: 'none', approachLimitMps: NaN, authority: 0, powerW: 0 });
        this.emit('controlMode', pl.id, { mode: 'falling', reason, armBudgetFraction: this.arms?.hasArms(pl.id) ? this.balanceProfile.fallingArmBudgetFraction : undefined });
      }
      if (this.def.ragdoll && !pl.rag && !pl.handoff) converting.push({ pl, reason, edit });
    }
    if (converting.length) this.convertBatch(converting);
    // 2. one immutable snapshot for every controller
    const snap = this.snapshot(substep);
    this.history.push(snap);
    if (this.history.length > 64) this.history.shift();
    // 3. intents
    const bodies: Record<PlayerId, BodyProfile> = {};
    for (const pl of this.players) bodies[pl.id] = pl.body;
    for (const pl of this.players) {
      const c = pl.controller;
      const every = Math.max(1, Math.round(c.decisionIntervalS / this.physics.dt));
      let decided = false;
      const wasRiding = !!pl.intent.ride;
      if (this.steps % every === 0) {
        decided = true;
        const observed = this.observed(c.observationDelayS);
        pl.intent = c.decide({
          self: pl.id,
          focus: this.def.focus?.[pl.id] ?? null,
          observed,
          t: this.t,
          tick: this.tick,
          substep,
          dt: this.physics.dt,
          bodies,
          ...(this.rules?.ending ? { ended: true as const } : {}),
        });
      }
      // After a referee ending: no tackle acceleration, arm requests or posture lean. A supported player may still
      // brake with its finite motor and keep upright support; physics settles passively. Plan 10e E1 (rules revision 2,
      // U9): the player keeps its stance request (ride height and stagger) and its yaw effort, which are how it stands
      // and turns, not tackle actions; the historical profile returns it to the profile's standing height.
      // contact motion polish 1.2, the ride-down's come-down: a tackler riding the carrier down keeps his ride's requests
      // (the fold, the sink, the drive toward the carrier) until it converts him, its time bound within the settle; no arms
      const comeDown = !!this.def.wrap?.ride?.down && pl.controlMode === 'supported' && !pl.rag && (!!pl.intent.ride || (wasRiding && pl.intent.leaveSupport === 'takedown'));
      if (this.rules?.ending && comeDown) {
        const { arms: _arms, ...rest } = pl.intent;
        pl.intent = rest;
        decided = true;
      } else if (this.rules?.ending) {
        const f = this.coreBody(pl);
        const was = pl.intent.locomotion;
        const keep = this.rules.profile.revision === 2 ? { ...(was.yawEffort !== undefined ? { yawEffort: was.yawEffort } : {}), ...(was.stance ? { stance: { ...was.stance } } : {}) } : {};
        pl.intent = { locomotion: { desiredVelocityWorld: v3(), desiredFacingWorld: norm(horiz(forwardOf(f.rotation())), v3(0, 0, 1)), effort: 1, ...keep } };
        decided = true;
      }
      // contact motion M2: the carrier's brace from what he observes, for every carrier controller
      if (this.def.brace && pl.setup.role === 'runner') this.advanceBrace(pl);
      // contact motion polish 1.4, the bound-legs fall: while a clause's clock runs he leans toward his travel (the
      // posture cap bounds it; never after the referee's ending, which takes posture lean away)
      if (pl.bind && this.def.wrap?.bind && !this.rules?.ending && pl.controlMode === 'supported' && !this.opts.debug?.wrap?.bindNoLean && (pl.bind.a.since !== null || pl.bind.b.since !== null || (pl.bind.l?.since ?? null) !== null || (pl.bind.c?.since ?? null) !== null)) {
        const b = this.coreBody(pl);
        const hv = horiz(vc(b.linvel()));
        const dir = len(hv) >= this.def.wrap.bind.pushMps ? norm(hv) : norm(horiz(forwardOf(b.rotation())), v3(0, 0, 1));
        pl.intent = { ...pl.intent, posture: { ...pl.intent.posture, leanDirWorld: dir, leanRad: rad(this.def.wrap.bind.leanDeg) } };
      }
      // plan 16: a blocking player's engaged state from his request and what holds between him and his man
      if (pl.intent.block || pl.block) this.advanceBlock(pl);
      // contact motion polish 1.1: a striking tackler's hip hinge from his posture request (plan 16: or a blocking
      // player's, under his block's bounds, which the hinge keeps while it unwinds after the block)
      if ((this.def.wrap?.strike || pl.block || pl.hinge?.limits) && (pl.hinge || pl.intent.posture?.hinge)) this.advanceHinge(pl);
      // plan 10b: the ramp reads this substep's locomotion mode (decided from the last solve's contacts and motion, which
      // nothing changes before 4b), not the previous substep's
      if (this.suspension && !pl.rag && pl.sus) this.advanceLocoMode(pl, this.physics.dt);
      this.rampWalkRequest(pl, decided);
      this.idleSway(pl);
    }
    // plan 16 (p50), the hand fight: a swipe's chop meeting his man's arm as the two are shown, after every man's decision
    if (this.players.some((p) => p.block?.hands && (p.intent.block?.profile.handFight?.swipe || p.intent.block?.profile.handFight?.rePunch || p.intent.block?.profile.handFight?.rip))) this.handContacts();
    // 4. clear application-owned force/torque accumulators (once, before any contribution)
    for (const pl of this.players)
      for (const b of this.activeBodies(pl)) {
        b.resetForces(true);
        b.resetTorques(true);
      }
    // 4b. plan 06a suspension: locomotion phase once from the solved travel, the height target, then the support force
    // from the probe of the last solved state; labelled diagnostic loads (any profile)
    const S = this.suspension;
    if (S)
      for (const pl of this.players) {
        if (pl.rag || !pl.sus) continue;
        this.advanceLocomotion(pl, this.physics.dt);
        supportTargets(this, pl, S, this.physics.dt);
        applySupport(this, pl, S, this.physics.dt, false);
      }
    this.applyDiagnosticForces();
    // 5. bounded motors: drive, yaw and (balanced profile) finite upright support torque from the same snapshot
    applyMotors(this, snap);
    // 5b. plan 09: passive soft envelopes of every ragdoll, then this substep's effort proposals (accepted ragdolls only)
    let limbsNow: Map<PlayerId, ExternalShape[]> | null = null;
    const limbs = (): Map<PlayerId, ExternalShape[]> => (limbsNow ??= publishedLimbs(this));
    const bornSep = !!this.def.ragdoll?.bornOverlap?.separation;
    for (const pl of this.players) {
      if (pl.rag) {
        // plan 12: the limp shoe eases toward its relaxed pitch on the shin before the envelope reads the joints
        if (pl.rag.limpFoot) easeLimpFeet(pl.rag, this.physics.dt, (c, from, to) => this.shoeDeeper(pl, c, from, to, limbs()));
        // ladder rung 9a: an own-leg group left out since the switch takes part again once within the skin
        if (pl.rag.selfLegs) releaseSelfLegs(this.physics, pl.rag);
        // ladder 17: so does a pair the ragdoll was switched in overlapping, once separated (ladder 18: under a
        // separation, every ragdoll's at once after this loop)
        if (pl.rag.born?.length && !bornSep) releaseBornPairs(this, pl);
        applyEnvelope(pl.rag, this.physics.dt);
        if (pl.rag.hipStops) {
          // ladder rung 8g: the approach zone inside the hip stops (a profile without one applies nothing)
          applyHipApproaches(pl.rag, this.physics.dt);
          // ladder rung 8d: a hip stop widened at the conversion closes with its joint
          ratchetHipStops(pl.rag);
        }
        // ladder rung 8f: so does a knee stop
        if (pl.rag.kneeStops) ratchetKneeStops(pl.rag);
      }
      if (pl.fall) this.fall!.request(pl.fall, this.contacts, this.arms);
    }
    // 5c. ladder 18 (`BornOverlapProfile.separation`): every held born pair released once separated, else pushed apart
    // under its caps, in an order no player order changes
    if (bornSep) separateBornPairs(this);
    // 6. arms: collision-aware reach, acquisitions, retention demands, shared budget, reciprocal forces (once)
    this.arms?.preStep();
    // 6b. plan 09: effort applied after the shared allocation, under its power and work caps, as internal torque pairs
    for (const pl of this.players) if (pl.fall) this.fall!.apply(pl.fall, this.arms?.effortScale.get(pl.id));
    // 7. solve
    this.physics.step();
    this.steps++;
    // numerical health first: a non-finite solved state stops the substep and the tick before anything reads it
    if (!this.numericallyHealthy()) return;
    for (const pl of this.players) {
      if (pl.rag) auditEnvelope(pl.rag, this.physics.dt);
      if (pl.fall) this.fall!.audit(pl.fall);
    }
    if (this.def.legGuard?.physicalLegs) observePhysicalLegs(this);
    // 8. read solved state; 9-10. reconstruct arms against solved roots, release failures, classify wraps
    observeContacts(this, false);
    this.arms?.postStep();
    // 9. lean / recovery envelope; loss is queued for the next controlled boundary
    if (this.balanced) this.evaluateBalance();
    // 10. sim-owned physical pose from the solved state (presentation, next handoff candidate, rule queries)
    updatePoses(this, this.physics.dt);
    // 11. rule observer (observation only)
    if (this.rules && this.result === 'running') observeRules(this);
    for (const pl of this.players) {
      pl.prevVy = pl.lastVy;
      pl.lastVy = this.bulk(pl).v.y;
    }
    this.opts.onSubstep?.(this);
  }


  /** Plan 08: the bounded height drop preparation requests (m), continuous with its weight; 0 without a locomotion profile. */
  prepDrop(pl: PlayerRuntime): number {
    return prepDropM(this, pl);
  }

  /** Labelled diagnostic external forces at the COM (plan 06a load fixtures); after the support force. */
  private applyDiagnosticForces(): void {
    for (const d of this.def.diagnostics?.forces ?? []) {
      if (this.t < d.fromS - 1e-9 || this.t >= d.toS - 1e-9) continue;
      const pl = this.byId.get(d.playerId);
      if (!pl) continue;
      if (pl.rag) pl.rag.bodies.core.addForce(vc(d.forceWorld), true);
      else pl.proxy.body.addForce(vc(d.forceWorld), true);
    }
    // plan 09 L4-F1: a labelled load across one ragdoll joint, an equal and opposite torque pair (parent frame)
    for (const d of this.def.diagnostics?.jointLoads ?? []) {
      if (this.t < d.fromS - 1e-9 || this.t >= d.toS - 1e-9) continue;
      const rag = this.byId.get(d.playerId)?.rag;
      const j = rag?.joints.find((x) => x.id === d.joint);
      if (!rag || !j) continue;
      const t = qRot(rag.bodies[j.parent].rotation(), d.torqueParentNm);
      rag.bodies[j.child].addTorque(t, true);
      rag.bodies[j.parent].addTorque(neg(t), true);
    }
    for (const d of this.def.diagnostics?.limitLoads ?? []) {
      if (this.t < d.fromS - 1e-9 || this.t >= d.toS - 1e-9) continue;
      const rag = this.byId.get(d.playerId)?.rag;
      const j = rag?.joints.find((x) => x.id === d.joint);
      if (!rag || !j) continue;
      const t = scale(limitGradients(rag, j)[d.limit], d.torqueNm);
      rag.bodies[j.child].addTorque(t, true);
      rag.bodies[j.parent].addTorque(neg(t), true);
    }
  }

  /** Diagnostic conversion condition (RH-F7): vertical motion of the bulk since the previous solve. */
  private conversionCondition(pl: PlayerRuntime, when: 'rising' | 'falling' | 'top' | 'bottom' | undefined): boolean {
    if (!when) return true;
    const vy = pl.lastVy;
    if (when === 'rising') return vy > 0.05;
    if (when === 'falling') return vy < -0.05;
    // an extremum lies in the last solve: the vertical velocity changed sign across it
    if (when === 'top') return pl.prevVy > 0 && vy <= 0;
    return pl.prevVy < 0 && vy >= 0;
  }

  /**
   * Contact motion M2: the carrier's brace from his observed snapshot (his controller's delay): the opponents' centres of
   * mass and velocities, his achieved facing, the snapshot's solved contacts. A ragdoll keeps its last state (nothing reads
   * it); a falling proxy or a referee ending lets the brace go.
   */
  /** Contact motion polish 1.1: the hinge from the posture request, while he is supported (hinge.ts). */
  private advanceHinge(pl: PlayerRuntime): void {
    if (pl.rag || pl.controlMode !== 'supported') {
      delete pl.hinge;
      return;
    }
    // polish 1.2, the ride-down's come-down: riding, the ride's own bounds (a hard trunk fold); with the carrier off his
    // support, his weight forward (the support under his body's own frame)
    const DN = pl.intent.ride ? this.def.wrap!.ride?.down : undefined;
    // (plan 16: a blocking player's hinge, his block's bounds, kept on the hinge while it unwinds after the block)
    const own = pl.block?.hinge ?? pl.hinge?.limits;
    const L = own ?? (DN ? { ...this.def.wrap!.strike!.hinge, ...DN.hinge } : this.def.wrap!.strike!.hinge);
    // (the come-down arriving, `WrapRideDown.arrive`: with the carrier off his support the fold brakes to its end)
    const AR = DN?.arrive;
    const downTgt = (): boolean => {
      const tid = this.def.focus?.[pl.id];
      const tgt = tid ? this.players.find((p) => p.id === tid) : undefined;
      return !!tgt && tgt.controlMode !== 'supported';
    };
    const arrive = AR && downTgt() ? { law: AR, omega: vc(this.coreBody(pl).angvel()) } : undefined;
    const h = advanceHinge(pl.hinge, pl.intent.posture?.hinge, L, { ...this.coreBody(pl).rotation() }, pl.balance.desiredUp, this.physics.dt, arrive);
    if (h && DN?.weightForward) {
      // (arriving, the topple ends as the braking begins)
      if (downTgt() && !h.braking) h.bodyPivot = true;
      else delete h.bodyPivot;
    } else if (h) delete h.bodyPivot;
    if (h && own) h.limits = own;
    if (h) pl.hinge = h;
    else delete pl.hinge;
  }

  /**
   * Plan 16: a blocking player's engaged state (advanceBlockState, controllers/block.ts) from his request this substep
   * and whether anything holds between him and his man after the last solve: a palm push either way, or their bodies
   * touching. A falling player, or one who no longer asks to block, has none.
   */
  private advanceBlock(pl: PlayerRuntime): void {
    const req = pl.controlMode === 'supported' && !pl.rag ? pl.intent.block : undefined;
    const tid = req?.request.target;
    let on = false;
    if (tid) {
      if (this.arms)
        for (const s of ['left', 'right'] as ArmSide[]) {
          if (this.arms.pushOf(pl.id, s)?.targetId === tid) on = true;
          if (this.arms.pushOf(tid, s)?.targetId === pl.id) on = true;
        }
      if ((this.contactObs[pl.id] ?? []).some((o) => o.other === tid)) on = true;
    }
    const r = advanceBlockState(pl.block, req, on, this.t, this.opts.debug?.block);
    // (p55, space: the pair's facts against the blocker's line to the point, and the rep so far)
    if (r.st && req?.profile.space && req.request.point) this.advanceSpace(pl, r.st, req.request, req.profile.space);
    // (p45, the inside lane: won by who gets there, once, and kept with the engaged state)
    if (r.st && req?.profile.lanes && !r.st.lane && tid && this.arms) {
      const him = this.players.find((o) => o.id === tid);
      const S = req.profile.lanes.onStrike;
      const mine = him ? this.laneTouch(pl, him, S) : undefined;
      const his = him ? this.laneTouch(him, pl, S) : undefined;
      const tie = req.profile.lanes.tie;
      const lane = mine && his ? decideLane(mine, his, req.profile.lanes.callM, tie, S) : undefined;
      if (lane) {
        r.st.lane = lane;
        this.emit('blockLane', pl.id, { lane, target: tid, awayM: mine!.awayM, hisAwayM: his!.awayM, hipM: mine!.hipM, hisHipM: his!.hipM, ...(tie ? { drives: !!mine!.drives, hisDrives: !!his!.drives } : {}), ...(S ? { thrown: !!mine!.thrown, hisThrown: !!his!.thrown, effort: mine!.effort ?? null, hisEffort: his!.effort ?? null } : {}) });
      }
    }
    // (p50, the hand fight: each hand's own state, his controller's part and what holds of it, its lane his)
    if (r.st && req?.profile.handFight) {
      const A = this.arms;
      const fact = (s: ArmSide) => ({ on: !!A && !!tid && A.pushOf(pl.id, s)?.targetId === tid, folded: !!A && A.pushFolded(pl.id, s) });
      const was = r.st.hands;
      r.st.hands = advanceHands(was, req.hands, { left: fact('left'), right: fact('right') }, r.st.lane, this.t, !!this.opts.debug?.block?.handsLaneUncalled);
      for (const s of ['left', 'right'] as ArmSide[]) {
        const h = r.st.hands[s];
        const w = was?.[s];
        if (h.doing === 'swiping' && w?.doing !== 'swiping') this.emit('handSwipe', pl.id, { hand: s, at: h.swipe!.at, n: h.swipe!.n, target: tid ?? null });
        if (w?.doing === 'swiping' && h.doing !== 'swiping') this.emit('handSwipeEnd', pl.id, { hand: s, at: w.swipe!.at, n: w.swipe!.n, hit: w.hit !== undefined && w.hit >= w.since, heldS: round(this.t - w.since, 4) });
        // (p52, the re-punch: begun, its punch thrown (inside: its gap open), ended (landed: on him))
        if (h.doing === 'repunching' && w?.doing !== 'repunching') this.emit('handRePunch', pl.id, { hand: s, n: h.rePunch!.n, target: tid ?? null, ...(h.rePunch!.regain ? { regain: true } : {}) });
        if (h.rePunch?.stage === 'punch' && w?.rePunch?.stage === 'load') this.emit('handRePunchThrown', pl.id, { hand: s, n: h.rePunch.n, inside: !!h.rePunch.inside });
        // (p55, the rip: begun, driven, running past, ended (lifted: his man's arm; ran: past or back in front))
        if (h.doing === 'ripping' && w?.doing !== 'ripping') this.emit('handRip', pl.id, { hand: s, n: h.rip!.n, target: tid ?? null });
        if (h.rip?.stage === 'drive' && w?.rip?.stage === 'load') this.emit('handRipDrive', pl.id, { hand: s, n: h.rip.n });
        if (h.rip?.stage === 'run' && w?.rip?.stage === 'drive') this.emit('handRipRun', pl.id, { hand: s, n: h.rip.n });
        // (p58, a club and run: running past from the load, on the club)
        if (h.rip?.stage === 'run' && w?.rip?.stage === 'load') this.emit('handRipRun', pl.id, { hand: s, n: h.rip.n, club: true });
        if (w?.doing === 'ripping' && h.doing !== 'ripping') this.emit('handRipEnd', pl.id, { hand: s, n: w.rip!.n, lifted: w.rip!.liftT !== undefined, ran: w.rip!.stage === 'run', heldS: round(this.t - w.since, 4) });
        if (w?.doing === 'repunching' && h.doing !== 'repunching') this.emit('handRePunchEnd', pl.id, { hand: s, n: w.rePunch!.n, landed: h.doing === 'home', lane: h.lane ?? null, heldS: round(this.t - w.since, 4) });
      }
      // (p53, the hands' sides: the defense's re-punch landed is his strike; the offense's hands' holds)
      const SD = req.profile.handFight.sides;
      if (SD) this.advanceSides(pl, r.st, req, was, SD);
    }
    if (r.st) pl.block = r.st;
    else delete pl.block;
    if (r.change) this.emit('blockPhase', pl.id, { from: r.change.from, to: r.change.to, target: r.st?.target ?? null });
  }

  /**
   * Plan 16 (p55, `BlockSpace`): one substep of a man's space state (`nextSpace`) from the pair's centres (their bodies as
   * they stand) and his request's point; the blocker is the offense man, the rusher the defense. His man down, the
   * rusher's distance to the point goes on (his facts against the blocker as they last were); the blocker's stops. Events:
   * `spacePast`, `spaceReached`; (p59, the request's `ballOutT`) `ballOut`, with the rep's result; (p61, the space's
   * `driven`) `spaceDriven`, the blocker driven to the point, with the rep's result.
   */
  private advanceSpace(pl: PlayerRuntime, st: BlockState, R: BlockRequest, S: BlockSpace): void {
    const side = blockSide(R);
    if ((side !== 'offense' && side !== 'defense') || !R.point) return;
    const him = this.players.find((o) => o.id === R.target);
    const mine = vc(pl.proxy.body.translation());
    const was = st.space;
    let f: SpaceFacts;
    // (p61, `driven`: the blocker's centre to the point, both men up)
    let blockerM: number | undefined;
    if (!him || him.rag || him.controlMode !== 'supported') {
      if (side === 'offense' || !was) return;
      f = { offM: was.offM, aheadM: was.aheadM, toPointM: len(horiz(sub(R.point, mine))) };
    } else {
      const his = vc(him.proxy.body.translation());
      f = side === 'offense' ? spaceFacts(mine, his, R.point) : spaceFacts(his, mine, R.point);
      if (S.driven) blockerM = len(horiz(sub(R.point, side === 'offense' ? mine : his)));
    }
    const sp = nextSpace(was, f, this.t, S, R.ballOutT, blockerM);
    st.space = sp;
    pl.spaceRep = sp;
    const rusher = side === 'defense' ? pl.id : R.target;
    if (sp.pastT !== undefined && was?.pastT === undefined) this.emit('spacePast', pl.id, { rusher, offM: round(sp.offM, 4), aheadM: round(sp.aheadM, 4) });
    if (sp.reachedT !== undefined && was?.reachedT === undefined) this.emit('spaceReached', pl.id, { rusher, toPointM: round(sp.toPointM, 4) });
    // (p59, the throw clock: the ball out, the rep's result)
    // (p61, `driven`: the blocker driven to the point, the rep's result)
    if (sp.drivenT !== undefined && was?.drivenT === undefined) this.emit('spaceDriven', pl.id, { rusher, won: sp.won, blockerToPointM: round(blockerM ?? NaN, 4), offM: round(sp.offM, 4), aheadM: round(sp.aheadM, 4) });
    if (sp.ballOutT !== undefined && was?.ballOutT === undefined) this.emit('ballOut', pl.id, { rusher, won: sp.won, toPointM: round(sp.toPointM, 4), offM: round(sp.offM, 4), aheadM: round(sp.aheadM, 4) });
  }

  /**
   * Plan 16 (p53, `HandSides`): one substep of a blocker's sides in the hand fight, after his hands' own (`advanceHands`).
   * A re-punch of his that ended on his man puts him back under (his contest's `beaten` cut to his stood level's excess
   * over his man's); on defense it is his strike (`BlockState.struckT`). On offense, each hand's hold
   * (`nextHold`): his man square in front of him (their bodies as they stand), the patch inside his man's frame (his
   * body's frame), his stood level; a hold kept outside its
   * conditions counts in his `holdingS`. Events: `handStrike`, `handHold`, `handHoldEnd`.
   */
  private advanceSides(pl: PlayerRuntime, st: BlockState, req: NonNullable<PlayerRuntime['intent']['block']>, was: BlockState['hands'], SD: HandSides): void {
    const H = st.hands!;
    const side = blockSide(req.request);
    const him = this.players.find((o) => o.id === st.target);
    st.holdingS ??= 0;
    for (const s of ['left', 'right'] as ArmSide[]) if (was?.[s]?.doing === 'repunching' && H[s].doing === 'home') {
      // (a re-punch landed: his load and punch have him back under, how far he is beaten only what his stood level has
      // over his man's now)
      const C = st.contest;
      if (C?.beaten !== undefined && !this.opts.debug?.block?.reloadFree) C.beaten = Math.max(0, C.level - (him?.block?.contest?.level ?? 0));
      if (side !== 'defense') continue;
      st.struckT = this.t;
      this.emit('handStrike', pl.id, { hand: s, target: st.target });
    }
    if (side !== 'offense') return;
    const A = this.arms;
    if (!him || !A) return;
    const me = pl.proxy.body;
    const hb = him.proxy.body;
    const hq = hb.rotation();
    const ht = vc(hb.translation());
    // (p55, space: the rusher off his centre by half a man, or past him, is not in front)
    const front = squareInFront(SD.hold, vc(me.translation()), levelForwardOf(me.rotation()), ht, levelForwardOf(hq)) && (this.opts.debug?.block?.spaceFrontless || spaceFront(req.profile.space, st.space));
    const M = { rule: SD.hold, offense: true, front, level: st.contest?.level ?? 0 };
    for (const s of ['left', 'right'] as ArmSide[]) {
      const pu2 = A.pushOf(pl.id, s);
      const mine = pu2?.targetId === st.target ? pu2 : null;
      const f = { on: H[s].on, folded: H[s].on && !H[s].pushing, ...(mine ? { push: mine.id } : {}), inFrame: !!mine && inFrame(SD.hold, qInvRot(hq, sub(mine.pointWorld, ht))) };
      const o = nextHold(was?.[s], f, M, this.t, !!this.opts.debug?.block?.holdKeeps);
      const h = H[s];
      if (o.hold) h.hold = o.hold;
      else delete h.hold;
      if (o.holdEnded !== undefined) h.holdEnded = o.holdEnded;
      else delete h.holdEnded;
      if (o.began) this.emit('handHold', pl.id, { hand: s, target: st.target, push: o.hold!.push });
      if (o.ended) this.emit('handHoldEnd', pl.id, { hand: s, target: st.target, why: o.ended, heldS: round(this.t - was![s].hold!.since, 4) });
      if (o.kept) st.holdingS += this.physics.dt;
    }
  }

  /**
   * Plan 16 (p50, the hand fight, `HandSwipe`): every chop under way against the arm it is for, as both men are shown (the
   * last solve's poses), the men in id order (the same whichever is advanced first): his palm's ball within `hitTolM` of
   * that forearm's capsule meets it. The swiping hand's state takes the hit; his man's arm is knocked (`ArmSystem.knock`:
   * his palm push on it ends) and, with the hand fight, his hand's state the knock (`HandKnockFact`: the chop's line off
   * his forearm, his palm where it met him).
   */
  private handContacts(): void {
    const R = this.def.ragdoll;
    if (!R || this.opts.debug?.block?.swipeMisses) return;
    for (const p of [...this.players].sort((a, b) => (a.id < b.id ? -1 : a.id > b.id ? 1 : 0))) {
      const H = p.block?.hands;
      const S = p.intent.block?.profile.handFight?.swipe;
      const RP = p.intent.block?.profile.handFight?.rePunch;
      const RR = p.intent.block?.profile.handFight?.rip;
      const him = p.block ? this.players.find((o) => o.id === p.block!.target) : undefined;
      if (!H || (!S && !RP && !RR) || !p.pose || p.rag || !him?.pose || him.rag) continue;
      const L = p.pose.jointLandmarksWorld;
      const M = him.pose.jointLandmarksWorld;
      for (const side of ['left', 'right'] as ArmSide[]) {
        const h = H[side];
        if (RP && h.doing === 'repunching') {
          this.rePunchContact(p, him, side, RP, R);
          continue;
        }
        if (RR && h.doing === 'ripping') {
          this.ripContact(p, him, side, RR, R);
          continue;
        }
        if (!S) continue;
        const w = h.swipe;
        if (h.doing !== 'swiping' || !w || w.stage !== 'chop' || (h.hit !== undefined && h.hit >= h.since)) continue;
        const C = w.club ? p.intent.block?.profile.handFight?.club : undefined;
        if (C) {
          this.clubContact(p, him, side, C, R);
          continue;
        }
        const palm = armShapes(R, side, L[`${side}Shoulder`], L[`${side}Elbow`], L[`${side}Wrist`], L[`${side}Palm`])[2];
        const fa = armShapes(R, w.at, M[`${w.at}Shoulder`], M[`${w.at}Elbow`], M[`${w.at}Wrist`], M[`${w.at}Palm`])[1];
        if (palm.kind !== 'ball' || fa.kind !== 'capsule') continue;
        const ab = sub(fa.b, fa.a);
        const u = clamp(dot(sub(palm.c, fa.a), ab) / Math.max(1e-12, dot(ab, ab)), 0, 1);
        const gapM = len(sub(palm.c, addScaled(fa.a, ab, u))) - palm.r - fa.r;
        if (gapM > S.hitTolM) continue;
        h.hit = this.t;
        const axis = norm(ab, v3(1, 0, 0));
        const chop = w.throughW ? sub(w.throughW, palm.c) : v3(0, -1, 0);
        const dirW = norm(sub(chop, scale(axis, dot(chop, axis))), v3(0, -1, 0));
        const ended = this.arms?.knock(him.id, w.at) ?? false;
        const k = him.block?.hands?.[w.at];
        if (k && him.block?.target === p.id) k.knock = { t: this.t, dirW, palmW: { ...M[`${w.at}Palm`] }, by: p.id, ended };
        this.emit('handKnock', p.id, { hand: side, target: him.id, at: w.at, n: w.n, pushEnded: ended, gapM: round(gapM, 4) });
      }
    }
  }

  /**
   * Plan 16 (p58, `HandClub`): p's club on hand `side` (a swipe in its chop, along the club's arc), against his man's arm it
   * is for as both are shown: his palm's ball or his forearm within `hitTolM` of that upper arm or forearm is the hit,
   * once. That arm is knocked (`ArmSystem.knock`: a palm push on it ends) and its hand takes the knock (`HandKnockFact`,
   * along the line to the club's follow-through end, `club: true`: the motor step's shove and his body's), whether it was
   * on him or not.
   */
  private clubContact(p: PlayerRuntime, him: PlayerRuntime, side: ArmSide, C: HandClub, R: RagdollProfile): void {
    const h = p.block!.hands![side];
    const w = h.swipe!;
    const L = p.pose!.jointLandmarksWorld;
    const M = him.pose!.jointLandmarksWorld;
    const [, mf, palm] = armShapes(R, side, L[`${side}Shoulder`], L[`${side}Elbow`], L[`${side}Wrist`], L[`${side}Palm`]);
    const [ua, fa] = armShapes(R, w.at, M[`${w.at}Shoulder`], M[`${w.at}Elbow`], M[`${w.at}Wrist`], M[`${w.at}Palm`]);
    let gapM = Infinity;
    for (const x of [palm, mf]) for (const y of [ua, fa]) {
      if (y.kind !== 'capsule') continue;
      if (x.kind === 'ball') gapM = Math.min(gapM, Math.sqrt(segmentDistanceSq(x.c, x.c, y.a, y.b)) - x.r - y.r);
      else if (x.kind === 'capsule') gapM = Math.min(gapM, Math.sqrt(segmentDistanceSq(x.a, x.b, y.a, y.b)) - x.r - y.r);
    }
    if (gapM > C.hitTolM) return;
    h.hit = this.t;
    const pc = palm.kind === 'ball' ? palm.c : L[`${side}Palm`];
    const dirW = norm(w.throughW ? sub(w.throughW, pc) : v3(0, -1, 0), v3(0, -1, 0));
    const ended = this.arms?.knock(him.id, w.at) ?? false;
    const k = him.block?.hands?.[w.at];
    if (k && him.block?.target === p.id) k.knock = { t: this.t, dirW, palmW: { ...M[`${w.at}Palm`] }, by: p.id, ended, club: true };
    this.emit('handKnock', p.id, { hand: side, target: him.id, at: w.at, n: w.n, pushEnded: ended, gapM: round(gapM, 4), club: true });
  }

  /**
   * Plan 16 (p52, `HandRePunch`): p's re-punch on hand `side`, punching inside, against his man as both are shown: his palm's
   * ball or his forearm within `hitTolM` of his man's forearm on that side (my right at his left), or his push on him
   * (landed), washes that arm once: its push ends (`ArmSystem.knock`) and its hand takes the knock (`HandKnockFact`, along
   * `wash`: up, out to his side and back toward him; `wash: true`, opening nothing), its lane the outside; the punching
   * hand's lane the inside. Fault (`BlockDebug.rePunchNoWash`): the punch meets the arm and washes nothing.
   */
  private rePunchContact(p: PlayerRuntime, him: PlayerRuntime, side: ArmSide, RP: HandRePunch, R: RagdollProfile): void {
    const h = p.block!.hands![side];
    const w = h.rePunch;
    if (!w || w.stage !== 'punch' || !w.inside || (h.hit !== undefined && h.hit >= h.since)) return;
    const at: ArmSide = side === 'right' ? 'left' : 'right';
    const L = p.pose!.jointLandmarksWorld;
    const M = him.pose!.jointLandmarksWorld;
    const landed = this.arms?.pushOf(p.id, side)?.targetId === him.id;
    const palm = armShapes(R, side, L[`${side}Shoulder`], L[`${side}Elbow`], L[`${side}Wrist`], L[`${side}Palm`])[2];
    const fa = armShapes(R, at, M[`${at}Shoulder`], M[`${at}Elbow`], M[`${at}Wrist`], M[`${at}Palm`])[1];
    // (his forearm against my palm's ball and my forearm, as shown)
    const mf = armShapes(R, side, L[`${side}Shoulder`], L[`${side}Elbow`], L[`${side}Wrist`], L[`${side}Palm`])[1];
    let gapM = Infinity;
    if (fa.kind === 'capsule') {
      if (palm.kind === 'ball') gapM = Math.sqrt(segmentDistanceSq(palm.c, palm.c, fa.a, fa.b)) - palm.r - fa.r;
      if (mf.kind === 'capsule') gapM = Math.min(gapM, Math.sqrt(segmentDistanceSq(mf.a, mf.b, fa.a, fa.b)) - mf.r - fa.r);
    }
    if (!landed && gapM > RP.hitTolM) return;
    h.hit = this.t;
    if (this.opts.debug?.block?.rePunchNoWash) return;
    h.lane = 'inside';
    const root = vc(him.proxy.body.translation());
    const outH = horiz(sub(M[`${at}Shoulder`], root));
    const back = norm(horiz(sub(root, vc(p.proxy.body.translation()))), v3(0, 0, 1));
    const dirW = norm(add(addScaled(scale(norm(outH, v3(1, 0, 0)), RP.wash.out), back, RP.wash.back), v3(0, RP.wash.up, 0)), v3(0, 1, 0));
    const ended = this.arms?.knock(him.id, at) ?? false;
    const k = him.block?.hands?.[at];
    if (k && him.block?.target === p.id) {
      // (p53, a hand fight with sides: the washed arm's elbow turned from the pole its pose had)
      const pole = him.intent.block?.profile.handFight?.sides ? this.arms?.poleOf(him.id, at) : null;
      const from = pole ? { poleL: pole } : {};
      k.knock = { t: this.t, dirW, palmW: { ...M[`${at}Palm`] }, by: p.id, ended, wash: true, ...from };
      k.lane = 'outside';
    }
    this.emit('handWash', p.id, { hand: side, target: him.id, at, n: w.n, pushEnded: ended, landed, gapM: Number.isFinite(gapM) ? round(gapM, 4) : null });
  }

  /**
   * Plan 16 (p55, `HandRip`): p's rip on hand `side`, driving, against his man as both are shown: his palm's ball or his
   * forearm within `hitTolM` of his man's arm on that side (upper arm or forearm), with p off his man's centre by half a man
   * and not past (p's `BlockState.space`), lifts that arm once: its push ends (`ArmSystem.knock`, so its hold breaks) and
   * its hand takes the knock (`HandKnockFact`, along `lift`: up, out to his side and back toward him; `lift: true`, opening
   * nothing; with sides, its elbow turned from the pole its pose had). Square in front, nothing. Fault
   * (`BlockDebug.ripUngated`): whatever the pair's facts.
   */
  private ripContact(p: PlayerRuntime, him: PlayerRuntime, side: ArmSide, RR: HandRip, R: RagdollProfile): void {
    const h = p.block!.hands![side];
    const w = h.rip;
    if (!w || w.stage !== 'drive' || (h.hit !== undefined && h.hit >= w.stageT)) return;
    const sp = p.block!.space;
    const SP = p.intent.block?.profile.space;
    if (!this.opts.debug?.block?.ripUngated && !(sp && SP && Math.abs(sp.offM) >= SP.halfManM && sp.pastT === undefined)) return;
    const L = p.pose!.jointLandmarksWorld;
    const M = him.pose!.jointLandmarksWorld;
    const [, mf, palm] = armShapes(R, side, L[`${side}Shoulder`], L[`${side}Elbow`], L[`${side}Wrist`], L[`${side}Palm`]);
    const [ua, fa] = armShapes(R, side, M[`${side}Shoulder`], M[`${side}Elbow`], M[`${side}Wrist`], M[`${side}Palm`]);
    let gapM = Infinity;
    for (const x of [palm, mf]) for (const y of [ua, fa]) {
      if (y.kind !== 'capsule') continue;
      if (x.kind === 'ball') gapM = Math.min(gapM, Math.sqrt(segmentDistanceSq(x.c, x.c, y.a, y.b)) - x.r - y.r);
      else if (x.kind === 'capsule') gapM = Math.min(gapM, Math.sqrt(segmentDistanceSq(x.a, x.b, y.a, y.b)) - x.r - y.r);
    }
    if (gapM > RR.hitTolM) return;
    h.hit = this.t;
    const root = vc(him.proxy.body.translation());
    const outH = norm(horiz(sub(M[`${side}Shoulder`], root)), v3(1, 0, 0));
    const back = norm(horiz(sub(root, vc(p.proxy.body.translation()))), v3(0, 0, 1));
    const dirW = norm(add(addScaled(scale(outH, RR.lift.out), back, RR.lift.back), v3(0, RR.lift.up, 0)), v3(0, 1, 0));
    const ended = this.arms?.knock(him.id, side) ?? false;
    const k = him.block?.hands?.[side];
    if (k && him.block?.target === p.id) {
      const pole = him.intent.block?.profile.handFight?.sides ? this.arms?.poleOf(him.id, side) : null;
      k.knock = { t: this.t, dirW, palmW: { ...M[`${side}Palm`] }, by: p.id, ended, lift: true, ...(pole ? { poleL: pole } : {}) };
    }
    this.emit('handRipLift', p.id, { hand: side, target: him.id, n: w.n, pushEnded: ended, offM: sp ? round(sp.offM, 4) : null, gapM: round(gapM, 4) });
  }

  /**
   * Plan 16 (p45, `decideLane`): p's palms against o: how far his nearer palm is short of o's chest (along the level line
   * from p to o, to o's torso front as his body stands; 0 with a palm push on o), p's hips' height (his root's), and (p46)
   * whether p drives; (p48) whether his strike is thrown, from this substep's snapshot (his punch as the last substep left
   * it, the same for both men whichever is advanced first: in strike or drive; a palm on o; a profile without a strike,
   * always), his effort and his id (`onStrike`, the call's).
   */
  private laneTouch(p: PlayerRuntime, o: PlayerRuntime, onStrike?: true): LaneTouch {
    const pt = vc(p.proxy.body.translation());
    const ot = vc(o.proxy.body.translation());
    const u = horiz(sub(ot, pt));
    const n = len(u) > 1e-9 ? scale(u, 1 / len(u)) : v3(0, 0, 1);
    const T = o.body.kind === 'upperBodyCompound' ? o.body.compound.torso : undefined;
    const front = T ? T.center.z + T.halfExtents.z : 0;
    let away = Infinity;
    let on = false;
    for (const s of ['left', 'right'] as ArmSide[]) {
      const pu = this.arms?.pushOf(p.id, s);
      if (pu && pu.targetId === o.id) away = 0;
      if (pu && pu.targetId === o.id) on = true;
      const palm = this.arms?.palmOf(p.id, s);
      if (palm) away = Math.min(away, Math.max(0, dot(sub(ot, palm), n) - front));
    }
    const B = p.intent.block;
    if (!onStrike) return { awayM: away, hipM: pt.y, drives: B?.request.intent === 'drive' };
    const ph = this.history[this.history.length - 1]?.block?.[p.id]?.punch?.phase;
    // (p61, a bull: his hands carried at his man from the charge, thrown with it)
    const bull = !!B?.request.bull && !!B.profile.space?.bull;
    return { awayM: away, hipM: pt.y, drives: B?.request.intent === 'drive', thrown: on || (!!B && !B.profile.strike) || ph === 'strike' || ph === 'drive' || bull, effort: B?.request.effort ?? 0, id: p.id };
  }

  private advanceBrace(pl: PlayerRuntime): void {
    const P = this.def.brace!;
    // made on the first substep (a state captured without the profile resumes under it from rest)
    const st = (pl.brace ??= newCarrierBrace());
    if (pl.rag) return;
    const snap = this.observed(pl.controller.observationDelayS);
    const body = (o: PlayerRuntime): BraceBody => {
      const b = snap.bodies[o.id];
      return { id: o.id, com: b.centerOfMassWorld, v: b.linearVelocity, halfWidthM: torsoHalf(o.body).x };
    };
    const self: BraceSelf = { ...body(pl), forward: forwardOf(snap.bodies[pl.id].rotation) };
    const others = this.players.filter((o) => o !== pl);
    const touching = new Set((snap.contacts[pl.id] ?? []).map((c) => c.other));
    const ch = stepBrace(P, st, self, others.filter((o) => o.setup.role !== pl.setup.role).map(body), others.map(body), touching, pl.controlMode === 'supported' && !this.rules?.ending, this.physics.dt, this.opts.debug?.brace);
    if (ch) this.emit('brace', pl.id, { ...ch, tcS: ch.tcS === null ? null : round(ch.tcS, 4), bearingDeg: ch.bearingDeg === null ? null : round(ch.bearingDeg, 2) });
  }

  /** Plan 08: the locomotion mode from this substep's observations (solved contact, retention, opponents, falling). */
  private advanceLocoMode(pl: PlayerRuntime, dt: number): void {
    const P = this.def.locomotion;
    const st = pl.loco;
    if (!P || !st) return;
    const b = pl.proxy.body;
    const p = vc(b.translation());
    const v = vc(b.linvel());
    let closing = false;
    for (const o of this.players) {
      if (o === pl || o.setup.role === pl.setup.role) continue;
      const q = vc(this.coreBody(o).translation());
      const d = horiz(sub(q, p));
      const gap = len(d);
      const rel = horiz(sub(v, vc(this.coreBody(o).linvel())));
      if (gap <= P.contact.prepRangeM && gap > 1e-6 && dot(rel, d) / gap >= P.contact.prepClosingMps) closing = true;
    }
    const ch = advanceLoco(
      st,
      P,
      {
        contact: (this.contactObs[pl.id] ?? []).length > 0,
        retained: this.retained(pl),
        closing,
        falling: pl.controlMode === 'falling',
        clipSettled: !pl.run || Math.abs(pl.run.w - pl.run.wTarget) < 0.02,
      },
      this.t,
      dt,
    );
    if (ch) this.emit('locoMode', pl.id, ch);
    // plan 13e: the idle weight from this substep's mode, support and solved travel
    if (P.idle.cycle) advanceIdle(st, P, idleTarget(len(horiz(v)), st.mode === 'free' && pl.grounded && pl.controlMode === 'supported'), dt);
  }

  /**
   * Plan 13e: this player's idle phase (0..1) now, from simulation time and its index in the fixture's player list (not
   * the body order: a reversed order keeps every player's phase).
   */
  idlePhaseOf(pl: PlayerRuntime): number {
    return idlePhase(this.def.locomotion!.idle.cycle!, this.t, this.def.players.findIndex((p) => p.id === pl.id));
  }

  /**
   * Plan 13e: the idle cycle's weight sway as a velocity request. While the idle weight is above 0 and the player's own
   * request is zero, the drive gains the time derivative of the cycle's hips offset (leg-scaled, in the body's heading
   * frame), scaled by the idle weight: the motor moves the body, the planted feet stay where they are.
   */
  private idleSway(pl: PlayerRuntime): void {
    pl.sway = undefined;
    const P = this.def.locomotion;
    const C = P?.idle.cycle;
    if (!C || !P.idle.sway) return;
    const dt = this.physics.dt;
    const w = pl.loco?.idleW ?? 0;
    // (after a referee ending the physics settles passively: no sway either)
    if (pl.rag || this.rules?.ending || !(w > 0) || len(horiz(pl.intent.locomotion.desiredVelocityWorld)) > 0) {
      if (pl.swayM) pl.swayM = clampLen(pl.swayM, Math.max(0, len(pl.swayM) - IDLE_SWAY_UNWIND_MPS * dt));
      return;
    }
    const r = sampleIdle(C, this.idlePhaseOf(pl)).hipsV;
    const f = norm(horiz(forwardOf(this.coreBody(pl).rotation())), v3(0, 0, 1));
    const k = w * IDLE_POSE_RECORD.stance.legScale;
    // the clip's x is anatomical left; the body's left is on its own +X sign
    const lx = sideSignX(pl.body, 'left') * r.x * k;
    pl.sway = v3(lx * f.z + r.z * k * f.x, 0, -lx * f.x + r.z * k * f.z);
    pl.swayM = add(pl.swayM ?? v3(), scale(pl.sway, dt));
  }

  /**
   * A held grip, clamp, fall link or palm push on or by this player (owner or target); plan 16: or he is engaged in a
   * block, his own or another's on him (the engaged state, not this substep's holds), or (p41) firing out of his stance.
   */
  private retained(pl: PlayerRuntime): boolean {
    // (p41: his fire-out, `PunchState.fire`: the block's footwork from the snap)
    if (pl.block?.punch?.fire && pl.block.punch.phase !== 'drive' && !this.opts.debug?.block?.fireFree) return true;
    // (p59, `BlockSpace.set`: his kick slide, the block's footwork from the snap)
    if (pl.intent.block?.set && pl.controlMode === 'supported' && !pl.rag) return true;
    // (p57, `HandRip.free`: not his own engaged state, nor his man's on him, while he rips)
    const ripping = ripFree(pl.block?.hands, pl.intent.block?.profile.handFight);
    if (!this.opts.debug?.block?.feetIgnore && !ripping) for (const o of this.players) if (o.block?.phase === 'engaged' && (o === pl || o.block.target === pl.id)) return true;
    if (!this.arms) return false;
    for (const g of this.arms.grips.values()) if (g.ownerId === pl.id || g.targetId === pl.id) return true;
    for (const o of this.players)
      for (const s of ['left', 'right'] as ArmSide[]) {
        const c = this.arms.clampOf(o.id, s);
        if (c && (o === pl || c.targetId === pl.id)) return true;
        // polish 2.1: a fall link is the clamp carried on
        const l = this.arms.fallLink ? this.arms.linkOf(o.id, s) : null;
        if (l && (o === pl || l === pl.id)) return true;
        // plan 16: a palm push, by him or on him
        const pu = this.arms.pushOf(o.id, s);
        if (pu && (o === pl || pu.targetId === pl.id)) return true;
      }
    return false;
  }

  /**
   * Locomotion phase from solved travel: the procedural gait and the run-clip playback (once per substep; dt 0 =
   * initialization). Legacy support: called by pose generation after the solve (plan 06 order). Suspension: called
   * before the support force (plan 06a order); pose generation then only reads the phase.
   */
  advanceLocomotion(pl: PlayerRuntime, dt: number): void {
    if (pl.rag || pl.body.kind !== 'upperBodyCompound') return;
    const b = pl.proxy.body;
    const v = vc(b.linvel());
    const sp = len(horiz(v));
    if (dt > 0 && pl.grounded && pl.controlMode === 'supported') advanceGait(pl.gait, sp, dt);
    const P = this.def.runClips;
    if (!pl.run || !P) return;
    const st = pl.run;
    const core = this.poseOf(pl);
    const RP = this.def.ragdoll ?? DEFAULT_POSE_PROFILE;
    // while the clip is off its phase follows the procedural gait (and the gait follows the clip while it plays)
    if (st.w <= 0 && dt > 0) st.u = (((pl.gait.phase / (2 * Math.PI)) % 1) + 1) % 1;
    const off = st.w <= 0;
    const input = {
      coreP: core.p,
      forward: forwardOf(core.q),
      supported: pl.grounded && pl.controlMode === 'supported' && pl.loco?.mode !== 'contact',
      dt,
      initSpeed: sp,
      initDir: v,
      legM: RP.lengths.thigh + RP.lengths.shin,
      ...(P.walk ? { requestMps: len(horiz(pl.intent.locomotion.desiredVelocityWorld)), braking: (pl.sus?.brakeB ?? 0) > P.walk.brakeB } : {}),
    };
    // the audit's old composition has its own playback: a change of mode changes the clip's weight target
    if (this.opts.transitionAudit) auditPlayback(this, pl, st, P, input, dt);
    advanceRunPlayback(st, P, input);
    if (pl.feet?.profile.compose) followClipWeight(st, dt, this.def.locomotion!.contact.clipWeightRadPerS);
    // plan 08: a clip that comes in takes the phase of the achieved feet (the foot taking the next stance), not the gait's
    const back = !!pl.feet?.clipBack;
    if (pl.feet) pl.feet.clipBack = false;
    if ((off || back) && st.w > 0 && pl.feet?.profile.compose) {
      const hips = { left: toWorld(core, hipLocal(pl.body, 'left')), right: toWorld(core, hipLocal(pl.body, 'right')) };
      const dir = v3(Math.sin(st.heading), 0, Math.cos(st.heading));
      const join = clipJoin(pl.feet, hips, dir, v);
      if (join) {
        const was = st.u + (st.uSlip ?? 0);
        st.u = joinPhase(st, P, join.side, join.offsetM, join.delayS, RP.lengths.thigh + RP.lengths.shin);
        st.uSlip = ((((was - st.u + 0.5) % 1) + 1) % 1) - 0.5;
      }
    }
    if (st.w > 0) pl.gait.phase = 2 * Math.PI * st.u;
  }

  /** The referee ending recorded by the rule observer (frozen; null when none). */
  get ending(): RuleEnding | null {
    return this.rules?.ending ?? null;
  }

  /**
   * Contact motion polish 1.2, the ride-down (`WrapProfile.ride`): a riding tackler (`PlayerIntent.ride`) whose legs lean
   * under `ride.leanDeg` toward the carrier (within 60 deg of the line to him: one can lean on a man only toward him) is
   * held up by him while an arm holds him (a clamp or grip on the focus) with the other arm or his body on him too (a
   * solved contact between them).
   */
  private rideSupported(pl: PlayerRuntime, thetaRad: number, legsUp: Vec3): boolean {
    const RD = this.def.wrap?.ride;
    if (!RD || !pl.intent.ride || !this.arms || thetaRad >= (RD.leanDeg * Math.PI) / 180) return false;
    if (this.opts.debug?.wrap?.rideNoHoldCheck) return true;
    const tid = this.def.focus?.[pl.id];
    const tgt = tid ? this.players.find((p) => p.id === tid) : undefined;
    if (!tid || !tgt) return false;
    const toward = horiz(sub(vc(this.coreBody(tgt).translation()), vc(this.coreBody(pl).translation())));
    const lean = horiz(legsUp);
    if (len(lean) > 1e-6 && len(toward) > 1e-6 && dot(norm(lean), norm(toward)) < 0.5) return false;
    const grips = [...this.arms.grips.values()];
    const holds = (['left', 'right'] as ArmSide[]).filter((s) => this.arms!.clampOf(pl.id, s)?.targetId === tid || grips.some((g) => g.ownerId === pl.id && g.arm === s && g.targetId === tid)).length;
    return holds === 2 || (holds === 1 && (this.contactObs[pl.id] ?? []).some((c) => c.other === tid));
  }

  /**
   * Contact motion polish 1.2, the ride-down's come-down (`WrapRideDown`): a riding tackler whose carrier (the focus) is
   * off his support, with no foot to stand on (under the stepping model, plan 15: neither foot can follow his hips,
   * `standsNowhere`; under the reactive planner: no planted foot; without the foot plan: no support), no solved contact
   * with the carrier and no clamp or grip on him. Under the stepping model (plan 15 step 4b, while it owns the feet): no
   * foot can get under his hips (`footUnder`), no contact of his body (not his legs) with the carrier, and no clamp or
   * grip on him unless the carrier is down (core within `carrierDownM`, or the play ended); FootDebug.stepsRideAnyFoot (a
   * fault) reads as without it.
   */
  private rideUnsupported(pl: PlayerRuntime): boolean {
    const tid = this.def.focus?.[pl.id];
    const tgt = tid ? this.players.find((p) => p.id === tid) : undefined;
    if (!tid || !tgt || tgt.controlMode === 'supported') return false;
    const F = pl.feet;
    const UH = !!F?.stepsOwn && !this.opts.debug?.foot?.stepsRideAnyFoot;
    const stands = F ? (F.stepsOwn ? (UH ? footUnder(F) : !standsNowhere(F)) : (['left', 'right'] as ArmSide[]).some((s) => F.feet[s].mode === 'planted')) : pl.grounded;
    if (stands || (this.contactObs[pl.id] ?? []).some((c) => c.other === tid && !(UH && (c.ownRegion === 'thigh' || c.ownRegion === 'shin' || c.ownRegion === 'shoe')))) return false;
    if (UH && (this.coreBody(tgt).translation().y <= (this.def.wrap?.ride?.carrierDownM ?? -Infinity) || !!this.rules?.ending)) return true;
    const grips = this.arms ? [...this.arms.grips.values()] : [];
    return !(['left', 'right'] as ArmSide[]).some((s) => this.arms?.clampOf(pl.id, s)?.targetId === tid || grips.some((g) => g.ownerId === pl.id && g.arm === s && g.targetId === tid));
  }

  /**
   * Contact motion polish 1.4, the bound-legs fall (`WrapBind`): runs the clauses' clocks of a supported carrier and
   * returns the clause that has bound him (held for `confirmS`), with his holder and the clock's age; null otherwise. The
   * holder is a supported player whose focus he is, with a secure hold on him (the drive's test, from the arms' and the
   * contacts' observation of this solve); under `WrapBind.linked` (polish 2.3) also, for clause (a), a player off his feet
   * whose focus he is with his live fall links low on him (`linked`: how many); under `WrapBind.behind` (polish 2.4) clause
   * (c), a supported player whose drive on him is from behind (`PlayerIntent.behind`) with an arm's clamp or grip on him.
   */
  private boundLegs(pl: PlayerRuntime, thetaRad: number): { clause: 'a' | 'b' | 'c'; holder: PlayerId; heldS: number; linked?: number } | null {
    const W = this.def.wrap!;
    const BD = W.bind!;
    const dbg = this.opts.debug?.wrap;
    const grace = W.commit?.graceS ?? 0;
    const st = (pl.bind ??= { a: { since: null, lastT: -Infinity }, b: { since: null, lastT: -Infinity }, holder: null });
    const sides: ArmSide[] = ['left', 'right'];
    let low = false;
    let holder: PlayerRuntime | undefined;
    for (const h of this.players) {
      if (h === pl || h.controlMode !== 'supported' || h.rag || this.def.focus?.[h.id] !== pl.id || !this.arms) continue;
      const ob = this.arms.obs(h.id) ?? {};
      // the drive's secure test
      const on = sides.filter((s) => !!(ob[s]?.clampContactId || ob[s]?.gripId) && ob[s]?.touchingTarget === pl.id);
      const body = (this.contactObs[h.id] ?? []).some((c) => c.other === pl.id);
      if (!(on.length === 2 || (W.drive?.oneArmBody && on.length === 1 && body))) continue;
      holder = h;
      // (a) both holds at or below his pelvis: each hold's point (the clamp's, else the palm's) under his pelvis box's centre
      if (on.length === 2 && pl.body.kind !== 'legacyCapsule') {
        const cb = this.coreBody(pl);
        const root = vc(cb.translation());
        const q = { ...cb.rotation() };
        low = on.every((s) => {
          const c = this.arms!.clampOf(h.id, s);
          const p = c && c.targetId === pl.id ? c.pointWorld : ob[s]!.palmContactWorld;
          return qInvRot(q, sub(p, root)).y <= pl.body.compound.pelvis.center.y + 1e-9;
        });
      }
      break;
    }
    // contact motion polish 2.3, the drag-down (`WrapBindLinked`): a holder who has left his feet holding on is clause (a)'s
    // holder while `minLinks` of his live fall links hold him at or below his pelvis (the point test on each link's patch)
    let linked = 0;
    let linker: PlayerRuntime | undefined;
    const LK = BD.linked;
    if (LK && this.arms && pl.body.kind !== 'legacyCapsule') {
      const cb = this.coreBody(pl);
      const root = vc(cb.translation());
      const q = { ...cb.rotation() };
      for (const h of this.players) {
        if (h === pl || h.controlMode === 'supported' || this.def.focus?.[h.id] !== pl.id) continue;
        const holds = this.arms.linkHolds(h.id, pl.id);
        if (holds.length < LK.minLinks) continue;
        if (!dbg?.bindLinkAnyHeight && !holds.every((l) => qInvRot(q, sub(l.pointWorld, root)).y <= pl.body.compound.pelvis.center.y + 1e-9)) continue;
        linker = h;
        linked = holds.length;
        break;
      }
    }
    st.holder = holder ? holder.id : linker ? linker.id : st.holder;
    // (b) his legs cannot step, and he is still pushed or dragged. Under the stepping model (plan 15): a foot cannot follow
    // his hips (`legsBound`), the clock running while one cannot. Under the reactive planner: a foot stranded (held off its
    // target by the leg guard, or past its planned time) and no plant since the clock began.
    let blocked = false;
    if (holder && pl.feet) {
      const F = pl.feet;
      const stranded = F.stepsOwn ? legsBound(F) : sides.some((s) => F.feet[s].mode === 'swing' && (heldOff(F, F.feet[s]) || (F.feet[s].source === 'step' && F.feet[s].elapsedS > F.feet[s].durS)));
      const pushed = thetaRad >= rad(BD.pushLeanDeg) - 1e-12 || len(horiz(vc(this.coreBody(pl).linvel()))) >= BD.pushMps - 1e-12;
      blocked = stranded && pushed;
      if (!F.stepsOwn && st.b.since !== null && sides.some((s) => F.feet[s].mode === 'planted' && F.feet[s].plantedAtS > st.b.since! + 1e-9)) st.b.since = null;
    }
    const run = (c: { since: number | null; lastT: number }, on: boolean, confirmS: number, g = grace): number | null => {
      if (on) {
        c.lastT = this.t;
        c.since ??= this.t;
      } else if (c.since !== null && this.t - c.lastT > g + 1e-9) c.since = null;
      return c.since !== null && this.t - c.lastT <= g + 1e-9 && this.t - c.since >= confirmS - 1e-9 ? this.t - c.since : null;
    };
    const a = run(st.a, !!holder && low, BD.confirmS);
    const b = run(st.b, blocked, BD.confirmS);
    // (the hanging holder's clause (a) has a clock of its own, and binds only while his links hold now: never from a link
    // that has just ended or yields, within the grace)
    const lc = LK ? (st.l ??= { since: null, lastT: -Infinity }) : null;
    const l = lc ? run(lc, linked > 0, LK!.confirmS) : null;
    const lNow = linked > 0 ? l : null;
    // contact motion polish 2.4, staying on from behind (`WrapBindBehind`): (c) a supported player whose focus he is says
    // his drive on him is from behind (`PlayerIntent.behind`: the drive begun on a secure hold and not yet lost) and an arm
    // of his holds him after this solve (its clamp or grip on him); a clock of its own with its own grace (the clamps
    // re-form from behind), binding only at a substep where that holds (the fault: the drive alive from any side)
    const BB = BD.behind;
    const armOn = (h: PlayerRuntime): boolean => sides.some((s) => {
      const o = this.arms!.obs(h.id)?.[s];
      return !!(o?.clampContactId || o?.gripId) && o?.touchingTarget === pl.id;
    });
    const behinder = BB && this.arms ? this.players.find((h) => h !== pl && h.controlMode === 'supported' && !h.rag && this.def.focus?.[h.id] === pl.id && (dbg?.bindBehindAnySide ? !!h.intent.ride : !!h.intent.behind) && armOn(h)) : undefined;
    const cc = BB ? (st.c ??= { since: null, lastT: -Infinity }) : null;
    const c = cc ? run(cc, !!behinder, BB!.confirmS, BB!.graceS) : null;
    const cNow = behinder ? c : null;
    if (a === null && b === null && lNow === null && cNow === null) return null;
    if (a === null && b === null && lNow === null) return { clause: 'c', holder: behinder!.id, heldS: round(cNow!, 5) };
    if (a === null && lNow !== null) return { clause: 'a', holder: linker!.id, heldS: round(lNow, 5), linked };
    return { clause: a !== null ? 'a' : 'b', holder: st.holder!, heldS: round(a ?? b!, 5) };
  }

  /** Measure actual lean from the solved state and run the loss criterion (supported players only). */
  private evaluateBalance(measureOnly = false): void {
    const B = this.balanceProfile;
    for (const pl of this.players) {
      const b = this.coreBody(pl);
      const bal = pl.balance;
      // contact motion polish 1.1: under a hip hinge the balance is the legs' (the trunk's pitch is the hinge's)
      const h = pl.hinge && pl.controlMode === 'supported' && !this.opts.debug?.wrap?.trunkBalance ? pl.hinge : null;
      const m = h
        ? measureLean(legRotation(h, { ...b.rotation() }, bal.desiredUp), legOmega(h, { ...b.rotation() }, bal.desiredUp, vc(b.angvel())), bal.axis, B.zeroTiltRad)
        : measureLean({ ...b.rotation() }, vc(b.angvel()), bal.axis, B.zeroTiltRad);
      bal.theta = m.theta;
      bal.axis = m.axis;
      bal.outwardRate = m.outwardRate;
      bal.projected = projectedLean(m, B);
      if (measureOnly || pl.controlMode !== 'supported' || bal.pendingLoss) continue;
      const v = envelopeStep(m, bal.counter, B);
      bal.counter = v.counter;
      // contact motion polish 1.2, the ride-down: the carrier he holds is his support (a lean against him is no loss); the
      // counter runs on, so with the hold or the contact gone the envelope's verdict stands at once
      if (v.loss && v.reason === 'recoveryEnvelope' && this.rideSupported(pl, m.theta, m.bodyUp)) continue;
      // contact motion polish 1.4, the bound-legs fall: a carrier whose legs a holder has bound cannot support himself
      const bound = this.def.wrap?.bind ? this.boundLegs(pl, m.theta) : null;
      // plan 16 (p37): a blocker the contest takes down (overpowered, outrun, or leaned past where he is anchored)
      const beaten = !this.opts.debug?.block?.contestNoFall ? pl.block?.contest?.down : undefined;
      if (v.loss || bound || beaten) {
        bal.pendingLoss = true;
        bal.lossT = this.t;
        const ids: string[] = [];
        if (this.arms) for (const g of this.arms.grips.values()) if (g.ownerId === pl.id || g.targetId === pl.id) ids.push(g.id);
        if (this.arms) for (const p2 of this.players) for (const side of ['left', 'right'] as ArmSide[]) {
          const c = this.arms.clampOf(p2.id, side);
          if (c && (c.ownerId === pl.id || c.targetId === pl.id)) ids.push(c.id);
        }
        for (const o of this.contactObs[pl.id] ?? []) ids.push(`contact:${pl.id}>${o.other}:${o.ownClass}>${o.otherClass}`);
        this.emit('lossOfSupport', pl.id, {
          reason: v.loss ? v.reason : bound ? 'boundLegs' : `contest:${beaten}`,
          ...(!v.loss && bound ? { bind: bound } : {}),
          leanAngleRad: round(m.theta, 5),
          leanDeg: round(deg(m.theta), 3),
          outwardLeanRateRadPerS: round(m.outwardRate, 5),
          projectedLeanDeg: round(deg(bal.projected), 3),
          angularVelocity: rv(b.angvel(), 5),
          relevantContactAndGripIds: [...new Set(ids)],
          step: this.steps,
        });
      }
    }
  }

  /**
   * Plan 12 limp foot: true when a ragdoll shoe turned from `from` to `to` (world poses) would come closer to another
   * player, inside `LIMP_SHOE_CLEARANCE_M`: its active colliders, or the published limbs of a player that can still convert
   * (they become its ragdoll at the switch, and its pose cannot always move a thigh out of the way). The floor and
   * obstacles are not counted.
   */
  shoeDeeper(pl: PlayerRuntime, c: RagdollCollider, from: Pose, to: Pose, limbs: Map<PlayerId, ExternalShape[]>): boolean {
    const shape = c.collider.shape;
    const M = LIMP_SHOE_CLEARANCE_M;
    // plan 13a: beyond the prediction the query returns nothing (the gap reads M), so the pair is not queried
    const gap = (at: Pose, e: { shape: RAPIER.Shape; pose: Pose }): number =>
      geomNear(cullGeom(e.shape, e.pose.p, e.pose.q), cullGeom(shape, at.p, at.q), M) ? (e.shape.contactShape(e.pose.p, e.pose.q, shape, at.p, at.q, M)?.distance ?? M) : M;
    for (const o of this.players) {
      if (o === pl) continue;
      const ext: { shape: RAPIER.Shape; pose: Pose }[] = this.activeColliders(o).map((k) => ({ shape: k.shape, pose: { p: vc(k.translation()), q: { ...k.rotation() } } }));
      if (!o.rag && !o.handoff) ext.push(...(limbs.get(o.id) ?? []));
      for (const e of ext) {
        const g = gap(to, e);
        if (g < M && g < gap(from, e) - 1e-6) return true;
      }
    }
    return false;
  }

  /**
   * Plan 09 impact guard: per segment of a ragdoll, the fastest closing speed of a contact its geometry meets within
   * `lookaheadS` (floor, obstacles, other players' active colliders), read before the solve. Observation only. With
   * `selfTrunk`, the own-trunk pairs' closings are written there too, per striking segment (ladder 9f).
   */
  closingSpeeds(rag: Ragdoll, lookaheadS: number, predictionM: number, skinM: number, jointResidual = false, manifoldPoints = false, selfTrunk?: Partial<Record<SegmentId, number>>): Partial<Record<SegmentId, number>> {
    const out: Partial<Record<SegmentId, number>> = {};
    // `impactGuard.jointResidual`: per child segment, the parent's velocity at their joint pivot less the child's (zero
    // for a solved joint). The next solve passes what the last one left unsatisfied into the child, and through a contact
    // the child rests on into that contact, so the contact also closes at its own closing plus this residual
    const residual = new Map<SegmentId, Vec3>();
    if (jointResidual)
      for (const j of rag.joints) {
        const pivot = toWorld(poseOfRb(rag.bodies[j.child]), j.anchorChildLocal);
        residual.set(j.child, sub(vc(rag.bodies[j.parent].velocityAtPoint(pivot)), vc(rag.bodies[j.child].velocityAtPoint(pivot))));
      }
    const others: RAPIER.Collider[] = [this.physics.floorCollider, ...this.obstacleColliders];
    // contact motion (`LegGuardProfile.physicalLegs`): a supported proxy's physical legs in the solve are hit like its
    // body; a leg point moves with the body plus the pose's last placement step (the solver sees that step as the leg's
    // motion)
    const legOf = new Map<RAPIER.Collider, { o: PlayerRuntime; i: number }>();
    for (const o of this.players) {
      if (o.id === rag.playerId) continue;
      others.push(...this.activeColliders(o));
      if (o.legs?.enabled)
        o.legs.colliders.forEach((c, i) => {
          if (!o.legs!.on[i]) return;
          others.push(c);
          legOf.set(c, { o, i });
        });
    }
    // plan 13a: a pair farther apart than the prediction returns nothing, so it is not queried; the query runs between the
    // colliders themselves (no shape conversion)
    const geoms = others.map((c) => cullGeom(c.shape, c.translation(), c.rotation()));
    for (const rc of rag.colliders) {
      const own = rc.collider;
      const body = rag.bodies[rc.segment];
      const og = cullGeom(own.shape, own.translation(), own.rotation());
      for (let i = 0; i < others.length; i++) {
        const c = others[i];
        if (!geomNear(geoms[i], og, predictionM)) continue;
        const r = c.contactCollider(own, predictionM);
        if (!r) continue;
        const other = c.parent();
        const leg = legOf.get(c);
        const res = residual.get(rc.segment);
        // closing at a point pair: own point `pOwn`, the other's `pOther`, `n` the other's outward normal toward own
        const test = (pOwn: Vec3, pOther: Vec3, n: Vec3, distance: number): void => {
          const vOther = other ? (leg ? add(vc(other.velocityAtPoint(pOther)), this.legPlacementVelocity(leg.o, leg.i, pOther)) : vc(other.velocityAtPoint(pOther))) : v3();
          const vRel = sub(vc(body.velocityAtPoint(pOwn)), vOther);
          const ownClosing = -dot(vRel, n);
          const closing = res ? Math.max(ownClosing, ownClosing - dot(res, n)) : ownClosing;
          if (closing > 0 && distance - closing * lookaheadS < skinM) out[rc.segment] = Math.max(out[rc.segment] ?? 0, closing);
        };
        test(vc(r.point2), vc(r.point1), vc(r.normal1), r.distance);
        if (!manifoldPoints) continue;
        // `impactGuard.manifoldPoints`: the closest pair is one point of a face or edge contact. A segment turning on its
        // contact (a core rocking on a torso corner) closes at its far points while the closest one, the pivot,
        // separates, and the solve resolves every point of the pair's manifold. Each point of the last narrow phase's
        // manifold (collider-local, so it moves with both colliders) is tested at its current gap
        this.physics.world.contactPair(c, own, (m, flipped) => {
          // shape 1 is `c` unless flipped; local normal 1 is shape 1's outward normal
          const P1 = this.physics.colliderPose(flipped ? own : c);
          const P2 = this.physics.colliderPose(flipped ? c : own);
          const n1 = qRot(P1.q, vc(m.localNormal1()));
          const n = flipped ? neg(n1) : n1;
          for (let k = 0; k < m.numContacts(); k++) {
            const l1 = m.localContactPoint1(k);
            const l2 = m.localContactPoint2(k);
            if (!l1 || !l2) continue;
            const p1 = toWorld(P1, vc(l1));
            const p2 = toWorld(P2, vc(l2));
            const pOwn = flipped ? p1 : p2;
            const pOther = flipped ? p2 : p1;
            test(pOwn, pOther, n, dot(sub(pOwn, pOther), n));
          }
        });
      }
    }
    // plan 11: a forearm's self shapes closing on the player's own trunk pieces
    if (rag.self) {
      const core = rag.bodies.core;
      for (const rc of rag.self.arms) {
        const body = rag.bodies[rc.segment];
        const ag = cullGeom(rc.collider.shape, rc.collider.translation(), rc.collider.rotation());
        for (const t of rag.self.trunk) {
          if (!geomNear(cullGeom(t.shape, t.translation(), t.rotation()), ag, predictionM)) continue;
          const r = t.contactCollider(rc.collider, predictionM);
          if (!r) continue;
          const vRel = sub(vc(body.velocityAtPoint(r.point2)), vc(core.velocityAtPoint(r.point1)));
          const closing = -dot(vRel, vc(r.normal1));
          if (closing > 0 && r.distance - closing * lookaheadS < skinM) {
            out[rc.segment] = Math.max(out[rc.segment] ?? 0, closing);
            if (selfTrunk) selfTrunk[rc.segment] = Math.max(selfTrunk[rc.segment] ?? 0, closing);
          }
        }
      }
    }
    // ladder rung 9a: a leg's self shapes closing on the other leg (both legs are hit) or on the own trunk (the leg only,
    // as plan 11's forearm), a pair in the solve only
    if (rag.selfLegs)
      for (const p of selfLegPairs(this.physics, rag)) {
        if (rag.selfLegs.off.includes(p.key)) continue;
        const a = p.a.collider;
        if (!selfLegNear(p, predictionM)) continue;
        const r = p.b.contactCollider(a, predictionM);
        if (!r) continue;
        const other = rag.bodies[p.seg ?? 'core'];
        const vRel = sub(vc(rag.bodies[p.a.segment].velocityAtPoint(r.point2)), vc(other.velocityAtPoint(r.point1)));
        const closing = -dot(vRel, vc(r.normal1));
        if (!(closing > 0 && r.distance - closing * lookaheadS < skinM)) continue;
        out[p.a.segment] = Math.max(out[p.a.segment] ?? 0, closing);
        if (p.seg) out[p.seg] = Math.max(out[p.seg] ?? 0, closing);
        else if (selfTrunk) selfTrunk[p.a.segment] = Math.max(selfTrunk[p.a.segment] ?? 0, closing);
      }
    return out;
  }

  /**
   * Contact motion: world velocity of a physical leg point from its last pose step (previous to current placement, over
   * one substep), on top of its body's. A capsule's placements carry no twist about its axis (syncPhysicalLegs), so this
   * is the surface's own motion.
   */
  legPlacementVelocity(o: PlayerRuntime, i: number, pw: Vec3): Vec3 {
    const bp = vc(o.proxy.body.translation());
    const bq = { ...o.proxy.body.rotation() };
    return scale(qRot(bq, legPointMove(o.legs!, i, qInvRot(bq, sub(pw, bp)))), 1 / this.physics.dt);
  }

  /**
   * `impactGuard.carried` (fall response v6): of the segments `segs` of `rag`, those closing on another player's ragdoll
   * faster than `closeMPerS` within the lookahead (the `closingSpeeds` test, the closest point, against that body only:
   * mere proximity, a resting touch that carries no load, does not count) while one of that ragdoll's segments closes on
   * static ground (floor, obstacles) faster than `landMPerS` within the lookahead, valued at that landing speed. Read
   * before the solve, like `closingSpeeds`. Pairs farther apart than the prediction are not queried (plan 13a), nor a
   * landing body whose segment cannot move that fast at any point of its collider (its speed bound: the centre of
   * mass's speed plus the angular speed times the collider's farthest reach from it).
   */
  carriedImpacts(rag: Ragdoll, segs: SegmentId[], lookaheadS: number, predictionM: number, skinM: number, landMPerS: number, closeMPerS: number): Partial<Record<SegmentId, number>> {
    const out: Partial<Record<SegmentId, number>> = {};
    const mine = rag.colliders.filter((rc) => segs.includes(rc.segment)).map((rc) => ({ rc, g: cullGeom(rc.collider.shape, rc.collider.translation(), rc.collider.rotation()) }));
    const ground: RAPIER.Collider[] = [this.physics.floorCollider, ...this.obstacleColliders];
    const groundG = ground.map((c) => cullGeom(c.shape, c.translation(), c.rotation()));
    for (const o of this.players) {
      if (!o.rag || o.rag === rag) continue;
      const theirs = o.rag.colliders.map((oc) => ({ oc, g: cullGeom(oc.collider.shape, oc.collider.translation(), oc.collider.rotation()) }));
      // the segments closing on this ragdoll
      const hit = new Set<SegmentId>();
      for (const { rc, g } of mine)
        for (const { oc, g: og } of theirs) {
          if (hit.has(rc.segment) || !geomNear(og, g, predictionM)) continue;
          const r = oc.collider.contactCollider(rc.collider, predictionM);
          if (!r) continue;
          const vRel = sub(vc(rag.bodies[rc.segment].velocityAtPoint(r.point2)), vc(o.rag.bodies[oc.segment].velocityAtPoint(r.point1)));
          const closing = -dot(vRel, vc(r.normal1));
          if (closing > closeMPerS && r.distance - closing * lookaheadS < skinM) hit.add(rc.segment);
        }
      if (!hit.size) continue;
      // its landing
      let land = 0;
      for (const { oc, g } of theirs) {
        const b = o.rag.bodies[oc.segment];
        if (g.r !== null && len(vc(b.linvel())) + len(vc(b.angvel())) * (len(sub(g.c, vc(b.worldCom()))) + g.r) <= landMPerS) continue;
        for (let i = 0; i < ground.length; i++) {
          if (!geomNear(groundG[i], g, predictionM)) continue;
          const r = ground[i].contactCollider(oc.collider, predictionM);
          if (!r) continue;
          const closing = -dot(vc(b.velocityAtPoint(r.point2)), vc(r.normal1));
          if (closing > landMPerS && r.distance - closing * lookaheadS < skinM) land = Math.max(land, closing);
        }
      }
      if (land) for (const seg of hit) out[seg] = Math.max(out[seg] ?? 0, land);
    }
    return out;
  }

  /**
   * Plan 11: per forearm of a ragdoll, the summed impulse of its self shapes on its own trunk in the last solve. Ladder
   * rung 9a: per leg segment, its self shapes' on the other leg (both segments) and on the own trunk (the leg's).
   */
  selfImpulses(rag: Ragdoll): Partial<Record<SegmentId, number>> {
    const out: Partial<Record<SegmentId, number>> = {};
    const W = this.physics.world;
    const pair = (c: RAPIER.Collider, t: RAPIER.Collider, segs: SegmentId[]): void =>
      W.contactPair(c, t, (m, flipped) => {
        const J = this.physics.solver.solvedImpulses ? solvedImpulses(m, this.physics.colliderPose(flipped ? t : c), this.physics.colliderPose(flipped ? c : t)) : null;
        for (let i = 0; i < m.numContacts(); i++) for (const s of segs) out[s] = (out[s] ?? 0) + (J ? J[i] : m.contactImpulse(i));
      });
    if (rag.self) for (const rc of rag.self.arms) for (const t of rag.self.trunk) pair(rc.collider, t, [rc.segment]);
    if (rag.selfLegs) for (const p of selfLegPairs(this.physics, rag)) pair(p.a.collider, p.b, p.seg ? [p.a.segment, p.seg] : [p.a.segment]);
    return out;
  }

  /**
   * After a solve: false (once, with the result, stop record and event set) when any active body has a non-finite
   * position or velocity. The caller then stops the substep and stepTick stops the tick, so arms, balance, pose and
   * rules never run on that state.
   */
  private numericallyHealthy(): boolean {
    for (const pl of this.players)
      for (const b of this.activeBodies(pl))
        if (!isFiniteVec(b.translation()) || !isFiniteVec(b.linvel()) || !isFiniteVec(b.angvel())) {
          this.result = 'numericalFailure';
          this.recordStop('numericalFailure', undefined, pl.id);
          this.emit('numericalFailure', pl.id, {});
          return false;
        }
    return true;
  }

  private checkStop(): void {
    if (this.result !== 'running') return;
    const end = this.rules?.ending;
    if (end) {
      // the official event and spot are frozen; bodies settle under gravity, contact and passive motion
      if (this.t >= (this.settleUntil ?? 0) - 1e-9 || this.t >= this.def.durationS - 1e-9) {
        this.result = end.kind;
        this.recordStop('ruleEnding', end.kind);
        this.emit('trialEnd', undefined, { reason: end.kind, eventT: end.t, settledS: round(this.t - end.t, 5) });
      }
      return;
    }
    const area = this.def.area;
    for (const pl of this.players) {
      const c = this.bulk(pl).com;
      if (Math.abs(c.x) > area.halfX || Math.abs(c.z) > area.halfZ) {
        // `result` folds an earlier failed transfer in (review finding 2); the stop record keeps the cause
        this.result = this.invalidTransfer ? 'invalidTransfer' : 'practiceOutOfBounds';
        this.recordStop('practiceOutOfBounds', undefined, pl.id);
        this.emit('practiceOutOfBounds', pl.id, { com: rv(c) });
        return;
      }
    }
    if (this.t >= this.def.durationS - 1e-9) {
      this.result = this.invalidTransfer ? 'invalidTransfer' : this.rules?.disabledReason === 'invalidHandoff' ? 'invalidHandoff' : 'duration';
      this.recordStop('duration');
      this.emit('trialEnd', undefined, { reason: this.result });
    }
  }

  private recordStop(reason: StopRecord['reason'], ending?: string, playerId?: PlayerId): void {
    this.stop = {
      reason,
      result: this.result,
      tick: this.stampTick,
      t: round(this.t, 5),
      ...(ending ? { ending } : {}),
      ...(playerId ? { playerId } : {}),
      flags: { invalidTransfer: !!this.invalidTransfer, invalidHandoff: this.rules?.disabledReason === 'invalidHandoff' },
    };
  }

  emit(type: string, playerId: PlayerId | undefined, data: Record<string, unknown>): void {
    this.events.push({ tick: this.stampTick, step: this.steps, t: round(this.t, 5), type, playerId, data });
  }

  /** The clip's limb requests of a playback at the solved root. */
  sampledLimbs(pl: PlayerRuntime, st: RunPlayback, core: ProxyPoseInput['pose']): ReturnType<typeof retargetSample> {
    return sampledLimbsOf(this, pl, st, core);
  }

  /**
   * Plan 10c C2: the arm the ball is actually on: the ragdoll's carried-ball segment (the 08a seat), else the pose's
   * carry arm of a ball carrier (`carriesBall`); null for a player without the ball.
   */
  carrySide(pl: PlayerRuntime): ArmSide | null {
    return carrySideOf(pl);
  }

  // Plan 10f (F9): the three seams below stay methods, called through the simulation, so that tests and the cited probes
  // can wrap them as they did before the split (`transitions-modes`, `p07-*`, `p07a-baseline`, `l1-carry`).

  /** Foot planner input from the solved state, the support probe and control mode, and the pose path's requests. */
  footInput(pl: PlayerRuntime, inp: ProxyPoseInput, sampled: ProxyPoseInput['sampled'], dt: number, parts?: Map<PlayerId, Part[]>): FootPlanInput {
    return footInputOf(this, pl, inp, sampled, dt, parts);
  }

  /** Supported-state limb constraints for the procedural pose (`poseClearanceOf`). */
  poseClearance(pl: PlayerRuntime, limbs?: Map<PlayerId, ExternalShape[]>): PoseClearance {
    return poseClearanceOf(this, pl, limbs);
  }

  /** One boundary operation for every player converting now (`convertPlayers`). */
  convertBatch(list: { pl: PlayerRuntime; reason: HandoffRecord['reason']; edit?: CandidateEdit }[]): void {
    convertPlayers(this, list);
  }

  /**
   * Plan 08: starts and stops go over steps, at the speed curves of the supplied start clips. A free player's request
   * slews at the profile's walk ramp while it and the ramp are at walking speed, and at its start ramp (optional) while
   * it asks for more than the ramp has reached (from the solved speed, so a run that picks up again never brakes first).
   * A stop from a run, any contact and a referee ending pass through unchanged. The ramp's output replaces the intent's request, so the
   * controller's own request is kept apart: a decision updates it, every substep advances the ramp toward it.
   */
  private rampWalkRequest(pl: PlayerRuntime, decided: boolean): void {
    const W = this.def.runClips?.walk;
    if (!W) return;
    const loco = pl.intent.locomotion;
    if (decided || !pl.walkWant) pl.walkWant = horiz(loco.desiredVelocityWorld);
    const want = pl.walkWant;
    let was = pl.walkRequest ?? want;
    const free = !this.rules?.ending && pl.controlMode === 'supported' && pl.loco?.mode === 'free';
    let rate = 0;
    if (free && len(want) <= W.requestMps[1] && len(was) <= W.requestMps[1]) rate = W.rampMps2;
    else if (free && W.startMps2 && len(want) > len(was)) {
      rate = W.startMps2;
      const v = horiz(vc(pl.proxy.body.linvel()));
      if (len(v) > len(was)) was = v;
    }
    pl.walkRequest = rate > 0 ? add(was, clampLen(sub(want, was), rate * this.physics.dt)) : want;
    pl.intent = { ...pl.intent, locomotion: { ...loco, desiredVelocityWorld: pl.walkRequest } };
  }

  /** Clip flight: the clip plays (weight >= 0.5) outside both feet's stance intervals (visual flight only). */
  clipFlight(pl: PlayerRuntime): boolean {
    const st = pl.run;
    const P = this.def.runClips;
    if (!st || !P || st.w < 0.5) return false;
    const c = P.clips[st.blend > 0.5 && P.clips[st.k + 1] ? st.k + 1 : st.k].record.stance;
    const inS = (u: number, [a, b]: [number, number]): boolean => (a <= b ? u >= a && u < b : u >= a || u < b);
    return !inS(st.u, c.left) && !inS(st.u, c.right);
  }

  // ------------------------------------------------------------------ snapshots
  poseOf(pl: PlayerRuntime): { p: Vec3; q: Quat } {
    const b = this.coreBody(pl);
    return { p: vc(b.translation()), q: { ...b.rotation() } };
  }

  bodySnapshot(pl: PlayerRuntime): BodySnapshot {
    const b = this.coreBody(pl);
    const k = this.bulk(pl);
    return {
      playerId: pl.id,
      position: vc(b.translation()),
      rotation: { ...b.rotation() },
      linearVelocity: k.v,
      angularVelocity: k.w,
      centerOfMassWorld: k.com,
      grounded: pl.grounded,
      massKg: k.massKg,
      controlMode: pl.controlMode,
      representation: pl.representation,
    };
  }

  snapshot(substep = 0): Snapshot {
    const bodies: Record<PlayerId, BodySnapshot> = {};
    for (const pl of this.players) bodies[pl.id] = this.bodySnapshot(pl);
    const contacts: Record<PlayerId, PlayerContactObs[]> = {};
    for (const pl of this.players) contacts[pl.id] = [...(this.contactObs[pl.id] ?? [])];
    const arms: Snapshot['arms'] = {};
    const wrap: Snapshot['wrap'] = {};
    if (this.arms)
      for (const pl of this.players) {
        const o = this.arms.obs(pl.id);
        if (o) arms[pl.id] = o;
        const w = this.arms.wrap.get(pl.id);
        if (w) wrap[pl.id] = { status: w.status, target: w.target };
      }
    const balance: Record<PlayerId, BalanceState> = {};
    for (const pl of this.players) balance[pl.id] = this.balanceState(pl);
    // plan 16: the engaged states (absent while nobody blocks)
    let block: Snapshot['block'];
    for (const pl of this.players) if (pl.block) (block ??= {})[pl.id] = { target: pl.block.target, phase: pl.block.phase, since: pl.block.since, ...(pl.block.punch ? { punch: { ...pl.block.punch } } : {}), ...(pl.block.give ? { give: pl.block.give.level } : {}), ...(pl.block.contest ? { stood: pl.block.contest.level } : {}), ...(pl.block.contest?.bulled ? { bulled: true as const } : {}), ...(pl.block.contest?.beaten !== undefined ? { beaten: pl.block.contest.beaten } : {}), ...(pl.block.lane ? { lane: pl.block.lane } : {}), ...(pl.block.hands ? { hands: { left: { ...pl.block.hands.left }, right: { ...pl.block.hands.right } } as Record<ArmSide, HandState> } : {}), ...(pl.block.holdingS !== undefined ? { holding: pl.block.holdingS } : {}), ...(pl.block.space ? { space: { ...pl.block.space } } : {}) };
    return { tick: this.tick, substep, t: this.t, bodies, contacts, pairGap: { ...this.pairGap }, arms, wrap, balance, ...(block ? { block } : {}) };
  }

  balanceState(pl: PlayerRuntime): BalanceState {
    return {
      playerId: pl.id,
      controlMode: pl.controlMode,
      leanAngleRad: pl.balance.theta,
      outwardLeanRateRadPerS: pl.balance.outwardRate,
      projectedLeanRad: pl.balance.projected,
      supportingContact: pl.grounded,
      requestedBalanceTorqueNm: { ...pl.applied.balanceRequested },
      actualBalanceTorqueNm: sub(pl.applied.supportTorque, v3(0, pl.applied.supportScale * (pl.applied.yawCap > 0 ? pl.applied.yawTorque : 0), 0)),
      recoveryLimitCounter: pl.balance.counter,
    };
  }

  private observed(delayS: number): Snapshot {
    const back = Math.round(delayS / this.physics.dt);
    const i = Math.max(0, this.history.length - 1 - back);
    return this.history[i];
  }

  exportFixture(): Record<string, unknown> {
    return fixtureExport(this);
  }

  /** Plan 09: measured limit error per joint since the handoff (native hinges and soft envelopes), with its mode. */
  limitReport(pl: PlayerRuntime): Record<string, unknown> {
    return limitReportOf(this, pl);
  }

  summary(): Record<string, unknown> {
    return summaryOf(this);
  }
}
