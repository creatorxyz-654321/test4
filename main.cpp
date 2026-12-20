// RagdollJolt v2 - ragdoll physics for GTA San Andreas (Plugin SDK + Jolt Physics)
//
// What it does
//   * A ped that dies, falls, gets hurt, is hit by a vehicle, or receives a strong external velocity becomes an
//     13-body articulated ragdoll (pelvis, chest, head, 2 upper arms, 2 forearms, 2 thighs, 2 calves, 2 feet) simulated by Jolt. The simulated pose is written back into the ped's skeleton.
//   * Joints: shoulders/hips/spine/neck are swing-twist joints aligned to the ped's own forward/right axes;
//     elbows and knees are one-way hinges (they cannot bend backwards). Limits are measured from the pose the ped
//     was in when the ragdoll started, so a ped that starts with a bent knee keeps a valid range.
//   * Collision: the GTA map is turned into a small collision mesh (ground + nearby walls) from GTA's own line-of-
//     sight rays. Vehicles and standing peds (incl. the player) become kinematic proxy bodies that push ragdolls.
//     Ragdolls collide with each other and with their own non-adjacent limbs (Jolt group filter).
//   * Recovery: a living ragdoll waits until it is at rest and has room to stand, works out whether it lies face-up
//     or face-down, turns/places the ped, starts the matching GTA get-up animation (when the SDK has it) and
//     cross-fades the ragdoll pose into the animation pose instead of snapping upright.
//   * Script friendly: 00A1 (put actor at) moves the ragdoll, 083C (set velocity) pushes it.
//     Exports: Ragdoll_Start / Ragdoll_Stop / Ragdoll_IsActive (bottom of this file).
//
// v2.9: SLOW MOTION (exact float time step, kinematic proxies moved per physics step), RAGDOLL -> PED IMPACTS (a fast ragdoll knocks a standing ped down), ATTACHED /
//   TURRET RAGDOLL (tether instead of a per-frame fight, release keeps pose + velocity), HEAD DISMEMBERMENT (the game's zero-scaled head bones survive the skeleton
//   write; lethal headshots call CPed::RemoveBodyPart), ANATOMICAL SHOULDER / HIP RANGES (the swing ellipse is designed against Jolt's real test; plane / normal half
//   cone were swapped before), SHOULDER RIG (CJ's breast bones follow the game's ShoulderBoneRotation formula, the clavicle follows the arm), NEW RECOVERY SYSTEM
//   (sanitised local-space cross-fade, face guard). See CHANGES-v2.9.md.
//
// v2.8: DEATH PIPELINE (the mod no longer writes health = 0 itself: lethal damage queues the game's own CTaskComplexDie so the ped reaches PEDSTATE_DEAD and
//   the game raises WASTED; a resurrected / respawned player releases the corpse), STEPPING (render pose interpolated between the last two physics steps, entity
//   anchored on the smoothed centre of mass: camera jitter; vehicle-aware sub-stepping + speed limit: the car-hit stretching), HIT SYSTEM (bullets, punches, kicks
//   and melee weapons against ragdolls, living and dead: impulse at the point of impact, damage, blood; the shot detection finally uses the Plugin SDK's real member
//   names), RECOVERY (face limiter removed; the get-up blend works per body part so the jaw / brows always stay on the head), EUPHORIA-STYLE REACTIONS (hit-location
//   reactions, vehicle brace, wall catch, muscle tone). See CHANGES-v2.8.md.
//
// v2.7: ANATOMICAL HINGES - the knee / elbow axis no longer depends on a front-vector sign test that flipped when the thigh was raised past
//   horizontal (the knee could then fold 180 degrees FORWARD); the axis now comes from the body's own lateral axis carried along with the parent
//   bone, or from the plane the joint is already bent in. ACTIVE RAGDOLL - Jolt joint motors + torques keep head / neck / spine / torso / pelvis /
//   arms / legs under control: balance model (capture point, limited support force), recovery steps, protective reflexes (arm bracing, chin tuck,
//   landing crouch, arms / legs drawn in before a hard impact), pre-get-up straightening, early hand-back once balance is regained; every
//   controller is torque-limited, hard hits stun it, nothing is teleported. ARMS - bigger arm inertia, joint governor (restoring velocity for a
//   joint past its limit, cap on the arm's spin about its own axis), visual wrist secondary motion. FACE - the face reference is stored relative to
//   each bone's own PARENT and acts as a limiter (animation untouched inside the drift limits, clamped only beyond them, fades out), facial
//   animation stacks are cut before the get-up and on every release, pins die with their ped / clump / save load / shutdown. New INI sections:
//   [ActiveRagdoll] [Balance] [ProtectiveReflexes] [JointLimits] [FaceRecovery] [DebugJoints] (all optional). All v2.6 keys and the velocity /
//   momentum / script (00A1, 083C) logic are unchanged.
// v2.6: immunity opcodes (02AB / 02A9) respected by every non-animation trigger, animation triggers work on every ped (also peds that already
//   play the animation when first seen), hips use the body's own axes + an asymmetric swing cone (no crossed / hyper-extended legs), bone-ID based
//   part mapping and a hierarchical (per-joint) get-up cross-fade that keeps the face / jaw bones on their animated pose, collision rays no longer
//   skip see-through / shoot-through surfaces (glass, fences), overhangs are not mistaken for ground, skin margin on the capsules, CJ profile for
//   the upper arms, standing-state + aim origin for the player while ragdolling.
// v2.5: the velocity-pulse trigger and its script-velocity switch are gone (083C only moves peds that already ragdoll); animation-based trigger ([AnimationTriggers], any number of slots, vanilla or
//   custom .ifp animations); get-up rebuilt (the get-up animation is kept alive against the ped's AI and the ped is handed back standing).
// v2.4: triggers rewritten - OnLaunch removed (083C never starts a ragdoll, it only moves peds that already ragdoll); fall / external
//   velocity triggers ignore velocity set by scripts; WASD control blocking removed; get-up animation on (looked up by name).
// v2.3: wind-blow / scripted flight no longer freezes the pose (torso-only drive, air drag, displacement -> velocity); elbow / knee hinge
//   planes follow the real bend and the body's own front; ragdoll bodies never sleep mid-pose.
// v2.2: ragdolls are no longer built from an invalid (collapsed / not drawn yet) skeleton; arms are kept out of the torso;
//   shoulders only move like shoulders (limited extension behind the back, no swing through the chest).
// v2.1 fixes: script pushes (083C) no longer freeze the pose; wall/ground safety net no longer teleports limbs onto wall tops; feet, hands
//   and a thicker torso have collision; shoulders cannot swing through the chest; the ground mesh is anchored to the world (no pops).
//
// Keys (RagdollJolt.ini [Keys]): F11 reload INI, F8 enable/disable mod, F9 ragdoll / release the player (test).
// Log: RagdollJolt.log next to the .asi. It records what this SDK supports and what happened at runtime.
#define NOMINMAX
#include <Jolt/Jolt.h>
#include <Jolt/RegisterTypes.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Constraints/SwingTwistConstraint.h>
#include <Jolt/Geometry/Triangle.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/Collision/GroupFilter.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>

#include "plugin.h"
#include "CPed.h"
#include "CTimer.h"
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/NarrowPhaseQuery.h>
#include <Jolt/Physics/Body/BodyFilter.h>
#if __has_include("CPad.h")
  #include "CPad.h"
  #define RD_HAS_PAD 1
#else
  #define RD_HAS_PAD 0
#endif
#if __has_include("CCamera.h")
  #include "CCamera.h"
  #define RD_HAS_CAM 1
#else
  #define RD_HAS_CAM 0
#endif
#if __has_include("CWeaponInfo.h")
  #include "CWeaponInfo.h"
  #define RD_HAS_WINFO 1
#else
  #define RD_HAS_WINFO 0
#endif
#if __has_include("CTaskComplexDie.h")
  #include "CTaskComplexDie.h"
  #define RD_HAS_DIE 1
#else
  #define RD_HAS_DIE 0
#endif
#if __has_include("Fx_c.h")
  #include "Fx_c.h"
  #define RD_HAS_FX 1
#else
  #define RD_HAS_FX 0
#endif
#include "rphanim.h"

#if __has_include("CWorld.h") && __has_include("CColPoint.h")
  #include "CWorld.h"
  #include "CColPoint.h"
  #define RD_WORLD 1
#else
  #define RD_WORLD 0
#endif
#if __has_include("CPools.h")
  #include "CPools.h"
  #define RD_POOLS 1
#else
  #define RD_POOLS 0
#endif
#if __has_include("CVehicle.h")
  #include "CVehicle.h"
  #define RD_HAS_VEH 1
#else
  #define RD_HAS_VEH 0
#endif
// Get-up animation. ON by default and it needs no SDK enum names: the two vanilla animations are looked up BY NAME ("getup" /
// "getup_front" in the "ped" animation block) through CAnimManager, and every call is feature-detected, so an SDK that lacks one of them
// just falls back to the cross-fade into GTA's normal standing animation instead of failing to build.
// (The old build switch needed ANIM_ID_* names that do not exist in every Plugin-SDK; if you still pass /DRD_ANIM_GROUP, /DRD_ANIM_GETUP_BACK
//  and /DRD_ANIM_GETUP_FRONT they are used first. /DRD_GETUP_ANIM=0 turns the animation code off completely.)
#ifndef RD_GETUP_ANIM
#define RD_GETUP_ANIM 1
#endif
#if __has_include("CAnimManager.h")
  #include "CAnimManager.h"
  #define RD_HAS_ANIMMGR 1
#else
  #define RD_HAS_ANIMMGR 0
#endif
#if RD_HAS_ANIMMGR && __has_include("CAnimBlendAssociation.h")
  #include "CAnimBlendAssociation.h"
#endif
#if RD_HAS_ANIMMGR && __has_include("CAnimBlendHierarchy.h")
  #include "CAnimBlendHierarchy.h"
#endif
#if RD_HAS_ANIMMGR && __has_include("RpAnimBlend.h")
  #include "RpAnimBlend.h"
#endif
#include <algorithm>

// Flip to 1 ONLY after sdk-scan.txt (from the build) shows Events::pedRenderEvent exists.
// Needed if RagdollJolt.log says the game overwrites the ragdoll pose every frame.
#ifndef RD_PED_RENDER_EVENT
#define RD_PED_RENDER_EVENT 1
#endif

// GTA SA Plugin-SDK exposes pedRenderEvent as a BEFORE hook. We use it to write the
// Jolt pose after GTA has finished its normal animation update and immediately before
// the ped is rendered. This is essential; gameProcessEvent alone is too early.

#include <vector>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cctype>
#include <cstdint>
#include <cstdarg>
#include <limits>
#include <utility>
#include <type_traits>
#include <windows.h>
#include <mmsystem.h>
#pragma comment(lib, "winmm.lib")

namespace jp = JPH;
using namespace plugin;

// ===================== config =====================
struct Cfg {
    bool  enabled = true;
    int   maxRagdolls = 8;
    float radius = 60.0f;                 // only peds this close to the player are considered
    long  reloadKey = 0x7A;               // F11 reload INI
    long  toggleKey = 0x77;               // F8  enable / disable the mod
    long  testKey = 0x78;                 // F9  ragdoll / release the player (0 = off)

    bool  onDeath = true, onImpact = false, onFall = true;
    float impactDelta = 9.0f, impactMinSpeed = 7.0f, fallSpeed = 14.0f;     // m/s (impact* kept for INI compatibility)
    bool  affectPlayer = true, affectPeds = true;
    bool  onAnimation = true;             // ragdoll when one of the animations in [AnimationTriggers] starts playing on a ped
    std::vector<std::string> animNames;   // the animation slots (Animation1, Animation2, ... in the INI)
    bool  onDamage = true;  float damageThreshold = 20.0f, damageImpulse = 4.0f;       // health lost in one frame
    bool  onVehicleHit = true; float vehicleHitSpeed = 4.0f, vehicleHitTransfer = 1.0f;

    float recoverAfter = 5.0f, restSpeed = 0.7f;
    bool  deadStays = true;
    bool  getUp = true, getUpAnim = true;
    float getUpBlend = 0.7f, getUpMaxWait = 20.0f, getUpHeadingOffset = 0.0f, getUpClearance = 1.5f;

    float gravity = 9.81f, friction = 0.8f, restitution = 0.05f;
    float linDamp = 0.08f, angDamp = 0.8f, jointFriction = 0.6f, jointStiffness = 1.0f;
    float totalMass = 80.0f, limitScale = 1.0f, radiusScale = 1.0f, maxLinVel = 60.0f, strength = 1.0f;
    float stepHz = 60.0f; int maxSubsteps = 3; bool linearCast = true;
    bool  vehSubstep = true; int vehMaxSub = 4; float vehStepTravel = 0.14f, vehSpeedCap = 1.05f;   // v2.8: fast vehicle near a ragdoll -> finer steps + the bodies never outrun the car
    bool  euEnabled = true, euTone = true; float euReactSeconds = 1.6f, euHitStrength = 1.0f, euVehicleBrace = 1.0f, euWallBrace = 1.0f;   // v2.8 [Euphoria]
    bool  hitSystem = true, bulletBlood = true, meleeHits = true; float headshotMul = 3.0f, meleeImpulse = 1.0f, meleeMinSpeed = 5.0f, meleeFistDamage = 6.0f, meleeKickDamage = 8.0f, meleeWeaponDamage = 18.0f;   // v2.8 hit system
    bool  smoothRender = true; float anchorSlowTau = 0.04f, anchorFastTau = 0.35f, anchorSpeedLo = 2.0f, anchorSpeedHi = 8.0f;   // v2.8: interpolated render pose + smoothed entity anchor (camera jitter)
    // v2.9 ------------------------------------------------------------------------------------------------------------------------------
    bool  exactTimeStep = true;           // [Time] frame time from CTimer::ms_fTimeStep (exact in slow motion) instead of the integer-millisecond clock
    bool  proxyStepSync = true;           // [Time] kinematic car / ped proxies follow the game entity per PHYSICS STEP (interpolated), not once per frame
    bool  pedHits = true; float pedHitMinSpeed = 4.5f, pedHitMinImpulse = 120.0f, pedHitMass = 75.0f, pedHitCooldown = 1.2f, pedHitRestitution = 0.2f;   // [PedImpact]
    bool  attachAware = true; float attachFreq = 4.5f, attachDamp = 1.0f, attachMaxAccel = 80.0f, attachRelease = 0.25f, attachGrace = 2.0f;           // [Attach]
    bool  headDismember = true;           // [Weapons] lethal headshots with the weapons GTA beheads with call CPed::RemoveBodyPart, the head stays gone while ragdolling
    float shoulderIn = 0.21f, shoulderOut = 2.9f, shoulderFwd = 2.9f, hipIn = 0.26f, hipOut = 0.62f, hipFwd = 1.95f, hipTwist = 0.26f;                 // [JointLimits] anatomical swing ranges (radians)
    float legSwayDamp = 5.0f, armSwayDamp = 0.0f;            // [JointLimits] extra margin before the hard back-limit acts, viscous damping of side-to-side limb swing
    bool  shoulderRig = true; float clavFollow = 0.45f, clavMax = 0.40f, clavProtract = 0.18f; bool cjBreastBones = true;                               // [Shoulders]
    bool  recGuard = true; float recGuardSeconds = 40.0f; bool recSanitise = true; std::string getUpNameUp = "getup", getUpNameDown = "getup_front", getUpBlock = "ped";                                                                    // [Recovery] v2.9 recovery system
    bool  active = true; float activeSeconds = 0.8f, activeStrength = 0.5f;      // stagger / balance assist at the start

    bool  ignoreAiMotion = true;          // do not mistake the ped's own AI / animation movement for a script velocity
    int   gridN = 14; float gridSpacing = 0.6f;
    float rebuildSecs = 0.8f, rebuildDist = 2.0f; int wallRays = 16;
    bool  collideVehicles = true, collidePeds = true, collideRagdolls = true, collideSelf = true; float proxyRange = 14.0f;

    float velUnits = 50.0f;               // game velocity units per frame -> metres per second
    float teleportThreshold = 0.15f, velThreshold = 0.8f;

    bool  onlineLocalOnly = true;
    bool  logEnabled = true, verbose = false;

    // [Immunity] 02AB set_actor_immunities (BP FP EP CP MP) and 02A9 set_actor_immune_to_nonplayer
    bool  respectImmunity = true, immunePlayer = true, immunePeds = true;
    bool  immuneNeedAll = true;           // 1 = all five proofs must be on (02AB with BP FP EP CP MP all 1); 0 = any one of them is enough
    bool  immuneNonPlayer = true;         // a ped set with 02A9 counts as immune
    // [Collision]
    float skinMargin = 0.012f;            // added to every capsule radius: the skinned mesh is thicker than the bone capsules
    // [Compat] aiming / punching while the player ragdolls
    bool  keepStanding = true;            // keep the player's "is standing" state set so the game does not switch him to the in-air / fall tasks
    bool  liftPlayerOrigin = true;        // keep the player's entity origin at standing height above the ground (aim ray start, camera, script offsets)
    float aimOriginHeight = 0.9f;
    // [Recovery]
    float maxRelVel = 14.0f, maxAnchorGap = 0.05f;   // a limb may not move faster than this relative to its parent; joint separation that is pulled back at once
    bool  gameSweep = true;                // after every physics step each body is swept against the GAME's own collision (buildings, vehicles, objects, ground)
    // [CJ] specialised upper-arm profile (model index 0)
    // [Compat]
    bool  ragdollTargetable = false;       // keep a ragdolling ped's game collision ON (physics forces disabled) so line-of-sight natives (06BD / 86BD actor 1) and weapons still see it
    bool  blockMelee = true;              // no punches / melee / gift attacks for the player while ragdolling (shooting stays)
    // [Impact]
    bool  impactEnabled = true; float rImpactMinSpeed = 3.0f, groundDamageScale = 1.0f, vehicleDamageScale = 1.0f, weaponImpulse = 1.0f;
    // [Sounds]
    bool  soundsEnabled = true; std::string soundDir; float soundRange = 45.0f;
    bool  voicesEnabled = true; int phrasePain = 0, phraseScream = 0; float voiceCooldown = 2.5f;
    bool  cjProfile = true; float cjArmTwist = 0.30f, cjArmCone = 0.85f, cjArmPlane = 0.80f, cjArmFriction = 1.6f;

    // ---- v2.7 (every key below is optional: an INI written for an older version simply gets these defaults) ----
    // [ActiveRagdoll]
    bool  arEnabled = true; float arStrength = 1.0f, arSeconds = 3.0f, arDelay = 0.12f, arRange = 35.0f, arStiffness = 1.0f;
    int   arMaxActive = 4;
    float arStunSpeed = 6.0f, arStunSeconds = 0.7f;     // an impact faster than this switches the controllers off, they come back over StunSeconds
    bool  wristFlex = true; float wristMax = 35.0f * 0.0174532925f;     // visual wrist secondary motion (radians)
    bool  armKeepOut = true;                           // v2.8: [Arms] KeepOut - the soft arm-vs-torso column
    float armSpinLimit = 8.0f;                          // rad/s an arm may spin about its own axis relative to the chest
    float limbInertia = 3.0f;                           // inertia multiplier of the arms (light limbs made the solver jitter / spin)
    // [Balance]
    bool  balEnabled = true; float balSupport = 0.8f, balMaxLean = 50.0f * 0.0174532925f, balRecoveryForce = 0.6f;
    bool  balStep = true; float balStepThr = 0.18f, balStepSecs = 0.28f, balFallThr = 0.6f; int balMaxSteps = 3;
    bool  balEndEarly = true; float balRecoveredSecs = 1.0f;
    // [ProtectiveReflexes]
    bool  refEnabled = true; float refArmReach = 1.0f, refHead = 1.0f, refLanding = 1.0f, refTuckSpeed = 8.0f, refLookAhead = 0.35f, refFallLean = 30.0f * 0.0174532925f;
    // [JointLimits]  (radians inside; the INI uses degrees)
    float kneeMaxFlex = 2.4f, kneeHyper = 0.08f, elbowMaxFlex = 2.35f, elbowHyper = 0.08f, hipBack = 0.45f, shoulderBack = 0.58f;
    bool  limitGovernor = true; float limitTol = 3.0f * 0.0174532925f;
    // [FaceRecovery]
    // [DebugJoints]
    bool  dbgJoints = true; float dbgJointRot = 15.0f * 0.0174532925f;
};
static Cfg cfg;
static std::string g_iniPath, g_logPath, g_baseDir;
static std::unordered_map<std::string, int> g_soundCache;      // sample base name -> number of variants found
static bool g_scriptHookOk = false;
static const char* g_why = "unknown";           // what asked for the ragdoll that is being started (written to the log)

static std::string Trim(std::string s) {
    size_t a = s.find_first_not_of(" \t\r\n"), b = s.find_last_not_of(" \t\r\n");
    return a == std::string::npos ? "" : s.substr(a, b - a + 1);
}
static std::string S(const char* sec, const char* key) {
    char buf[256];
    GetPrivateProfileStringA(sec, key, "", buf, sizeof(buf), g_iniPath.c_str());
    std::string r = buf;
    size_t c = r.find(';');
    if (c != std::string::npos) r = r.substr(0, c);
    return Trim(r);
}
static float F(const char* sec, const char* key, float d) {
    std::string s = S(sec, key);
    if (s.empty()) return d;
    char* e; double v = strtod(s.c_str(), &e);
    return e == s.c_str() ? d : (float)v;
}
static long L(const char* sec, const char* key, long d) {
    std::string s = S(sec, key);
    if (s.empty()) return d;
    char* e; long v = strtol(s.c_str(), &e, 0);
    return e == s.c_str() ? d : v;
}
static bool B(const char* sec, const char* key, bool d) { return L(sec, key, d ? 1 : 0) != 0; }
static float Deg2Rad(float d) { return d * 0.0174532925f; }
static float FDeg(const char* sec, const char* key, float defRad) {         // an angle written in degrees in the INI; when the key is missing the default (radians) is returned unchanged
    std::string s = S(sec, key);
    if (s.empty()) return defRad;
    char* e; double v = strtod(s.c_str(), &e);
    return e == s.c_str() ? defRad : Deg2Rad((float)v);
}

static void LoadConfig() {
    Cfg c;
    g_soundCache.clear();
    c.enabled = B("General", "Enabled", true);
    c.maxRagdolls = (int)L("General", "MaxRagdolls", c.maxRagdolls);
    c.radius = F("General", "Radius", c.radius);
    c.reloadKey = L("Keys", "Reload", c.reloadKey);
    c.toggleKey = L("Keys", "Toggle", c.toggleKey);
    c.testKey = L("Keys", "TestPlayer", c.testKey);

    c.onDeath = B("Triggers", "OnDeath", true);
    c.onImpact = false; // legacy impact trigger intentionally disabled (replaced by OnDamage / OnVehicleHit / OnAnimation)
    c.onFall = B("Triggers", "OnFall", false);
    c.impactDelta = F("Triggers", "ImpactSpeedChange", c.impactDelta);
    c.impactMinSpeed = F("Triggers", "ImpactMinSpeed", c.impactMinSpeed);
    c.fallSpeed = F("Triggers", "FallSpeed", c.fallSpeed);
    c.affectPlayer = B("Triggers", "AffectPlayer", true);
    c.affectPeds = B("Triggers", "AffectPeds", true);
    c.onDamage = B("Triggers", "OnDamage", true);
    c.damageThreshold = F("Triggers", "DamageThreshold", c.damageThreshold);
    c.damageImpulse = F("Triggers", "DamageImpulse", c.damageImpulse);
    c.onVehicleHit = B("Triggers", "OnVehicleHit", true);
    c.vehicleHitSpeed = F("Triggers", "VehicleHitMinSpeed", c.vehicleHitSpeed);
    c.vehicleHitTransfer = F("Triggers", "VehicleHitTransfer", c.vehicleHitTransfer);

    c.recoverAfter = F("Recovery", "RecoverAfterSeconds", c.recoverAfter);
    c.restSpeed = F("Recovery", "RestSpeed", c.restSpeed);
    c.deadStays = B("Recovery", "DeadStayRagdolled", true);
    c.getUp = B("Recovery", "GetUp", true);
    c.getUpAnim = B("Recovery", "GetUpAnimation", true);
    c.getUpBlend = F("Recovery", "GetUpBlendSeconds", c.getUpBlend);
    c.getUpMaxWait = F("Recovery", "GetUpMaxWaitSeconds", c.getUpMaxWait);
    c.getUpHeadingOffset = F("Recovery", "GetUpHeadingOffsetDegrees", c.getUpHeadingOffset);
    c.getUpClearance = F("Recovery", "GetUpClearance", c.getUpClearance);

    c.gravity = F("Physics", "Gravity", c.gravity);
    c.friction = F("Physics", "Friction", c.friction);
    c.restitution = F("Physics", "Bounciness", c.restitution);
    c.linDamp = F("Physics", "LinearDamping", c.linDamp);
    c.angDamp = F("Physics", "AngularDamping", c.angDamp);
    c.jointFriction = F("Physics", "JointFriction", c.jointFriction);
    c.jointStiffness = F("Physics", "JointStiffness", c.jointStiffness);
    c.totalMass = F("Physics", "TotalMass", c.totalMass);
    c.limitScale = F("Physics", "JointLimitScale", c.limitScale);
    c.radiusScale = F("Physics", "BodyThicknessScale", c.radiusScale);
    c.maxLinVel = F("Physics", "MaxSpeed", c.maxLinVel);
    c.strength = F("Physics", "Strength", c.strength);
    c.stepHz = F("Physics", "StepHz", c.stepHz);
    c.maxSubsteps = (int)L("Physics", "MaxSubstepsPerFrame", c.maxSubsteps);
    c.vehSubstep = B("Physics", "VehicleSubstepping", true);
    c.vehMaxSub = (int)L("Physics", "VehicleMaxSubdivision", c.vehMaxSub);
    c.vehStepTravel = F("Physics", "VehicleMaxStepTravel", c.vehStepTravel);
    c.vehSpeedCap = F("Physics", "VehicleSpeedCap", c.vehSpeedCap);
    c.euEnabled = B("Euphoria", "Enabled", true);
    c.euTone = B("Euphoria", "MuscleToneFromHealth", true);
    c.euReactSeconds = F("Euphoria", "ReactionSeconds", c.euReactSeconds);
    c.euHitStrength = F("Euphoria", "HitReactionStrength", c.euHitStrength);
    c.euVehicleBrace = F("Euphoria", "VehicleBraceStrength", c.euVehicleBrace);
    c.euWallBrace = F("Euphoria", "WallBraceStrength", c.euWallBrace);
    c.hitSystem = B("Weapons", "HitSystem", true);
    c.bulletBlood = B("Weapons", "BloodOnHits", true);
    c.headshotMul = F("Weapons", "HeadshotDamageMultiplier", c.headshotMul);
    c.meleeHits = B("Melee", "Enabled", true);
    c.meleeImpulse = F("Melee", "Impulse", c.meleeImpulse);
    c.meleeMinSpeed = F("Melee", "MinLimbSpeed", c.meleeMinSpeed);
    c.meleeFistDamage = F("Melee", "FistDamage", c.meleeFistDamage);
    c.meleeKickDamage = F("Melee", "KickDamage", c.meleeKickDamage);
    c.meleeWeaponDamage = F("Melee", "WeaponDamage", c.meleeWeaponDamage);
    c.smoothRender = B("Camera", "SmoothRender", true);
    c.exactTimeStep = B("Time", "ExactTimeStep", true);
    c.proxyStepSync = B("Time", "ProxyStepSync", true);
    c.pedHits = B("PedImpact", "Enabled", true);
    c.pedHitMinSpeed = F("PedImpact", "MinClosingSpeed", c.pedHitMinSpeed);
    c.pedHitMinImpulse = F("PedImpact", "MinImpulse", c.pedHitMinImpulse);
    c.pedHitMass = F("PedImpact", "PedMass", c.pedHitMass);
    c.pedHitCooldown = F("PedImpact", "CooldownSeconds", c.pedHitCooldown);
    c.pedHitRestitution = F("PedImpact", "Restitution", c.pedHitRestitution);
    c.attachAware = B("Attach", "Enabled", true);
    c.attachFreq = F("Attach", "TetherFrequencyHz", c.attachFreq);
    c.attachDamp = F("Attach", "TetherDamping", c.attachDamp);
    c.attachMaxAccel = F("Attach", "MaxAcceleration", c.attachMaxAccel);
    c.attachRelease = F("Attach", "ReleaseBlendSeconds", c.attachRelease);
    c.attachGrace = F("Attach", "ReleaseGraceSeconds", c.attachGrace);
    c.headDismember = B("Weapons", "HeadDismember", true);
    c.clavFollow = F("Shoulders", "ClavicleFollow", c.clavFollow);
    c.clavMax = FDeg("Shoulders", "ClavicleMaxDegrees", c.clavMax);
    c.clavProtract = FDeg("Shoulders", "ClavicleProtractDegrees", c.clavProtract);
    c.shoulderRig = B("Shoulders", "Enabled", true);
    c.cjBreastBones = B("Shoulders", "CJBreastBones", true);
    c.recGuard = B("Recovery", "FaceGuard", true);
    c.recGuardSeconds = F("Recovery", "FaceGuardSeconds", c.recGuardSeconds);
    c.recSanitise = B("Recovery", "SanitisePose", true);
    { std::string v = S("Recovery", "GetUpFaceUp");   if (!v.empty()) c.getUpNameUp = v; }
    { std::string v = S("Recovery", "GetUpFaceDown"); if (!v.empty()) c.getUpNameDown = v; }
    { std::string v = S("Recovery", "GetUpBlock");    if (!v.empty()) c.getUpBlock = v; }
    c.anchorSlowTau = F("Camera", "AnchorSlowSeconds", c.anchorSlowTau);
    c.anchorFastTau = F("Camera", "AnchorFastSeconds", c.anchorFastTau);
    c.anchorSpeedLo = F("Camera", "AnchorSpeedLow", c.anchorSpeedLo);
    c.anchorSpeedHi = F("Camera", "AnchorSpeedHigh", c.anchorSpeedHi);
    c.linearCast = B("Physics", "FastMotionProtection", true);
    c.active = B("Physics", "StaggerAssist", true);
    c.activeSeconds = F("Physics", "StaggerSeconds", c.activeSeconds);
    c.activeStrength = F("Physics", "StaggerStrength", c.activeStrength);

    c.gridN = (int)L("Collision", "GroundGrid", c.gridN);
    c.gridSpacing = F("Collision", "GroundSpacing", c.gridSpacing);
    c.onAnimation = B("Triggers", "OnAnimation", true);
    {   // [AnimationTriggers]: every key called Animation<number> is a slot (Animation1, Animation2, ... as many as you like; the number only
        // sets the order). The value is the animation's name inside its .ifp, case does not matter.
        static char buf[32768];
        DWORD n = GetPrivateProfileSectionA("AnimationTriggers", buf, (DWORD)sizeof(buf), g_iniPath.c_str());
        std::vector<std::pair<int, std::string>> slots;
        int seq = 0;
        for (const char* q = buf; n && *q && (size_t)(q - buf) < sizeof(buf); q += strlen(q) + 1) {
            std::string line = q;
            size_t eq = line.find('=');
            if (eq == std::string::npos) continue;
            std::string key = Trim(line.substr(0, eq)), val = line.substr(eq + 1);
            size_t sc = val.find(';');
            if (sc != std::string::npos) val.resize(sc);
            val = Trim(val);
            if (val.size() >= 2 && (val.front() == '"' || val.front() == '\'') && val.back() == val.front()) val = Trim(val.substr(1, val.size() - 2));
            for (char& ch : key) ch = (char)tolower((unsigned char)ch);
            if (val.empty() || key.compare(0, 9, "animation") != 0) continue;
            int idx = key.size() > 9 ? atoi(key.c_str() + 9) : 0;
            slots.push_back({ idx > 0 ? idx : 1000000 + seq, val });
            seq++;
        }
        std::stable_sort(slots.begin(), slots.end(), [](const std::pair<int, std::string>& a, const std::pair<int, std::string>& b) { return a.first < b.first; });
        for (auto& sl : slots) {
            bool dup = false;
            for (auto& have : c.animNames) if (_stricmp(have.c_str(), sl.second.c_str()) == 0) dup = true;
            if (!dup) c.animNames.push_back(sl.second);
        }
    }
    c.ignoreAiMotion = B("Sync", "IgnoreAiMotion", true);
    c.rebuildSecs = F("Collision", "RebuildSeconds", c.rebuildSecs);
    c.rebuildDist = F("Collision", "RebuildDistance", c.rebuildDist);
    c.wallRays = (int)L("Collision", "WallRays", c.wallRays);
    c.collideVehicles = B("Collision", "CollideVehicles", true);
    c.collidePeds = B("Collision", "CollidePeds", true);
    c.collideRagdolls = B("Collision", "CollideRagdolls", true);
    c.collideSelf = B("Collision", "CollideSelf", true);
    c.proxyRange = F("Collision", "ProxyRange", c.proxyRange);

    c.velUnits = F("Sync", "VelocityUnits", c.velUnits);
    c.teleportThreshold = F("Sync", "TeleportThreshold", c.teleportThreshold);
    c.velThreshold = F("Sync", "VelocityThreshold", c.velThreshold);

    c.onlineLocalOnly = B("Online", "OnlyLocalPlayer", true);
    c.logEnabled = B("Debug", "Log", true);
    c.verbose = B("Debug", "Verbose", false);

    c.respectImmunity = B("Immunity", "RespectImmunity", true);
    c.immunePlayer = B("Immunity", "AffectPlayer", true);
    c.immunePeds = B("Immunity", "AffectPeds", true);
    c.immuneNeedAll = B("Immunity", "RequireAllProofs", true);
    c.immuneNonPlayer = B("Immunity", "NonPlayerImmunityCounts", true);
    c.skinMargin = F("Collision", "SkinMargin", c.skinMargin);
    c.keepStanding = B("Compat", "KeepPlayerStanding", true);
    c.liftPlayerOrigin = B("Compat", "LiftPlayerOrigin", true);
    c.aimOriginHeight = F("Compat", "AimOriginHeight", c.aimOriginHeight);
    c.gameSweep = B("Collision", "GameCollisionSweep", true);
    c.maxRelVel = F("Physics", "MaxLimbRelativeSpeed", c.maxRelVel);
    c.maxAnchorGap = F("Physics", "MaxJointGap", c.maxAnchorGap);
    c.cjProfile = B("CJ", "Enabled", true);
    c.cjArmTwist = F("CJ", "UpperArmTwist", c.cjArmTwist);
    c.cjArmCone = F("CJ", "UpperArmConeScale", c.cjArmCone);
    c.cjArmPlane = F("CJ", "UpperArmPlaneScale", c.cjArmPlane);
    c.cjArmFriction = F("CJ", "UpperArmFrictionScale", c.cjArmFriction);
    c.ragdollTargetable = B("Compat", "RagdollTargetable", false);
    c.blockMelee = B("Compat", "BlockMeleeWhileRagdoll", true);
    c.impactEnabled = B("Impact", "Enabled", true);
    c.rImpactMinSpeed = F("Impact", "MinSpeed", c.rImpactMinSpeed);
    c.groundDamageScale = F("Impact", "SolidDamageScale", c.groundDamageScale);
    c.vehicleDamageScale = F("Impact", "VehicleDamageScale", c.vehicleDamageScale);
    c.weaponImpulse = F("Impact", "WeaponImpulse", c.weaponImpulse);
    c.soundsEnabled = B("Sounds", "Enabled", true);
    { std::string d = S("Sounds", "Folder"); if (d.empty()) d = "RagdollJolt\\sounds"; if (d.size() > 1 && d[1] != ':' && d[0] != '\\') d = g_baseDir + d; if (!d.empty() && d.back() != '\\') d += '\\'; c.soundDir = d; }
    c.soundRange = F("Sounds", "Range", c.soundRange);
    c.voicesEnabled = B("Sounds", "Voices", true);
    c.phrasePain = (int)L("Sounds", "PainPhraseId", 0);
    c.phraseScream = (int)L("Sounds", "ScreamPhraseId", 0);
    c.voiceCooldown = F("Sounds", "VoiceCooldownSeconds", c.voiceCooldown);

    // ---- v2.7 sections. Existing keys above are untouched; a missing section / key keeps the default from the Cfg struct. ----
    c.arEnabled = B("ActiveRagdoll", "Enabled", true);
    c.arStrength = F("ActiveRagdoll", "Strength", c.arStrength);
    c.arSeconds = F("ActiveRagdoll", "ActiveSeconds", c.arSeconds);
    c.arDelay = F("ActiveRagdoll", "ReactionDelaySeconds", c.arDelay);
    c.arMaxActive = (int)L("ActiveRagdoll", "MaxActiveRagdolls", c.arMaxActive);
    c.arRange = F("ActiveRagdoll", "ActiveRange", c.arRange);
    c.arStiffness = F("ActiveRagdoll", "Stiffness", c.arStiffness);
    c.arStunSpeed = F("ActiveRagdoll", "StunSpeed", c.arStunSpeed);
    c.arStunSeconds = F("ActiveRagdoll", "StunSeconds", c.arStunSeconds);
    c.wristFlex = B("ActiveRagdoll", "WristFlex", true);
    c.wristMax = FDeg("ActiveRagdoll", "WristMaxDegrees", c.wristMax);
    c.armSpinLimit = F("ActiveRagdoll", "ArmSpinLimit", c.armSpinLimit);
    c.limbInertia = F("ActiveRagdoll", "LimbInertiaScale", c.limbInertia);
    c.armKeepOut = B("Arms", "KeepOut", true);
    c.balEnabled = B("Balance", "Enabled", true);
    c.balSupport = F("Balance", "Support", c.balSupport);
    c.balMaxLean = FDeg("Balance", "MaxLeanDegrees", c.balMaxLean);
    c.balRecoveryForce = F("Balance", "RecoveryForce", c.balRecoveryForce);
    c.balStep = B("Balance", "Steps", true);
    c.balStepThr = F("Balance", "StepThreshold", c.balStepThr);
    c.balStepSecs = F("Balance", "StepSeconds", c.balStepSecs);
    c.balMaxSteps = (int)L("Balance", "MaxSteps", c.balMaxSteps);
    c.balFallThr = F("Balance", "FallThreshold", c.balFallThr);
    c.balEndEarly = B("Balance", "EndWhenRecovered", true);
    c.balRecoveredSecs = F("Balance", "RecoveredSeconds", c.balRecoveredSecs);
    c.refEnabled = B("ProtectiveReflexes", "Enabled", true);
    c.refArmReach = F("ProtectiveReflexes", "ArmReach", c.refArmReach);
    c.refHead = F("ProtectiveReflexes", "HeadProtection", c.refHead);
    c.refLanding = F("ProtectiveReflexes", "LandingCrouch", c.refLanding);
    c.refTuckSpeed = F("ProtectiveReflexes", "TuckSpeed", c.refTuckSpeed);
    c.refLookAhead = F("ProtectiveReflexes", "LookAheadSeconds", c.refLookAhead);
    c.refFallLean = FDeg("ProtectiveReflexes", "FallLeanDegrees", c.refFallLean);
    c.kneeMaxFlex = FDeg("JointLimits", "KneeMaxFlexDegrees", c.kneeMaxFlex);
    c.kneeHyper = FDeg("JointLimits", "KneeHyperextendDegrees", c.kneeHyper);
    c.elbowMaxFlex = FDeg("JointLimits", "ElbowMaxFlexDegrees", c.elbowMaxFlex);
    c.elbowHyper = FDeg("JointLimits", "ElbowHyperextendDegrees", c.elbowHyper);
    c.hipBack = FDeg("JointLimits", "HipBackDegrees", c.hipBack);
    c.shoulderBack = FDeg("JointLimits", "ShoulderBackDegrees", c.shoulderBack);
    c.shoulderIn = FDeg("JointLimits", "ShoulderInDegrees", c.shoulderIn);
    c.shoulderOut = FDeg("JointLimits", "ShoulderOutDegrees", c.shoulderOut);
    c.shoulderFwd = FDeg("JointLimits", "ShoulderForwardDegrees", c.shoulderFwd);
    c.hipIn = FDeg("JointLimits", "HipInDegrees", c.hipIn);
    c.hipOut = FDeg("JointLimits", "HipOutDegrees", c.hipOut);
    c.hipFwd = FDeg("JointLimits", "HipForwardDegrees", c.hipFwd);
    c.hipTwist = FDeg("JointLimits", "HipTwistDegrees", c.hipTwist);
    c.legSwayDamp = F("JointLimits", "LegSwayDamping", c.legSwayDamp);
    c.armSwayDamp = F("JointLimits", "ArmSwayDamping", c.armSwayDamp);
    c.limitGovernor = B("JointLimits", "Governor", true);
    c.limitTol = FDeg("JointLimits", "GovernorToleranceDegrees", c.limitTol);
    c.dbgJoints = B("DebugJoints", "LogViolations", true);
    c.dbgJointRot = FDeg("DebugJoints", "ViolationDegrees", c.dbgJointRot);
    c.skinMargin = std::clamp(c.skinMargin, 0.0f, 0.05f);
    c.aimOriginHeight = std::clamp(c.aimOriginHeight, 0.0f, 1.2f);
    c.maxRagdolls = std::clamp(c.maxRagdolls, 1, 24);
    c.arStrength = std::clamp(c.arStrength, 0.0f, 3.0f);
    c.arSeconds = std::clamp(c.arSeconds, 0.0f, 20.0f);
    c.arDelay = std::clamp(c.arDelay, 0.0f, 1.0f);
    c.arMaxActive = std::clamp(c.arMaxActive, 0, 24);
    c.arRange = std::max(c.arRange, 2.0f);
    c.arStiffness = std::clamp(c.arStiffness, 0.1f, 4.0f);
    c.arStunSpeed = std::max(c.arStunSpeed, 1.5f);
    c.arStunSeconds = std::clamp(c.arStunSeconds, 0.05f, 5.0f);
    c.wristMax = std::clamp(c.wristMax, 0.0f, 1.2f);
    c.armSpinLimit = std::clamp(c.armSpinLimit, 0.5f, 30.0f);
    c.limbInertia = std::clamp(c.limbInertia, 1.0f, 8.0f);
    c.balSupport = std::clamp(c.balSupport, 0.0f, 0.9f);
    c.balMaxLean = std::clamp(c.balMaxLean, 0.2f, 1.3f);
    c.balRecoveryForce = std::clamp(c.balRecoveryForce, 0.0f, 1.0f);
    c.balStepThr = std::clamp(c.balStepThr, 0.05f, 0.6f);
    c.balStepSecs = std::clamp(c.balStepSecs, 0.12f, 0.8f);
    c.balMaxSteps = std::clamp(c.balMaxSteps, 0, 8);
    c.balFallThr = std::max(c.balFallThr, c.balStepThr + 0.1f);
    c.balRecoveredSecs = std::clamp(c.balRecoveredSecs, 0.3f, 10.0f);
    c.refArmReach = std::clamp(c.refArmReach, 0.0f, 1.5f);
    c.refHead = std::clamp(c.refHead, 0.0f, 1.5f);
    c.refLanding = std::clamp(c.refLanding, 0.0f, 1.5f);
    c.refTuckSpeed = std::max(c.refTuckSpeed, 2.0f);
    c.refLookAhead = std::clamp(c.refLookAhead, 0.05f, 1.0f);
    c.refFallLean = std::clamp(c.refFallLean, 0.2f, 1.2f);
    c.kneeMaxFlex = std::clamp(c.kneeMaxFlex, 0.6f, 2.8f);
    c.elbowMaxFlex = std::clamp(c.elbowMaxFlex, 0.6f, 2.8f);
    c.kneeHyper = std::clamp(c.kneeHyper, 0.0f, 0.5f);
    c.elbowHyper = std::clamp(c.elbowHyper, 0.0f, 0.5f);
    c.hipBack = std::clamp(c.hipBack, 0.05f, 1.2f);
    c.shoulderBack = std::clamp(c.shoulderBack, 0.05f, 1.5f);
    c.shoulderIn = std::clamp(c.shoulderIn, 0.0f, 0.8f); c.shoulderOut = std::clamp(c.shoulderOut, 0.8f, 3.1f); c.shoulderFwd = std::clamp(c.shoulderFwd, 0.8f, 3.1f);
    c.hipIn = std::clamp(c.hipIn, 0.0f, 0.8f); c.hipOut = std::clamp(c.hipOut, 0.2f, 1.2f); c.hipFwd = std::clamp(c.hipFwd, 0.6f, 2.6f); c.hipTwist = std::clamp(c.hipTwist, 0.05f, 0.8f);
    c.legSwayDamp = std::clamp(c.legSwayDamp, 0.0f, 30.0f); c.armSwayDamp = std::clamp(c.armSwayDamp, 0.0f, 30.0f);
    c.pedHitMinSpeed = std::max(1.0f, c.pedHitMinSpeed); c.pedHitMinImpulse = std::max(10.0f, c.pedHitMinImpulse); c.pedHitMass = std::clamp(c.pedHitMass, 30.0f, 200.0f);
    c.attachFreq = std::clamp(c.attachFreq, 0.5f, 12.0f); c.attachDamp = std::clamp(c.attachDamp, 0.3f, 3.0f); c.attachMaxAccel = std::clamp(c.attachMaxAccel, 10.0f, 400.0f);
    c.clavFollow = std::clamp(c.clavFollow, 0.0f, 1.0f); c.clavMax = std::clamp(c.clavMax, 0.0f, 0.7f); c.clavProtract = std::clamp(c.clavProtract, 0.0f, 0.5f);
    c.limitTol = std::clamp(c.limitTol, 0.0f, 0.5f);
    c.dbgJointRot = std::clamp(c.dbgJointRot, 0.05f, 3.0f);
    c.gridN = std::clamp(c.gridN, 4, 30);
    if (c.gridSpacing < 0.3f) c.gridSpacing = 0.3f;
    if (c.stepHz < 20.0f) c.stepHz = 20.0f;
    if (c.maxSubsteps < 1) c.maxSubsteps = 1;
    c.vehMaxSub = std::clamp(c.vehMaxSub, 1, 8); c.vehStepTravel = std::clamp(c.vehStepTravel, 0.03f, 0.5f); c.vehSpeedCap = std::clamp(c.vehSpeedCap, 0.8f, 3.0f);
    c.anchorSlowTau = std::clamp(c.anchorSlowTau, 0.005f, 0.5f); c.anchorFastTau = std::clamp(c.anchorFastTau, c.anchorSlowTau, 1.5f);
    if (c.anchorSpeedHi < c.anchorSpeedLo + 0.5f) c.anchorSpeedHi = c.anchorSpeedLo + 0.5f;
    c.wallRays = std::clamp(c.wallRays, 0, 16);
    if (c.totalMass < 20.0f) c.totalMass = 20.0f;
    if (c.jointStiffness < 0.0f) c.jointStiffness = 0.0f;
    if (c.getUpBlend < 0.1f) c.getUpBlend = 0.1f;
    if (c.activeSeconds < 0.05f) c.activeSeconds = 0.05f;
    if (c.proxyRange < 4.0f) c.proxyRange = 4.0f;
    cfg = c;
}

// ===================== log =====================
static int g_logLines = 0;
static void Log(const char* fmt, ...) {
    if (!cfg.logEnabled || g_logLines > 1500) return;
    FILE* f = fopen(g_logPath.c_str(), "a");
    if (!f) return;
    va_list ap; va_start(ap, fmt);
    vfprintf(f, fmt, ap);
    va_end(ap);
    fputc('\n', f);
    fclose(f);
    g_logLines++;
}
#define Logv(...) do { if (cfg.verbose) Log(__VA_ARGS__); } while (0)

// ===================== SDK compatibility (a missing piece turns that feature off, never breaks the build) =====================
template <class P> static CVector PedPos(P* p) {
    if constexpr (requires { p->GetPosition(); }) { auto v = p->GetPosition(); return CVector(v.x, v.y, v.z); }
    else return CVector(0, 0, 0);
}
template <class P> inline constexpr bool kCanSetPos = requires(P* p, float f) { p->SetPosn(f, f, f); } || requires(P* p) { p->m_matrix->pos.x; };
template <class P> static void SetPedPos(P* p, const CVector& v) {
    if constexpr (requires { p->SetPosn(v.x, v.y, v.z); }) p->SetPosn(v.x, v.y, v.z);
    else if constexpr (requires { p->m_matrix->pos.x; }) { if (p->m_matrix) { p->m_matrix->pos.x = v.x; p->m_matrix->pos.y = v.y; p->m_matrix->pos.z = v.z; } }
}
template <class P> static CVector PedVel(P* p) {
    if constexpr (requires { p->m_vecMoveSpeed.x; }) return CVector(p->m_vecMoveSpeed.x, p->m_vecMoveSpeed.y, p->m_vecMoveSpeed.z);
    else return CVector(0, 0, 0);
}
template <class P> static void SetPedVel(P* p, const CVector& v) {
    if constexpr (requires { p->m_vecMoveSpeed.x; }) { p->m_vecMoveSpeed.x = v.x; p->m_vecMoveSpeed.y = v.y; p->m_vecMoveSpeed.z = v.z; }
}
template <class P> static bool PedCollision(P* p) {
    if constexpr (requires { p->bUsesCollision; }) return p->bUsesCollision;
    else if constexpr (requires { p->m_bUsesCollision; }) return p->m_bUsesCollision;
    else return true;
}
template <class P> static void SetPedCollision(P* p, bool on) {
    if constexpr (requires { p->bUsesCollision = on; }) p->bUsesCollision = on;
    else if constexpr (requires { p->m_bUsesCollision = on; }) p->m_bUsesCollision = on;
}
template <class P> static bool PedHierarchyLocked(P* p) {
    if constexpr (requires { p->bDontUpdateHierarchy; }) return p->bDontUpdateHierarchy;
    else if constexpr (requires { p->m_bDontUpdateHierarchy; }) return p->m_bDontUpdateHierarchy;
    else return false;
}
template <class P> static void LockPedHierarchy(P* p, bool lock) {
    if constexpr (requires { p->bDontUpdateHierarchy = lock; }) p->bDontUpdateHierarchy = lock;
    else if constexpr (requires { p->m_bDontUpdateHierarchy = lock; }) p->m_bDontUpdateHierarchy = lock;
}
template <class P> static bool PedVisible(P* p) {
    if constexpr (requires { p->bIsVisible; }) return p->bIsVisible;
    else if constexpr (requires { p->m_bIsVisible; }) return p->m_bIsVisible;
    else return true;
}
template <class P> static void SetPedVisible(P* p, bool visible) {
    if constexpr (requires { p->bIsVisible = visible; }) p->bIsVisible = visible;
    else if constexpr (requires { p->m_bIsVisible = visible; }) p->m_bIsVisible = visible;
}
// The game rebuilds the ped's matrix heading from m_fHeadingCurrent every frame (the Plugin SDK's names; v2.7 only knew m_fRotationCur / m_fRotationReq,
// found neither, and so did nothing): a heading that was only set on the matrix was turned back to the old one - during a get-up the ped spun
// away from the pose the animation was matched to.
template <class P> static void FaceHeading(P* p, float h) {
    if constexpr (requires { p->m_fHeadingCurrent; }) p->m_fHeadingCurrent = h;
    if constexpr (requires { p->m_fHeadingGoal; }) p->m_fHeadingGoal = h;
    if constexpr (requires { p->m_fRotationCur; }) p->m_fRotationCur = h;
    if constexpr (requires { p->m_fRotationReq; }) p->m_fRotationReq = h;
}
template <class P> static constexpr bool HeadingFieldsFound() { return requires(P* p) { p->m_fHeadingCurrent; } || requires(P* p) { p->m_fRotationCur; }; }
template <class P> static bool InVehicle(P* p) {
    if constexpr (requires { p->m_nPedFlags.bInVehicle; })      return p->m_nPedFlags.bInVehicle;
    else if constexpr (requires { p->m_PedFlags.bInVehicle; })  return p->m_PedFlags.bInVehicle;
    else if constexpr (requires { p->bInVehicle; })             return p->bInVehicle;
    else if constexpr (requires { p->m_pVehicle; })             return p->m_pVehicle != nullptr;
    else return false;
}

// ---- immunity (Sanny Builder 02AB / 02A9) and the player's standing state. Every access is feature-detected (different Plugin-SDK
// versions name these members differently); one that cannot be found just returns false / does nothing and is reported in the log. ----
#define RD_PROOF_GETTER(FN, NAME, BIT) \
template <class P> static bool FN(P* p) { \
    if constexpr (requires { (bool)p->b##NAME; }) return (bool)p->b##NAME; \
    else if constexpr (requires { (bool)p->m_b##NAME; }) return (bool)p->m_b##NAME; \
    else if constexpr (requires { (unsigned)p->m_nPhysicalFlags; }) return (((unsigned)p->m_nPhysicalFlags) & (1u << (BIT))) != 0u; \
    else return false; }
RD_PROOF_GETTER(PedBulletProof, BulletProof, 16)
RD_PROOF_GETTER(PedFireProof, FireProof, 17)
RD_PROOF_GETTER(PedCollisionProof, CollisionProof, 18)
RD_PROOF_GETTER(PedMeleeProof, MeleeProof, 19)
RD_PROOF_GETTER(PedExplosionProof, ExplosionProof, 21)
template <class P> inline constexpr bool kHasProofs = requires(P* p) { (bool)p->bBulletProof; } || requires(P* p) { (bool)p->m_bBulletProof; } || requires(P* p) { (unsigned)p->m_nPhysicalFlags; };
template <class P> static bool PedOnlyDamagedByPlayer(P* p) {     // 02A9
    if constexpr (requires { (bool)p->m_nPedFlags.bOnlyDamagedByPlayer; }) return (bool)p->m_nPedFlags.bOnlyDamagedByPlayer;
    else if constexpr (requires { (bool)p->m_PedFlags.bOnlyDamagedByPlayer; }) return (bool)p->m_PedFlags.bOnlyDamagedByPlayer;
    else if constexpr (requires { (bool)p->bOnlyDamagedByPlayer; }) return (bool)p->bOnlyDamagedByPlayer;
    else if constexpr (requires { (bool)p->m_bOnlyDamagedByPlayer; }) return (bool)p->m_bOnlyDamagedByPlayer;
    else if constexpr (requires { (bool)p->m_nPedFlags.bImmuneToNonPlayer; }) return (bool)p->m_nPedFlags.bImmuneToNonPlayer;
    else if constexpr (requires { (bool)p->bImmuneToNonPlayer; }) return (bool)p->bImmuneToNonPlayer;
    else return false;
}
template <class P> inline constexpr bool kHasNonPlayerFlag =
    requires(P* p) { (bool)p->m_nPedFlags.bOnlyDamagedByPlayer; } || requires(P* p) { (bool)p->m_PedFlags.bOnlyDamagedByPlayer; } ||
    requires(P* p) { (bool)p->bOnlyDamagedByPlayer; } || requires(P* p) { (bool)p->m_bOnlyDamagedByPlayer; } ||
    requires(P* p) { (bool)p->m_nPedFlags.bImmuneToNonPlayer; } || requires(P* p) { (bool)p->bImmuneToNonPlayer; };
#define RD_PEDFLAG(GETFN, SETFN, NAME) \
template <class P> static bool GETFN(P* p) { \
    if constexpr (requires { (bool)p->m_nPedFlags.b##NAME; }) return (bool)p->m_nPedFlags.b##NAME; \
    else if constexpr (requires { (bool)p->m_PedFlags.b##NAME; }) return (bool)p->m_PedFlags.b##NAME; \
    else if constexpr (requires { (bool)p->b##NAME; }) return (bool)p->b##NAME; \
    else return false; } \
template <class P> static void SETFN(P* p, bool v) { \
    if constexpr (requires { p->m_nPedFlags.b##NAME = v; }) p->m_nPedFlags.b##NAME = v; \
    else if constexpr (requires { p->m_PedFlags.b##NAME = v; }) p->m_PedFlags.b##NAME = v; \
    else if constexpr (requires { p->b##NAME = v; }) p->b##NAME = v; }
RD_PEDFLAG(PedIsStanding, SetPedIsStanding, IsStanding)
RD_PEDFLAG(PedWasStanding, SetPedWasStanding, WasStanding)
RD_PEDFLAG(PedIsInTheAir, SetPedIsInTheAir, IsInTheAir)
RD_PEDFLAG(PedIsLanding, SetPedIsLanding, IsLanding)
// v2.9: CPhysical::m_pAttachedTo - non-null while a script / the game places this ped relative to another entity every frame (070A / 04F4 turret mode,
// a carried or held ped...). Builds whose SDK has no such member never see an attachment.
template <class P> static const void* PedAttachedPtr(P* p) {
    if constexpr (requires { p->m_pAttachedTo; }) return (const void*)p->m_pAttachedTo;
    else return nullptr;
}
// v2.9 HEAD DISMEMBERMENT. The game removes a head by remembering it (CPed::RemoveBodyPart -> m_nBodypartToRemove = PED_NODE_HEAD = 2) and then, in
// CPed::PreRenderAfterTest - right after the animation update - scaling the hierarchy matrices of bones 5 (neck), 6, 7 (head parts) and 8 (head) to ZERO.
// A ragdoll draws its own skeleton afterwards and used to overwrite those matrices, so the head came back. WriteBones now re-applies the zero scale.
template <class P> static bool PedHeadRemoved(P* p) {
    if constexpr (requires { p->m_nBodypartToRemove; }) return (int)p->m_nBodypartToRemove == 2;
    else return false;
}
template <class P> static bool PedRemoveHead(P* p) {
    if constexpr (requires { p->RemoveBodyPart(2, (char)0); }) { p->RemoveBodyPart(2, (char)0); return true; }
    else return false;
}
template <class P> static bool PedIsCJ(P* p) {
    if constexpr (requires { p->m_nModelIndex; }) return (int)p->m_nModelIndex == 0;
    else return false;
}

template <class P> inline constexpr bool kHasPhysFlags = requires(P* p) { (unsigned)p->m_nPhysicalFlags; p->m_nPhysicalFlags = (unsigned)0; };
// this SDK has no m_nPhysicalFlags member: the CPhysical flag dword is read / written directly (it sits at offset 0x40 in San Andreas)
template <class P> static unsigned PedPhysFlags(P* p) { if constexpr (kHasPhysFlags<P>) return (unsigned)p->m_nPhysicalFlags; else return *(unsigned*)((char*)p + 0x40); }
template <class P> static void SetPedPhysFlags(P* p, unsigned v) { if constexpr (kHasPhysFlags<P>) p->m_nPhysicalFlags = v; else *(unsigned*)((char*)p + 0x40) = v; }
template <class P> inline constexpr bool kHasSay = requires(P* p) { p->Say((unsigned short)1); };
template <class P> static bool PedSay(P* p, int phrase) {
    if constexpr (requires { p->Say((unsigned short)1); }) { p->Say((unsigned short)phrase); return true; }
    else return false;
}
// the Plugin SDK calls it m_nSelectedWepSlot; v2.7 only looked for m_nActiveWeaponSlot, found nothing and so never knew the weapon slot
// (no shot was ever detected, the melee block never ran)
template <class P> static constexpr bool kHasWepSlot = requires(P* p) { (int)p->m_nSelectedWepSlot; } || requires(P* p) { (int)p->m_nActiveWeaponSlot; };
template <class P> static int PedActiveSlot(P* p) {
    if constexpr (requires { (int)p->m_nSelectedWepSlot; }) return (int)p->m_nSelectedWepSlot;
    else if constexpr (requires { (int)p->m_nActiveWeaponSlot; }) return (int)p->m_nActiveWeaponSlot;
    else return -1;
}
template <class P> static CEntity* PedLastDamager(P* p) { if constexpr (requires { (CEntity*)p->m_pLastEntityDamage; }) return (CEntity*)p->m_pLastEntityDamage; else return nullptr; }

// Is this ped immune? 02AB (BP FP EP CP MP) and 02A9 (immune to non-player) are read straight from the ped, so every ped - and CJ - has
// its own answer. Only non-animation triggers ask; animation triggers, the F9 key and the Ragdoll_Start export ignore immunity.
static bool PedImmune(CPed* p, bool isPlayer) {
    if (!cfg.respectImmunity || !p) return false;
    if (isPlayer ? !cfg.immunePlayer : !cfg.immunePeds) return false;
    bool bp = PedBulletProof(p), fp = PedFireProof(p), ep = PedExplosionProof(p), cp = PedCollisionProof(p), mp = PedMeleeProof(p);
    bool proofs = cfg.immuneNeedAll ? (bp && fp && ep && cp && mp) : (bp || fp || ep || cp || mp);
    bool nonPlayer = cfg.immuneNonPlayer && PedOnlyDamagedByPlayer(p);
    return proofs || nonPlayer;
}

template <class P> struct BoneParamT;
template <class R, class C, class A1, class A2, class A3> struct BoneParamT<R(C::*)(A1, A2, A3)> { using type = A2; };
template <class P> static bool GetBone(P* p, int id, CVector& out) {
    RwV3d rv = { 0, 0, 0 };
    if constexpr (requires { p->GetBonePosition(rv, (unsigned int)id, true); }) {
        p->GetBonePosition(rv, (unsigned int)id, true); out = CVector(rv.x, rv.y, rv.z); return true;
    } else if constexpr (requires { p->GetBonePosition(out, (unsigned int)id, true); }) {
        p->GetBonePosition(out, (unsigned int)id, true); return true;
    } else {
        using Bt = typename BoneParamT<decltype(&P::GetBonePosition)>::type;
        if constexpr (requires { p->GetBonePosition(rv, static_cast<Bt>(id), true); }) {
            p->GetBonePosition(rv, static_cast<Bt>(id), true); out = CVector(rv.x, rv.y, rv.z); return true;
        } else { p->GetBonePosition(out, static_cast<Bt>(id), true); return true; }
    }
}

// the ped's own transform (the "object space" the skeleton matrices may be stored in)
template <class P> inline constexpr bool kHasPedMatrix = requires(P* p) { p->m_matrix->right.x; p->m_matrix->up.x; p->m_matrix->at.x; p->m_matrix->pos.x; };
template <class P> static bool PedMatrix(P* p, jp::Mat44& out) {
    if constexpr (kHasPedMatrix<P>) {
        if (!p->m_matrix) return false;
        auto& m = *p->m_matrix;
        out = jp::Mat44(jp::Vec4(m.right.x, m.right.y, m.right.z, 0.0f), jp::Vec4(m.up.x, m.up.y, m.up.z, 0.0f),
                        jp::Vec4(m.at.x, m.at.y, m.at.z, 0.0f), jp::Vec4(m.pos.x, m.pos.y, m.pos.z, 1.0f));
        return true;
    } else return false;
}

// the skeleton: ped -> clump -> animation hierarchy -> array of bone matrices
template <class P> static void* PedClumpPtr(P* p) {
    if constexpr (requires { p->GetClump(); }) return (void*)p->GetClump();
    else if constexpr (requires { p->m_pRwClump; }) return (void*)p->m_pRwClump;
    else if constexpr (requires { p->m_pRwObject; }) return (void*)p->m_pRwObject;
    else return nullptr;
}
template <class H> inline constexpr bool kHasHierarchyFields = requires(H* h) { h->numNodes; h->pMatrixArray[0].right.x; h->pMatrixArray[0].pos.x; };
template <class H> static int NodeCount(H* h) {
    if constexpr (kHasHierarchyFields<H>) return h->pMatrixArray ? (int)h->numNodes : 0;
    else return 0;
}
template <class H> static bool ReadNodes(H* h, std::vector<jp::Mat44>& out) {
    if constexpr (kHasHierarchyFields<H>) {
        int n = NodeCount(h);
        if (n <= 0 || n > 128) return false;
        out.resize(n);
        for (int k = 0; k < n; k++) {
            auto& m = h->pMatrixArray[k];
            out[k] = jp::Mat44(jp::Vec4(m.right.x, m.right.y, m.right.z, 0.0f), jp::Vec4(m.up.x, m.up.y, m.up.z, 0.0f),
                               jp::Vec4(m.at.x, m.at.y, m.at.z, 0.0f), jp::Vec4(m.pos.x, m.pos.y, m.pos.z, 1.0f));
        }
        return true;
    } else return false;
}
template <class H> static bool WriteNodes(H* h, const std::vector<jp::Mat44>& in) {
    if constexpr (kHasHierarchyFields<H>) {
        int n = NodeCount(h);
        if (n != (int)in.size()) return false;
        for (int k = 0; k < n; k++) {
            auto& m = h->pMatrixArray[k];
            jp::Vec3 x = in[k].GetAxisX(), y = in[k].GetAxisY(), z = in[k].GetAxisZ(), t = in[k].GetTranslation();
            m.right.x = x.GetX(); m.right.y = x.GetY(); m.right.z = x.GetZ();
            m.up.x = y.GetX();    m.up.y = y.GetY();    m.up.z = y.GetZ();
            m.at.x = z.GetX();    m.at.y = z.GetY();    m.at.z = z.GetZ();
            m.pos.x = t.GetX();   m.pos.y = t.GetY();   m.pos.z = t.GetZ();
        }
        return true;
    } else return false;
}


// ---- clump -> hierarchy -> matrices, all dependent so a missing function just turns the feature off ----
template <class C> inline constexpr bool kHasGetHier = requires(C* c) { GetAnimHierarchyFromSkinClump(c); };
template <class C> static bool ReadSkeleton(C* clump, std::vector<jp::Mat44>& nodes) {
    if constexpr (kHasGetHier<C>) {
        auto* h = GetAnimHierarchyFromSkinClump(clump);
        if (!h) return false;
        return ReadNodes(h, nodes);
    } else return false;
}
template <class C> static bool WriteSkeleton(C* clump, const std::vector<jp::Mat44>& nodes) {
    if constexpr (kHasGetHier<C>) {
        auto* h = GetAnimHierarchyFromSkinClump(clump);
        if (!h) return false;
        return WriteNodes(h, nodes);
    } else return false;
}
template <class C> constexpr bool SkeletonSupported() {
    if constexpr (kHasGetHier<C>) {
        using H = std::remove_pointer_t<decltype(GetAnimHierarchyFromSkinClump(std::declval<C*>()))>;
        return kHasHierarchyFields<H>;
    } else return false;
}
static constexpr bool kSkeletonOk = SkeletonSupported<RpClump>();

// bone tag (nodeID) of every skeleton node + the parent of every node, from the hierarchy's node info (RpHAnim push / pop flags).
template <class C> static bool ReadNodeIds(C* clump, std::vector<int>& ids, std::vector<int>& parent) {
    if constexpr (kHasGetHier<C>) {
        auto* h = GetAnimHierarchyFromSkinClump(clump);
        using H = std::remove_pointer_t<decltype(h)>;
        if constexpr (requires(H* x) { x->pNodeInfo[0].nodeID; x->pNodeInfo[0].flags; x->numNodes; }) {
            if (!h || !h->pNodeInfo) return false;
            int n = (int)h->numNodes;
            if (n <= 0 || n > 128) return false;
            ids.assign(n, -1); parent.assign(n, -1);
            std::vector<int> st;
            for (int k = 0; k < n; k++) {
                ids[k] = (int)h->pNodeInfo[k].nodeID;
                parent[k] = k == 0 ? -1 : (st.empty() ? 0 : st.back());
                int fl = (int)h->pNodeInfo[k].flags;
                if (fl & 2) st.push_back(k);                      // rpHANIMPUSHPARENTMATRIX: this node is the parent of the next ones
                if ((fl & 1) && !st.empty()) st.pop_back();       // rpHANIMPOPPARENTMATRIX: back to the previous parent
            }
            return true;
        } else return false;
    } else return false;
}
template <class C> constexpr bool NodeIdsSupported() {
    if constexpr (kHasGetHier<C>) {
        using H = std::remove_pointer_t<decltype(GetAnimHierarchyFromSkinClump(std::declval<C*>()))>;
        return requires(H* x) { x->pNodeInfo[0].nodeID; x->pNodeInfo[0].flags; };
    } else return false;
}
static constexpr bool kNodeIdsOk = NodeIdsSupported<RpClump>();

// every live ped (pool), or just the player if the pool API is not available in this SDK
template <class PL> inline constexpr bool kHasPedPool = requires { PL::ms_pPedPool->m_nSize; PL::ms_pPedPool->GetAt(0); };
template <class PL> static bool EnumPedsImpl(std::vector<CPed*>& out) {
    if constexpr (kHasPedPool<PL>) {
        auto* pool = PL::ms_pPedPool;
        if (!pool) return false;
        int n = (int)pool->m_nSize;
        for (int i = 0; i < n; i++) { CPed* p = pool->GetAt(i); if (p) out.push_back(p); }
        return true;
    } else return false;
}
#if RD_POOLS
static bool EnumPeds(std::vector<CPed*>& out) { return EnumPedsImpl<CPools>(out); }
static constexpr bool kPoolOk = kHasPedPool<CPools>;
#else
static bool EnumPeds(std::vector<CPed*>&) { return false; }
static constexpr bool kPoolOk = false;
#endif

#if RD_WORLD
template <class W> inline constexpr bool kHasLOS = requires(const CVector& a, CColPoint& cp, CEntity*& e) {
    W::ProcessLineOfSight(a, a, cp, e, true, true, false, true, true, true, false, true); };
template <class W>
static bool LosImpl(const CVector& a, const CVector& b, CVector& hit, CVector& nrm, CEntity* ignore, bool veh) {
    if constexpr (kHasLOS<W>) {
        CColPoint cp; CEntity* e = nullptr;
        if constexpr (requires { W::pIgnoreEntity; }) W::pIgnoreEntity = ignore;
        // seeThrough / shootThrough checks OFF: glass, fences and thin 'shoot-through' walls are solid for a ragdoll (they used to be skipped,
        // so ragdolls fell through glass roofs and walked through fences)
        bool r = W::ProcessLineOfSight(a, b, cp, e, true, veh, false, true, false, false, false, false);
        if constexpr (requires { W::pIgnoreEntity; }) W::pIgnoreEntity = nullptr;
        if (!r) return false;
        hit = CVector(cp.m_vecPoint.x, cp.m_vecPoint.y, cp.m_vecPoint.z);
        nrm = CVector(cp.m_vecNormal.x, cp.m_vecNormal.y, cp.m_vecNormal.z);
        return true;
    } else return false;
}
static bool Los(const CVector& a, const CVector& b, CVector& hit, CVector& nrm, CEntity* ig) { return LosImpl<CWorld>(a, b, hit, nrm, ig, false); }
static constexpr bool kLosOk = kHasLOS<CWorld>;
#else
static bool Los(const CVector&, const CVector&, CVector&, CVector&, CEntity*) { return false; }
static constexpr bool kLosOk = false;
#endif

static bool GameIsForeground() {
    DWORD pid = 0;
    GetWindowThreadProcessId(GetForegroundWindow(), &pid);
    return pid == GetCurrentProcessId();
}
static bool Key(long vk) { return (GetAsyncKeyState((int)vk) & 0x8000) != 0; }

// ===================== small math =====================
static jp::Vec3 ToJ(const CVector& v) { return jp::Vec3(v.x, v.y, v.z); }
static CVector ToC(const jp::Vec3& v) { return CVector(v.GetX(), v.GetY(), v.GetZ()); }
static bool Finite(const jp::Vec3& v) { return std::isfinite(v.GetX()) && std::isfinite(v.GetY()) && std::isfinite(v.GetZ()); }
static float DistToSegment(const jp::Vec3& p, const jp::Vec3& a, const jp::Vec3& b) {
    jp::Vec3 ab = b - a;
    float l2 = ab.LengthSq();
    float t = l2 > 1e-8f ? (p - a).Dot(ab) / l2 : 0.0f;
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    return (p - (a + ab * t)).Length();
}
// shortest distance between two segments (finds body parts that already overlap when the ragdoll starts)
static float SegSegDist(const jp::Vec3& p1, const jp::Vec3& q1, const jp::Vec3& p2, const jp::Vec3& q2) {
    jp::Vec3 d1 = q1 - p1, d2 = q2 - p2, r = p1 - p2;
    float a = d1.Dot(d1), e = d2.Dot(d2), f = d2.Dot(r), sp, tp;
    const float eps = 1e-6f;
    if (a <= eps && e <= eps) return r.Length();
    if (a <= eps) { sp = 0.0f; tp = std::clamp(f / e, 0.0f, 1.0f); }
    else {
        float c = d1.Dot(r);
        if (e <= eps) { tp = 0.0f; sp = std::clamp(-c / a, 0.0f, 1.0f); }
        else {
            float b = d1.Dot(d2), den = a * e - b * b;
            sp = den > eps ? std::clamp((b * f - c * e) / den, 0.0f, 1.0f) : 0.0f;
            tp = (b * sp + f) / e;
            if (tp < 0.0f) { tp = 0.0f; sp = std::clamp(-c / a, 0.0f, 1.0f); }
            else if (tp > 1.0f) { tp = 1.0f; sp = std::clamp((b - c) / a, 0.0f, 1.0f); }
        }
    }
    return ((p1 + d1 * sp) - (p2 + d2 * tp)).Length();
}
static jp::Vec3 XfPoint(const jp::Mat44& m, const jp::Vec3& v) { return m.GetTranslation() + m.Multiply3x3(v); }
// rotation whose Y axis points along 'y' (Jolt capsules are built along Y)
static jp::Quat QuatFromYAxis(jp::Vec3 y) {
    y = y.Normalized();
    jp::Vec3 ref = std::fabs(y.GetZ()) < 0.9f ? jp::Vec3(0, 0, 1) : jp::Vec3(1, 0, 0);
    jp::Vec3 x = y.Cross(ref).Normalized();
    jp::Vec3 z = x.Cross(y);
    jp::Mat44 m(jp::Vec4(x, 0.0f), jp::Vec4(y, 0.0f), jp::Vec4(z, 0.0f), jp::Vec4(0, 0, 0, 1));
    return m.GetQuaternion();
}

// ===================== helpers added in v2 (all feature-detected: a missing SDK piece turns that feature off) =====================
template <class P> static void SetPedHeading(P* p, float h) {
    if constexpr (requires { p->SetHeading(h); }) p->SetHeading(h);      // CPlaceable::SetHeading turns the matrix
    FaceHeading(p, h);                                                   // and tell the AI the same heading
}
// A ped that has not been drawn yet (behind the camera, far away) can have skeleton matrices that were never filled in. Ask the game to
// build them, if this SDK has the call.
template <class P> static void RefreshPedSkeleton(P* p) {
    if constexpr (requires { p->UpdateRpHAnim(); }) p->UpdateRpHAnim();
}
static jp::Quat OrthoQuat(const jp::Mat44& m) {
    jp::Vec3 x = m.GetAxisX(), y = m.GetAxisY();
    if (x.Length() < 1e-4f || y.Length() < 1e-4f) return jp::Quat::sIdentity();
    x = x.Normalized();
    jp::Vec3 z = x.Cross(y);
    if (z.Length() < 1e-4f) return jp::Quat::sIdentity();
    z = z.Normalized();
    y = z.Cross(x);
    return jp::Mat44(jp::Vec4(x, 0.0f), jp::Vec4(y, 0.0f), jp::Vec4(z, 0.0f), jp::Vec4(0, 0, 0, 1)).GetQuaternion();
}

#if RD_WORLD
// line of sight that also sees vehicles (used to find out whether a ragdoll lies under a car)
static bool LosAll(const CVector& a, const CVector& b, CVector& hit, CVector& nrm, CEntity* ig) { return LosImpl<CWorld>(a, b, hit, nrm, ig, true); }
#else
static bool LosAll(const CVector&, const CVector&, CVector&, CVector&, CEntity*) { return false; }
#endif

// ---- vehicles: position, velocity and bounding box of every vehicle near the player ----
struct VehInfo { const void* key = nullptr; jp::Mat44 m = jp::Mat44::sIdentity(); jp::Vec3 vel = jp::Vec3::sZero(), ctr = jp::Vec3::sZero(), half = jp::Vec3::sZero(); };
template <class PL> inline constexpr bool kHasVehPool = requires { PL::ms_pVehiclePool->m_nSize; PL::ms_pVehiclePool->GetAt(0); };
template <class V> inline constexpr bool kHasBBox = requires(V* v) { v->GetColModel()->m_boundBox.m_vecMin.x; v->GetColModel()->m_boundBox.m_vecMax.x; };
template <class PL, class V> static void GatherVehImpl(const CVector& center, float range, std::vector<VehInfo>& out) {
    if constexpr (kHasVehPool<PL> && kHasPedMatrix<V> && kHasBBox<V>) {
        auto* pool = PL::ms_pVehiclePool;
        if (!pool) return;
        int n = (int)pool->m_nSize;
        for (int i = 0; i < n; i++) {
            V* v = pool->GetAt(i);
            if (!v) continue;
            jp::Mat44 m;
            if (!PedMatrix(v, m)) continue;
            jp::Vec3 t = m.GetTranslation();
            float dx = t.GetX() - center.x, dy = t.GetY() - center.y;
            if (dx * dx + dy * dy > range * range) continue;
            auto* cm = v->GetColModel();
            if (!cm) continue;
            auto& bb = cm->m_boundBox;
            jp::Vec3 mn(bb.m_vecMin.x, bb.m_vecMin.y, bb.m_vecMin.z), mx(bb.m_vecMax.x, bb.m_vecMax.y, bb.m_vecMax.z);
            VehInfo vi;
            vi.key = v; vi.m = m;
            vi.ctr = (mn + mx) * 0.5f;
            vi.half = (mx - mn) * 0.5f;
            if (!Finite(vi.half) || !Finite(vi.ctr)) continue;
            if (vi.half.GetX() > 15.0f || vi.half.GetY() > 15.0f || vi.half.GetZ() > 15.0f) continue;
            vi.half = jp::Vec3(std::max(vi.half.GetX(), 0.15f), std::max(vi.half.GetY(), 0.15f), std::max(vi.half.GetZ(), 0.15f));
            CVector sp = PedVel(v);
            vi.vel = jp::Vec3(sp.x, sp.y, sp.z) * cfg.velUnits;
            out.push_back(vi);
        }
    }
}
#if RD_POOLS && RD_HAS_VEH
static void GatherVehicles(const CVector& c, float range, std::vector<VehInfo>& out) { GatherVehImpl<CPools, CVehicle>(c, range, out); }
static constexpr bool kVehOk = kHasVehPool<CPools> && kHasPedMatrix<CVehicle> && kHasBBox<CVehicle>;
#else
static void GatherVehicles(const CVector&, float, std::vector<VehInfo>&) {}
static constexpr bool kVehOk = false;
#endif

// ---- animation access: the get-up animation and the animation-based ragdoll trigger. ----
// Every SDK call is feature-detected: a function the Plugin-SDK does not have switches that feature off, it never breaks the build.
#if RD_HAS_ANIMMGR
using RdAssoc = CAnimBlendAssociation;
// GTA's animation key (CAnimBlendHierarchy::m_hashKey): JAMCRC (CRC-32 without the final inversion) of the UPPER-CASE name. Animations
// from custom .ifp files get their key the same way, so a name works for vanilla and custom animations alike.
static uint32_t RdAnimKey(const char* s) {
    uint32_t k = 0xFFFFFFFFu;
    for (; *s; ++s) {
        unsigned char c = (unsigned char)*s;
        if (c >= 'a' && c <= 'z') c = (unsigned char)(c - 32);
        k ^= c;
        for (int i = 0; i < 8; i++) k = (k >> 1) ^ (0xEDB88320u & (0u - (k & 1u)));
    }
    return k;
}
template <class A> static float AssocBlend(A* a)  { if constexpr (requires { a->m_fBlendAmount; }) return (float)a->m_fBlendAmount; else return 1.0f; }
template <class A> static void  AssocSetBlend(A* a, float v) { if constexpr (requires { a->m_fBlendAmount = v; }) a->m_fBlendAmount = v; }
template <class A> static float AssocDelta(A* a)  { if constexpr (requires { a->m_fBlendDelta; }) return (float)a->m_fBlendDelta; else return 0.0f; }
template <class A> static void  AssocSetDelta(A* a, float v) { if constexpr (requires { a->m_fBlendDelta = v; }) a->m_fBlendDelta = v; }
template <class A> static float AssocTime(A* a)   { if constexpr (requires { a->m_fCurrentTime; }) return (float)a->m_fCurrentTime; else return -1.0f; }
template <class A> static float AssocTotal(A* a)  { if constexpr (requires { a->m_pHierarchy->m_fTotalTime; }) return a->m_pHierarchy ? (float)a->m_pHierarchy->m_fTotalTime : 0.0f; else return 0.0f; }
template <class A> static int   AssocFlags(A* a)  { if constexpr (requires { a->m_nFlags; }) return (int)a->m_nFlags; else return 0; }
// number of bone tracks of the animation: a full-body animation (idle, walk, run, get-up) has ~30, a facial / blink / talk / head animation only
// a few. -1 = unknown in this SDK.
template <class A> static int AssocSeqCount(A* a) {
    if constexpr (requires { a->m_pHierarchy->m_nSeqCount; }) return a->m_pHierarchy ? (int)a->m_pHierarchy->m_nSeqCount : -1;
    else if constexpr (requires { a->m_pHierarchy->m_nSequences; }) return a->m_pHierarchy ? (int)a->m_pHierarchy->m_nSequences : -1;
    else if constexpr (requires { a->m_pHierarchy->m_nNumSequences; }) return a->m_pHierarchy ? (int)a->m_pHierarchy->m_nNumSequences : -1;
    else return -1;
}
template <class A> static bool  AssocHasKey(A* a, uint32_t key) { if constexpr (requires { a->m_pHierarchy->m_hashKey; }) return a->m_pHierarchy && (uint32_t)a->m_pHierarchy->m_hashKey == key; else return false; }

// the association (a playing instance) of the animation called `name` on this clump, or null
template <class C, class A = RdAssoc> static A* FindAssocT(C* clump, const char* name) {
    if constexpr (requires { RpAnimBlendClumpGetFirstAssociation(clump); RpAnimBlendGetNextAssociation((A*)nullptr); }) {
        uint32_t key = RdAnimKey(name);
        for (auto* a = RpAnimBlendClumpGetFirstAssociation(clump); a; a = RpAnimBlendGetNextAssociation(a))
            if (AssocHasKey(a, key)) return a;
    }
    if constexpr (requires { RpAnimBlendClumpGetAssociation(clump, name); }) {
        return RpAnimBlendClumpGetAssociation(clump, name);
    }
    return nullptr;
}
static RdAssoc* FindAssoc(void* clump, const char* name) { return clump && name && *name ? FindAssocT((RpClump*)clump, name) : nullptr; }
template <class C, class A> constexpr bool AnimLookupT() {
    return requires(C* c, const char* n) { RpAnimBlendClumpGetAssociation(c, n); } ||
           requires(C* c, A* a) { RpAnimBlendClumpGetFirstAssociation(c); RpAnimBlendGetNextAssociation(a); };
}
static constexpr bool kAnimLookup = AnimLookupT<RpClump, RdAssoc>();

// ---- v2.9 RECOVERY: animation helpers ----
// The ped's own AI keeps asking for its idle / walk / run animation, and every such request fades the get-up animation out. While the get-up plays the other
// FULL-BODY animations are held back (their blend is capped, never forced to a state the game would not produce itself) and any fade-out of the get-up is cancelled.
// Animations with only a few bone tracks (facial: blink / talk / brows, the jaw) or partial ones are NOT body animations and are never touched here:
// the game adds up the bone rotations of every animation playing on a bone and normalises the sum, so a facial clip whose weight is forced around leaves the jaw
// driven by whatever is left.
template <class C, class A> static void RecHoldOthers(C* clump, A* keep, float keepBlend) {
    if constexpr (requires { RpAnimBlendClumpGetFirstAssociation(clump); RpAnimBlendGetNextAssociation(keep); }) {
        const float cap = std::max(0.0f, 1.0f - keepBlend);
        for (auto* a = RpAnimBlendClumpGetFirstAssociation(clump); a; a = RpAnimBlendGetNextAssociation(a)) {
            if (a == keep) continue;
            if (AssocFlags(a) & 0x10) continue;                          // partial animations (arms, head, weapon)
            const int sc = AssocSeqCount(a);
            static int s_diag = 0;
            if (s_diag < 24) { s_diag++; Logv("recovery: animation on the ped: %d bone tracks (-1 = unknown in this SDK), flags 0x%x, blend %.2f -> %s", sc, AssocFlags(a), AssocBlend(a), (sc >= 0 && sc < 14) ? "left alone (facial / small)" : "held back while the get-up plays"); }
            if (sc >= 0 && sc < 14) continue;                            // facial / small: never touched
            if (AssocBlend(a) > cap) AssocSetBlend(a, cap);
            if (AssocDelta(a) > -8.0f) AssocSetDelta(a, -8.0f);
        }
    }
}
// While the ped is a ragdoll its hierarchy is locked, so facial / blink / talk animations are started again and again but never finish: they pile up on the same bones.
// Only one instance of each small animation may stay; the others fade out GENTLY (a negative blend delta, the game removes them when they reach zero) - their
// blend amount is not rewritten.
template <class A> static uintptr_t AssocIdentity(A* a) {
    if constexpr (requires { a->m_pHierarchy; }) return (uintptr_t)a->m_pHierarchy;
    else return (uintptr_t)a;
}
template <class C, class A> static int RecThinStacked(C* clump, A* keep) {
    int faded = 0;
    if constexpr (requires { RpAnimBlendClumpGetFirstAssociation(clump); RpAnimBlendGetNextAssociation(keep); }) {
        std::vector<uintptr_t> seen;
        for (auto* a = RpAnimBlendClumpGetFirstAssociation(clump); a; a = RpAnimBlendGetNextAssociation(a)) {
            if (a == keep) continue;
            const int sc = AssocSeqCount(a);
            if (!((AssocFlags(a) & 0x10) || (sc >= 0 && sc < 14))) continue;
            const uintptr_t id = AssocIdentity(a);
            bool dup = false;
            for (uintptr_t q : seen) if (q == id) { dup = true; break; }
            if (dup) { if (AssocDelta(a) > -3.0f) AssocSetDelta(a, -3.0f); faded++; }
            else { seen.push_back(id); if (AssocBlend(a) > 1.0f) AssocSetBlend(a, 1.0f); }
        }
    }
    return faded;
}
static void RecKeepGetUp(RdAssoc* g) {                                   // cancel any fade-out of the get-up animation
    if (AssocDelta(g) < 0.0f) AssocSetDelta(g, 0.0f);
    if (AssocBlend(g) < 1.0f && AssocDelta(g) <= 0.0f) AssocSetDelta(g, 8.0f);
}

#if defined(RD_ANIM_GROUP) && defined(RD_ANIM_GETUP_BACK) && defined(RD_ANIM_GETUP_FRONT)
struct AnyInt { int v; template <class T> requires (std::is_integral_v<T> || std::is_enum_v<T>) operator T() const { return static_cast<T>(v); } };
template <class M> static bool BlendAnimById(void* clump, bool faceUp) {
    if constexpr (requires { M::BlendAnimation((RpClump*)clump, AnyInt{ 0 }, AnyInt{ 0 }, 4.0f); }) {
        M::BlendAnimation((RpClump*)clump, AnyInt{ (int)(RD_ANIM_GROUP) }, AnyInt{ (int)(faceUp ? (RD_ANIM_GETUP_BACK) : (RD_ANIM_GETUP_FRONT)) }, 4.0f);
        return true;
    } else return false;
}
#endif
// by name: block "ped", animation "getup" (lying on the back) or "getup_front" (lying on the belly). The flags are started | translate Y |
// translate X, so the root movement of the animation moves the ped instead of leaving it behind (no snap when the animation ends).
template <class M> static bool BlendAnimByName(void* clump, bool faceUp) {
    if constexpr (requires { M::GetAnimationBlock("ped"); }) {
        auto* blk = M::GetAnimationBlock(cfg.getUpBlock.c_str());
        if (!blk) return false;
        if constexpr (requires { M::GetAnimation("getup", blk); }) {
            auto* hier = M::GetAnimation(faceUp ? cfg.getUpNameUp.c_str() : cfg.getUpNameDown.c_str(), blk);
            if (!hier) return false;
            if constexpr (requires { M::BlendAnimation((RpClump*)clump, hier, 1, 8.0f); }) {
                M::BlendAnimation((RpClump*)clump, hier, 0x1 | 0x40 | 0x80, 8.0f);
                return true;
            }
        }
    }
    return false;
}
static bool StartGetUpAnim(void* clump, bool faceUp) {
#if RD_GETUP_ANIM
    if (!clump) return false;
#if defined(RD_ANIM_GROUP) && defined(RD_ANIM_GETUP_BACK) && defined(RD_ANIM_GETUP_FRONT)
    if (BlendAnimById<CAnimManager>(clump, faceUp)) return true;
#endif
    return BlendAnimByName<CAnimManager>(clump, faceUp);
#else
    (void)clump; (void)faceUp; return false;
#endif
}
#else
static bool StartGetUpAnim(void*, bool) { return false; }
#endif


// ===================== skeleton description =====================
enum { P_PELVIS, P_CHEST, P_HEAD, P_UARM_L, P_FARM_L, P_UARM_R, P_FARM_R, P_THIGH_L, P_CALF_L, P_THIGH_R, P_CALF_R, P_FOOT_L, P_FOOT_R, P_COUNT };
// cone = swing about the lateral axis (flexion/extension), plane = swing about the forward axis (side-to-side), twist = about the bone.
// hingeDir != 0 makes the joint a one-way hinge (elbow / knee): +1 bends toward the ped's front (elbow), -1 toward the back (knee);
// flexLo..flexHi is the allowed bend in radians measured from a straight limb.
struct PartDef { const char* name; int parent; int tagA, tagB; float radius, mass, cone, plane, twistLo, twistHi; int hingeDir; float flexLo, flexHi; };
// SA bone tags: 2 pelvis, 3 spine, 5 neck, 8 head, 22/23/24 R arm, 32/33/34 L arm, 41/42/43/44 L leg (44 = toe), 51/52/53/54 R leg (54 = toe)
static const PartDef kParts[P_COUNT] = {
    // The torso capsules are thicker than before (the skin is ~0.4 m wide / 0.25 m deep, the old 0.14 / 0.15 let hands and forearms sink
    // into the chest). The shoulder 'plane' limit is smaller because the swing cone is now centred outward (see the joint set-up):
    // together they give a shoulder that can go up and out almost freely but cannot swing through the ribcage.
    { "pelvis",  -1,        2,  3, 0.15f, 12.0f, 0.00f, 0.00f,  0.00f, 0.00f,  0,  0.00f, 0.0f },
    { "chest",   P_PELVIS,  3,  5, 0.17f, 22.0f, 0.35f, 0.35f, -0.30f, 0.30f,  0,  0.00f, 0.0f },
    { "head",    P_CHEST,   5,  8, 0.11f,  5.0f, 0.70f, 0.50f, -0.70f, 0.70f,  0,  0.00f, 0.0f },
    { "uarm_l",  P_CHEST,  32, 33, 0.06f,  2.5f, 1.70f, 1.25f, -0.45f, 0.45f,  0,  0.00f, 0.0f },
    { "farm_l",  P_UARM_L, 33, 34, 0.058f, 1.8f, 0.00f, 0.00f,  0.00f, 0.00f, +1, -0.08f, 2.35f },
    { "uarm_r",  P_CHEST,  22, 23, 0.06f,  2.5f, 1.70f, 1.25f, -0.45f, 0.45f,  0,  0.00f, 0.0f },
    { "farm_r",  P_UARM_R, 23, 24, 0.058f, 1.8f, 0.00f, 0.00f,  0.00f, 0.00f, +1, -0.08f, 2.35f },
    { "thigh_l", P_PELVIS, 41, 42, 0.09f,  9.0f, 1.20f, 0.55f, -0.35f, 0.35f,  0,  0.00f, 0.0f },
    { "calf_l",  P_THIGH_L,42, 43, 0.07f,  5.0f, 0.00f, 0.00f,  0.00f, 0.00f, -1, -0.08f, 2.4f },
    { "thigh_r", P_PELVIS, 51, 52, 0.09f,  9.0f, 1.20f, 0.55f, -0.35f, 0.35f,  0,  0.00f, 0.0f },
    { "calf_r",  P_THIGH_R,52, 53, 0.07f,  5.0f, 0.00f, 0.00f,  0.00f, 0.00f, -1, -0.08f, 2.4f },
    // feet: ankle -> toe. Without them the shoe had no collision at all (the calf capsule ends at the ankle), so a foot that touched a wall
    // or the floor was only stopped by the leg capsule behind it and the skin went straight through.
    { "foot_l",  P_CALF_L, 43, 44, 0.055f, 1.0f, 0.55f, 0.55f, -0.30f, 0.30f,  0,  0.00f, 0.0f },
    { "foot_r",  P_CALF_R, 53, 54, 0.055f, 1.0f, 0.55f, 0.55f, -0.30f, 0.30f,  0,  0.00f, 0.0f },
};
// how much of a push each part receives (limbs lag behind the torso, so a pushed ragdoll flops instead of flying as one rigid statue)
static const float kLagLin[P_COUNT] = { 1.00f, 1.00f, 0.96f, 0.90f, 0.84f, 0.90f, 0.84f, 0.96f, 0.90f, 0.96f, 0.90f, 0.88f, 0.88f };
// angular velocity (relative to the torso pitch) given to each part when a fast push starts: the torso tips over, the legs trail
static const float kPitch[P_COUNT]  = { 0.40f, 1.00f, 1.20f, 0.80f, 0.80f, 0.80f, 0.80f, -0.50f, -0.60f, -0.50f, -0.60f, -0.60f, -0.60f };
static const int kTags[] = { 2, 3, 5, 8, 22, 23, 24, 32, 33, 34, 41, 42, 43, 44, 51, 52, 53, 54 };
static const int kNumTags = sizeof(kTags) / sizeof(kTags[0]);
static_assert(kNumTags <= 24, "CVector P[24] in StartRagdoll is too small");
// capsule radius used for the bodies and for ground contact (the skinned mesh is thicker than the bone capsule: hands, shoes and the
// forearms visibly sank into the floor / walls with the bare bone radius)
static float PartRad(int p) { return kParts[p].radius * cfg.radiusScale + cfg.skinMargin; }
// which ragdoll part moves the skeleton node with this bone tag (-1 = not decided by tag, use the geometry). Tags are the same in every
// ped skeleton, so CJ and pedestrians are handled identically and no node can be hung on the wrong limb by a pose that overlaps.
static int PartForNodeId(int id) {
    switch (id) {
        case 0: case 1: case 2: return P_PELVIS;
        case 3: case 4: case 21: case 31: case 301: case 302: return P_CHEST;
        case 5: case 6: case 7: case 8: return P_HEAD;
        case 22: return P_UARM_R;  case 23: case 24: case 25: case 26: return P_FARM_R;
        case 32: return P_UARM_L;  case 33: case 34: case 35: case 36: return P_FARM_L;
        case 41: return P_THIGH_L; case 42: return P_CALF_L; case 43: case 44: return P_FOOT_L;
        case 51: return P_THIGH_R; case 52: return P_CALF_R; case 53: case 54: return P_FOOT_R;
        default: return -1;
    }
}
static int ParentIdOf(int id) {
    switch (id) {
        case 0: return -1; case 1: return 0; case 2: return 1; case 3: return 2; case 4: return 3; case 5: return 4;
        case 6: case 7: return 8; case 8: return 5;
        case 21: case 31: return 4; case 22: return 21; case 23: return 22; case 24: return 23; case 25: return 24; case 26: return 25;
        case 32: return 31; case 33: return 32; case 34: return 33; case 35: return 34; case 36: return 35;
        case 41: case 51: return 2; case 42: return 41; case 43: return 42; case 44: return 43; case 52: return 51; case 53: return 52; case 54: return 53;
        case 301: case 302: return 4; default: return 2;
    }
}
static bool IsFaceNodeId(int id) { return id == 6 || id == 7 || id == 8; }       // HEAD2 / HEAD1: the jaw / brow bones the facial animation moves
// graph distance between two body parts in the joint tree
static int TreeDist(int a, int b) {
    for (int x = a, da = 0; x >= 0; x = kParts[x].parent, da++)
        for (int y = b, db = 0; y >= 0; y = kParts[y].parent, db++)
            if (x == y) return da + db;
    return 99;
}

// ===================== Jolt world =====================
namespace Layers { static constexpr jp::ObjectLayer NON_MOVING = 0; static constexpr jp::ObjectLayer MOVING = 1; static constexpr jp::uint NUM_LAYERS = 2; }
namespace BPLayers { static constexpr jp::BroadPhaseLayer NON_MOVING(0); static constexpr jp::BroadPhaseLayer MOVING(1); static constexpr jp::uint NUM_LAYERS(2); }

// Ragdoll bodies, proxy bodies (vehicles / peds) and the terrain mesh all live in two layers.
// MOVING collides with everything (so ragdolls hit each other and the kinematic proxies); the terrain only needs MOVING.
class ObjectLayerPairFilterImpl : public jp::ObjectLayerPairFilter {
public:
    virtual bool ShouldCollide(jp::ObjectLayer a, jp::ObjectLayer b) const override {
        if (a == Layers::NON_MOVING && b == Layers::NON_MOVING) return false;
        return true;
    }
};
// Per-ragdoll body filter. Each ragdoll owns one. Two parts of the SAME ragdoll collide unless their pair is in noCollide:
//   * parts that share a joint never collide (they overlap at the joint by design);
//   * a pair whose capsules already overlap in the starting pose is switched off only until the two have moved apart (PostStep
//     re-enables it). Before, every grandparent pair (forearm/chest, calf/pelvis, thigh/chest) was disabled for good, which is exactly why
//     hands went through the chest and legs folded into the torso.
// Different ragdolls / proxies always collide unless CollideRagdolls is off. GroupID = the ragdoll, SubGroupID = the body part.
class RagGroupFilter final : public jp::GroupFilter {
public:
    uint16_t noCollide[P_COUNT] = {};         // bit j of noCollide[i] set = parts i and j do not collide right now
    virtual bool CanCollide(const jp::CollisionGroup& a, const jp::CollisionGroup& b) const override {
        if (a.GetGroupID() != b.GetGroupID()) {
            if (!cfg.collideRagdolls && a.GetGroupID() < 0x80000000u && b.GetGroupID() < 0x80000000u) return false;
            return true;
        }
        if (!cfg.collideSelf) return false;
        int i = (int)a.GetSubGroupID(), j = (int)b.GetSubGroupID();
        if (i < 0 || j < 0 || i >= P_COUNT || j >= P_COUNT) return true;
        return ((noCollide[i] >> j) & 1u) == 0u;
    }
};
static uint32_t g_nextGroup = 0;
class BPLayerInterfaceImpl final : public jp::BroadPhaseLayerInterface {
public:
    BPLayerInterfaceImpl() { mMap[Layers::NON_MOVING] = BPLayers::NON_MOVING; mMap[Layers::MOVING] = BPLayers::MOVING; }
    virtual jp::uint GetNumBroadPhaseLayers() const override { return BPLayers::NUM_LAYERS; }
    virtual jp::BroadPhaseLayer GetBroadPhaseLayer(jp::ObjectLayer l) const override { return mMap[l]; }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
    virtual const char* GetBroadPhaseLayerName(jp::BroadPhaseLayer l) const override { return l == BPLayers::NON_MOVING ? "NON_MOVING" : "MOVING"; }
#endif
private:
    jp::BroadPhaseLayer mMap[Layers::NUM_LAYERS];
};
class ObjectVsBroadPhaseLayerFilterImpl : public jp::ObjectVsBroadPhaseLayerFilter {
public:
    virtual bool ShouldCollide(jp::ObjectLayer l1, jp::BroadPhaseLayer l2) const override {
        if (l1 == Layers::NON_MOVING) return l2 == BPLayers::MOVING;
        return true;
    }
};

// ---- contact events: every NEW contact of a ragdoll body with a proxy (ped / vehicle), another ragdoll or the map is queued and handled
// right after the physics step (HandleImpacts). Body user data: 0 = map (ground / walls), else pointer | kind (1 ped, 2 vehicle, 3 ragdoll body).
struct Rag;
static bool RagIsAttached(const Rag* r);       // defined after struct Rag
struct ImpactEvent { Rag* rag; jp::BodyID id; int kind; void* other; float speed; jp::Vec3 normal, point; };
static std::vector<ImpactEvent> g_impacts;
class RagContactListener final : public jp::ContactListener {
public:
    // v2.9: a ragdoll that hangs from an attachment (held by / mounted on something) must not be shoved by the ped that carries it
    virtual jp::ValidateResult OnContactValidate(const jp::Body& a, const jp::Body& b, jp::RVec3Arg, const jp::CollideShapeResult&) override {
        const uint64_t ua = a.GetUserData(), ub = b.GetUserData();
        if ((ua & 3u) == 3u && (ub & 3u) == 1u) { const Rag* r = (const Rag*)(uintptr_t)(ua & ~(uint64_t)3u); if (RagIsAttached(r)) return jp::ValidateResult::RejectAllContactsForThisBodyPair; }
        if ((ub & 3u) == 3u && (ua & 3u) == 1u) { const Rag* r = (const Rag*)(uintptr_t)(ub & ~(uint64_t)3u); if (RagIsAttached(r)) return jp::ValidateResult::RejectAllContactsForThisBodyPair; }
        return jp::ValidateResult::AcceptAllContactsForThisBodyPair;
    }
    virtual void OnContactAdded(const jp::Body& a, const jp::Body& b, const jp::ContactManifold& m, jp::ContactSettings&) override {
        Add(a, b, m, false); Add(b, a, m, true);
    }
private:
    static void Add(const jp::Body& me, const jp::Body& other, const jp::ContactManifold& m, bool flip) {
        uint64_t ud = me.GetUserData();
        if ((ud & 3u) != 3u || g_impacts.size() > 256) return;
        jp::Vec3 n = flip ? -m.mWorldSpaceNormal : m.mWorldSpaceNormal;                 // from this body toward the other one
        jp::Vec3 pt(m.GetWorldSpaceContactPointOn1(0));
        float sp = (me.GetPointVelocity(jp::RVec3(pt)) - other.GetPointVelocity(jp::RVec3(pt))).Dot(n);
        if (!(sp > 0.5f)) return;
        uint64_t o = other.GetUserData();
        ImpactEvent ev; ev.rag = (Rag*)(uintptr_t)(ud & ~(uint64_t)3u); ev.id = me.GetID(); ev.kind = (int)(o & 3u);
        ev.other = (void*)(uintptr_t)(o & ~(uint64_t)3u); ev.speed = sp; ev.normal = n; ev.point = pt;
        g_impacts.push_back(ev);
    }
};
static RagContactListener g_contactListener;

static void TraceImpl(const char* fmt, ...) {
    va_list ap; va_start(ap, fmt);
    char buf[512]; vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    Log("[Jolt] %s", buf);
}
#ifdef JPH_ENABLE_ASSERTS
static bool AssertFailedImpl(const char* expr, const char* msg, const char* file, jp::uint line) {
    Log("[Jolt assert] %s:%u %s %s", file, line, expr, msg ? msg : "");
    return true;
}
#endif

static BPLayerInterfaceImpl g_bpInterface;
static ObjectVsBroadPhaseLayerFilterImpl g_objVsBp;
static ObjectLayerPairFilterImpl g_objPair;
static jp::TempAllocatorImpl* g_temp = nullptr;
static jp::JobSystemThreadPool* g_jobs = nullptr;
static jp::PhysicsSystem* g_phys = nullptr;
static bool g_failed = false;
static float g_accum = 0.0f;
static double g_gameTime = 0.0;                                           // v2.9: accumulated game seconds (slow motion included), used to time the kinematic proxy samples
static float g_stepH = 1.0f / 60.0f;                            // length of the physics step that was used this frame (render interpolation)
static float g_frameDt = 0.016f;                                          // seconds of the current frame (set in Process)

// Can this velocity (m/s) come from a ped moving under its own AI / animation (walking, running, sprinting)? Such movement is
// horizontal, along the way the ped faces, and below running speed. Anything else - sideways, backwards fast, very fast, flung upwards -
// is a push from outside. false = "looks like the ped's own movement".
static bool UnnaturalMotion(const jp::Vec3& vm, const jp::Vec3& fwd) {
    float sh = std::sqrt(vm.GetX() * vm.GetX() + vm.GetY() * vm.GetY());
    float fl = std::sqrt(fwd.GetX() * fwd.GetX() + fwd.GetY() * fwd.GetY());
    if (sh >= 9.5f || vm.GetZ() >= 7.5f) return true;
    if (fl < 1e-3f) return true;                                            // cannot judge: treat as a push (the old behaviour)
    float fx = fwd.GetX() / fl, fy = fwd.GetY() / fl;
    float along = vm.GetX() * fx + vm.GetY() * fy;
    float perp = std::fabs(vm.GetX() * fy - vm.GetY() * fx);
    return (sh >= 4.0f && perp >= 3.0f) || along <= -3.5f;
}

static bool InitJolt() {
    if (g_phys) return true;
    if (g_failed) return false;
    jp::RegisterDefaultAllocator();
    jp::Trace = TraceImpl;
#ifdef JPH_ENABLE_ASSERTS
    jp::AssertFailed = AssertFailedImpl;
#endif
    jp::Factory::sInstance = new jp::Factory();
    jp::RegisterTypes();
    g_temp = new jp::TempAllocatorImpl(16 * 1024 * 1024);
    g_jobs = new jp::JobSystemThreadPool(jp::cMaxPhysicsJobs, jp::cMaxPhysicsBarriers, 0);   // 0 extra threads: everything runs on the game thread
    g_phys = new jp::PhysicsSystem();
    g_phys->Init(2048, 0, 16384, 8192, g_bpInterface, g_objVsBp, g_objPair);
    g_phys->SetGravity(jp::Vec3(0.0f, 0.0f, -cfg.gravity));
    g_phys->SetContactListener(&g_contactListener);
    {   // more solver iterations keep the joints together when a limb is pressed against a wall or the floor (stretched legs / hands)
        jp::PhysicsSettings ps = g_phys->GetPhysicsSettings();
        ps.mNumVelocitySteps = 12;
        ps.mNumPositionSteps = 4;
        ps.mPenetrationSlop = 0.01f;
        g_phys->SetPhysicsSettings(ps);
    }
    Log("Jolt initialised.");
    return true;
}

// ===================== ragdoll instances =====================
// ---- active ragdoll plan (v2.7): computed once per frame (PlanActive), applied every physics step (ApplyActiveGoals) ----
// Each body part gets a goal DIRECTION (the way its own capsule axis should point, in the world) and a weight 0..1. A PD controller turns that into
// a torque (clamped, so a hard enough hit always overpowers it). The virtual forces are the 'support' that keeps a balanced ragdoll from sagging.
struct ActPlan {
    bool on = false;
    jp::Vec3 gdir[P_COUNT]; float gw[P_COUNT] = {};
    jp::Vec3 pelvisForce = jp::Vec3::sZero(), chestForce = jp::Vec3::sZero();     // N
};
struct Rag {
    CPed* ped = nullptr;
    void* clump = nullptr;                    // clump when the ragdoll started: if it changes (model swap) we stop
    bool dead = false;
    int phase = 0;                            // 0 = simulating, 1 = cross-fading into the get-up animation
    float age = 0.0f, duration = 5.0f, restTimer = 0.0f, blendT = 0.0f, waitTimer = 0.0f, startSpeed = 0.0f;
    bool savedCollision = true;
    bool savedHierarchyLock = false;
    bool savedVisible = true;

    uint32_t groupId = 0;
    float frontSign = 1.0f;                   // makes cross(shoulder line, spine) point out of the chest
    jp::Ref<RagGroupFilter> filter;           // this ragdoll's self-collision filter (its bodies keep it alive too)
    uint16_t pending[P_COUNT] = {};           // pairs switched off only because they overlapped at the start
    int pairTick = 0;
    jp::Vec3 localA[P_COUNT], localB[P_COUNT];// each body's segment end points in its own space
    jp::Vec3 prevObs = jp::Vec3::sZero();     // last velocity seen on the ped (m/s)
    jp::BodyID walls; bool hasWalls = false;  // thick wall boxes (static)
    jp::BodyID body[P_COUNT];
    jp::Ref<jp::TwoBodyConstraint> joint[P_COUNT];
    bool constraintsAdded = false;
    float mass[P_COUNT] = {};
    jp::Mat44 T0inv[P_COUNT];
    jp::Vec3 segA[P_COUNT], segB[P_COUNT];

    // skeleton snapshot taken when the ragdoll starts
    bool objectSpace = false;                 // are the skeleton matrices relative to the ped's own matrix (true) or world (false)
    CVector pedToPelvis;                      // original GTA entity-origin minus pelvis position
    std::vector<jp::Mat44> W0;                // every skeleton node, in world space, at the moment the ragdoll started
    std::vector<jp::Mat44> lastWorld;         // every skeleton node, in world space, as last written (start of the get-up blend)
    std::vector<int> ctrl;                    // node -> which ragdoll part moves it

    // game <-> ragdoll sync
    CVector lastPos, lastVel;                 // what we last wrote into the ped (to spot scripts changing them)
    float heading = 0.0f;

    // collision mesh
    jp::BodyID terrain; bool hasTerrain = false;
    CVector patchCenter; float patchAge = 999.0f; bool needRebuild = true;
    std::vector<float> grid; int gN = 0; float gX0 = 0, gY0 = 0, gS = 1;
    float baseGroundZ = 0.0f; bool hasBaseGround = false;

    // runtime check: did the game overwrite our bone write?
    bool wroteOnce = false; jp::Vec3 lastNode0;
    int pushes = 0, scriptLogs = 0;           // script pushes seen / logged
    DWORD lastScript = 0;                     // when a script last pushed / moved this ped (ms)
    DWORD scriptTouch = 0;                    // when a script last changed this ped's velocity (processScriptsEvent), 0 = never
    // get-up (phase 1)
    const char* animName = nullptr;           // "getup" / "getup_front" while the get-up animation is being played
    bool animFaceUp = true, animOn = false;
    float getupT = 0.0f, getupMax = 4.0f, getupHeading = 0.0f;
    int animRestarts = 0;
    bool forceEnd = false;
    float deadNoStateT = 0.0f; bool killSent = false, deathLogged = false;      // v2.8 death pipeline
    jp::Mat44 curT[P_COUNT]; bool hasPose = false;
    jp::Mat44 prevT[P_COUNT], drawT[P_COUNT]; bool hasPrev = false;          // v2.8: pose one physics step ago / the interpolated pose that is drawn
    jp::Vec3 relLP = jp::Vec3::sZero(); bool relInit = false;                // v2.8: low-passed (pelvis - centre of mass) offset for the entity anchor
    int euHitPart = -1; jp::Vec3 euHitLocal = jp::Vec3::sZero(), euHitDir = jp::Vec3::sZero(); float euHitAge = 99.0f, euHitSev = 0.0f;   // v2.8 reactions: the last hit (part, point in that part's frame, direction, severity)
    float euCarT = 99.0f; jp::Vec3 euCarDir = jp::Vec3::sZero();                                                                           // v2.8: time to contact with an approaching vehicle / direction towards it
    float armDw[2] = {0, 0}; jp::Vec3 armWprev[2];                           // v2.8: arm angular-velocity history (jerk measurement / soft governor)
    float nearVehSpeed = 0.0f;                                               // v2.8: speed of the fastest vehicle close to this ragdoll (0 = none): finer steps
    float capVehSpeed = 0.0f, vehContactT = 0.0f;                            // v2.8: speed of the vehicle that is TOUCHING it (+ hold time): the bodies may not outrun it
    // bone-id / hierarchy data (hierarchical get-up blend, face bones) and per-ped profile
    std::vector<int> nodeId, nodeParent;
    bool hierOk = false;                      // parent indices verified against the known limb chains
    bool isCJ = false;                        // CJ's skeleton gets the upper-arm profile
    DWORD diagNext = 0; float animCullT = 0.0f;
    jp::Vec3 anchorOnParent[P_COUNT];                                       // child's joint point in the parent's body space
    jp::Vec3 sweepPrev[P_COUNT]; bool sweepValid = false;                // previous body positions for the game-collision sweep
    // impacts / weapons / voices / scripts
    jp::Vec3 scriptVel = jp::Vec3::sZero(); bool scriptPending = false;       // velocity a script set (captured right after the scripts ran)
    DWORD partCd[P_COUNT] = {}; DWORD dmgCd = 0, lastHitMs = 0, voiceCd = 0;
    float prevHealth = -1.0f, airT = 0.0f; bool screamed = false;
    // Face reference (v2.7): nodes 5 / 6 / 7 / 8 (neck, HEAD2, HEAD1, head), each stored RELATIVE TO ITS OWN PARENT node (faceParent[]) in the animated pose the
    // ped had when the ragdoll started. (v2.6 stored them relative to node 4, the upper torso, and rebuilt them from that node: neck, head and jaw were all
    // frozen as one block relative to the chest - the head could not follow the get-up and the jaw / brows were frozen on whatever expression the ped had.)
    int headIdx = -1, faceIdx[4] = { -1, -1, -1, -1 }, faceParent[4] = { -1, -1, -1, -1 }; jp::Mat44 faceLocal[4];
    int partRoot[P_COUNT];                                                      // v2.8: the node that roots each body part's rigid group of bones (get-up blend)
    bool partRootsOk = false;
    unsigned savedPhys = 0; bool physTouched = false;                         // game physics flags changed while the ped stays targetable
    DWORD dbgCd = 0; int govFixes = 0;                                          // joint governor: log rate limit / corrections made
    jp::Vec3 anatRight = jp::Vec3(1, 0, 0);                                    // the body's own right-hand direction (front x up), fixed at the start
    float latSign = 1.0f;                                                      // (right hip - left hip) * latSign = the body's right-hand direction
    // active ragdoll (v2.7)
    ActPlan plan;
    float activeT = 0.0f, suppress = 0.0f, sinceHit = 0.0f, standT = 0.0f, stepT = 0.0f, stepCool = 0.0f, tiltNow = 0.0f, impactAhead = 0.0f, capErr = 0.0f, authNow = 0.0f;
    int stepLeg = -1, stepsDone = 0; jp::Vec3 stepTarget = jp::Vec3::sZero();
    bool ctrlOn = false, recovered = false, standingNow = false, bracing = false, motorsOn = false; DWORD arLogCd = 0;
    // wrist secondary motion: the hand hangs off the forearm like a damped pendulum (visual only: there is no hand body); state is in the forearm's own frame
    jp::Vec3 wristAng[2], wristVel[2], prevFarmW[2]; bool wristInit = false;
    // v2.9 ATTACHED / TURRET: the game positions this ped every frame (CPhysical::m_pAttachedTo: a script attached it to an object, 04F4 turret mode, a held
    // carrier...). The ragdoll hangs from that point on a soft, force-limited tether instead of fighting the game's placement every frame.
    bool attached = false; const void* attachedTo = nullptr; bool anchorInit = false;
    jp::Vec3 anchorPos = jp::Vec3::sZero(), anchorVel = jp::Vec3::sZero();    // where the game put the ped (origin) this frame / its low-passed velocity
    float tetherFade = 0.0f;                                                  // >0 after a release: the tether fades out over cfg.attachRelease seconds
    float releaseGrace = 0.0f;                                                // seconds after a release in which the ragdoll may not end / get up
    int attachFrames = 0; bool scriptColSeen = false;
    // v2.9 anatomical frames of the limbs that are limited by angle (upper arms: chest frame, thighs: pelvis frame), stored in the PARENT body's local space
    jp::Vec3 frmRight[P_COUNT], frmFront[P_COUNT], frmUp[P_COUNT]; bool frmOk = false;
    float govLogCd = 0.0f; int govLimitHits = 0;
    float limIn[P_COUNT] = {}, limOut[P_COUNT] = {}, limFwd[P_COUNT] = {}, limBack[P_COUNT] = {}, limSide[P_COUNT] = {};   // v2.9 anatomical swing ranges of the upper arms / thighs (radians) and which side (+1 = body right)
    std::string animNameStr;                                                  // v2.9 recovery: name of the get-up clip being played (animName points into it)
    int recRepairs = 0, recFallbacks = 0; bool recLogged = false;             // v2.9 recovery diagnostics
    float clavRef[2] = {0, 0}, protRef[2] = {0, 0}; bool rigInit = false;      // v2.9 shoulder rig: arm elevation / reach at the start (the rig adds only what changes after it)
    bool headGone = false;                                                    // v2.9: the game removed this ped's head (headshot): keep it removed while we draw the skeleton
};
static bool RagIsAttached(const Rag* r) { return r && r->attached; }
static void ActHit(Rag& r, float severity01, float rearm);       // active ragdoll (defined with the controllers)
static std::vector<Rag*> g_rags;

// Height of the collision mesh under (x, y), interpolated on the same triangles the mesh is built from. Cells with a big height jump
// (a wall, a kerb, a car roof - the grid is sampled from above, so there it holds the TOP of the obstacle) return false: nothing may ever
// be "rescued" up onto a wall top. That was what stretched legs to the top of a wall when a foot touched it.
static bool SmoothGround(const Rag& r, float x, float y, float& z) {
    if (r.gN <= 0) return false;
    float fx = (x - r.gX0) / r.gS, fy = (y - r.gY0) / r.gS;
    int i = (int)std::floor(fx), j = (int)std::floor(fy);
    if (i < 0 || j < 0 || i >= r.gN || j >= r.gN) return false;
    float u = fx - (float)i, v = fy - (float)j;
    int W = r.gN + 1;
    float h00 = r.grid[j * W + i], h10 = r.grid[j * W + i + 1], h01 = r.grid[(j + 1) * W + i], h11 = r.grid[(j + 1) * W + i + 1];
    if (!(std::isfinite(h00) && std::isfinite(h10) && std::isfinite(h01) && std::isfinite(h11))) return false;
    float hi = std::max(std::max(h00, h10), std::max(h01, h11)), lo = std::min(std::min(h00, h10), std::min(h01, h11));
    if (hi - lo > 0.3f) return false;
    z = (u + v <= 1.0f) ? h00 + u * (h10 - h00) + v * (h01 - h00)
                        : h11 + (1.0f - u) * (h01 - h11) + (1.0f - v) * (h10 - h11);
    return true;
}

static void AddTriFacing(jp::TriangleList& tris, const CVector& a, const CVector& b, const CVector& c, const CVector& want) {
    CVector ab(b.x - a.x, b.y - a.y, b.z - a.z), ac(c.x - a.x, c.y - a.y, c.z - a.z);
    CVector n(ab.y * ac.z - ab.z * ac.y, ab.z * ac.x - ab.x * ac.z, ab.x * ac.y - ab.y * ac.x);
    bool flip = (n.x * want.x + n.y * want.y + n.z * want.z) < 0.0f;
    const CVector& v1 = a; const CVector& v2 = flip ? c : b; const CVector& v3 = flip ? b : c;
    tris.push_back(jp::Triangle(jp::Float3(v1.x, v1.y, v1.z), jp::Float3(v2.x, v2.y, v2.z), jp::Float3(v3.x, v3.y, v3.z)));
}

// Rebuild the collision mesh around the ragdoll: a grid of downward rays for the ground, horizontal rays for walls.
// The new mesh is added BEFORE the old one is removed so there is never a frame without ground.
// Ground rays start this far above the pelvis. 4 m used to start ABOVE awnings, bus shelters, glass roofs and balconies, so their top
// became the 'ground' and the ragdoll fell through the real floor underneath.
static const float kGroundRayUp = 2.5f;
static void RebuildTerrain(Rag& r, const CVector& center, float spacingScale = 1.0f) {
    jp::BodyInterface& bi = g_phys->GetBodyInterface();

    int N = cfg.gridN; float S = cfg.gridSpacing * spacingScale;      // a fast ragdoll gets a wider (coarser) patch so it cannot outrun it
    // The sample lattice is anchored to the world (multiples of S), not to the ragdoll. Before, every rebuild sampled the ground at new
    // points, so the mesh a ragdoll was resting on changed by a few centimetres every rebuild: the body popped, sank or jittered.
    r.gN = N; r.gS = S;
    r.gX0 = std::floor(center.x / S + 0.5f) * S - (float)(N / 2) * S;
    r.gY0 = std::floor(center.y / S + 0.5f) * S - (float)(N / 2) * S;
    r.grid.assign((N + 1) * (N + 1), std::numeric_limits<float>::quiet_NaN());

    CVector hit, nrm;
    r.hasBaseGround = Los(CVector(center.x, center.y, center.z + kGroundRayUp), CVector(center.x, center.y, center.z - 30.0f), hit, nrm, r.ped);
    if (r.hasBaseGround) r.baseGroundZ = hit.z;
    for (int j = 0; j <= N; j++) for (int i = 0; i <= N; i++) {
        float x = r.gX0 + i * S, y = r.gY0 + j * S;
        if (Los(CVector(x, y, center.z + kGroundRayUp), CVector(x, y, center.z - 30.0f), hit, nrm, r.ped)) r.grid[j * (N + 1) + i] = hit.z;
    }

    jp::TriangleList tris;
    CVector up(0, 0, 1);
    for (int j = 0; j < N; j++) for (int i = 0; i < N; i++) {
        float h00 = r.grid[j * (N + 1) + i], h10 = r.grid[j * (N + 1) + i + 1];
        float h01 = r.grid[(j + 1) * (N + 1) + i], h11 = r.grid[(j + 1) * (N + 1) + i + 1];
        if (!(std::isfinite(h00) && std::isfinite(h10) && std::isfinite(h01) && std::isfinite(h11))) continue;
        float x0 = r.gX0 + i * S, y0 = r.gY0 + j * S, x1 = x0 + S, y1 = y0 + S;
        CVector p00(x0, y0, h00), p10(x1, y0, h10), p01(x0, y1, h01), p11(x1, y1, h11);
        AddTriFacing(tris, p00, p10, p01, up);
        AddTriFacing(tris, p10, p11, p01, up);
    }

    // Walls: a solid static box behind every wall surface that a horizontal ray finds.
    // The rays are cast at fixed heights above the GROUND (not above the pelvis): a ragdoll lying on the floor has its pelvis only ~15 cm
    // up, so the old "pelvis - 0.4 m" ray started underground and the wall next to the feet was never seen. The low ray makes a short box
    // (kerbs, low walls, rails); the higher ray makes a tall one (real walls). The boxes are 0.6 m deep, so a hard push cannot squeeze a
    // foot through to the other side, which is what dragged the leg after it.
    struct WallBox { jp::Vec3 pos; jp::Quat rot; jp::Vec3 half; };
    std::vector<WallBox> boxes;
    float zRef = r.hasBaseGround ? r.baseGroundZ : center.z - 0.9f;
    static const float kRayUp[2]    = { 0.30f, 0.90f };
    static const float kBoxHalfZ[2] = { 0.40f, 1.90f };
    for (int layer = 0; layer < 2; layer++)
    for (int k = 0; k < cfg.wallRays; k++) {
        float a = 6.2831853f * (k + 0.5f * layer) / (float)cfg.wallRays;
        CVector dir(std::cos(a), std::sin(a), 0.0f);
        float z = zRef + kRayUp[layer];
        CVector from(center.x, center.y, z), to(center.x + dir.x * 3.5f, center.y + dir.y * 3.5f, z);
        if (!Los(from, to, hit, nrm, r.ped)) continue;
        if (std::fabs(nrm.z) > 0.7f) continue;                          // floors/ceilings are covered by the grid
        float nl = std::sqrt(nrm.x * nrm.x + nrm.y * nrm.y);
        if (nl < 0.3f) continue;
        jp::Vec3 n(nrm.x / nl, nrm.y / nl, 0.0f);                         // points out of the wall, toward the ragdoll
        jp::Vec3 t(-n.GetY(), n.GetX(), 0.0f);                            // along the wall (n x t = up, so the frame is right-handed)
        WallBox w;
        w.rot = jp::Mat44(jp::Vec4(n, 0.0f), jp::Vec4(t, 0.0f), jp::Vec4(0, 0, 1, 0), jp::Vec4(0, 0, 0, 1)).GetQuaternion();
        w.pos = jp::Vec3(hit.x - n.GetX() * 0.3f, hit.y - n.GetY() * 0.3f, zRef + (layer == 0 ? 0.0f : 0.5f));     // front face exactly on the wall surface
        w.half = jp::Vec3(0.3f, 1.6f, kBoxHalfZ[layer]);
        boxes.push_back(w);
    }

    r.patchCenter = center; r.patchAge = 0.0f; r.needRebuild = false;

    jp::BodyID oldId = r.terrain; bool hadOld = r.hasTerrain;
    r.hasTerrain = false; r.terrain = jp::BodyID();
    if (!tris.empty()) {
        jp::MeshShapeSettings ms(tris);
        ms.SetEmbedded();
        jp::ShapeSettings::ShapeResult res = ms.Create();
        if (res.HasError()) Log("terrain mesh error: %s", res.GetError().c_str());
        else {
            jp::BodyCreationSettings bcs(res.Get(), jp::RVec3(0, 0, 0), jp::Quat::sIdentity(), jp::EMotionType::Static, Layers::NON_MOVING);
            bcs.mFriction = 0.9f;
            jp::Body* b = bi.CreateBody(bcs);
            if (b) {
                r.terrain = b->GetID();
                bi.AddBody(r.terrain, jp::EActivation::DontActivate);
                r.hasTerrain = true;
            }
        }
    }
    if (hadOld) { if (bi.IsAdded(oldId)) bi.RemoveBody(oldId); bi.DestroyBody(oldId); }

    // wall boxes: new compound added first, old one removed after (never a frame without walls)
    jp::BodyID oldWalls = r.walls; bool hadWalls = r.hasWalls;
    r.hasWalls = false; r.walls = jp::BodyID();
    if (!boxes.empty()) {
        jp::StaticCompoundShapeSettings cs;
        cs.SetEmbedded();
        for (const WallBox& w : boxes) cs.AddShape(w.pos, w.rot, new jp::BoxShape(w.half));
        jp::ShapeSettings::ShapeResult wres = cs.Create();
        if (wres.HasError()) Log("wall shape error: %s", wres.GetError().c_str());
        else {
            jp::BodyCreationSettings wb(wres.Get(), jp::RVec3(0, 0, 0), jp::Quat::sIdentity(), jp::EMotionType::Static, Layers::NON_MOVING);
            wb.mFriction = 0.6f;
            jp::Body* b = bi.CreateBody(wb);
            if (b) { r.walls = b->GetID(); bi.AddBody(r.walls, jp::EActivation::DontActivate); r.hasWalls = true; }
        }
    }
    if (hadWalls) { if (bi.IsAdded(oldWalls)) bi.RemoveBody(oldWalls); bi.DestroyBody(oldWalls); }
}

// remove every Jolt object this ragdoll owns (safe to call twice; safe for bodies that were never added)
static void ReleasePhysics(Rag* r) {
    if (!g_phys) return;
    jp::BodyInterface& bi = g_phys->GetBodyInterface();
    for (int i = 0; i < P_COUNT; i++) if (r->joint[i].GetPtr() != nullptr) {
        if (r->constraintsAdded) g_phys->RemoveConstraint(r->joint[i].GetPtr());
        r->joint[i] = nullptr;
    }
    r->constraintsAdded = false;
    for (int i = 0; i < P_COUNT; i++) if (!r->body[i].IsInvalid()) {
        if (bi.IsAdded(r->body[i])) bi.RemoveBody(r->body[i]);
        bi.DestroyBody(r->body[i]);
        r->body[i] = jp::BodyID();
    }
    if (r->hasTerrain) { if (bi.IsAdded(r->terrain)) bi.RemoveBody(r->terrain); bi.DestroyBody(r->terrain); r->hasTerrain = false; }
    if (r->hasWalls) { if (bi.IsAdded(r->walls)) bi.RemoveBody(r->walls); bi.DestroyBody(r->walls); r->hasWalls = false; }
}
static void DestroyRag(Rag* r) {
    ReleasePhysics(r);
    delete r;
}

static Rag* FindRag(CPed* p) { for (Rag* r : g_rags) if (r->ped == p) return r; return nullptr; }
static void RagVoice(Rag& r, bool scream);        // defined with the impact code below

// A fast push also tips the body over: the torso pitches toward the direction of travel and the legs trail. Without any rotation every
// body part flew at exactly the same velocity and the ragdoll stayed frozen in whatever animation pose it started in.
static void AddTumble(Rag& r, const jp::Vec3& vel) {
    jp::BodyInterface& bi = g_phys->GetBodyInterface();
    jp::Vec3 vh(vel.GetX(), vel.GetY(), 0.0f);
    float hs = vh.Length();
    if (hs < 4.0f) return;
    jp::Vec3 side = jp::Vec3(0.0f, 0.0f, 1.0f).Cross(vh / hs);         // rotating about it tips the head toward the direction of travel
    float w = std::min(hs * 0.22f, 5.0f);
    float spin = ((int)(r.groupId % 7u) - 3) * 0.25f;                   // a little sideways spin so two ragdolls never tumble alike
    for (int p = 0; p < P_COUNT; p++) {
        if (r.body[p].IsInvalid()) continue;
        jp::Vec3 av = side * (w * kPitch[p]) + jp::Vec3(0.0f, 0.0f, spin);
        if (Finite(av)) bi.SetAngularVelocity(r.body[p], av);
    }
}
// Give the ragdoll a velocity (m/s).
//   gain >= 1 : a new push - each part is SET to its share of the velocity (limbs lag a little), then the body tumbles
//   gain  < 1 : a script that keeps setting the same velocity every frame (wind blow / superman) - the bodies are only pulled toward it,
//               and never held up against gravity (only an upward pull is applied), so the limbs can swing and the body can fall.
// Setting every body to the same velocity every frame (the old behaviour) froze the pose and cancelled gravity.
static void ApplyPush(Rag& r, const jp::Vec3& vel, float gain, bool tumble) {
    jp::BodyInterface& bi = g_phys->GetBodyInterface();
    for (int p = 0; p < P_COUNT; p++) {
        if (r.body[p].IsInvalid()) continue;
        jp::Vec3 tgt = vel * kLagLin[p];
        if (gain >= 0.999f) bi.SetLinearVelocity(r.body[p], tgt);
        else {
            jp::Vec3 cur = bi.GetLinearVelocity(r.body[p]);
            jp::Vec3 dv = tgt - cur;
            if (dv.GetZ() < 0.0f) dv.SetZ(0.0f);
            bi.SetLinearVelocity(r.body[p], cur + dv * gain);
        }
    }
    if (tumble) AddTumble(r, vel);
}

// A script that keeps setting the velocity (or the position) of a ragdolling ped EVERY frame (wind blow, superman fly) must not set the
// whole body: only the torso is pulled toward it, the head and thighs a little, and the arms / calves / feet are left free so they trail
// behind and flop. Pulling every body to the same velocity every frame is what kept the ragdoll frozen in its animation pose.
static void ApplyDrive(Rag& r, const jp::Vec3& vel) {
    static const float kGain[P_COUNT] = { 0.55f, 0.50f, 0.25f, 0.0f, 0.0f, 0.0f, 0.0f, 0.12f, 0.0f, 0.12f, 0.0f, 0.0f, 0.0f };
    jp::BodyInterface& bi = g_phys->GetBodyInterface();
    for (int p = 0; p < P_COUNT; p++) {
        if (kGain[p] <= 0.0f || r.body[p].IsInvalid()) continue;
        jp::Vec3 cur = bi.GetLinearVelocity(r.body[p]);
        jp::Vec3 dv = vel * kLagLin[p] - cur;
        if (dv.GetZ() < 0.0f) dv.SetZ(0.0f);                        // never hold the body up against gravity
        bi.SetLinearVelocity(r.body[p], cur + dv * kGain[p]);
    }
}
// Air drag. Only noticeable above ~8 m/s: light limbs with a lot of area slow down more than the torso, so a ragdoll that is flying fast
// trails its arms and legs behind it and flails, instead of travelling as one rigid statue in its starting pose.
static void ApplyAirDrag(Rag& r) {
    static const float kDrag[P_COUNT] = { 0.003f, 0.003f, 0.006f, 0.012f, 0.015f, 0.012f, 0.015f, 0.006f, 0.008f, 0.006f, 0.008f, 0.010f, 0.010f };
    jp::BodyInterface& bi = g_phys->GetBodyInterface();
    for (int p = 0; p < P_COUNT; p++) {
        if (r.body[p].IsInvalid()) continue;
        jp::Vec3 v = bi.GetLinearVelocity(r.body[p]);
        float sp = v.Length();
        if (sp < 8.0f || !(sp < 1.0e6f)) continue;
        float a = std::min(35.0f, kDrag[p] * (sp - 8.0f) * sp);     // m/s^2
        bi.AddForce(r.body[p], (v / sp) * (-a * r.mass[p]));
    }
}

// Arms versus torso. The upper arm never collided with the chest (its joint pair is switched off) and forearm / chest pairs are switched
// off whenever they overlap at the start, so arms and hands sank into the chest, especially when the body lies on them. This is a soft
// collision just for the arms: the torso is an elliptical keep-out column (wider than deep) around the spine, and any sample point of an
// arm that is inside it is pushed out (a velocity correction, like a contact) while the chest gets a small share of the reaction.
// The arm sits OUTSIDE the column when it hangs at the side, so there is no force at rest and nothing fights the shoulder joint.
static void ApplyArmTorso(Rag& r, float h) {
    if (r.phase != 0 || !cfg.armKeepOut) return;
    jp::BodyInterface& bi = g_phys->GetBodyInterface();
    jp::Mat44 T[P_COUNT];
    static const int kUse[6] = { P_PELVIS, P_CHEST, P_UARM_L, P_FARM_L, P_UARM_R, P_FARM_R };
    for (int i = 0; i < 6; i++) T[kUse[i]] = bi.GetCenterOfMassTransform(r.body[kUse[i]]);
    jp::Vec3 a = XfPoint(T[P_PELVIS], r.localA[P_PELVIS]);
    jp::Vec3 b = XfPoint(T[P_CHEST],  r.localB[P_CHEST]);
    jp::Vec3 ax = b - a;
    float L = ax.Length();
    if (L < 0.1f || !Finite(ax)) return;
    ax = ax / L;
    jp::Vec3 sL = XfPoint(T[P_UARM_L], r.localA[P_UARM_L]), sR = XfPoint(T[P_UARM_R], r.localA[P_UARM_R]);
    jp::Vec3 lat = sL - sR;
    lat = lat - ax * lat.Dot(ax);
    if (lat.Length() < 0.05f) return;
    lat = lat.Normalized();
    jp::Vec3 fr = lat.Cross(ax);                                      // front / back direction (the sign does not matter for a symmetric column)
    const float ea = 0.19f, eb = 0.16f;                               // half width / half depth of the keep-out column for an arm's centre line
    static const int   kArm[4]  = { P_UARM_L, P_FARM_L, P_UARM_R, P_FARM_R };
    static const float kSide[4] = { +1.0f, +1.0f, -1.0f, -1.0f };
    static const int   kNs[4]   = { 2, 3, 2, 3 };
    static const float kTs[4][3] = { { 0.5f, 1.0f, 0.0f }, { 0.35f, 0.7f, 1.0f }, { 0.5f, 1.0f, 0.0f }, { 0.35f, 0.7f, 1.0f } };
    for (int ai = 0; ai < 4; ai++) {
        int p = kArm[ai];
        jp::Vec3 A = XfPoint(T[p], r.localA[p]), B = XfPoint(T[p], r.localB[p]);
        for (int si = 0; si < kNs[ai]; si++) {
            jp::Vec3 q = A + (B - A) * kTs[ai][si];
            jp::Vec3 d = q - a;
            float sAlong = d.Dot(ax);
            if (sAlong < -0.05f || sAlong > L - 0.03f) continue;       // below the hips / at the neck: not the torso
            jp::Vec3 rad = d - ax * sAlong;
            float x = rad.Dot(lat), y = rad.Dot(fr);
            float e = std::sqrt((x / ea) * (x / ea) + (y / eb) * (y / eb));
            if (e >= 1.0f) continue;
            jp::Vec3 n;
            if (std::sqrt(x * x + y * y) > 0.01f) n = (lat * (x / (ea * ea)) + fr * (y / (eb * eb))).Normalized();   // outward normal of the ellipse
            else n = lat * kSide[ai];
            float pen = std::min(0.2f, (1.0f - e) * std::min(ea, eb));
            jp::Vec3 va = bi.GetPointVelocity(r.body[p], q), vt = bi.GetPointVelocity(r.body[P_CHEST], q);
            float vn = (va - vt).Dot(n);
            float want = std::min(2.0f, 0.4f * pen / h);               // separate at up to 40 % of the depth per step
            if (vn >= want) continue;
            float J = (want - vn) * r.mass[p] * 0.5f;
            J = std::min(J, r.mass[p] * 3.0f);
            if (!(J > 0.0f)) continue;
            bi.AddImpulse(r.body[p], n * J, q);
            bi.AddImpulse(r.body[P_CHEST], n * (-J * 0.25f), q);
        }
    }
}

// A body whose centre is BELOW the ground mesh is stuck under it for good (the mesh is one-sided). Find those and lift the WHOLE ragdoll
// (so no joint is stretched) by the amount needed. Every candidate is confirmed with a short ray from just above the body, so a wall
// top, a bridge or a roof higher up can never be mistaken for the ground. The old version teleported single bodies to the height of the
// nearest grid cell, which near walls was the top of the wall.
// Every body is checked against the game's own collision (CWorld::ProcessLineOfSight: buildings, vehicles, objects, ground) after each physics
// step: a ray from where the body was to where it is now (plus its radius), and one straight down. A hit puts the body back in front of the
// surface and removes the velocity going into it. This catches whatever the local collision mesh missed (thin walls, glass, vehicle roofs,
// anything outside the mesh patch) without importing any game mesh.
// After every step: (1) a limb may not move faster than maxRelVel relative to its parent (a car hit used to fling arms and legs at 50+ m/s
// relative to the torso, which the joints cannot follow: that is the rubber-band stretching); (2) a joint that is still open by more than
// maxAnchorGap gets its child moved back onto the parent's joint point at once, and the velocity that pulled it apart is removed.
static void StabiliseRag(Rag& r) {
    if (!g_phys) return;
    jp::BodyInterface& bi = g_phys->GetBodyInterface();
    int fixes = 0;
    for (int p = 1; p < P_COUNT; p++) {
        int pa = kParts[p].parent;
        if (r.body[p].IsInvalid() || r.body[pa].IsInvalid()) continue;
        jp::Mat44 tc = bi.GetWorldTransform(r.body[p]), tp = bi.GetWorldTransform(r.body[pa]);
        jp::Vec3 va = bi.GetLinearVelocity(r.body[p]), vp = bi.GetLinearVelocity(r.body[pa]);
        if (!Finite(va) || !Finite(vp)) continue;
        jp::Vec3 rel = va - vp;
        float rl = rel.Length();
        if (rl > cfg.maxRelVel) { bi.SetLinearVelocity(r.body[p], vp + rel * (cfg.maxRelVel / rl)); fixes++; }
        jp::Vec3 anchorP = tp * r.anchorOnParent[p];             // the joint point as seen from the parent
        jp::Vec3 anchorC = tc * r.localA[p];                     // ... and from the child
        jp::Vec3 gap = anchorP - anchorC;
        float g = gap.Length();
        if (g > cfg.maxAnchorGap && g < 1.5f) {
            jp::Vec3 np = tc.GetTranslation() + gap * ((g - cfg.maxAnchorGap * 0.5f) / g);
            bi.SetPosition(r.body[p], np, jp::EActivation::Activate);
            jp::Vec3 dir = gap / g, v = bi.GetLinearVelocity(r.body[p]);
            float away = -v.Dot(dir) + vp.Dot(dir);              // separation speed along the gap
            if (away > 0.0f) bi.SetLinearVelocity(r.body[p], v + dir * away);
            fixes++;
        }
    }
    if (fixes > 0) Logv("stabiliser: %d limb(s) pulled back to their joint / slowed", fixes);
}
// ---- joint governor (v2.7). Runs after every physics step. The solver can let a hinge slip past its limit under a hard hit and an arm spin about
// its own axis (very small inertia about that axis); a joint outside its range gets a restoring angular velocity (no teleport) and the upper-arm
// spin relative to the chest is capped. Violations bigger than [DebugJoints] ViolationDegrees are logged in verbose mode. ----
// v2.9 UPPER ARMS / THIGHS: hard anatomical limits + sway damping, measured as real angles in the body's own frame (not through Jolt's swing ellipse).
// The solver lets a joint slip past its limit under load (v2.8 logged "joint uarm_r is 15.4 deg outside its range"), and the governor above only looked at the
// arm's TWIST - the swing (an arm thrown behind the back) had no second line of defence. Here the limb's direction is expressed in the chest (arm) / pelvis (thigh)
// frame as an angle across the body / out (abduction) and an angle forward / back (flexion / extension), measured from 'hanging'. Beyond a limit
// the limb's angular velocity relative to its parent is pushed back toward it (never a position snap unless the slip is large). Below ~100 deg of elevation only
// (overhead the two angles are not meaningful). The side-to-side swing of a thigh (and a little of the arm) is also damped: a free thigh was a pendulum.
static void GovernLimbs(Rag& r, float h) {
    if (!cfg.limitGovernor || !g_phys || !r.frmOk) return;
    jp::BodyInterface& bi = g_phys->GetBodyInterfaceNoLock();
    const float tol = 0.03f;
    for (int p : { P_UARM_L, P_UARM_R, P_THIGH_L, P_THIGH_R }) {
        if (r.body[p].IsInvalid() || r.limSide[p] == 0.0f) continue;
        const int pa = kParts[p].parent;
        const bool arm = (p == P_UARM_L || p == P_UARM_R);
        const jp::Quat qp = bi.GetRotation(r.body[pa]), qc = bi.GetRotation(r.body[p]);
        jp::Vec3 right = qp * r.frmRight[p], front = qp * r.frmFront[p], up = qp * r.frmUp[p];
        jp::Vec3 a = qc * (r.localB[p] - r.localA[p]);
        if (!Finite(a) || !Finite(up) || a.Length() < 1e-3f) continue;
        a = a.Normalized();
        const jp::Vec3 down = -up, out = right * r.limSide[p];
        const float Aa = a.Dot(down), Ao = a.Dot(out), Af = a.Dot(front);
        // The two joint axes are the body's own: abduction is a rotation about the FRONT axis (positive = away from the body), flexion a rotation about the SIDE
        // axis (positive = forward). Unlike a x out / a x front they never degenerate, however far out or up the limb is held.
        const jp::Vec3 nA = -front, nF = out;
        const jp::Vec3 wc = bi.GetAngularVelocity(r.body[p]), wrel = wc - bi.GetAngularVelocity(r.body[pa]);
        const float rA = wrel.Dot(nA), rF = wrel.Dot(nF);
        jp::Vec3 dw = jp::Vec3::sZero();
        float worst = 0.0f; jp::Vec3 worstAxis = jp::Vec3::sZero();
        {
            // Angles that stay defined everywhere: how far BEHIND the coronal plane (asin of the backward component) and how far ACROSS the sagittal plane /
            // OUT of it (asin of the sideways component). (atan2 of the two components is undefined for an arm held out to the side.)
            const float back = std::asin(std::clamp(-Af, -1.0f, 1.0f)), across = std::asin(std::clamp(-Ao, -1.0f, 1.0f)), outA = std::asin(std::clamp(Ao, -1.0f, 1.0f));
            auto fix = [&](float over, const jp::Vec3& n, float rate) {            // over > 0: past the limit by that much; n: the axis whose positive rotation makes it worse
                if (over <= tol) return;
                const float want = std::clamp(-(over - tol) / (3.0f * h), -15.0f, 15.0f);
                if (rate > want) dw += n * (want - rate);
                if (over > std::fabs(worst)) { worst = over - tol; worstAxis = n; }
            };
            fix(back - r.limBack[p], -nF, -rF);                                    // behind the body line (rotation toward the back = -nF)
            if (arm) { if (Aa > -0.2f && Af < 0.35f) fix(across - (r.limIn[p] + 1.2f * std::max(0.0f, Af)), -nA, -rA); }   // across the chest: free in front of it
            else {
                fix(across - r.limIn[p], -nA, -rA);                                // thigh across the midline
                fix(outA - r.limOut[p], nA, rA);                                   // thigh out
                if (Aa > -0.2f) fix(std::atan2(Af, Aa) - r.limFwd[p], nF, rF);     // thigh forward
            }
        }
        const float damp = arm ? cfg.armSwayDamp : cfg.legSwayDamp;
        if (damp > 0.0f && Aa > 0.0f) dw += nA * (-rA * (1.0f - std::exp(-damp * h)));             // viscous damping of the side-to-side swing
        if (dw.LengthSq() > 1e-10f && Finite(dw)) { bi.SetAngularVelocity(r.body[p], wc + dw); if (worst != 0.0f) r.govLimitHits++; }
        // (velocity level only: position snaps do not reduce the slack under sustained loads and fight the constraint's own geometry)
        if (cfg.verbose && cfg.dbgJoints && std::fabs(worst) > cfg.dbgJointRot) {
            DWORD now = GetTickCount();
            if ((int)(now - r.dbgCd) >= 0) { r.dbgCd = now + 1000; Log("limb %s is %.1f deg outside its anatomical range - governor pulling it back", kParts[p].name, std::fabs(worst) * 57.2958f); }
        }
    }
}

static void GovernJoints(Rag& r) {
    if (!cfg.limitGovernor || !g_phys) return;
    jp::BodyInterface& bi = g_phys->GetBodyInterfaceNoLock();
    const float tol = cfg.limitTol;
    for (int p = 1; p < P_COUNT; p++) {
        jp::TwoBodyConstraint* c = r.joint[p].GetPtr();
        if (!c || r.body[p].IsInvalid()) continue;
        int pa = kParts[p].parent;
        float over = 0.0f;
        if (kParts[p].hingeDir != 0) {
            auto* hc = static_cast<jp::HingeConstraint*>(c);
            float a = hc->GetCurrentAngle(), lo = hc->GetLimitsMin(), hi = hc->GetLimitsMax();
            if (!std::isfinite(a)) continue;
            over = a > hi + tol ? a - hi : (a < lo - tol ? a - lo : 0.0f);
            if (over != 0.0f) {
                jp::Vec3 axW = bi.GetRotation(r.body[pa]) * hc->GetLocalSpaceHingeAxis1();
                jp::Vec3 wc = bi.GetAngularVelocity(r.body[p]), wp = bi.GetAngularVelocity(r.body[pa]);
                float rel = (wc - wp).Dot(axW), want = -over * 12.0f;        // swing back toward the limit
                if (over > 0.0f ? rel > want : rel < want) { bi.SetAngularVelocity(r.body[p], wc + axW * (want - rel)); r.govFixes++; }
            }
        } else if (p == P_UARM_L || p == P_UARM_R) {
            auto* sc = static_cast<jp::SwingTwistConstraint*>(c);
            jp::Quat swing, twist;
            sc->GetRotationInConstraintSpace().GetSwingTwist(swing, twist);
            float tw = 2.0f * std::atan2(twist.GetX(), twist.GetW());
            if (tw > 3.14159265f) tw -= 6.2831853f; else if (tw < -3.14159265f) tw += 6.2831853f;
            if (!std::isfinite(tw)) continue;
            float tmin = sc->GetTwistMinAngle(), tmax = sc->GetTwistMaxAngle();
            over = tw > tmax + tol ? tw - tmax : (tw < tmin - tol ? tw - tmin : 0.0f);
            jp::Vec3 armAx = bi.GetRotation(r.body[p]).RotateAxisY();
            jp::Vec3 wc = bi.GetAngularVelocity(r.body[p]), wp = bi.GetAngularVelocity(r.body[pa]);
            float spin = (wc - wp).Dot(armAx), ns = spin;
            if (over != 0.0f) { float want = -over * 10.0f; if (over > 0.0f ? ns > want : ns < want) ns = want; }
            ns = std::clamp(ns, -cfg.armSpinLimit, cfg.armSpinLimit);
            if (ns != spin) { bi.SetAngularVelocity(r.body[p], wc + armAx * (ns - spin)); r.govFixes++; }
        } else continue;
        if (cfg.verbose && cfg.dbgJoints && std::fabs(over) > cfg.dbgJointRot) {
            DWORD now = GetTickCount();
            if ((int)(now - r.dbgCd) >= 0) { r.dbgCd = now + 1000; Log("joint %s is %.1f deg outside its range - governor pulling it back", kParts[p].name, std::fabs(over) * 57.2958f); }
        }
    }
}
static void GameCollisionSweep(Rag& r) {
    if (!cfg.gameSweep || !g_phys) return;
    jp::BodyInterface& bi = g_phys->GetBodyInterface();
    int fixes = 0;
    for (int p = 0; p < P_COUNT; p++) {
        if (r.body[p].IsInvalid()) continue;
        jp::Vec3 c = bi.GetCenterOfMassPosition(r.body[p]);
        jp::Vec3 prev = r.sweepPrev[p];
        r.sweepPrev[p] = c;
        if (!r.sweepValid || !Finite(c)) continue;
        float rad = PartRad(p);
        jp::Vec3 d = c - prev;
        float dist = d.Length();
        CVector hit, nrm;
        if (dist > 0.015f && dist < 6.0f) {
            jp::Vec3 dn = d / dist, end = c + dn * rad;
            if (LosAll(CVector(prev.GetX(), prev.GetY(), prev.GetZ()), CVector(end.GetX(), end.GetY(), end.GetZ()), hit, nrm, r.ped)) {
                jp::Vec3 n(nrm.x, nrm.y, nrm.z);
                if (n.LengthSq() > 0.5f && n.Dot(dn) < 0.0f) {
                    jp::Vec3 np = jp::Vec3(hit.x, hit.y, hit.z) + n * (rad + 0.01f);
                    bi.SetPosition(r.body[p], np, jp::EActivation::Activate);
                    jp::Vec3 v = bi.GetLinearVelocity(r.body[p]);
                    float vn = v.Dot(n);
                    if (vn < 0.0f) bi.SetLinearVelocity(r.body[p], v - n * (vn * 1.05f));
                    r.sweepPrev[p] = np; c = np; fixes++;
                }
            }
        }
        // support below (ground, vehicle roof, object top)
        if (LosAll(CVector(c.GetX(), c.GetY(), c.GetZ() + 0.4f), CVector(c.GetX(), c.GetY(), c.GetZ() - rad), hit, nrm, r.ped) && nrm.z > 0.5f) {
            float need = hit.z + rad - c.GetZ();
            if (need > 0.004f && need < 0.5f) {
                bi.SetPosition(r.body[p], c + jp::Vec3(0, 0, need), jp::EActivation::Activate);
                jp::Vec3 v = bi.GetLinearVelocity(r.body[p]);
                if (v.GetZ() < 0.0f) { v.SetZ(0.0f); bi.SetLinearVelocity(r.body[p], v); }
                r.sweepPrev[p] = c + jp::Vec3(0, 0, need); fixes++;
            }
        }
    }
    r.sweepValid = true;
    if (fixes > 0) Logv("game collision sweep: %d bodies put back in front of a surface", fixes);
}
// ===================== v2.8: death pipeline =====================
// The game decides that a ped is dead from the ped STATE (PEDSTATE_DIE 54 / PEDSTATE_DEAD 55), which the die task sets - never from the health
// value. CGameLogic raises WASTED (death camera, fade, hospital respawn) only when the player's ped state is DEAD. v2.7 wrote m_fHealth = 0 itself
// (collision damage, shot reactions): the ped then sat at health 0 in its normal state - no die task, no WASTED, a camera still following a
// "living" corpse. The game's own SET_CHAR_HEALTH 0 (opcode 0223) sets the health AND queues a CTaskComplexDie; that is repeated here.
template <class P> static int PedStateOf(P* p) {
    if constexpr (requires { (int)p->m_ePedState; }) return (int)p->m_ePedState;
    else if constexpr (requires { (int)p->m_nPedState; }) return (int)p->m_nPedState;
    else return -1;
}
static bool PedInDeathState(CPed* p) { int st = p ? PedStateOf(p) : -1; return st == 54 || st == 55 || st == 56; }   // DIE, DEAD, DIE_BY_STEALTH
template <class P> static bool GameKillImpl(P* p) {
#if RD_HAS_DIE
    if constexpr (requires { p->m_pIntelligence->m_TaskMgr.SetTask((CTask*)nullptr, 3, false); }) {
        if (!p->m_pIntelligence) return false;
        // ANIM_GROUP_DEFAULT (0), ANIM_ID_KO_SHOT_FRONT_0 (15): the animation the script command uses; task slot 3 = TASK_PRIMARY_PRIMARY
        CTaskComplexDie* t = new CTaskComplexDie((eWeaponType)0, 0, 15, 4.0f, 0.0f, false, false, 0, false);
        if (!t) return false;
        p->m_pIntelligence->m_TaskMgr.SetTask(t, 3, false);
        return true;
    }
#endif
    (void)p; return false;
}
template <class P> static constexpr bool GameKillAvailable() {
#if RD_HAS_DIE
    return requires(P* p) { p->m_pIntelligence->m_TaskMgr.SetTask((CTask*)nullptr, 3, false); };
#else
    return false;
#endif
}
template <class P> static constexpr bool PedStateReadable() { return requires(P* p) { (int)p->m_ePedState; } || requires(P* p) { (int)p->m_nPedState; }; }
// kill a ped the way the game does; false when this SDK cannot queue the die task
static bool KillPedLikeGame(CPed* p) {
    if (!p) return false;
    p->m_fHealth = 0.0f;
    if (PedInDeathState(p)) return true;
    return GameKillImpl(p);
}
// damage the mod itself deals (collision damage, shot reactions). Lethal damage goes through the game's die task; where that is impossible the
// ped is left at 1 HP instead of at 0 HP in a normal state (which the game never recognises as dead).
static bool DamagePed(CPed* p, float dmg) {
    float nh = p->m_fHealth - dmg;
    if (nh > 0.0f) { p->m_fHealth = nh; return false; }
    if (KillPedLikeGame(p)) return true;
    p->m_fHealth = std::min(p->m_fHealth, 1.0f);
    return false;
}

static void GroundRescue(Rag& r) {
    if (r.gN <= 0) return;
    jp::BodyInterface& bi = g_phys->GetBodyInterface();
    float lift = 0.0f;
    for (int p = 0; p < P_COUNT; p++) {
        jp::Vec3 c = bi.GetCenterOfMassPosition(r.body[p]);
        float gz;
        if (!SmoothGround(r, c.GetX(), c.GetY(), gz)) continue;
        if (c.GetZ() >= gz - 0.02f) continue;
        CVector hit, nrm;
        if (!Los(CVector(c.GetX(), c.GetY(), c.GetZ() + 0.8f), CVector(c.GetX(), c.GetY(), c.GetZ() - 0.6f), hit, nrm, r.ped)) continue;
        if (nrm.z < 0.6f) continue;
        float need = hit.z + PartRad(p) - c.GetZ();
        if (need > lift) lift = need;
    }
    if (lift < 0.01f) return;
    if (lift > 0.6f) lift = 0.6f;
    for (int p = 0; p < P_COUNT; p++) {
        jp::Vec3 c = bi.GetCenterOfMassPosition(r.body[p]);
        bi.SetPositionAndRotation(r.body[p], c + jp::Vec3(0.0f, 0.0f, lift), bi.GetRotation(r.body[p]), jp::EActivation::Activate);
        jp::Vec3 v = bi.GetLinearVelocity(r.body[p]);
        if (v.GetZ() < 0.0f) { v.SetZ(0.0f); bi.SetLinearVelocity(r.body[p], v); }
    }
    r.hasPrev = false;                                                   // the whole ragdoll moved: no interpolation across the jump
    Logv("ragdoll was %.2f m under the ground - lifted", lift);
}

// ---- write the simulated pose back into the ped's skeleton ----
static float SmoothBetween(float x, float a, float b);
// ---- v2.9 SWING-RANGE DESIGN ------------------------------------------------------------------------------------------------------------------------
// Jolt limits the swing of body 2's twist axis relative to body 1's with ONE ellipse: with the swing quaternion (qy, qz) in the constraint frame the pose is
// allowed when (qy / sin(planeHalf/2))^2 + (qz / sin(normalHalf/2))^2 <= 1, where qy is the swing ALONG THE PLANE AXIS (mPlaneAxis, here: forward / back) and qz the
// swing along the normal (X x plane axis, here: sideways). (Read back from GetRotationInConstraintSpace: v2.8 assumed the opposite - plane = sideways - so the hips
// could swing +-69 deg sideways, the "cone" value, while forward / back was held to 31 deg, and an arm's back limit was the 72 deg "plane" value.) So "the arm may go back 37 deg" is a statement about WHERE that ellipse
// crosses the back direction - which depends on the cone centre, both half-angles and on how far the centre is from 'hanging' in the other axis too.
// Hand-derived formulas (v2.8) got that wrong; this designer evaluates the real ellipse. It picks the cone centre so the two TIGHT limits (across the body,
// behind the body) are hit exactly, and the half-angles as large as possible while the start pose stays well inside; the far ranges (out / forward) are whatever
// that leaves, up to the requested value.
struct SwingDesign { jp::Vec3 axis1, plane1; float planeHalf = 0, normalHalf = 0, reachIn = 0, reachOut = 0, reachBack = 0, reachFwd = 0; bool ok = false; };
static float SwingMetric(const jp::Vec3& axis1, const jp::Vec3& plane1, float planeHalf, float normalHalf, const jp::Vec3& d) {
    const jp::Vec3 z = axis1.Cross(plane1);
    const float bx = d.Dot(axis1), by = d.Dot(plane1), bz = d.Dot(z);
    const float n = std::sqrt(bz * bz + by * by + (1.0f + bx) * (1.0f + bx));
    if (n < 1e-6f) return 1e9f;
    const float qy = by / n, qz = bz / n;                                   // shortest-arc swing from X to d: along the plane axis / along the normal
    const float sp = std::sin(planeHalf * 0.5f), sn = std::sin(normalHalf * 0.5f);
    return (qy * qy) / std::max(1e-8f, sp * sp) + (qz * qz) / std::max(1e-8f, sn * sn);
}
struct SwingExtents { float back = -9, across = -9, out = -9, fwd = -9; bool hangingInside = true; };
// The allowed set is an ellipse, not a box: with its centre displaced outward the back extent GROWS as the limb moves out. The tight limits therefore have to be
// the GLOBAL extremes of the allowed set, not its reach along one ray through 'hanging'. The boundary is sampled directly from the ellipse equation: a boundary
// point (qy, qz) = (sin(planeHalf/2) cos t, sin(normalHalf/2) sin t) is a swing of 2 asin(|q|) toward the direction (qy, qz) in (plane axis, normal).
static SwingExtents EllipseExtents(const jp::Vec3& axis1, const jp::Vec3& plane1, float planeHalf, float normalHalf,
                                   const jp::Vec3& down, const jp::Vec3& outw, const jp::Vec3& front, bool armRelax) {
    SwingExtents E;
    E.hangingInside = SwingMetric(axis1, plane1, planeHalf, normalHalf, down) <= 1.0f;
    const jp::Vec3 zax = axis1.Cross(plane1);
    const float sp = std::sin(planeHalf * 0.5f), sn = std::sin(normalHalf * 0.5f);
    for (int i = 0; i < 96; i++) {
        const float t = 6.2831853f * (float)i / 96.0f;
        const float qy = sp * std::cos(t), qz = sn * std::sin(t), m = std::sqrt(qy * qy + qz * qz);
        if (m < 1e-6f) continue;
        const float phi = 2.0f * std::asin(std::min(1.0f, m)), sphi = std::sin(phi);
        const jp::Vec3 d = axis1 * std::cos(phi) + plane1 * (qy / m * sphi) + zax * (qz / m * sphi);
        const float Ao = d.Dot(outw), Af = d.Dot(front), Aa = d.Dot(down);
        E.back = std::max(E.back, std::asin(std::clamp(-Af, -1.0f, 1.0f)));
        if (!armRelax || Af < 0.35f) E.across = std::max(E.across, std::asin(std::clamp(-Ao, -1.0f, 1.0f)));
        E.out = std::max(E.out, std::asin(std::clamp(Ao, -1.0f, 1.0f)));
        E.fwd = std::max(E.fwd, std::atan2(Af, Aa));
    }
    return E;
}
struct SwingScalars { float cO, cF, hO, hF, rIn, rOut, rBack, rFwd; bool ok; };
static SwingDesign DesignSwingUncached(const jp::Vec3& down, const jp::Vec3& outw, const jp::Vec3& front, const jp::Vec3& startAxis, float lIn, float lOut, float lBack, float lFwd, bool arm, SwingScalars* sc);
// A design depends only on the four ranges and how far out / forward the limb starts, so it is cached (the left / right limb and every standing start share one):
// the first design takes ~12 ms, a lookup nothing. The start angles are quantised to 0.04 rad; a start pose that the quantised design would not hold well inside
// the ellipse is designed on its own.
static SwingDesign DesignSwing(const jp::Vec3& down, const jp::Vec3& outw, const jp::Vec3& front, const jp::Vec3& startAxis,
                               float lIn, float lOut, float lBack, float lFwd, bool arm) {
    static std::unordered_map<uint64_t, SwingScalars> cache;
    const float abd0 = std::atan2(startAxis.Dot(outw), startAxis.Dot(down)), fwd0 = std::atan2(startAxis.Dot(front), startAxis.Dot(down));
    auto q = [](float v, float s) { return (uint64_t)(int64_t)std::lround(v / s) & 0xFFFF; };
    const uint64_t key = (q(abd0, 0.04f) << 0) | (q(fwd0, 0.04f) << 16) | (q(lIn, 0.01f) << 32) | (q(lBack, 0.01f) << 40) | (q(lOut, 0.05f) << 48) | ((q(lFwd, 0.05f) & 0x7F) << 56) | ((uint64_t)arm << 63);
    SwingDesign R; SwingScalars sc{};
    auto it = cache.find(key);
    if (it != cache.end()) sc = it->second;
    else {
        const float qa = std::round(abd0 / 0.04f) * 0.04f, qf = std::round(fwd0 / 0.04f) * 0.04f;
        const jp::Vec3 qs = (down * std::cos(qa) * std::cos(qf) + outw * std::sin(qa) + front * std::sin(qf)).Normalized();
        DesignSwingUncached(down, outw, front, qs, lIn, lOut, lBack, lFwd, arm, &sc);
        cache[key] = sc;
    }
    if (sc.ok) {
        jp::Vec3 v = outw * sc.cO + front * sc.cF; float ang = v.Length(); jp::Vec3 a1 = down;
        if (ang > 1e-5f) a1 = jp::Mat44::sRotation(down.Cross(v).Normalized(), ang).Multiply3x3(down).Normalized();
        jp::Vec3 pf = front - a1 * front.Dot(a1); jp::Vec3 p1 = pf.Length() > 1e-4f ? pf.Normalized() : outw;
        if (SwingMetric(a1, p1, sc.hF, sc.hO, startAxis) <= 0.97f) {
            R.ok = true; R.axis1 = a1; R.plane1 = p1; R.planeHalf = sc.hF; R.normalHalf = sc.hO;
            R.reachIn = sc.rIn; R.reachOut = sc.rOut; R.reachBack = sc.rBack; R.reachFwd = sc.rFwd; return R;
        }
    }
    return DesignSwingUncached(down, outw, front, startAxis, lIn, lOut, lBack, lFwd, arm, nullptr);
}
static SwingDesign DesignSwingUncached(const jp::Vec3& down, const jp::Vec3& outw, const jp::Vec3& front, const jp::Vec3& startAxis,
                               float lIn, float lOut, float lBack, float lFwd, bool arm, SwingScalars* scOut) {
    SwingDesign R;
    auto centre = [&](float cO, float cF, jp::Vec3& a1, jp::Vec3& p1) {
        jp::Vec3 v = outw * cO + front * cF; float ang = v.Length();
        a1 = down;
        if (ang > 1e-5f) { jp::Mat44 Rm = jp::Mat44::sRotation(down.Cross(v).Normalized(), ang); a1 = Rm.Multiply3x3(down).Normalized(); }
        jp::Vec3 pf = front - a1 * front.Dot(a1); p1 = pf.Length() > 1e-4f ? pf.Normalized() : outw;
    };
    // plane half = forward / back range (hF), normal half = sideways range (hO)
    auto ext = [&](float cO, float cF, float hO, float hF) { jp::Vec3 a1, p1; centre(cO, cF, a1, p1); return EllipseExtents(a1, p1, hF, hO, down, outw, front, arm); };
    float hO = 0.5f * (lOut + lIn), hF = 0.5f * (lFwd + lBack), cO = 0.5f * (lOut - lIn), cF = 0.5f * (lFwd - lBack);
    jp::Vec3 a1, p1;
    for (int outer = 0; outer < 80; outer++) {
        for (int sweep = 0; sweep < 3; sweep++) {
            { float lo = -0.8f, hi = 1.8f; for (int it = 0; it < 16; it++) { float m = 0.5f * (lo + hi); if (ext(m, cF, hO, hF).across >= lIn) lo = m; else hi = m; } cO = lo; }   // largest offset that still leaves 'across' room
            { float lo = -0.8f, hi = 2.4f; for (int it = 0; it < 16; it++) { float m = 0.5f * (lo + hi); if (ext(cO, m, hO, hF).back >= lBack) lo = m; else hi = m; } cF = lo; }     // ... and 'back' room
        }
        centre(cO, cF, a1, p1);
        const SwingExtents E = ext(cO, cF, hO, hF);
        const float k = SwingMetric(a1, p1, hF, hO, startAxis);
        if (k <= 0.9f && E.hangingInside && E.out >= 0.4f && E.fwd >= 0.4f) {
            R.ok = true; R.axis1 = a1; R.plane1 = p1; R.planeHalf = hF; R.normalHalf = hO;
            R.reachIn = E.across; R.reachBack = E.back; R.reachOut = std::min(E.out, lOut); R.reachFwd = std::min(E.fwd, lFwd);
            if (scOut) *scOut = SwingScalars{ cO, cF, hO, hF, R.reachIn, R.reachOut, R.reachBack, R.reachFwd, true };
            break;
        }
        if (hO < 0.25f || hF < 0.25f) break;
        hO *= 0.97f; hF *= 0.97f;
    }
    return R;
}
// ---- v2.9 SHOULDERS ----------------------------------------------------------------------------------------------------------------------------------
// (1) CJ's breast bones (301 / 302). The game re-poses them EVERY frame for CJ only (CPed::ShoulderBoneRotation in PreRenderAfterTest): the breast bone takes the
//     upper arm's matrix, and is then turned about the CLAVICLE with half of the arm's rotation about the clavicle's X axis. That is what makes his shoulder
//     / chest skin follow the arm. A ragdoll draws its own skeleton after that and used to leave the bones rigid on the chest, so the arm turned inside a
//     frozen shoulder. This is the game's formula, ported exactly (ORDER_ZYX | SWAP_XZ Tait-Bryan: rx = -atan2(forward.z, up.z)).
static jp::Mat44 HalfPitchRel(const jp::Mat44& m) {
    const jp::Vec3 right = m.GetAxisX(), fwd = m.GetAxisY(), up = m.GetAxisZ();
    const float r21 = fwd.GetZ(), r11 = up.GetZ(), cy = std::sqrt(r11 * r11 + r21 * r21);
    float X, Y, Z;
    if (cy > 1.9073486e-6f) { X = std::atan2(right.GetY(), right.GetX()); Y = std::atan2(-right.GetZ(), cy); Z = std::atan2(r21, r11); }
    else { X = std::atan2(-fwd.GetX(), fwd.GetY()); Y = std::atan2(-right.GetZ(), cy); Z = 0.0f; }
    float rx = Z, ry = Y, rz = X;                    // SWAP_XZ
    rx = -rx; ry = -ry; rz = -rz;                    // _ORDER_NEEDS_SWAP
    rx *= 0.5f;                                      // "half its X rotation"
    // ConvertFromEulerAngles(rx, ry, rz): swap X / Z first, then negate all three
    const float ax = -rz, ay = -ry, az = -rx;
    const float sX = std::sin(ax), cX = std::cos(ax), sY = std::sin(ay), cY = std::cos(ay), sZ = std::sin(az), cZ = std::cos(az);
    float f[3][3];                                   // f[0] = right, f[1] = forward, f[2] = up  (iInd1 = 2, iInd2 = 1, iInd3 = 0)
    f[2][2] = cY * cZ;             f[2][1] = -(cX * sZ) + cZ * sX * sY;  f[2][0] = sX * sZ + cX * cZ * sY;
    f[1][2] = cY * sZ;             f[1][1] = cX * cZ + sX * sY * sZ;     f[1][0] = -(cZ * sX) + cX * sY * sZ;
    f[0][2] = -sY;                 f[0][1] = cY * sX;                    f[0][0] = cX * cY;
    return jp::Mat44(jp::Vec4(f[0][0], f[0][1], f[0][2], 0.0f), jp::Vec4(f[1][0], f[1][1], f[1][2], 0.0f), jp::Vec4(f[2][0], f[2][1], f[2][2], 0.0f), jp::Vec4(m.GetTranslation(), 1.0f));
}
// (2) The shoulder girdle. The clavicle was frozen in the pose the ragdoll started in while the arm swung through its whole range, so the shoulder tip stayed
//     put when an arm went up (it should lift and move forward) - the "awkward" shoulder. The clavicle now follows the arm like a real scapulohumeral rhythm:
//     it lifts toward the head as the arm rises above ~30 deg (up to [Shoulders] ClavicleMaxDegrees x ClavicleFollow) and swings forward / back with the reach
//     (ClavicleProtractDegrees). It turns about its own base, so the bone keeps its length; the whole arm chain is carried by the displacement of the
//     clavicle's tip, so the shoulder stays connected. Visual only - the simulation is untouched - and relative to the pose at the start (no pop).
static void ApplyShoulderRig(Rag& r, std::vector<jp::Mat44>& wn) {
    auto idx = [&](int id) { for (size_t k = 0; k < r.nodeId.size(); k++) if (r.nodeId[k] == id) return (int)k; return -1; };
    struct Side { int clav, uarm, elbow, breast; int pU, pF; } S[2] = { { 21, 22, 23, 301, P_UARM_R, P_FARM_R }, { 31, 32, 33, 302, P_UARM_L, P_FARM_L } };
    for (int s = 0; s < 2; s++) {
        const int ic = idx(S[s].clav), iu = idx(S[s].uarm), ie = idx(S[s].elbow);
        if (ic < 0 || iu < 0 || ie < 0) continue;
        jp::Vec3 right = r.drawT[kParts[S[s].pU].parent].Multiply3x3(r.frmRight[S[s].pU]), front = r.drawT[kParts[S[s].pU].parent].Multiply3x3(r.frmFront[S[s].pU]), up = r.drawT[kParts[S[s].pU].parent].Multiply3x3(r.frmUp[S[s].pU]);
        const jp::Vec3 pc = wn[ic].GetTranslation(), pu = wn[iu].GetTranslation(), pe = wn[ie].GetTranslation();
        jp::Vec3 arm = pe - pu, c0 = pu - pc;
        if (arm.Length() < 1e-3f || c0.Length() < 1e-3f || !Finite(arm) || !Finite(up)) continue;
        arm = arm.Normalized(); const float clen = c0.Length(); c0 = c0 / clen;
        const float cosT = std::max(-1.0f, std::min(1.0f, arm.Dot(-up)));
        const float theta = std::acos(cosT);                                         // elevation: 0 = hanging, 90 deg = horizontal, 180 = overhead
        const float wLift = SmoothBetween(theta, 0.5f, 2.1f);
        const float reach = std::max(-1.0f, std::min(1.0f, arm.Dot(front)));          // + forward / - back
        if (!r.rigInit) { r.clavRef[s] = wLift; r.protRef[s] = reach; }
        const float lift = std::max(-0.35f, wLift - r.clavRef[s]) * cfg.clavMax * cfg.clavFollow;
        const float prot = (reach - r.protRef[s]) * cfg.clavProtract * cfg.clavFollow;
        jp::Vec3 axL = c0.Cross(up); jp::Quat q = jp::Quat::sIdentity();
        if (axL.Length() > 0.2f) q = jp::Quat::sRotation(axL.Normalized(), lift);     // toward the head
        jp::Vec3 ch = c0 - up * c0.Dot(up); jp::Vec3 axP = ch.Cross(front);
        if (axP.Length() > 0.1f && ch.Length() > 0.3f) q = jp::Quat::sRotation(axP.Normalized(), prot) * q;   // toward the front
        jp::Vec3 c1 = q * c0 * clen;
        jp::Vec3 delta = c1 - c0 * clen;                                              // how far the clavicle's tip (= the shoulder joint) moves
        if (!Finite(delta) || delta.Length() > 0.12f) continue;
        jp::Mat44 R = jp::Mat44::sTranslation(pc) * jp::Mat44::sRotation(q) * jp::Mat44::sTranslation(-pc);
        wn[ic] = R * wn[ic];
        for (size_t k = 0; k < wn.size(); k++) if (r.ctrl[k] == S[s].pU || r.ctrl[k] == S[s].pF) wn[k].SetTranslation(wn[k].GetTranslation() + delta);
    }
    if (!r.rigInit) r.rigInit = true;
    if (r.isCJ && cfg.cjBreastBones) {
        struct B { int breast, uarm, clav; } Bs[2] = { { 302, 32, 31 }, { 301, 22, 21 } };         // the game's DoUpdate(L_BREAST, L_UPPER_ARM, L_CLAVICLE) then R
        for (const B& b : Bs) {
            const int ib = idx(b.breast), iu = idx(b.uarm), ic = idx(b.clav);
            if (ib < 0 || iu < 0 || ic < 0) continue;
            const jp::Mat44 clav = wn[ic];
            jp::Mat44 rel = clav.Inversed() * wn[iu];
            if (!Finite(rel.GetTranslation())) continue;
            wn[ib] = clav * HalfPitchRel(rel);
        }
    }
}

static bool WriteBones(Rag& r) {
    RpClump* clump = (RpClump*)PedClumpPtr(r.ped);
    if (!clump || r.W0.empty()) return false;
    jp::Mat44 delta[P_COUNT];
    for (int p = 0; p < P_COUNT; p++) delta[p] = r.drawT[p] * r.T0inv[p];
    jp::Mat44 pedInv = jp::Mat44::sIdentity();
    if (r.objectSpace) {
        jp::Mat44 pm;
        if (!PedMatrix(r.ped, pm)) return false;
        pedInv = pm.Inversed();                           // uses the ped's matrix as it is NOW (we just moved the ped)
    }
    // Keep every joint connected in the pose we write. The solver lets joints drift apart a little under load (hard hits, being pushed),
    // and every skeleton node follows its own body rigidly, so that gap shows up as stretched limbs / hands / feet. Each child body's nodes
    // are slid so that its joint lands exactly on its parent's joint (parents are always listed before their children). Only the visual
    // pose is corrected; the simulation is untouched. A gap above 0.6 m means the simulation itself is broken, so it is not hidden.
    auto xf = [](const jp::Mat44& m, const jp::Vec3& v) { return m.GetTranslation() + m.Multiply3x3(v); };
    jp::Vec3 shift[P_COUNT];
    shift[0] = jp::Vec3::sZero();
    for (int p = 1; p < P_COUNT; p++) {
        int par = kParts[p].parent;
        jp::Vec3 j0 = r.segA[p];                                              // the joint, in the pose the ragdoll started in
        jp::Vec3 onParent = xf(r.drawT[par], xf(r.T0inv[par], j0)) + shift[par];
        jp::Vec3 onChild = xf(r.drawT[p], xf(r.T0inv[p], j0));
        jp::Vec3 gap = onParent - onChild;
        shift[p] = (Finite(gap) && gap.Length() < 0.6f) ? gap : shift[par];
    }
    // wrist secondary motion (v2.7, visual only): the hand nodes (wrist / fingers / thumb) turn a little about the wrist joint, see UpdateWrists
    jp::Mat44 wristM[2]; bool wristOn[2] = { false, false };
    if (cfg.wristFlex && r.wristInit && r.nodeId.size() == r.W0.size()) {
        for (int s = 0; s < 2; s++) {
            float ang = r.wristAng[s].Length();
            if (!(ang > 1e-3f) || !std::isfinite(ang)) continue;
            int fa = s == 0 ? P_FARM_L : P_FARM_R, wid = s == 0 ? 34 : 24, wi = -1;
            for (size_t k = 0; k < r.nodeId.size(); k++) if (r.nodeId[k] == wid) { wi = (int)k; break; }
            if (wi < 0) continue;
            jp::Vec3 pivot = (delta[fa] * r.W0[wi]).GetTranslation() + shift[fa];
            jp::Vec3 axisW = r.drawT[fa].GetQuaternion() * (r.wristAng[s] / ang);              // the wrist rotation, from the forearm's frame to the world
            wristM[s] = jp::Mat44::sTranslation(pivot) * jp::Mat44::sRotation(jp::Quat::sRotation(axisW, ang)) * jp::Mat44::sTranslation(-pivot);
            wristOn[s] = true;
        }
    }
    std::vector<jp::Mat44> out(r.W0.size()), wnAll(r.W0.size());
    r.lastWorld.resize(r.W0.size());
    for (size_t k = 0; k < r.W0.size(); k++) {
        jp::Mat44 wn = delta[r.ctrl[k]] * r.W0[k];
        wn.SetTranslation(wn.GetTranslation() + shift[r.ctrl[k]]);
        if (wristOn[0] || wristOn[1]) {
            int id = r.nodeId[k], sd = (id == 34 || id == 35 || id == 36) ? 0 : (id == 24 || id == 25 || id == 26) ? 1 : -1;
            if (sd >= 0 && wristOn[sd]) wn = wristM[sd] * wn;
        }
        wnAll[k] = wn;
    }
    if (cfg.shoulderRig && r.frmOk && r.nodeId.size() == r.W0.size()) ApplyShoulderRig(r, wnAll);
    // v2.9 head dismemberment: the game scales bones 5..8 to zero when it removes a head; keep that while we draw the skeleton
    if (cfg.headDismember && !r.headGone && PedHeadRemoved(r.ped)) { r.headGone = true; Log("head removed by the game (headshot) - the head stays removed while the ragdoll draws the skeleton"); }
    const bool headOff = cfg.headDismember && r.headGone && r.nodeId.size() == r.W0.size();
    for (size_t k = 0; k < r.W0.size(); k++) {
        jp::Mat44 wn = wnAll[k];
        r.lastWorld[k] = wn;                                            // the true pose (recovery / diagnostics); the zero scale is only for the drawn matrix
        if (headOff) { int id = r.nodeId[k]; if (id >= 5 && id <= 8) wn = jp::Mat44(jp::Vec4::sZero(), jp::Vec4::sZero(), jp::Vec4::sZero(), jp::Vec4(wn.GetTranslation(), 1.0f)); }
        out[k] = r.objectSpace ? pedInv * wn : wn;
    }
    bool ok = WriteSkeleton(clump, out);
    if (ok && !out.empty()) { r.wroteOnce = true; r.lastNode0 = out[0].GetTranslation(); }
    return ok;
}

// ---- build the ragdoll from the ped's current pose. Returns nullptr (and logs why) if anything is not as expected. ----
static bool g_warnedUnsupported = false;
static Rag* StartRagdoll(CPed* ped, float duration, const CVector& velMpsIn) {
    if (!ped || FindRag(ped)) return nullptr;
    if (!kSkeletonOk || !kHasPedMatrix<CPed> || !kCanSetPos<CPed>) {
        if (!g_warnedUnsupported) { g_warnedUnsupported = true; Log("Cannot start: this SDK is missing skeleton access (%d), the ped matrix (%d) or a way to move the ped (%d). See sdk-scan.txt.", (int)kSkeletonOk, (int)kHasPedMatrix<CPed>, (int)kCanSetPos<CPed>); }
        return nullptr;
    }
    if (!kLosOk) {
        if (!g_warnedUnsupported) { g_warnedUnsupported = true; Log("Cannot start: no world line-of-sight function, so there is no way to build collision."); }
        return nullptr;
    }
    if ((int)g_rags.size() >= cfg.maxRagdolls) {                       // make room: drop the oldest dead one, else refuse
        for (size_t i = 0; i < g_rags.size(); i++) if (g_rags[i]->dead) { DestroyRag(g_rags[i]); g_rags.erase(g_rags.begin() + i); break; }
        if ((int)g_rags.size() >= cfg.maxRagdolls) return nullptr;
    }
    if (!InitJolt()) return nullptr;

    RpClump* clump = (RpClump*)PedClumpPtr(ped);
    if (!clump) return nullptr;

    // physics strength scales the push the ragdoll starts with
    jp::Vec3 vel0 = ToJ(velMpsIn) * cfg.strength;
    if (!Finite(vel0)) vel0 = jp::Vec3::sZero();
    if (vel0.Length() > cfg.maxLinVel) vel0 = vel0.Normalized() * cfg.maxLinVel;

    // 1) world positions of the bones we simulate
    CVector P[24];
    bool haveTag[24];
    auto readBones = [&]() -> bool {
        for (int i = 0; i < kNumTags; i++) {
            haveTag[i] = GetBone(ped, kTags[i], P[i]);
            // the toe bones (44 / 54) only add the feet; a model without them gets an estimated toe instead of no ragdoll at all
            if (!haveTag[i]) {
                if (kTags[i] == 44 || kTags[i] == 54) { P[i] = CVector(0, 0, 0); continue; }
                Log("bone %d could not be read", kTags[i]); return false;
            }
        }
        return true;
    };
    auto rawTag = [&](int tag) -> CVector { for (int i = 0; i < kNumTags; i++) if (kTags[i] == tag) return P[i]; return CVector(0, 0, 0); };
    auto boneDist = [&](int a, int b) -> float { CVector A = rawTag(a), B = rawTag(b); float dx = A.x - B.x, dy = A.y - B.y, dz = A.z - B.z; return std::sqrt(dx * dx + dy * dy + dz * dz); };
    // A usable pose has human bone lengths and sits on the ped. In the log many ragdolls started with EVERY bone at the same point (all
    // body parts overlapping, "gap -0.270" = the two radii): the skeleton of a ped that was not drawn yet. A ragdoll built from that has no
    // self-collision at all (every pair is "off until they separate" and they never separate) and the skin comes out as a clump.
    auto plausible = [&]() -> bool {
        CVector pp = PedPos(ped), pel = rawTag(2);
        float dx = pel.x - pp.x, dy = pel.y - pp.y, dz = pel.z - pp.z;
        return boneDist(2, 8) > 0.30f && boneDist(41, 42) > 0.18f && boneDist(42, 43) > 0.18f && boneDist(51, 52) > 0.18f &&
               boneDist(22, 23) > 0.10f && boneDist(32, 33) > 0.10f && boneDist(23, 24) > 0.08f && boneDist(33, 34) > 0.08f &&
               std::sqrt(dx * dx + dy * dy + dz * dz) < 2.5f;
    };
    if (!readBones()) return nullptr;
    if (!plausible()) {
        RefreshPedSkeleton(ped);
        if (!readBones()) return nullptr;
        if (!plausible()) {
            static int s_warn = 0;
            if (s_warn++ < 6) Log("ragdoll skipped: this ped's skeleton is not a valid pose (bones collapsed or far from the ped - not drawn yet?)");
            return nullptr;
        }
    }
    auto tagPos = [&](int tag) -> CVector { for (int i = 0; i < kNumTags; i++) if (kTags[i] == tag) return P[i]; return CVector(0, 0, 0); };

    // 2) the skeleton matrices, and which space they are stored in (decided by measuring, not assumed)
    std::vector<jp::Mat44> nodes;
    if (!ReadSkeleton(clump, nodes) || nodes.size() < 12) { Log("skeleton matrices could not be read"); return nullptr; }
    jp::Mat44 pedM;
    if (!PedMatrix(ped, pedM)) { Log("ped matrix could not be read"); return nullptr; }
    float errWorld = 0.0f, errObject = 0.0f;
    int errCount = 0;
    for (int i = 0; i < kNumTags; i++) {
        if (!haveTag[i]) continue;
        errCount++;
        float bw = 1e9f, bo = 1e9f;
        jp::Vec3 target = ToJ(P[i]);
        for (const jp::Mat44& m : nodes) {
            float dw = (m.GetTranslation() - target).Length();
            float dobj = ((pedM * m).GetTranslation() - target).Length();
            if (dw < bw) bw = dw;
            if (dobj < bo) bo = dobj;
        }
        errWorld += bw; errObject += bo;
    }
    errWorld /= (float)std::max(1, errCount); errObject /= (float)std::max(1, errCount);
    bool objectSpace = errObject < errWorld;
    float bestErr = objectSpace ? errObject : errWorld;
    if (bestErr > 0.08f) { Log("skeleton space check failed: average error world=%.3f m, object=%.3f m (need < 0.08). Ragdoll not started.", errWorld, errObject); return nullptr; }

    // estimated toes: 15 cm in front of the ankle, in the ped's facing direction
    for (int i = 0; i < kNumTags; i++) if (!haveTag[i]) {
        CVector ank = tagPos(kTags[i] == 44 ? 43 : 53);
        jp::Vec3 f = pedM.GetAxisY();
        if (f.Length() < 1e-3f) f = jp::Vec3(0, 1, 0);
        f = f.Normalized();
        P[i] = CVector(ank.x + f.GetX() * 0.15f, ank.y + f.GetY() * 0.15f, ank.z + f.GetZ() * 0.15f);
        Logv("toe bone %d missing - estimated", kTags[i]);
    }

    // 3) segments for each body
    jp::Vec3 segA[P_COUNT], segB[P_COUNT];
    for (int p = 0; p < P_COUNT; p++) {
        segA[p] = ToJ(tagPos(kParts[p].tagA));
        segB[p] = ToJ(tagPos(kParts[p].tagB));
        // The head, the hands and the feet reach further than their last bone (skull above the head bone, fingers past the hand bone, shoe
        // past the toe bone). The capsule is extended to cover that, so skin does not poke through floors and walls or into the chest.
        float ext = (p == P_HEAD) ? 0.12f : (p == P_FARM_L || p == P_FARM_R) ? 0.08f : (p == P_FOOT_L || p == P_FOOT_R) ? 0.06f : 0.0f;
        if (ext > 0.0f) { jp::Vec3 d = (segB[p] - segA[p]); if (d.Length() > 1e-4f) segB[p] = segB[p] + d.Normalized() * ext; else segB[p] = segB[p] + jp::Vec3(0, 0, ext); }
        jp::Vec3 d = segB[p] - segA[p];
        if (d.Length() < 0.06f) segB[p] = segA[p] + (d.Length() > 1e-4f ? d.Normalized() : jp::Vec3(0, 0, -1)) * 0.06f;
    }

    // The animation pose can put feet / hands / the head slightly BELOW the ground (lying or crouched poses). Bodies that start under the
    // one-sided ground mesh fall through it and stay underground, so the starting pose is lifted just enough to clear the real ground.
    // Only upward-facing ground within 0.5 m of a body part counts (a ceiling or a roof above the ped is never mistaken for ground).
    jp::Vec3 segA0[P_COUNT], segB0[P_COUNT];                  // the pose exactly as animated (the skeleton snapshot is taken from this)
    for (int p = 0; p < P_COUNT; p++) { segA0[p] = segA[p]; segB0[p] = segB[p]; }
    float lift = 0.0f;
    {
        CVector gh, gn;
        for (int p = 0; p < P_COUNT; p++) for (int e = 0; e < 2; e++) {
            jp::Vec3 pt = e ? segB[p] : segA[p];
            float rad = PartRad(p);
            if (!Los(CVector(pt.GetX(), pt.GetY(), pt.GetZ() + 0.6f), CVector(pt.GetX(), pt.GetY(), pt.GetZ() - 1.5f), gh, gn, ped)) continue;
            if (gn.z < 0.6f) continue;
            float deficit = gh.z - (pt.GetZ() - rad);
            if (deficit > 0.0f && deficit < 0.5f && deficit > lift) lift = deficit;
        }
    }
    if (lift > 0.002f) {
        for (int p = 0; p < P_COUNT; p++) { segA[p] += jp::Vec3(0, 0, lift); segB[p] += jp::Vec3(0, 0, lift); }
        Logv("starting pose was %.3f m into the ground - lifted", lift);
    }

    float massSum = 0.0f;
    for (int p = 0; p < P_COUNT; p++) massSum += kParts[p].mass;
    float massScale = cfg.totalMass / massSum;

    // the ped's own axes: forward is the matrix 'up' vector in GTA, right is the matrix 'right' vector
    jp::Vec3 pedFwd = pedM.GetAxisY(), pedRight = pedM.GetAxisX();
    if (pedFwd.Length() < 1e-3f || pedRight.Length() < 1e-3f) { pedFwd = jp::Vec3(0, 1, 0); pedRight = jp::Vec3(1, 0, 0); }
    pedFwd = pedFwd.Normalized(); pedRight = pedRight.Normalized();

    // 4) bodies
    Rag* r = new Rag();
    if (((uintptr_t)r & 15u) != 0u) {                         // 32-bit heaps are not always 16-byte aligned; SSE math would crash on this
        Log("memory for a ragdoll is not 16-byte aligned (%p) - refusing to start rather than risk a crash", (void*)r);
        delete r; g_failed = true; return nullptr;
    }
    r->isCJ = cfg.cjProfile && PedIsCJ(ped);
    r->groupId = ++g_nextGroup;
    if (g_nextGroup >= 0x7fffffffu) g_nextGroup = 0;
    // Self-collision: joint neighbours never collide; a pair that already overlaps in the starting pose is off only until it separates.
    r->filter = new RagGroupFilter();
    for (int i = 0; i < P_COUNT; i++) for (int j = i + 1; j < P_COUNT; j++) {
        bool off = TreeDist(i, j) <= 1, temp = false;
        if (!off) {
            float gap = SegSegDist(segA0[i], segB0[i], segA0[j], segB0[j]) - (kParts[i].radius + kParts[j].radius) * cfg.radiusScale;
            if (gap < 0.03f) { off = true; temp = true; Logv("parts %s / %s overlap at the start pose (gap %.3f) - off until they separate", kParts[i].name, kParts[j].name, gap); }
        }
        if (off) { r->filter->noCollide[i] |= (uint16_t)(1u << j); r->filter->noCollide[j] |= (uint16_t)(1u << i); }
        if (temp) { r->pending[i] |= (uint16_t)(1u << j); r->pending[j] |= (uint16_t)(1u << i); }
    }
    jp::BodyInterface& bi = g_phys->GetBodyInterface();
    jp::Body* bodies[P_COUNT] = {};
    bool fail = false;
    for (int p = 0; p < P_COUNT && !fail; p++) {
        jp::Vec3 ab = segB[p] - segA[p];
        float len = ab.Length();
        float rad = PartRad(p);
        float half = len * 0.5f - rad; if (half < 0.01f) half = 0.01f;
        jp::Vec3 center = (segA[p] + segB[p]) * 0.5f;
        jp::Quat rot = QuatFromYAxis(ab);
        jp::BodyCreationSettings bcs(new jp::CapsuleShape(half, rad), jp::RVec3(center), rot, jp::EMotionType::Dynamic, Layers::MOVING);
        bcs.mFriction = cfg.friction;
        bcs.mRestitution = cfg.restitution;
        bcs.mLinearDamping = cfg.linDamp;
        bcs.mAngularDamping = cfg.angDamp;
        bcs.mMaxLinearVelocity = cfg.maxLinVel;
        bcs.mUserData = (uint64_t)(uintptr_t)r | 3u;      // contact events: which ragdoll
        bcs.mNumVelocityStepsOverride = 20; bcs.mNumPositionStepsOverride = 8;      // stiffer joints under impacts (cars, falls): less stretching
        bcs.mMaxAngularVelocity = 30.0f;
        if (p == P_UARM_L || p == P_UARM_R || p == P_FARM_L || p == P_FARM_R) bcs.mInertiaMultiplier = cfg.limbInertia;     // arms are very light: a bigger inertia keeps the solver from spinning / jittering them
        bcs.mAllowSleeping = false;      // a sleeping island keeps a limb frozen wherever it was; the ragdoll's own rest logic ends the simulation
        bcs.mCollisionGroup = jp::CollisionGroup(r->filter.GetPtr(), (jp::CollisionGroup::GroupID)r->groupId, (jp::CollisionGroup::SubGroupID)p);
        if (cfg.linearCast) bcs.mMotionQuality = jp::EMotionQuality::LinearCast;
        bcs.mOverrideMassProperties = jp::EOverrideMassProperties::CalculateInertia;
        r->mass[p] = kParts[p].mass * massScale;
        bcs.mMassPropertiesOverride.mMass = r->mass[p];
        bodies[p] = bi.CreateBody(bcs);
        if (!bodies[p]) { fail = true; break; }
        r->body[p] = bodies[p]->GetID();
        r->T0inv[p] = jp::Mat44::sRotationTranslation(rot, center - jp::Vec3(0, 0, lift)).Inversed();      // rest = the animated pose, so the written pose includes the lift
        r->segA[p] = segA0[p]; r->segB[p] = segB0[p];
        r->localA[p] = XfPoint(r->T0inv[p], segA0[p]); r->localB[p] = XfPoint(r->T0inv[p], segB0[p]);
        r->anchorOnParent[p] = p > 0 ? XfPoint(r->T0inv[kParts[p].parent], segA0[p]) : segA0[p];
    }
    if (fail) { Log("out of Jolt bodies while creating a ragdoll"); DestroyRag(r); return nullptr; }

    // which way is the chest facing? (sign fixed from the pose the ped has right now, then tracked by the bodies)
    jp::Vec3 bodyFront = pedFwd;                 // the chest's front direction (used for the elbow / knee hinge planes)
    {
        jp::Vec3 lat0 = segA[P_UARM_L] - segA[P_UARM_R], up0 = segA[P_HEAD] - segA[P_PELVIS];
        jp::Vec3 f0 = lat0.Cross(up0);
        float dotFwd = f0.Dot(pedFwd);
        // The ped heading says nothing when the ragdoll starts lying down (the chest then faces up / down, not along the heading). In that
        // case use how the joints are bent: elbows fold toward the front of the body, knees toward the back.
        if (f0.Length() > 1e-6f && std::fabs(dotFwd) < 0.4f * f0.Length()) {
            auto dir = [&](int pp) { jp::Vec3 d = segB[pp] - segA[pp]; return d.Length() > 1e-4f ? d.Normalized() : jp::Vec3(0, 0, 0); };
            jp::Vec3 e = (dir(P_FARM_L) - dir(P_UARM_L)) + (dir(P_FARM_R) - dir(P_UARM_R)) - (dir(P_CALF_L) - dir(P_THIGH_L)) - (dir(P_CALF_R) - dir(P_THIGH_R));
            if (e.Length() > 0.2f) dotFwd = f0.Dot(e);
        }
        // The feet always point to the front of the body: that is a reliable front direction even when the ragdoll starts lying / in the air
        // with straight limbs (the heuristics above then had no bend to read and picked a RANDOM sign, which flipped every elbow / knee plane:
        // knees bent forward, arms bent backward).
        {
            int i44 = -1, i54 = -1;
            for (int i = 0; i < kNumTags; i++) { if (kTags[i] == 44) i44 = i; if (kTags[i] == 54) i54 = i; }
            jp::Vec3 spine = up0.Length() > 1e-4f ? up0.Normalized() : jp::Vec3(0, 0, 1);
            jp::Vec3 ft = (segB0[P_FOOT_L] - segA0[P_FOOT_L]) + (segB0[P_FOOT_R] - segA0[P_FOOT_R]);
            ft = ft - spine * ft.Dot(spine);
            if (i44 >= 0 && i54 >= 0 && haveTag[i44] && haveTag[i54] && ft.Length() > 0.05f && f0.Length() > 1e-6f) dotFwd = f0.Dot(ft);
        }
        r->frontSign = dotFwd >= 0.0f ? 1.0f : -1.0f;
        { jp::Vec3 bf = f0 * r->frontSign; if (bf.Length() > 1e-6f) bodyFront = bf.Normalized(); }
    }

    // the body's own lateral axis (left shoulder - right shoulder, made perpendicular to the front): the hips, spine, neck and feet use the
    // body's front / side axes, not the ped's world heading. With the heading the hip limits were wrong whenever the ragdoll started lying,
    // rolling or in the air (animation triggers, deaths, being hit) and the legs crossed / twisted.
    jp::Vec3 bodyRight = segA[P_UARM_L] - segA[P_UARM_R];
    bodyRight = bodyRight - bodyFront * bodyRight.Dot(bodyFront);
    bodyRight = bodyRight.Length() > 1e-3f ? bodyRight.Normalized() : pedRight;

    jp::Vec3 bodyUp = segA[P_HEAD] - segA[P_PELVIS];       // spine direction: elbows bend toward it, knees away from it when the limb points along the body front
    bodyUp = bodyUp.Length() > 1e-3f ? bodyUp.Normalized() : jp::Vec3(0, 0, 1);
    // the body's own right-hand direction = front x up. The front comes from the feet (reliable even when the ragdoll starts lying / in the air),
    // so this is right whichever way the model's left / right bones are named.
    r->anatRight = bodyFront.Cross(bodyUp);
    r->anatRight = r->anatRight.Length() > 1e-3f ? r->anatRight.Normalized() : pedRight;
    r->latSign = (segA[P_THIGH_R] - segA[P_THIGH_L]).Dot(r->anatRight) >= 0.0f ? 1.0f : -1.0f;
    // v2.9: anatomical frames (right / front / up) of the limbs that are limited by ANGLE, stored in the PARENT body's own space so they follow it
    {
        jp::Vec3 uF = bodyFront.Length() > 1e-3f ? bodyFront.Normalized() : pedFwd;
        jp::Vec3 uU = bodyUp - uF * bodyUp.Dot(uF); uU = uU.Length() > 1e-3f ? uU.Normalized() : jp::Vec3(0, 0, 1);
        jp::Vec3 uR = uF.Cross(uU); uR = uR.Length() > 1e-3f ? uR.Normalized() : r->anatRight;
        for (int p : { P_UARM_L, P_UARM_R, P_THIGH_L, P_THIGH_R }) {
            int par = kParts[p].parent;
            r->frmRight[p] = r->T0inv[par].Multiply3x3(uR).Normalized();
            r->frmFront[p] = r->T0inv[par].Multiply3x3(uF).Normalized();
            r->frmUp[p]    = r->T0inv[par].Multiply3x3(uU).Normalized();
        }
        r->frmOk = true;
    }
    // 5) joints (all in world space; the rest pose is the ped's current pose)
    const float kPi = 3.14159265f;
    const float kHipBack = cfg.hipBack;          // how far a thigh may swing behind the body line (hip extension), radians ([JointLimits] HipBackDegrees)
    for (int p = 1; p < P_COUNT; p++) {
        PartDef d = kParts[p];
        if (d.hingeDir < 0) { d.flexLo = -cfg.kneeHyper;  d.flexHi = cfg.kneeMaxFlex; }      // [JointLimits] knee / elbow range (defaults = the old table values)
        else if (d.hingeDir > 0) { d.flexLo = -cfg.elbowHyper; d.flexHi = cfg.elbowMaxFlex; }
        const bool isArm = (p == P_UARM_L || p == P_UARM_R), isThigh = (p == P_THIGH_L || p == P_THIGH_R);
        const int other = isArm ? (p == P_UARM_L ? P_UARM_R : P_UARM_L) : (p == P_THIGH_L ? P_THIGH_R : P_THIGH_L);
        float fr = cfg.jointFriction * cfg.jointStiffness;
        if (isThigh) { d.twistLo = -cfg.hipTwist; d.twistHi = cfg.hipTwist; }                // v2.9 [JointLimits] HipTwistDegrees
        if (r->isCJ && isArm) {                  // CJ profile: less twist / swing and more joint friction in the upper arms
            d.twistLo = -cfg.cjArmTwist; d.twistHi = cfg.cjArmTwist;
            d.cone *= cfg.cjArmCone; d.plane *= cfg.cjArmPlane;
            fr *= cfg.cjArmFriction;
        }
        jp::Vec3 axis = (segB[p] - segA[p]).Normalized();
        jp::Vec3 pdir = (segB[d.parent] - segA[d.parent]).Normalized();
        jp::TwoBodyConstraint* c = nullptr;
        if (d.hingeDir != 0) {
            // ANATOMICAL HINGE FRAME (v2.7).
            // The old code decided the sign of the hinge axis with `ax x pdir . front`: that is only right while the thigh / upper arm points
            // BELOW the horizontal. With the thigh raised past 90 degrees (kicks, climbing, high knees, crouches, hits, falls - exactly the poses a
            // ragdoll starts from) the test flipped the axis: the hinge limits became [0, 180] degrees the WRONG way, so the knee could fold 180 degrees
            // forward and could not straighten. Now the axis is defined by the anatomy and never by a world / front test:
            //   * a straight (or nearly straight) joint uses the body's own lateral axis (front x up) carried along with the parent bone by the
            //     shortest rotation from 'hanging down' to its current direction: knee = minus lateral (the shin swings BACK), elbow = plus lateral
            //     (the forearm swings to the FRONT). This stays well defined for any hip / shoulder angle.
            //   * a clearly bent joint uses the plane it is already bent in; positive flexion is the way it is bent (an animation never bends a knee
            //     the wrong way). If that plane disagrees with the anatomical axis the pose is a hyper-extension: the anatomical axis is used and
            //     the joint starts with a negative angle.
            jp::Vec3 down = -bodyUp;
            jp::Vec3 a0 = r->anatRight * (float)d.hingeDir;
            a0 = a0 - down * a0.Dot(down);
            a0 = a0.Length() > 1e-3f ? a0.Normalized() : pedRight * (float)d.hingeDir;
            jp::Vec3 aStraight = a0;
            if (pdir.Dot(down) > -0.985f) aStraight = (jp::Quat::sFromTo(down, pdir) * a0).Normalized();
            jp::Vec3 ax = aStraight;
            jp::Vec3 bendN = pdir.Cross(axis);
            if (bendN.Length() > 0.25f) {
                jp::Vec3 cand = bendN.Normalized();
                if (cand.Dot(aStraight) > -0.3f) ax = cand;
                else Logv("joint %s: the bend plane disagrees with the anatomical axis (dot %.2f) - hyper-extended start pose, anatomical axis used", d.name, cand.Dot(aStraight));
            }
            // how far is this joint already bent, about that axis?
            jp::Vec3 a1 = pdir - ax * pdir.Dot(ax), a2 = axis - ax * axis.Dot(ax);
            float phi0 = 0.0f;
            if (a1.Length() > 0.1f && a2.Length() > 0.1f) phi0 = std::atan2(ax.Dot(a1.Cross(a2)), a1.Dot(a2));
            if (phi0 < d.flexLo - 0.05f) Logv("joint %s starts hyper-extended by %.1f deg (limits let it flex back into range)", d.name, (d.flexLo - phi0) * 57.2958f);
            jp::HingeConstraintSettings hs;
            hs.mSpace = jp::EConstraintSpace::WorldSpace;
            hs.mPoint1 = hs.mPoint2 = jp::RVec3(segA[p]);
            hs.mHingeAxis1 = hs.mHingeAxis2 = ax;
            hs.mNormalAxis1 = hs.mNormalAxis2 = ax.GetNormalizedPerpendicular();
            hs.mLimitsMin = std::max(-kPi, std::min(0.0f, d.flexLo * cfg.limitScale - phi0));
            hs.mLimitsMax = std::min(kPi, std::max(0.0f, d.flexHi * cfg.limitScale - phi0));
            hs.mMaxFrictionTorque = fr;
            c = hs.Create(*bodies[d.parent], *bodies[p]);
        } else {
            jp::Vec3 plane = bodyFront - axis * bodyFront.Dot(axis);           // swing 'plane' axis = the body's front direction
            if (plane.Length() < 0.2f) plane = bodyRight - axis * bodyRight.Dot(axis);
            if (plane.Length() < 0.1f) plane = axis.GetNormalizedPerpendicular();
            plane = plane.Normalized();
            jp::SwingTwistConstraintSettings sc;
            sc.mSpace = jp::EConstraintSpace::WorldSpace;
            sc.mPosition1 = sc.mPosition2 = jp::RVec3(segA[p]);
            // Shoulders. The swing cone is symmetric around the cone centre, so with the centre ON the hanging arm the arm could swing as far
            // into the body (or behind the back) as away from it. The centre is moved so that the arm can still go up / out / forward almost
            // freely but can only come in until it touches the side and only go back about 50 degrees (a real shoulder), which also stops the
            // upper arm being flung out behind the back (that showed the bare end of the shoulder skin). Body 1 = chest owns the cone centre,
            // body 2 = arm; the centre is moved by ONE minimal rotation, so no twist is added. The cone axes are the body's own front / side
            // directions (not the ped heading), so this also holds when the ragdoll starts lying down.
            jp::Vec3 axis1 = axis, plane1 = plane, plane2 = plane;
            float coneN = std::min(d.cone * cfg.limitScale, 3.0f), planeN = std::min(d.plane * cfg.limitScale, 3.0f);
            // v2.9 ANATOMICAL SWING RANGES for the shoulders and the hips.
            // Jolt's swing limit is ONE ellipse around a cone centre. v2.8 chose the cone's half-angles from a fixed table (arms 97 x 72 deg) and moved the centre
            // so the limb "could still go back about 37 deg" - but the half-angles stayed, so the range on the far side was 2 x half-angle minus the near-side
            // room and the START pose had to be squeezed into the ellipse by shrinking the centre offset: the real back / across-the-body room grew to ~52 deg
            // and the hip could swing 56 deg out. Now the four ranges are inputs (out / in / forward / back, [JointLimits] ...Degrees), the two TIGHT ones
            // (back and across the body) are exact on the principal axes, and the half-angles are the largest ones for which the start pose is still inside
            // the ellipse - so the far side (out / forward) is only as wide as the geometry allows. The ranges are measured from 'hanging' (the pose the
            // limb has at rest), whatever pose the ragdoll starts in; a start pose outside a range widens that range just enough to contain it.
            if (isArm || isThigh) {
                jp::Vec3 down = segA[P_PELVIS] - segA[P_HEAD];
                jp::Vec3 outw = segA[p] - segA[other];
                jp::Vec3 front = (segA[P_UARM_L] - segA[P_UARM_R]).Cross(segA[P_HEAD] - segA[P_PELVIS]) * r->frontSign;
                if (down.Length() > 1e-3f && outw.Length() > 1e-3f && front.Length() > 1e-6f) {
                    down = down.Normalized();
                    outw = outw - down * outw.Dot(down);
                    front = front - down * front.Dot(down);
                    jp::Vec3 pf = front - axis * front.Dot(axis);
                    if (outw.Length() > 1e-3f && front.Length() > 1e-3f && pf.Length() > 0.2f) {
                        outw = outw.Normalized(); front = front.Normalized();
                        plane2 = plane1 = pf.Normalized();
                        float lIn, lOut, lFwd, lBack;
                        if (isArm) { lIn = cfg.shoulderIn; lOut = cfg.shoulderOut; lFwd = cfg.shoulderFwd; lBack = cfg.shoulderBack;
                                     if (r->isCJ) { lOut *= cfg.cjArmPlane; lFwd *= cfg.cjArmCone; } }          // CJ profile: less reach
                        else       { lIn = cfg.hipIn; lOut = cfg.hipOut; lFwd = cfg.hipFwd; lBack = kHipBack; }
                        lOut = std::min(lOut * cfg.limitScale, 3.05f); lFwd = std::min(lFwd * cfg.limitScale, 3.05f);
                        const float abd0 = std::atan2(axis.Dot(outw),  axis.Dot(down));       // how far out / forward the limb already is, from hanging
                        const float fwd0 = std::atan2(axis.Dot(front), axis.Dot(down));
                        const float mg = 0.08f;
                        lIn = std::max(lIn, -abd0 + mg); lOut = std::max(lOut, abd0 + mg);       // a start pose outside a range widens it just enough
                        lBack = std::max(lBack, -fwd0 + mg); lFwd = std::max(lFwd, fwd0 + mg);
                        SwingDesign sd = DesignSwing(down, outw, front, axis, lIn, lOut, lBack, lFwd, isArm);
                        if (sd.ok) {
                            axis1 = sd.axis1; plane1 = sd.plane1;
                            {   // body 2's plane axis: plane1 carried by the shortest-arc rotation axis1 -> axis, so the start pose has ZERO twist
                                jp::Vec3 ar = axis1.Cross(axis); float s = ar.Length(), c = axis1.Dot(axis);
                                plane2 = (s > 1e-6f) ? jp::Mat44::sRotation(ar / s, std::atan2(s, c)).Multiply3x3(plane1) : plane1;
                                plane2 = plane2.Normalized();
                            }
                            planeN = std::min(sd.planeHalf, 3.0f); coneN = std::min(sd.normalHalf, 3.0f);
                            r->limIn[p] = sd.reachIn; r->limOut[p] = sd.reachOut; r->limBack[p] = sd.reachBack; r->limFwd[p] = sd.reachFwd;
                        } else { r->limIn[p] = lIn; r->limOut[p] = lOut; r->limBack[p] = lBack; r->limFwd[p] = lFwd; }
                        r->limSide[p] = outw.Dot(r->anatRight) >= 0.0f ? 1.0f : -1.0f;
                        Logv("joint %s swing ranges from hanging: across %.0f out %.0f back %.0f forward %.0f deg (asked %.0f / %.0f / %.0f / %.0f, start pose %.0f out %.0f forward, %s)", d.name, r->limIn[p] * 57.2958f, r->limOut[p] * 57.2958f, r->limBack[p] * 57.2958f, r->limFwd[p] * 57.2958f, lIn * 57.2958f, lOut * 57.2958f, lBack * 57.2958f, lFwd * 57.2958f, abd0 * 57.2958f, fwd0 * 57.2958f, sd.ok ? "designed" : "FALLBACK: generic cone");
                    }
                }
            }
            sc.mTwistAxis1 = axis1; sc.mTwistAxis2 = axis;
            sc.mPlaneAxis1 = plane1; sc.mPlaneAxis2 = plane2;
            if (isArm || isThigh) { sc.mNumVelocityStepsOverride = 40; sc.mNumPositionStepsOverride = 16; }      // v2.9: the limb roots now have real, tight limits - solve them harder under impacts
            sc.mNormalHalfConeAngle = coneN;
            sc.mPlaneHalfConeAngle = planeN;
            sc.mTwistMinAngle = std::max(d.twistLo * cfg.limitScale, -3.0f);
            sc.mTwistMaxAngle = std::min(d.twistHi * cfg.limitScale, 3.0f);
            sc.mMaxFrictionTorque = fr;
            c = sc.Create(*bodies[d.parent], *bodies[p]);
        }
        r->joint[p] = c;
    }

    // 6) skeleton snapshot: every node in world space + which body moves it (nearest body segment; children win ties)
    r->objectSpace = objectSpace;
    r->W0.resize(nodes.size());
    r->ctrl.assign(nodes.size(), 0);
    for (size_t k = 0; k < nodes.size(); k++) {
        r->W0[k] = objectSpace ? pedM * nodes[k] : nodes[k];
        jp::Vec3 wp = r->W0[k].GetTranslation();
        float dmin = 1e9f;
        float dist[P_COUNT];
        for (int p = 0; p < P_COUNT; p++) { dist[p] = DistToSegment(wp, segA0[p], segB0[p]); if (dist[p] < dmin) dmin = dist[p]; }
        int best = 0;
        for (int p = 0; p < P_COUNT; p++) if (dist[p] <= dmin + 0.002f) best = p;
        r->ctrl[k] = best;
    }
    // Bones that have no body of their own are tied to the body they belong to by BONE TAG, not by "nearest segment". The clavicles
    // (21/31) sit between the neck and the shoulder and "nearest" sometimes hung them on the upper arm, so the shoulder skin twisted with
    // every arm movement. Same for the hands (25/35), the extra head bones (6/7) and the toes (44/54). Only tags every ped skeleton has.
    {
        static const struct { int tag, part; } kBind[] = {
            { 1, P_PELVIS }, { 4, P_CHEST }, { 21, P_CHEST }, { 31, P_CHEST }, { 6, P_HEAD }, { 7, P_HEAD },
            { 25, P_FARM_R }, { 35, P_FARM_L }, { 44, P_FOOT_L }, { 54, P_FOOT_R } };
        for (const auto& bnd : kBind) {
            CVector bp;
            if (!GetBone(ped, bnd.tag, bp)) continue;
            jp::Vec3 t = ToJ(bp);
            float bd = 1e9f; size_t bk = 0;
            for (size_t k = 0; k < r->W0.size(); k++) { float dd = (r->W0[k].GetTranslation() - t).Length(); if (dd < bd) { bd = dd; bk = k; } }
            if (bd < 0.03f) r->ctrl[bk] = bnd.part;
        }
    }
    // Bone-tag based assignment (overrides the geometry guess wherever the tag is known) + parent indices for the hierarchical blend.
    r->nodeId.clear(); r->nodeParent.clear(); r->hierOk = false;
    {
        std::vector<int> ids, par;
        if (ReadNodeIds(clump, ids, par) && ids.size() == nodes.size()) {
            int byId = 0, byGeo = 0;
            for (size_t k = 0; k < ids.size(); k++) {
                int part = PartForNodeId(ids[k]);
                if (part >= 0) { r->ctrl[k] = part; byId++; } else byGeo++;
            }
            // parents by bone tag (the push / pop flag walk did not match this skeleton: "node parents NOT verified"). Any parent choice gives the
            // exact ragdoll pose at the start and the exact animation pose at the end of the blend; the parent only shapes the in-between.
            auto idxOf = [&](int id) { for (size_t k = 0; k < ids.size(); k++) if (ids[k] == id) return (int)k; return -1; };
            par.assign(ids.size(), -1);
            for (size_t k = 0; k < ids.size(); k++) par[k] = ids[k] == 0 ? -1 : idxOf(ParentIdOf(ids[k]));
            r->hierOk = true;
            r->nodeId = ids; r->nodeParent = par;
            r->headIdx = idxOf(4); r->faceIdx[0] = idxOf(5); r->faceIdx[1] = idxOf(6); r->faceIdx[2] = idxOf(7); r->faceIdx[3] = idxOf(8);
            if (r->headIdx >= 0 && r->W0.size() == ids.size())
                for (int q = 0; q < 4; q++) {
                    int k = r->faceIdx[q];
                    r->faceParent[q] = k >= 0 ? par[k] : -1;
                    if (k >= 0 && r->faceParent[q] >= 0) r->faceLocal[q] = r->W0[r->faceParent[q]].Inversed() * r->W0[k];     // relative to the node's real parent
                    else r->faceIdx[q] = -1;
                }
            int checks = (int)ids.size();
            static bool s_logged = false;
            if (!s_logged) {
                s_logged = true;
                Log("skeleton: %zu nodes, %d assigned by bone tag, %d by geometry; per-joint get-up blend %s (%d nodes)", ids.size(), byId, byGeo, r->hierOk ? "ON, parents from bone tags" : "OFF", checks);
            }
        }
    }
    r->lastWorld = r->W0;

    // 7) ped state
    r->ped = ped;
    r->clump = (void*)clump;
    r->dead = ped->m_fHealth <= 0.0f;
    r->duration = duration;
    r->startSpeed = vel0.Length();
    r->savedCollision = PedCollision(ped);
    r->savedHierarchyLock = PedHierarchyLocked(ped);
    r->savedVisible = PedVisible(ped);
    // Freeze GTA's animation-hierarchy update while Jolt owns the pose. Plugin-SDK's
    // CEntity::UpdateRpHAnim() explicitly checks this flag before calling
    // RpHAnimHierarchyUpdateMatrices().
    LockPedHierarchy(ped, true);
    SetPedVisible(ped, true);
    // GTA ped position is not the pelvis. Preserve the original origin-to-pelvis offset;
    // moving the entity origin directly onto the pelvis makes the model sink/cull.
    CVector pedOrigin = PedPos(ped);
    CVector pelvis0 = ToC(segA0[P_PELVIS]);
    r->pedToPelvis = CVector(pedOrigin.x - pelvis0.x, pedOrigin.y - pelvis0.y, pedOrigin.z - pelvis0.z);
    r->lastPos = pedOrigin;
    { jp::Vec3 ch = segB[P_CHEST] - segA[P_PELVIS]; float hl = std::sqrt(ch.GetX() * ch.GetX() + ch.GetY() * ch.GetY()); r->heading = hl > 0.05f ? std::atan2(-ch.GetX(), ch.GetY()) : 0.0f; }

    // 8) collision mesh first (so nothing falls through on frame 1), then add everything
    {
        jp::Vec3 ahead(vel0.GetX() * 0.15f, vel0.GetY() * 0.15f, 0.0f);        // centre the first ground patch where a fast ragdoll is going
        if (ahead.Length() > 3.0f) ahead = ahead.Normalized() * 3.0f;
        RebuildTerrain(*r, ToC(segA[P_PELVIS] + ahead), std::min(2.2f, 1.0f + vel0.Length() / 12.0f));
    }
    for (int p = 0; p < P_COUNT; p++) bi.AddBody(r->body[p], jp::EActivation::Activate);
    for (int p = 1; p < P_COUNT; p++) if (r->joint[p].GetPtr()) g_phys->AddConstraint(r->joint[p].GetPtr());
    r->constraintsAdded = true;
    ApplyPush(*r, vel0, 1.0f, true);
    // active ragdoll: a ped pushed hard gets a longer window to stagger / brace than one that just dropped; a violent start (car hit) stuns the controllers briefly
    r->activeT = cfg.arSeconds * std::clamp(r->startSpeed / 4.0f, 0.25f, 1.0f);
    r->suppress = std::clamp((r->startSpeed - 4.0f) / (cfg.arStunSpeed * 2.0f), 0.0f, 0.85f);
    r->sinceHit = 0.0f;                       // each part gets its own share of the start velocity and a fast push tips the body over

    // Keep the ped visible to the game's line-of-sight tests (06BD / 86BD "actor 1", bullets, melee): its collision stays ON, but the game's
    // own physics may not move it (the ragdoll owns the position). If this SDK cannot set the physics flags, collision is switched off as before.
    if (cfg.ragdollTargetable && r->savedCollision) {
        r->savedPhys = PedPhysFlags(ped);
        SetPedPhysFlags(ped, r->savedPhys | 0x4u | 0x10u | 0x20u | 0x40000u);     // no collision force / turn force / move force, collision proof (no infinite mass: it would shove standing peds)
        r->physTouched = true;
    } else SetPedCollision(ped, false);
    r->prevHealth = ped->m_fHealth;
    SetPedVel(ped, CVector(0, 0, 0));
    g_rags.push_back(r);
    if (r->startSpeed > 10.0f && ped->m_fHealth > 0.0f) RagVoice(*r, true);        // violently thrown
    Log("ragdoll started (%s, reason: %s, skeleton space: %s, %zu skeleton nodes, avg bone error %.3f m, start speed %.1f m/s)", r->dead ? "dead ped" : "live ped", g_why, objectSpace ? "ped-relative" : "world", nodes.size(), bestErr, r->startSpeed);
    return r;
}

// ---- legacy recovery: put a living ped back on its feet where the ragdoll ended (used when GetUp=0 or get-up cannot run) ----
// ====================================================================================================================================================
// v2.9 RECOVERY SYSTEM (replaces the v2.5 - v2.8 get-up code completely)
// ----------------------------------------------------------------------------------------------------------------------------------------------------
// What the old code did wrong, found by reading the game's own code (CPed::PreRenderAfterTest, RpAnimBlendClumpUpdateAnimations, FrameUpdateCallBack*):
//  * it cross-faded against a node tree it could not verify, and trusted every matrix it read back from the game. A bone matrix that is not a valid rigid
//    transform (NaN, a collapsed / zero scale - what the game itself produces for a bone no animation drives, or when it removes a head) was blended and written
//    as it was; the skinned face then collapses onto that bone - the jaw / brows disappear;
//  * it restored the hierarchy lock that happened to be set when the ragdoll started (for CJ the game itself sets it every frame after its animation update);
//  * it forced the blend amount of duplicate facial clips to ZERO.
// The new system:
//  1. ORIENTATION: face-up / face-down is decided from the chest AND the pelvis (a twisted torso no longer flips the choice), with a dead band, and the lying
//     axis is taken from the spine;
//  2. HAND-OVER: physics is released, the skeleton is handed back with an explicit state (hierarchy unlocked, collision / physics flags / visibility restored,
//     stacked facial clips faded gently, the get-up clip started by id, then by the configured name);
//  3. EVERY frame of the transition the animation pose is SANITISED (finite, rigid, not collapsed; a bad matrix is rebuilt from its parent and the rest-local
//     offset it had before the ragdoll) and cross-faded in LOCAL space along the bone tree, link by link: a link is only used when its length is the same in the
//     ragdoll pose and in the animation pose (bones are rigid, so a different length means the tree is wrong there); such a link falls back to the part
//     group. Output matrices are validated; a bad one is replaced by the plain animation pose, never written;
//  4. GUARD: for [Recovery] FaceGuardSeconds after the ped is handed back, every frame the skeleton is checked for invalid bone matrices and only those are
//     repaired (rest-local offset on the parent). The first repair is logged with the bone id, its scale and the animations playing, so a cause outside this
//     mod shows up in the log instead of as a missing jaw.
// ====================================================================================================================================================
static void RecPlaceUpright(Rag& r) {                                    // snap recovery (get-up animation off / not lying): stand the ped on the ground where it lies
    jp::BodyInterface& bi = g_phys->GetBodyInterface();
    jp::Vec3 pel = bi.GetCenterOfMassPosition(r.body[P_PELVIS]);
    jp::Vec3 chest = bi.GetCenterOfMassPosition(r.body[P_CHEST]);
    CVector pc = ToC(pel), hit, nrm;
    float z = pc.z + 0.3f;
    if (Los(CVector(pc.x, pc.y, pc.z + 1.0f), CVector(pc.x, pc.y, pc.z - 3.0f), hit, nrm, r.ped)) z = hit.z + 1.0f;     // ped origin is ~1 m above the ground
    SetPedPos(r.ped, CVector(pc.x, pc.y, z));
    jp::Vec3 d = chest - pel;
    float hl = std::sqrt(d.GetX() * d.GetX() + d.GetY() * d.GetY());
    SetPedHeading(r.ped, hl > 0.05f ? std::atan2(-d.GetX(), d.GetY()) : r.heading);
    SetPedVel(r.ped, CVector(0, 0, 0));
}

// ---- is there room to stand up? (not under a car, not wedged in a wall) ----
static bool SafeToGetUp(Rag& r) {
    jp::BodyInterface& bi = g_phys->GetBodyInterface();
    CVector pc = ToC(bi.GetCenterOfMassPosition(r.body[P_PELVIS])), hit, nrm;
    if (LosAll(CVector(pc.x, pc.y, pc.z + 0.15f), CVector(pc.x, pc.y, pc.z + cfg.getUpClearance), hit, nrm, r.ped)) return false;    // something right above us
    int blocked = 0;
    for (int k = 0; k < 4; k++) {
        float a = 1.5707963f * k;
        CVector to(pc.x + std::cos(a) * 0.45f, pc.y + std::sin(a) * 0.45f, pc.z + 0.3f);
        if (LosAll(CVector(pc.x, pc.y, pc.z + 0.3f), to, hit, nrm, r.ped)) blocked++;
    }
    return blocked < 3;
}

// ---- 1. orientation ----
struct RecPoseInfo { bool faceUp = true, lying = false, side = false, ok = false; float heading = 0.0f, score = 0.0f; jp::Vec3 spine = jp::Vec3::sZero(); };
static RecPoseInfo RecAnalyse(Rag& r) {
    RecPoseInfo R;
    jp::BodyInterface& bi = g_phys->GetBodyInterface();
    auto C = [&](int p) { return bi.GetCenterOfMassPosition(r.body[p]); };
    jp::Vec3 pel = C(P_PELVIS), head = C(P_HEAD);
    jp::Vec3 spine = head - pel; R.spine = spine;
    if (!Finite(pel) || !Finite(head) || spine.Length() < 0.05f) return R;
    jp::Vec3 latC = C(P_UARM_L) - C(P_UARM_R), latP = C(P_THIGH_L) - C(P_THIGH_R);
    jp::Vec3 fC = latC.Cross(spine) * r.frontSign, fP = latP.Cross(spine) * r.frontSign;     // the direction the chest / the pelvis face
    const float lC = fC.Length(), lP = fP.Length();
    const float zC = lC > 1e-3f ? fC.GetZ() / lC : 0.0f, zP = lP > 1e-3f ? fP.GetZ() / lP : 0.0f;
    float score;
    if (lC > 1e-3f && lP > 1e-3f) {
        // chest and pelvis agree -> blend them; a twisted torso (they point to opposite sides of the horizon) -> the chest decides, the animation keys on it
        score = (zC * zP < 0.0f && std::fabs(zC) > 0.3f && std::fabs(zP) > 0.3f) ? zC : 0.6f * zC + 0.4f * zP;
    } else score = lC > 1e-3f ? zC : zP;
    R.score = score; R.ok = true;
    R.faceUp = std::fabs(score) < 0.08f ? (zP != 0.0f ? zP > 0.0f : true) : score > 0.0f;    // dead band: near the side the pelvis decides
    R.side = std::fabs(score) < 0.35f;
    R.lying = spine.Normalized().GetZ() < 0.6f;
    // the clips start lying along the ped's forward axis: face-up with the head behind (GETUP), face-down with the head in front (GETUP_FRONT)
    jp::Vec3 dir = R.lying ? (R.faceUp ? -spine : spine) : (lC > 1e-3f ? fC : jp::Vec3(0, 0, 0));
    float hl = std::sqrt(dir.GetX() * dir.GetX() + dir.GetY() * dir.GetY());
    R.heading = (hl > 0.05f ? std::atan2(-dir.GetX(), dir.GetY()) : r.heading) + cfg.getUpHeadingOffset * 0.0174532925f;
    return R;
}

// ---- 2. hand-over ----
static bool RecBegin(Rag& r) {
    jp::BodyInterface& bi = g_phys->GetBodyInterface();
    RpClump* clump = (RpClump*)PedClumpPtr(r.ped);
    if (!clump || r.lastWorld.empty()) return false;
    RecPoseInfo pi = RecAnalyse(r);
    if (!pi.ok) return false;
    jp::Vec3 pel = bi.GetCenterOfMassPosition(r.body[P_PELVIS]);
    CVector pc = ToC(pel), hit, nrm;
    float z = pc.z + 0.3f;
    if (Los(CVector(pc.x, pc.y, pc.z + 1.0f), CVector(pc.x, pc.y, pc.z - 3.0f), hit, nrm, r.ped)) z = hit.z + 1.0f;      // ped origin is ~1 m above the ground
    SetPedPos(r.ped, CVector(pc.x, pc.y, z));
    SetPedHeading(r.ped, pi.heading);
    SetPedVel(r.ped, CVector(0, 0, 0));
    // physics is finished: free it and give the skeleton back to GTA's animation system with an EXPLICIT state
    ReleasePhysics(&r);
    SetPedCollision(r.ped, r.savedCollision);
    if (r.physTouched) { SetPedPhysFlags(r.ped, r.savedPhys); r.physTouched = false; }
    LockPedHierarchy(r.ped, false);                                    // the game animates the skeleton again (it re-asserts its own per-frame lock where it needs one: CJ)
#if RD_HAS_ANIMMGR
    { int n = RecThinStacked(clump, (RdAssoc*)nullptr); if (n > 0) Logv("recovery: %d stacked facial / partial animations fading out", n); }
#endif
    bool anim = false;
    if (cfg.getUpAnim && pi.lying) anim = StartGetUpAnim((void*)clump, pi.faceUp);
    r.animOn = anim;
    r.animFaceUp = pi.faceUp;
    r.animNameStr = pi.faceUp ? cfg.getUpNameUp : cfg.getUpNameDown;
    r.animName = anim ? r.animNameStr.c_str() : nullptr;
    r.getupT = 0.0f; r.getupMax = 4.0f; r.animRestarts = 0;
    r.getupHeading = pi.heading;
    r.phase = 1;
    r.blendT = 0.0f; r.recRepairs = 0; r.recFallbacks = 0; r.recLogged = false;
    if (!r.partRootsOk) {                                              // the part group of every bone (fallback for a link the length check rejects)
        for (int p = 0; p < P_COUNT; p++) r.partRoot[p] = -1;
        if (r.ctrl.size() == r.W0.size() && !r.W0.empty()) {
            for (int p = 0; p < P_COUNT; p++) {
                float best = 1e9f; int bk = -1;
                for (size_t k = 0; k < r.ctrl.size(); k++) { if (r.ctrl[k] != p) continue; float d = (r.W0[k].GetTranslation() - r.segA[p]).Length(); if (d < best) { best = d; bk = (int)k; } }
                r.partRoot[p] = bk;
            }
            r.partRootsOk = true;
        }
    }
    Log("get-up: %s (score %+.2f%s), %s, heading %.2f rad, animation %s", pi.faceUp ? "face-up" : "face-down", pi.score, pi.side ? ", on the side" : "", pi.lying ? "lying" : "sitting/upright", pi.heading, anim ? r.animNameStr.c_str() : "not available (cross-fade only)");
    return true;
}

// ---- 3. the transition: sanitise the animation pose, cross-fade in local space ----
static bool RecValid(const jp::Mat44& m) {                                // a rigid (or nearly: the game's own scale wobble) finite transform, not collapsed
    const jp::Vec3 t = m.GetTranslation();
    if (!Finite(t)) return false;
    const jp::Vec3 a[3] = { m.GetAxisX(), m.GetAxisY(), m.GetAxisZ() };
    for (const jp::Vec3& v : a) { if (!Finite(v)) return false; float l = v.Length(); if (l < 0.35f || l > 2.5f) return false; }
    return std::fabs(a[0].Normalized().Dot(a[1].Normalized())) < 0.35f && std::fabs(a[1].Normalized().Dot(a[2].Normalized())) < 0.35f && std::fabs(a[0].Normalized().Dot(a[2].Normalized())) < 0.35f;
}
static jp::Mat44 RecBlendMat(const jp::Mat44& a, const jp::Mat44& b, float s) {
    jp::Quat qa = OrthoQuat(a), qb = OrthoQuat(b);
    if (qa.Dot(qb) < 0.0f) qb = -qb;
    jp::Quat q = qa.SLERP(qb, s);
    return jp::Mat44::sRotationTranslation(q.Normalized(), a.GetTranslation() * (1.0f - s) + b.GetTranslation() * s);
}
// rebuild every invalid animation matrix from its parent and the rest-local offset the bone had in the pose the ped started its ragdoll in (a head that the game
// removed on purpose - bones 5..8 scaled to zero - is not 'invalid')
static int RecSanitise(Rag& r, std::vector<jp::Mat44>& wa, bool headOff) {
    const size_t n = wa.size();
    if (r.nodeParent.size() != n || r.W0.size() != n) return 0;
    std::vector<char> bad(n, 0); int count = 0;
    for (size_t k = 0; k < n; k++) {
        if (headOff && r.nodeId.size() == n && r.nodeId[k] >= 5 && r.nodeId[k] <= 8) continue;
        if (!RecValid(wa[k])) { bad[k] = 1; count++; }
    }
    if (!count) return 0;
    for (int pass = 0; pass < 4; pass++) for (size_t k = 0; k < n; k++) {
        if (!bad[k]) continue;
        const int p = r.nodeParent[k];
        if (p >= 0 && !bad[p] && RecValid(r.W0[p])) { wa[k] = wa[p] * (r.W0[p].Inversed() * r.W0[k]); bad[k] = 0; }
        else if (p < 0 || pass == 3) { wa[k] = r.lastWorld[k]; bad[k] = 0; }
    }
    return count;
}
static void RecBlend(Rag& r, const std::vector<jp::Mat44>& wr, const std::vector<jp::Mat44>& wa, float s, std::vector<jp::Mat44>& wb, int& fallbacks) {
    const size_t n = wr.size();
    wb.assign(n, jp::Mat44::sIdentity());
    std::vector<char> done(n, 0);
    const bool tree = r.nodeParent.size() == n;
    size_t left = n;
    for (int pass = 0; pass < 6 && left; pass++) for (size_t k = 0; k < n; k++) {
        if (done[k]) continue;
        const int p = tree ? r.nodeParent[k] : -1;
        if (p >= 0 && !done[p]) continue;
        if (p < 0 || (size_t)p >= n) wb[k] = RecBlendMat(wr[k], wa[k], s);             // the root: world space
        else {
            const float lr = (wr[k].GetTranslation() - wr[p].GetTranslation()).Length(), la = (wa[k].GetTranslation() - wa[p].GetTranslation()).Length();
            if (std::fabs(lr - la) <= std::max(0.02f, 0.08f * std::max(lr, la))) {       // the bone has the same length in both poses: the link is right
                wb[k] = wb[p] * RecBlendMat(wr[p].Inversed() * wr[k], wa[p].Inversed() * wa[k], s);
            } else {                                                                      // not rigid: this link of the tree is wrong for this skeleton - use the part group
                fallbacks++;
                const int pp = (r.ctrl.size() == n && r.ctrl[k] >= 0 && r.ctrl[k] < P_COUNT) ? r.partRoot[r.ctrl[k]] : -1;
                if (pp >= 0 && (size_t)pp != k && done[pp]) wb[k] = wb[pp] * RecBlendMat(wr[pp].Inversed() * wr[k], wa[pp].Inversed() * wa[k], s);
                else wb[k] = RecBlendMat(wr[k], wa[k], s);
            }
        }
        done[k] = 1; left--;
    }
    for (size_t k = 0; k < n; k++) if (!done[k]) wb[k] = RecBlendMat(wr[k], wa[k], s);
}
static void RecRender(Rag& r) {                                            // render hook, phase 1
    RpClump* clump = (RpClump*)PedClumpPtr(r.ped);
    if (!clump || r.lastWorld.empty()) return;
    if (r.blendT >= cfg.getUpBlend) return;                                // cross-fade finished: the pose is entirely GTA's animation now
    std::vector<jp::Mat44> cur;
    if (!ReadSkeleton(clump, cur) || cur.size() != r.lastWorld.size()) return;
    jp::Mat44 pm = jp::Mat44::sIdentity(), pmInv = jp::Mat44::sIdentity();
    if (r.objectSpace) { if (!PedMatrix(r.ped, pm)) return; pmInv = pm.Inversed(); }
    const float t = std::min(1.0f, std::max(0.0f, r.blendT / std::max(0.1f, cfg.getUpBlend)));
    const float s = t * t * t * (t * (t * 6.0f - 15.0f) + 10.0f);          // smootherstep: no velocity jump at either end of the cross-fade
    std::vector<jp::Mat44> wa(cur.size()), wb;
    for (size_t k = 0; k < cur.size(); k++) wa[k] = r.objectSpace ? pm * cur[k] : cur[k];     // animation pose, world space
    const bool headOff = cfg.headDismember && PedHeadRemoved(r.ped);
    int bad = cfg.recSanitise ? RecSanitise(r, wa, headOff) : 0;
    int fb = 0;
    RecBlend(r, r.lastWorld, wa, s, wb, fb);
    std::vector<jp::Mat44> out(cur.size());
    int badOut = 0;
    for (size_t k = 0; k < cur.size(); k++) {
        if (!(headOff && r.nodeId.size() == cur.size() && r.nodeId[k] >= 5 && r.nodeId[k] <= 8) && !RecValid(wb[k])) { wb[k] = wa[k]; badOut++; }     // never write a bad matrix: the plain animation pose
        out[k] = r.objectSpace ? pmInv * wb[k] : wb[k];
    }
    WriteSkeleton(clump, out);
    r.recRepairs += bad + badOut; r.recFallbacks += fb;
    if ((bad || badOut || fb) && !r.recLogged) {
        r.recLogged = true;
        Log("recovery: %d animation matrices were invalid (NaN / collapsed / zero scale) and were rebuilt, %d output matrices replaced, %d tree links fell back to the part group (blend %.2f)", bad, badOut, fb, t);
    }
}

// ---- 3b. the get-up animation itself. Returns true when it has finished. In the last 0.6 s the held-back animations are released so the idle fades in under the
//          end of the get-up (the total weight on every bone stays 1) and the ped is simply standing. ----
static bool RecEnforce(Rag& r) {
#if RD_HAS_ANIMMGR
    RpClump* clump = (RpClump*)PedClumpPtr(r.ped);
    if (!clump || !r.animName) return true;
    RdAssoc* g = FindAssoc(clump, r.animName);
    if (!g) {
        if (r.getupT < 0.5f && r.animRestarts < 3) {                     // dropped right away by the game's AI: start it again
            r.animRestarts++;
            if (StartGetUpAnim((void*)clump, r.animFaceUp)) { Logv("recovery: the get-up animation was dropped - restarted"); return false; }
        }
        Logv("recovery: get-up animation finished after %.2f s", r.getupT);
        return true;
    }
    const float total = AssocTotal(g), cur = AssocTime(g);
    if (total > 0.0f) r.getupMax = std::max(r.getupMax, total + 1.0f);
    const bool ending = (total > 0.0f && cur >= total - 0.6f) || (total <= 0.0f && r.getupT >= 1.5f);
    if (!ending) { RecKeepGetUp(g); RecHoldOthers(clump, g, AssocBlend(g)); int n = RecThinStacked(clump, g); if (n > 0) Logv("recovery: %d stacked facial / partial animations fading out", n); }
    if (total > 0.0f && cur >= total - 0.03f) { Logv("recovery: get-up animation reached its end (%.2f s)", r.getupT); return true; }
    return false;
#else
    (void)r; return true;
#endif
}

// ---- 4. the guard: after the ped is handed back, invalid bone matrices are repaired (and reported) for a while ----
struct RecGuard { CPed* ped = nullptr; const void* clump = nullptr; double until = 0.0; bool objectSpace = false; bool logged = false; int repairs = 0;
                  std::vector<int> id, parent; std::vector<jp::Mat44> restLocal; };
static std::vector<RecGuard> g_guards;
static void RecGuardAdd(const Rag& r) {
    if (!cfg.recGuard || !r.ped || r.W0.empty() || r.nodeParent.size() != r.W0.size()) return;
    for (size_t i = 0; i < g_guards.size(); i++) if (g_guards[i].ped == r.ped) { g_guards.erase(g_guards.begin() + i); break; }
    RecGuard g; g.ped = r.ped; g.clump = r.clump; g.until = g_gameTime + cfg.recGuardSeconds; g.objectSpace = r.objectSpace;
    g.id = r.nodeId; g.parent = r.nodeParent; g.restLocal.resize(r.W0.size(), jp::Mat44::sIdentity());
    for (size_t k = 0; k < r.W0.size(); k++) { const int p = r.nodeParent[k]; if (p >= 0 && RecValid(r.W0[p]) && RecValid(r.W0[k])) g.restLocal[k] = r.W0[p].Inversed() * r.W0[k]; }
    g_guards.push_back(std::move(g));
}
static void RecGuardRender(CPed* ped) {
    for (size_t gi = 0; gi < g_guards.size(); gi++) {
        RecGuard& g = g_guards[gi];
        if (g.ped != ped) continue;
        RpClump* clump = (RpClump*)PedClumpPtr(ped);
        if (!clump || (const void*)clump != g.clump || ped->m_fHealth <= 0.0f || g_gameTime > g.until || g_guards[gi].id.empty()) { g_guards.erase(g_guards.begin() + gi); return; }
        std::vector<jp::Mat44> cur;
        if (!ReadSkeleton(clump, cur) || cur.size() != g.restLocal.size()) return;
        jp::Mat44 pm = jp::Mat44::sIdentity(), pmInv = jp::Mat44::sIdentity();
        if (g.objectSpace) { if (!PedMatrix(ped, pm)) return; pmInv = pm.Inversed(); }
        const bool headOff = cfg.headDismember && PedHeadRemoved(ped);
        std::vector<jp::Mat44> w(cur.size()); std::vector<char> bad(cur.size(), 0); int nb = 0;
        for (size_t k = 0; k < cur.size(); k++) {
            w[k] = g.objectSpace ? pm * cur[k] : cur[k];
            if (headOff && g.id[k] >= 5 && g.id[k] <= 8) continue;
            if (!RecValid(w[k])) { bad[k] = 1; nb++; }
        }
        if (!nb) return;
        if (!g.logged) {
            g.logged = true;
            for (size_t k = 0; k < cur.size(); k++) if (bad[k]) {
                const jp::Vec3 ax = w[k].GetAxisX(), ay = w[k].GetAxisY(), az = w[k].GetAxisZ();
                Log("recovery guard: bone %d has an invalid matrix after the get-up (finite %d, axis lengths %.3f %.3f %.3f) - repaired from its parent every frame while this lasts. The game's own animation data for this bone is bad (no animation drives it, or a zero-scale / NaN key frame).",
                    g.id[k], (int)Finite(w[k].GetTranslation()), ax.Length(), ay.Length(), az.Length());
            }
        }
        for (int pass = 0; pass < 4; pass++) for (size_t k = 0; k < cur.size(); k++) {
            if (!bad[k]) continue;
            const int p = g.parent[k];
            if (p >= 0 && !bad[p]) { w[k] = w[p] * g.restLocal[k]; bad[k] = 0; }
        }
        for (size_t k = 0; k < cur.size(); k++) cur[k] = g.objectSpace ? pmInv * w[k] : w[k];
        WriteSkeleton(clump, cur);
        g.repairs += nb;
        return;
    }
}

// ---- 5. end of the recovery: explicit restore of everything we changed ----
static void RecEnd(Rag& r) {
    if (!r.ped) return;
    SetPedCollision(r.ped, r.savedCollision);
    if (r.physTouched) { SetPedPhysFlags(r.ped, r.savedPhys); r.physTouched = false; }
    LockPedHierarchy(r.ped, false);
    SetPedVisible(r.ped, r.savedVisible);
    SetPedVel(r.ped, CVector(0, 0, 0));
#if RD_HAS_ANIMMGR
    if (RpClump* cl = (RpClump*)PedClumpPtr(r.ped)) RecThinStacked(cl, (RdAssoc*)nullptr);
#endif
    if (r.phase == 1 && r.ped->m_fHealth > 0.0f) RecGuardAdd(r);
}

static void FinishRag(size_t index, bool recover) {
    Rag* r = g_rags[index];
    if (recover && r->phase == 0 && r->ped && r->ped->m_fHealth > 0.0f) RecPlaceUpright(*r);
    if (r->ped) {
        if (r->phase == 1) RecEnd(*r);                                    // the get-up ended: explicit restore + the face guard
        else {
            SetPedCollision(r->ped, r->savedCollision);
            if (r->physTouched) { SetPedPhysFlags(r->ped, r->savedPhys); r->physTouched = false; }
            LockPedHierarchy(r->ped, r->savedHierarchyLock);
            SetPedVisible(r->ped, r->savedVisible);
            SetPedVel(r->ped, CVector(0, 0, 0));
#if RD_HAS_ANIMMGR
            if (RpClump* cl = (RpClump*)PedClumpPtr(r->ped)) RecThinStacked(cl, (RdAssoc*)nullptr);     // snap recovery / manual stop: no facial animation may stay stacked
#endif
            if (recover && r->ped->m_fHealth > 0.0f) RecGuardAdd(*r);
        }
    }
    DestroyRag(r);
    g_rags.erase(g_rags.begin() + index);
}

// ---- before the physics step: notice scripts moving or pushing the ped (00A1 put_actor_at, 083C set_velocity) ----
// ---- v2.9 attached ragdoll --------------------------------------------------------------------------------------------------------------------------
// While CPhysical::m_pAttachedTo is set the GAME places the ped every frame (object position * offset). The old code did not know that: it saw a displacement
// every frame, took it for a script pushing the ped, shoved the bodies, then wrote the ped back onto the ragdoll - the game moved it to the object again, and
// the two fought every frame (the jitter). Now the placement is simply the ANCHOR: the pelvis hangs from it on an implicit spring-damper (unconditionally
// stable at any frame rate, force-limited so a ground contact still wins), the limbs flop freely, nothing is written to the ped's position, and the ragdoll
// cannot end by itself. On release the tether fades out over [Attach] ReleaseBlendSeconds, the bodies keep their velocities (plus the carrier's velocity
// where the tether had not caught up yet) and the lifetime restarts - the pose, rotation and spin are never touched.
static void AttachBegin(Rag& r, const void* to) {
    r.attached = true; r.attachedTo = to; r.anchorInit = false; r.tetherFade = 0.0f; r.releaseGrace = 0.0f; r.attachFrames = 0;
    Log("ped attached to an entity (script attach / turret): the ragdoll hangs from the attachment point, it will not end or get up while attached");
}
static void AttachEnd(Rag& r) {
    jp::BodyInterface& bi = g_phys->GetBodyInterface();
    r.attached = false; r.attachedTo = nullptr;
    r.tetherFade = cfg.attachRelease; r.releaseGrace = cfg.attachGrace;
    r.age = 0.0f; r.restTimer = 0.0f; r.recovered = false; r.standT = 0.0f; r.waitTimer = 0.0f; r.relInit = false; r.needRebuild = true;
    // linear velocity hand-over: the carrier's velocity is what the bodies must continue with. Where the tether tracked it they already have it; only a
    // big shortfall (a contact held the body back) is topped up - one rigid velocity shift for all bodies, so no joint is stressed and nothing snaps.
    jp::Vec3 com = jp::Vec3::sZero(); float M = 0.0f;
    for (int p = 0; p < P_COUNT; p++) { if (r.body[p].IsInvalid()) continue; com += bi.GetLinearVelocity(r.body[p]) * r.mass[p]; M += r.mass[p]; }
    if (M > 1.0f && r.anchorInit && Finite(r.anchorVel)) {
        com /= M;
        jp::Vec3 av = r.anchorVel; if (av.Length() > cfg.maxLinVel) av = av.Normalized() * cfg.maxLinVel;
        jp::Vec3 dv = (av - com) * 0.5f;
        if (dv.Length() > 0.4f) for (int p = 0; p < P_COUNT; p++) if (!r.body[p].IsInvalid()) bi.SetLinearVelocity(r.body[p], bi.GetLinearVelocity(r.body[p]) + dv);
    }
    r.lastPos = PedPos(r.ped);
    Log("ped released from its attachment: pose, rotation and spin kept, tether fades out over %.2f s, velocity %.1f m/s handed over", cfg.attachRelease, r.anchorVel.Length());
}
static void AttachSync(Rag& r) {                                       // r.attached: read where the game put the ped this frame
    jp::BodyInterface& bi = g_phys->GetBodyInterface();
    CVector pc = PedPos(r.ped); jp::Vec3 p = ToJ(pc);
    const float dts = std::max(g_frameDt, 1.0f / 240.0f);
    if (!r.anchorInit || !Finite(r.anchorPos)) { r.anchorPos = p; r.anchorVel = jp::Vec3::sZero(); r.anchorInit = true; }
    else {
        jp::Vec3 d = p - r.anchorPos;
        if (d.Length() > 3.0f) {                                       // the attachment jumped (teleport): carry the whole ragdoll along, no velocity
            for (int i = 0; i < P_COUNT; i++) {
                if (r.body[i].IsInvalid()) continue;
                bi.SetPositionAndRotation(r.body[i], bi.GetCenterOfMassPosition(r.body[i]) + d, bi.GetRotation(r.body[i]), jp::EActivation::Activate);
            }
            r.anchorVel = jp::Vec3::sZero(); r.needRebuild = true; r.hasPrev = false; r.relInit = false;
            Log("the attachment moved the ped by %.1f m - ragdoll moved with it", d.Length());
        } else {
            jp::Vec3 raw = d * (1.0f / dts);
            if (raw.Length() > cfg.maxLinVel) raw = raw.Normalized() * cfg.maxLinVel;
            r.anchorVel += (raw - r.anchorVel) * (1.0f - std::exp(-dts / 0.06f));
        }
        r.anchorPos = p;
    }
    r.lastPos = pc; r.scriptPending = false; r.attachFrames++;
    SetPedVel(r.ped, CVector(0, 0, 0));
}
// one physics step: pull the pelvis (and a share of the torso / thighs) toward the anchor with an implicit spring-damper
static void ApplyTether(Rag& r, float h) {
    float k = 0.0f;
    if (r.attached) k = 1.0f;
    else if (r.tetherFade > 0.0f && cfg.attachRelease > 1e-3f) { k = r.tetherFade / cfg.attachRelease; r.tetherFade = std::max(0.0f, r.tetherFade - h); }
    else return;
    if (!r.anchorInit || r.body[P_PELVIS].IsInvalid()) return;
    jp::BodyInterface& bi = g_phys->GetBodyInterface();
    const jp::Vec3 x = bi.GetCenterOfMassPosition(r.body[P_PELVIS]), v = bi.GetLinearVelocity(r.body[P_PELVIS]);
    const float lag = std::min(0.1f, std::max(0.0f, g_accum - h));          // the anchor was sampled at frame time, the step ends a little earlier
    const jp::Vec3 xt = r.anchorPos - ToJ(r.pedToPelvis) - r.anchorVel * lag;
    const float w = 6.2831853f * cfg.attachFreq, kS = w * w, cD = 2.0f * cfg.attachDamp * w;
    jp::Vec3 vNew = (v + (xt - x) * (h * kS) + r.anchorVel * (h * cD)) * (1.0f / (1.0f + h * cD + h * h * kS));      // implicit Euler of  a = kS (xt - x) + cD (vt - v)
    jp::Vec3 dv = vNew - v;
    const float maxDv = cfg.attachMaxAccel * h;
    if (dv.Length() > maxDv) dv = dv * (maxDv / dv.Length());
    dv = dv * k;
    if (!Finite(dv)) return;
    bi.SetLinearVelocity(r.body[P_PELVIS], v + dv);
    if (!r.body[P_CHEST].IsInvalid())   bi.SetLinearVelocity(r.body[P_CHEST],   bi.GetLinearVelocity(r.body[P_CHEST])   + dv * 0.5f);
    if (!r.body[P_THIGH_L].IsInvalid()) bi.SetLinearVelocity(r.body[P_THIGH_L], bi.GetLinearVelocity(r.body[P_THIGH_L]) + dv * 0.25f);
    if (!r.body[P_THIGH_R].IsInvalid()) bi.SetLinearVelocity(r.body[P_THIGH_R], bi.GetLinearVelocity(r.body[P_THIGH_R]) + dv * 0.25f);
}

static void SyncBefore(Rag& r) {
    jp::BodyInterface& bi = g_phys->GetBodyInterface();
    CVector p = PedPos(r.ped);
    // v2.9: scripts that switch the ped's collision back on while we own it (0619 enable_actor collision 1 after a detach) would let the game's own ped
    // collision shove the entity around and the next frame would read that as a teleport. We keep it off and remember the script's wish for the end.
    if (!r.physTouched && PedCollision(r.ped)) { r.savedCollision = true; r.scriptColSeen = true; SetPedCollision(r.ped, false); }
    if (cfg.attachAware) {
        const void* att = PedAttachedPtr(r.ped);
        if (att && !r.attached) AttachBegin(r, att);
        else if (!att && r.attached) AttachEnd(r);
        else if (att) r.attachedTo = att;
        if (r.attached) { AttachSync(r); return; }                      // the game owns the placement: no script / teleport interpretation below
    }
    CVector d(p.x - r.lastPos.x, p.y - r.lastPos.y, p.z - r.lastPos.z);
    if (r.physTouched && std::fabs(d.z) < 1.0f) d.z = 0.0f;           // the game's ground collision nudges a targetable ped up / down: not a script
    float dl = std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z);
    // The player's own walking/running input moves the ped and gives it speed every frame. That must never be taken for a script
    // (it used to overwrite every body's velocity and drag the ragdoll around, which stretched the limbs), so for the player only
    // a clearly scripted jump (> 1 m) or push (> 12 m/s) counts. Other peds keep the configured thresholds.
    bool isPlayer = (r.ped == FindPlayerPed(-1));
    float teleThr = isPlayer ? std::max(cfg.teleportThreshold, 1.0f) : cfg.teleportThreshold;
    float velThr = isPlayer ? std::max(cfg.velThreshold, 12.0f) : cfg.velThreshold;
    // Peds that are still running their AI keep moving themselves every frame (animation root motion), so the ped drifts by about
    // speed x frame time. That drift is not a script teleport; only displacement it cannot explain counts.
    CVector vOwn = PedVel(r.ped);
    float explained = std::sqrt(vOwn.x * vOwn.x + vOwn.y * vOwn.y + vOwn.z * vOwn.z) * cfg.velUnits * g_frameDt * 1.5f + 0.05f;
    DWORD nowMs = GetTickCount();
    // One script push: a NEW push (or one after the script was quiet for a moment) sets every part to its share of the velocity and tips
    // the body over; while the script keeps pushing every frame only the torso is driven (ApplyDrive). The old test compared this frame's
    // velocity with the last frame's, so a script that ramps up or alternates its velocity counted as a "new push" every frame and the
    // whole body was set to one velocity every frame: a frozen, rigid ragdoll.
    auto scriptPush = [&](const jp::Vec3& vel) -> bool {
        bool fresh = (int)(nowMs - r.lastScript) > 150;
        r.lastScript = nowMs;
        if (fresh) { ApplyPush(r, vel, 1.0f, r.pushes == 0); r.pushes++; ActHit(r, 0.5f, 0.0f); }
        else ApplyDrive(r, vel);
        return fresh;
    };
    // A velocity a script set is captured right after the scripts ran (ScriptsAfter), BEFORE the game integrates it into a displacement or
    // damps it. Dead peds are damped / frozen by the game, so the old displacement test (>= 8 m/s only) never saw a push on a dead ragdoll.
    bool consumed = false;
    if (r.scriptPending) {
        r.scriptPending = false;
        jp::Vec3 sv = r.scriptVel;
        if (Finite(sv) && sv.Length() > velThr) {
            if (sv.Length() > cfg.maxLinVel) sv = sv.Normalized() * cfg.maxLinVel;
            bool fresh = scriptPush(sv);
            consumed = true;
            if (r.scriptLogs < 4) { r.scriptLogs++; Log("script velocity %.1f m/s applied to the %s ragdoll (%s)", sv.Length(), r.ped->m_fHealth > 0.0f ? "living" : "dead", fresh ? "new push" : "continuous, torso driven"); }
        }
    }
    if (dl > teleThr && (!cfg.ignoreAiMotion || dl > explained)) {
        if (dl > 2.5f && r.dead && r.ped == FindPlayerPed(-1)) {        // v2.8: the game moved the dead player (hospital respawn): release the corpse, do not carry it along
            r.forceEnd = true; r.lastPos = p;
            Log("death: the dead player was moved %.1f m by the game (respawn) - the corpse ragdoll is released", dl);
        } else if (dl > 2.5f) {                                          // a real teleport: move the whole ragdoll with the ped
            for (int i = 0; i < P_COUNT; i++) {
                jp::Vec3 c = bi.GetCenterOfMassPosition(r.body[i]);
                jp::Quat q = bi.GetRotation(r.body[i]);
                bi.SetPositionAndRotation(r.body[i], c + ToJ(d), q, jp::EActivation::Activate);
            }
            r.needRebuild = true; r.hasPrev = false; r.relInit = false;
            Log("script moved the ragdolling ped by %.2f m - ragdoll moved with it", dl);
        } else if (!consumed) {
            // A small jump every frame is a script flying / pushing the ped (the game integrates the velocity the script set into a
            // displacement before we look). Teleporting every body by it carried the ragdoll along as a frozen statue, so it is turned
            // into a velocity instead. Slow drift (the ped's own AI) is ignored: the ped is put back on the ragdoll every frame anyway.
            float dts = std::max(g_frameDt, 1.0f / 120.0f);
            float vs = dl / dts;
            if (vs >= 8.0f) {
                jp::Vec3 vd = ToJ(d) * (1.0f / dts);
                if (vs > cfg.maxLinVel) vd = vd * (cfg.maxLinVel / vs);
                bool fresh = scriptPush(vd);
                if (r.scriptLogs < 4) { r.scriptLogs++; Log("script moved the ragdolling ped by %.2f m (= %.1f m/s) - %s", dl, vs, fresh ? "new push" : "continuous, torso driven"); }
            }
        }
        r.lastPos = p;
    }
    CVector v = PedVel(r.ped);
    float sp = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z) * cfg.velUnits;
    // We leave the ped's velocity at 0 every frame, but while the ped's AI still runs a walk/run task the game gives it its running
    // speed again before the next frame. Injecting that into the bodies made ragdolled peds keep running. Velocity that looks like the
    // ped's own movement is therefore not treated as a script push (Sync / IgnoreAiMotion=0 restores the old behaviour).
    jp::Vec3 vm = ToJ(v) * cfg.velUnits;
    bool own = false;
    bool scripted = g_scriptHookOk && r.scriptTouch != 0 && (int)(CTimer::m_snTimeInMilliseconds - r.scriptTouch) <= 60;     // a script set this velocity this frame: always a push
    if (cfg.ignoreAiMotion && !scripted) {
        jp::Mat44 pm;
        jp::Vec3 fwd = PedMatrix(r.ped, pm) ? pm.GetAxisY() : jp::Vec3(0, 0, 0);
        own = !UnnaturalMotion(vm, fwd);
    }
    r.prevObs = vm;
    if (own) SetPedVel(r.ped, CVector(0, 0, 0));
    else if (sp > velThr && !consumed) {
        bool fresh = scriptPush(vm);
        SetPedVel(r.ped, CVector(0, 0, 0));
        if (r.scriptLogs < 4) { r.scriptLogs++; Log("script set the ragdolling ped's velocity to %.1f m/s (%s)", sp, fresh ? "new push" : "continuous, torso driven"); }
    }
}

// =====================================================================================================================================
// ACTIVE RAGDOLL (v2.7) - Euphoria-inspired, built from torques, forces and joint limits only (nothing is teleported or animated).
//
//   PlanActive()          once per frame: reads the bodies, decides what the ped is doing (balanced / stepping / falling / landing) and writes a goal
//                         direction + weight for every body part (and the virtual support forces) into Rag::plan.
//   ApplyActiveGoals()    every physics step: a PD controller (in angular-acceleration space, then multiplied by the body's inertia) turns each goal
//                         into a torque. The acceleration is clamped, so a hard hit (or a strong push) always overpowers the controllers; a violent
//                         impact additionally switches them off for [ActiveRagdoll] StunSeconds ('suppress').
//   UpdateWrists()        visual-only wrist secondary motion (the hands have no body of their own).
//
// Behaviours: head / neck stabilisation, spine + torso posture, pelvis orientation, relaxed arm / leg posture, a balance model (capture point
// over the support of the feet, a limited virtual support force, torso lean limit), recovery steps, falling reflexes (arms brace in the fall
// direction, chin tucks, arms and legs draw in before a hard landing, knees bend for landings) and a pre-get-up straightening of the limbs.
// =====================================================================================================================================
static jp::Vec3 RotVec(const jp::Vec3& a, const jp::Vec3& w) {          // rotation vector that turns the unit vector a onto the unit vector w
    float c = a.Dot(w); jp::Vec3 x = a.Cross(w); float s = x.Length();
    if (s < 1e-5f) return c > 0.0f ? jp::Vec3::sZero() : a.GetNormalizedPerpendicular() * 3.14159265f;
    return x * (std::atan2(s, c) / s);
}
static float Smooth01(float x) { x = std::min(1.0f, std::max(0.0f, x)); return x * x * (3.0f - 2.0f * x); }
static float SmoothBetween(float x, float a, float b) { return b > a ? Smooth01((x - a) / (b - a)) : (x >= b ? 1.0f : 0.0f); }
static jp::Vec3 NormOr(const jp::Vec3& v, const jp::Vec3& d) { float l = v.Length(); return (l > 1e-5f && std::isfinite(l)) ? v / l : d; }

// Joint motors (Jolt constraint motors: solved INSIDE the constraint solver, so every joint torque has an equal and opposite reaction on the parent
// body - that is what lets the hips and knees carry weight - and they respect the joint limits). Each controlled joint is driven toward a target
// orientation with a spring (freq Hz, critically damped) whose torque is capped (Nm), so a strong enough push / impact always overpowers it.
// The pelvis is the root of the ragdoll and has no joint: it gets a world-space PD torque instead (kPelvisPD).
static const struct MotorGain { float freq, torque; } kMot[P_COUNT] = {
    /* pelvis  */ { 0.0f, 0.0f },   /* chest (spine) */ { 6.0f, 200.0f },  /* head (neck) */ { 8.0f, 28.0f },
    /* uarm_l (shoulder) */ { 4.0f, 30.0f }, /* farm_l (elbow) */ { 4.0f, 24.0f }, /* uarm_r */ { 4.0f, 30.0f }, /* farm_r */ { 4.0f, 24.0f },
    /* thigh_l (hip) */ { 6.0f, 300.0f },    /* calf_l (knee) */ { 6.0f, 170.0f },  /* thigh_r */ { 6.0f, 300.0f },    /* calf_r */ { 6.0f, 170.0f },
    /* foot_l (ankle) */ { 4.0f, 60.0f },    /* foot_r */ { 4.0f, 60.0f } };
static const float kArmTwistDamp = 12.0f;                                                            // N*m: strength of the upper-arm twist damper
static const float kPelvisKp = 220.0f, kPelvisKd = 30.0f, kPelvisKdAx = 8.0f, kPelvisMax = 90.0f;       // N*m/rad, N*m*s/rad, N*m: PD torque on the root body (it has no joint)

static void ActHit(Rag& r, float severity01, float rearm) {              // a hit (weapon, script push, impact): the controllers react after a short delay
    if (!cfg.arEnabled || r.dead) return;
    if (severity01 > r.suppress) r.suppress = std::min(1.0f, severity01);
    r.sinceHit = 0.0f;
    if (rearm > 0.0f) r.activeT = std::max(r.activeT, cfg.arSeconds * rearm);
}
static void ActImpact(Rag& r, float sp, int kind, int part, const jp::Vec3& n) {      // called for every contact (kind 0 map, 2 vehicle, 3 other ragdoll)
    if (!cfg.arEnabled || r.dead) return;
    float lo = cfg.arStunSpeed * 0.5f;
    float s = (sp - lo) / (cfg.arStunSpeed - lo);
    bool legsOnGround = kind == 0 && std::fabs(n.GetZ()) > 0.5f && (part == P_FOOT_L || part == P_FOOT_R || part == P_CALF_L || part == P_CALF_R);
    if (legsOnGround) s *= 0.5f;                                             // landing on the feet is what the legs are for
    if (kind == 2) s = std::max(s, 0.5f);                                    // a car always knocks the controllers out for a moment
    if (s <= 0.0f) return;
    ActHit(r, std::min(1.0f, s), 0.0f);
}

// which ragdolls are actively controlled: the nearest [ActiveRagdoll] MaxActiveRagdolls within ActiveRange (keeps the cost bounded on an old PC)
static void SelectActive(const CVector& playerPos) {
    static std::vector<std::pair<float, Rag*>> cand;
    cand.clear();
    float r2 = cfg.arRange * cfg.arRange;
    for (Rag* r : g_rags) {
        r->ctrlOn = false;
        if (r->phase != 0 || r->dead || !r->ped || !r->hasPose) continue;
        float dx = r->curT[P_PELVIS].GetTranslation().GetX() - playerPos.x, dy = r->curT[P_PELVIS].GetTranslation().GetY() - playerPos.y;
        float d2 = dx * dx + dy * dy;
        if (d2 <= r2) cand.push_back({ d2, r });
    }
    std::sort(cand.begin(), cand.end(), [](const std::pair<float, Rag*>& a, const std::pair<float, Rag*>& b) { return a.first < b.first; });
    for (size_t i = 0; i < cand.size() && (int)i < cfg.arMaxActive; i++) cand[i].second->ctrlOn = true;
}

static void AddGoal(ActPlan& P, int part, const jp::Vec3& dir, float w) {        // goals from several behaviours are blended (weighted mean of directions)
    if (w <= 0.0f || !Finite(dir)) return;
    jp::Vec3 d = NormOr(dir, jp::Vec3(0, 0, 0)); if (d.LengthSq() < 0.5f) return;
    float tot = P.gw[part] + w;
    P.gdir[part] = NormOr(P.gdir[part] * P.gw[part] + d * w, d);
    P.gw[part] = std::min(1.0f, tot);
}

static void DriveJoints(Rag& r, const jp::Quat* q);
static void ReleaseMotors(Rag& r);
// ===================== v2.8: EUPHORIA-STYLE REACTIONS =====================
// What was missing in v2.7 was not strength but INTENT: the controllers held posture and caught falls, but a body reacted the same way to a bullet in
// the thigh, a punch to the face and a car. These behaviours are goals in the same planner (AddGoal -> joint motors), driven by WHAT happened and WHERE:
//   * hit reaction: the hand nearer to the wound goes to it and the other follows, the torso doubles over the wound, a hit leg buckles while the
//     other takes the weight, a hit arm is drawn in and held, the head turns to the source - all after a short neural delay, fading over ReactionSeconds
//   * stiffening reflex: the hit limb holds its line for a moment (co-contraction) instead of flailing
//   * vehicle brace: a vehicle on a collision course (or touching) -> head turned away, knees bent, arms out to fend it off / over the head on contact
//   * wall catch: a stagger towards a wall puts the hands on the wall
//   * muscle tone: a badly hurt body has weaker muscles (health scales the controllers' authority)
static void NoteHit(Rag& r, int part, const jp::Vec3& worldPt, const jp::Vec3& dir, float sev) {
    if (part < 0 || part >= P_COUNT || !Finite(worldPt) || !Finite(dir)) return;
    r.euHitPart = part; r.euHitLocal = XfPoint(r.curT[part].Inversed(), worldPt); r.euHitDir = NormOr(dir, jp::Vec3(0, 0, 0));
    r.euHitAge = 0.0f; r.euHitSev = std::min(1.0f, std::max(0.0f, sev));
}
struct RState { const jp::Vec3* pos; const jp::Quat* q; jp::Vec3 com, cvel, lat, fwd, chestAx; float tilt, auth, authR, health; bool inAir, standing; };
static void AddReactions(Rag& r, ActPlan& P, const RState& S, float dt) {
    if (!cfg.euEnabled) return;
    const jp::Vec3 up(0, 0, 1), down(0, 0, -1);
    r.euHitAge += dt;
    const float tone = 0.35f + 0.65f * S.health;
    const float k = S.authR * (cfg.euTone ? tone : 1.0f);
    if (k < 0.04f) return;
    auto shoulderOf = [&](int side) { int ua = side == 0 ? P_UARM_L : P_UARM_R; return XfPoint(r.curT[ua], r.localA[ua]); };
    auto elbowOf = [&](int side) { int fa = side == 0 ? P_FARM_L : P_FARM_R; return XfPoint(r.curT[fa], r.localA[fa]); };
    auto handOf = [&](int side) { int fa = side == 0 ? P_FARM_L : P_FARM_R; return XfPoint(r.curT[fa], r.localB[fa]); };
    auto reach = [&](int side, const jp::Vec3& target, float w) {
        int ua = side == 0 ? P_UARM_L : P_UARM_R, fa = side == 0 ? P_FARM_L : P_FARM_R;
        AddGoal(P, ua, NormOr(target - shoulderOf(side), down), w); AddGoal(P, fa, NormOr(target - elbowOf(side), down), w);
        P.on = true;
    };
    auto nearerArm = [&](const jp::Vec3& target) { return (handOf(0) - target).LengthSq() <= (handOf(1) - target).LengthSq() ? 0 : 1; };

    // ---- 1. reaction to the last hit ----
    const float T = std::max(0.3f, cfg.euReactSeconds);
    if (r.euHitPart >= 0 && r.euHitAge < T) {
        const float onset = SmoothBetween(r.euHitAge, 0.05f, 0.14f), fade = 1.0f - SmoothBetween(r.euHitAge, 0.55f * T, T);
        const float w = std::min(1.0f, k * onset * fade * cfg.euHitStrength * (0.55f + 0.45f * r.euHitSev));
        if (w > 0.02f) {
            const int hp = r.euHitPart;
            const jp::Vec3 wound = XfPoint(r.curT[hp], r.euHitLocal);
            const jp::Vec3 hd = NormOr(r.euHitDir - up * r.euHitDir.GetZ(), jp::Vec3(0, 0, 0));           // horizontal direction the hit travelled
            const bool legL = hp == P_THIGH_L || hp == P_CALF_L || hp == P_FOOT_L, legR = hp == P_THIGH_R || hp == P_CALF_R || hp == P_FOOT_R;
            const bool armL = hp == P_UARM_L || hp == P_FARM_L, armR = hp == P_UARM_R || hp == P_FARM_R;
            const bool head = hp == P_HEAD;
            const bool torso = hp == P_CHEST || hp == P_PELVIS;
            if (torso || head || legL || legR) {
                int a0 = nearerArm(wound);
                reach(a0, wound, w); reach(1 - a0, wound, w * 0.7f);                                      // both hands to the wound, the nearer one first
            }
            if (armL || armR) {
                int side = armL ? 0 : 1;                                                                  // the hit arm is drawn in against the body, the other hand holds it
                int ua = side == 0 ? P_UARM_L : P_UARM_R, fa = side == 0 ? P_FARM_L : P_FARM_R;
                AddGoal(P, ua, NormOr(down * 0.7f + S.fwd * 0.25f, down), w); AddGoal(P, fa, NormOr(S.pos[P_CHEST] - elbowOf(side), down), w);
                reach(1 - side, wound, w * 0.8f);
            }
            if (torso || legL || legR) {                                                                  // double over the wound
                jp::Vec3 toward = hd.LengthSq() > 0.1f ? -hd : S.fwd;
                if (legL || legR) { jp::Vec3 legPos = wound; jp::Vec3 d = legPos - S.pos[P_CHEST]; d = d - up * d.GetZ(); toward = NormOr(d, toward); }
                AddGoal(P, P_CHEST, NormOr(up * (torso ? 0.62f : 0.72f) + toward * (torso ? 0.38f : 0.28f), up), w * 0.75f);
            }
            if (head) AddGoal(P, P_CHEST, NormOr(up * 0.8f + (hd.LengthSq() > 0.1f ? -hd : S.fwd) * 0.2f, up), w * 0.5f);
            if (legL || legR) {                                                                           // the hit leg buckles, the other one takes the weight
                int th = legL ? P_THIGH_L : P_THIGH_R, ca = legL ? P_CALF_L : P_CALF_R;
                AddGoal(P, th, NormOr(S.fwd * 0.55f + down * 0.55f, down), w); AddGoal(P, ca, NormOr(-S.fwd * 0.95f + down * 0.15f, down), w);
                P.on = true;
            }
            if (S.standing && hd.LengthSq() > 0.1f) AddGoal(P, P_HEAD, NormOr(-hd * 0.65f + up * 0.35f, up), w * 0.35f);      // look at where it came from
            // stiffening reflex: the hit limb holds its current line for the first moment instead of flailing
            if (!torso && !head && r.euHitAge < 0.25f) AddGoal(P, hp, S.q[hp].RotateAxisY(), w * 0.5f);
        }
    }
    // ---- 2. vehicle brace ----
    if (r.euCarT < 0.9f && cfg.euVehicleBrace > 0.0f) {
        const float w = std::min(1.0f, k * SmoothBetween(0.9f - r.euCarT, 0.0f, 0.5f) * cfg.euVehicleBrace);
        const jp::Vec3 cd = r.euCarDir;                                                                  // horizontal, from the body towards the vehicle
        if (w > 0.03f && cd.LengthSq() > 0.1f) {
            const bool contact = r.euCarT <= 0.02f;
            jp::Vec3 tgtBase = S.pos[P_CHEST];
            for (int side = 0; side < 2; side++) {
                jp::Vec3 t = contact ? S.pos[P_HEAD] + up * 0.05f : tgtBase + cd * 0.55f + up * 0.12f;      // hands up over the head on contact, out to fend the car off before
                reach(side, t, w);
            }
            AddGoal(P, P_HEAD, NormOr(-cd * 0.6f + up * 0.4f, up), w * 0.6f);                              // face turned away
            for (int s2 = 0; s2 < 2; s2++) {
                int th = s2 == 0 ? P_THIGH_L : P_THIGH_R, ca = s2 == 0 ? P_CALF_L : P_CALF_R;
                AddGoal(P, th, NormOr(S.fwd * 0.45f + down * 0.7f, down), w * 0.8f); AddGoal(P, ca, NormOr(-S.fwd * 0.6f + down * 0.6f, down), w * 0.8f);   // knees bent
            }
            AddGoal(P, P_CHEST, NormOr(up * 0.85f - cd * 0.15f, up), w * 0.4f);
            P.on = true;
        }
    }
    // ---- 3. wall catch: staggering / falling towards a wall puts the hands on it ----
    if (cfg.euWallBrace > 0.0f && !S.inAir) {
        jp::Vec3 vh = S.cvel - up * S.cvel.GetZ(); float sp = vh.Length();
        if (sp > 0.35f || S.tilt > 0.3f) {
            jp::Vec3 d = sp > 0.5f ? vh / sp : NormOr(S.chestAx - up * S.chestAx.GetZ(), S.fwd);
            jp::Vec3 from = S.pos[P_CHEST]; CVector hit, nrm;
            if (Los(ToC(from), ToC(from + d * 1.1f), hit, nrm, r.ped) && std::fabs(nrm.z) < 0.6f) {
                float dist = (ToJ(hit) - from).Length();
                float w = std::min(1.0f, k * (1.0f - dist / 1.1f) * 1.6f * cfg.euWallBrace);
                if (w > 0.03f) { jp::Vec3 tp = ToJ(hit); for (int side = 0; side < 2; side++) reach(side, tp + jp::Vec3(0, 0, side == 0 ? 0.04f : -0.04f), w); }
            }
        }
    }
}
static void PlanActiveInner(Rag& r, float dt) {
    ActPlan& P = r.plan;
    P.on = false; for (int i = 0; i < P_COUNT; i++) { P.gw[i] = 0.0f; P.gdir[i] = jp::Vec3::sZero(); }
    P.pelvisForce = P.chestForce = jp::Vec3::sZero();
    r.activeT = std::max(0.0f, r.activeT - dt);
    r.suppress = std::max(0.0f, r.suppress - dt / cfg.arStunSeconds);
    r.sinceHit += dt;
    r.stepCool = std::max(0.0f, r.stepCool - dt);
    r.standingNow = false; r.bracing = false;
    if (!cfg.arEnabled || r.dead || r.phase != 0 || !g_phys || !r.hasPose) return;
    const jp::Vec3 up(0, 0, 1), down(0, 0, -1);
    jp::BodyInterface& bi = g_phys->GetBodyInterfaceNoLock();
    DWORD now = GetTickCount();
    const bool scripted = r.lastScript != 0 && (int)(now - r.lastScript) < 600;            // a script is flying this ped: no controller fights it

    // ---- state of the body ----
    jp::Vec3 pos[P_COUNT], vel[P_COUNT]; jp::Quat q[P_COUNT];
    jp::Vec3 com = jp::Vec3::sZero(), cvel = jp::Vec3::sZero(); float M = 0.0f;
    float maxW = 0.0f;
    for (int p = 0; p < P_COUNT; p++) {
        pos[p] = bi.GetCenterOfMassPosition(r.body[p]); vel[p] = bi.GetLinearVelocity(r.body[p]); q[p] = bi.GetRotation(r.body[p]);
        jp::Vec3 wv = bi.GetAngularVelocity(r.body[p]);
        if (!Finite(pos[p]) || !Finite(vel[p]) || !Finite(wv)) {
            if (cfg.verbose && (int)(now - r.arLogCd) >= 0) { r.arLogCd = now + 2000; Log("active ragdoll: non-finite body state (%s) - controllers skipped this frame", kParts[p].name); }
            return;
        }
        maxW = std::max(maxW, wv.Length());
        com += pos[p] * r.mass[p]; cvel += vel[p] * r.mass[p]; M += r.mass[p];
    }
    if (M < 1.0f) return;
    if (maxW > 26.0f) {                                                      // a body spins at nearly the solver's cap: no controller should add to that
        if (r.suppress < 0.9f && cfg.verbose && (int)(now - r.arLogCd) >= 0) { r.arLogCd = now + 2000; Log("active ragdoll: a body is spinning at %.0f rad/s - controllers switched off for %.1f s (instability guard)", maxW, cfg.arStunSeconds); }
        r.suppress = std::max(r.suppress, 0.9f); r.sinceHit = 0.0f;
    }
    com /= M; cvel /= M;
    float gz; if (!SmoothGround(r, com.GetX(), com.GetY(), gz)) gz = r.hasBaseGround ? r.baseGroundZ : pos[P_PELVIS].GetZ() - 0.95f;
    const jp::Vec3 chestAx = q[P_CHEST].RotateAxisY(), pelvisAx = q[P_PELVIS].RotateAxisY();
    float tilt = std::acos(std::min(1.0f, std::max(-1.0f, chestAx.GetZ())));                // torso angle from vertical
    r.tiltNow = tilt;
    jp::Vec3 lat = (pos[P_THIGH_R] - pos[P_THIGH_L]) * r.latSign;                           // body's right-hand direction
    lat = NormOr(lat - up * lat.GetZ(), NormOr(r.anatRight - up * r.anatRight.GetZ(), jp::Vec3(1, 0, 0)));
    const jp::Vec3 fwd = up.Cross(lat);                                                      // horizontal facing direction (up x right = front)
    float pelH = pos[P_PELVIS].GetZ() - gz;
    bool ground[2] = { false, false }; float minClear = 99.0f;
    for (int f = 0; f < 2; f++) {
        int fp = f == 0 ? P_FOOT_L : P_FOOT_R; float fz;
        if (!SmoothGround(r, pos[fp].GetX(), pos[fp].GetY(), fz)) fz = gz;
        float clear = pos[fp].GetZ() - PartRad(fp) - fz;
        minClear = std::min(minClear, clear);
        ground[f] = clear < 0.10f;
    }
    const bool inAir = !ground[0] && !ground[1];
    jp::Vec3 sc = jp::Vec3(pos[P_PELVIS].GetX(), pos[P_PELVIS].GetY(), 0.0f);               // support centre (xy): just ahead of the ankles of the feet that are down
    int ng = 0; jp::Vec3 gs = jp::Vec3::sZero();
    for (int f = 0; f < 2; f++) if (ground[f]) {
        int fp = f == 0 ? P_FOOT_L : P_FOOT_R;
        jp::Vec3 ank = XfPoint(r.curT[fp], r.localA[fp]), toe = XfPoint(r.curT[fp], r.localB[fp]);
        jp::Vec3 sp = ank + (toe - ank) * 0.3f;                                              // the middle of the foot's support is a little in front of the ankle
        gs += jp::Vec3(sp.GetX(), sp.GetY(), 0.0f); ng++;
    }
    if (ng > 0) sc = gs / (float)ng;
    float comH = std::max(0.5f, com.GetZ() - gz);
    float w0 = std::sqrt(cfg.gravity / comH);
    jp::Vec3 cp = jp::Vec3(com.GetX() + cvel.GetX() / w0, com.GetY() + cvel.GetY() / w0, 0.0f);       // capture point
    jp::Vec3 e = cp - sc; float eLen = e.Length(); r.capErr = eLen;

    // ---- authority ----
    // 'auth' = how strongly the controllers hold posture / balance (no delay: a ped that was standing does not sag when the ragdoll starts);
    // 'authR' = the same after the reaction delay that follows every hit: reflexes (bracing, tucking, head protection) and recovery steps use this one
    float auth = cfg.arStrength * SmoothBetween(r.activeT, 0.0f, 0.6f) * (1.0f - r.suppress) * (scripted ? 0.0f : 1.0f);
    if (cfg.euEnabled && cfg.euTone && r.ped) auth *= 0.35f + 0.65f * std::min(1.0f, std::max(0.0f, r.ped->m_fHealth / 100.0f));      // a badly hurt body has weaker muscles
    float authR = auth * SmoothBetween(r.sinceHit, cfg.arDelay, cfg.arDelay + 0.15f);
    r.authNow = auth;

    // recovery preparation: just before the get-up the limbs are drawn out along the body so the cross-fade starts from a tidy pose
    float prep = 0.0f;
    if (r.age >= r.duration - 0.5f && r.restTimer > 0.2f) prep = SmoothBetween(r.age, r.duration - 0.5f, r.duration - 0.1f) * 0.6f;
    if (auth < 0.03f && prep <= 0.0f) { r.standT = 0.0f; r.stepLeg = -1; return; }

    // ---- posture / balance ----
    bool standOk = cfg.balEnabled && !inAir && pelH > 0.40f && pelH < 1.30f && tilt < cfg.balMaxLean && cvel.Length() < 6.0f;
    float qT = 1.0f - SmoothBetween(tilt, cfg.balMaxLean * 0.5f, cfg.balMaxLean);        // 1 while the torso is reasonably upright, 0 at MaxLeanDegrees
    float qE = 1.0f - SmoothBetween(eLen, cfg.balStepThr, cfg.balFallThr);
    bool balanced = standOk && eLen < cfg.balStepThr && tilt < 0.45f && cvel.Length() < 0.6f;
    r.standT = balanced ? r.standT + dt : std::max(0.0f, r.standT - 2.0f * dt);
    if (r.standT > 0.8f) r.stepsDone = 0;
    if (cfg.balEndEarly && !r.recovered && balanced && r.standT >= cfg.balRecoveredSecs && r.age > 0.8f && prep <= 0.0f) { r.recovered = true; Logv("balance regained after %.1f s (stood balanced for %.1f s) - handing the ped back", r.age, r.standT); }
    r.standingNow = standOk && eLen < cfg.balFallThr;
    if (balanced && auth > 0.03f) r.activeT = std::max(r.activeT, 0.8f);        // a ped that has found its balance keeps it (until the early hand-back / RecoverAfterSeconds)

    // arms: relaxed posture (hanging, elbows slightly bent), floppy
    auto relaxArms = [&](float w) {
        for (int s = 0; s < 2; s++) {
            int ua = s == 0 ? P_UARM_L : P_UARM_R, fa = s == 0 ? P_FARM_L : P_FARM_R; float sd = s == 0 ? -1.0f : 1.0f;
            jp::Vec3 u = NormOr(down + lat * (0.18f * sd) + fwd * 0.05f, down);
            AddGoal(P, ua, u, w); AddGoal(P, fa, NormOr(down * 0.9f + fwd * 0.35f + lat * (0.05f * sd), down), w);
        }
    };
    // stepping state machine
    if (!standOk) r.stepLeg = -1;
    if (cfg.balStep && standOk && r.stepLeg < 0 && r.stepCool <= 0.0f && eLen > cfg.balStepThr && eLen < cfg.balFallThr * 1.4f && r.stepsDone < cfg.balMaxSteps && authR > 0.15f) {
        jp::Vec3 dE = e / eLen;
        float dl = (pos[P_FOOT_L] - pos[P_PELVIS]).Dot(dE), dr = (pos[P_FOOT_R] - pos[P_PELVIS]).Dot(dE);
        r.stepLeg = dl < dr ? 0 : 1;                                        // the trailing foot steps through
        int th = r.stepLeg == 0 ? P_THIGH_L : P_THIGH_R;
        jp::Vec3 hip = pos[th]; hip.SetZ(0.0f);
        jp::Vec3 tgt = cp + dE * 0.05f; jp::Vec3 d = tgt - hip; float dl2 = d.Length();
        if (dl2 > 0.75f) tgt = hip + d * (0.75f / dl2);                      // limited to what a leg can reach
        r.stepTarget = tgt; r.stepTarget.SetZ(gz); r.stepT = 0.0f; r.stepsDone++;
        Logv("balance: recovery step %d with the %s leg (capture error %.2f m, torso lean %.0f deg)", r.stepsDone, r.stepLeg == 0 ? "left" : "right", eLen, tilt * 57.2958f);
    }
    if (r.stepLeg >= 0) { r.stepT += dt; if (r.stepT >= cfg.balStepSecs) { r.stepLeg = -1; r.stepCool = 0.1f; } }

    if (auth >= 0.03f) {
        P.on = true;
        // head + neck: stay level in the world, follow the chest only a little (head stabilisation)
        AddGoal(P, P_HEAD, up * 0.6f + chestAx * 0.4f, 0.7f * auth);
        // spine: the pelvis and chest stay on one line (straight spine) and come up toward vertical when balanced
        AddGoal(P, P_CHEST, pelvisAx * 0.5f + chestAx * 0.5f, 0.25f * auth);
        relaxArms(0.25f * auth);
        if (standOk) {
            float sw = auth * (0.45f + 0.55f * qT);                       // the joint motors stay strong while leaning (that is when they are needed); only the virtual support fades
            AddGoal(P, P_CHEST, up, 1.0f * sw); AddGoal(P, P_PELVIS, up, 0.8f * sw);
            for (int s = 0; s < 2; s++) {
                int th = s == 0 ? P_THIGH_L : P_THIGH_R, ca = s == 0 ? P_CALF_L : P_CALF_R, ft = s == 0 ? P_FOOT_L : P_FOOT_R;
                if (r.stepLeg == s) {
                    float u01 = std::min(1.0f, r.stepT / cfg.balStepSecs), arc = std::sin(3.14159265f * u01);
                    jp::Vec3 tp = r.stepTarget + up * (0.14f * arc);
                    jp::Vec3 hipP = pos[th]; hipP.SetZ(pos[th].GetZ() + 0.2f);
                    jp::Vec3 td = NormOr(tp - hipP, down);
                    jp::Vec3 cd = NormOr(jp::Quat::sRotation(-lat, 0.15f + 0.8f * arc) * td, td);       // knee flexion = the shin swings to the back of the thigh
                    AddGoal(P, th, td, 1.0f * authR); AddGoal(P, ca, cd, 1.0f * authR);
                    AddGoal(P, ft, NormOr(fwd + down * 0.3f, fwd), 0.5f * authR);
                } else {
                    AddGoal(P, th, down, 0.9f * sw); AddGoal(P, ca, down, 0.9f * sw);
                    if (ground[s]) AddGoal(P, ft, NormOr(fwd + down * 0.15f, fwd), 0.8f * sw);               // foot flat on the ground
                }
            }
            // support: carries part of the body weight while the feet are down and the body is upright, and pulls the pelvis back over the feet.
            // Both fade out as the lean / capture error grow, and are capped: a strong enough push (or lean) takes the ped down.
            float sup = cfg.balSupport * qT * qE * auth * M * cfg.gravity;
            P.pelvisForce = up * (sup * 0.55f); P.chestForce = up * (sup * 0.45f);
            jp::Vec3 toSc = sc - jp::Vec3(pos[P_PELVIS].GetX(), pos[P_PELVIS].GetY(), 0.0f);
            jp::Vec3 pv = vel[P_PELVIS]; pv.SetZ(0.0f);
            jp::Vec3 fh = (toSc * 20.0f - pv * 8.0f) * M;
            float cap = cfg.balRecoveryForce * M * cfg.gravity * qT * auth;
            float fl = fh.Length(); if (fl > cap && fl > 1e-4f) fh = fh * (cap / fl);
            if (Finite(fh)) { P.pelvisForce += fh * 0.5f; P.chestForce += fh * 0.5f; }              // shared between pelvis and chest: no net pitching moment
        }

        // ---- protective reflexes ----
        if (cfg.refEnabled) {
            jp::Vec3 hv(cvel.GetX(), cvel.GetY(), 0.0f);
            jp::Vec3 tiltDir = chestAx - up * chestAx.GetZ();
            float headH = pos[P_HEAD].GetZ() - gz, vzH = vel[P_HEAD].GetZ();
            float tHit = (vzH < -0.5f && headH < 2.0f) ? std::max(0.0f, headH - 0.1f) / (-vzH) : 99.0f;
            float approach = std::min(1.0f, std::max(0.0f, 1.0f - tHit / cfg.refLookAhead));
            float vImp = vel[P_HEAD].Length();
            float fr = std::max(SmoothBetween(tilt, cfg.refFallLean, cfg.refFallLean + 0.4f), SmoothBetween(eLen, cfg.balStepThr, cfg.balFallThr) * 0.6f);
            if (inAir && pelH > 0.3f) fr = std::max(fr, 0.6f);
            if (pelH < 0.35f && approach <= 0.0f) fr = 0.0f;                  // already on the ground: nothing left to brace for
            r.impactAhead = approach;
            if (fr > 0.05f) {
                r.bracing = true;
                jp::Vec3 fd = NormOr(tiltDir + hv * 0.25f, NormOr(hv, fwd));
                float fF = fd.Dot(fwd), fL = fd.Dot(lat);
                float wF = std::max(0.0f, fF), wB = std::max(0.0f, -fF), wS = std::min(1.0f, std::fabs(fL));
                float armW = cfg.refArmReach * fr * authR;
                for (int s = 0; s < 2; s++) {
                    int ua = s == 0 ? P_UARM_L : P_UARM_R, fa = s == 0 ? P_FARM_L : P_FARM_R; float sd = s == 0 ? -1.0f : 1.0f;
                    bool leading = fL * sd > 0.0f;                               // this arm is on the side the ped is falling toward
                    // forward fall: reach toward the ground ahead; backward fall: draw the arms in; sideways: leading arm reaches down, the other covers
                    jp::Vec3 uF = NormOr(fd * 0.75f + down * 0.6f + lat * (0.25f * sd), down);
                    jp::Vec3 uB = NormOr(fwd * 0.55f + down * 0.7f - lat * (0.15f * sd), down);
                    jp::Vec3 uS = leading ? NormOr(fd * 0.5f + down * 0.85f, down) : NormOr(fwd * 0.5f + down * 0.5f - lat * (0.5f * sd), down);
                    jp::Vec3 fF2 = NormOr(uF * 0.85f + down * 0.3f, down), fB = NormOr(fwd * 0.9f + up * 0.45f, fwd);
                    jp::Vec3 fS = leading ? NormOr(uS * 0.9f + down * 0.2f, down) : fB;
                    float tot = wF + wB + wS; if (tot < 1e-3f) { wF = 1.0f; tot = 1.0f; }
                    AddGoal(P, ua, NormOr((uF * wF + uB * wB + uS * wS) / tot, down), armW);
                    AddGoal(P, fa, NormOr((fF2 * wF + fB * wB + fS * wS) / tot, down), armW);
                }
                float headW = cfg.refHead * (0.4f + 0.6f * fr) * authR;
                jp::Vec3 hd = fF > 0.3f ? NormOr(up * 0.6f - fd * 0.4f + chestAx * 0.2f, up)        // forward: keep the face up and out of the ground
                            : fF < -0.3f ? NormOr(chestAx * 0.5f + fwd * 0.7f + up * 0.3f, up)       // backward: chin to chest
                            : NormOr(up * 0.5f - fd * 0.5f, up);                                      // sideways: away from the ground
                AddGoal(P, P_HEAD, hd, headW);
                // a hard impact is coming: arms in, head tucked, hips and knees flexed
                float tuck = std::min(1.0f, std::max(0.0f, (vImp - cfg.refTuckSpeed * 0.6f) / (cfg.refTuckSpeed * 0.8f))) * approach * authR;
                if (tuck > 0.02f) {
                    for (int s = 0; s < 2; s++) {
                        int ua = s == 0 ? P_UARM_L : P_UARM_R, fa = s == 0 ? P_FARM_L : P_FARM_R, th = s == 0 ? P_THIGH_L : P_THIGH_R, ca = s == 0 ? P_CALF_L : P_CALF_R;
                        AddGoal(P, ua, NormOr(fwd * 0.5f + down * 0.8f, down), tuck); AddGoal(P, fa, NormOr(fwd * 0.7f + up * 0.6f, fwd), tuck);
                        AddGoal(P, th, NormOr(fwd * 0.7f + down * 0.6f, down), tuck * 0.8f); AddGoal(P, ca, NormOr(-fwd * 0.5f + down * 0.85f, down), tuck * 0.8f);
                    }
                    AddGoal(P, P_HEAD, NormOr(chestAx * 0.5f + fwd * 0.6f, up), tuck * cfg.refHead);
                }
            }
            // landing: knees and hips bend to absorb the impact, arms come out a little for balance
            if (inAir && vel[P_PELVIS].GetZ() < -1.5f && cfg.refLanding > 0.0f) {
                float tFoot = std::max(0.0f, minClear) / (-vel[P_PELVIS].GetZ());
                float lw = std::min(1.0f, std::max(0.0f, 1.0f - tFoot / cfg.refLookAhead)) * cfg.refLanding * authR;
                for (int s = 0; s < 2; s++) {
                    int th = s == 0 ? P_THIGH_L : P_THIGH_R, ca = s == 0 ? P_CALF_L : P_CALF_R, ft = s == 0 ? P_FOOT_L : P_FOOT_R;
                    AddGoal(P, th, NormOr(fwd * 0.6f + down * 0.82f, down), lw); AddGoal(P, ca, NormOr(-fwd * 0.45f + down * 0.9f, down), lw);
                    AddGoal(P, ft, NormOr(fwd + down * 0.2f, fwd), lw * 0.5f);
                }
                AddGoal(P, P_CHEST, NormOr(up + fwd * 0.15f, up), lw * 0.6f);
            }
        }
    }
    if (P.on || auth > 0.03f) {
        RState rs{ pos, q, com, cvel, lat, fwd, chestAx, tilt, auth, authR, r.ped ? std::min(1.0f, std::max(0.0f, r.ped->m_fHealth / 100.0f)) : 1.0f, inAir, r.standingNow };
        AddReactions(r, P, rs, dt);
    }
    // recovery preparation: straighten the limbs along the body line (works lying on the back and on the belly)
    if (prep > 0.0f) {
        P.on = true;
        for (int s = 0; s < 2; s++) {
            float sd = s == 0 ? -1.0f : 1.0f;
            int th = s == 0 ? P_THIGH_L : P_THIGH_R, ca = s == 0 ? P_CALF_L : P_CALF_R, ua = s == 0 ? P_UARM_L : P_UARM_R, fa = s == 0 ? P_FARM_L : P_FARM_R;
            AddGoal(P, th, -pelvisAx, prep); AddGoal(P, ca, -pelvisAx, prep);
            AddGoal(P, ua, NormOr(-chestAx + lat * (0.25f * sd), -chestAx), prep); AddGoal(P, fa, NormOr(-chestAx + lat * (0.2f * sd), -chestAx), prep);
        }
    }
    if (cfg.verbose && P.on && (int)(now - r.arLogCd) >= 0) {
        r.arLogCd = now + 2000;
        Logv("active ragdoll: auth %.2f (hit %.2fs ago, stun %.2f) state %s, tilt %.0f deg, capture error %.2f m, feet down %d%s", auth, r.sinceHit, r.suppress,
             r.stepLeg >= 0 ? "stepping" : r.standingNow ? "standing" : inAir ? "airborne" : "falling", tilt * 57.2958f, eLen, ng, r.bracing ? ", bracing" : "");
    }
    if (P.on) DriveJoints(r, q);
}
static void PlanActive(Rag& r, float dt) {
    PlanActiveInner(r, dt);
    if (!r.plan.on) ReleaseMotors(r);                                        // no goals this frame: every joint is passive again
}

static void ReleaseMotors(Rag& r) {
    if (!r.motorsOn) return;
    for (int i = 1; i < P_COUNT; i++) {
        jp::TwoBodyConstraint* c = r.joint[i].GetPtr(); if (!c) continue;
        if (kParts[i].hingeDir != 0) static_cast<jp::HingeConstraint*>(c)->SetMotorState(jp::EMotorState::Off);
        else { auto* sc = static_cast<jp::SwingTwistConstraint*>(c); sc->SetSwingMotorState(jp::EMotorState::Off); sc->SetTwistMotorState(jp::EMotorState::Off); }
    }
    r.motorsOn = false;
}
// aim every joint with a goal at its goal direction (see ActPlan). q[] = the bodies' rotations this frame.
// HIERARCHICAL TARGETS: the target of a joint is its child's GOAL orientation relative to its parent's GOAL orientation (the parent's current
// orientation when the parent has no goal). So when the pelvis has tipped forward and wants to be upright, the hip motors do not just hold the thigh
// where it is: they turn the pelvis back up with the reaction going down through the planted leg - that is the load path of a standing body.
static void DriveJoints(Rag& r, const jp::Quat* q) {
    const ActPlan& P = r.plan;
    const float stiff = cfg.arStiffness;
    jp::Quat qg[P_COUNT];
    for (int i = 0; i < P_COUNT; i++) qg[i] = P.gw[i] >= 0.02f ? (jp::Quat::sFromTo(q[i].RotateAxisY(), P.gdir[i]) * q[i]).Normalized() : q[i];
    for (int i = 1; i < P_COUNT; i++) {
        jp::TwoBodyConstraint* c = r.joint[i].GetPtr(); if (!c) continue;
        float gw = P.gw[i];
        bool hinge = kParts[i].hingeDir != 0;
        if (gw < 0.02f) {
            if (hinge) static_cast<jp::HingeConstraint*>(c)->SetMotorState(jp::EMotorState::Off);
            else { auto* sc = static_cast<jp::SwingTwistConstraint*>(c); sc->SetSwingMotorState(jp::EMotorState::Off); sc->SetTwistMotorState(jp::EMotorState::Off); }
            continue;
        }
        const int pa = kParts[i].parent;
        float tq = kMot[i].torque * stiff * gw;
        if (hinge) {
            auto* hc = static_cast<jp::HingeConstraint*>(c);
            jp::Vec3 h1 = hc->GetLocalSpaceHingeAxis1();                                       // hinge axis in the parent's frame
            jp::Vec3 cNow = q[pa].Conjugated() * q[i].RotateAxisY();                          // child axis in the parent's current frame
            jp::Vec3 cGoal = qg[pa].Conjugated() * P.gdir[i];                                 // wanted child axis in the parent's goal frame
            jp::Vec3 a1 = cNow - h1 * cNow.Dot(h1), d1 = cGoal - h1 * cGoal.Dot(h1);
            if (a1.Length() < 0.05f || d1.Length() < 0.05f) { hc->SetMotorState(jp::EMotorState::Off); continue; }
            float dth = std::atan2(h1.Dot(a1.Cross(d1)), a1.Dot(d1));
            float cur = hc->GetCurrentAngle();
            if (!std::isfinite(cur) || !std::isfinite(dth)) continue;
            jp::MotorSettings& ms = hc->GetMotorSettings();
            ms.mSpringSettings = jp::SpringSettings(jp::ESpringMode::FrequencyAndDamping, kMot[i].freq, 1.0f);
            ms.SetTorqueLimit(tq);
            hc->SetTargetAngle(cur + dth);                                                    // clamped to the hinge limits by Jolt
            hc->SetMotorState(jp::EMotorState::Position);
        } else {
            auto* sc = static_cast<jp::SwingTwistConstraint*>(c);
            jp::MotorSettings& ms = sc->GetSwingMotorSettings();
            ms.mSpringSettings = jp::SpringSettings(jp::ESpringMode::FrequencyAndDamping, kMot[i].freq, 1.0f);
            ms.SetTorqueLimit(tq);
            sc->SetTargetOrientationBS((qg[pa].Conjugated() * qg[i]).Normalized());
            sc->SetSwingMotorState(jp::EMotorState::Position);
            if (i == P_UARM_L || i == P_UARM_R) {                                             // upper arm: the twist motor is a damper (velocity target 0): resists spinning about its own axis
                sc->GetTwistMotorSettings().SetTorqueLimit(kArmTwistDamp * stiff);
                sc->SetTargetAngularVelocityCS(jp::Vec3::sZero());
                sc->SetTwistMotorState(jp::EMotorState::Velocity);
            } else sc->SetTwistMotorState(jp::EMotorState::Off);
        }
    }
    r.motorsOn = true;
}
// every physics step: the joint motors do the work (set up once per frame in PlanActive); here the root body (pelvis) gets its upright torque and
// the virtual support forces are applied
static void ApplyActiveGoals(Rag& r) {
    ActPlan& P = r.plan;
    if (!P.on || r.phase != 0 || r.dead) return;
    jp::BodyInterface& bi = g_phys->GetBodyInterfaceNoLock();
    const float stiff = cfg.arStiffness, damp = std::sqrt(stiff);
    float gw = P.gw[P_PELVIS];
    if (gw >= 0.01f && !r.body[P_PELVIS].IsInvalid()) {
        jp::Vec3 ax = bi.GetRotation(r.body[P_PELVIS]).RotateAxisY();
        jp::Vec3 w = bi.GetAngularVelocity(r.body[P_PELVIS]);
        jp::Vec3 err = RotVec(ax, P.gdir[P_PELVIS]);
        jp::Vec3 wAx = ax * w.Dot(ax), wPerp = w - wAx;
        jp::Vec3 tq = (err * (kPelvisKp * stiff) - wPerp * (kPelvisKd * damp) - wAx * kPelvisKdAx) * gw;
        float lim = kPelvisMax * stiff * gw, tl = tq.Length();
        if (tl > lim && tl > 1e-6f) tq = tq * (lim / tl);
        if (Finite(tq)) bi.AddTorque(r.body[P_PELVIS], tq);
    }
    if (P.pelvisForce.LengthSq() > 0.0f && Finite(P.pelvisForce)) bi.AddForce(r.body[P_PELVIS], P.pelvisForce);
    if (P.chestForce.LengthSq() > 0.0f && Finite(P.chestForce)) bi.AddForce(r.body[P_CHEST], P.chestForce);
}

// ---- wrist secondary motion (visual only). The hand is a damped pendulum hanging off the forearm: it lags when the forearm accelerates, hangs
// toward the ground, never twists about the forearm's axis and never goes beyond [ActiveRagdoll] WristMaxDegrees. State lives in the forearm's own
// frame so it keeps its meaning (flexion / deviation) however the arm turns. ----
static void UpdateWrists(Rag& r, float dt) {
    if (!cfg.wristFlex || !g_phys || dt <= 0.0f) return;
    jp::BodyInterface& bi = g_phys->GetBodyInterfaceNoLock();
    for (int s = 0; s < 2; s++) {
        int fa = s == 0 ? P_FARM_L : P_FARM_R;
        jp::Quat q = bi.GetRotation(r.body[fa]); jp::Quat qi = q.Conjugated();
        jp::Vec3 w = bi.GetAngularVelocity(r.body[fa]);
        if (!Finite(w)) { r.wristAng[s] = r.wristVel[s] = jp::Vec3::sZero(); continue; }
        if (!r.wristInit) { r.prevFarmW[s] = w; r.wristAng[s] = r.wristVel[s] = jp::Vec3::sZero(); continue; }
        jp::Vec3 alpha = qi * ((w - r.prevFarmW[s]) / dt);                           // forearm angular acceleration, in the forearm frame
        r.prevFarmW[s] = w;
        alpha.SetY(0.0f);
        jp::Vec3 dl = qi * jp::Vec3(0, 0, -1);                                       // gravity direction in the forearm frame
        jp::Vec3 eq = jp::Vec3(dl.GetZ(), 0.0f, -dl.GetX()) * 0.35f;                 // the hand hangs a little toward the ground
        const float k = 120.0f, c = 15.0f;
        int n = std::max(1, (int)std::ceil(dt / 0.02f)); float h = dt / (float)n;
        for (int i = 0; i < n; i++) {
            jp::Vec3 acc = -alpha - (r.wristAng[s] - eq) * k - r.wristVel[s] * c;
            acc.SetY(0.0f);
            r.wristVel[s] += acc * h; r.wristVel[s].SetY(0.0f);
            r.wristAng[s] += r.wristVel[s] * h; r.wristAng[s].SetY(0.0f);
        }
        float len = r.wristAng[s].Length();
        if (len > cfg.wristMax) { r.wristAng[s] *= cfg.wristMax / len; r.wristVel[s] *= 0.3f; }
        if (!Finite(r.wristAng[s])) r.wristAng[s] = r.wristVel[s] = jp::Vec3::sZero();
    }
    r.wristInit = true;
}

// ---- stagger / balance assist: for a short time after a live ped is hit, gently pull the torso and legs toward
//      upright. Fades out, and is skipped for violent impacts so those stay completely limp. (unchanged since v2.6: [Physics] StaggerAssist /
//      StaggerSeconds / StaggerStrength. In v2.7 it is the first layer of the active ragdoll: ApplyActiveGoals adds the controllers on top.) ----
static void ApplyActive(Rag& r) {
    ApplyActiveGoals(r);                                                   // v2.7 active ragdoll layer (posture, balance, steps, reflexes)
    if (!cfg.active || r.dead || r.phase != 0) return;
    float fade = 1.0f - r.age / cfg.activeSeconds;
    float limp = 1.0f - r.startSpeed / 9.0f;                               // a ped that was already running (5-7 m/s) is not held upright: that looked like running in the ragdoll
    if (fade <= 0.0f || limp <= 0.0f) return;
    float k = cfg.activeStrength * fade * limp;
    jp::BodyInterface& bi = g_phys->GetBodyInterface();
    static const int kIds[] = { P_CHEST, P_HEAD, P_THIGH_L, P_CALF_L, P_THIGH_R, P_CALF_R };
    for (int p : kIds) {
        bool torso = (p == P_CHEST || p == P_HEAD);
        jp::Vec3 want = torso ? jp::Vec3(0, 0, 1) : jp::Vec3(0, 0, -1);        // torso points up, legs point down
        jp::Vec3 axis = bi.GetRotation(r.body[p]).RotateAxisY();                // capsules are built along local Y = segA->segB
        jp::Vec3 err = axis.Cross(want);
        jp::Vec3 w = bi.GetAngularVelocity(r.body[p]);
        jp::Vec3 torque = (err * 0.6f - w * 0.08f) * (r.mass[p] * k * (torso ? 1.0f : 0.6f));
        if (Finite(torque)) bi.AddTorque(r.body[p], torque);
    }
}

// ---- after the physics step. Returns true when this ragdoll is finished and was removed. ----
static bool g_diagDone = false;
static bool PostStep(size_t index, float dt) {
    Rag& r = *g_rags[index];

    // v2.8: a dead ragdoll is over when the game brings the ped back (hospital respawn after WASTED, a script, a cheat), and a dead PLAYER that
    // the game moves far away is a respawn: the corpse is released, never carried along to the hospital
    if (r.phase == 0 && r.dead) {
        const bool playerRag = (r.ped == FindPlayerPed(-1));
        if ((r.ped->m_fHealth > 0.0f && !PedInDeathState(r.ped)) || (playerRag && r.forceEnd)) {
            Log("death: the %s is alive / moved again (health %.0f, ped state %d) - the dead ragdoll is released", playerRag ? "player" : "ped", r.ped->m_fHealth, PedStateOf(r.ped));
            FinishRag(index, false); return true;
        }
    }

    // phase 1: the skeleton belongs to GTA again, we only cross-fade into it (done in the render hook)
    if (r.phase == 1) {
        if (InVehicle(r.ped) || PedClumpPtr(r.ped) != r.clump || r.ped->m_fHealth <= 0.0f) { FinishRag(index, false); return true; }
        r.blendT += dt;
        r.getupT += dt;
        SetPedVel(r.ped, CVector(0, 0, 0));                              // nothing may slide the ped while it gets up
        bool animDone = true;
        if (r.animOn) animDone = RecEnforce(r);
        SetPedHeading(r.ped, r.getupHeading);                          // also tells the game's AI (m_fHeadingCurrent / Goal): it must not turn the ped back during the get-up
#if !RD_PED_RENDER_EVENT
        RecRender(r);
#endif
        bool blendDone = r.blendT >= cfg.getUpBlend;
        if (blendDone && animDone) { Logv("get-up finished (%.2f s)", r.getupT); FinishRag(index, false); return true; }
        if (r.getupT >= r.getupMax) { Log("get-up did not finish within %.1f s - handing the ped back to the game", r.getupMax); FinishRag(index, false); return true; }
        return false;
    }

    jp::BodyInterface& bi = g_phys->GetBodyInterface();

    // the ped got into a vehicle or changed model: stop touching it
    if (InVehicle(r.ped) || PedClumpPtr(r.ped) != r.clump) { Log("ragdoll ended: ped entered a vehicle or its model changed"); FinishRag(index, false); return true; }

    // did the game overwrite our last bone write? (checked once, logged once)
    if (r.wroteOnce && !g_diagDone) {
        RpClump* clump = (RpClump*)PedClumpPtr(r.ped);
        std::vector<jp::Mat44> cur;
        if (clump && ReadSkeleton(clump, cur) && !cur.empty()) {
            g_diagDone = true;
            float dif = (cur[0].GetTranslation() - r.lastNode0).Length();
            if (dif < 0.002f) Log("CHECK: the ragdoll pose survives until the next frame - bone writing from gameProcessEvent works.");
            else Log("CHECK: the game OVERWRITES the ragdoll pose every frame (difference %.3f m). The render hook is enabled; if this occurs, skeleton data is being rejected or the pose is invalid.", dif);
        }
    }

    float maxSpeed = 0.0f;
    bool bad = false;
    for (int p = 0; p < P_COUNT; p++) if (!Finite(bi.GetCenterOfMassPosition(r.body[p]))) { bad = true; break; }
    if (!bad) GroundRescue(r);                                           // safety net: nothing may stay under the ground (never snaps to a wall top)
    for (int p = 0; p < P_COUNT && !bad; p++) {
        jp::Vec3 com = bi.GetCenterOfMassPosition(r.body[p]);
        jp::Quat q = bi.GetRotation(r.body[p]);
        if (!Finite(com)) { bad = true; break; }
        r.curT[p] = jp::Mat44::sRotationTranslation(q, com);
        float sp = bi.GetLinearVelocity(r.body[p]).Length();
        if (sp > maxSpeed) maxSpeed = sp;
    }
    if (bad) { Log("ragdoll produced an invalid position - ended and the ped was put back"); FinishRag(index, true); return true; }
    r.hasPose = true;
    // ---- v2.8 render pose: physics runs at a fixed rate, frames do not. Drawing the newest physics state makes the pose advance 0, 1 or 2 steps
    // per frame at random, and at 35 m/s that is a 0.6 m stutter the camera follows. The pose that is drawn is the state between the last two
    // steps, at the fraction of a step that is left over in the accumulator ----
    {
        if (!r.hasPrev) { for (int p = 0; p < P_COUNT; p++) r.prevT[p] = r.curT[p]; r.hasPrev = true; }
        float alpha = (cfg.smoothRender && g_stepH > 0.0f) ? std::min(1.0f, std::max(0.0f, g_accum / g_stepH)) : 1.0f;
        for (int p = 0; p < P_COUNT; p++) {
            jp::Vec3 a = r.prevT[p].GetTranslation(), b = r.curT[p].GetTranslation();
            jp::Quat qa = r.prevT[p].GetQuaternion(), qb = r.curT[p].GetQuaternion();
            if (qa.Dot(qb) < 0.0f) qb = -qb;
            jp::Quat qi = (qa + (qb - qa) * alpha).Normalized();            // nlerp: the rotation between two steps is tiny
            if (!Finite(a) || !Finite(b)) { r.drawT[p] = r.curT[p]; continue; }
            r.drawT[p] = jp::Mat44::sRotationTranslation(qi, a + (b - a) * alpha);
        }
    }

    // pairs that were switched off only because they overlapped at the start become solid again as soon as they have moved apart
    if (r.filter && ((++r.pairTick) % 3) == 0) {
        for (int i = 0; i < P_COUNT; i++) for (int j = i + 1; j < P_COUNT; j++) {
            if (!((r.pending[i] >> j) & 1u)) continue;
            float gap = SegSegDist(XfPoint(r.curT[i], r.localA[i]), XfPoint(r.curT[i], r.localB[i]),
                                   XfPoint(r.curT[j], r.localA[j]), XfPoint(r.curT[j], r.localB[j])) - (kParts[i].radius + kParts[j].radius) * cfg.radiusScale;
            // leg-vs-leg pairs become solid as soon as they no longer penetrate (they used to wait for 5 cm, so the legs could cross each
            // other while they were still "off"); everything else keeps the 5 cm margin
            auto isLeg = [](int q) { return q == P_THIGH_L || q == P_CALF_L || q == P_THIGH_R || q == P_CALF_R || q == P_FOOT_L || q == P_FOOT_R; };
            bool legPair = isLeg(i) && isLeg(j);
            if (gap > (legPair ? 0.005f : 0.05f)) {
                r.filter->noCollide[i] &= (uint16_t)~(1u << j); r.filter->noCollide[j] &= (uint16_t)~(1u << i);
                r.pending[i] &= (uint16_t)~(1u << j);           r.pending[j] &= (uint16_t)~(1u << i);
            }
        }
    }

    // the ped follows the pelvis, so camera, targeting and AI stay with the body
    // The entity (camera target) follows the pelvis at rest, but a tumbling body's pelvis wobbles +-0.3 m around its centre of mass while the
    // centre of mass itself flies a smooth arc. The offset between the two is low-passed with a time constant that grows with speed, so the
    // camera sees the smooth arc in flight and the pelvis when the body lies still.
    jp::Vec3 pelDraw = r.drawT[P_PELVIS].GetTranslation();
    if (cfg.smoothRender) {
        jp::Vec3 comD = jp::Vec3::sZero(), comV = jp::Vec3::sZero(); float Mt = 0.0f;
        for (int p = 0; p < P_COUNT; p++) { comD += r.drawT[p].GetTranslation() * r.mass[p]; comV += bi.GetLinearVelocity(r.body[p]) * r.mass[p]; Mt += r.mass[p]; }
        if (Mt > 1.0f) {
            comD /= Mt; comV /= Mt;
            jp::Vec3 rel = pelDraw - comD;
            float spd = comV.Length();
            float k = SmoothBetween(spd, cfg.anchorSpeedLo, cfg.anchorSpeedHi);
            float tau = cfg.anchorSlowTau + (cfg.anchorFastTau - cfg.anchorSlowTau) * k;
            if (!r.relInit || !Finite(r.relLP)) { r.relLP = rel; r.relInit = true; }
            else r.relLP += (rel - r.relLP) * (1.0f - std::exp(-dt / tau));
            if (Finite(r.relLP)) pelDraw = comD + r.relLP;
        }
    }
    CVector pelC = ToC(pelDraw);
    // Never let the GTA actor origin follow a pelvis that has already penetrated the map.
    float groundZ = 0.0f;
    bool haveGround = SmoothGround(r, pelC.x, pelC.y, groundZ);
    if (haveGround && pelC.z < groundZ + 0.20f)
        pelC.z = groundZ + 0.20f;
    CVector entityPos(pelC.x + r.pedToPelvis.x,
                      pelC.y + r.pedToPelvis.y,
                      pelC.z + r.pedToPelvis.z);
    // Aiming / punching while the PLAYER ragdolls. The skeleton is written in world space, so the entity origin only matters for gameplay:
    // camera, auto-aim, line-of-sight offsets of scripts (e.g. 04C4 store_coords with_offset 0 1 0.4) and melee reach. With the origin on the
    // floor next to a lying body those rays start inside the ground / kerb and hit it at once, so the player could not target anything.
    // The origin is kept at standing height above the ground instead (the visible body is unaffected).
    const bool isPlayerRag = (r.ped == FindPlayerPed(-1));
    if (isPlayerRag && cfg.liftPlayerOrigin && haveGround) {                   // v2.8: also while dead - the game's death camera expects the origin at standing height
        float want = groundZ + cfg.aimOriginHeight;
        if (entityPos.z < want) entityPos.z = want;
    }
    if (!r.attached) SetPedPos(r.ped, entityPos);                                // v2.9: while attached the game owns the placement (we hang from it)
    SetPedVel(r.ped, CVector(0, 0, 0));
    if (isPlayerRag && cfg.keepStanding && r.ped->m_fHealth > 0.0f) {
        // the game recomputes "standing" from ground collision, which is off while we own the ped; left alone the player drops into the in-air /
        // fall tasks, and those do not allow aiming or fighting
        SetPedIsStanding(r.ped, true); SetPedWasStanding(r.ped, true);
        SetPedIsInTheAir(r.ped, false); SetPedIsLanding(r.ped, false);
    }
    if (isPlayerRag && cfg.verbose) {
        DWORD tk = GetTickCount();
        if ((int)(tk - r.diagNext) >= 0) {
            r.diagNext = tk + 2000;
            Log("player ragdoll state: usesCollision=%d standing=%d inAir=%d hierarchyLocked=%d originAboveGround=%.2f", (int)PedCollision(r.ped), (int)PedIsStanding(r.ped), (int)PedIsInTheAir(r.ped), (int)PedHierarchyLocked(r.ped), haveGround ? entityPos.z - groundZ : -99.0f);
        }
    }
    LockPedHierarchy(r.ped, true);
    SetPedVisible(r.ped, true);
    if (!r.attached) r.lastPos = entityPos;
    if (!r.attached && r.releaseGrace > 0.0f) r.releaseGrace = std::max(0.0f, r.releaseGrace - dt);
    UpdateWrists(r, dt);
    WriteBones(r);

    r.age += dt;
    r.restTimer = maxSpeed < cfg.restSpeed ? r.restTimer + dt : 0.0f;
    bool alive = r.ped->m_fHealth > 0.0f;
    if (!alive) r.dead = true;
    if (!alive) {
        if (!PedInDeathState(r.ped)) {
            r.deadNoStateT += dt;
            if (r.deadNoStateT > 0.5f && !r.killSent) {                  // health is 0 but no die task ran for half a second (another mod / script wrote it)
                r.killSent = true;
                bool ok = KillPedLikeGame(r.ped);
                Log("death: %s has 0 health but the game ped state is %d (not DIE / DEAD) - %s", isPlayerRag ? "the player" : "a ped", PedStateOf(r.ped), ok ? "the game was told to kill it (CTaskComplexDie)" : "this SDK cannot queue the die task");
            }
        } else r.deadNoStateT = 0.0f;
        if (isPlayerRag && !r.deathLogged) { r.deathLogged = true; Log("death: the player died while ragdolling (ped state %d)", PedStateOf(r.ped)); }
    }
#if RD_HAS_ANIMMGR
    if ((r.animCullT += dt) > 0.4f) {                                    // keep facial / partial animations from piling up while the hierarchy is locked
        r.animCullT = 0.0f;
        if (RpClump* cl = (RpClump*)PedClumpPtr(r.ped)) { int n = RecThinStacked(cl, (RdAssoc*)nullptr); if (n > 0) Logv("ragdoll: %d stacked facial / partial animations cut", n); }
    }
#endif
    if (alive && cfg.voicesEnabled) {                                    // falling / thrown through the air: scream once per flight
        jp::Vec3 pv = bi.GetLinearVelocity(r.body[P_PELVIS]);
        float gz = 0.0f; bool hg = SmoothGround(r, pelC.x, pelC.y, gz);
        float h = hg ? r.curT[P_PELVIS].GetTranslation().GetZ() - gz : 0.0f;
        if (hg && h > 0.8f && pv.Length() > 6.0f) {
            r.airT += dt;
            if (r.airT > 0.35f && !r.screamed) { r.screamed = true; RagVoice(r, true); }
        } else { r.airT = 0.0f; if (hg && h < 0.5f) r.screamed = false; }
    }

    if (r.dead) {
        if (r.forceEnd) { FinishRag(index, false); return true; }
        if (!cfg.deadStays && !r.attached && r.releaseGrace <= 0.0f && r.age >= cfg.recoverAfter && r.restTimer > 1.0f) { FinishRag(index, false); return true; }
        return false;
    }
    bool want = r.forceEnd || (r.age >= r.duration && r.restTimer > 0.5f) || (r.recovered && !r.dead);      // r.recovered: standing balanced again ([Balance] EndWhenRecovered)
    if (!r.forceEnd && (r.attached || r.releaseGrace > 0.0f)) want = false;                                  // v2.9: hanging from an attachment / just released: the ragdoll goes on
    if (want) {
        if (!cfg.getUp) { FinishRag(index, true); return true; }                 // old behaviour: snap upright
        if (!SafeToGetUp(r) && r.waitTimer < cfg.getUpMaxWait) {                 // under a car / wedged in a wall: stay down and wait
            if (r.waitTimer == 0.0f) Logv("get-up postponed: no room to stand");
            r.waitTimer += dt;
            return false;
        }
        if (RecBegin(r)) return false;
        FinishRag(index, true); return true;                                     // could not do the nice version: fall back
    }
    return false;
}

// ===================== triggers / main loop =====================
struct PedMem { CVector vel; float health = 100.0f; bool wasAlive = true; bool init = false; DWORD vehUntil = 0, nextNearLog = 0; int deathRetry = 0;
                std::string pendingAnim; int animRetry = 0; bool immuneLogged = false;      // animation trigger waiting for a usable skeleton / immunity note
                DWORD scriptUntil = 0; int constFrames = 0;       // scriptUntil: a script changed this ped's velocity recently
                DWORD pedHitUntil = 0;                            // v2.9: a ragdolling ped just knocked this one down - not again for a moment
                std::vector<char> animOn; };                     // per animation slot: is it playing on this ped right now?

static std::unordered_map<CPed*, PedMem> g_mem;

// ---- which velocity is a script's (083C / set actor velocity) and which is the game's own physics? ----
// CTheScripts::Process (which also runs CLEO scripts) is bracketed: the velocity of every ped is recorded before and after the scripts.
// A change made inside that bracket is a script's. The fall trigger (the only one that reads velocity) ignores peds a script has
// touched in the last moment, so a super-run / super-jump / wind-blow script can never start a ragdoll by itself. A script velocity is
// still applied to a ped that is ALREADY ragdolling (SyncBefore). If the SDK has no processScriptsEvent the plain heuristic in Process
// (a long constant speed is not ballistic physics) is used instead.
static std::unordered_map<CPed*, CVector> g_preScript;
// The player may not punch / swing a melee weapon / use a gift item while ragdolling. The fire button is cleared BEFORE the scripts and the
// ped processing read it, only when the active weapon is unarmed, melee or a gift (slots 0, 1, 10): guns keep working.
template <class PD> static void ClearFireButton() {
    if constexpr (requires(PD* pad) { pad->NewState.ButtonCircle; }) {
        PD* pad = PD::GetPad(0);
        if (pad) {
            pad->NewState.ButtonCircle = 0;
            if constexpr (requires(PD* q) { q->OldState.ButtonCircle; }) pad->OldState.ButtonCircle = 0;
        }
    }
}
// A ragdolling ped (player or NPC, living) must not fight: its attack / event-response tasks are cleared every frame while its active weapon is
// unarmed, melee or a gift item (slots 0, 1, 10). Gun tasks are never touched (a gun slot is skipped), so shooting keeps working.
template <class P> static void ClearMeleeTasks(P* p) {
    if constexpr (requires { p->m_pIntelligence->m_TaskMgr; }) {
        if (!p->m_pIntelligence) return;
        auto& tm = p->m_pIntelligence->m_TaskMgr;
        if constexpr (requires { tm.SetTaskSecondary(nullptr, 0); }) tm.SetTaskSecondary(nullptr, 0);      // TASK_SECONDARY_ATTACK (melee only here)
        if constexpr (requires { tm.ClearTaskEventResponse(); }) tm.ClearTaskEventResponse();
    }
}
static void BlockMeleeTasks() {
    if (!cfg.blockMelee || !cfg.enabled) return;
    for (Rag* r : g_rags) {
        if (r->phase != 0 || !r->ped || r->ped->m_fHealth <= 0.0f) continue;
        int slot = PedActiveSlot(r->ped);
        if (slot == 0 || slot == 1 || slot == 10) ClearMeleeTasks(r->ped);
    }
}
static void BlockMeleeWhileRagdoll() {
    BlockMeleeTasks();
#if RD_HAS_PAD
    if (!cfg.blockMelee || !cfg.enabled || g_rags.empty()) return;
    CPed* pl = FindPlayerPed(-1);
    Rag* r = pl ? FindRag(pl) : nullptr;
    if (!r || r->phase != 0) return;
    int slot = PedActiveSlot(pl);
    if (slot == 0 || slot == 1 || slot == 10) ClearFireButton<CPad>();
#endif
}
static void ScriptsBefore() {
    BlockMeleeWhileRagdoll();
    g_preScript.clear();
    if (g_failed || !cfg.enabled || !g_phys) return;
    std::vector<CPed*> peds;
    if (!EnumPeds(peds)) { if (CPed* pl = FindPlayerPed(-1)) peds.push_back(pl); }
    for (CPed* q : peds) if (q) g_preScript[q] = PedVel(q);
}
static void ScriptsAfter() {
    if (g_preScript.empty()) return;
    DWORD t = CTimer::m_snTimeInMilliseconds;
    std::vector<CPed*> peds;
    if (!EnumPeds(peds)) { if (CPed* pl = FindPlayerPed(-1)) peds.push_back(pl); }
    for (CPed* q : peds) {
        auto it = g_preScript.find(q);
        if (!q || it == g_preScript.end()) continue;
        CVector v = PedVel(q), o = it->second;
        float dx = v.x - o.x, dy = v.y - o.y, dz = v.z - o.z;
        if (dx * dx + dy * dy + dz * dz < 0.002f * 0.002f) continue;      // unchanged by the scripts
        g_mem[q].scriptUntil = t + 1200;
        if (Rag* r = FindRag(q)) { r->scriptTouch = t; r->scriptVel = ToJ(v) * cfg.velUnits; r->scriptPending = true; }
    }
    g_preScript.clear();
}
template <class EV> static bool HookScripts() {
    if constexpr (requires { EV::processScriptsEvent.before += ScriptsBefore; EV::processScriptsEvent += ScriptsAfter; }) {
        EV::processScriptsEvent.before += ScriptsBefore;
        EV::processScriptsEvent += ScriptsAfter;
        return true;
    } else return false;
}
// ---- animation-based trigger: returns the name of a listed animation that started playing on this ped since the last frame ----
// The animation is found by name among the animations the game is playing on the ped (CAnimBlendAssociation list), so it works for vanilla
// and for custom .ifp animations (the .ifp only has to be loaded by whatever plays it). Only the START counts (rising edge), so a long
// animation does not start a ragdoll again and again.
static const char* AnimTriggerHit(CPed* p, PedMem& m) {
    size_t n = cfg.animNames.size();
    if (!cfg.onAnimation || n == 0) { if (!m.animOn.empty()) m.animOn.clear(); return nullptr; }
#if RD_HAS_ANIMMGR
    void* clump = PedClumpPtr(p);
    if (!clump) return nullptr;
    bool first = (m.animOn.size() != n);              // first look (or the slot list changed): remember what is playing, do not trigger
    if (first) m.animOn.assign(n, 0);
    const char* hit = nullptr;
    for (size_t i = 0; i < n; i++) {
        RdAssoc* a = FindAssoc(clump, cfg.animNames[i].c_str());
        bool on = a && AssocBlend(a) > 0.01f;
        // rising edge, or - on the very first look at this ped - an animation that has only just started (a script that spawns a ped and plays
        // pimpact on it in the same frame, or a ped streaming into range: the old code swallowed that first sighting, so only the player, who
        // is always watched from the start, ever triggered)
        float at = a ? AssocTime(a) : -1.0f;
        bool fresh = on && !m.animOn[i] && (!first || (at >= 0.0f && at < 0.35f));
        if (fresh && !hit) hit = cfg.animNames[i].c_str();
        m.animOn[i] = on ? 1 : 0;
    }
    return hit;
#else
    (void)p; return nullptr;
#endif
}
struct Request { CPed* ped; int action; };            // 1 start, 2 stop (get-up), 3 snap recovery
static std::vector<Request> g_requests;
static DWORD g_lastN = 0, g_lastNet = 0;
static bool g_samp = false, g_mta = false;
static bool g_kReload = false, g_kToggle = false, g_kTest = false, g_testReq = false;
static std::vector<VehInfo> g_vehs;

static bool Eligible(CPed* p, CPed* player, const CVector& playerPos, bool localOnly) {
    if (!p) return false;
    if (localOnly && p != player) return false;
    if (p == player ? !cfg.affectPlayer : !cfg.affectPeds) return false;
    if (InVehicle(p)) return false;
    if (!PedClumpPtr(p)) return false;
    CVector pp = PedPos(p);
    float dx = pp.x - playerPos.x, dy = pp.y - playerPos.y, dz = pp.z - playerPos.z;
    return dx * dx + dy * dy + dz * dz <= cfg.radius * cfg.radius;
}
static CVector Scale3(const CVector& v, float s) { return CVector(v.x * s, v.y * s, v.z * s); }

// ---- impact triggers ----
// A moving vehicle's box (grown a little) contains the ped and the two are closing fast enough -> ragdoll with the car's momentum.
static bool VehicleHit(CPed* p, const CVector& pedVel, CVector& outVel) {
    if (!cfg.onVehicleHit || g_vehs.empty()) return false;
    jp::Vec3 pp = ToJ(PedPos(p)), pv = ToJ(pedVel) * cfg.velUnits;
    for (const VehInfo& vi : g_vehs) {
        if (vi.vel.Length() < cfg.vehicleHitSpeed) continue;
        jp::Vec3 d = pp - vi.m.GetTranslation();
        jp::Vec3 local(d.Dot(vi.m.GetAxisX()), d.Dot(vi.m.GetAxisY()), d.Dot(vi.m.GetAxisZ()));
        jp::Vec3 lc = local - vi.ctr;
        if (std::fabs(lc.GetX()) > vi.half.GetX() + 0.45f || std::fabs(lc.GetY()) > vi.half.GetY() + 0.45f || std::fabs(lc.GetZ()) > vi.half.GetZ() + 0.9f) continue;
        if ((vi.vel - pv).Length() < cfg.vehicleHitSpeed) continue;
        jp::Vec3 v = vi.vel * cfg.vehicleHitTransfer + jp::Vec3(0, 0, 2.0f);
        outVel = CVector(v.GetX(), v.GetY(), v.GetZ());
        return true;
    }
    return false;
}
// Health dropped sharply this frame (explosion, gunshot, melee...). GTA's SDK does not tell us where the hit came from,
// so keep whatever velocity the ped has and add a stagger backwards from the way it was facing, scaled by the damage.
static CVector DamageVel(CPed* p, const CVector& v, float drop) {
    CVector out = Scale3(v, cfg.velUnits);
    jp::Mat44 pm;
    if (PedMatrix(p, pm)) {
        jp::Vec3 fwd = pm.GetAxisY();
        float k = std::min(1.0f, drop / std::max(1.0f, cfg.damageThreshold * 3.0f)) * cfg.damageImpulse;
        out.x -= fwd.GetX() * k; out.y -= fwd.GetY() * k; out.z += 0.5f * k;
    }
    return out;
}

// ---- collision proxies: vehicles and standing peds are kinematic bodies that push the ragdolls ----
struct Proxy { jp::BodyID id; jp::Vec3 half = jp::Vec3::sZero(); int stamp = 0;
               jp::Vec3 p0 = jp::Vec3::sZero(), p1 = jp::Vec3::sZero(); jp::Quat q0 = jp::Quat::sIdentity(), q1 = jp::Quat::sIdentity(); double t0 = 0.0, t1 = 0.0; bool teleport = false; };
static std::unordered_map<const void*, Proxy> g_pedProx, g_vehProx;
static int g_stamp = 0;
static void DestroyProxy(Proxy& p) {
    if (g_phys && !p.id.IsInvalid()) {
        jp::BodyInterface& bi = g_phys->GetBodyInterface();
        if (bi.IsAdded(p.id)) bi.RemoveBody(p.id);
        bi.DestroyBody(p.id);
    }
    p.id = jp::BodyID();
}
static void ClearProxies() {
    for (auto& kv : g_pedProx) DestroyProxy(kv.second);
    for (auto& kv : g_vehProx) DestroyProxy(kv.second);
    g_pedProx.clear(); g_vehProx.clear();
}
static void SweepProxies(std::unordered_map<const void*, Proxy>& m) {
    for (auto it = m.begin(); it != m.end();) {
        if (it->second.stamp != g_stamp) { DestroyProxy(it->second); it = m.erase(it); } else ++it;
    }
}
static jp::BodyID MakeProxyBody(const jp::Shape* shape, const jp::Vec3& pos, const jp::Quat& rot, uint64_t userData) {
    jp::BodyInterface& bi = g_phys->GetBodyInterface();
    jp::BodyCreationSettings bcs(shape, jp::RVec3(pos), rot, jp::EMotionType::Kinematic, Layers::MOVING);
    bcs.mFriction = 0.6f;
    bcs.mRestitution = 0.0f;
    bcs.mUserData = userData;
    jp::Body* b = bi.CreateBody(bcs);
    if (!b) return jp::BodyID();
    bi.AddBody(b->GetID(), jp::EActivation::Activate);
    return b->GetID();
}
static void MoveProxy(Proxy& px, const jp::Vec3& pos, const jp::Quat& rot, float dt) {
    jp::BodyInterface& bi = g_phys->GetBodyInterface();
    if ((bi.GetPosition(px.id) - pos).Length() > 4.0f) bi.SetPositionAndRotation(px.id, pos, rot, jp::EActivation::Activate);   // teleported
    else bi.MoveKinematic(px.id, pos, rot, dt);
}
// v2.9: the game entity is sampled once per FRAME but the physics runs in fixed STEPS. MoveKinematic(target, dt) sets a velocity that reaches the target
// in dt, and the step then integrates that velocity for the whole step. In slow motion many frames pass between two steps: every frame re-aimed the proxy at an
// ever further target from a body that had not moved yet, so the velocity grew with the number of frames since the last step (up to ~10x the real speed at
// 0.1x) and the next step threw the proxy far past the car / ped - the ragdolls next to it were hit by phantom impacts and shook. Now each frame only records a
// sample (time + pose) and every physics step moves the proxy to the position the entity had at the END OF THAT STEP, interpolated between the samples.
static void PushProxySample(Proxy& px, const jp::Vec3& pos, const jp::Quat& rot) {
    jp::BodyInterface& bi = g_phys->GetBodyInterface();
    if (px.t1 <= 0.0) { px.p0 = px.p1 = pos; px.q0 = px.q1 = rot; px.t0 = px.t1 = g_gameTime; return; }
    px.p0 = px.p1; px.q0 = px.q1; px.t0 = px.t1;
    px.p1 = pos; px.q1 = rot; px.t1 = g_gameTime;
    if ((px.p1 - px.p0).Length() > 4.0f) { px.teleport = true; px.p0 = px.p1; px.q0 = px.q1; }
    (void)bi;
}
static void DriveProxiesForStep(std::unordered_map<const void*, Proxy>& m, double stepEnd, float h) {
    jp::BodyInterface& bi = g_phys->GetBodyInterface();
    for (auto& kv : m) {
        Proxy& px = kv.second;
        if (px.id.IsInvalid() || px.t1 <= 0.0) continue;
        if (px.teleport) { bi.SetPositionAndRotation(px.id, px.p1, px.q1, jp::EActivation::Activate); px.teleport = false; continue; }
        double span = px.t1 - px.t0;
        float u = span > 1e-6 ? (float)std::min(1.0, std::max(0.0, (stepEnd - px.t0) / span)) : 1.0f;
        jp::Vec3 pos = px.p0 + (px.p1 - px.p0) * u;
        jp::Quat rot = px.q0.SLERP(px.q1, u);
        bi.MoveKinematic(px.id, pos, rot, h);
    }
}
static void UpdateProxies(float dt, const std::vector<CPed*>& peds) {
    if (!g_phys) return;
    jp::BodyInterface& bi = g_phys->GetBodyInterface();
    g_stamp++;
    std::vector<jp::Vec3> centers;
    for (Rag* r : g_rags) if (r->phase == 0 && !r->body[P_PELVIS].IsInvalid()) centers.push_back(bi.GetCenterOfMassPosition(r->body[P_PELVIS]));
    if (centers.empty()) { ClearProxies(); return; }
    float range2 = cfg.proxyRange * cfg.proxyRange;
    auto nearRag = [&](const jp::Vec3& p) { for (const jp::Vec3& c : centers) if ((c - p).LengthSq() < range2) return true; return false; };
    float mdt = std::max(dt, 0.001f);
    const bool sync = cfg.proxyStepSync;

    if (cfg.collidePeds) {
        static const jp::Quat kUpright = jp::Quat::sRotation(jp::Vec3::sAxisX(), 1.5707963f);      // capsule axis Y -> world Z
        for (CPed* p : peds) {
            if (!p || FindRag(p) || InVehicle(p) || p->m_fHealth <= 0.0f || !PedClumpPtr(p)) continue;
            jp::Vec3 pos = ToJ(PedPos(p));
            if (!Finite(pos) || !nearRag(pos)) continue;
            auto it = g_pedProx.find(p);
            if (it == g_pedProx.end()) {
                Proxy px;
                px.id = MakeProxyBody(new jp::CapsuleShape(0.6f, 0.3f), pos, kUpright, (uint64_t)(uintptr_t)p | 1u);
                if (px.id.IsInvalid()) continue;
                px.p0 = px.p1 = pos; px.q0 = px.q1 = kUpright; px.t0 = px.t1 = g_gameTime;
                it = g_pedProx.emplace((const void*)p, px).first;
            } else if (sync) PushProxySample(it->second, pos, kUpright);
            else MoveProxy(it->second, pos, kUpright, mdt);
            it->second.stamp = g_stamp;
        }
    }
    if (cfg.collideVehicles) {
        for (const VehInfo& vi : g_vehs) {
            jp::Vec3 c = vi.m.GetTranslation() + vi.m.GetAxisX() * vi.ctr.GetX() + vi.m.GetAxisY() * vi.ctr.GetY() + vi.m.GetAxisZ() * vi.ctr.GetZ();
            if (!Finite(c) || !nearRag(c)) continue;
            jp::Quat q = OrthoQuat(vi.m);
            auto it = g_vehProx.find(vi.key);
            if (it != g_vehProx.end() && (it->second.half - vi.half).Length() > 0.05f) { DestroyProxy(it->second); g_vehProx.erase(it); it = g_vehProx.end(); }   // model changed
            if (it == g_vehProx.end()) {
                Proxy px; px.half = vi.half;
                px.id = MakeProxyBody(new jp::BoxShape(vi.half), c, q, (uint64_t)(uintptr_t)vi.key | 2u);
                if (px.id.IsInvalid()) continue;
                px.p0 = px.p1 = c; px.q0 = px.q1 = q; px.t0 = px.t1 = g_gameTime;
                it = g_vehProx.emplace(vi.key, px).first;
            } else if (sync) PushProxySample(it->second, c, q);
            else MoveProxy(it->second, c, q, mdt);
            it->second.stamp = g_stamp;
        }
    }
    SweepProxies(g_pedProx);
    SweepProxies(g_vehProx);
}

// ===================== impacts, weapon hits, sounds, voices =====================
static CVector g_listener(0, 0, 0);
static DWORD g_lastSnd = 0;
static int SoundVariants(const std::string& base) {
    auto it = g_soundCache.find(base);
    if (it != g_soundCache.end()) return it->second;
    int n = 0;
    for (int i = 1; i <= 9; i++) {
        std::string f = cfg.soundDir + base + "_" + std::to_string(i) + ".wav";
        if (GetFileAttributesA(f.c_str()) != INVALID_FILE_ATTRIBUTES) n = i; else break;
    }
    g_soundCache[base] = n;
    return n;
}
// one of the base_1.wav .. base_9.wav samples (random variant), only near the player, at most one every 70 ms (PlaySound has one channel:
// a new sound replaces the one still playing, so the rate limit keeps short impacts from cutting each other off)
static bool PlayRagSound(const char* base, const jp::Vec3& at) {
    if (!cfg.soundsEnabled) return false;
    DWORD now = GetTickCount();
    if ((int)(now - g_lastSnd) < 70) return false;
    float dx = at.GetX() - g_listener.x, dy = at.GetY() - g_listener.y, dz = at.GetZ() - g_listener.z;
    if (dx * dx + dy * dy + dz * dz > cfg.soundRange * cfg.soundRange) return false;
    int n = SoundVariants(base);
    if (n <= 0) return false;
    std::string f = cfg.soundDir + base + "_" + std::to_string(1 + rand() % n) + ".wav";
    g_lastSnd = now;
    PlaySoundA(f.c_str(), nullptr, SND_FILENAME | SND_ASYNC | SND_NODEFAULT);
    return true;
}
// panic / pain voice: the game's own ped speech (CPed::Say with the phrase id from the INI) or, when no id is set, voice_pain_N.wav / voice_scream_N.wav
static void RagVoice(Rag& r, bool scream) {
    if (!cfg.voicesEnabled || !r.ped || r.ped->m_fHealth <= 0.0f) return;
    DWORD now = GetTickCount();
    if ((int)(now - r.voiceCd) < (int)(cfg.voiceCooldown * 1000.0f)) return;
    r.voiceCd = now;
    int ph = scream ? cfg.phraseScream : cfg.phrasePain;
    if (ph > 0 && PedSay(r.ped, ph)) return;
    PlayRagSound(scream ? "voice_scream" : "voice_pain", ToJ(PedPos(r.ped)));
}
// give the whole ragdoll a velocity change (a throw); the part that was hit gets a bit more
static void ThrowRag(Rag& r, const jp::Vec3& dirIn, float speed, int hitPart) {
    if (!Finite(dirIn) || dirIn.LengthSq() < 1e-6f || !(speed > 0.0f)) return;
    jp::Vec3 dir = dirIn.Normalized();
    jp::BodyInterface& bi = g_phys->GetBodyInterface();
    for (int p = 0; p < P_COUNT; p++) {
        if (r.body[p].IsInvalid()) continue;
        float share = (p == hitPart) ? 1.5f : 1.0f;
        bi.SetLinearVelocity(r.body[p], bi.GetLinearVelocity(r.body[p]) + dir * (speed * kLagLin[p] * share));
    }
    ActHit(r, std::min(1.0f, speed / (cfg.arStunSpeed * 1.5f)), 0.6f);          // a bullet / melee hit: the controllers stagger again after their reaction delay
    if (hitPart >= 0 && !r.body[hitPart].IsInvalid()) {
        jp::Vec3 spin = jp::Vec3(0, 0, 1).Cross(dir) * (speed * 0.25f);
        if (Finite(spin)) bi.SetAngularVelocity(r.body[hitPart], bi.GetAngularVelocity(r.body[hitPart]) + spin);
    }
}
static void HurtRag(Rag& r, float dmg, DWORD now) {
    CPed* p = r.ped;
    if (!p || p->m_fHealth <= 0.0f || (int)(now - r.dmgCd) < 500) return;
    if (PedCollisionProof(p) || PedImmune(p, p == FindPlayerPed(-1))) return;      // 02AB collision-proof / immune peds take no collision damage
    dmg = std::min(dmg, 35.0f);
    if (dmg < 1.0f) return;
    r.dmgCd = now;
    float before = p->m_fHealth;
    float arm = p->m_fArmour;
    if (arm > 0.0f) { float a = std::min(arm, dmg); p->m_fArmour -= a; dmg -= a; }
    DamagePed(p, dmg);                                        // lethal damage goes through the game's die task (see KillPedLikeGame)
    r.prevHealth -= (before - p->m_fHealth);                  // our own damage is not a "weapon hit" for the health-loss reaction
}

// ---- called right after the physics step with the contacts that started during it ----
// v2.9 RAGDOLL -> PED. A ragdolling ped that slams into a standing one now knocks it down. Everything comes from the contact the physics reported:
//   * closing speed  = relative velocity of the contact point along the contact normal (ev.speed, measured BEFORE the solver changed anything),
//   * collision direction = the contact normal (from the incoming body toward the victim),
//   * impulse J = (1 + e) * mu * closing speed, mu = reduced mass of (the part that hit + its share of the connected parts) and a standing ped (PedMass).
// The victim is knocked down only when both the closing speed and J are above the configured minimum (an arm brushing a ped, a body sliding into a leg and
// a slow roll do nothing), and it leaves with the velocity J / PedMass in the collision direction (plus what it already had): a ragdoll bowling into a ped
// sends it flying, a slow bump only staggers it. The incoming ragdoll gets the share of the momentum the victim did not take back: the kinematic proxy the
// contact was solved against stopped it dead, which is what a wall does, not a 75 kg ped.
static float StrikingMass(const Rag& r, int part) {
    float m = r.mass[part];
    for (int q = 0; q < P_COUNT; q++) if (q != part && (kParts[q].parent == part || kParts[part].parent == q)) m += 0.6f * r.mass[q];
    return m;
}
static bool PedImpactReaction(Rag& rag, int part, const ImpactEvent& ev, const std::unordered_set<CPed*>& live, CPed* player, const CVector& playerPos, bool localOnly, DWORD now) {
    if (!cfg.pedHits || !g_phys) return false;
    CPed* victim = (CPed*)ev.other;
    if (!victim || victim == rag.ped || !live.count(victim) || FindRag(victim)) return false;
    if (rag.attached) return false;                                               // a carried ragdoll is not a weapon
    if (ev.speed < cfg.pedHitMinSpeed) return false;
    if (victim->m_fHealth <= 0.0f || InVehicle(victim)) return false;
    if (!Eligible(victim, player, playerPos, localOnly)) return false;
    PedMem& vm = g_mem[victim];
    if ((int)(vm.pedHitUntil - now) > 0) return false;
    if (PedImmune(victim, victim == player)) return false;
    const float mS = StrikingMass(rag, part), mP = cfg.pedHitMass;
    const float mu = mS * mP / (mS + mP);
    const float J = (1.0f + cfg.pedHitRestitution) * mu * ev.speed;
    if (J < cfg.pedHitMinImpulse) return false;
    jp::BodyInterface& bi = g_phys->GetBodyInterface();
    // direction the victim is pushed: the contact normal flattened onto the ground (a body landing on a head pushes the ped down into the floor, which resists),
    // falling back to the horizontal travel direction of the part when the normal is (nearly) vertical
    jp::Vec3 n = ev.normal;
    jp::Vec3 nh(n.GetX(), n.GetY(), 0.0f);
    if (nh.Length() < 0.35f) { jp::Vec3 pv = bi.GetLinearVelocity(ev.id); nh = jp::Vec3(pv.GetX(), pv.GetY(), 0.0f); }
    if (nh.Length() < 1e-3f) return false;
    nh = nh.Normalized();
    const float dv = std::min(J / mP, 14.0f);                                      // m/s the victim gains
    CVector own = Scale3(PedVel(victim), cfg.velUnits);
    g_why = "hit by a ragdolling ped (ragdoll-to-ped impact)";
    Rag* vr = StartRagdoll(victim, cfg.recoverAfter, own);
    if (!vr) return false;
    vm.pedHitUntil = now + (DWORD)(cfg.pedHitCooldown * 1000.0f);
    // which part of the victim was struck: by height of the contact above its pelvis (chest by default)
    int vp = P_CHEST;
    if (!vr->body[P_PELVIS].IsInvalid()) {
        float dz = ev.point.GetZ() - bi.GetCenterOfMassPosition(vr->body[P_PELVIS]).GetZ();
        vp = dz > 0.45f ? P_HEAD : dz > 0.05f ? P_CHEST : dz > -0.35f ? P_PELVIS : P_THIGH_L;
    }
    ThrowRag(*vr, nh + jp::Vec3(0, 0, 0.18f), dv, vp);
    // momentum the victim did not take stays with the incoming ragdoll (perfectly inelastic share), along the collision direction
    float keep = ev.speed * mS / (mS + mP);
    for (int q = 0; q < P_COUNT; q++) {
        if (rag.body[q].IsInvalid()) continue;
        float w = (q == part) ? 1.0f : (TreeDist(q, part) == 1 ? 0.6f : 0.25f);
        bi.SetLinearVelocity(rag.body[q], bi.GetLinearVelocity(rag.body[q]) + nh * (keep * w));
    }
    ActHit(*vr, std::min(1.0f, dv / (cfg.arStunSpeed * 1.5f)), 0.8f);
    PlayRagSound("impact_body", ev.point);
    RagVoice(*vr, dv > 5.0f);
    Log("ragdoll-to-ped impact: closing speed %.1f m/s, struck mass %.1f kg, impulse %.0f N*s -> %s knocked down at %.1f m/s", ev.speed, mS, J, victim == player ? "player" : "ped", dv);
    return true;
}

static void HandleImpacts(const std::unordered_set<CPed*>& live, CPed* player, const CVector& playerPos, bool localOnly) {
    DWORD now = GetTickCount();
    for (const ImpactEvent& ev : g_impacts) {
        Rag* rag = nullptr;
        for (Rag* q : g_rags) if (q == ev.rag) { rag = q; break; }
        if (!rag || rag->phase != 0 || !rag->ped || !live.count(rag->ped)) continue;
        int part = -1;
        for (int p = 0; p < P_COUNT; p++) if (rag->body[p] == ev.id) { part = p; break; }
        if (part >= 0 && ev.kind != 1) ActImpact(*rag, ev.speed, ev.kind, part, ev.normal);     // active ragdoll: hard impacts stun the controllers
        if (part >= 0 && ev.kind == 1) { PedImpactReaction(*rag, part, ev, live, player, playerPos, localOnly, now); continue; }   // v2.9: a ragdoll hits a standing ped
        if (part < 0 || !cfg.impactEnabled) continue;
        float sp = ev.speed;
        if (sp < cfg.rImpactMinSpeed) continue;
        if ((int)(now - rag->partCd[part]) < 250) continue;            // one impact per body part per 250 ms: sliding / resting contacts stay silent
        rag->partCd[part] = now;
        CPed* ped = rag->ped;
        bool alive = ped->m_fHealth > 0.0f;
        bool scripted = (int)(now - rag->lastScript) < 600;             // a script is flying this ped: no collision damage
        const char* snd = nullptr; float dmg = 0.0f;
        switch (ev.kind) {
        case 0: {                                                       // the map: ground (floor normal) or wall / solid object
            bool ground = std::fabs(ev.normal.GetZ()) > 0.5f;
            snd = sp < 5.0f ? "impact_light" : sp < 9.0f ? "impact_medium" : "impact_heavy";
            dmg = (ground ? (sp - 10.0f) * 3.0f : (sp - 8.0f) * 2.5f) * cfg.groundDamageScale;
            break; }
        case 2: {                                                       // a vehicle: the ragdoll hurts / slows the car a little too (momentum)
            snd = "impact_vehicle"; dmg = (sp - 4.0f) * 2.0f * cfg.vehicleDamageScale;
#if RD_HAS_VEH
            for (const VehInfo& vi : g_vehs) if (vi.key == ev.other) {
                CVehicle* cv = (CVehicle*)ev.other;
                float carMass = cv->m_fMass > 100.0f ? cv->m_fMass : 1500.0f;
                float dv = std::min(3.0f, rag->mass[part] * 3.0f * sp * 1.2f / carMass);       // ~3 body parts' worth of mass act on the car
                CVector cvel = PedVel(cv);
                jp::Vec3 n = ev.normal;                                // from the ragdoll toward the car: the car is pushed along it
                SetPedVel(cv, CVector(cvel.x + n.GetX() * dv / cfg.velUnits, cvel.y + n.GetY() * dv / cfg.velUnits, cvel.z));
                break;
            }
#endif
            break; }
        case 3:                                                         // another ragdoll
            snd = "impact_body"; break;
        }
        if (alive && !scripted && dmg >= 1.0f) HurtRag(*rag, dmg, now);
        if (snd) PlayRagSound(snd, ev.point);
        if (alive && sp > 7.0f) RagVoice(*rag, false);
    }
    g_impacts.clear();
}

// ---- weapon impacts on ragdolls ----
// A ragdoll's bullets / melee hits are not seen by the game when its collision is off, and a hit that the game does register only damages.
// (1) the player's shots are traced against the ragdoll bodies (Jolt ray from the camera through the crosshair) and throw / hurt the hit ragdoll,
//     dead ones included; (2) a living ragdoll that loses health (bullet, melee, gift weapon from anyone) is thrown away from its attacker.
class RagRayFilter final : public jp::BodyFilter {
public:
    uint64_t ignoreRag = 0, ignoreProxy = 0;
    virtual bool ShouldCollideLocked(const jp::Body& b) const override {
        uint64_t u = b.GetUserData();
        return !(u != 0 && (u == ignoreRag || u == ignoreProxy || ((u & 3u) == 3u && ignoreRag != 0 && (u & ~(uint64_t)3u) == (ignoreRag & ~(uint64_t)3u))));
    }
};
template <class C> static bool CameraRay(C& cam, jp::Vec3& o, jp::Vec3& d) {
    if constexpr (requires { cam.m_mCameraMatrix.pos.x; cam.m_mCameraMatrix.up.x; }) {
        auto& m = cam.m_mCameraMatrix;
        o = jp::Vec3(m.pos.x, m.pos.y, m.pos.z); d = jp::Vec3(m.up.x, m.up.y, m.up.z);
        return d.Length() > 0.5f;
    } else return false;
}
// A shot is seen as the weapon's next-shot timer being rewritten (or the clip losing a round). The Plugin SDK's members are m_nSelectedWepSlot,
// m_eWeaponType and m_nTimeForNextShot; v2.7 looked for m_nActiveWeaponSlot / m_nType, found neither and so no shot at a ragdoll was ever seen.
template <class W> static int WeaponTypeOf(W& w) {
    if constexpr (requires { (int)w.m_eWeaponType; }) return (int)w.m_eWeaponType;
    else if constexpr (requires { (int)w.m_nType; }) return (int)w.m_nType;
    else return -1;
}
template <class W> static float WeaponDamageOf(W& w, float def) {
#if RD_HAS_WINFO
    if constexpr (requires { CWeaponInfo::GetWeaponInfo(w.m_eWeaponType, 1)->m_nDamage; }) {
        if (auto* wi = CWeaponInfo::GetWeaponInfo(w.m_eWeaponType, 1)) return (float)wi->m_nDamage;
    } else if constexpr (requires { CWeaponInfo::GetWeaponInfo(w.m_nType, 1)->m_nDamage; }) {
        if (auto* wi = CWeaponInfo::GetWeaponInfo(w.m_nType, 1)) return (float)wi->m_nDamage;
    }
#endif
    return def;
}
template <class P> static constexpr bool kCanSeeShots = requires(P* pl) { pl->m_aWeapons[0].m_nTimeForNextShot; } && kHasWepSlot<P>;
template <class P> static bool PlayerShot(P* pl, float& dmg) {
    if constexpr (kCanSeeShots<P>) {
        static int s_slot = -1; static unsigned s_next = 0; static int s_ammo = -1;
        int slot = PedActiveSlot(pl);
        if (slot < 0 || slot > 12) { s_slot = -1; return false; }
        auto& w = pl->m_aWeapons[slot];
        unsigned nx = (unsigned)w.m_nTimeForNextShot;
        int ammo = -1;
        if constexpr (requires { (int)w.m_nAmmoInClip; }) ammo = (int)w.m_nAmmoInClip;
        const bool same = (slot == s_slot);
        const bool timerShot = same && nx != s_next && nx > (unsigned)CTimer::m_snTimeInMilliseconds;
        const bool ammoShot = same && ammo >= 0 && s_ammo >= 0 && ammo < s_ammo;
        s_slot = slot; s_next = nx; s_ammo = ammo;
        dmg = WeaponDamageOf(w, 25.0f);
        return slot >= 2 && slot <= 7 && (timerShot || ammoShot);
    } else return false;
}

// ---- v2.8 hit system: bullets and melee against ragdolls (living AND dead) ----
// The game cannot hit a ragdoll (its collision is off, and a standing ped's collision model is not where the lying body is), so every hit is
// found here with the ragdoll's own capsules and applied as: a real impulse at the point of impact on the body part (a hit off the axis spins
// the part and the joints carry it through the body), a small shove of the whole body, damage (living only), blood and a sound.
template <class F> static void BloodImpl(F& fx, const jp::Vec3& pt, const jp::Vec3& dir, int amount) {
    if constexpr (requires(CVector& a, CVector& b) { fx.AddBlood(a, b, 1, 1.0f); }) {
        CVector o(pt.GetX(), pt.GetY(), pt.GetZ()), d(dir.GetX(), dir.GetY(), dir.GetZ());
        fx.AddBlood(o, d, amount, 1.0f);
    }
}
static void SpawnBlood(const jp::Vec3& pt, const jp::Vec3& dir, int amount) {
#if RD_HAS_FX
    if (cfg.bulletBlood && Finite(pt) && Finite(dir)) BloodImpl(g_fx, pt, dir, amount);
#else
    (void)pt; (void)dir; (void)amount;
#endif
}
template <class P> static void SetLastDamager(P* v, CPed* attacker) {
    if constexpr (requires { v->m_pLastEntityDamage = (CEntity*)attacker; }) { if (attacker) v->m_pLastEntityDamage = (CEntity*)attacker; }
}
// v2.9 HEADSHOTS. GTA only blows a head off for these weapons (CEventDamage::ComputeBodyPartToRemove) and only on a lethal headshot. The ragdoll has no game
// collision, so the game never sees the bullet that hits it: the mod's own hit test finds it, and this is the part the game's damage code would have played.
template <class P> static int PlayerWeaponType(P* pl) {
    if constexpr (kCanSeeShots<P>) { int s = PedActiveSlot(pl); if (s >= 0 && s <= 12) return WeaponTypeOf(pl->m_aWeapons[s]); }
    return -1;
}
static bool WeaponBeheads(int w) { return w == 24 || w == 25 || w == 26 || w == 27 || w == 30 || w == 31 || w == 33 || w == 34 || w == 38; }
static int g_hitWeapon = -1;                                                  // weapon of the shot being applied (-1 = unknown / melee)
static void ApplyHit(Rag& hit, int part, const jp::Vec3& ptIn, const jp::Vec3& dirIn, float impulse, float dmg, bool bullet, CPed* attacker, DWORD now) {
    if (!g_phys || part < 0 || part >= P_COUNT || hit.body[part].IsInvalid() || !Finite(dirIn) || dirIn.LengthSq() < 1e-6f || !(impulse > 0.0f)) return;
    jp::BodyInterface& bi = g_phys->GetBodyInterface();
    jp::Vec3 dir = dirIn.Normalized();
    jp::Vec3 pt = Finite(ptIn) ? ptIn : bi.GetCenterOfMassPosition(hit.body[part]);
    float m = std::max(0.5f, hit.mass[part]);
    float J = std::min(impulse, m * (bullet ? 7.0f : 5.5f));               // one hit never gives a part more than ~7 / 5.5 m/s
    bi.AddImpulse(hit.body[part], dir * J, jp::RVec3(pt));
    NoteHit(hit, part, pt, dir, std::min(1.0f, J / 70.0f));          // the reaction layer reacts to WHERE and from which direction it was hit
    float shove = std::min(3.5f, J / 55.0f) * 0.6f;                         // the whole body: a corpse slides, a living ragdoll is knocked back
    if (shove > 0.05f) ThrowRag(hit, dir + jp::Vec3(0, 0, 0.12f), shove, part);
    CPed* v = hit.ped;
    const bool wasAlive = v && v->m_fHealth > 0.0f;
    if (v && v->m_fHealth > 0.0f && dmg > 0.0f && !PedCollision(v) && !PedImmune(v, v == FindPlayerPed(-1))) {   // collision on: the game already hurt it
        float before = v->m_fHealth;
        float mul = (part == P_HEAD) ? cfg.headshotMul : ((part == P_CHEST || part == P_PELVIS) ? 1.0f : 0.7f);
        float d = dmg * mul;
        float arm = v->m_fArmour;
        if (arm > 0.0f) { float a = std::min(arm, d); v->m_fArmour -= a; d -= a; }
        if (d > 0.0f) DamagePed(v, d);
        hit.prevHealth -= (before - v->m_fHealth);                          // our own damage is not a "weapon hit" for the health-loss reaction
        SetLastDamager(v, attacker);                                        // so the game knows who did it (kill credit)
        if (v->m_fHealth > 0.0f) RagVoice(hit, false);
    }
    // headshot dismemberment: a lethal headshot (or a heavy shot into a corpse's head) with a weapon the game beheads with removes the head the game's own way
    bool beheaded = false;
    if (cfg.headDismember && bullet && part == P_HEAD && v && !hit.headGone && WeaponBeheads(g_hitWeapon) && !PedHeadRemoved(v) && (!wasAlive || v->m_fHealth <= 0.0f)) {
        PedRemoveHead(v);
        if (PedHeadRemoved(v)) { hit.headGone = true; beheaded = true; Log("headshot: the head was removed (weapon %d) - the game's own dismemberment (CPed::RemoveBodyPart), kept by the ragdoll", g_hitWeapon); }
    }
    SpawnBlood(pt, dir * -1.0f, beheaded ? 24 : (bullet ? 12 : 6));
    PlayRagSound("impact_body", pt);
    hit.lastHitMs = now;
}
// closest points of two segments (Ericson, Real-Time Collision Detection 5.1.9); returns the squared distance
static float SegSegDistSq(const jp::Vec3& p1, const jp::Vec3& q1, const jp::Vec3& p2, const jp::Vec3& q2, jp::Vec3& c1, jp::Vec3& c2) {
    jp::Vec3 d1 = q1 - p1, d2 = q2 - p2, r = p1 - p2;
    float a = d1.Dot(d1), e = d2.Dot(d2), f = d2.Dot(r), s = 0.0f, t = 0.0f; const float eps = 1e-8f;
    auto cl = [](float x) { return std::min(1.0f, std::max(0.0f, x)); };
    if (a <= eps && e <= eps) { c1 = p1; c2 = p2; return (c1 - c2).LengthSq(); }
    if (a <= eps) { t = cl(f / e); }
    else {
        float c = d1.Dot(r);
        if (e <= eps) { s = cl(-c / a); }
        else {
            float b = d1.Dot(d2), den = a * e - b * b;
            s = den > eps ? cl((b * f - c * e) / den) : 0.0f;
            t = (b * s + f) / e;
            if (t < 0.0f) { t = 0.0f; s = cl(-c / a); } else if (t > 1.0f) { t = 1.0f; s = cl((b - c) / a); }
        }
    }
    c1 = p1 + d1 * s; c2 = p2 + d2 * t; return (c1 - c2).LengthSq();
}
template <class P> static bool FightingImpl(P* p) {
    if constexpr (requires { p->m_pIntelligence->GetTaskFighting(); }) return p->m_pIntelligence && p->m_pIntelligence->GetTaskFighting() != nullptr;
    else return false;
}
// Punches, kicks and melee weapons: the hands, the feet (and the tip of a melee weapon) of every ped next to a ragdoll are swept against the
// ragdoll's capsules. Only a limb that moves fast RELATIVE TO ITS OWN BODY counts (a running arm swing is 3-4 m/s, a punch 7-10), and a fighting
// ped (the game's fight task is active) needs less. The momentum is the striking mass times the limb speed: a punch moves a head, hardly a chest.
struct LimbTrack { jp::Vec3 pos[5]; bool ok[5] = {false, false, false, false, false}; CVector body; bool haveBody = false; DWORD cd[5] = {0, 0, 0, 0, 0}; DWORD seen = 0; };
static std::unordered_map<CPed*, LimbTrack> g_limbs;
static void MeleeTick(CPed* player, DWORD now) {
    if (!cfg.meleeHits || !cfg.hitSystem || !g_phys) { g_limbs.clear(); return; }
    bool any = false;
    for (Rag* r : g_rags) if (r->phase == 0 && r->hasPose) { any = true; break; }
    if (!any) { g_limbs.clear(); return; }
    std::vector<CPed*> peds;
    if (!EnumPeds(peds)) peds.clear();
    if (player && std::find(peds.begin(), peds.end(), player) == peds.end()) peds.push_back(player);
    const float dt = std::max(g_frameDt, 1.0f / 200.0f);
    jp::BodyInterface& bi = g_phys->GetBodyInterface();
    static const int kLimbBone[5] = { 24, 34, 44, 54, 24 };                  // R hand, L hand, L toe, R toe, melee weapon tip (R hand + along the forearm)
    for (CPed* a : peds) {
        if (!a || a->m_fHealth <= 0.0f || InVehicle(a)) continue;
        Rag* own = FindRag(a);
        if (own && own->phase == 0) { g_limbs.erase(a); continue; }          // a ragdolling ped does not punch
        CVector ap = PedPos(a);
        bool closeToRag = false;                                               // (not "near": windows.h defines that as an empty macro)
        for (Rag* r : g_rags) if (r->phase == 0 && r->ped != a && r->hasPose) { CVector rp = PedPos(r->ped); if ((ap.x - rp.x) * (ap.x - rp.x) + (ap.y - rp.y) * (ap.y - rp.y) < 3.2f * 3.2f) { closeToRag = true; break; } }
        LimbTrack& T = g_limbs[a]; T.seen = now;
        CVector bodyV(0, 0, 0);
        if (T.haveBody) bodyV = CVector((ap.x - T.body.x) / dt, (ap.y - T.body.y) / dt, (ap.z - T.body.z) / dt);
        T.body = ap; T.haveBody = true;
        if (!closeToRag) { for (int k = 0; k < 5; k++) T.ok[k] = false; continue; }
        const bool fighting = FightingImpl(a);
        const int wslot = PedActiveSlot(a);
        for (int k = 0; k < 5; k++) {
            jp::Vec3 cur; CVector bp;
            if (k < 4) { if (!GetBone(a, kLimbBone[k], bp)) { T.ok[k] = false; continue; } cur = ToJ(bp); }
            else {
                CVector hnd, elb;
                if (wslot != 1 || !GetBone(a, 24, hnd) || !GetBone(a, 23, elb)) { T.ok[k] = false; continue; }
                jp::Vec3 d = ToJ(hnd) - ToJ(elb); if (d.Length() < 0.05f) { T.ok[k] = false; continue; }
                cur = ToJ(hnd) + d.Normalized() * 0.65f;
            }
            if (!Finite(cur)) { T.ok[k] = false; continue; }
            if (!T.ok[k]) { T.pos[k] = cur; T.ok[k] = true; continue; }
            jp::Vec3 last = T.pos[k]; T.pos[k] = cur;
            jp::Vec3 v = (cur - last) * (1.0f / dt) - jp::Vec3(bodyV.x, bodyV.y, bodyV.z);
            float sp = v.Length();
            float thr = fighting ? cfg.meleeMinSpeed * 0.65f : cfg.meleeMinSpeed;
            if (sp < thr || sp > 45.0f || (int)(now - T.cd[k]) < 350) continue;
            const float rl = (k == 4) ? 0.09f : (k >= 2 ? 0.12f : 0.10f);
            for (Rag* r : g_rags) {
                if (r->phase != 0 || r->ped == a || !r->hasPose) continue;
                if ((cur - bi.GetCenterOfMassPosition(r->body[P_PELVIS])).Length() > 2.6f) continue;
                int bestP = -1; float bestD = 1e9f; jp::Vec3 bc1 = jp::Vec3::sZero(), bc2 = jp::Vec3::sZero();
                for (int p = 0; p < P_COUNT; p++) {
                    if (r->body[p].IsInvalid()) continue;
                    jp::Vec3 A = XfPoint(r->curT[p], r->localA[p]), B = XfPoint(r->curT[p], r->localB[p]), c1, c2;
                    float d2 = SegSegDistSq(last, cur, A, B, c1, c2), lim = rl + PartRad(p);
                    if (d2 < lim * lim && d2 < bestD) { bestD = d2; bestP = p; bc1 = c1; bc2 = c2; }
                }
                if (bestP < 0) continue;
                jp::Vec3 dir = v.Normalized();
                jp::Vec3 off = bc1 - bc2; jp::Vec3 pt = (off.Length() > 1e-4f) ? bc2 + off.Normalized() * PartRad(bestP) : bc2;
                float em = (k == 4) ? 1.6f : (k >= 2 ? 4.0f : 2.8f);          // striking mass: weapon, leg, forearm + fist (kg)
                float J = em * sp * 1.25f * cfg.meleeImpulse;
                float dmg = (k == 4) ? cfg.meleeWeaponDamage : (k >= 2 ? cfg.meleeKickDamage : cfg.meleeFistDamage);
                T.cd[k] = now;
                ApplyHit(*r, bestP, pt, dir + jp::Vec3(0, 0, 0.08f), J, dmg, false, a, now);
                break;
            }
        }
    }
    for (auto it = g_limbs.begin(); it != g_limbs.end();) { if ((int)(now - it->second.seen) > 2000) it = g_limbs.erase(it); else ++it; }
}
// the ray the game itself uses for the player's shot: Find3rdPersonCamTargetVector(range, muzzle) -> from the camera towards the aimed point
template <class C> static bool GameAimRay(C& cam, CPed* pl, jp::Vec3& o, jp::Vec3& d) {
    if constexpr (requires(CVector a, CVector b) { cam.Find3rdPersonCamTargetVector(60.0f, a, &a, &b); }) {
        CVector mz;
        if (!GetBone(pl, 24, mz)) { CVector pp = PedPos(pl); mz = CVector(pp.x, pp.y, pp.z + 0.4f); }
        CVector src, tgt;
        cam.Find3rdPersonCamTargetVector(60.0f, mz, &src, &tgt);
        jp::Vec3 dd = jp::Vec3(tgt.x - src.x, tgt.y - src.y, tgt.z - src.z);
        if (!Finite(dd) || dd.Length() < 2.0f) return false;
        o = jp::Vec3(src.x, src.y, src.z); d = dd.Normalized(); return true;
    } else return false;
}
static void WeaponTick(CPed* player, DWORD now) {
    jp::BodyInterface& bi = g_phys->GetBodyInterface();
    // (2) health lost by a living ragdoll
    for (Rag* r : g_rags) {
        if (r->phase != 0 || !r->ped) continue;
        float hp = r->ped->m_fHealth;
        if (r->prevHealth < 0.0f) r->prevHealth = hp;
        float drop = r->prevHealth - hp;
        r->prevHealth = hp;
        if (drop < 1.0f || (int)(now - r->lastHitMs) < 120) continue;
        CEntity* att = PedLastDamager(r->ped);
        if (!att) continue;
        CVector ap = PedPos(att);
        jp::Vec3 pel = bi.GetCenterOfMassPosition(r->body[P_PELVIS]);
        jp::Vec3 dir = pel - jp::Vec3(ap.x, ap.y, ap.z);
        dir.SetZ(0.0f);
        if (dir.Length() < 0.05f) continue;
        dir = dir.Normalized() + jp::Vec3(0, 0, 0.25f);
        ThrowRag(*r, dir, std::min(10.0f, std::max(1.5f, drop * 0.2f)) * cfg.weaponImpulse, P_CHEST);
        r->lastHitMs = now;
    }
    // (1) the player's shots against ragdoll bodies
    bool anyOther = false;
    for (Rag* r : g_rags) if (r->phase == 0 && r->ped != player) { anyOther = true; break; }
    float wdmg = 25.0f;
    if (!cfg.hitSystem || !anyOther || !PlayerShot(player, wdmg)) return;
    jp::Vec3 org, dir;
    bool haveRay = false;
#if RD_HAS_CAM
    haveRay = GameAimRay(TheCamera, player, org, dir);
    if (!haveRay) haveRay = CameraRay(TheCamera, org, dir);
#endif
    if (!haveRay) {
        jp::Mat44 pm;
        if (!PedMatrix(player, pm)) return;
        org = pm.GetTranslation() + jp::Vec3(0, 0, 0.6f); dir = pm.GetAxisY();
    }
    dir = dir.Normalized();
    RagRayFilter filt;
    if (Rag* own = FindRag(player)) filt.ignoreRag = (uint64_t)(uintptr_t)own | 3u;
    filt.ignoreProxy = (uint64_t)(uintptr_t)player | 1u;
    jp::RRayCast ray(jp::RVec3(org), dir * 60.0f);
    jp::RayCastResult res;
    if (!g_phys->GetNarrowPhaseQuery().CastRay(ray, res, jp::BroadPhaseLayerFilter(), jp::ObjectLayerFilter(), filt)) return;
    uint64_t ud = bi.GetUserData(res.mBodyID);
    if ((ud & 3u) != 3u) return;                                        // something else (wall, car, standing ped) is in front
    Rag* hit = nullptr;
    for (Rag* q : g_rags) if ((uint64_t)(uintptr_t)q == (ud & ~(uint64_t)3u)) { hit = q; break; }
    if (!hit || hit->phase != 0 || hit->ped == player) return;
    int part = -1;
    for (int p = 0; p < P_COUNT; p++) if (hit->body[p] == res.mBodyID) part = p;
    jp::Vec3 pt = org + dir * (60.0f * res.mFraction);
    g_hitWeapon = PlayerWeaponType(player);
    ApplyHit(*hit, part, pt, dir + jp::Vec3(0, 0, 0.05f), std::min(150.0f, std::max(6.0f, wdmg * 1.2f)) * cfg.weaponImpulse, wdmg, true, player, now);
    g_hitWeapon = -1;
}

static void EndAll(bool recover) { while (!g_rags.empty()) FinishRag(g_rags.size() - 1, recover); }

// ---- v2.8: vehicle-aware stepping, render interpolation ----
// The speed of the fastest vehicle that is close to a ragdoll (per ragdoll in Rag::nearVehSpeed, and the maximum as the return value).
// A vehicle moves its collision box 0.3-0.5 m per 1/60 s step at 20-30 m/s; the thin limb capsules are then hit "from inside" and the
// depenetration flings them out at about TWICE the vehicle's speed with the joints up to 28 cm apart (measured by tests/test_car_hit.cpp).
static float NearFastVehicles() {
    float best = 0.0f;
    for (Rag* r : g_rags) { r->euCarT = 99.0f; r->nearVehSpeed = 0.0f; r->vehContactT = std::max(0.0f, r->vehContactT - g_frameDt); if (r->vehContactT <= 0.0f) r->capVehSpeed = 0.0f; }
    if (!cfg.vehSubstep || g_vehs.empty() || !g_phys) return 0.0f;
    jp::BodyInterface& bi = g_phys->GetBodyInterface();
    for (const VehInfo& vi : g_vehs) {
        float sp = vi.vel.Length();
        if (sp < 6.0f) continue;
        jp::Vec3 c = vi.m.GetTranslation();
        float reach = 5.0f + vi.half.Length() + sp * 0.35f;
        float margin = 0.5f + sp / std::max(20.0f, cfg.stepHz);               // a body this close is hit within the next step
        for (Rag* r : g_rags) {
            if (r->phase != 0 || r->body[P_PELVIS].IsInvalid()) continue;
            jp::Vec3 pel = bi.GetCenterOfMassPosition(r->body[P_PELVIS]);
            if ((pel - c).LengthSq() > reach * reach) continue;
            r->nearVehSpeed = std::max(r->nearVehSpeed, sp);
            best = std::max(best, sp);
            { jp::Vec3 toV = c - pel; toV.SetZ(0.0f); float dist = toV.Length();                           // time to contact: the vehicle is heading at the body
              jp::Vec3 vd = vi.vel; vd.SetZ(0.0f); float vs = vd.Length();
              if (vs > 4.0f && dist > 0.01f && vd.Dot(-toV) > 0.6f * vs * dist) {
                  float ttc = std::max(0.0f, dist - std::max(vi.half.GetX(), vi.half.GetY())) / vs;
                  if (ttc < r->euCarT) { r->euCarT = ttc; r->euCarDir = toV / dist; } } }
            for (int p = 0; p < P_COUNT; p++) {                               // is any body part inside the vehicle's (grown) box?
                if (r->body[p].IsInvalid()) continue;
                jp::Vec3 d = bi.GetCenterOfMassPosition(r->body[p]) - c;
                jp::Vec3 lc(d.Dot(vi.m.GetAxisX()) - vi.ctr.GetX(), d.Dot(vi.m.GetAxisY()) - vi.ctr.GetY(), d.Dot(vi.m.GetAxisZ()) - vi.ctr.GetZ());
                if (std::fabs(lc.GetX()) < vi.half.GetX() + margin && std::fabs(lc.GetY()) < vi.half.GetY() + margin && std::fabs(lc.GetZ()) < vi.half.GetZ() + margin) {
                    r->capVehSpeed = std::max(r->capVehSpeed, sp); r->vehContactT = 0.5f; r->euCarT = 0.0f; break;
                }
            }
        }
    }
    return best;
}
// no body of a ragdoll next to a vehicle may move faster than the vehicle itself (an inelastic push cannot do that: the extra speed is the solver's
// depenetration energy, and it is what pulls the joints apart)
static void LimitToVehicleSpeed(Rag& r) {
    if (r.capVehSpeed <= 0.0f || !g_phys) return;
    jp::BodyInterface& bi = g_phys->GetBodyInterfaceNoLock();
    float cap = r.capVehSpeed * cfg.vehSpeedCap + 1.5f;
    for (int p = 0; p < P_COUNT; p++) {
        if (r.body[p].IsInvalid()) continue;
        jp::Vec3 v = bi.GetLinearVelocity(r.body[p]); float l = v.Length();
        if (l > cap && Finite(v)) bi.SetLinearVelocity(r.body[p], v * (cap / l));
    }
}
// the pose before the physics step that is about to run (render interpolation blends between this and the pose after it)
static void SnapshotPrev(Rag& r) {
    if (!g_phys || !r.hasPose) return;
    jp::BodyInterface& bi = g_phys->GetBodyInterfaceNoLock();
    for (int p = 0; p < P_COUNT; p++) {
        if (r.body[p].IsInvalid()) continue;
        jp::Vec3 com = bi.GetCenterOfMassPosition(r.body[p]);
        if (!Finite(com)) continue;
        r.prevT[p] = jp::Mat44::sRotationTranslation(bi.GetRotation(r.body[p]), com);
    }
    r.hasPrev = true;
}

// v2.9 SLOW MOTION. The old step came from the integer-millisecond game clock: at a 0.1x time scale a 16 ms frame advances that clock by 1.6 ms,
// i.e. 1 or 2 (sometimes 0) whole milliseconds - a +-50 % noisy step, and every frame with 0 ms was skipped outright (no entity anchor, no proxies, no
// stabiliser). The game's own float step (CTimer::ms_fTimeStep, 1.0 = 20 ms of GAME time) is exact at every time scale. It is used whenever it agrees
// with the integer clock to within rounding; a big disagreement (a lag frame the game clipped, a save being loaded) falls back to the clock.
static bool GamePausedNow() {
    bool p = false;
    if constexpr (requires { CTimer::m_UserPause; }) p = p || (bool)CTimer::m_UserPause;
    if constexpr (requires { CTimer::m_CodePause; }) p = p || (bool)CTimer::m_CodePause;
    return p;
}
static float GameFrameDt(DWORD now, DWORD last) {
    float msInt = (float)(int)(now - last);
    if (!cfg.exactTimeStep) return msInt / 1000.0f;
    if (GamePausedNow()) return 0.0f;
    if constexpr (requires { CTimer::ms_fTimeStep; }) {
        float ts = (float)CTimer::ms_fTimeStep;
        if (ts > 0.0f && ts < 8.0f) {
            float ms = ts * 20.0f;
            if (std::fabs(ms - msInt) <= std::max(1.5f, 0.15f * ms)) return ms / 1000.0f;
        }
    }
    return msInt / 1000.0f;
}

static void Process() {
    if (g_failed || g_mta) return;
    DWORD now = CTimer::m_snTimeInMilliseconds;
    if (now + 500 < g_lastN) {                                            // the game clock went backwards: a save was loaded. Every ped pointer is stale.
        Log("game time went backwards (save loaded?) - dropping all ragdolls without touching the peds");
        for (Rag* r : g_rags) DestroyRag(r);
        g_rags.clear(); g_mem.clear(); g_requests.clear(); ClearProxies();
    }
    float dt = GameFrameDt(now, g_lastN);
    g_lastN = now;
    if (dt < 0.0f) dt = 0.0f;
    if (dt > 0.1f) dt = 0.1f;
    g_frameDt = dt > 0.0f ? dt : 0.016f;
    g_gameTime += dt;
    for (size_t gi = g_guards.size(); gi-- > 0;) if (g_gameTime > g_guards[gi].until) g_guards.erase(g_guards.begin() + gi);      // v2.9: expired recovery guards

    if ((int)(GetTickCount() - g_lastNet) > 2000) {                       // SA-MP / MTA detection (they can load after us)
        g_lastNet = GetTickCount();
        g_samp = GetModuleHandleA("samp.dll") != nullptr;
        g_mta = GetModuleHandleA("multiplayer_sa.dll") != nullptr || GetModuleHandleA("netc.dll") != nullptr;
        if (g_mta) { Log("MTA:SA detected - this plugin does nothing there (MTA does not load .asi plugins)."); return; }
    }

    bool fg = GameIsForeground();
    if (fg && Key(cfg.reloadKey) && !g_kReload) { LoadConfig(); if (g_phys) g_phys->SetGravity(jp::Vec3(0, 0, -cfg.gravity)); Beep(900, 60); }
    g_kReload = fg && Key(cfg.reloadKey);
    if (cfg.toggleKey && fg && Key(cfg.toggleKey) && !g_kToggle) { cfg.enabled = !cfg.enabled; Beep(cfg.enabled ? 1200 : 500, 80); Log("mod %s (key)", cfg.enabled ? "enabled" : "disabled"); }
    g_kToggle = fg && cfg.toggleKey && Key(cfg.toggleKey);
    if (cfg.testKey && fg && Key(cfg.testKey) && !g_kTest) g_testReq = true;
    g_kTest = fg && cfg.testKey && Key(cfg.testKey);
    if (!cfg.enabled && g_rags.empty()) { ClearProxies(); return; }

    CPed* player = FindPlayerPed(-1);
    if (!player) return;
    CVector playerPos = PedPos(player);
    bool localOnly = g_samp && cfg.onlineLocalOnly;

    // who is alive in the world right now (also protects us from stale ped pointers)
    std::vector<CPed*> peds;
    bool havePool = !localOnly && EnumPeds(peds);
    if (!havePool) { peds.clear(); peds.push_back(player); }
    std::unordered_set<CPed*> live(peds.begin(), peds.end());
    live.insert(player);
    for (size_t i = 0; i < g_rags.size();) { if (!live.count(g_rags[i]->ped)) { DestroyRag(g_rags[i]); g_rags.erase(g_rags.begin() + i); } else i++; }
    for (auto it = g_mem.begin(); it != g_mem.end();) { if (!live.count(it->first)) it = g_mem.erase(it); else ++it; }

    if (!cfg.enabled) { EndAll(true); ClearProxies(); return; }
    if (dt <= 0.0f) return;                                               // game paused

    // vehicles near the player (for hit detection and collision proxies)
    g_vehs.clear();
    if (cfg.onVehicleHit || cfg.collideVehicles) GatherVehicles(playerPos, cfg.radius + 20.0f, g_vehs);

    // requests from scripts / the test key (only for peds we can verify are alive)
    if (g_testReq) {
        g_testReq = false;
        Rag* pr = FindRag(player);
        if (pr) pr->forceEnd = true;
        else if (!InVehicle(player)) { g_why = "test key (TestPlayer)"; StartRagdoll(player, cfg.recoverAfter, CVector(0, 0, 0)); }
    }
    for (const Request& rq : g_requests) {
        if (!live.count(rq.ped)) continue;
        if (rq.action == 1 && !FindRag(rq.ped)) { g_why = "script request (Ragdoll_Start export)"; } if (rq.action == 1 && !FindRag(rq.ped)) StartRagdoll(rq.ped, cfg.recoverAfter, Scale3(PedVel(rq.ped), cfg.velUnits));
        if (rq.action == 2) { Rag* r = FindRag(rq.ped); if (r) r->forceEnd = true; }
        if (rq.action == 3) {                       // snap recovery: no get-up animation, the ped is put upright on the ground at once
            for (size_t i = 0; i < g_rags.size(); i++) if (g_rags[i]->ped == rq.ped) { FinishRag(i, g_rags[i]->phase == 0); Log("snap recovery (Ragdoll_SnapRecover)"); break; }
        }
    }
    g_requests.clear();

    // triggers: death, hard fall, sudden health loss, being run over, a listed animation starting.
    // Walking / running / jumping / sprinting and any velocity a script set (083C) never start a ragdoll.
    for (CPed* p : peds) {
        if (p && InVehicle(p)) { g_mem[p].vehUntil = now + 1500; continue; }      // a ped leaving a moving car carries its speed: not a launch
        if (!Eligible(p, player, playerPos, localOnly)) continue;
        PedMem& m = g_mem[p];
        CVector v = PedVel(p);
        float hp = p->m_fHealth;
        bool alive = hp > 0.0f;
        // immunity (02AB / 02A9) of THIS ped: blocks every trigger below except death and the animation trigger
        const bool immune = alive && PedImmune(p, p == player);
        if (immune && !m.immuneLogged) { m.immuneLogged = true; Log("ped %p (%s) is immune (02AB / 02A9): only animation triggers can ragdoll it", (void*)p, p == player ? "player" : "pedestrian"); }
        else if (!immune) m.immuneLogged = false;

        if (!FindRag(p) && m.init) {
            float sp = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z) * cfg.velUnits;
            float dvx = (v.x - m.vel.x) * cfg.velUnits;
            float dvy = (v.y - m.vel.y) * cfg.velUnits;
            float dvz = (v.z - m.vel.z) * cfg.velUnits;
            float delta = std::sqrt(dvx * dvx + dvy * dvy + dvz * dvz);
            CVector hv;
            // heuristic for builds without the script event: a long constant speed is a script holding the velocity, not physics
            // (natural flight changes speed every frame because of gravity and damping)
            if (!g_scriptHookOk) {
                float dd = delta;
                if (sp >= 8.0f && dd < 0.3f) m.constFrames++; else m.constFrames = 0;
                if (m.constFrames >= 3) m.scriptUntil = now + 800;
            }
            bool scriptRecent = (int)(m.scriptUntil - now) > 0;           // a script set this ped's velocity a moment ago: never the cause of a fall trigger

            // Death.
            if (cfg.onDeath && !alive && (m.wasAlive || m.deathRetry > 0)) {
                if (m.wasAlive) m.deathRetry = 90;                         // keep trying for ~1.5 s if the skeleton is not ready (ped not drawn yet)
                g_why = "death";
                if (StartRagdoll(p, 1.0e9f, Scale3(v, cfg.velUnits))) m.deathRetry = 0; else if (m.deathRetry > 0) m.deathRetry--;
            }
            // Fall: require a meaningful downward velocity AND a real drop toward the ground.
            else if (alive && !immune && cfg.onFall && !scriptRecent &&
                     v.z * cfg.velUnits < -cfg.fallSpeed &&
                     (sp > cfg.fallSpeed || v.z < -0.10f)) {
                g_why = "fall (native fall speed)";
                StartRagdoll(p, cfg.recoverAfter, Scale3(v, cfg.velUnits));
            }
            // Damage: a big chunk of health lost in one frame (explosion, rocket, heavy gunfire, hard melee).
            else if (alive && !immune && cfg.onDamage && m.health - hp >= cfg.damageThreshold) {
                g_why = "damage (health lost in one frame)";
                StartRagdoll(p, cfg.recoverAfter, DamageVel(p, v, m.health - hp));
            }
            // Vehicle hit.
            else if (alive && !immune && VehicleHit(p, v, hv)) {
                g_why = "vehicle hit";
                StartRagdoll(p, cfg.recoverAfter, hv);
            }

            // Debug aid (Debug / Verbose=1): a clear velocity change that did NOT start a ragdoll. If a wind blow still does nothing,
            // the numbers here show how strong it really is and which direction it pushes, so the thresholds can be set from facts.
            if (cfg.verbose && !FindRag(p) && alive && delta >= 3.0f && sp >= 3.0f && (int)(now - m.nextNearLog) >= 0) {
                m.nextNearLog = now + 400;
                jp::Mat44 pm; jp::Vec3 f = PedMatrix(p, pm) ? pm.GetAxisY() : jp::Vec3(0, 1, 0);
                float fl = std::max(1e-3f, std::sqrt(f.GetX() * f.GetX() + f.GetY() * f.GetY()));
                float al = (dvx * f.GetX() + dvy * f.GetY()) / fl, pe = (dvx * f.GetY() - dvy * f.GetX()) / fl;
                Log("velocity change not turned into a ragdoll%s: speed %.1f m/s, change %.1f (along facing %.1f, sideways %.1f, up %.1f)", scriptRecent ? " (script velocity, ignored)" : "", sp, delta, al, pe, dvz);
            }
        }

        // Animation trigger (every ped, not only the player; independent of the velocity history above and of immunity). Vanilla or custom
        // .ifp: only the name counts. A ped whose skeleton is not ready yet (not drawn) is retried for ~0.75 s instead of losing the trigger.
        {
            const char* hitAnim = alive ? AnimTriggerHit(p, m) : nullptr;
            if (hitAnim) { m.pendingAnim = hitAnim; m.animRetry = 45; }
            if (!m.pendingAnim.empty()) {
                if (FindRag(p) || !alive) m.pendingAnim.clear();
                else {
                    static char why[200];
                    snprintf(why, sizeof(why), "animation '%s'%s", m.pendingAnim.c_str(), immune ? " (immunity ignored for animation triggers)" : "");
                    g_why = why;
                    if (StartRagdoll(p, cfg.recoverAfter, Scale3(v, cfg.velUnits))) m.pendingAnim.clear();
                    else if (--m.animRetry <= 0) { Log("animation trigger '%s' could not start a ragdoll on ped %p (see the messages above)", m.pendingAnim.c_str(), (void*)p); m.pendingAnim.clear(); }
                }
            }
        }

        m.vel = v;
        m.health = hp;
        m.wasAlive = alive;
        m.init = true;
    }

    if (g_rags.empty() || !g_phys) { if (g_rags.empty()) { ClearProxies(); g_impacts.clear(); } return; }

    bool anyPhysics = false;
    for (Rag* r : g_rags) if (r->phase == 0) { anyPhysics = true; break; }

    if (anyPhysics) {
        // keep collision meshes fresh (at most one rebuild per frame so the cost never spikes; far-away ragdolls are not rebuilt)
        for (Rag* r : g_rags) if (r->phase == 0) SyncBefore(*r);
        int budget = 1;
        float far2 = cfg.radius * cfg.radius * 1.5f;
        for (Rag* r : g_rags) {
            if (r->phase != 0) continue;
            r->patchAge += dt;
            if (budget <= 0) continue;
            jp::Vec3 pel = g_phys->GetBodyInterface().GetCenterOfMassPosition(r->body[P_PELVIS]);
            CVector pc = ToC(pel);
            float fx = pc.x - playerPos.x, fy = pc.y - playerPos.y;
            if (fx * fx + fy * fy > far2) continue;
            // look ahead: a fast ragdoll (wind blow, explosion, car hit) outruns a ground patch centred on where it is NOW and would fall
            // through the world, so the patch is judged by where the pelvis will be in a quarter of a second, and re-centred ahead of it
            jp::Vec3 pv = g_phys->GetBodyInterface().GetLinearVelocity(r->body[P_PELVIS]);
            float spd = pv.Length();
            float dx = pc.x + pv.GetX() * 0.25f - r->patchCenter.x, dy = pc.y + pv.GetY() * 0.25f - r->patchCenter.y;
            float half = r->gN * r->gS * 0.5f;
            float lim = std::min(std::max(cfg.rebuildDist, spd * 0.35f), half * 0.45f);
            bool moved = std::sqrt(dx * dx + dy * dy) > lim;
            bool stale = r->patchAge > cfg.rebuildSecs && spd > 0.3f;
            if (r->needRebuild || moved || stale) {
                jp::Vec3 ahead(pv.GetX() * 0.15f, pv.GetY() * 0.15f, 0.0f);
                if (ahead.Length() > 3.0f) ahead = ahead.Normalized() * 3.0f;
                RebuildTerrain(*r, CVector(pc.x + ahead.GetX(), pc.y + ahead.GetY(), pc.z), std::min(2.2f, 1.0f + spd / 12.0f));
                budget--;
            }
        }
        UpdateProxies(dt, peds);

        // active ragdoll: choose who is controlled (nearest MaxActiveRagdolls) and plan this frame's goals
        SelectActive(playerPos);
        for (Rag* r : g_rags) if (r->phase == 0) PlanActive(*r, dt);

        // step the simulation at a fixed rate; the step is divided while a fast vehicle is next to a ragdoll (see NearFastVehicles)
        float hBase = 1.0f / cfg.stepHz;
        float vehNear = NearFastVehicles();
        int sub = 1;
        if (vehNear > 6.0f) sub = std::min(cfg.vehMaxSub, std::max(1, (int)std::ceil(vehNear * hBase / cfg.vehStepTravel)));
        float h = hBase / (float)sub;
        g_stepH = h;
        g_accum += dt;
        int steps = 0, maxSteps = cfg.maxSubsteps * sub;
        while (g_accum >= h && steps < maxSteps) {
            for (Rag* r : g_rags) if (r->phase == 0) { SnapshotPrev(*r); ApplyActive(*r); ApplyArmTorso(*r, h); ApplyAirDrag(*r); ApplyTether(*r, h); }
            if (cfg.proxyStepSync) { double stepEnd = g_gameTime - (double)g_accum + (double)h; DriveProxiesForStep(g_pedProx, stepEnd, h); DriveProxiesForStep(g_vehProx, stepEnd, h); }
            g_phys->Update(h, 1, g_temp, g_jobs); g_accum -= h; steps++;
            for (Rag* r : g_rags) if (r->phase == 0) { GovernJoints(*r); GovernLimbs(*r, h); LimitToVehicleSpeed(*r); }
        }
        if (g_accum > h * maxSteps) g_accum = 0.0f;
    } else ClearProxies();

    if (anyPhysics && cfg.gameSweep) for (Rag* r : g_rags) if (r->phase == 0 && r->ped && live.count(r->ped)) {
        CVector pp = PedPos(r->ped);
        if ((pp.x - playerPos.x) * (pp.x - playerPos.x) + (pp.y - playerPos.y) * (pp.y - playerPos.y) < 40.0f * 40.0f) GameCollisionSweep(*r);
    }
    if (anyPhysics) for (Rag* r : g_rags) if (r->phase == 0 && live.count(r->ped)) StabiliseRag(*r);
    g_listener = playerPos;
    BlockMeleeTasks();
    if (anyPhysics) HandleImpacts(live, player, playerPos, localOnly); else g_impacts.clear();
    if (g_phys) { WeaponTick(player, now); MeleeTick(player, now); }
    for (size_t i = 0; i < g_rags.size();) { if (!PostStep(i, dt)) i++; }
}

#if RD_PED_RENDER_EVENT
// runs right before a ped is drawn: re-apply the pose in case the game recomputed the skeleton after our update
static void PedRenderHook(CPed* ped) {
    Rag* r = FindRag(ped);
    if (!r) { if (!g_guards.empty()) RecGuardRender(ped); return; }      // v2.9: a ped that was handed back is watched for invalid bone matrices
    if (r->phase == 1) {
        RecRender(*r);                                                     // get-up: cross-fade into GTA's animation pose
        return;
    }
    if (!r->hasPose) return;
    // Keep GTA from rebuilding the animation matrices between our Process hook and render.
    LockPedHierarchy(ped, true);
    SetPedVisible(ped, true);
    WriteBones(*r);
}
#endif

// ===================== exports for Sanny Builder / CLEO scripts =====================
// Each takes a single argument (the ped pointer from 0A96: get_actor_pointer) and is cdecl, so call with "pop 1":
//   0AA2: 0@ = load_dynamic_library "RagdollJolt.asi"
//   0AA4: 1@ = get_dynamic_library_procedure "Ragdoll_Start" library 0@
//   0A96: 2@ = actor $PLAYER_ACTOR struct
//   0AA5: call_function 1@ num_params 1 pop 1 2@
// The request is queued and carried out on the next frame, so it is safe to call from any script.
extern "C" {
__declspec(dllexport) void __cdecl Ragdoll_Start(void* ped) { if (ped) g_requests.push_back({ (CPed*)ped, 1 }); }
__declspec(dllexport) void __cdecl Ragdoll_Stop(void* ped) { if (ped) g_requests.push_back({ (CPed*)ped, 2 }); }
// Call right after 0792 (disembark_instantly_actor): ends the ragdoll with the snap recovery instead of the get-up animation.
__declspec(dllexport) void __cdecl Ragdoll_SnapRecover(void* ped) { if (ped) g_requests.push_back({ (CPed*)ped, 3 }); }
__declspec(dllexport) int  __cdecl Ragdoll_IsActive(void* ped) { return ped && FindRag((CPed*)ped) ? 1 : 0; }
}

// ===================== init =====================
static void WriteLogHeader() {
    FILE* f = fopen(g_logPath.c_str(), "w");
    if (!f) return;
    fprintf(f, "RagdollJolt v2.9 - what this Plugin SDK build supports (1 = yes, 0 = feature off / ragdoll cannot start)\n");
    fprintf(f, "skeleton matrices (animation hierarchy):  %d\n", (int)kSkeletonOk);
    fprintf(f, "ped matrix (right/up/at/pos):             %d\n", (int)kHasPedMatrix<CPed>);
    fprintf(f, "move the ped (SetPosn / matrix pos):      %d\n", (int)kCanSetPos<CPed>);
    fprintf(f, "world line of sight (collision mesh):     %d\n", (int)kLosOk);
    fprintf(f, "ped pool (ragdoll on every ped):          %d   (0 = only the player)\n", (int)kPoolOk);
    fprintf(f, "vehicle pool + bounding box (vehicle collision / vehicle hits): %d\n", (int)kVehOk);
    fprintf(f, "get-up animation compiled in:             %d\n", (int)RD_GETUP_ANIM);
#if RD_HAS_ANIMMGR
    fprintf(f, "animation lookup (animation trigger):     %d   (0 = the SDK has no RpAnimBlend association functions)\n", (int)kAnimLookup);
#else
    fprintf(f, "animation lookup (animation trigger):     0   (CAnimManager.h not found)\n");
#endif
    fprintf(f, "animation trigger slots:                  %zu\n", cfg.animNames.size());
    fprintf(f, "script velocity detection (processScriptsEvent): %d   (0 = heuristic only)\n", (int)g_scriptHookOk);
    fprintf(f, "immunity 02AB (BP FP EP CP MP flags readable): %d   immunity 02A9 (immune to non-player flag found): %d   (0 = that immunity cannot be read in this SDK)\n", (int)kHasProofs<CPed>, (int)kHasNonPlayerFlag<CPed>);
    fprintf(f, "bone ids / node parents (hierarchical get-up blend): %d\n", (int)kNodeIdsOk);
    fprintf(f, "game physics flags settable (targetable ragdolls): %d   pad (melee block): %d   camera (shot ray): %d   weapon info: %d   ped speech (Say): %d\n",
            (int)kHasPhysFlags<CPed>, (int)RD_HAS_PAD, (int)RD_HAS_CAM, (int)RD_HAS_WINFO, (int)kHasSay<CPed>);
    fprintf(f, "v2.8: death pipeline (die task can be queued): %d   ped state readable: %d   ped heading fields found: %d   weapon slot readable: %d\n",
            (int)GameKillAvailable<CPed>(), (int)PedStateReadable<CPed>(), (int)HeadingFieldsFound<CPed>(), (int)kHasWepSlot<CPed>);
    fprintf(f, "sound folder: %s\n", cfg.soundDir.c_str());
    fprintf(f, "render hook compiled in:                  %d\n", (int)RD_PED_RENDER_EVENT);
    fprintf(f, "SA-MP: detected automatically (client-side only, local player). MTA:SA does not load .asi plugins.\n");
    fprintf(f, "----\n");
    fclose(f);
}

// Drops everything the plugin owns WITHOUT touching any ped (after a game restart / load / at shutdown their memory may be gone).
static void DropEverything() {
    for (Rag* r : g_rags) DestroyRag(r);
    g_rags.clear(); g_mem.clear(); g_requests.clear(); ClearProxies();
}
template <class EV> static void HookShutdown() {
    if constexpr (requires { EV::shutdownRwEvent += DropEverything; }) EV::shutdownRwEvent += DropEverything;
    if constexpr (requires { EV::reInitGameEvent += DropEverything; }) EV::reInitGameEvent += DropEverything;
}

class RagdollJolt {
public:
    RagdollJolt() {
        HMODULE self = nullptr;
        GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT, (LPCSTR)&Process, &self);
        char path[MAX_PATH];
        GetModuleFileNameA(self, path, MAX_PATH);
        std::string p = path;
        size_t slash = p.find_last_of("\\/");
        std::string dir = slash == std::string::npos ? std::string("") : p.substr(0, slash + 1);
        g_iniPath = dir + "RagdollJolt.ini";
        g_logPath = dir + "RagdollJolt.log";
        g_baseDir = dir;
        LoadConfig();
        Events::gameProcessEvent += Process;
        g_scriptHookOk = HookScripts<Events>();
        HookShutdown<Events>();
        WriteLogHeader();
#if RD_PED_RENDER_EVENT
        Events::pedRenderEvent += PedRenderHook;
#endif
    }
} ragdollJolt;
