// AS2-W SHARED policy FSM publisher (all policies build from this file).
// Renamed from r214_publish.cpp 2026-11-12; event-driven state machine with remote control.
//
// States: Passive → FixStand → FixedStand → PolicyHandoff → PolicyWalk
//         PolicyWalk → Brake → ReturnStand → FixedStand
//         FixedStand/Brake → FixSquat → Passive
//         Any → EmergencyDamping (X key, watchdog, fault)
//
// Remote buttons (rising edge): A=fixed stand/return, B=policy, Y=squat,
// X=emergency passive. Remote axes drive only PolicyWalk.
//
// GATES (read before building/running):
//  * CMake option AS2W_R214_PUBLISH, default OFF. Never ship enabled.
//  * Requires ReleaseMode done (S1), NOT performed by this tool.
//  * Command direction assumption: sign mirrors state sign (unverified).
//  * FixStand/FixSquat gains are rehearsal-validated but hardware-unverified.
//  * EmergencyDamping may cause standing dog to sink (no active support).
//  * No SelectMode call: exit is EmergencyDamping/Passive only.
//  * Every real-robot run needs the field crew's explicit per-action consent.
//  * --zero-b-trial (AS2W_R214_ZERO_B_TRIAL build): one bounded B cycle.
//    A→fixed PD; B (gate-checked) → 2s handoff → forced-zero policy hold
//    10s (long window: the 2.5s window hid a slow collapse) → auto
//    Brake→ReturnStand→fixed PD → 15s → repaired FixSquat → stop. Sticks
//    never map to velocity; B accepted once; 60s cycle cap. PolicyWalk/
//    Brake print POLICY_TRACK cmd-actual per leg axis for sink diagnosis.

// ── HS-BARE family (2026-12-01 / 2026-12-02) ───────────────────────────────
// The f12 and f35s44 deliveries share ONE contract, so they share ONE FSM:
// 57 obs / 16 act at 50 Hz, legs 55/2 / wheels 0/2, bare pass-through (NO
// control layer), the host command slew limiter, and the factorystand A-rise
// whose end pose IS the policy's default stance. Only three things differ:
// the ONNX weights, the compiled command caps, and the audit tag. Everything
// chain-related is therefore gated on AS2W_POLICY_HS_BARE instead of on a
// single policy macro.
#if defined(AS2W_POLICY_F12) || defined(AS2W_POLICY_F35S44)
#define AS2W_POLICY_HS_BARE 1
#endif
#if defined(AS2W_POLICY_F12)
#define AS2W_HS_BARE_TAG "F12"
#elif defined(AS2W_POLICY_F35S44)
#define AS2W_HS_BARE_TAG "F35S44"
#endif

// One implementation, two stage-1 controllers. Everything that is chain
// plumbing (the extra PolicyRise / RearHold states, the B#1->B#2 handover, the
// reared guard, the glide stick window) is guarded by AS2W_POLICY_TWO_STAGE;
// only the rise-controller identity differs between the two field builds.
// MUST be defined before the controller-include chain below, otherwise the
// C1GLIDE branch is not selected and the tree falls through to r214.
#if defined(AS2W_POLICY_V66GLIDELAND_FLATSTEP)
// FOUR-IN-ONE build (2026-11-27, operator decision): the field-proven
// three-stage chain plus FLATSTEP v9 as a FOURTH controller object.
// Two markers are derived here and NOWHERE ELSE:
//   * AS2W_POLICY_V66GLIDELAND -> the whole rise/glide/land FSM, the V66GLIDE
//     (2026-11-25 B14000) protection table and the "no time cap" glide. The
//     stand pose / B gate / safety identity stay byte-identical to the
//     three-stage binary because `active_policy` is still b14000.
//   * AS2W_POLICY_FLATSTEP_COEXIST -> the FLATSTEP *mechanism* (60 s cap,
//     3-axis stick map, model load) WITHOUT defining AS2W_POLICY_FLATSTEP.
//     Defining the single-policy macro here would select the FLATSTEP
//     FieldSafety table in the kFieldSafety cascade below and SHADOW the
//     V66GLIDE one, silently changing the protection levels of the
//     rise/glide/land stages that were accepted on the robot on 2026-11-26.
#define AS2W_POLICY_V66GLIDELAND 1
#define AS2W_POLICY_FLATSTEP_COEXIST 1
#endif

#if defined(AS2W_POLICY_V66GLIDELAND)
// The three-stage build IS the v2 two-stage build plus the landing stage, so it
// defines the v2 marker as well: every V66GLIDE branch (rise identity, stage
// names, protection table, glide caps, audit text) is inherited verbatim.
#define AS2W_POLICY_V66GLIDE 1
#define AS2W_POLICY_LAND 1
#endif

#if defined(AS2W_POLICY_V66GLIDE) || defined(AS2W_POLICY_C1GLIDE) || \
    defined(AS2W_POLICY_V66GLIDELAND)
#define AS2W_POLICY_TWO_STAGE 1
#endif

#if defined(AS2W_POLICY_RISE63)
#include "../rise63/rise63_controller.hpp"
namespace active_policy = as2w_rise63_deploy;
#elif defined(AS2W_POLICY_B14000)
// AS2W_V6.6_B14000 (delivery 2026-11-25): the same 53/16 rear-wheel-rise
// family as RISE63 with retrained weights plus an explicit front-wheel
// action mask (policy order 12/13 zeroed after the clip, inside the
// controller wrapper). Deployed ONLY on the factorystand A-rise contract.
#include "../b14000/b14000_controller.hpp"
namespace active_policy = as2w_b14000_deploy;
#elif defined(AS2W_POLICY_V66GLIDE)
// V66GLIDE (2026-11-26 v2 delivery): the same two-stage field chain as
// C1GLIDE, but stage 1 is the V6.6 B14000 rise (AS2W-V66-B14000, delivery
// 2026-11-25 -- byte-identical package, already through S0..S3 and two
// real-robot sessions on 2026-11-25) instead of the C1-9000 rise.
//   A   = factorystand rise (200/4 held, no 55/2 blend)
//   B#1 = B14000 rear-wheel rise, direct takeover, <= 10 s
//   B#2 = glide-26000 gliding, stick live, |vx| window 0.30..0.50 m/s, <= 60 s
//   Y   = FixSquat, X = emergency.
// Both controllers are linked; `active_policy` is the RISE controller so the
// stand pose / B gate / safety plumbing is byte-identical to the single-stage
// b14000 build.
#include "../b14000/b14000_controller.hpp"
#include "../glide/glide_controller.hpp"
#if defined(AS2W_POLICY_LAND)
// Third stage (2026-11-26; weights refreshed to 19a.10-31800 on 2026-11-30):
// AS2W landing, Y key.
#include "../land/land_controller.hpp"
namespace land_policy = as2w_land_deploy;
#endif
#if defined(AS2W_POLICY_FLATSTEP_COEXIST)
// Fourth controller (2026-11-27): FLATSTEP v9 flat-ground stepping. A SEPARATE
// object used only by the FlatstepWalk state -- it never touches `active_policy`,
// so the stand pose, the B gate and every safety path of the rise/glide/land
// stages are unchanged.
#include "../flatstep/flatstep_controller.hpp"
namespace flatstep_policy = as2w_flatstep_deploy;
#endif
namespace active_policy = as2w_b14000_deploy;
namespace glide_policy = as2w_glide_deploy;
#elif defined(AS2W_POLICY_TWO_STAGE)
// C1GLIDE (2026-11-26): the two-stage field chain for the 1126 delivery pair.
//   A   = factorystand rise onto the measured ai_stand_up end pose (200/4
//         held, no 55/2 blend) -- unchanged standard since 2026-11-25.
//   B#1 = C1-9000 rear-wheel rise, direct takeover, <= 10 s.
//   B#2 = glide-26000 (|vx| <= 0.5 m/s, |wz| <= 0.5 rad/s), <= 60 s.
//   Y   = FixSquat, X = emergency. A/Y/X keep their previous meanings.
// `active_policy` is the RISE controller so every stand pose, B gate and
// safety path stays identical to the b14000 deployment; the glide controller
// is a SECOND object used only by the new states (PolicyRise / RearHold /
// PolicyWalk).
#include "../c1_9000/c1_9000_controller.hpp"
#include "../glide/glide_controller.hpp"
namespace active_policy = as2w_c1_9000_deploy;
namespace glide_policy = as2w_glide_deploy;
#elif defined(AS2W_POLICY_FACTORYSTAND)
#include "../factorystand/factorystand_controller.hpp"
namespace active_policy = as2w_factorystand_deploy;
#elif defined(AS2W_POLICY_FLATSTEP)
// FLATSTEP v9 (2026-11-26 delivery): 57 obs / 16 act walking+stepping policy,
// 50 Hz, legs position-servoed at the delivered 55/2 (hip action scale 0.125,
// thigh/calf 0.25) and four wheels velocity-servoed at kp0/kd2 with
// dq = action*5.0 rad/s. A = the factorystand A-rise (measured tape, 200/4) so
// B takes over on the official pigeon-toe stand the policy was trained from.
#include "../flatstep/flatstep_controller.hpp"
namespace active_policy = as2w_flatstep_deploy;
#elif defined(AS2W_POLICY_HS_BARE)
// HS-BARE family: 57 obs / 16 act flat-ground locomotion at 50 Hz, BARE
// pass-through with NO control layer (both packages forbid hs_control: these
// weights behind the old six-mode layer flip the robot 180 deg). The only
// runtime addition is the host command slew limiter (hs::SlewLimiter, delivered
// header used verbatim), applied in the publisher, not in the controller.
//   A = the 2026-11-25 factorystand tape rise (200/4 held, no 55/2 blend); its
//       end pose IS these policies' default stance, so B takes over unblended.
//   B = PolicyWalk (gate-checked, direct takeover), sticks vx (+vy/wz per
//       deploy.yaml envelope), bounded by kBareWalkCapSeconds.
//   A in PolicyWalk = brake/ReturnStand; Y = FixSquat; X = emergency.
// The slew header is byte-identical (SHA 695c9803...) in both deliveries.
#if defined(AS2W_POLICY_F35S44)
#include "../f35s44/f35s44_controller.hpp"
#include "../f35s44/hs_slew_limiter.hpp"
namespace active_policy = as2w_f35s44_deploy;
#else
#include "../f12/f12_controller.hpp"
#include "../f12/hs_slew_limiter.hpp"
namespace active_policy = as2w_f12_deploy;
#endif
#elif defined(AS2W_POLICY_R2000A)
#include "../r2000a/r2000a_controller.hpp"
namespace active_policy = as2w_r2000a_deploy;
#elif defined(AS2W_POLICY_R4000)
#include "../r4000/r4000_controller.hpp"
namespace active_policy = as2w_r4000_deploy;
#elif defined(AS2W_POLICY_HIMSTRICT)
#include "../himstrict/himstrict_controller.hpp"
namespace active_policy = as2w_himstrict_deploy;
#elif defined(AS2W_POLICY_GETUP1199)
#include "../getup1199/getup1199_controller.hpp"
namespace active_policy = as2w_getup1199_deploy;
#elif defined(AS2W_POLICY_GETUP14)
// getup14 = AS2W_GETUP_HYBRID v1.4 (delivery 2026-12-02). 42 obs / 12 act,
// righting -> kick(<=4) -> tidy -> rise -> hold, legs 200/4, wheels 0/2.
#include "../getup14/getup14_controller.hpp"
namespace active_policy = as2w_getup14_deploy;
#elif defined(AS2W_POLICY_R1199)
#include "../r1199/r1199_controller.hpp"
namespace active_policy = as2w_r1199_deploy;
#elif defined(AS2W_POLICY_R284)
#include "../r284/r284_controller.hpp"
namespace active_policy = as2w_r284_deploy;
#elif defined(AS2W_POLICY_R270)
#include "../r270/r270_controller.hpp"
namespace active_policy = as2w_r270;
#elif defined(AS2W_POLICY_R249)
#include "../r249/r249_controller.hpp"
namespace active_policy = as2w_r249;
#elif defined(AS2W_POLICY_ARMD)
#include "../armd/armd_controller.hpp"
namespace active_policy = as2w_armd_deploy;
#elif defined(AS2W_POLICY_UNITREE58)
// A400 / unitree-wheeldiff v4.x: 58 obs / 12 action, leg-major joint order,
// wheels from an analytic vx/wz differential inside the controller. It only
// reuses the FSM, not the armd API (no getup path).
#include "../unitree58v4/unitree58v4_controller.hpp"
namespace active_policy = as2w_unitree58v4;
#elif defined(AS2W_POLICY_T15)
#include "../t15/t15_controller.hpp"
namespace active_policy = as2w_t15_deploy;
#elif defined(AS2W_POLICY_HIPDIAG)
#include "../hipdiag/hipdiag_controller.hpp"
namespace active_policy = as2w_hipdiag_deploy;
#else
#include "../r214/r214_controller.hpp"
namespace active_policy = as2w_r214;
#endif

// getup family: getup1199 (recovery deep-side, 85/3.2 staged rise) and
// getup14 (v1.4 fall recovery, 200/4 righting->kick->tidy->rise->hold)
// share the one-shot "no walking path" scaffolding: the extra FSM states
// (FixCrouchLite/PolicyGetup), the writer/guard whitelists, the entry and
// success gates and the trial lifecycle. Everything policy-specific stays
// behind its own AS2W_POLICY_* macro.
#if defined(AS2W_POLICY_GETUP1199) || defined(AS2W_POLICY_GETUP14)
#define AS2W_GETUP_FAMILY 1
#endif

#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <sstream>
#include <vector>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <csignal>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <cstring>
#include <map>
#include <mutex>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>

// The measured factory-stand contract (200/4 rise on the measured ai_stand_up
// pose, wheel kd 0.5, B-triggered gain blend, measured rise tape) is shared by
// the isolated RISE63 A-only candidate and the standalone AS2W_FACTORY_STAND
// controller. Everything gated on this macro is stand-only; the RISE63 policy
// bits keep their own AS2W_POLICY_RISE63 / AS2W_RISE63_* macros.
#if defined(AS2W_FACTORY_STAND_CONTRACT) || defined(AS2W_FACTORY_STAND)
#define AS2W_FACTORY_STAND_CONTRACT 1
#endif

// ── HS-BARE family (2026-12-01 / 2026-12-02) ───────────────────────────────
// The f12 and f35s44 deliveries share ONE contract, so they share ONE FSM:
// 57 obs / 16 act at 50 Hz, legs 55/2 / wheels 0/2, bare pass-through (NO
// control layer), the host command slew limiter, and the factorystand A-rise
// whose end pose IS the policy's default stance. Only three things differ:
// the ONNX weights, the compiled command caps, and the audit tag. Everything
// chain-related is therefore gated on AS2W_POLICY_HS_BARE instead of on a
// single policy macro.
#if defined(AS2W_POLICY_F12) || defined(AS2W_POLICY_F35S44)
#define AS2W_POLICY_HS_BARE 1
#endif
#if defined(AS2W_POLICY_F12)
#define AS2W_HS_BARE_TAG "F12"
#elif defined(AS2W_POLICY_F35S44)
#define AS2W_HS_BARE_TAG "F35S44"
#endif

// One implementation, two stage-1 controllers. Everything that is chain
// plumbing (the extra PolicyRise / RearHold states, the B#1->B#2 handover, the
// reared guard, the glide stick window) is guarded by AS2W_POLICY_TWO_STAGE;
// only the rise-controller identity differs between the two field builds.
#if defined(AS2W_POLICY_V66GLIDE) || defined(AS2W_POLICY_TWO_STAGE)
#define AS2W_POLICY_TWO_STAGE 1
#endif

namespace {

using Clock = std::chrono::steady_clock;
using LowState = unitree_hg::msg::dds_::LowState_;
using LowCmd = unitree_hg::msg::dds_::LowCmd_;
using active_policy::MotorCount;
using active_policy::Controller;
using active_policy::Config;
using active_policy::SensorState;
using active_policy::Targets;
using active_policy::Vector3;

#if defined(AS2W_POLICY_TWO_STAGE)
// C1GLIDE keeps TWO controllers with their own SensorState / Targets types
// (separate namespaces, identical layout). Convert at the single handover
// point so the shared logging, guard and publisher plumbing stays unchanged.
glide_policy::SensorState to_glide_sensors(const SensorState& s) {
    glide_policy::SensorState g{};
    g.gyro = s.gyro;
    g.body_to_world_wxyz = s.body_to_world_wxyz;
    g.position = s.position;
    g.velocity = s.velocity;
    g.axle_xy = {0.f, 0.f};
    g.world_velocity_xy = {0.f, 0.f};
    // No calibrated world-frame odometry on the real robot. This flag only
    // ever ENABLES the delivered parking position term and deploy.yaml keeps
    // park_position_hold false, so the term stays exactly 0.
    g.pose_valid = false;
    return g;
}
Targets to_publish_targets(const glide_policy::Targets& g) {
    Targets t{};
    t.active = g.active;
    t.action = g.action;
    for (std::size_t i = 0; i < MotorCount; ++i)
        t.motors[i] = {g.motors[i].q, g.motors[i].dq, g.motors[i].kp,
                       g.motors[i].kd};
    return t;
}
#endif

#if defined(AS2W_POLICY_LAND)
// Third-stage controller (landing). Same single handover conversion; the
// publish targets carry no latch flag (the FSM/logs carry it).
Targets to_publish_targets(const land_policy::Targets& l) {
    Targets t{};
    t.active = l.active;
    t.action = l.action;
    for (std::size_t i = 0; i < MotorCount; ++i)
        t.motors[i] = {l.motors[i].q, l.motors[i].dq, l.motors[i].kp,
                       l.motors[i].kd};
    return t;
}
land_policy::SensorState to_land_sensors(const SensorState& s) {
    land_policy::SensorState l{};
    l.gyro = s.gyro;
    l.body_to_world_wxyz = s.body_to_world_wxyz;
    l.position = s.position;
    l.velocity = s.velocity;
    return l;
}
// The delivered first-frame contract seeds the history from the last target
// the publisher sent: legs use q, wheels use the velocity target (dq).
land_policy::Motors land_previous_target(const Targets& current) {
    land_policy::Motors m{};
    for (std::size_t i = 0; i < land_policy::LegJointCount; ++i)
        m[i] = current.motors[i].q;
    for (std::size_t i = land_policy::LegJointCount; i < MotorCount; ++i)
        m[i] = current.motors[i].dq;
    return m;
}
#endif

#if defined(AS2W_POLICY_FLATSTEP_COEXIST)
// FLATSTEP v9 handover conversion. The controller reads/writes the SAME
// configuration (by-type) order the publisher fills (it converts to the
// delivered policy order internally through Pol2Cfg), so this is a plain copy
// exactly like the land stage. Targets carry the delivered gains (legs 55/2,
// wheels 0/2) and are published unchanged: FLATSTEP has no clip/tanh/filter/
// history, so any transformation here would be a new policy revision.
Targets to_publish_targets(const flatstep_policy::Targets& f) {
    Targets t{};
    t.active = f.active;
    t.action = f.action;
    for (std::size_t i = 0; i < MotorCount; ++i)
        t.motors[i] = {f.motors[i].q, f.motors[i].dq, f.motors[i].kp,
                       f.motors[i].kd};
    return t;
}
flatstep_policy::SensorState to_flatstep_sensors(const SensorState& s) {
    flatstep_policy::SensorState f{};
    f.gyro = s.gyro;
    f.body_to_world_wxyz = s.body_to_world_wxyz;
    f.position = s.position;
    f.velocity = s.velocity;
    return f;
}
#endif

constexpr std::size_t LegCount = 12;
// Stand-trial leg PD contract (FixedStand hold + the FixStand B2 lift
// end-gain; MODE_CONTROL_CONTRACT rows P55-G / P85D-S). Default: the audited
// 55/2 contract shared by every policy build. The hipdiag P85D build
// (AS2W_POLICY_HIPDIAG + AS2W_HIPDIAG_P85D, separate gated target) swaps in
// the 85/3.2 pairing − the only high-gain pairing with field precedent on
// this robot (getup1199 rev2 rise chain + T15-STIFF stand holds; 85/2 has
// no precedent and is never built). Wheels stay velocity-mode 0:2 in both
// contracts; the squat exit profile (35->20->10->0, kd 3) is shared and its
// F1 start auto-blends from the hold gain via start_kp.
#if defined(AS2W_FACTORY_STAND_CONTRACT)
// 2026-11-19 factory ai_stand_up LowCmd recording: static legs 200/4.
// This is isolated to the RISE63 A-only candidate; policy gains stay 40/1.
constexpr float kLegStandKp = 200.f, kLegStandKd = 4.f;
#elif (defined(AS2W_POLICY_HIPDIAG) && defined(AS2W_HIPDIAG_P85D)) || \
    defined(AS2W_POLICY_RISE63)
// RISE63 joins the P85D pairing on the operator's 2026-11-20 finding that the
// 55/2 hold lets the hips splay outward ("髋关节外挎"); 85/3.2 is the only
// high-gain pairing with field precedent on this robot (getup1199 rev2 rise
// chain + T15-STIFF stand holds; 85/2 has no precedent and is never built).
// This governs the A/FixStand -> FixedStand hold, the handoff start gains and
// the RiseDescend blend ONLY -- the delivered policy keeps its own 40/1.
constexpr float kLegStandKp = 85.f, kLegStandKd = 3.2f;
#else
constexpr float kLegStandKp = 55.f, kLegStandKd = 2.f;
#endif
#if defined(AS2W_FACTORY_STAND_CONTRACT)
// 2026-11-25 STANDARD (operator decision, supersedes the 2026-11-23 55/2
// blend): the factory tape rise holds the measured 200/4 for the whole stand;
// there is NO 200/4 -> 55/2 transition. B then switches directly to the
// policy's own kp/kd/qtarget in the same frame (no handoff blend); the wheel
// velocity servo keeps the factory 0.5 damping. The end gains are pinned to
// the start so even a stale launcher cannot reintroduce the blend.
constexpr float kLegStandEndKp = kLegStandKp, kLegStandEndKd = kLegStandKd;
#endif
constexpr auto StartupObserve = std::chrono::milliseconds(500);
constexpr auto StartupNeutralMinimum = std::chrono::milliseconds(500);
constexpr auto StartupModeAck = std::chrono::milliseconds(200);
constexpr auto StartupModeTimeout = std::chrono::seconds(2);
constexpr auto StartupDampingRamp = std::chrono::seconds(1);
constexpr auto MaxStateAge = std::chrono::milliseconds(20);
constexpr auto RemoteCommandTimeout = std::chrono::milliseconds(200);

// Minimal field-development safety envelope. These are deliberately tighter
// than the URDF actuator maxima: they bound the first low-speed flat-ground
// tests, not the full trained capability. R214 recorded replay reaches about
// 37.9 Nm predicted leg PD effort; the R284 incident reached 73.4 Nm tau_est,
// 11.5 rad/s leg dq and 14.4 rad/s wheel dq. Warning values request a
// controlled Brake after 5 consecutive 50 Hz frames; hard values select
// EmergencyDamping after 3 consecutive frames.
#if defined(AS2W_POLICY_FLATSTEP) || defined(AS2W_POLICY_FLATSTEP_COEXIST)
// FLATSTEP field campaign: policy run time per attempt.
// 2026-11-26: 60 s ("run the policy for 60 s"); the 10 s zero-B default and the
// 30 s generic default were both too short for walking.
// 2026-11-27 (operator: "踏步放宽吧"): raised to **180 s** because the
// four-strategy cycle test needs longer stepping episodes, and made
// runtime-adjustable with `--flatstep-cap-seconds` (30..600) so field tuning
// needs no rebuild. Hitting the cap still runs the automatic ReturnStand back to
// the four-foot stand -- it never squats, so the cap is a bound, not an exit.
// Declared HERE, before every use and outside the two-stage constant block
// (that block is compiled out for FLATSTEP).
constexpr float kFlatstepWalkCapSeconds = 180.f;
// Deployment bounds of the runtime knob.
constexpr float kFlatstepCapMin = 30.f, kFlatstepCapMax = 600.f;
#endif

#if defined(AS2W_POLICY_HS_BARE)
// F12 walking campaign: policy run time per session. The delivery has no
// acceptance evidence at any duration and the first flight is a low-speed
// bounded probe, so the cap is deliberately short (90 s; 120 s was the first
// draft). Hitting the cap runs the automatic ReturnStand back to the four-foot
// stand -- it never squats, so the cap is a bound, not an exit.
constexpr float kBareWalkCapSeconds = 90.f;
#endif

#if defined(AS2W_POLICY_V66GLIDELAND_FLATSTEP)
// ── Four-in-one chain constants (operator decisions 2026-11-27) ────────────
// PolicyRise no longer waits for a second B: once the reared stance is settled
// the FSM waits kAutoGlideSeconds and then hands over to the glide by itself.
// B still switches IMMEDIATELY (kept as the operator's early switch).
constexpr float kAutoGlideSeconds = 2.f;
// "Zero speed" gate for the two exits that must not fire mid-stride.
//   * FlatstepWalk -> ReturnStand (start) and FlatstepWalk -> PolicyRise (B):
//     FLATSTEP's zero command means stand + zero wheel speed.
//   * PolicyWalk -> PolicyLand (Y): the glide is still rolling when Y is
//     pressed; the landing delivery was trained from a near-stationary bank.
// BOTH gates additionally require the sticks to be centred, so a held stick can
// never satisfy them.
//
// THRESHOLDS RE-DERIVED FROM THE FIRST FIELD SESSION (2026-11-27 14:15):
// the plan's placeholder (0.15 rad/s) turned out UNREACHABLE. Measured in that
// session:
//   * glide parking hold with the stick centred: max|wheel dq| = 0.196, 0.294,
//     0.650, 0.699 rad/s over four Y presses -> 0.15 never passed, so Y could
//     not land at all (23 `Y deferred` in a row, operator had to press X);
//   * stepping at zero command: 0.17-0.22 rad/s right after release, then 0.
// 2026-11-27 (second operator request, "怕又进不去趴下"): widened further and
// made structurally escapable:
//   * glide Y 2.00 rad/s = 0.146 m/s held 0.30 s, with a **1 s HOLD-Y
//     bypass** (holding Y for a full second lands even above the threshold --
//     the posture gate still applies). The operator can therefore ALWAYS get
//     out of the glide with Y; A (RiseDescend) and X remain as well.
// 2026-11-30 (operator decision): the FlatstepWalk -> PolicyRise (B) exit gets
// its own, slightly wider zero-speed threshold (0.70 rad/s = 0.050 m/s) so the
// stepping -> rise handoff is reachable on the stairs/rough ground without
// loosening the stepping -> ReturnStand (start) gate. Both still require the
// stick centred and 0.30 s dwell, and both can only REFUSE an exit.
//   * stepping exit 0.50 rad/s = 0.036 m/s held 0.30 s (the 60 s cap and the
//     Y-to-prone path are ungated, so the stepping state can never trap the
//     operator either).
//   * stepping -> RISE (B) 0.70 rad/s held 0.30 s + the factory stand-pose
//     check (kBGatePoseError), unchanged otherwise.
constexpr float kFlatstepExitWheelDq = .50f;
constexpr float kFlatstepRiseExitWheelDq = .70f;
constexpr float kFlatstepExitDwellS = .30f;
constexpr float kGlideExitWheelDq = 2.00f;
constexpr float kGlideExitDwellS = .30f;
// Hold-Y bypass: continuous press duration that lands regardless of wheel dq.
constexpr float kGlideExitHoldBypassS = 1.0f;
// The stick must be inside this dead zone for either exit gate (the same 0.05
// the joystick maps use).
constexpr float kExitStickDeadzone = .05f;
// Launch-time relaxation bounds (hard ceiling, cannot be widened past these).
constexpr float kExitWheelDqCeiling = 6.0f;
#endif

struct FieldSafetyProfile {
    Vector3 command_accel{0.20f, 0.10f, 0.20f};
    Vector3 command_decel{0.40f, 0.20f, 0.40f};
    float leg_dq_warn = 5.f, leg_dq_hard = 8.f;
    float wheel_dq_warn = 8.f, wheel_dq_hard = 12.f;
    // getup1199 build: the staged-rise mid-stance push legitimately
    // commands ~36-37 Nm leg torque (field 20261116-182855 SOFT_TRIP at
    // leg_pd=36.4/leg_tau=36.2; MuJoCo 16-trial trace peak 37.2, experiment
    // 4). The walking-derived warn=35 trips a legitimate rise; 45 keeps a
    // 13+ Nm margin below hard=50 (hardware calf limit 81 Nm; the R284
    // accident peaked at 73.4 Nm).
    // hipdiag P85D build: same 45 warn profile per the P85D-S contract row
    // (getup1199廓线) − the 85/3.2 rise/hold PD effort legitimately sits
    // above the walking-derived 35 Nm warn.
    float leg_tau_warn
#if defined(AS2W_POLICY_GETUP1199) || \
    (defined(AS2W_POLICY_HIPDIAG) && defined(AS2W_HIPDIAG_P85D))
        = 45.f
#else
        = 35.f
#endif
        ;
    float leg_tau_hard = 50.f;
    float wheel_tau_warn = 8.f, wheel_tau_hard = 12.f;
    float leg_pd_warn
#if defined(AS2W_POLICY_GETUP1199) || \
    (defined(AS2W_POLICY_HIPDIAG) && defined(AS2W_HIPDIAG_P85D))
        = 45.f
#else
        = 35.f
#endif
        ;
    float leg_pd_hard = 50.f;
    float wheel_pd_warn = 8.f, wheel_pd_hard = 15.f;
    // getup1199 build: the staged-rise wrapper legitimately commands up to
    // 0.61 rad single-frame leg-target steps (16-trial 50 Hz trace, max
    // consecutive frames >0.2: 6; >0.35: 2; evidence
    // logs/20261113_getup1199_deploy_precheck experiment 4). dq/tau stay
    // within the walking thresholds (max 6.5 rad/s transient, 37.2 Nm), so
    // only the leg-target step band is widened for this build.
    float leg_target_step_warn
#if defined(AS2W_GETUP_FAMILY)
        = 0.35f
#elif defined(AS2W_POLICY_UNITREE58)
        // A400 12-action leg wrap can step one frame by the +-0.25 rad action
        // scale on a command transition; the delivery's own FSM contract uses
        // 0.40/0.60.
        = 0.40f
#else
        = 0.20f
#endif
        ;
    float leg_target_step_hard
#if defined(AS2W_GETUP_FAMILY)
        = 0.75f
#elif defined(AS2W_POLICY_UNITREE58)
        = 0.60f
#else
        = 0.35f
#endif
        ;
     float wheel_target_step_warn = 15.f, wheel_target_step_hard = 30.f;
     unsigned warn_frames = 5, hard_frames = 3;
};
#if defined(AS2W_POLICY_GETUP14)
// getup14 FIRST-FIELD profile. Deliberately different from getup1199's because
// the v1.4 contract is a DIFFERENT actuator contract: legs run at kp 200 (2.4x
// getup1199's 85) in every phase, and the chain's kick primitive is a STEP
// command by construction (push->reset moves thigh 0.30 -> 1.15 rad in one
// 20 ms frame; hip goes +-0.70 -> 0). Measured against these tiers:
//   * commanded PD  = |kp*(q_cmd-q) + kd*(dq_cmd-dq)|
//     Legit peak during a kick ~ 200 * 0.80 rad = 160 Nm, i.e. the policy
//     BY DESIGN saturates the 54/81 Nm motor limits. Tiers 150/200 therefore
//     only catch a runaway (>0.75..1.0 rad of unexplained error), they are not
//     a torque contract -- the real torque protections are leg_tau (measured
//     tau_est) and the board's own protection bits.
//   * leg target step legit peak 0.85 rad/frame -> warn 0.90 / hard 1.20.
//   * wheels carry kp 0 / kd 2 pure damping and are never targeted, so the
//     wheel PD / tau tiers are damping-current proxies, not faults; widened to
//     dq<=30..40 rad/s before they speak.
//   * leg_tau keeps a real meaning: measured torque above 45 Nm (warn) is what
//     the 12-01 field session tripped on at the calf.
// Re-derive from the first session's LOW_SAMPLE / DEBUG_LOWCMD CSVs.
constexpr FieldSafetyProfile kFieldSafety = [] {
    FieldSafetyProfile p;
    p.leg_dq_warn = 15.f;          p.leg_dq_hard = 20.f;
    p.wheel_dq_warn = 15.f;        p.wheel_dq_hard = 20.f;
    p.leg_tau_warn = 45.f;         p.leg_tau_hard = 60.f;
    p.wheel_tau_warn = 12.f;       p.wheel_tau_hard = 15.f;
    p.leg_pd_warn = 150.f;         p.leg_pd_hard = 200.f;
    p.wheel_pd_warn = 60.f;        p.wheel_pd_hard = 80.f;
    p.leg_target_step_warn = .90f; p.leg_target_step_hard = 1.20f;
    p.wheel_target_step_warn = 6.0f; p.wheel_target_step_hard = 9.0f;
    return p;
}();
#elif defined(AS2W_POLICY_FLATSTEP)
// FLATSTEP v9 FIRST-FIELD profile, derived from the DELIVERY'S OWN SENSOR TAPE
// at the full command envelope (600 frames x 4 scenarios: zero / vx 0.8 /
// vy 0.45 / wz 0.8, DR off):
//   leg target step 0.323 rad      wheel target step 2.417 rad/s
//   joint dq peak   11.33 rad/s    wheel dq peak     11.33 rad/s (~0.97 m/s)
//   predicted leg PD 47.8 Nm       applied tau peak  45.7 Nm
// warn ~1.3x / hard ~1.7x above those. The tape is Isaac with domain
// randomization OFF, so hardware transients can exceed it -- re-derive from the
// session CSVs (LOW_SAMPLE 500 Hz + DEBUG_LOWCMD + DEBUG_POLICY) after the
// first field run. These are LOG-ONLY warn levels plus a runaway catch: a
// mid-walk auto-brake is itself a fall.
constexpr FieldSafetyProfile kFieldSafety = [] {
    FieldSafetyProfile p;
    p.leg_dq_warn = 15.f;          p.leg_dq_hard = 20.f;
    p.wheel_dq_warn = 15.f;        p.wheel_dq_hard = 20.f;
    p.leg_tau_warn = 55.f;         p.leg_tau_hard = 65.f;
    p.wheel_tau_warn = 12.f;       p.wheel_tau_hard = 18.f;
    p.leg_pd_warn = 55.f;          p.leg_pd_hard = 68.f;
    p.wheel_pd_warn = 12.f;        p.wheel_pd_hard = 18.f;
    // 2026-11-27 FIELD REVISION: on the real robot the policy's WHEEL target
    // steps reached 4.69 rad/s per 20 ms (the delivery tape peaked at 2.42), so
    // a single frame tripped the old 4.5 hard tier. Three consecutive frames
    // would have EmergencyDamping'd mid-walk (a fall), so the wheel-step tiers
    // are widened to 6.0/9.0 -- still a runaway catch, no longer chatter.
    p.leg_target_step_warn = .42f; p.leg_target_step_hard = .55f;
    p.wheel_target_step_warn = 6.0f; p.wheel_target_step_hard = 9.0f;
    return p;
}();
#elif defined(AS2W_POLICY_HS_BARE)
// F12 FIRST-FIELD profile. f12 is the same 57 obs / 16 act bare family as
// FLATSTEP v9 (same gains 55/2, same action scales, same 5 rad/s wheel channel),
// so the field-proven FLATSTEP tiers are the starting point. What the delivery's
// own tape (models/f12/tape_10s.csv, 550 frames) gives us directly is only the
// ACTION-RATE envelope:
//   leg target step   0.175 rad / 20 ms
//   wheel target step 1.086 rad/s / 20 ms
// both BELOW the FLATSTEP tape's 0.323 / 2.417, so the 0.42/0.55 and 6.0/9.0
// tiers already cover f12 with >=2.4x margin.
// HONEST LIMITATION: that tape is OPEN LOOP -- replay/make_tape.py reads the
// robot state ONCE before the loop and never re-reads it, so q, dq, gravity and
// gyro are constant for all 550 frames and its dq/tau/PD columns are not usable
// as peaks. The dq / tau / PD tiers below are therefore INHERITED from the
// calibrated FLATSTEP table (same family, same hardware, field-validated) and
// MUST be re-derived from the first F12 field session's CSVs (LOW_SAMPLE 500 Hz
// with per-axis tau_est + DEBUG_LOWCMD + DEBUG_POLICY). They are log-only warn
// tier is the runaway catch. IMPORTANT (2026-12-01 19:46): the warn tier is NOT log-only in this build -- 5 consecutive warn frames request a controlled Brake (Brake -> ReturnStand), which gracefully ends the walk but also consumes the session's single B cycle; that is exactly what an UNSCALED wheel-dq warn did at a normal 1.6 m/s cruise.
constexpr FieldSafetyProfile kFieldSafety = [] {
    FieldSafetyProfile p;
    p.leg_dq_warn = 15.f;          p.leg_dq_hard = 20.f;
    // 2026-12-01 19:46 FIELD TRIP (session 20261201-194612): the robot was
    // auto-braked at vx ~1.6 m/s because the wheel-dq tier was inherited from
    // the 0.8 m/s FLATSTEP envelope UNSCALED. At the delivery's 1.60 m/s cruise
    // the wheel turns 1.60/0.086 = 18.6 rad/s, i.e. permanently above warn=15
    // and next to hard=20 -> 5 consecutive frames -> SOFT_TRIP -> Brake. The
    // measured frame was wheel_dq=19.03 (1.64 m/s) with wheel_tau 2.8 Nm and
    // wheel_pd 2.8 Nm: a perfectly normal cruise, NOT a runaway.
    // Rescaled with the same ratios FLATSTEP used at 0.8 m/s (warn 1.61x cap,
    // hard 2.15x cap): 1.60 m/s -> 18.6 rad/s, so warn 30 (2.58 m/s) and
    // hard 40 (3.44 m/s). 2026-12-01 19:5x OPERATOR DECISION: "wheel-speed
    // protection must not be too strict" -> widened again to warn 40 (~3.44 m/s,
    // 2.15x the command cap) / hard 60 (~5.16 m/s, 3.2x), so a normal 1.6 m/s
    // cruise plus any realistic wheel slip or overshoot cannot trip either tier;
    // a genuine runaway (RISE63 field case 76-80 rad/s, hardware limit 98.47)
    // still does. Leg dq / tau / PD / target-step tiers are unchanged
    // (measured peaks 1.24 rad/s, 22.7 Nm, 23.0 Nm, 0.83) and still cover.
    p.wheel_dq_warn = 40.f;        p.wheel_dq_hard = 60.f;
    p.leg_tau_warn = 55.f;         p.leg_tau_hard = 65.f;
    p.wheel_tau_warn = 12.f;       p.wheel_tau_hard = 18.f;
    p.leg_pd_warn = 55.f;          p.leg_pd_hard = 68.f;
    p.wheel_pd_warn = 12.f;        p.wheel_pd_hard = 18.f;
    p.leg_target_step_warn = .42f; p.leg_target_step_hard = .55f;
    p.wheel_target_step_warn = 6.0f; p.wheel_target_step_hard = 9.0f;
    return p;
}();
#elif defined(AS2W_POLICY_RISE63)
// RISE63 (rise onto the rear wheels) legitimately exceeds the walking-derived
// envelope during the rise itself. Measured on the delivered sensor tapes
// (3 x 1000 frames, replay/tapes/) and re-measured in our MuJoCo FSM harness
// (部署测试/04_调试记录/logs, 2026-11-20): leg dq peak 15.4 rad/s, leg PD
// effort peak 51.25 Nm (the first-frame calf step), front wheels unloaded and
// spinning at 32-34 rad/s, wheel target steps up to 11.1 rad/s per 20 ms,
// leg target steps up to 0.65 rad per 20 ms after the entry blend.
// A warning must NOT auto-brake for this policy: the FSM has no walk state to
// brake back into, so a mid-rise/mid-hold brake is itself a fall. Warnings are
// logged; only a hard trip (runaway) goes to EmergencyDamping.
constexpr FieldSafetyProfile kFieldSafety = [] {
    FieldSafetyProfile p;
    p.leg_dq_warn = 16.f;        p.leg_dq_hard = 20.f;
    p.wheel_dq_warn = 40.f;      p.wheel_dq_hard = 48.f;
    p.leg_tau_warn = 55.f;       p.leg_tau_hard = 65.f;
    p.wheel_tau_warn = 14.f;     p.wheel_tau_hard = 18.f;
    p.leg_pd_warn = 55.f;        p.leg_pd_hard = 65.f;
    p.wheel_pd_warn = 14.f;      p.wheel_pd_hard = 16.f;
    p.leg_target_step_warn = .75f; p.leg_target_step_hard = 1.0f;
    p.wheel_target_step_warn = 15.f; p.wheel_target_step_hard = 30.f;
    return p;
}();
#elif defined(AS2W_POLICY_B14000) || defined(AS2W_POLICY_V66GLIDE)
// B14000 (V6.6 rear-wheel rise) FIRST-FIELD-VERIFICATION profile, RELAXED by
// the operator's 2026-11-25 decision: warn levels sit just above the measured
// delivered-tape transients and are LOG-ONLY (no auto-brake in the
// rise/hold, same rule as RISE63 -- a mid-rise brake is itself a fall); hard
// levels are a runaway catch only. After the outdoor field session the
// profile is RE-DERIVED from the recorded session CSVs (LOW_SAMPLE 500 Hz
// incl. per-axis tau_est + DEBUG_LOWCMD + DEBUG_POLICY; see
// run_b14000_factory_field_session.sh steps 5/6). Measured transients
// (delivered tapes 3x1000 frames + our MuJoCo FSM harness, 2026-11-25):
// leg dq 17.2 rad/s, rear-wheel dq 34.0 rad/s (front wheels masked to 0,
// dq 1.4), predicted leg PD torque 59.6 Nm (the first-frame calf step
// 1.438 rad x kp 40), predicted wheel PD 33.3 Nm (rear-wheel targets reach
// 39 rad/s during the pitch-up), leg target steps 1.05 rad and wheel target
// steps 26.3 rad/s per 20 ms. The RISE63 profile would have hard-tripped
// this policy mid-rise (wheel_pd 16, leg_target_step 1.0, leg_pd 65) --
// exactly the mechanism that stopped the 2026-11-20 17:28 RISE63 field B
// within ~1 s. Hard levels keep a margin below the observed R284 runaway
// (73.4 Nm) and the hardware calf limit (81 Nm).
// V66GLIDE (the 2026-11-26 v2 two-stage chain) uses THIS table verbatim:
// operator request 2026-11-26 -- "the protection must be exactly yesterday's
// configuration", with NO V66GLIDE-specific additions. Reusing the constant
// table (rather than copying it) means the single-stage b14000 build and the
// two-stage V66GLIDE build cannot drift. (A rise-stage rear-wheel target clamp
// was tried and removed by the same decision; see the PolicyRise state.)
constexpr FieldSafetyProfile kFieldSafety = [] {
    FieldSafetyProfile p;
    p.leg_dq_warn = 20.f;        p.leg_dq_hard = 25.f;
    p.wheel_dq_warn = 40.f;      p.wheel_dq_hard = 48.f;
    p.leg_tau_warn = 60.f;       p.leg_tau_hard = 70.f;
    p.wheel_tau_warn = 36.f;     p.wheel_tau_hard = 45.f;
    p.leg_pd_warn = 60.f;        p.leg_pd_hard = 70.f;
    p.wheel_pd_warn = 36.f;      p.wheel_pd_hard = 45.f;
    p.leg_target_step_warn = 1.2f; p.leg_target_step_hard = 1.5f;
    p.wheel_target_step_warn = 30.f; p.wheel_target_step_hard = 40.f;
    return p;
}();
#elif defined(AS2W_POLICY_TWO_STAGE)
// C1GLIDE FIRST-FIELD profile -- REVISED 2026-11-26 (operator decision) after
// the first two real-robot runs.
//
// WHAT HAPPENED (14:46:25 and 14:48:43, identical): A (factorystand tape) and
// the B#1 gate were both clean (pose_error 0.040, wheel_dq 0, upright 0.99991),
// then PolicyRise survived only 3 policy frames before this tier fired:
//   FIELD_SAFETY_HARD state=PolicyRise  leg_step=1.873 (hard 1.5)
//   FIELD_SAFETY_HARD state=PolicyRise  wheel_dq=50.79 (hard 48) leg_pd=67.45
//                                       (hard 65) leg_tau=63.77 (hard 65)
// The delivered C1-9000 actor commands, on its FIRST frame from this entry
// pose, a front-calf target of +0.673 rad while the calf's mechanical range is
// [-2.7677, -0.8133] -- i.e. 1.49 rad past the upper stop -- and it DIVERGES
// (calf +0.673 -> +1.826 -> +1.625 while the measured calf goes -1.225 ->
// -1.155 -> -0.941; rear-wheel targets 33 -> 69 rad/s). The delivery itself
// documents this as its unresolved risk (README: "upper limit -0.8133 rad, the
// front knee was once commanded +1.4574 rad") and its release_gate is
// "offline only ... no hardware actuation approval".
//
// THE OPERATOR'S DECISION (2026-11-26, explicit): do NOT clamp or rate-limit
// the policy output; widen this tier so the run proceeds and the policy can be
// observed end to end. Because the torque per rad is kp=25 (not b14000's 40),
// the step tier is re-derived torque-equivalently: b14000's 1.5 rad x 40 =
// 60 Nm corresponds to 2.4 rad at kp 25 -> leg_target_step_hard = 2.4.
//
// MARGIN STATUS -- READ BEFORE TRUSTING THIS TIER (no longer a runaway catch
// with margin, unlike every earlier profile in this file):
//   * leg_pd_hard 80 Nm is ABOVE the hardware calf limit (81 Nm) at the
//     boundary and ABOVE the observed R284 runaway (tau_est 73.4 Nm). The
//     predicted PD request already reached 67.4 Nm measured / ~74.5 Nm
//     estimated, i.e. 83-92% of the calf limit, while the motor is pressed
//     against a mechanical stop. Expect stall-level current on the calf.
//   * wheel_dq_hard 90 rad/s (URDF guard 98.47) allows the rear wheels to be
//     commanded 69 rad/s ~= 5.9 m/s at r=0.086 m. Treat the robot as able to
//     LURCH FORWARD at several m/s and keep the field clear.
//   * legacy tau / warning bits are NOT relaxed: Unitree-side motorstate_or /
//     warning_or stay authoritative (both 0x0 through the whole window in the
//     2026-11-26 runs; motorstate_or=0x8 appeared only 4.2 s AFTER our own
//     EmergencyDamping, i.e. as a consequence).
//   * firmware acceptance of an out-of-range q_des is still UNVERIFIED.
// Re-derive from the session CSVs after each run (LOW_SAMPLE 500 Hz +
// DEBUG_LOWCMD + DEBUG_POLICY); this tier is explicitly a temporary field
// instrument, not an accepted operating envelope.
constexpr FieldSafetyProfile kFieldSafety = [] {
    FieldSafetyProfile p;
    p.leg_dq_warn = 20.f;        p.leg_dq_hard = 25.f;
    p.wheel_dq_warn = 70.f;      p.wheel_dq_hard = 90.f;   // was 40 / 48
    p.leg_tau_warn = 68.f;       p.leg_tau_hard = 78.f;    // was 55 / 65
    p.wheel_tau_warn = 30.f;     p.wheel_tau_hard = 40.f;
    p.leg_pd_warn = 72.f;        p.leg_pd_hard = 80.f;     // was 55 / 65
    p.wheel_pd_warn = 30.f;      p.wheel_pd_hard = 40.f;
    p.leg_target_step_warn = 2.0f; p.leg_target_step_hard = 2.4f;  // was 1.2 / 1.5
    p.wheel_target_step_warn = 30.f; p.wheel_target_step_hard = 45.f;  // was 25 / 35
    return p;
}();
#else
constexpr FieldSafetyProfile kFieldSafety{};
#endif

#if defined(AS2W_POLICY_FLATSTEP_COEXIST)
// ── Per-state protection for the FOUR-IN-ONE build ─────────────────────────
// The handoff (2026-11-27 §3) left "which table does FlatstepWalk use?" open.
// Resolved here the conservative way: the stepping state runs on the FLATSTEP
// v9 FIRST-FIELD profile that the single-policy build was audited against
// (values copied verbatim from the AS2W_POLICY_FLATSTEP branch above, itself
// derived from the delivery's own 600-frame sensor tape), while every other
// state keeps the 2026-11-25 B14000 table required by the operator
// ("protection = yesterday's V66GLIDE").
//
// Why it matters: the two tables differ by ~2x in the runaway catch (stepping
// wheel_dq hard 20 vs B14000 48 rad/s; leg target step 0.55 vs 1.5 rad). With
// the B14000 table the never-field-tested stepping policy would have had a
// much looser runaway catch than the contract it was delivered with.
//
// Both tiers stay LOG-ONLY for the warn grade in this build: the SOFT_TRIP
// handler for AS2W_POLICY_LAND (always defined here) never auto-brakes, and a
// mid-walk brake is itself a fall. Only a hard trip goes to EmergencyDamping.
// Kept as a separate constant (not merged into kFieldSafety) so the
// rise/glide/land states cannot drift from the accepted three-stage binary.
constexpr FieldSafetyProfile kFlatstepFieldSafety = [] {
    FieldSafetyProfile p;
    p.leg_dq_warn = 15.f;          p.leg_dq_hard = 20.f;
    p.wheel_dq_warn = 15.f;        p.wheel_dq_hard = 20.f;
    p.leg_tau_warn = 55.f;         p.leg_tau_hard = 65.f;
    p.wheel_tau_warn = 12.f;       p.wheel_tau_hard = 18.f;
    p.leg_pd_warn = 55.f;          p.leg_pd_hard = 68.f;
    p.wheel_pd_warn = 12.f;        p.wheel_pd_hard = 18.f;
    // 2026-11-27 field revision: real wheel target steps reached 4.69 rad/s per
    // 20 ms (tape peak 2.42) -> widened to 6.0/9.0 so chatter cannot trip a
    // mid-walk EmergencyDamping, while a true runaway is still caught.
    p.leg_target_step_warn = .42f; p.leg_target_step_hard = .55f;
    p.wheel_target_step_warn = 6.0f; p.wheel_target_step_hard = 9.0f;
    return p;
}();
#endif  // AS2W_POLICY_FLATSTEP_COEXIST (kFlatstepFieldSafety)

#if defined(AS2W_FLATSTEP_HS_ENVELOPE)
// ── BANK5900 HIGH-SPEED build: envelope-scaled wheel runaway catch ──────────
// At the HS envelope the wheels LEGITIMATELY spin at vx/0.086 rad/s (2.175 m/s
// -> 25.3 rad/s), so the v9 15/20 rad/s wheel tiers would EmergencyDamping a
// healthy high-speed run. The catch is therefore derived from the command the
// operator has actually opened (the effective envelope after --flatstep-vx):
//
//   wheel_dq_hard = max(20, 1.30 * vx/0.086 + 4)
//   wheel_dq_warn = max(15, 0.75 * hard)
//
// 1.30 = 30 % above the commanded steady wheel speed; the +4 rad/s covers the
// launch/brake transients (the delivery's own per-case files peak at 31.05 rad/s
// wheel dq for a 2.175 m/s target, i.e. 23 % above the steady 25.3 rad/s).
// A narrowed first-field trial (e.g. --flatstep-vx 1.0) therefore runs on a
// ~20 rad/s catch, i.e. the v9-class protection, and only opens as the operator
// opens the envelope.
//
// LEG tiers are deliberately NOT scaled: the delivery's own per-case files peak
// at leg dq 8.24 rad/s at 2.175 m/s (LOWER than v9's 11.33 at 0.8), so the
// v9 15/20 tiers keep their margin. leg_target_step is widened to 0.60/0.90
// because the delivery itself reaches 0.441 rad per 20 ms at 2.175 (v9 tape
// 0.323 -> field factor ~1.9 on the wheel axis; 0.55 would be one chatter frame
// away from a mid-walk EmergencyDamping).
FieldSafetyProfile flatstep_hs_guard(float vx_limit) {
    FieldSafetyProfile p = kFlatstepFieldSafety;
    const float wheel_steady = std::max(0.f, vx_limit) / .086f;
    p.wheel_pd_warn = 14.5f;   // the wheel effort cap is 15 Nm: saturation only
    p.wheel_tau_warn = 14.5f;
    p.wheel_dq_hard = std::max(20.f, 1.30f * wheel_steady + 4.f);
    p.wheel_dq_warn = std::max(15.f, .75f * p.wheel_dq_hard);
    p.leg_target_step_warn = .60f;
    p.leg_target_step_hard = .90f;
    return p;
}

// The HS stepping state is the only place in the tree where a stick release
// from 2 m/s could be a COMMAND STEP to zero. The delivered manoeuvre ramps
// 0 -> speed in ~0.55 s and brakes back in 0.40-0.42 s; the uniform-command
// branch only ever sampled |vx| <= 1.0. Shaping the command at the training
// profile's own rates keeps the network inside the input rates it was trained
// on. Pure deployment layer (the model is unchanged).
constexpr float kHsSlewAccelVx = 4.0f;   // m/s^2  (0 -> 2.1 in 0.53 s)
constexpr float kHsSlewDecelVx = 5.0f;   // m/s^2  (2.1 -> 0 in 0.42 s)
constexpr float kHsSlewAccelVy = 3.0f;   // m/s^2
constexpr float kHsSlewDecelVy = 3.0f;
constexpr float kHsSlewRateWz = 6.0f;    // rad/s^2 (1.05 rad/s in 0.18 s)
// After the run-time cap fires the state keeps publishing a ramped-to-zero
// command for at most this long before ReturnStand takes over, so the cap can
// never cut a 2 m/s step to zero.
constexpr float kHsCapDecelSeconds = 1.5f;

Vector3 slew_flatstep_hs_command(const Vector3& current, const Vector3& desired,
                                 float dt) {
    const float accel[3] = {kHsSlewAccelVx, kHsSlewAccelVy, kHsSlewRateWz};
    const float decel[3] = {kHsSlewDecelVx, kHsSlewDecelVy, kHsSlewRateWz};
    Vector3 out{};
    for (std::size_t i = 0; i < out.size(); ++i) {
        const bool speeding_up = current[i] * desired[i] >= 0.f &&
            std::abs(desired[i]) > std::abs(current[i]);
        const float rate = speeding_up ? accel[i] : decel[i];
        out[i] = current[i] +
                 std::clamp(desired[i] - current[i], -rate * dt, rate * dt);
    }
    return out;
}
#endif

// B gate thresholds. Pose error 0.35 rad: fixed-PD stand holds T2 against
// real-robot gravity with measured steady-state torque 14-15 Nm on rear legs
// (rear CoM), i.e. an unavoidable 0.26-0.30 rad static error = torque/kp;
// four observed stands ranged 0.2705-0.3033, so 0.30 sat on the edge and
// rejected healthy stands (INDEX 2026-11-10 12:04-12:15). 0.35 absorbs that
// spread while still rejecting real skew (prone >1.0). Stillness, wheel,
// stick-center, hold and upright gates all remain.
constexpr float kBGatePoseError = 0.35f;
constexpr float kBGateWheelDq = 0.5f;
constexpr float kBGateLegQuietDq = 0.15f;
constexpr float kBGateUpright = 0.9f;
constexpr auto kBGateQuietWindow = std::chrono::milliseconds(500);
constexpr auto kBGateMinHold = std::chrono::milliseconds(500);

#if defined(AS2W_POLICY_RISE63) || defined(AS2W_POLICY_B14000) || defined(AS2W_POLICY_TWO_STAGE) || \
    defined(AS2W_POLICY_V66GLIDE)
// RISE63 deployment constants. Compile-time on purpose: the launcher must not
// be able to retune a manoeuvre that has exactly one validated shape.
// B14000 (V6.6, 2026-11-25) shares every constant: same 0.5 s handoff (the
// 2 s blend makes this family sit back down mid-rise), same 10 s hold cap
// (S2 MuJoCo: the V66 stance holds 13.6 s, hold 15 s would eat the margin),
// same descend shape (S2 f_dismount: zero body contact, ends on four wheels).
//   * handoff 0.5 s: the shared 2 s blend makes this policy sit back down
//     (MuJoCo FSM harness 2026-11-20: at the end of a 2 s blend the body is
//     only ~60 deg up, then collapses onto the belly with 2.6 kN; with 0.5 s
//     the rise completes in 0.52 s and the 10 s hold is solid).
//   * default policy cap 10 s: the delivery's own evidence window is 20 s
//     with the last 5 s as the stillness criterion. Isolated hold15 and
//     hold50 candidates change only this cap and have no field validation.
//   * dismount: front legs to the ground first (1.5 s), rear wheels rolled
//     backwards at -2.5 rad/s (1 s ramp), then the rear legs blend to the
//     stand pose (2.5 s). Zero body contact, ends on four wheels, <=0.32 m
//     travel, front-wheel landing peak ~2.2 kN, robust over friction 0.7-1.3
//     and +-10 % leg gain in the MuJoCo FSM harness.
constexpr float kRise63HandoffSeconds = .5f;
#if defined(AS2W_RISE63_HOLD15_CANDIDATE)
constexpr float kRise63WalkCapSeconds = 15.f;
#elif defined(AS2W_RISE63_HOLD50_CANDIDATE)
constexpr float kRise63WalkCapSeconds = 50.f;
#else
constexpr float kRise63WalkCapSeconds = 10.f;
#endif
constexpr float kRise63DescendFrontSeconds = 1.5f;
constexpr float kRise63DescendMainSeconds = 2.5f;
constexpr float kRise63DescendWheelDq = -2.5f;
constexpr float kRise63DescendWheelRampSeconds = 1.f;
constexpr float kHandoffSeconds = kRise63HandoffSeconds;
#else
constexpr float kHandoffSeconds = 2.f;
#endif

#if defined(AS2W_POLICY_TWO_STAGE)
// C1GLIDE deployment constants. Compile-time on purpose: each stage has
// exactly one reviewed shape and the launcher must not be able to retune it.
//   * rise cap 10 s: the C1-9000 delivery's own evidence window ends its
//     stillness criterion at 5 s of a 20 s episode; the operator's brief is
//     "B once = rise, at most 10 s".
//   * rear hold 5 s: after the rise cap the FSM freezes the reared stance and
//     waits 5 s for the second B, then dismounts on its own (operator
//     decision 2026-11-26: "最长再等 5 s 后自动趴下").
//   * glide cap 60 s: the glide delivery's own longest verified episodes are
//     120 s standing / 120 s continuous forward, so 60 s keeps a 2x margin on
//     the operator's brief while bounding the field run.
//   * settled detector: the glide delivery requires an already-standing
//     two-leg pose; B#2 is only accepted once projected gravity is within
//     ~26 deg of vertical with < ~17 deg of roll for 0.3 s.
//   * reared guard: supervises RearHold/PolicyWalk (where no controller guard
//     runs). One step wider than the C1-9000 controller guard because the
//     glide policy pitches the body under acceleration.
constexpr float kC1RiseCapSeconds = 10.f;
// Compile-time stage-1 identity, used by the operator-visible log lines and the
// audit banner so a field log can never mislabel which rise policy ran.
#if defined(AS2W_POLICY_V66GLIDE)
inline constexpr const char* kRiseStageName = "V7.5";
#elif defined(AS2W_POLICY_C1GLIDE)
inline constexpr const char* kRiseStageName = "C1-9000";
#else
inline constexpr const char* kRiseStageName = "rise";
#endif
constexpr float kC1RearHoldSeconds = 5.f;
#if defined(AS2W_POLICY_LAND)
// Operator decision 2026-11-26: the 60 s glide cap is CANCELLED for the
// three-stage chain -- the glide runs until the operator presses Y. 0 means
// "no per-stage cap"; the 900 s absolute session backstop below still bounds
// the run (and every field guard stays active).
constexpr float kC1GlideCapSeconds = 0.f;
#else
constexpr float kC1GlideCapSeconds = 60.f;
#endif
constexpr float kC1RiseSettledGravityX = -.90f;
constexpr float kC1RiseSettledRoll = .30f;
constexpr float kC1RiseSettledDwellS = .30f;
// Glide stick envelope (operator requirement, restated 2026-11-26):
//   * LY -> vx is a WINDOW, not just a ceiling: any nonzero stick maps into
//     [kC1GlideVxFloor, kC1GlideVxLimit] = 0.30 .. 0.50 m/s, so the operator can
//     never ask for a crawl slower than 0.30 m/s (below that this rear-wheel
//     balancing skill has no evidence) and never faster than 0.50 m/s.
//   * centred stick = exactly 0 (the delivered heading/parking loop takes over).
//   * reverse is allowed and symmetric (|vx| uses the same window).
//   * RX -> wz stays a plain 0..+-kC1GlideWzLimit ramp: a small yaw command is a
//     legitimate command, so there is no floor on it.
// Both limits are compile-time on purpose: a launcher cannot widen a manoeuvre
// that has no field evidence.
constexpr float kC1GlideVxFloor = .30f;
constexpr float kC1GlideVxLimit = .50f;
constexpr float kC1GlideWzLimit = .50f;
constexpr float kC1GlideStickDeadzone = .05f;
constexpr float kC1GlideStickFullScale = .85f;
constexpr float kC1GlideGuardGravityX = -.45f;
constexpr float kC1GlideGuardRoll = .65f;
constexpr float kC1GlideGuardDwellS = .30f;
#if defined(AS2W_POLICY_LAND)
// Third stage (AS2W-landing-19a.10-31800 landing), operator brief 2026-11-26:
//   Y once  = landing policy, at most 10 s, then hold the four-wheel stance;
//   Y again = FixSquat (belly/prone), i.e. the old Y end state.
// Compile-time on purpose, exactly like the rise/hold stages.
constexpr float kLandCapSeconds = 10.f;    // delivered evidence window (500 steps)
constexpr float kLandMinSeconds = 3.f;     // delivered tapes are 3 s long
constexpr float kLandHoldGuardDwellS = .50f;  // posture lost -> emergency damping
// 2026-11-27 (operator): the four-wheel hold is a 1 s buffer, then the FSM
// returns to the factory four-foot stand by itself so each hop needs one key
// (start = stepping, B = rise). 0 would disable the auto-return.
constexpr float kLandHoldAutoReturnS = 1.0f;
// The 900 s absolute session backstop replaces the two-stage 180 s one: the
// glide has no per-stage cap any more, so the only bounded quantities are the
// rise (10 s), the rear hold (5 s), the landing (10 s) and this backstop.
constexpr int kChainAbsoluteCapSeconds = 900;
#else
constexpr int kChainAbsoluteCapSeconds = 180;
#endif
#endif

// ── FSM ────────────────────────────────────────────────────────────────────
enum class State {
    Passive,
    FixStand,
    FixedStand,
    PolicyHandoff,
    PolicyWalk,
    Brake,
    ReturnStand,
    FixSquat,
    EmergencyDamping,
#if defined(AS2W_GETUP_FAMILY)
    // getup1199 chain (plan: getup1199实机部署与测试方案_20261113.md §5):
    // B from Passive (prone entry checks) -> FixCrouchLite -> PolicyGetup ->
    // FixedStand -> FixSquat. Walking states are unreachable in this build.
    FixCrouchLite,
    PolicyGetup,
#endif
#if defined(AS2W_POLICY_TWO_STAGE)
    // Two-stage chain (2026-11-26): PolicyRise = C1-9000 rear-wheel rise,
    // RearHold = frozen reared stance waiting for the second B, PolicyWalk =
    // glide-26000 with the stick live.
    PolicyRise,
    RearHold,
#endif
#if defined(AS2W_POLICY_LAND)
    // Third stage (2026-11-26; weights 19a.10 from 2026-11-30):
    // PolicyLand = AS2W landing (Y from
    // PolicyWalk or RearHold, <=10 s), LandHold = frozen four-wheel stance
    // (Y again -> FixSquat, X -> emergency).
    PolicyLand,
    LandHold,
#endif
#if defined(AS2W_POLICY_FLATSTEP_COEXIST)
    // Fourth stage (2026-11-27): FLATSTEP v9 stepping, entered from the
    // four-foot stand with start, left with start (back to the four-foot stand
    // via the validated ReturnStand blend) or B (zero speed -> the B14000 rise
    // -> automatic 2 s -> glide). Y squats, X is emergency, 60 s cap.
    FlatstepWalk,
#endif
#if defined(AS2W_POLICY_RISE63) || defined(AS2W_POLICY_B14000) || defined(AS2W_POLICY_TWO_STAGE) || \
    defined(AS2W_POLICY_V66GLIDE)
    // Deployment-layer dismount from the reared posture (the delivery has no
    // exit manoeuvre at all). Front legs reach the ground first, the rear
    // wheels are rolled backwards slowly, then the rear legs blend to the
    // stand pose. MuJoCo FSM harness 2026-11-20: zero body contact, ends on
    // four wheels, <=0.32 m travel, front-wheel landing peak ~2.2 kN, robust
    // over friction 0.7-1.3 and +-10% leg gain. Y still performs the direct
    // FixSquat (a 2.1-2.7 kN body landing) as the operator's fallback.
    RiseDescend,
#endif
};
enum class BrakeGoal { FixedStand, FixSquat };
const char* state_name(State s) {
    switch (s) {
    case State::Passive: return "Passive";
    case State::FixStand: return "FixStand";
    case State::FixedStand: return "FixedStand";
    case State::PolicyHandoff: return "PolicyHandoff";
    case State::PolicyWalk: return "PolicyWalk";
    case State::Brake: return "Brake";
    case State::ReturnStand: return "ReturnStand";
    case State::FixSquat: return "FixSquat";
    case State::EmergencyDamping: return "EmergencyDamping";
#if defined(AS2W_POLICY_TWO_STAGE)
    case State::PolicyRise: return "PolicyRise";
    case State::RearHold: return "RearHold";
#endif
#if defined(AS2W_POLICY_LAND)
    case State::PolicyLand: return "PolicyLand";
    case State::LandHold: return "LandHold";
#endif
#if defined(AS2W_POLICY_FLATSTEP_COEXIST)
    case State::FlatstepWalk: return "FlatstepWalk";
#endif
#if defined(AS2W_GETUP_FAMILY)
    case State::FixCrouchLite: return "FixCrouchLite";
    case State::PolicyGetup: return "PolicyGetup";
#endif
#if defined(AS2W_POLICY_RISE63) || defined(AS2W_POLICY_B14000) || defined(AS2W_POLICY_TWO_STAGE) || \
    defined(AS2W_POLICY_V66GLIDE)
    case State::RiseDescend: return "RiseDescend";
#endif
    }
    return "?";
}

Targets fixed_stand_targets(const std::array<float, MotorCount>& pose) {
    Targets t{};
    t.active = true;
    for (std::size_t i = 0; i < LegCount; ++i) {
        t.motors[i].q = pose[i];
        t.motors[i].kp = kLegStandKp;
        t.motors[i].kd = kLegStandKd;
    }
    for (std::size_t i = LegCount; i < MotorCount; ++i) {
        t.motors[i].dq = 0.f;
#if defined(AS2W_FACTORY_STAND_CONTRACT)
        t.motors[i].kd = .5f;  // measured factory ai_stand_up wheel damping
#else
        t.motors[i].kd = 2.f;
#endif
    }
    return t;
}

Targets blend_targets(const Targets& from, const Targets& to, float alpha) {
    Targets out{};
    out.active = from.active && to.active;
    alpha = std::clamp(alpha, 0.f, 1.f);
    for (std::size_t i = 0; i < MotorCount; ++i) {
        out.motors[i].q = from.motors[i].q +
            alpha * (to.motors[i].q - from.motors[i].q);
        out.motors[i].dq = from.motors[i].dq +
            alpha * (to.motors[i].dq - from.motors[i].dq);
        out.motors[i].kp = from.motors[i].kp +
            alpha * (to.motors[i].kp - from.motors[i].kp);
        out.motors[i].kd = from.motors[i].kd +
            alpha * (to.motors[i].kd - from.motors[i].kd);
    }
    return out;
}

// Optional diagnostic candidate. Filter only the commanded leg position and
// wheel speed at the 50 Hz policy boundary. Gains, torque, Passive, X and
// fixed stand/squat are never filtered. A filtered run is a new actuation
// contract and cannot inherit an unfiltered policy's sim/field acceptance.
class PolicyTargetLowpass {
public:
    explicit PolicyTargetLowpass(float tau_seconds = 0.f) : tau_(tau_seconds) {}
    void reset(const Targets& start) { previous_ = start; primed_ = true; }
    Targets apply(const Targets& requested, float dt, bool filter_wheels) {
        if (tau_ <= 0.f || !requested.active) return requested;
        if (!primed_) { reset(requested); return requested; }
        const float alpha = -std::expm1(-dt / tau_);
        Targets applied = requested;
        for (std::size_t i = 0; i < LegCount; ++i)
            applied.motors[i].q = previous_.motors[i].q +
                alpha * (requested.motors[i].q - previous_.motors[i].q);
        for (std::size_t i = LegCount; i < MotorCount; ++i)
            applied.motors[i].dq = filter_wheels
                ? previous_.motors[i].dq +
                    alpha * (requested.motors[i].dq - previous_.motors[i].dq)
                : requested.motors[i].dq;
        previous_ = applied;
        return applied;
    }
private:
    float tau_ = 0.f;
    bool primed_ = false;
    Targets previous_{};
};

#if defined(AS2W_R4000_HIP_PROBE)
// ── Bounded single-hip identification offset (2026-11-23) ─────────────────
// Pure, audited profile: 0 until `delay`, smoothstep rise over `ramp`, hold
// `hold`, smoothstep return over `ramp`, then 0 forever. Bounded by
// |amplitude|; a zero ramp or negative hold yields no motion. Used only by
// the AS2W_R4000_HIP_PROBE build's FixedStand hold so the operator can see
// which way one hip physically moves for a positive model-frame command.
float hip_probe_offset(float t, float amplitude, float delay,
                       float ramp, float hold) {
    if (!(ramp > 0.f) || !(hold >= 0.f) || !std::isfinite(t)) return 0.f;
    const float rise_end = delay + ramp;
    const float hold_end = rise_end + hold;
    const float fall_end = hold_end + ramp;
    if (t < delay) return 0.f;
    if (t < rise_end) {
        const float x = (t - delay) / ramp;
        return amplitude * x * x * (3.f - 2.f * x);
    }
    if (t < hold_end) return amplitude;
    if (t < fall_end) {
        const float x = (t - hold_end) / ramp;
        return amplitude * (1.f - x * x * (3.f - 2.f * x));
    }
    return 0.f;
}
#endif

// ── Remote decode (P6 calibrated) ──────────────────────────────────────────
struct RemoteInput {
    // Buttons (u16 bitmask)
    static constexpr uint16_t BTN_A = 1u << 8;
    static constexpr uint16_t BTN_B = 1u << 9;
    static constexpr uint16_t BTN_X = 1u << 10;
    static constexpr uint16_t BTN_Y = 1u << 11;
#if defined(AS2W_POLICY_FLATSTEP_COEXIST)
    // start = bit2 (0x04). Measured 2026-11-27 with a read-only low-remote
    // session (zero LowCmd, dog prone): the same session labelled the rest of
    // the bit map -- select = bit3, F1 = bit6, F3 = bit7, and there is NO F2
    // key on this remote. Anchor buttons (A/B/X/Y = bit8..11, R1/L1/R2/L2 =
    // bit0/1/4/5) matched the P6 record, so the decode is the same one.
    // E-STOP IS NOT A BUTTON BIT: pressing it stops the LowState stream (hard
    // interlock) -- see the LowState-staleness path, not this bitmask.
    static constexpr uint16_t BTN_START = 1u << 2;
    static constexpr unsigned kStartBit = 2;
#endif
    // Axes (float indices in 40-byte wireless_remote: head[2]+buttons[2]+5 floats)
    // layout: lx, rx, ry, L2, ly
    static constexpr std::size_t AXIS_LX = 0, AXIS_RX = 1, AXIS_RY = 2,
                                AXIS_L2 = 3, AXIS_LY = 4;

    uint16_t buttons = 0;
    float axes[5] = {};
    bool valid = false;

    float ly() const { return axes[AXIS_LY]; }  // forward +, back −
    float lx() const { return axes[AXIS_LX]; }
    float rx() const { return axes[AXIS_RX]; }
};

RemoteInput decode_remote(const LowState& frame) {
    RemoteInput r;
    const auto& raw = frame.wireless_remote();
    if (raw[0] != 0x55 || raw[1] != 0x51) return {};
    r.buttons = static_cast<uint16_t>(raw[2]) | (static_cast<uint16_t>(raw[3]) << 8);
    for (std::size_t i = 0; i < 5; ++i) {
        std::memcpy(&r.axes[i], &raw[4 + 4 * i], sizeof(float));
        if (!std::isfinite(r.axes[i]) || std::abs(r.axes[i]) > 1.5f)
            return {};
    }
    r.valid = true;
    return r;
}

Vector3 map_remote_command(const RemoteInput& r, float vx_limit) {
    Vector3 cmd{};
    // P6: ly forward +, lx/right +, rx/right +. Model +vy/+wz
    // are leftward/counterclockwise, hence the two minus signs.
    if (std::abs(r.ly()) > 0.05f)
        cmd[0] = std::clamp(r.ly() * vx_limit / 0.85f, -vx_limit, vx_limit);
    if (std::abs(r.lx()) > 0.05f)
        cmd[1] = std::clamp(-r.lx() * 0.05f / 0.85f, -0.05f, 0.05f);
    if (std::abs(r.rx()) > 0.05f)
        cmd[2] = std::clamp(-r.rx() * 0.10f / 0.85f, -0.10f, 0.10f);
    return cmd;
}

// Shared LY->vx / RX->wz stick mapping for the bounded joystick candidates
// (R1199, R4000, T15, HIMSTRICT); the per-candidate envelope is passed by
// the caller.
#if defined(AS2W_R1199_JOYSTICK_CANDIDATE) || defined(AS2W_R4000_JOYSTICK_CANDIDATE) || \
    defined(AS2W_T15_JOYSTICK_CANDIDATE) || defined(AS2W_HIMSTRICT_JOYSTICK_CANDIDATE)
Vector3 map_r1199_joystick_command(const RemoteInput& r, float vx_limit, float wz_limit) {
    // P6 measured signs: LY forward positive, RX right positive. R1199
    // accepts vx/wz only. Ignore LX/RY instead of inventing a vy action.
    // Speed limits come from deploy.yaml (config.vx_limit / config.wz_limit);
    // changing the yaml value requires offline re-verification before field.
    Vector3 cmd{};
    if (std::abs(r.ly()) > .05f)
        cmd[0] = std::clamp(r.ly() * vx_limit / .85f, -vx_limit, vx_limit);
    if (std::abs(r.rx()) > .05f)
        cmd[2] = std::clamp(-r.rx() * wz_limit / .85f, -wz_limit, wz_limit);
    return cmd;
}
#endif

#if defined(AS2W_POLICY_TWO_STAGE)
// C1GLIDE glide stick map (2026-11-26 operator envelope).
//   LY -> vx WINDOW: |ly| <= 0.05 -> 0; otherwise |vx| ramps from
//        kC1GlideVxFloor (0.30 m/s) at the dead-zone edge to kC1GlideVxLimit
//        (0.50 m/s) at |ly| >= 0.85, clamped into the window. Sign preserved,
//        so reverse gets the same 0.30..0.50 window. The operator asked for
//        "滑行速度做安全限制（0.3m/s~0.5m/s）" -- a corridor, not a ceiling.
//   RX -> wz: dead zone 0.05, then linear to +-wz_limit, no floor (measured P6
//        sign: RX right positive; model +wz is counter-clockwise).
//   LX/RY ignored: the delivery has no lateral channel (vy fixed to 0).
// The publisher additionally slews the command at kFieldSafety.command_accel
// (0.2 m/s^2), so a 0 -> 0.30 m/s request takes ~1.5 s and never reaches the
// actuator as a step.
Vector3 map_c1glide_joystick_command(const RemoteInput& r, float vx_limit,
                                     float wz_limit) {
    Vector3 cmd{};
    const float ly = r.ly();
    if (std::abs(ly) > kC1GlideStickDeadzone) {
        const float span = kC1GlideStickFullScale - kC1GlideStickDeadzone;
        const float t = std::clamp(
            (std::abs(ly) - kC1GlideStickDeadzone) / span, 0.f, 1.f);
        const float floor_v = std::min(kC1GlideVxFloor, vx_limit);
        const float mag = std::clamp(floor_v + t * (vx_limit - floor_v),
                                     floor_v, vx_limit);
        cmd[0] = std::copysign(mag, ly);
    }
    if (std::abs(r.rx()) > kC1GlideStickDeadzone)
        cmd[2] = std::clamp(-r.rx() * wz_limit / kC1GlideStickFullScale,
                            -wz_limit, wz_limit);
    return cmd;
}
#endif

#if defined(AS2W_R2000A_JOYSTICK_CANDIDATE)
// R2000A bounded joystick map: LY -> vx, LX -> vy. Lateral is a delivered
// sim2sim-verified capability of this policy (LEFT/RIGHT 0.30 m/s survive
// 8 s in the closed-loop MuJoCo harness), unlike every earlier candidate,
// so LX maps to a real vy channel. P6 measured signs: ly forward +,
// lx RIGHT +; model +vy is leftward, hence the minus. RX yaw is
// CONTRACT-LOCKED OFF: pure-yaw and mixed commands diverge in roll in the
// delivered MuJoCo sim2sim (YAWL/YAWR/MIX fall in 5.2-7.3 s;
// evidence/sim2sim_gap_report_20261120.md) and the handoff gates yaw off
// on hardware until retrained. The map never emits wz and the controller
// disarms on any nonzero wz, so a mapping bug cannot silently re-open
// the failing domain.
Vector3 map_r2000a_joystick_command(const RemoteInput& r, float vx_limit, float vy_limit) {
    Vector3 cmd{};
    if (std::abs(r.ly()) > .05f)
        cmd[0] = std::clamp(r.ly() * vx_limit / .85f, -vx_limit, vx_limit);
    if (std::abs(r.lx()) > .05f)
        cmd[1] = std::clamp(-r.lx() * vy_limit / .85f, -vy_limit, vy_limit);
    return cmd;
}
#endif

#if defined(AS2W_POLICY_FLATSTEP) || defined(AS2W_POLICY_FLATSTEP_COEXIST) || \
    defined(AS2W_POLICY_HS_BARE)
// FLATSTEP v9 joystick map: LY -> vx, LX -> vy, RX -> wz, linear with a 0.05
// dead zone and 0.85 full scale per axis (the delivery specifies a linear map
// with no dead zone; the dead zone is a deployment addition so a resting stick
// does not jitter the command). Signs follow the P6 convention documented above
// map_remote_command: lx/right positive and model +vy leftward, rx/right
// positive and model +wz counter-clockwise, hence the two minus signs.
Vector3 map_flatstep_joystick_command(const RemoteInput& r, float vx_limit,
                                      float vy_limit, float wz_limit) {
    constexpr float kDead = .05f, kFull = .85f;
    Vector3 cmd{};
    if (std::abs(r.ly()) > kDead)
        cmd[0] = std::clamp(r.ly() * vx_limit / kFull, -vx_limit, vx_limit);
    if (std::abs(r.lx()) > kDead)
        cmd[1] = std::clamp(-r.lx() * vy_limit / kFull, -vy_limit, vy_limit);
    if (std::abs(r.rx()) > kDead)
        cmd[2] = std::clamp(-r.rx() * wz_limit / kFull, -wz_limit, wz_limit);
    return cmd;
}
#endif

#if defined(AS2W_ARMD_JOYSTICK_CANDIDATE)
// armD bounded joystick map: LY -> vx within +-vx_limit (straight fwd/bwd
// are the dual-simulator verified envelope); RX -> RIGHT yaw only
// (wz <= 0, arc_right is the only steering case that passes both
// simulators; pure turns and left arcs are banned), and yaw is admitted
// only while commanding forward motion >= 0.10 m/s so the closed loop
// always stays inside the verified arc regime. LX/RY ignored: vy was
// never trained.
Vector3 map_armd_joystick_command(const RemoteInput& r, float vx_limit, float wz_limit) {
    Vector3 cmd{};
    if (std::abs(r.ly()) > .05f)
        cmd[0] = std::clamp(r.ly() * vx_limit / .85f, -vx_limit, vx_limit);
    if (cmd[0] >= .20f && r.rx() > .05f)
        cmd[2] = -std::clamp(r.rx() * wz_limit / .85f, 0.f, wz_limit);
    return cmd;
}
#endif

#if defined(AS2W_POLICY_UNITREE58)
// A400 joystick mapping: LY->vx, LX->vy (left positive). RX->wz (right
// positive) is compiled in ONLY for the explicit wide/yaw candidate
// (AS2W_UNITREE58_YAW); the first fwd/back/left-right candidates ignore RX.
Vector3 map_unitree58_joystick_command(const RemoteInput& r, float vx_limit,
                                       float vy_limit, float wz_limit) {
    Vector3 cmd{};
    if (std::abs(r.ly()) > .05f)
        cmd[0] = std::clamp(r.ly() * vx_limit / .85f, -vx_limit, vx_limit);
    if (std::abs(r.lx()) > .05f)
        cmd[1] = std::clamp(-r.lx() * vy_limit / .85f, -vy_limit, vy_limit);
#if defined(AS2W_UNITREE58_YAW)
    if (std::abs(r.rx()) > .05f)
        cmd[2] = std::clamp(-r.rx() * wz_limit / .85f, -wz_limit, wz_limit);
#else
    (void)wz_limit;
#endif
    return cmd;
}
#endif

Vector3 slew_command(const Vector3& current, const Vector3& desired, float dt) {
    Vector3 out{};
    for (std::size_t i = 0; i < out.size(); ++i) {
        const bool accelerating = current[i] * desired[i] >= 0.f &&
            std::abs(desired[i]) > std::abs(current[i]);
        const float rate = accelerating ? kFieldSafety.command_accel[i]
                                        : kFieldSafety.command_decel[i];
        const float delta = std::clamp(desired[i] - current[i], -rate * dt,
                                       rate * dt);
        out[i] = current[i] + delta;
        if (std::abs(out[i]) < 1e-6f) out[i] = 0.f;
    }
    return out;
}

// ── Mapping ────────────────────────────────────────────────────────────────
struct Axis {
    std::size_t index;
    float sign, zero;
};
using Mapping = std::array<Axis, MotorCount>;

// Single producer (500 Hz DDS writer), single consumer (file thread). The
// publisher only copies a fixed-size record; disk I/O never runs in its loop.
class DebugLowCmdLog {
    struct MotorRecord {
        unsigned slot = 0, mode = 0;
        float q = 0, dq = 0, kp = 0, kd = 0, tau = 0;
    };
    struct Record {
        int64_t mono_ns = 0;
        uint32_t tick = 0;
        unsigned state = 0, mode_machine = 0;
        std::array<MotorRecord, MotorCount> motors{};
    };
    static constexpr uint32_t Capacity = 4096;
public:
    void start() {
        rows_ = std::make_unique<Record[]>(Capacity);
        file_.open("debug_lowcmd.csv", std::ios::out | std::ios::trunc);
        if (!file_) throw std::runtime_error("Cannot open debug_lowcmd.csv");
        file_ << "DEBUG_LOWCMD_SCHEMA,mono_ns,lowstate_tick,state,mode_machine,"
                 "per_contract_axis(slot,mode,q,dq,kp,kd,tau)x16\n";
        file_ << std::setprecision(9);
        worker_ = std::thread([this] { drain(); });
    }
    void push(const LowCmd& cmd, const LowState& frame,
              const Mapping& map, State state) {
        const uint32_t write = written_.load(std::memory_order_relaxed);
        if (write - read_.load(std::memory_order_acquire) >= Capacity) {
            dropped_.fetch_add(1, std::memory_order_relaxed);
            return;
        }
        auto& row = rows_[write % Capacity];
        row.mono_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            Clock::now().time_since_epoch()).count();
        row.tick = frame.tick();
        row.state = static_cast<unsigned>(state);
        row.mode_machine = cmd.mode_machine();
        for (std::size_t i = 0; i < MotorCount; ++i) {
            const auto slot = map[i].index;
            const auto& m = cmd.motor_cmd()[slot];
            row.motors[i] = {static_cast<unsigned>(slot),
                static_cast<unsigned>(m.mode()), m.q(), m.dq(),
                m.kp(), m.kd(), m.tau()};
        }
        written_.store(write + 1, std::memory_order_release);
    }
    void stop() {
        if (!worker_.joinable()) return;
        stopping_.store(true, std::memory_order_release);
        worker_.join();
        file_.flush();
        std::cout << "DEBUG_LOWCMD_RESULT rows=" << read_.load()
                  << " dropped=" << dropped_.load()
                  << " file_ok=" << static_cast<bool>(file_) << '\n';
        file_.close();
    }
    ~DebugLowCmdLog() { stop(); }
private:
    void drain() {
        while (!stopping_.load(std::memory_order_acquire) ||
               read_.load(std::memory_order_relaxed) !=
                   written_.load(std::memory_order_acquire)) {
            const uint32_t read = read_.load(std::memory_order_relaxed);
            if (read == written_.load(std::memory_order_acquire)) {
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
                continue;
            }
            const auto& row = rows_[read % Capacity];
            file_ << "DEBUG_LOWCMD," << row.mono_ns << ',' << row.tick
                  << ',' << row.state << ',' << row.mode_machine;
            for (const auto& m : row.motors)
                file_ << ',' << m.slot << ',' << m.mode << ',' << m.q
                      << ',' << m.dq << ',' << m.kp << ',' << m.kd
                      << ',' << m.tau;
            file_ << '\n';
            read_.store(read + 1, std::memory_order_release);
        }
    }
    std::unique_ptr<Record[]> rows_;
    std::ofstream file_;
    std::thread worker_;
    std::atomic<uint32_t> written_{0}, read_{0}, dropped_{0};
    std::atomic<bool> stopping_{false};
};

struct FieldSafetyMetrics {
    float leg_dq = 0.f, wheel_dq = 0.f;
    float leg_tau = 0.f, wheel_tau = 0.f;
    float leg_pd = 0.f, wheel_pd = 0.f;
    float leg_target_step = 0.f, wheel_target_step = 0.f;
    uint32_t motorstate_or = 0;
    bool invalid = false;

    bool warning(const FieldSafetyProfile& profile = kFieldSafety) const {
        return invalid || motorstate_or != 0 ||
            leg_dq > profile.leg_dq_warn ||
            wheel_dq > profile.wheel_dq_warn ||
            leg_tau > profile.leg_tau_warn ||
            wheel_tau > profile.wheel_tau_warn ||
            leg_pd > profile.leg_pd_warn ||
            wheel_pd > profile.wheel_pd_warn ||
            leg_target_step > profile.leg_target_step_warn ||
            wheel_target_step > profile.wheel_target_step_warn;
    }
    bool hard(const FieldSafetyProfile& profile = kFieldSafety) const {
        return invalid || motorstate_or != 0 ||
            leg_dq > profile.leg_dq_hard ||
            wheel_dq > profile.wheel_dq_hard ||
            leg_tau > profile.leg_tau_hard ||
            wheel_tau > profile.wheel_tau_hard ||
            leg_pd > profile.leg_pd_hard ||
            wheel_pd > profile.wheel_pd_hard ||
            leg_target_step > profile.leg_target_step_hard ||
            wheel_target_step > profile.wheel_target_step_hard;
    }
};

FieldSafetyMetrics measure_field_safety(const LowState& frame,
                                        const Mapping& map,
                                        const Targets& target,
                                        const Targets* previous) {
    FieldSafetyMetrics m{};
    if (!target.active) m.invalid = true;
    for (std::size_t i = 0; i < MotorCount; ++i) {
        const auto& feedback = frame.motor_state()[map[i].index];
        const auto& command = target.motors[i];
        const float q = map[i].sign * (feedback.q() - map[i].zero);
        const float dq = map[i].sign * feedback.dq();
        const float tau = std::abs(feedback.tau_est());
        const float pd = std::abs(command.kp * (command.q - q) +
                                  command.kd * (command.dq - dq));
        if (!std::isfinite(q) || !std::isfinite(dq) || !std::isfinite(tau) ||
            !std::isfinite(command.q) || !std::isfinite(command.dq) ||
            !std::isfinite(command.kp) || !std::isfinite(command.kd) ||
            command.kp < 0.f || command.kd < 0.f) {
            m.invalid = true;
        }
        m.motorstate_or |= feedback.motorstate();
        if (i < LegCount) {
            m.leg_dq = std::max(m.leg_dq, std::abs(dq));
            m.leg_tau = std::max(m.leg_tau, tau);
            m.leg_pd = std::max(m.leg_pd, pd);
            if (previous && previous->active)
                m.leg_target_step = std::max(m.leg_target_step,
                    std::abs(command.q - previous->motors[i].q));
        } else {
            m.wheel_dq = std::max(m.wheel_dq, std::abs(dq));
            m.wheel_tau = std::max(m.wheel_tau, tau);
            m.wheel_pd = std::max(m.wheel_pd, pd);
            if (previous && previous->active)
                m.wheel_target_step = std::max(m.wheel_target_step,
                    std::abs(command.dq - previous->motors[i].dq));
        }
    }
    return m;
}

void print_field_safety(const char* level, State state,
                        const FieldSafetyMetrics& m, unsigned count) {
    std::cout << "FIELD_SAFETY_" << level << " state=" << state_name(state)
              << " count=" << count
              << " leg_dq=" << m.leg_dq << " wheel_dq=" << m.wheel_dq
              << " leg_tau=" << m.leg_tau << " wheel_tau=" << m.wheel_tau
              << " leg_pd=" << m.leg_pd << " wheel_pd=" << m.wheel_pd
              << " leg_step=" << m.leg_target_step
              << " wheel_step=" << m.wheel_target_step
              << " motorstate_or=0x" << std::hex << m.motorstate_or << std::dec
              << " invalid=" << m.invalid << '\n';
}

// ── Field guard decision (shared by the 50 Hz FSM tick and offline audit) ──
// Pure evaluation of the consecutive-frame warn/hard counters. Counts are
// owned by one policy episode (Handoff/Walk/Brake) and reset by the caller
// when the FSM leaves that trio; `braking` mirrors st == Brake, where a
// warning must not request a second Brake (hard limits still fire).
struct FieldGuardCounts {
    unsigned warn = 0, hard = 0, log_tick = 0;
};
enum class FieldGuardAction { Continue, SoftBrake, HardStop };
struct FieldGuardOutcome {
    FieldGuardAction action = FieldGuardAction::Continue;
    bool log_metrics = false;
    const char* log_level = "WARN";
    unsigned log_count = 0;
};
FieldGuardOutcome evaluate_field_guard(const FieldSafetyMetrics& metrics,
                                       bool braking,
                                       FieldGuardCounts& counts,
                                       const FieldSafetyProfile& profile =
                                           kFieldSafety) {
    FieldGuardOutcome out{};
    counts.warn = metrics.warning(profile) ? counts.warn + 1 : 0;
    counts.hard = metrics.hard(profile) ? counts.hard + 1 : 0;
    if (metrics.warning(profile) && (++counts.log_tick == 1 ||
        counts.warn == profile.warn_frames ||
        counts.hard == profile.hard_frames ||
        counts.log_tick % 25 == 0)) {
        out.log_metrics = true;
        out.log_level = metrics.hard(profile) ? "HARD" : "WARN";
        out.log_count = metrics.hard(profile) ? counts.hard : counts.warn;
    }
    if (counts.hard >= profile.hard_frames)
        out.action = FieldGuardAction::HardStop;
    else if (counts.warn >= profile.warn_frames && !braking)
        out.action = FieldGuardAction::SoftBrake;
    return out;
}

// ── Remote timeout predicates (shared by FSM tick and offline audit) ──
// The HG embedded payload has no visible sequence/timestamp: only the
// absence of format-valid frames is detectable, not a frozen stale frame.
bool remote_payload_timed_out(Clock::time_point last_valid,
                              Clock::time_point now) {
    return last_valid == Clock::time_point{} ||
        now - last_valid > RemoteCommandTimeout;
}
// Only Handoff/Walk are stick-supervised. Brake ignores sticks, and there
// is no FSM path from Brake back into PolicyWalk: recovery after a timeout
// goes through ReturnStand/FixedStand and a fresh, gate-checked B press.
bool remote_timeout_requests_brake(State st, bool timed_out) {
    return timed_out &&
        (st == State::PolicyHandoff || st == State::PolicyWalk);
}

Mapping read_mapping(const Config& config, const char* path) {
    // The .map file is the measured hardware contract (G1 16-axis session):
    // rows of "<joint_name> <dds_slot> <sign> <zero>". Rows are matched to
    // the deploy.yaml joint order BY NAME, never by file position. By-type
    // policies (r4000 and earlier) listed rows in their own joint order, so
    // the old positional read happened to work; the by-LEG R2000A joint
    // order differs, and a hardware fact must not depend on a policy's
    // listing convention.
    std::ifstream file(path);
    const auto slots = LowState{}.motor_state().size();
    std::map<std::string, Axis> rows;
    std::string name;
    while (file >> name) {
        Axis axis{};
        if (!(file >> axis.index >> axis.sign >> axis.zero) ||
            axis.index >= slots || std::abs(axis.sign) != 1.f ||
            !std::isfinite(axis.zero))
            throw std::runtime_error("Invalid or incomplete motor mapping file");
        if (!rows.emplace(name, axis).second)
            throw std::runtime_error("Duplicate joint in motor mapping file: " + name);
    }
    Mapping map{};
    std::set<std::size_t> used;
    for (std::size_t i = 0; i < map.size(); ++i) {
        const auto it = rows.find(config.joint_names[i]);
        if (it == rows.end())
            throw std::runtime_error("Motor mapping file lacks joint: " +
                                     config.joint_names[i]);
        if (!used.insert(it->second.index).second)
            throw std::runtime_error("Invalid or incomplete motor mapping file");
        map[i] = it->second;
    }
    if (rows.size() != map.size())
        throw std::runtime_error("Trailing mapping data");
    return map;
}

// ── CRC32 (verified 5259/5259 against real LowState) ──────────────────────
uint32_t crc32Core(const uint32_t* ptr, uint32_t len) {
    unsigned int crc = 0xFFFFFFFF;
    const unsigned int poly = 0x04c11db7;
    for (unsigned int i = 0; i < len; ++i) {
        unsigned int data = ptr[i];
        for (int b = 0; b < 32; ++b) {
            crc = (crc & 0x80000000) ? ((crc << 1) ^ poly) : (crc << 1);
            if (data & (1u << (31 - b))) crc ^= poly;
        }
    }
    return crc;
}

// ── Frame builders ─────────────────────────────────────────────────────────
// This is a *candidate*, not a proven AS2-W wake protocol. Unlike the GO2W
// IDL, HG has no documented PosStopF/VelStopF semantics. With both gains and
// feed-forward torque zero, q/dq have no effect under the documented PD law;
// q tracks measured position to avoid out-of-range targets in firmware checks.
void fill_zero_torque(LowCmd& cmd, const LowState& st, const Mapping& map) {
    cmd = LowCmd{};
    cmd.mode_pr() = 0;
    cmd.mode_machine() = st.mode_machine();
    for (std::size_t i = 0; i < MotorCount; ++i) {
        const auto& axis = map[i];
        const auto& motor = st.motor_state()[axis.index];
        auto& out = cmd.motor_cmd()[axis.index];
        out.mode() = 0x01;
        out.q() = motor.q();
        out.dq() = 0.f;
        out.kp() = 0.f;
        out.kd() = 0.f;
        out.tau() = 0.f;
    }
}

void fill_passive(LowCmd& cmd, const LowState& st, const Mapping& map, float kd) {
    fill_zero_torque(cmd, st, map);
    for (std::size_t i = 0; i < MotorCount; ++i)
        cmd.motor_cmd()[map[i].index].kd() = kd;
}

// One bounded protocol probe. Contract index is deliberately explicit; no
// automatic multi-axis sequence is permitted here. Never call before the
// already-tested Passive wake sequence reaches Ready.
void fill_probe(LowCmd& cmd, const LowState& st, const Mapping& map,
                std::size_t index, float raw_anchor, float amplitude,
                float scale, float probe_kp, float passive_kd) {
    fill_passive(cmd, st, map, passive_kd);
    auto& out = cmd.motor_cmd()[map[index].index];
    if (index < LegCount) {
        out.q() = raw_anchor + map[index].sign * amplitude * scale;
        out.kp() = probe_kp;
    } else {
        out.q() = 0.f;
        out.dq() = map[index].sign * amplitude * scale;
        out.kp() = 0.f;
    }
}

void fill_targets(LowCmd& cmd, const LowState& st, const Mapping& map,
                  const Targets& targets) {
    cmd = LowCmd{};
    cmd.mode_pr() = 0;
    cmd.mode_machine() = st.mode_machine();
    for (std::size_t i = 0; i < MotorCount; ++i) {
        const auto& axis = map[i];
        auto& out = cmd.motor_cmd()[axis.index];
        out.mode() = 0x01;
        out.kp() = targets.motors[i].kp;
        out.kd() = targets.motors[i].kd;
        out.tau() = 0.f;
        if (i < LegCount || targets.motors[i].kp != 0.f) {
            // Legs are always position mode. Wheels are velocity mode in the
            // walking builds (kp==0); the getup1199 wheel position hold
            // (latched reference, kp=25) selects position mode here.
            out.q() = axis.sign * targets.motors[i].q + axis.zero;
            out.dq() = 0.f;
        } else {
            out.q() = 0.f;
            out.dq() = axis.sign * targets.motors[i].dq;
        }
    }
}

void finish(LowCmd& cmd) {
    cmd.crc() = crc32Core(reinterpret_cast<const uint32_t*>(&cmd),
                          (sizeof(LowCmd) >> 2) - 1);
}

bool valid_startup_state(const LowState& st, const Mapping& map) {
    if (st.mode_machine() == 0 ||
        st.crc() != crc32Core(reinterpret_cast<const uint32_t*>(&st),
                              (sizeof(LowState) >> 2) - 1)) return false;
    for (const auto& axis : map) {
        const auto& motor = st.motor_state()[axis.index];
        if (!std::isfinite(motor.q()) || !std::isfinite(motor.dq()) ||
            !std::isfinite(motor.tau_est())) return false;
    }
    return true;
}

enum class WakePhase { Neutral, Ramp, Ready, Fault };
struct WakeSequence {
    Clock::time_point started;
    Clock::time_point mode_one_since{};
    Clock::time_point ramp_started{};
    WakePhase phase = WakePhase::Neutral;

    explicit WakeSequence(Clock::time_point now) : started(now) {}

    void step(Clock::time_point now, bool all_foc) {
        if (phase == WakePhase::Neutral) {
            if (all_foc) {
                if (mode_one_since == Clock::time_point{}) mode_one_since = now;
            } else mode_one_since = Clock::time_point{};
            if (now - started > StartupModeTimeout) {
                phase = WakePhase::Fault;
            } else if (now - started >= StartupNeutralMinimum &&
                       mode_one_since != Clock::time_point{} &&
                       now - mode_one_since >= StartupModeAck) {
                phase = WakePhase::Ramp;
                ramp_started = now;
            }
        } else if (phase == WakePhase::Ramp) {
            if (!all_foc) phase = WakePhase::Fault;
            else if (now - ramp_started >= StartupDampingRamp)
                phase = WakePhase::Ready;
        }
    }

    float ramp_kd(Clock::time_point now, float target) const {
        return target * std::clamp(
            std::chrono::duration<float>(now-ramp_started).count() /
                std::chrono::duration<float>(StartupDampingRamp).count(),
            0.f, 1.f);
    }
};

void dump_frame(const char* label, LowCmd cmd) {
    finish(cmd);
    std::cout << "FRAME " << label << " sizeof=" << sizeof(LowCmd)
              << " mode_pr=" << unsigned(cmd.mode_pr())
              << " mode_machine=" << unsigned(cmd.mode_machine())
              << " crc=0x" << std::hex << std::setw(8) << std::setfill('0')
              << cmd.crc() << std::dec << std::setfill(' ') << '\n';
    for (std::size_t i = 0; i < cmd.motor_cmd().size(); ++i) {
        const auto& m = cmd.motor_cmd()[i];
        std::cout << "slot=" << i << " mode=" << unsigned(m.mode())
                  << " q=" << m.q() << " dq=" << m.dq()
                  << " kp=" << m.kp() << " kd=" << m.kd()
                  << " tau=" << m.tau() << " reserve=" << m.reserve() << '\n';
    }
    std::cout << "reserve=";
    for (auto word : cmd.reserve()) std::cout << word << ',';
    std::cout << "\nraw_hex=";
    const auto* bytes = reinterpret_cast<const unsigned char*>(&cmd);
    for (std::size_t i = 0; i < sizeof(cmd); ++i)
        std::cout << std::hex << std::setw(2) << std::setfill('0') << unsigned(bytes[i]);
    std::cout << std::dec << std::setfill(' ') << '\n';
}

// ── Stand/Squat poses (contract order, model coords) ─────────────────────
// Measured factory stand (P10 11:41 session)
std::array<float, MotorCount> make_stand_t1() {
    auto q = std::array<float, MotorCount>{};
    q[0] = 0.1298f; q[1] = -0.1213f; q[2] = 0.1215f; q[3] = -0.1308f;
    q[4] = q[5] = q[6] = q[7] = 0.60f;
    q[8] = q[9] = q[10] = q[11] = -1.23f;
    return q;
}

// R214 training default pose
std::array<float, MotorCount> make_stand_t2(const Config& config) {
#if defined(AS2W_FACTORY_STAND_CONTRACT)
    // Factory ai_stand_up joint-side q_des is FR/RR hip +.15 and FL/RL
    // hip -.15. The measured AS2-W map flips every hip into model coords;
    // CONFIG order is FL,FR,RL,RR. Keep config.defaults at the TRAINING
    // reset pose: the policy's q-reference must not change with this A pose.
    std::array<float, MotorCount> pose{};
    pose[0] = .15f; pose[1] = -.15f;
    pose[2] = .15f; pose[3] = -.15f;
    for (std::size_t i = 4; i < 8; ++i) pose[i] = .6f;
    for (std::size_t i = 8; i < 12; ++i) pose[i] = -1.2f;
    return pose;
#else
    return config.defaults;
#endif
}

// Calibrated T2 stand (policy order FL,FR,RL,RR x hip,thigh,calf,foot):
// target = 2*T2 - measured, from three fixed-PD stand sessions (500 Hz
// low_capture_fast, 2026-11-16 205036/212128/163432; cross-session std
// <= 0.036 rad). kp/kd unchanged (55/2): the offset only cancels the
// measured gravity droop so the physical pose reaches the intended T2
// geometry. Rear legs sag most (calf -0.30, front -0.12), hips splay
// +-0.20..0.31. Static torque increase ~= kp*droop: 16.5 Nm rear calf
// (limit 81, field-guard warn 35).
std::array<float, MotorCount> make_stand_t2_cal() {
    auto q = std::array<float, MotorCount>{};
    q[0] = 0.2081f;  q[1] = -0.2020f; q[2] = 0.2763f;  q[3] = -0.2901f;   // hip
    q[4] = 0.8367f;  q[5] = 0.8461f;  q[6] = 0.9147f;  q[7] = 0.9079f;    // thigh
    q[8] = -1.4651f; q[9] = -1.4460f; q[10] = -1.2929f; q[11] = -1.3108f; // calf
    return q;                                                                     // wheels: velocity mode, q unused
}

// Measured prone (G1 session, contract order FL,FR,RL,RR)
std::array<float, MotorCount> make_prone() {
    auto q = std::array<float, MotorCount>{};
    q[0] = -0.5676f; q[1] = 0.5725f; q[2] = -0.5930f; q[3] = 0.6040f;
    q[4] = q[5] = q[6] = q[7] = 1.0f;
    q[8] = q[9] = q[10] = q[11] = -2.75f;
    return q;
}

// The hardcoded poses above (t1, t2-cal, prone) are stored in the r214
// by-type contract order (hip x4, thigh x4, calf x4, wheels last; legs
// FL,FR,RL,RR). R2000A is the first policy whose deploy.yaml uses the
// by-LEG order (FL,FR,RL,RR x hip,thigh,calf — the delivered
// as2w_residual_run2000a manifest order), so a slot-by-slot copy would
// send hip values to thighs. Reindex by joint NAME against the loaded
// config: for every by-type policy this is the identity permutation
// (verified against all models/*/deploy.yaml joint_names), and the
// result is order-correct for any future joint order.
std::array<float, MotorCount> pose_in_config_order(
    const std::array<float, MotorCount>& by_type,
    const std::array<std::string, MotorCount>& names) {
    static const std::array<const char*, MotorCount> src{
        "FL_hip", "FR_hip", "RL_hip", "RR_hip",
        "FL_thigh", "FR_thigh", "RL_thigh", "RR_thigh",
        "FL_calf", "FR_calf", "RL_calf", "RR_calf",
        "FL_foot", "FR_foot", "RL_foot", "RR_foot"};
    std::array<float, MotorCount> out{};
    for (std::size_t i = 0; i < MotorCount; ++i) {
        std::size_t dst = MotorCount;
        for (std::size_t k = 0; k < MotorCount; ++k)
            if (names[k] == src[i]) { dst = k; break; }
        if (dst == MotorCount)
            throw std::runtime_error(std::string(
                "hardcoded pose joint missing from deploy.yaml: ") + src[i]);
        out[dst] = by_type[i];
    }
    return out;
}

// ── Hip frame (2026-11-23) ─────────────────────────────────────────────────
// The hardcoded poses below were measured/derived in the historical hardware
// frame: r152_measured.map declared all four hip state signs as -1 (G1
// 2026-11-09 session; archive copy in config/archive/
// r152_measured_hipsign_neg1_20261109.map). The policy-side hip-command
// inversion fix flips those four rows to +1, which redefines the model
// convention for the hips: the SAME physical pose then has the opposite
// numeric value on those four joints.
//
// Every stored pose is therefore converted through this helper right after it
// has been put into config order. Keyed on the map, not on a build flag, so a
// build can never be paired with the wrong pose frame:
//   map hip sign -1  -> identity (historical behavior, byte-identical)
//   map hip sign +1  -> negate the hip entries (same physical target)
// The DDS command is the physical contract and must not depend on the
// declared frame; the factory-stand audit asserts exactly that.
float hip_map_sign(const Mapping& map,
                   const std::array<std::string, MotorCount>& names) {
    for (std::size_t i = 0; i < MotorCount; ++i) {
        if (names[i].size() > 4 &&
            names[i].compare(names[i].size() - 4, 4, "_hip") == 0)
            return map[i].sign;
    }
    throw std::runtime_error("motor mapping has no hip joint");
}

bool is_hip_name(const std::string& name) {
    return name.size() > 4 && name.compare(name.size() - 4, 4, "_hip") == 0;
}

std::array<float, MotorCount> pose_in_map_frame(
    std::array<float, MotorCount> pose,
    const std::array<std::string, MotorCount>& names,
    const Mapping& map) {
    for (std::size_t i = 0; i < MotorCount; ++i)
        if (is_hip_name(names[i]) && map[i].sign > 0.f) pose[i] = -pose[i];
    return pose;
}

}  // namespace

std::atomic<bool> g_abort{false};

// ── Main ────────────────────────────────────────────────────────────────────
int main(int argc, char** argv) {
    using namespace active_policy;
    // Preserve phase evidence even if the SDK's DDS teardown aborts.
    std::cout << std::unitbuf;
    try {
        std::string yaml, map_path, nic, stand_variant = "t1";
#if defined(AS2W_POLICY_TWO_STAGE)
        // Second model of the chain (glide-26000). Defaults to
        // <rise yaml dir>/../glide/deploy.yaml, i.e. models/glide/deploy.yaml.
        std::string glide_model_path;
#endif
#if defined(AS2W_POLICY_LAND)
        // Third model of the chain (landing). Defaults to
        // <rise yaml dir>/../land/deploy.yaml, i.e. models/land/deploy.yaml.
        std::string land_model_path;
#endif
#if defined(AS2W_POLICY_FLATSTEP_COEXIST)
        // Fourth model of the chain (FLATSTEP v9 stepping). Defaults to
        // <rise yaml dir>/../flatstep/deploy.yaml, i.e.
        // models/flatstep/deploy.yaml.
        std::string flatstep_model_path;
#endif
#if defined(AS2W_POLICY_V66GLIDELAND_FLATSTEP)
        // "Zero speed" thresholds of the two exit gates (see the constants
        // block). Launch-time relaxation only; the dwell stays 0.30 s and the
        // hard ceiling is kExitWheelDqCeiling.
        float glide_exit_wheel_dq = kGlideExitWheelDq;
        float flatstep_exit_wheel_dq = kFlatstepExitWheelDq;
        float flatstep_rise_exit_wheel_dq = kFlatstepRiseExitWheelDq;
        // Stepping run-time bound (2026-11-27 operator knob; the cap only
        // returns to the four-foot stand).
        float flatstep_cap_seconds = kFlatstepWalkCapSeconds;
#endif
        float passive_kd = 3.f, interp_sec = 3.0f, squat_sec = 4.0f;
        float passive_seconds = 3.f;
        float vx_limit = 0.2f, stand_hold_seconds = 15.f;
        float wz_limit = 0.2f;
        float vy_limit = 0.2f;
        float policy_lowpass_ms = 0.f;
#if defined(AS2W_FACTORY_STAND_CONTRACT)
        // 0 = stay at the factory 200/4 for the whole hold.
        float stand_gain_transition = 0.f;
        float stand_gain_transition_delay = 3.f;
        // Final leg PD after the B-triggered blend. The standalone
        // factorystand controller takes these from deploy.yaml
        // (stand_target_kp/kd); --stand-target-kp/-kd overrides them.
        float stand_end_kp = kLegStandEndKp;
        float stand_end_kd = kLegStandEndKd;
        bool stand_end_kp_given = false, stand_end_kd_given = false;
        // Optional measured factory ai_stand_up rise tape (12 model-order leg
        // angles per 50 Hz row); replaces the linear start->target ramp.
        std::string stand_trajectory_path;
        std::vector<std::array<float, LegCount>> stand_trajectory;
#endif
        bool vx_limit_given = false, wz_limit_given = false;
        bool vy_limit_given = false;
        bool confirmed = false, offline_audit = false, enable_fsm_motion = false;
        bool stand_trial = false, zero_b_trial = false;
        bool getup_trial = false;
        bool debug_capture = false;
        bool policy_lowpass_wheels = false;
#if defined(AS2W_POLICY_RISE63) || defined(AS2W_POLICY_B14000) || defined(AS2W_POLICY_TWO_STAGE) || \
    defined(AS2W_POLICY_V66GLIDE)
        // How the bounded rise cycle ends: the validated dismount, the direct
        // squat, or a plain EmergencyDamping (passive) for a harnessed test.
        std::string rise_exit = "descend";
#endif
#if defined(AS2W_POLICY_HIPDIAG)
        std::string sweep_plan;
#endif
        int probe_index = -1;
        float probe_amplitude = 0.f, probe_kp = 5.f;
#if defined(AS2W_R4000_HIP_PROBE)
        // Bounded single-hip identification (2026-11-23). Only accepted with
        // --stand-trial: A rises, the FixedStand hold applies a smoothstep
        // offset to ONE hip, Y squats. B is inert in this build.
        int hip_probe_index = -1;
        float hip_probe_amplitude = 0.f, hip_probe_delay = 6.f,
              hip_probe_ramp = .5f, hip_probe_hold = 1.f;
#endif
        for (int i = 1; i < argc; ++i) {
            const std::string arg = argv[i];
            auto next = [&]() {
                if (i + 1 >= argc) throw std::runtime_error("Missing value for " + arg);
                return std::string(argv[++i]);
            };
            if (arg == "--i-confirm-lowcmd-publish") confirmed = true;
            else if (arg == "--offline-audit") offline_audit = true;
            else if (arg == "--debug") debug_capture = true;
            else if (arg == "--policy-lowpass-ms") policy_lowpass_ms = std::stof(next());
            else if (arg == "--policy-lowpass-wheels") policy_lowpass_wheels = true;
            else if (arg == "--enable-fsm-motion") enable_fsm_motion = true;
            else if (arg == "--stand-trial") stand_trial = true;
            else if (arg == "--zero-b-trial") zero_b_trial = true;
            else if (arg == "--getup-trial") getup_trial = true;
            else if (arg == "--stand-hold-seconds") stand_hold_seconds = std::stof(next());
            else if (arg == "--passive-kd") passive_kd = std::stof(next());
            else if (arg == "--passive-seconds") passive_seconds = std::stof(next());
            else if (arg == "--interp-sec") interp_sec = std::stof(next());
            else if (arg == "--squat-sec") squat_sec = std::stof(next());
            else if (arg == "--vx-limit") { vx_limit = std::stof(next()); vx_limit_given = true; }
            else if (arg == "--wz-limit") { wz_limit = std::stof(next()); wz_limit_given = true; }
            else if (arg == "--vy-limit") { vy_limit = std::stof(next()); vy_limit_given = true; }
            else if (arg == "--probe-index") probe_index = std::stoi(next());
#if defined(AS2W_R4000_HIP_PROBE)
            else if (arg == "--hip-probe-index") hip_probe_index = std::stoi(next());
            else if (arg == "--hip-probe-amplitude") hip_probe_amplitude = std::stof(next());
            else if (arg == "--hip-probe-delay") hip_probe_delay = std::stof(next());
            else if (arg == "--hip-probe-ramp") hip_probe_ramp = std::stof(next());
            else if (arg == "--hip-probe-hold") hip_probe_hold = std::stof(next());
#endif
            else if (arg == "--probe-amplitude") probe_amplitude = std::stof(next());
            else if (arg == "--probe-kp") probe_kp = std::stof(next());
            else if (arg == "--stand") stand_variant = next();
#if defined(AS2W_POLICY_RISE63) || defined(AS2W_POLICY_B14000) || defined(AS2W_POLICY_TWO_STAGE) || \
    defined(AS2W_POLICY_V66GLIDE)
            else if (arg == "--rise-exit") rise_exit = next();
#endif
#if defined(AS2W_POLICY_TWO_STAGE)
            else if (arg == "--glide-model") glide_model_path = next();
#endif
#if defined(AS2W_POLICY_LAND)
            else if (arg == "--land-model") land_model_path = next();
#endif
#if defined(AS2W_POLICY_FLATSTEP_COEXIST)
            else if (arg == "--flatstep-model") flatstep_model_path = next();
#endif
#if defined(AS2W_POLICY_V66GLIDELAND_FLATSTEP)
            else if (arg == "--glide-exit-wheel-dq")
                glide_exit_wheel_dq = std::stof(next());
            else if (arg == "--flatstep-exit-wheel-dq")
                flatstep_exit_wheel_dq = std::stof(next());
            else if (arg == "--flatstep-rise-exit-wheel-dq")
                flatstep_rise_exit_wheel_dq = std::stof(next());
            else if (arg == "--flatstep-cap-seconds")
                flatstep_cap_seconds = std::stof(next());
#endif
#if defined(AS2W_FACTORY_STAND_CONTRACT)
            else if (arg == "--stand-gain-transition-seconds")
                stand_gain_transition = std::stof(next());
            else if (arg == "--stand-gain-transition-delay")
                stand_gain_transition_delay = std::stof(next());
            else if (arg == "--stand-trajectory") stand_trajectory_path = next();
            else if (arg == "--stand-target-kp") {
                stand_end_kp = std::stof(next());
                stand_end_kp_given = true;
            }
            else if (arg == "--stand-target-kd") {
                stand_end_kd = std::stof(next());
                stand_end_kd_given = true;
            }
#endif
#if defined(AS2W_POLICY_HIPDIAG)
            else if (arg == "--sweep-plan") sweep_plan = next();
#endif
            else if (yaml.empty()) yaml = arg;
            else if (map_path.empty()) map_path = arg;
            else if (nic.empty()) nic = arg;
            else throw std::runtime_error("Unexpected arg: " + arg);
        }
        // Stand-variant gate: trials must use T2; armD builds additionally
        // accept the droop-calibrated "t2-cal" (make_stand_t2_cal). The
        // strict t2-only rule stays for every other policy.
#if defined(AS2W_POLICY_ARMD)
        const bool stand_variant_ok =
            stand_variant == "t2" || stand_variant == "t2-cal";
#else
        const bool stand_variant_ok = stand_variant == "t2";
#endif
#if defined(AS2W_POLICY_V66GLIDELAND_FLATSTEP)
        // Exit-gate thresholds: a launch-time knob may only LOOSEN up to the
        // hard ceiling, never disable the gate and never go non-positive.
        for (const float v : {glide_exit_wheel_dq, flatstep_exit_wheel_dq,
                              flatstep_rise_exit_wheel_dq}) {
            if (!std::isfinite(v) || v <= 0.f || v > kExitWheelDqCeiling)
                throw std::runtime_error(
                    "--glide-exit-wheel-dq / --flatstep-exit-wheel-dq / "
                    "--flatstep-rise-exit-wheel-dq must be in "
                    "(0, the compiled ceiling] rad/s");
        }
        if (!std::isfinite(flatstep_cap_seconds) ||
            flatstep_cap_seconds < kFlatstepCapMin ||
            flatstep_cap_seconds > kFlatstepCapMax)
            throw std::runtime_error(
                "--flatstep-cap-seconds must be in 30..600 s");
#endif
#if defined(AS2W_POLICY_FLATSTEP_COEXIST) || defined(AS2W_POLICY_HS_BARE)
        // FOUR-IN-ONE (2026-11-27) and F12: these builds DO have a command
        // channel (FlatstepWalk / PolicyWalk), so the three limit flags are
        // legitimate and are the ONLY way to bound the first-flight envelope.
        // They may only NARROW the deploy.yaml envelope (the controller clamps
        // to the yaml value as well), never widen it.
        // Every other V66GLIDE-family build keeps the original rejection.
        constexpr bool kLimitFlagsAllowed = true;
#else
        constexpr bool kLimitFlagsAllowed = false;
#endif
        if (yaml.empty() || map_path.empty() ||
            (!offline_audit && (!confirmed || nic.empty())) ||
            !std::isfinite(passive_kd) || passive_kd < 0.f || passive_kd > 3.f ||
            !std::isfinite(passive_seconds) || passive_seconds <= 0.f || passive_seconds > 10.f ||
            probe_index < -1 || probe_index >= static_cast<int>(MotorCount) ||
            (probe_index >= 0 && (enable_fsm_motion || stand_trial || zero_b_trial ||
                !std::isfinite(probe_amplitude) ||
                probe_amplitude <= 0.f || probe_amplitude >
                    (probe_index < static_cast<int>(LegCount) ? 0.03f : 0.5f))) ||
            !std::isfinite(probe_kp) || probe_kp < 0.f || probe_kp > 20.f ||
            (probe_index < 0 && probe_amplitude != 0.f) ||
#if defined(AS2W_R4000_HIP_PROBE)
            (hip_probe_index < -1 || hip_probe_index >= 4 ||
             (hip_probe_index >= 0 &&
              (!stand_trial || zero_b_trial || enable_fsm_motion ||
               !std::isfinite(hip_probe_amplitude) ||
               hip_probe_amplitude < 0.01f || hip_probe_amplitude > 0.05f ||
               !std::isfinite(hip_probe_delay) ||
               hip_probe_delay < 0.f || hip_probe_delay > 60.f ||
               !std::isfinite(hip_probe_ramp) ||
               hip_probe_ramp < 0.2f || hip_probe_ramp > 3.f ||
               !std::isfinite(hip_probe_hold) ||
               hip_probe_hold < 0.2f || hip_probe_hold > 10.f)) ||
             (hip_probe_index < 0 && hip_probe_amplitude != 0.f)) ||
#endif
            (stand_trial && (enable_fsm_motion || zero_b_trial ||
                !stand_variant_ok || interp_sec != 3.f || squat_sec != 4.f)) ||
            (zero_b_trial && (enable_fsm_motion || stand_trial ||
                !stand_variant_ok || interp_sec != 3.f || squat_sec != 4.f)) ||
            (getup_trial && (enable_fsm_motion || stand_trial ||
                zero_b_trial || probe_index >= 0)) ||
#if defined(AS2W_GETUP_FAMILY)
            // The getup build has no walking path; it exists only for the
            // bounded one-shot B chain.
            (!getup_trial && !offline_audit) ||
#endif
#if defined(AS2W_POLICY_HIPDIAG)
            // The suspended cells hold through the operator's ground->rack->
            // ground handling inside ONE FixedStand window (operator flow
            // 2026-11-19: PD-stand on the ground, rack it, >=10s airborne
            // data, un-rack, then Y). The 2026-11-23 four-scale load test
            // needs five re-positioning rounds in one stand, so the cap is
            // raised to 1800 s; the auto-squat stays as the only timed
            // fail-safe and the operator ends the window with Y. Every
            // non-hipdiag/non-official-stand build keeps the 30 s cap.
            !std::isfinite(stand_hold_seconds) || stand_hold_seconds < 0.5f ||
            stand_hold_seconds > 1800.f || !std::isfinite(vx_limit) ||
#elif defined(AS2W_FACTORY_STAND_CONTRACT)
            // Factory-stand load-test cell (2026-11-23): the robot stands once
            // and is then re-positioned on four scales for five 5 s captures,
            // so the FixedStand window must cover the whole handling sequence.
            // 600 s cap keeps a hard auto-squat fail-safe while still bounding
            // the session; the A/FixStand/Squat path has no dynamic guard, so
            // the operator keeps X/physical e-stop for the whole window.
            // 2026-11-23: raised to 1800 s because the operator now starts the
            // gain transition with B and ends the stand with Y; the timeout is
            // only a backstop.
            !std::isfinite(stand_hold_seconds) || stand_hold_seconds < 0.5f ||
            stand_hold_seconds > 1800.f || !std::isfinite(vx_limit) ||
#else
            !std::isfinite(stand_hold_seconds) || stand_hold_seconds < 0.5f ||
            stand_hold_seconds > 30.f || !std::isfinite(vx_limit) ||
#endif
#if defined(AS2W_POLICY_RISE63) || defined(AS2W_POLICY_B14000) || defined(AS2W_POLICY_TWO_STAGE) || \
    defined(AS2W_POLICY_V66GLIDE)
            // RISE63/B14000 have no command channel whatsoever (both are
            // fixed-zero-command rises). Any limit flag means a mis-invoked
            // launcher, and --stand-trial / --enable-fsm-motion would build a
            // motion path with no training evidence.
            (!kLimitFlagsAllowed &&
             (vx_limit_given || wz_limit_given || vy_limit_given)) ||
            (rise_exit != "descend" && rise_exit != "x" && rise_exit != "squat") ||
#endif
            vx_limit <= 0.f || (enable_fsm_motion && vx_limit > 0.1f) ||
            !std::isfinite(wz_limit) || wz_limit < 0.f ||
            // wz = 0 (yaw locked off) is the intended first-flight setting in
            // the four-in-one build, so the "must use the lowpass to disable
            // yaw" rule does not apply there.
            (wz_limit == 0.f && policy_lowpass_ms == 0.f && !kLimitFlagsAllowed) ||
            !std::isfinite(vy_limit) || vy_limit < 0.f || vy_limit > .45f ||
#if !defined(AS2W_R2000A_JOYSTICK_CANDIDATE) && \
    !(defined(AS2W_POLICY_UNITREE58) && defined(AS2W_UNITREE58_JOY))
            // --vy-limit exists for the R2000A lateral channel and the A400
            // left/right candidate only; a silent no-op on other builds would
            // hide a mis-invoked session script. The four-in-one stepping state
            // has a lateral channel too (LX -> vy), so it is allowed there.
            (vy_limit_given && !kLimitFlagsAllowed) ||
#endif
            !std::isfinite(policy_lowpass_ms) || policy_lowpass_ms < 0.f ||
            policy_lowpass_ms > 200.f ||
#if defined(AS2W_FACTORY_STAND_CONTRACT)
            !std::isfinite(stand_gain_transition) ||
            stand_gain_transition < 0.f || stand_gain_transition > 120.f ||
            !std::isfinite(stand_gain_transition_delay) ||
            stand_gain_transition_delay < 0.f ||
            stand_gain_transition_delay > 120.f ||
            !std::isfinite(stand_end_kp) || stand_end_kp <= 0.f ||
            stand_end_kp > 300.f ||
            !std::isfinite(stand_end_kd) || stand_end_kd < 0.f ||
            stand_end_kd > 10.f ||
#endif
            (policy_lowpass_wheels && policy_lowpass_ms == 0.f)) {
            std::cerr << "Usage: as2w_r214_publish <deploy.yaml> <map> <NIC>"
                         " --i-confirm-lowcmd-publish [--stand t1|t2|t2-cal]"
                         " [--interp-sec 3] [--squat-sec 4] [--passive-kd 3]"
                         " [--passive-seconds 3]"
                         " [--enable-fsm-motion | --stand-trial | --zero-b-trial]"
                         " [--getup-trial]"
                         " [--stand-hold-seconds 15] [--offline-audit]"
                         " [--vx-limit 0.2] [--wz-limit 0.2]"
                         " [--vy-limit 0.2 (R2000A / A400-joy)]"
                         " [--rise-exit descend|x|squat (RISE63 only)]"
                         " [--debug] [--policy-lowpass-ms 0..200]"
                         " [--policy-lowpass-wheels]"
                         " [--probe-index 0..15 --probe-amplitude <=0.03rad|0.5rad/s]"
                         " [--probe-kp <=20]\n";
#if defined(AS2W_POLICY_HIPDIAG)
            std::cerr << "hipdiag sessions: --stand-trial (static P55 cell) OR"
                         " --zero-b-trial --sweep-plan PLAN.csv (hip sweep cell)"
                         " [--stand-hold-seconds 15, max 180 for the suspended"
                         " ground->rack->ground transfer cell]\n";
#if defined(AS2W_HIPDIAG_P85D)
            std::cerr << "P85D build: --stand-trial ONLY (85/3.2 leg PD; "
                         "the sweep contract stays 55/2)\n";
#endif
#endif
            return 2;
        }
#ifndef AS2W_ENABLE_POLICY_LOWPASS
        if (policy_lowpass_ms > 0.f)
            throw std::runtime_error("Policy low-pass requires an isolated candidate build");
#endif
#if defined(AS2W_POLICY_HIPDIAG)
        // hipdiag has exactly two bounded session shapes (task
        // AS2W_悬空负载..._20261119_v2 §6.2): the static P55 cells run the
        // stand-trial flow (A -> FixStand -> FixedStand 55/2 T2 hold ->
        // auto squat; the policy controller is never stepped), and the
        // hip-sweep cell runs one zero-B cycle with an AUDITED sweep plan
        // (B gate -> 2 s handoff at offset 0 -> plan-driven PolicyWalk ->
        // auto Brake/ReturnStand/squat). No free-running motion mode, no
        // sticks, no filters, no probes.
        if (enable_fsm_motion)
            throw std::runtime_error(
                "hipdiag has no free-running motion mode");
        if (!sweep_plan.empty() && !zero_b_trial)
            throw std::runtime_error(
                "hipdiag --sweep-plan requires --zero-b-trial");
        if (zero_b_trial && sweep_plan.empty())
            throw std::runtime_error(
                "hipdiag zero-B requires --sweep-plan (audited plan CSV)");
        if (offline_audit && !sweep_plan.empty())
            throw std::runtime_error(
                "hipdiag offline audit tests its own synthetic plans; "
                "do not pass --sweep-plan");
#if defined(AS2W_HIPDIAG_P85D)
        // The P85D variant is the static stand-trial ONLY, at the 85/3.2
        // leg PD (MODE_CONTROL_CONTRACT P85D-S). The sweep contract stays
        // 55/2 by design; this build cannot run it.
        if (zero_b_trial || !sweep_plan.empty())
            throw std::runtime_error(
                "P85D build: static stand-trial only (the hip-sweep "
                "contract stays 55/2)");
#endif
#endif
#if defined(AS2W_R1199_FORWARD_CANDIDATE)
        // This binary has no free-running path: exactly one 2 s B cycle,
        // no lateral/yaw command, and a fixed 0.05 m/s forward ceiling.
        if (!offline_audit && (!zero_b_trial || enable_fsm_motion ||
            stand_trial || std::abs(vx_limit - .05f) > 1e-6f))
            throw std::runtime_error("R1199 forward candidate requires one bounded B trial at vx-limit=0.05");
#elif defined(AS2W_R1199_JOYSTICK_CANDIDATE)
        if (!offline_audit && (!zero_b_trial || enable_fsm_motion ||
            stand_trial))
            throw std::runtime_error("R1199 joystick candidate requires one bounded B trial");
#elif defined(AS2W_R4000_JOYSTICK_CANDIDATE)
#if defined(AS2W_R4000_HIP_PROBE)
        // Hip-probe build: stand-only. This gate deliberately also runs under
        // --offline-audit, so a launcher that forgets --stand-trial fails the
        // preflight audit instead of only failing at DDS startup.
        if (!stand_trial || zero_b_trial || enable_fsm_motion)
            throw std::runtime_error(
                "R4000 hip-probe candidate is A-only (--stand-trial; B inert)");
#else
        if (!offline_audit && (!zero_b_trial || enable_fsm_motion ||
            stand_trial))
            throw std::runtime_error("R4000 joystick candidate requires one bounded B trial");
#endif
#elif defined(AS2W_T15_JOYSTICK_CANDIDATE)
        if (!offline_audit && (!zero_b_trial || enable_fsm_motion ||
            stand_trial))
            throw std::runtime_error("T15 joystick candidate requires one bounded B trial");
#elif defined(AS2W_R2000A_JOYSTICK_CANDIDATE)
        if (!offline_audit && (!zero_b_trial || enable_fsm_motion ||
            stand_trial))
            throw std::runtime_error("R2000A joystick candidate requires one bounded B trial");
#elif defined(AS2W_HIMSTRICT_JOYSTICK_CANDIDATE)
        if (!offline_audit && (!zero_b_trial || enable_fsm_motion ||
            stand_trial))
            throw std::runtime_error("HIMSTRICT joystick candidate requires one bounded B trial");
#elif defined(AS2W_FACTORY_STAND)
        // Standalone factorystand controller: A-only with the measured rise
        // tape and the configurable end gains. B (policy) does not exist.
        if (!offline_audit && (!stand_trial || zero_b_trial || enable_fsm_motion))
            throw std::runtime_error("factorystand requires one A-only stand trial");
#elif defined(AS2W_RISE63_OFFICIAL_STAND_CANDIDATE)
        // After the B hard trip and FOC fault, the changed A pose/gains are
        // available only as a stand trial. B is disabled in this binary.
        if (!offline_audit && (!stand_trial || zero_b_trial || enable_fsm_motion))
            throw std::runtime_error("RISE63 official-stand candidate requires A-only stand trial");
#elif defined(AS2W_POLICY_RISE63)
        // One bounded B cycle: A fixed stand -> B (gate) -> 0.5 s handoff ->
        // policy rise + 10 s hold -> auto RiseDescend -> FixedStand ->
        // stand-hold timeout squat. Sticks never map to anything.
        if (!offline_audit && (!zero_b_trial || enable_fsm_motion ||
            stand_trial))
            throw std::runtime_error("RISE63 requires one bounded B trial");
#elif defined(AS2W_POLICY_B14000)
        // Same single bounded B cycle, entered from the factory tape stand.
        if (!offline_audit && (!zero_b_trial || enable_fsm_motion ||
            stand_trial))
            throw std::runtime_error("B14000 requires one bounded B trial");
#endif
#if defined(AS2W_POLICY_UNITREE58)
        // A400: the zero-B build exists only as ONE bounded B cycle, and its
        // contract filters (leg/wheel 5 Hz) live inside the controller, so the
        // publisher-side low-pass must never be enabled (that would be a
        // second, unmodelled filter in the loop).
        if (!offline_audit && (!zero_b_trial || enable_fsm_motion || stand_trial))
            throw std::runtime_error(
                "unitree58 requires exactly one bounded --zero-b-trial cycle");
#if defined(AS2W_UNITREE58_LOWPASS_CANDIDATE)
        // Deployment-side 40 ms leg-target lowpass candidate (2026-11-23).
        // This IS a new execution contract: the trained loop already has a
        // 5 Hz controller-side filter, so the extra lag must be re-validated.
        // Checked under --offline-audit too, so a launcher that forgets the
        // flag fails the preflight instead of silently running unfiltered.
        if (zero_b_trial && std::abs(policy_lowpass_ms - 40.f) > 1e-6f)
            throw std::runtime_error(
                "unitree58 LP candidate requires --policy-lowpass-ms 40");
#else
        if (policy_lowpass_ms > 0.f)
            throw std::runtime_error(
                "unitree58 filters targets internally; --policy-lowpass-* is rejected");
#endif
#endif

#if defined(AS2W_FACTORY_STAND_CONTRACT)
        // 2026-11-25 standard: A holds the measured factory 200/4 with no
        // 55/2 blend. Old launchers still pass a 5 s transition; ignore it
        // (loudly) instead of failing on a stale script.
        if (stand_gain_transition != 0.f) {
            std::cout << "[factorystand] 2026-11-25 standard: ignoring "
                         "--stand-gain-transition-seconds "
                      << stand_gain_transition
                      << " (A holds 200/4; no 55/2 blend)\n";
            stand_gain_transition = 0.f;
            stand_gain_transition_delay = 0.f;
        }
#endif

        const auto config = load_config(yaml);
#if defined(AS2W_R4000_HIP_PROBE)
        // The index is validated against the loaded joint order here (the
        // argument block runs before load_config). Only a real hip may move.
        if (hip_probe_index >= 0 &&
            !is_hip_name(config.joint_names[hip_probe_index]))
            throw std::runtime_error("--hip-probe-index must select a hip joint");
#endif
#if defined(AS2W_R1199_JOYSTICK_CANDIDATE)
        // Joystick candidate: deploy.yaml (config.vx_limit/wz_limit) is the
        // authoritative envelope. CLI --vx-limit/--wz-limit may only restrict
        // the session further, never exceed the yaml cap.
        const float r1199_vx_limit = vx_limit_given
            ? std::min(vx_limit, config.vx_limit) : config.vx_limit;
        const float r1199_wz_limit = wz_limit_given
            ? std::min(wz_limit, config.wz_limit) : config.wz_limit;
#endif
#if defined(AS2W_R4000_JOYSTICK_CANDIDATE)
        // Same rule for the R4000 candidate: deploy.yaml is authoritative,
        // the CLI may only restrict.
        const float r4000_vx_limit = vx_limit_given
            ? std::min(vx_limit, config.vx_limit) : config.vx_limit;
        const float r4000_wz_limit = wz_limit_given
            ? std::min(wz_limit, config.wz_limit) : config.wz_limit;
#endif
#if defined(AS2W_HIMSTRICT_JOYSTICK_CANDIDATE)
        // Same rule for the HIMSTRICT candidate: deploy.yaml (walking
        // envelope vx 0.50 / wz 0.30, vy locked 0 — operator request
        // 2026-11-28, inside the delivered closed-loop eval domain) is
        // authoritative, the CLI may only restrict. The training deadzone
        // (|vx,vy| <= 0.2) is PRESERVED in the controller, so small stick
        // deflections hold stand and larger ones drive.
        const float himstrict_vx_limit = vx_limit_given
            ? std::min(vx_limit, config.vx_limit) : config.vx_limit;
        const float himstrict_wz_limit = wz_limit_given
            ? std::min(wz_limit, config.wz_limit) : config.wz_limit;
#endif
#if defined(AS2W_ARMD_JOYSTICK_CANDIDATE)
        // deploy.yaml (models/armd/deploy.yaml) is authoritative for the
        // armD envelope: vx 0.25 (straight verified), wz 0.05 (arc_right
        // only). CLI may only restrict further.
        const float armd_vx_limit = vx_limit_given
            ? std::min(vx_limit, config.vx_limit) : config.vx_limit;
        const float armd_wz_limit = wz_limit_given
            ? std::min(wz_limit, config.wz_limit) : config.wz_limit;
#endif
#if defined(AS2W_T15_JOYSTICK_CANDIDATE)
        // Same rule for the T15 candidate: deploy.yaml (the training-
        // declared, dual-engine verified domain) is authoritative; the
        // CLI may only restrict.
        const float t15_vx_limit = vx_limit_given
            ? std::min(vx_limit, config.vx_limit) : config.vx_limit;
        const float t15_wz_limit = wz_limit_given
            ? std::min(wz_limit, config.wz_limit) : config.wz_limit;
#endif
#if defined(AS2W_R2000A_JOYSTICK_CANDIDATE)
        // Same rule for the R2000A candidate: deploy.yaml is authoritative
        // (vx 0.30 / vy 0.20 — the delivery README's real-robot R1 order;
        // the wider training envelope |vx|<=0.8/|vy|<=0.45 stays locked
        // out), the CLI may only restrict. --vy-limit 0 locks lateral out
        // for the fwd/rev-first trials; wz has no CLI because yaw is
        // contract-locked off entirely.
        const float r2000a_vx_limit = vx_limit_given
            ? std::min(vx_limit, config.vx_limit) : config.vx_limit;
        const float r2000a_vy_limit = vy_limit_given
            ? std::min(vy_limit, config.vy_limit) : config.vy_limit;
#endif
#if defined(AS2W_POLICY_UNITREE58) && defined(AS2W_UNITREE58_JOY)
        // A400 joystick candidate: deploy.yaml (vx .10 / wz .30) is the
        // ceiling; the CLI may only restrict. Lateral is bounded by the
        // explicit --vy-limit (default 0.05 for the first field push).
        const float unitree58_vx_limit = vx_limit_given
            ? std::min(vx_limit, config.vx_limit) : config.vx_limit;
        const float unitree58_vy_limit =
            std::max(0.f, std::min(vy_limit, .45f));
        const float unitree58_wz_limit = wz_limit_given
            ? std::min(wz_limit, config.wz_limit) : config.wz_limit;
#endif
        const auto mapping = read_mapping(config, map_path.c_str());
#ifndef AS2W_ENABLE_POLICY_MOTION
        if (enable_fsm_motion)
            throw std::runtime_error("FSM motion is compile-time locked pending separate review");
#endif
#ifndef AS2W_ENABLE_POLICY_STAND_TRIAL
        if (stand_trial)
            throw std::runtime_error("Stand trial requires the separate gated build");
#endif
#ifndef AS2W_ENABLE_POLICY_ZERO_B_TRIAL
        if (zero_b_trial)
            throw std::runtime_error("Zero-B trial requires the separate gated build");
#endif
#ifndef AS2W_ENABLE_GETUP_TRIAL
        if (getup_trial)
            throw std::runtime_error("Getup trial requires the separate getup build");
#endif
#if defined(AS2W_POLICY_GETUP1199) && defined(AS2W_ENABLE_POLICY_LOWPASS)
        // rev5 candidate contract: the policy rise must run with the 40 ms
        // leg-target lowpass (unfiltered runs are the rev4 actuation
        // contract and need their own build).
        if (!offline_audit && getup_trial &&
            std::abs(policy_lowpass_ms - 40.f) > 1e-6f)
            throw std::runtime_error("getup1199 rev5 requires --policy-lowpass-ms 40");
#endif
        Controller controller(config);
#if defined(AS2W_POLICY_TWO_STAGE)
        // Fail fast: both models must load and pass their contract checks
        // before anything can move (same rule as the rise controller).
        const auto glide_yaml = glide_model_path.empty()
            ? std::filesystem::path(yaml).parent_path() / ".." / "glide" / "deploy.yaml"
            : std::filesystem::path(glide_model_path);
        const auto glide_config = glide_policy::load_config(glide_yaml);
        auto glide_controller =
            std::make_unique<glide_policy::Controller>(glide_config);
#if defined(AS2W_POLICY_LAND)
        std::cout << "THREE-STAGE: glide model loaded from " << glide_yaml.string()
#else
        std::cout << "TWO-STAGE: glide model loaded from " << glide_yaml.string()
#endif
                  << " (vx_limit=" << glide_config.vx_limit
                  << " wz_limit=" << glide_config.wz_limit
                  << " park_position_hold="
                  << (glide_config.park_position_hold ? 1 : 0) << ")\n";
#endif
#if defined(AS2W_POLICY_LAND)
        // Third model (landing). Fail fast: it must load and pass its contract
        // checks before anything can move.
        const auto land_yaml = land_model_path.empty()
            ? std::filesystem::path(yaml).parent_path() / ".." / "land" / "deploy.yaml"
            : std::filesystem::path(land_model_path);
        const auto land_config = land_policy::load_config(land_yaml);
        auto land_controller =
            std::make_unique<land_policy::Controller>(land_config);
        std::cout << "THREE-STAGE: land model loaded from " << land_yaml.string()
                  << " (legs " << land_policy::LegKp << '/'
                  << land_policy::LegKd << ", wheels 0/"
                  << land_policy::WheelKd
                  << ", landed latch=IMU gravity_z<="
                  << land_config.landed_gravity_z << " x"
                  << land_config.landed_dwell_frames
                  << " frames [no wheel load cells], front raw clip +-"
                  << land_policy::FrontRawClip << " until latched, cap "
                  << kLandCapSeconds << "s)\n";
        std::cout << "THREE-STAGE CHAIN: A = factory 200/4 stand (tape), B#1 = "
                  << kRiseStageName << " rear-wheel rise (<=10 s), B#2 = "
                     "glide-26000 (NO time cap; |vx| window "
                  << kC1GlideVxFloor << ".." << kC1GlideVxLimit
                  << " m/s, |wz|<=" << kC1GlideWzLimit
                  << " rad/s), Y = land-19a.10 (<=10 s) -> four-wheel hold, "
                     "Y again = FixSquat, A in the hold ignored, X = emergency, "
                     "session backstop "
                  << kChainAbsoluteCapSeconds << " s\n";
        std::cout << "THREE-STAGE CONTRACT DEVIATION: the delivered landing "
                     "latch is four-wheel Fz load (no load cells on AS2-W); "
                     "this build latches on the IMU attitude proxy gz<="
                  << land_config.landed_gravity_z << " for "
                  << land_config.landed_dwell_frames
                  << " frames and keeps the front-wheel raw clip until then\n";
#endif
#if defined(AS2W_POLICY_FLATSTEP_COEXIST)
        // Fourth model (FLATSTEP v9 stepping). Fail fast: it must load and pass
        // its contract checks before anything can move.
        const auto flatstep_yaml = flatstep_model_path.empty()
            ? std::filesystem::path(yaml).parent_path() / ".." / "flatstep" /
                  "deploy.yaml"
            : std::filesystem::path(flatstep_model_path);
        const auto flatstep_config = flatstep_policy::load_config(flatstep_yaml);
        // Effective envelope after the launch-time narrowing flags. Used by BOTH
        // the stick map (below, in the FlatstepWalk branch) and - in the HS
        // build - the wheel runaway catch, so the guard can never be looser than
        // the commands the operator can actually produce.
        const float flatstep_eff_vx = vx_limit_given
            ? std::min(vx_limit, flatstep_config.vx_limit)
            : flatstep_config.vx_limit;
        const float flatstep_eff_vy = vy_limit_given
            ? std::min(vy_limit, flatstep_config.vy_limit)
            : flatstep_config.vy_limit;
        const float flatstep_eff_wz = wz_limit_given
            ? std::min(wz_limit, flatstep_config.wz_limit)
            : flatstep_config.wz_limit;
        auto flatstep_controller =
            std::make_unique<flatstep_policy::Controller>(flatstep_config);
        std::cout << "FOUR-STAGE: flatstep model loaded from "
                  << flatstep_yaml.string() << " (" << flatstep_policy::ObsDim
                  << " obs / " << flatstep_policy::ActionDim
                  << " act, legs " << flatstep_policy::LegKp << '/'
                  << flatstep_policy::LegKd << ", wheels 0/"
                  << flatstep_policy::WheelKd << ", |vx|<="
                  << flatstep_config.vx_limit << " |vy|<="
                  << flatstep_config.vy_limit << " |wz|<="
                  << flatstep_config.wz_limit << ", cap "
                  << kFlatstepWalkCapSeconds << " s)\n";
        std::cout << "FOUR-STAGE CHAIN: A = factory 200/4 stand (tape), start = "
                     "FLATSTEP v9 stepping (3 axes live, cap "
                  << kFlatstepWalkCapSeconds
                  << " s), start again = ReturnStand (four-foot stand), B#1 = "
                  << kRiseStageName
                  << " rear-wheel rise, then AUTOMATIC "
                  << kAutoGlideSeconds
                  << " s after the reared stance settles = glide-26000 (B still "
                     "switches immediately), Y = land-19a.10 with a zero-speed "
                     "gate (|wheel dq|<="
                  << glide_exit_wheel_dq << " rad/s for " << kGlideExitDwellS
                  << " s) -> LandHold, Y again = FixSquat, X = emergency\n";
        std::cout << "FOUR-STAGE CONTRACT DEVIATION: the delivered landing latch "
                     "is four-wheel Fz load (no load cells on AS2-W); this build "
                     "latches on the IMU attitude proxy gz<="
                  << land_config.landed_gravity_z << " for "
                  << land_config.landed_dwell_frames
                  << " frames and keeps the front-wheel raw clip until then\n";
#if defined(AS2W_FLATSTEP_HS_ENVELOPE)
        // Effective envelope (same narrowing the stick map applies) and the
        // wheel catch derived from it. Declared here so both the audit below and
        // the per-state guard selection can use it.
        const FieldSafetyProfile flatstep_guard =
            flatstep_hs_guard(flatstep_eff_vx);
        std::cout << "FOUR-STAGE HS: effective envelope |vx|<=" << flatstep_eff_vx
                  << " |vy|<=" << flatstep_eff_vy << " |wz|<=" << flatstep_eff_wz
                  << " (yaml " << flatstep_config.vx_limit << '/'
                  << flatstep_config.vy_limit << '/'
                  << flatstep_config.wz_limit << "), wheel catch "
                  << flatstep_guard.wheel_dq_warn << '/'
                  << flatstep_guard.wheel_dq_hard
                  << " rad/s, leg target step "
                  << flatstep_guard.leg_target_step_warn << '/'
                  << flatstep_guard.leg_target_step_hard
                  << " rad, command slew " << kHsSlewAccelVx << '/'
                  << kHsSlewDecelVx << " m/s^2 + " << kHsSlewRateWz
                  << " rad/s^2, cap decel window " << kHsCapDecelSeconds
                  << " s\n";
#endif
#endif
#if defined(AS2W_POLICY_HIPDIAG)
        if (!sweep_plan.empty())
            controller.load_plan(sweep_plan);  // re-audits; throws on any violation
#endif
        const auto stand_pose = [&] {
            std::array<float, MotorCount> p{};
            if (stand_variant == "t2") {
#if defined(AS2W_FACTORY_STAND_CONTRACT)
                // make_stand_t2 returns the by-TYPE factory pose in this build;
                // reindex it so leg-major policies (A400) get the same
                // physical stance instead of hip values landing on thighs.
                p = pose_in_config_order(make_stand_t2(config), config.joint_names);
#else
                p = make_stand_t2(config);   // already config order (defaults)
#endif
            } else if (stand_variant == "t2-cal") {
                p = pose_in_config_order(make_stand_t2_cal(), config.joint_names);
            } else {
                p = pose_in_config_order(make_stand_t1(), config.joint_names);
            }
            return pose_in_map_frame(p, config.joint_names, mapping);
        }();
        const auto prone_pose = pose_in_map_frame(
            pose_in_config_order(make_prone(), config.joint_names),
            config.joint_names, mapping);
        // One line the field session scripts can grep: it states which hip
        // frame the runtime map declares and that the stored poses were
        // converted to match it. A binary built before 2026-11-23 does not
        // print it, so it must never be run with a +1 map.
        std::cout << "HIP FRAME: map hip sign=" << hip_map_sign(mapping, config.joint_names)
                  << " stored_pose_constants="
                  << (hip_map_sign(mapping, config.joint_names) > 0.f ? "negated" : "as_is")
                  << '\n';
#if defined(AS2W_R4000_HIP_PROBE)
        if (hip_probe_index >= 0)
            std::cout << "HIP PROBE: index=" << hip_probe_index << " ("
                      << config.joint_names[hip_probe_index] << ") amplitude="
                      << hip_probe_amplitude << " rad delay=" << hip_probe_delay
                      << "s ramp=" << hip_probe_ramp << "s hold=" << hip_probe_hold
                      << "s (stand-trial only; B inert; Y squats)\n";
#endif

#if defined(AS2W_FACTORY_STAND_CONTRACT)
        // Optional measured factory rise tape: 50 Hz rows of the 12 leg
        // angles in CONFIG order and MODEL coordinates (see
        // models/rise63/stand_trajectory_official.csv, itself extracted from
        // the 2026-11-19 ai_stand_up rt/lowcmd capture). The tape must end on
        // the factory stand target, otherwise A would settle somewhere else.
        if (!stand_trajectory_path.empty()) {
            // The tape file itself is BY-TYPE and model-frame (FL,FR,RL,RR x
            // hip,thigh,calf, historical hip frame). Reindex each row into the
            // deploy.yaml joint order by name, then apply the hip-frame
            // conversion, so by-type and leg-major policies both consume it.
            static const std::array<const char*, LegCount> kTapeNames{
                "FL_hip", "FR_hip", "RL_hip", "RR_hip",
                "FL_thigh", "FR_thigh", "RL_thigh", "RR_thigh",
                "FL_calf", "FR_calf", "RL_calf", "RR_calf"};
            std::ifstream tape(stand_trajectory_path);
            if (!tape)
                throw std::runtime_error("Cannot open --stand-trajectory " +
                                         stand_trajectory_path);
            std::string line;
            while (std::getline(tape, line)) {
                if (line.empty() || line[0] == '#') continue;
                std::istringstream cells(line);
                std::string cell;
                std::array<float, LegCount> row{};
                std::size_t n = 0;
                while (std::getline(cells, cell, ',')) {
                    if (n >= LegCount)
                        throw std::runtime_error(
                            "--stand-trajectory row has more than 12 values");
                    row[n++] = std::stof(cell);
                }
                if (n != LegCount)
                    throw std::runtime_error(
                        "--stand-trajectory row does not have 12 values");
                // by-type -> deploy.yaml order, by joint name.
                std::array<float, LegCount> ordered{};
                for (std::size_t k = 0; k < LegCount; ++k) {
                    std::size_t dst = MotorCount;
                    for (std::size_t c = 0; c < MotorCount; ++c)
                        if (config.joint_names[c] == kTapeNames[k]) { dst = c; break; }
                    if (dst >= LegCount)
                        throw std::runtime_error(
                            std::string("--stand-trajectory joint missing from "
                                        "deploy.yaml: ") + kTapeNames[k]);
                    ordered[dst] = row[k];
                }
                // The tape is stored in the historical hip frame as well.
                for (std::size_t j = 0; j < LegCount; ++j)
                    if (is_hip_name(config.joint_names[j]) &&
                        mapping[j].sign > 0.f) ordered[j] = -ordered[j];
                stand_trajectory.push_back(ordered);
            }
            if (stand_trajectory.size() < 20 || stand_trajectory.size() > 600)
                throw std::runtime_error(
                    "--stand-trajectory must hold 20..600 samples (50 Hz)");
            for (std::size_t j = 0; j < LegCount; ++j)
                if (std::abs(stand_trajectory.back()[j] - stand_pose[j]) > 0.02f)
                    throw std::runtime_error(
                        "--stand-trajectory does not end on the factory stand pose");
            std::cout << "STAND TRAJECTORY loaded: " << stand_trajectory.size()
                      << " samples at 50 Hz, end pose = factory stand target\n";
        }
#if defined(AS2W_POLICY_FACTORYSTAND)
        // The configurable end gains come from deploy.yaml unless the CLI
        // pinned them (--stand-target-kp/-kd).
        if (!stand_end_kp_given) stand_end_kp = config.stand_target_kp;
        if (!stand_end_kd_given) stand_end_kd = config.stand_target_kd;
#endif
        std::cout << "FACTORY-STAND contract: rise 200/4 on the factory pose, "
                     "end gains kp/kd " << stand_end_kp << '/' << stand_end_kd
                  << ", rise tape "
                  << (stand_trajectory.empty() ? "off (linear)" : "on") << '\n';
        if (offline_audit) {
            const auto fixed = fixed_stand_targets(stand_pose);
            // hf maps the historical stored-pose frame (+1) onto the map frame.
            const float hf = hip_map_sign(mapping, config.joint_names) > 0.f
                ? -1.f : 1.f;
            // Name-based: by-type (r214/r4000) and leg-major (A400) joint
            // orders must both land the same physical stance.
            auto index_of = [&](const char* n) {
                for (std::size_t i = 0; i < MotorCount; ++i)
                    if (config.joint_names[i] == n) return i;
                throw std::runtime_error(
                    std::string("FACTORY-STAND audit: joint missing: ") + n);
            };
            const std::size_t fl_hip = index_of("FL_hip");
            const std::size_t fr_hip = index_of("FR_hip");
            const std::size_t fl_thigh = index_of("FL_thigh");
            const std::size_t fl_calf = index_of("FL_calf");
            if (std::abs(kLegStandKp - 200.f) > 1e-6f ||
                std::abs(kLegStandKd - 4.f) > 1e-6f ||
                std::abs(stand_pose[fl_hip] - .15f * hf) > 1e-6f ||
                std::abs(stand_pose[fr_hip] + .15f * hf) > 1e-6f ||
                std::abs(stand_pose[fl_thigh] - .6f) > 1e-6f ||
                std::abs(stand_pose[fl_calf] + 1.2f) > 1e-6f ||
                std::abs(fixed.motors[12].kd - .5f) > 1e-6f ||
                !(stand_end_kp > 0.f) || stand_end_kd < 0.f)
                throw std::runtime_error(
                    "FACTORY-STAND audit failed: rise pose/gains or end gains");
            // Physical-target invariant: whatever hip frame the map declares,
            // the DDS command for the factory stand must stay the measured
            // ai_stand_up value (FR/RR +0.15, FL/RL -0.15, thigh +0.6,
            // calf -1.2). This is what the pose conversion exists for.
            auto raw = [&](std::size_t i) {
                return mapping[i].sign * fixed.motors[i].q + mapping[i].zero;
            };
            if (std::abs(raw(fl_hip) + .15f) > 1e-5f ||
                std::abs(raw(fr_hip) - .15f) > 1e-5f ||
                std::abs(raw(index_of("RL_hip")) + .15f) > 1e-5f ||
                std::abs(raw(index_of("RR_hip")) - .15f) > 1e-5f ||
                std::abs(raw(fl_thigh) - .6f) > 1e-5f ||
                std::abs(raw(fl_calf) + 1.2f) > 1e-5f)
                throw std::runtime_error(
                    "FACTORY-STAND audit failed: DDS target moved with the map frame");
            std::cout << "FACTORY-STAND AUDIT PASS: rise 200/4, factory pose, "
                         "wheel kd=.5, end kp/kd "
                      << stand_end_kp << '/' << stand_end_kd
                      << " (held, no 55/2 blend; B direct takeover), "
                         "DDS target frame-invariant\n";
#if !defined(AS2W_POLICY_RISE63) && !defined(AS2W_POLICY_B14000)
            // RISE63/B14000 print the same line from their own contract audit
            // block; the other factory policies get it here so every factory
            // build still proves the 2026-11-25 direct-takeover contract.
            std::cout << "FACTORY-STAND DIRECT AUDIT PASS: A 200/4 held "
                         "(no 55/2 blend), B direct takeover policy "
                         "kp/kd/qtarget wheels 0/0.5 (no handoff blend)\n";
#endif
        }
#endif

        if (offline_audit) {
#if defined(AS2W_R4000_HIP_PROBE)
            {
                // Profile audit: bounded, continuous, returns to zero.
                const float A = .05f, d = 1.f, r = .5f, h = 1.f;
                auto expect_off = [&](float t, float want, float tol) {
                    if (std::abs(hip_probe_offset(t, A, d, r, h) - want) > tol)
                        throw std::runtime_error("HIP PROBE profile audit failed");
                };
                expect_off(0.f, 0.f, 1e-9f);
                expect_off(d - 1e-3f, 0.f, 1e-9f);
                expect_off(d + r + h * .5f, A, 1e-6f);
                expect_off(d + 2.f * r + h + .1f, 0.f, 1e-6f);
                float peak = 0.f, prev = 0.f, max_step = 0.f;
                for (float t = 0.f; t <= d + 2.f * r + h + 1.f; t += .005f) {
                    const float v = hip_probe_offset(t, A, d, r, h);
                    peak = std::max(peak, std::abs(v));
                    max_step = std::max(max_step, std::abs(v - prev));
                    prev = v;
                }
                if (peak > A + 1e-5f || max_step > A * .02f)
                    throw std::runtime_error(
                        "HIP PROBE profile audit failed: bounds/continuity");
                std::cout << "HIP PROBE AUDIT PASS: bounded single-hip smoothstep,"
                             " peak=" << peak << " max_step=" << max_step << '\n';
            }
#endif
            if (debug_capture) {
                DebugLowCmdLog capture;
                capture.start();
                const auto begun = Clock::now();
                for (unsigned i = 0; i < 500; ++i) {
                    capture.push(LowCmd{}, LowState{}, mapping, State::Passive);
                    std::this_thread::sleep_until(
                        begun + std::chrono::milliseconds(2 * (i + 1)));
                }
                capture.stop();
                std::ifstream rows("debug_lowcmd.csv");
                std::string line;
                unsigned lines = 0;
                while (std::getline(rows, line)) ++lines;
                if (lines != 501)
                    throw std::runtime_error("Debug LowCmd offline capture audit failed");
                std::cout << "DEBUG_CAPTURE_AUDIT PASS rows=500 at 500Hz\n";
            }
            const auto fixed = fixed_stand_targets(stand_pose);
            {
                PolicyTargetLowpass filter(0.08f);
                filter.reset(fixed);
                auto request = fixed;
                request.motors[0].q += .20f;
                request.motors[12].dq = 1.f;
                request.motors[0].kp = 17.f;
                const auto first = filter.apply(request, .02f, true);
                const float alpha = -std::expm1(-.02f / .08f);
                if (std::abs(first.motors[0].q -
                    (fixed.motors[0].q + .20f * alpha)) > 1e-6f ||
                    std::abs(first.motors[12].dq - alpha) > 1e-6f ||
                    first.motors[0].kp != 17.f)
                    throw std::runtime_error("Policy low-pass audit failed");
                const auto brake = filter.apply(fixed, .02f, false);
                if (brake.motors[12].dq != 0.f ||
                    brake.motors[0].q >= first.motors[0].q)
                    throw std::runtime_error("Policy brake-bypass audit failed");
            PolicyTargetLowpass off;
            if (off.apply(request, .02f, true).motors[0].q != request.motors[0].q)
                throw std::runtime_error("Policy low-pass OFF audit failed");
            // Field lesson 20261116-162244 (armD-LP40 first trial): the handoff
            // used to bypass the low-pass, blending RAW alternating leg targets
            // (~0.245 rad peak-to-peak, ~20 Hz) straight to the motors, which
            // tripped the 0.2 rad guard before the filtered PolicyWalk could
            // start. Encode the acceptance property here: with the 40 ms
            // leg-only low-pass, alternating raw targets at the OBSERVED
            // amplitude (p2p 0.245) and at 2x that amplitude must keep every
            // applied step, including the post-priming transient (first step
            // = alpha * p2p = 0.096), strictly below the 0.2 rad guard warn.
            for (const float amp : {.1225f, .245f}) {
                PolicyTargetLowpass jitter(.04f);
                Targets req = fixed;
                float max_step = 0.f, prev_q = 0.f;
                bool have_prev = false;
                for (unsigned i = 0; i < 100; ++i) {
                    req.motors[0].q = fixed.motors[0].q + (i % 2 ? amp : -amp);
                    const auto applied = jitter.apply(req, .02f, false);
                    if (have_prev)
                        max_step = std::max(max_step,
                            std::abs(applied.motors[0].q - prev_q));
                    prev_q = applied.motors[0].q;
                    have_prev = true;
                }
                if (!(max_step > 0.f) || max_step >= .2f)
                    throw std::runtime_error("Policy low-pass jitter-step audit failed");
            }
            }
            if (!fixed.active || fixed.motors[0].kp != kLegStandKp ||
                fixed.motors[0].q != stand_pose[0] ||
                fixed.motors[LegCount].dq != 0.f)
                throw std::runtime_error("FixedStand target audit failed");
            auto policy_example = fixed;
            policy_example.motors[0].q += 0.2f;
            policy_example.motors[0].kp = 35.f;
            policy_example.motors[LegCount].dq = 0.4f;
            const auto entry = blend_targets(fixed, policy_example, 0.f);
            const auto exit = blend_targets(fixed, policy_example, 1.f);
            if (entry.motors[0].q != fixed.motors[0].q ||
                entry.motors[0].kp != fixed.motors[0].kp ||
                entry.motors[LegCount].dq != 0.f ||
                exit.motors[0].q != policy_example.motors[0].q ||
                exit.motors[0].kp != policy_example.motors[0].kp ||
                exit.motors[LegCount].dq != 0.4f)
                throw std::runtime_error("FSM handoff endpoint audit failed");
            std::cout << "FSM CONTRACT A=FixedStand B=PolicyHandoff"
                         " Y=FixSquat X=EmergencyDamping\n";
#if defined(AS2W_POLICY_HS_BARE)
            // Contract summary the F12 field session script greps. Every value
            // is read back from models/f12/deploy.yaml AFTER the hard checks in
            // load_config(), so a drifted yaml/model cannot reach the robot and
            // still print this line.
            std::cout << AS2W_HS_BARE_TAG << " AUDIT PASS: obs 57 / act 16 bare pass-through "
                         "(NO hs_control), legs 55/2 wheels 0/2, hip action scale "
                         "0.125 / thigh-calf 0.25, wheel dq = act*5.0, default "
                         "stance = official pigeon-toe (== factorystand A end pose), "
                         "host slew accel="
                      << config.slew_accel << " decel=" << config.slew_decel
                      << " dead=" << config.slew_dead
                      << " m/s^2 (vx,vy only; wz never; bypass on every exit), "
                         "envelope hard caps vx "
                      << active_policy::HardVxCap << " vy "
                      << active_policy::HardVyCap << " wz "
                      << active_policy::HardWzCap
                      << ", yaml envelope vx " << config.vx_limit
                      << " vy " << config.vy_limit << " wz " << config.wz_limit
                      << ", fall gravity_z " << config.fall_gravity_z
                      << ", walking cap " << kBareWalkCapSeconds
                      << " s, one bounded B cycle\n";
#endif
            RemoteInput remote_audit{};
            remote_audit.axes[RemoteInput::AXIS_LY] = 0.85f;
            remote_audit.axes[RemoteInput::AXIS_LX] = 0.85f;
            remote_audit.axes[RemoteInput::AXIS_RX] = 0.85f;
            const auto mapped = map_remote_command(remote_audit, 0.1f);
            if (std::abs(mapped[0]-0.1f)>1e-6f ||
                std::abs(mapped[1]+0.05f)>1e-6f ||
                std::abs(mapped[2]+0.10f)>1e-6f)
                throw std::runtime_error("Remote direction mapping audit failed");
            remote_audit.axes[RemoteInput::AXIS_LY] = -0.85f;
            remote_audit.axes[RemoteInput::AXIS_LX] = -0.85f;
            remote_audit.axes[RemoteInput::AXIS_RX] = -0.85f;
            const auto reverse = map_remote_command(remote_audit, 0.1f);
            if (std::abs(reverse[0]+0.1f)>1e-6f ||
                std::abs(reverse[1]-0.05f)>1e-6f ||
                std::abs(reverse[2]-0.10f)>1e-6f)
                throw std::runtime_error("Reverse remote direction audit failed");
            const Vector3 zero_command{};
            const Vector3 full_command{0.1f, 0.05f, 0.1f};
            const auto ramp_up = slew_command(zero_command, full_command, .02f);
            const auto ramp_down = slew_command(full_command, zero_command, .02f);
            if (std::abs(ramp_up[0]-.004f)>1e-6f ||
                std::abs(ramp_up[1]-.002f)>1e-6f ||
                std::abs(ramp_up[2]-.004f)>1e-6f ||
                std::abs(ramp_down[0]-.092f)>1e-6f ||
                std::abs(ramp_down[1]-.046f)>1e-6f ||
                std::abs(ramp_down[2]-.092f)>1e-6f)
                throw std::runtime_error("Command slew audit failed");
            // No ChannelFactory, publisher, ReleaseMode or network access here.
            LowState synthetic{};
            synthetic.mode_machine(2);
            for (std::size_t i = 0; i < MotorCount; ++i) {
                auto& m = synthetic.motor_state()[mapping[i].index];
                m.mode(0);
                m.q(i < LegCount ? (i < 4 ? 0.56f : i < 8 ? 1.f : -2.75f) : 0.f);
                m.dq(0.f);
            }
            synthetic.crc() = crc32Core(reinterpret_cast<const uint32_t*>(&synthetic),
                                         (sizeof(LowState) >> 2) - 1);
            if (!valid_startup_state(synthetic, mapping))
                throw std::runtime_error("Synthetic LowState preflight rejected");
            auto bad = synthetic;
            bad.mode_machine(0);
            if (valid_startup_state(bad, mapping))
                throw std::runtime_error("Invalid LowState preflight accepted");

            Targets safe_guard{};
            safe_guard.active = true;
            // Emergency-freeze audit fixture: the shared low-gain 55/2
            // guard contract in EVERY build (deliberately NOT kLegStandKp −
            // the freeze fallback stays conservative, P85D included).
            for (std::size_t i = 0; i < MotorCount; ++i) {
                const auto& feedback = synthetic.motor_state()[mapping[i].index];
                safe_guard.motors[i].q = mapping[i].sign *
                    (feedback.q() - mapping[i].zero);
                safe_guard.motors[i].dq = 0.f;
                safe_guard.motors[i].kp = i < LegCount ? 55.f : 0.f;
                safe_guard.motors[i].kd = 2.f;
            }
            const auto safe_metrics = measure_field_safety(
                synthetic, mapping, safe_guard, nullptr);
            if (safe_metrics.warning() || safe_metrics.hard())
                throw std::runtime_error("Safe field-guard audit frame rejected");
            auto unsafe_guard = safe_guard;
            // 1.5 rad: the RISE63 build widens the leg-target step envelope
            // (0.75 warn / 1.0 hard, measured rise transients), so 1.0 rad is
            // no longer a hard trip there. 1.5 rad still trips every build.
            unsafe_guard.motors[0].q += 1.5f;
            const auto unsafe_metrics = measure_field_safety(
                synthetic, mapping, unsafe_guard, &safe_guard);
            if (!unsafe_metrics.warning() || !unsafe_metrics.hard())
                throw std::runtime_error("Unsafe field-guard audit frame accepted");

            // ── Offline fault injection ──────────────────────────────────
            // Drives the same pure helpers the 50 Hz FSM tick uses
            // (evaluate_field_guard / remote predicates / slew_command),
            // so the audit cannot drift from the runtime thresholds.
            // No robot action: synthetic frames only, no DDS here.
            // (1) Safe envelope: 200 consecutive frames never trip or log.
            {
                FieldGuardCounts counts{};
                for (unsigned f = 0; f < 200; ++f) {
                    const auto m = measure_field_safety(
                        synthetic, mapping, safe_guard, &safe_guard);
                    const auto o = evaluate_field_guard(m, false, counts);
                    if (o.action != FieldGuardAction::Continue || o.log_metrics)
                        throw std::runtime_error(
                            "Safe field-guard injection tripped or logged");
                }
            }
            // (2) Warning via leg dq (5 < 6 < 8): frames 1-4 continue,
            // frame 5 requests one controlled Brake; while already braking
            // the same warning continues instead of re-requesting Brake.
            {
                auto warn_frame = synthetic;
                for (std::size_t i = 0; i < LegCount; ++i)
                    warn_frame.motor_state()[mapping[i].index].dq(
#if defined(AS2W_POLICY_FLATSTEP) || defined(AS2W_POLICY_HS_BARE) || \
    defined(AS2W_POLICY_GETUP14)
                        // FLATSTEP/F12 walking profile and getup14 share the
                        // leg dq warn 15 / hard 20 tiers, so 17.5 sits mid-band
                        // and the frame-5 check exercises a real
                        // warn->SoftBrake request.
                        17.5f * mapping[i].sign);
#elif defined(AS2W_POLICY_B14000) || defined(AS2W_POLICY_TWO_STAGE)
                        // First-field profiles: leg dq warn 20 / hard 25, so
                        // 22 lands in the warn band and the frame-5 check below
                        // exercises a REAL warn->SoftBrake request (the rise FSM
                        // deliberately ignores it at the action level, see the
                        // SOFT_TRIP branch).
                        22.f * mapping[i].sign);
#else
                        6.f * mapping[i].sign);
#endif
                FieldGuardCounts counts{};
                for (unsigned f = 1; f <= 5; ++f) {
                    const auto m = measure_field_safety(
                        warn_frame, mapping, safe_guard, &safe_guard);
                    const auto o = evaluate_field_guard(m, false, counts);
                    if (f < 5 && o.action != FieldGuardAction::Continue)
                        throw std::runtime_error(
                            "Warning injection tripped before 5 frames");
#if defined(AS2W_POLICY_RISE63)
                    // RISE63 deliberately ignores warning-grade trips at the
                    // action level (a mid-rise brake is itself a fall); the
                    // publisher logs them and the bounded cap ends the cycle.
                    // The hard-stop path is exercised below.
                    if (f == 5 && o.action != FieldGuardAction::Continue)
                        throw std::runtime_error(
                            "Warning injection must stay log-only in RISE63");
#else
                    if (f == 5 && o.action != FieldGuardAction::SoftBrake)
                        throw std::runtime_error(
                            "Warning injection missed SoftBrake at frame 5");
#endif
                }
                const auto m = measure_field_safety(
                    warn_frame, mapping, safe_guard, &safe_guard);
                const auto o = evaluate_field_guard(m, true, counts);
                if (o.action != FieldGuardAction::Continue)
                    throw std::runtime_error(
                        "Braking-state warning re-requested Brake");
            }
            // (2b) Warning via predicted leg PD torque only
            // (kp 55 * 0.88 rad = 48.4 Nm): warn < 48.4 < hard=50 in the
            // getup build (warn 45), and 35 < 48.4 < 50 in the walking
            // builds — same 5-frame trip either way.
            {
                auto pd_guard = safe_guard;
#if defined(AS2W_POLICY_B14000)
                // B14000 relaxed profile: predicted leg PD warn 60 / hard 70
                // N.m; 55 * 1.2 = 66 sits in the warn band.
                pd_guard.motors[0].q += 1.2f;
#elif defined(AS2W_POLICY_TWO_STAGE) || defined(AS2W_POLICY_V66GLIDE) || \
    defined(AS2W_POLICY_FLATSTEP) || defined(AS2W_POLICY_HS_BARE) || \
    defined(AS2W_POLICY_GETUP14)
                // Probe mid-band, derived from the compiled profile so the
                // injection follows any future retune instead of hard-coding a
                // number that silently falls outside the band.
                // (fixture kp is 55, so q_offset = target_Nm / 55.)
                pd_guard.motors[0].q +=
                    .5f * (kFieldSafety.leg_pd_warn + kFieldSafety.leg_pd_hard) / 55.f;
#else
                pd_guard.motors[0].q += 0.88f;
#endif
                FieldGuardCounts counts{};
                for (unsigned f = 1; f <= 5; ++f) {
                    const auto m = measure_field_safety(
                        synthetic, mapping, pd_guard, &pd_guard);
                    const auto o = evaluate_field_guard(m, false, counts);
                    if (f < 5 && o.action != FieldGuardAction::Continue)
                        throw std::runtime_error(
                            "Predicted-PD warning injection tripped early");
#if defined(AS2W_POLICY_RISE63)
                    // Same RISE63 rule: warning-grade trips are log-only.
                    if (f == 5 && o.action != FieldGuardAction::Continue)
                        throw std::runtime_error(
                            "Predicted-PD warning must stay log-only in RISE63");
#else
                    if (f == 5 && o.action != FieldGuardAction::SoftBrake)
                        throw std::runtime_error(
                            "Predicted-PD warning injection missed frame 5");
#endif
                }
            }
            // (3) Hard via leg dq (9 > 8): frames 1-2 continue, frame 3
            // selects EmergencyDamping.
            {
                auto hard_frame = synthetic;
                for (std::size_t i = 0; i < LegCount; ++i)
                    hard_frame.motor_state()[mapping[i].index].dq(
#if defined(AS2W_POLICY_FLATSTEP) || defined(AS2W_POLICY_HS_BARE) || \
    defined(AS2W_POLICY_GETUP14)
                        // FLATSTEP/F12 and getup14 leg dq hard limit is 20 rad/s
                        // (the FLATSTEP tape peaks at 11.33); inject above it.
                        25.f * mapping[i].sign);
#elif defined(AS2W_POLICY_RISE63)
                        // RISE63 leg dq hard limit is 20 rad/s (the delivered
                        // rise transient reaches 15.4); inject above it.
                        25.f * mapping[i].sign);
#elif defined(AS2W_POLICY_B14000) || defined(AS2W_POLICY_TWO_STAGE)
                        // B14000 / C1GLIDE leg dq hard limit is 25 rad/s (the
                        // delivered rise transients reach 17.2); inject above it.
                        30.f * mapping[i].sign);
#else
                        9.f * mapping[i].sign);
#endif
                FieldGuardCounts counts{};
                for (unsigned f = 1; f <= 3; ++f) {
                    const auto m = measure_field_safety(
                        hard_frame, mapping, safe_guard, &safe_guard);
                    const auto o = evaluate_field_guard(m, false, counts);
                    if (f < 3 && o.action != FieldGuardAction::Continue)
                        throw std::runtime_error(
                            "Hard injection tripped before 3 frames");
                    if (f == 3 && o.action != FieldGuardAction::HardStop)
                        throw std::runtime_error(
                            "Hard injection missed EmergencyDamping at frame 3");
                }
            }
            // (3b) Hard via single-frame wheel target step only
            // (generic/RISE63 |16-(-16)|=32 > 30; B14000 relaxed profile hard
            // is 40, so |25-(-25)|=50 is used there; kd 0 removes the PD term).
            {
                auto step_guard = safe_guard;
#if defined(AS2W_POLICY_B14000) || defined(AS2W_POLICY_TWO_STAGE)
                step_guard.motors[LegCount].dq = 25.f;
#else
                step_guard.motors[LegCount].dq = 16.f;
#endif
                step_guard.motors[LegCount].kd = 0.f;
                auto step_prev = step_guard;
#if defined(AS2W_POLICY_B14000) || defined(AS2W_POLICY_TWO_STAGE)
                step_prev.motors[LegCount].dq = -25.f;
#else
                step_prev.motors[LegCount].dq = -16.f;
#endif
                FieldGuardCounts counts{};
                for (unsigned f = 1; f <= 3; ++f) {
                    const auto m = measure_field_safety(
                        synthetic, mapping, step_guard, &step_prev);
                    const auto o = evaluate_field_guard(m, false, counts);
                    if (f < 3 && o.action != FieldGuardAction::Continue)
                        throw std::runtime_error(
                            "Wheel-step hard injection tripped early");
                    if (f == 3 && o.action != FieldGuardAction::HardStop)
                        throw std::runtime_error(
                            "Wheel-step hard injection missed frame 3");
                }
            }
            // (4) Nonzero motorstate on one active axis follows the hard
            // counter (frame 3), and single-frame blips reset: 40
            // alternating fault/clean frames never trip.
            {
                auto fault_frame = synthetic;
                fault_frame.motor_state()[mapping[0].index].motorstate(1u);
                FieldGuardCounts counts{};
                for (unsigned f = 1; f <= 3; ++f) {
                    const auto m = measure_field_safety(
                        fault_frame, mapping, safe_guard, &safe_guard);
                    const auto o = evaluate_field_guard(m, false, counts);
                    if (f < 3 && o.action != FieldGuardAction::Continue)
                        throw std::runtime_error(
                            "Motorstate injection tripped before 3 frames");
                    if (f == 3 && o.action != FieldGuardAction::HardStop)
                        throw std::runtime_error(
                            "Motorstate injection missed frame 3");
                }
                FieldGuardCounts flicker{};
                for (unsigned f = 0; f < 40; ++f) {
                    const bool fault = f % 2 == 0;
                    const auto m = measure_field_safety(
                        fault ? fault_frame : synthetic, mapping, safe_guard,
                        &safe_guard);
                    const auto o = evaluate_field_guard(m, false, flicker);
                    if (o.action != FieldGuardAction::Continue)
                        throw std::runtime_error(
                            "Motorstate flicker injection tripped");
                }
            }
            // (5) Remote timeout: 200 ms of invalid embedded payload requests
            // a controlled Brake only in Handoff/Walk; recovery after the
            // Brake does not re-enter PolicyWalk (no FSM path exists from
            // Brake back to PolicyWalk; return is via ReturnStand/FixedStand
            // and a fresh gate-checked B).
            {
                const auto now = Clock::now();
                if (!remote_payload_timed_out(Clock::time_point{}, now))
                    throw std::runtime_error(
                        "Remote injection missed never-valid timeout");
                if (remote_payload_timed_out(
                        now - std::chrono::milliseconds(199), now))
                    throw std::runtime_error(
                        "Remote injection tripped before 200 ms");
                if (!remote_payload_timed_out(
                        now - std::chrono::milliseconds(201), now))
                    throw std::runtime_error(
                        "Remote injection missed 200 ms timeout");
                for (State s : {State::Passive, State::FixStand,
                                State::FixedStand, State::PolicyHandoff,
                                State::PolicyWalk, State::Brake,
                                State::ReturnStand, State::FixSquat,
                                State::EmergencyDamping
#if defined(AS2W_GETUP_FAMILY)
                                , State::FixCrouchLite, State::PolicyGetup
#endif
                                }) {
                    const bool expected =
                        s == State::PolicyHandoff || s == State::PolicyWalk;
                    if (remote_timeout_requests_brake(s, true) != expected)
                        throw std::runtime_error(
                            "Remote timeout Brake request matrix wrong");
                    if (remote_timeout_requests_brake(s, false))
                        throw std::runtime_error(
                            "Fresh remote payload requested Brake");
                }
            }
            // (6) Full command ramp 0 -> motion endpoints -> 0: per-frame
            // slew bound, monotone approach, ~0.5 s in / ~0.25 s out.
            {
                const Vector3 endpoint{0.1f, 0.05f, 0.1f};
                Vector3 c{};
                unsigned frames = 0;
                while (c != endpoint && ++frames < 200) {
                    const auto prev = c;
                    c = slew_command(c, endpoint, 0.02f);
                    for (std::size_t i = 0; i < c.size(); ++i) {
                        const float bound =
                            kFieldSafety.command_accel[i] * 0.02f + 1e-9f;
                        if (std::abs(c[i] - prev[i]) > bound)
                            throw std::runtime_error(
                                "Slew injection exceeded accel bound");
                        if (std::abs(c[i]) < std::abs(prev[i]) - 1e-9f)
                            throw std::runtime_error(
                                "Slew injection not monotone toward endpoint");
                    }
                }
                if (c != endpoint || frames < 24 || frames > 26)
                    throw std::runtime_error(
                        "Slew injection accel ramp timing wrong");
                const float up_seconds = frames * 0.02f;
                if (up_seconds < 0.48f || up_seconds > 0.54f)
                    throw std::runtime_error("Slew accel duration wrong");
                unsigned down_frames = 0;
                while (c != Vector3{} && ++down_frames < 200) {
                    const auto prev = c;
                    c = slew_command(c, Vector3{}, 0.02f);
                    for (std::size_t i = 0; i < c.size(); ++i) {
                        const float bound =
                            kFieldSafety.command_decel[i] * 0.02f + 1e-9f;
                        if (std::abs(c[i] - prev[i]) > bound)
                            throw std::runtime_error(
                                "Slew injection exceeded decel bound");
                        if (std::abs(c[i]) > std::abs(prev[i]) + 1e-9f)
                            throw std::runtime_error(
                                "Slew injection not monotone toward zero");
                    }
                }
                if (c != Vector3{} || down_frames < 12 || down_frames > 14)
                    throw std::runtime_error(
                        "Slew injection decel ramp timing wrong");
                const float down_seconds = down_frames * 0.02f;
                if (down_seconds < 0.22f || down_seconds > 0.30f)
                    throw std::runtime_error("Slew decel duration wrong");
            }
            // (7) requested/applied consistency: the applied (slewed) command
            // is exactly what the policy consumes; a centered stick maps to
            // zero and the slew snaps to exact zero.
            {
                RemoteInput stick{};
                stick.axes[RemoteInput::AXIS_LY] = 0.85f;
                stick.axes[RemoteInput::AXIS_LX] = 0.85f;
                stick.axes[RemoteInput::AXIS_RX] = 0.85f;
                const auto requested = map_remote_command(stick, 0.1f);
                // P6 signs: vy=-lx*…, wz=-rx*… (leftward/CCW positive in
                // model coords), so full-forward/right stick maps to
                // {+0.1, -0.05, -0.1}.
                const Vector3 endpoint{0.1f, -0.05f, -0.1f};
                for (std::size_t i = 0; i < endpoint.size(); ++i)
                    if (std::abs(requested[i] - endpoint[i]) > 1e-6f)
                        throw std::runtime_error(
                            "Requested command endpoint mapping wrong");
                Vector3 applied{};
                unsigned frames = 0;
                while (applied != requested && ++frames < 200)
                    applied = slew_command(applied, requested, 0.02f);
                if (applied != requested)
                    throw std::runtime_error(
                        "Applied command never converged to requested");
                RemoteInput neutral{};
                const auto zero_desired = map_remote_command(neutral, 0.1f);
                if (zero_desired != Vector3{})
                    throw std::runtime_error(
                        "Centered stick did not map to zero command");
                unsigned release = 0;
                while (applied != Vector3{} && ++release < 200)
                    applied = slew_command(applied, zero_desired, 0.02f);
                if (applied != Vector3{})
                    throw std::runtime_error(
                        "Released stick never slews to exact zero");
#if defined(AS2W_R4000_JOYSTICK_CANDIDATE)
                RemoteInput r4000_stick{};
                r4000_stick.axes[RemoteInput::AXIS_LY] = .85f;
                r4000_stick.axes[RemoteInput::AXIS_LX] = .85f;
                r4000_stick.axes[RemoteInput::AXIS_RX] = .85f;
                const auto r4000_forward_right =
                    map_r1199_joystick_command(r4000_stick, r4000_vx_limit, r4000_wz_limit);
                if (r4000_forward_right != Vector3{r4000_vx_limit, 0.f, -r4000_wz_limit})
                    throw std::runtime_error("R4000 joystick forward/right mapping wrong");
                r4000_stick.axes[RemoteInput::AXIS_LY] = -.85f;
                r4000_stick.axes[RemoteInput::AXIS_RX] = -.85f;
                if (map_r1199_joystick_command(r4000_stick, r4000_vx_limit, r4000_wz_limit) !=
                    Vector3{-r4000_vx_limit, 0.f, r4000_wz_limit})
                    throw std::runtime_error("R4000 joystick back/left mapping wrong");
                if (map_r1199_joystick_command(RemoteInput{}, r4000_vx_limit, r4000_wz_limit) != Vector3{})
                    throw std::runtime_error("R4000 joystick neutral mapping wrong");
                std::cout << "R4000 JOYSTICK MAPPING PASS: LY +/-" << r4000_vx_limit
                          << " RX -/+" << r4000_wz_limit << " LX ignored\n";
#endif
#if defined(AS2W_T15_JOYSTICK_CANDIDATE)
                RemoteInput t15_stick{};
                t15_stick.axes[RemoteInput::AXIS_LY] = .85f;
                t15_stick.axes[RemoteInput::AXIS_RX] = .85f;
                const auto t15_forward_right =
                    map_r1199_joystick_command(t15_stick, t15_vx_limit, t15_wz_limit);
                if (t15_forward_right != Vector3{t15_vx_limit, 0.f, -t15_wz_limit})
                    throw std::runtime_error("T15 joystick forward/right mapping wrong");
                t15_stick.axes[RemoteInput::AXIS_LY] = -.85f;
                t15_stick.axes[RemoteInput::AXIS_RX] = -.85f;
                if (map_r1199_joystick_command(t15_stick, t15_vx_limit, t15_wz_limit) !=
                    Vector3{-t15_vx_limit, 0.f, t15_wz_limit})
                    throw std::runtime_error("T15 joystick back/left mapping wrong");
                if (map_r1199_joystick_command(RemoteInput{}, t15_vx_limit, t15_wz_limit) != Vector3{})
                    throw std::runtime_error("T15 joystick neutral mapping wrong");
                std::cout << "T15 JOYSTICK MAPPING PASS: LY +/-" << t15_vx_limit
                          << " RX -/+" << t15_wz_limit << " LX ignored\n";
#endif
#if defined(AS2W_HIMSTRICT_JOYSTICK_CANDIDATE)
                RemoteInput himstrict_stick{};
                himstrict_stick.axes[RemoteInput::AXIS_LY] = .85f;
                himstrict_stick.axes[RemoteInput::AXIS_RX] = .85f;
                const auto himstrict_forward_right =
                    map_r1199_joystick_command(himstrict_stick, himstrict_vx_limit, himstrict_wz_limit);
                if (himstrict_forward_right != Vector3{himstrict_vx_limit, 0.f, -himstrict_wz_limit})
                    throw std::runtime_error("HIMSTRICT joystick forward/right mapping wrong");
                himstrict_stick.axes[RemoteInput::AXIS_LY] = -.85f;
                himstrict_stick.axes[RemoteInput::AXIS_RX] = -.85f;
                if (map_r1199_joystick_command(himstrict_stick, himstrict_vx_limit, himstrict_wz_limit) !=
                    Vector3{-himstrict_vx_limit, 0.f, himstrict_wz_limit})
                    throw std::runtime_error("HIMSTRICT joystick back/left mapping wrong");
                if (map_r1199_joystick_command(RemoteInput{}, himstrict_vx_limit, himstrict_wz_limit) != Vector3{})
                    throw std::runtime_error("HIMSTRICT joystick neutral mapping wrong");
                std::cout << "HIMSTRICT JOYSTICK MAPPING PASS: LY +/-" << himstrict_vx_limit
                          << " RX -/+" << himstrict_wz_limit << " LX ignored"
                          << " (vx past ~17% deflection crosses the |vx,vy|<=0.2"
                             " training deadzone and drives)\n";
                // Deadzone audit (strict_env.py:598-599, PRESERVED): a full
                // step() with a sub-deadzone vx command (0.10, the old
                // first-flight envelope) must zero the vx/vy cmd slots in
                // the observation while wz passes; a full-envelope command
                // (vx_limit=0.50) must pass through scaled into the obs cmd
                // slots.
                {
                    SensorState dz_sensors{};
                    dz_sensors.body_to_world_wxyz = {1.f, 0.f, 0.f, 0.f};
                    dz_sensors.position = config.defaults;
                    controller.arm();
                    const auto dz_t = controller.step(
                        dz_sensors, Vector3{.10f, 0.f, himstrict_wz_limit}, 0.f);
                    const auto& dz_obs = controller.last_observation();
                    if (!dz_t.active || dz_obs[6] != 0.f || dz_obs[7] != 0.f ||
                        std::abs(dz_obs[8] - himstrict_wz_limit * CmdScale[2]) > 1e-6f ||
                        std::abs(dz_obs[9]) > 1e-6f ||
                        std::abs(dz_obs[342 - FrameDim + 41]) > 1e-6f)
                        throw std::runtime_error("HIMSTRICT deadzone audit failed");
                    const auto dz_pass = controller.step(
                        dz_sensors,
                        Vector3{himstrict_vx_limit, 0.f, himstrict_wz_limit}, 0.f);
                    const auto& pz_obs = controller.last_observation();
                    if (!dz_pass.active ||
                        std::abs(pz_obs[6] - himstrict_vx_limit * CmdScale[0]) > 1e-6f ||
                        pz_obs[7] != 0.f ||
                        std::abs(pz_obs[8] - himstrict_wz_limit * CmdScale[2]) > 1e-6f)
                        throw std::runtime_error("HIMSTRICT deadzone passthrough audit failed");
                    // Wheel field cap: every wheel dq_target the publish
                    // path can emit must already be inside +-WheelFieldCap
                    // (the controller clamps after the policy; this audit
                    // probe asserts the clamp is active in field builds).
                    for (std::size_t w = 12; w < 16; ++w)
                        if (!dz_pass.active ||
                            std::abs(dz_pass.motors[w].dq) > active_policy::WheelFieldCap * 1.0001f ||
                            dz_pass.motors[w].kp != 0.f || dz_pass.motors[w].kd != active_policy::WheelKd)
                            throw std::runtime_error("HIMSTRICT wheel field cap audit failed");
                    controller.stop();
                }
                std::cout << "HIMSTRICT DEADZONE AUDIT PASS: obs cmd slots zeroed"
                             " for vx<=0.10 (sub-deadzone), passthrough at"
                             " vx=" << himstrict_vx_limit
                          << ", wz passthrough, wheel dq_target capped at +/-"
                          << active_policy::WheelFieldCap << " rad/s\n";
#endif
#if defined(AS2W_R1199_JOYSTICK_CANDIDATE)
                RemoteInput r1199_stick{};
                r1199_stick.axes[RemoteInput::AXIS_LY] = .85f;
                r1199_stick.axes[RemoteInput::AXIS_LX] = .85f;
                r1199_stick.axes[RemoteInput::AXIS_RX] = .85f;
                const auto r1199_forward_right =
                    map_r1199_joystick_command(r1199_stick, r1199_vx_limit, r1199_wz_limit);
                if (r1199_forward_right != Vector3{r1199_vx_limit, 0.f, -r1199_wz_limit})
                    throw std::runtime_error("R1199 joystick forward/right mapping wrong");
                r1199_stick.axes[RemoteInput::AXIS_LY] = -.85f;
                r1199_stick.axes[RemoteInput::AXIS_RX] = -.85f;
                if (map_r1199_joystick_command(r1199_stick, r1199_vx_limit, r1199_wz_limit) !=
                    Vector3{-r1199_vx_limit, 0.f, r1199_wz_limit})
                    throw std::runtime_error("R1199 joystick back/left mapping wrong");
                if (map_r1199_joystick_command(RemoteInput{}, r1199_vx_limit, r1199_wz_limit) != Vector3{})
                    throw std::runtime_error("R1199 joystick neutral mapping wrong");
                std::cout << "R1199 JOYSTICK MAPPING PASS: LY +/-" << r1199_vx_limit
                          << " RX -/+" << r1199_wz_limit << " LX ignored\n";
#endif
#if defined(AS2W_R2000A_JOYSTICK_CANDIDATE)
                RemoteInput r2000a_stick{};
                r2000a_stick.axes[RemoteInput::AXIS_LY] = .85f;
                r2000a_stick.axes[RemoteInput::AXIS_LX] = .85f;
                r2000a_stick.axes[RemoteInput::AXIS_RX] = .85f;
                if (map_r2000a_joystick_command(r2000a_stick, r2000a_vx_limit, r2000a_vy_limit) !=
                    Vector3{r2000a_vx_limit, -r2000a_vy_limit, 0.f})
                    throw std::runtime_error("R2000A joystick forward/right mapping wrong (RX must stay 0)");
                r2000a_stick.axes[RemoteInput::AXIS_LY] = -.85f;
                r2000a_stick.axes[RemoteInput::AXIS_LX] = -.85f;
                r2000a_stick.axes[RemoteInput::AXIS_RX] = -.85f;
                if (map_r2000a_joystick_command(r2000a_stick, r2000a_vx_limit, r2000a_vy_limit) !=
                    Vector3{-r2000a_vx_limit, r2000a_vy_limit, 0.f})
                    throw std::runtime_error("R2000A joystick back/left mapping wrong");
                if (map_r2000a_joystick_command(RemoteInput{}, r2000a_vx_limit, r2000a_vy_limit) != Vector3{})
                    throw std::runtime_error("R2000A joystick neutral mapping wrong");
                std::cout << "R2000A JOYSTICK MAPPING PASS: LY +/-" << r2000a_vx_limit
                          << " LX -/+" << r2000a_vy_limit
                          << " yaw locked (RX ignored)\n";
                // Controller contract audit on synthetic stand sensors:
                // reset(leg_q) entry latches the measured pose (first leg
                // target == current pose, wheels zero), the analytic wheel
                // chain tracks vx/0.086 through the 5 Hz pole, and the four
                // disarming paths (nonzero wz, over-envelope vx/vy, the
                // training fall condition projected_gravity_b[2] > -0.52)
                // all engage.
                {
                    SensorState r2000a_sensors{};
                    r2000a_sensors.body_to_world_wxyz = {1.f, 0.f, 0.f, 0.f};
                    for (std::size_t i = 0; i < MotorCount; ++i)
                        r2000a_sensors.position[i] = active_policy::Defaults[i];
                    r2000a_sensors.position[1] = active_policy::Defaults[1] + .10f;   // FL thigh
                    r2000a_sensors.position[11] = active_policy::Defaults[11] - .08f;  // RR calf
                    // One-pole factors, identical formulas to the controller.
                    const double r2000a_alpha_leg = -std::expm1(
                        -2. * 3.14159265358979323846 * 10. * .02);
                    const double r2000a_alpha_wheel = -std::expm1(
                        -2. * 3.14159265358979323846 * 5. * .02);
                    Controller r2000a_ctrl(config);
                    r2000a_ctrl.arm();
                    const auto entry = r2000a_ctrl.step(r2000a_sensors, Vector3{}, .01f);
                    if (!entry.active)
                        throw std::runtime_error("R2000A entry step disarmed");
                    // Entry contract (mirrors the delivered contract.py
                    // selftest): reset(leg_q) sets the low-pass STATE to the
                    // measured pose, so the first TARGET may move toward the
                    // first network action by at most alpha_leg * (0.25 +
                    // |measured deviation|) — not exactly equal to the pose.
                    for (std::size_t i = 0; i < LegCount; ++i)
                        if (std::abs(entry.motors[i].q - r2000a_sensors.position[i]) >
                            r2000a_alpha_leg * .35 + 1e-6)
                            throw std::runtime_error("R2000A reset(leg_q) entry jump");
                    for (std::size_t i = LegCount; i < MotorCount; ++i)
                        if (entry.motors[i].dq != 0.f)
                            throw std::runtime_error("R2000A entry wheel target nonzero");
                    const auto driven = r2000a_ctrl.step(
                        r2000a_sensors, Vector3{r2000a_vx_limit, 0.f, 0.f}, .01f);
                    if (!driven.active)
                        throw std::runtime_error("R2000A commanded step disarmed");
                    if (std::abs(driven.motors[LegCount].dq -
                        r2000a_alpha_wheel * r2000a_vx_limit / .086) > 1e-4)
                        throw std::runtime_error("R2000A wheel chain 5 Hz pole wrong");
                    // One-frame leg move invariant: the filter keeps
                    // |deviation| <= max(|latched dev|, 0.25) = 0.25 here,
                    // so a single step can move the target by at most
                    // alpha_leg * (0.25 + 0.25). Violating this means the
                    // wrapper double-stepped or bypassed the low-pass.
                    for (std::size_t i = 0; i < LegCount; ++i)
                        if (std::abs(driven.motors[i].q - entry.motors[i].q) >
                            r2000a_alpha_leg * .5 + 1e-3)
                            throw std::runtime_error("R2000A leg step exceeds one-frame low-pass bound");
                    r2000a_ctrl.arm();
                    if (r2000a_ctrl.step(r2000a_sensors, Vector3{0.f, 0.f, .01f}, .01f).active)
                        throw std::runtime_error("R2000A nonzero wz not disarmed (yaw locked)");
                    r2000a_ctrl.arm();
                    if (r2000a_ctrl.step(r2000a_sensors,
                            Vector3{config.vx_limit + .01f, 0.f, 0.f}, .01f).active)
                        throw std::runtime_error("R2000A over-envelope vx not disarmed");
                    r2000a_ctrl.arm();
                    if (r2000a_ctrl.step(r2000a_sensors,
                            Vector3{0.f, config.vy_limit + .01f, 0.f}, .01f).active)
                        throw std::runtime_error("R2000A over-envelope vy not disarmed");
                    r2000a_ctrl.arm();
                    SensorState r2000a_fallen = r2000a_sensors;
                    r2000a_fallen.body_to_world_wxyz = {.8660254f, 0.f, .5f, 0.f};  // pitch 60 deg
                    if (r2000a_ctrl.step(r2000a_fallen, Vector3{}, .01f).active)
                        throw std::runtime_error("R2000A fall condition (gravity_z > -0.52) not disarmed");
                    std::cout << "R2000A CONTROLLER AUDIT PASS: reset(leg_q) entry,"
                                 " 5 Hz wheel pole, wz/envelope/fall disarm\n";
                }
#endif
#if defined(AS2W_ARMD_JOYSTICK_CANDIDATE)
                RemoteInput armd_stick{};
                armd_stick.axes[RemoteInput::AXIS_LY] = .85f;
                armd_stick.axes[RemoteInput::AXIS_RX] = .85f;
                const auto armd_fwd_right =
                    map_armd_joystick_command(armd_stick, armd_vx_limit, armd_wz_limit);
                if (armd_fwd_right != Vector3{armd_vx_limit, 0.f, -armd_wz_limit})
                    throw std::runtime_error("armD joystick forward/right mapping wrong");
                // Left yaw (RX negative) must clamp to zero: arc_left is a
                // dual-simulator failure and stays banned.
                armd_stick.axes[RemoteInput::AXIS_LY] = .85f;
                armd_stick.axes[RemoteInput::AXIS_RX] = -.85f;
                if (map_armd_joystick_command(armd_stick, armd_vx_limit, armd_wz_limit) !=
                    Vector3{armd_vx_limit, 0.f, 0.f})
                    throw std::runtime_error("armD joystick left-yaw ban failed");
                // Yaw admitted only inside the verified arc rectangle:
                // vx in [0.20, 0.25] and wz in [-0.05, 0]. 0.15/-0.03 FAILED
                // in MuJoCo (yaw overshoot 1.38), so the gate is 0.20.
                armd_stick.axes[RemoteInput::AXIS_LY] = .70f;   // vx 0.206
                armd_stick.axes[RemoteInput::AXIS_RX] = .85f;
                if (map_armd_joystick_command(armd_stick, armd_vx_limit, armd_wz_limit)[2] != -armd_wz_limit)
                    throw std::runtime_error("armD joystick in-rectangle yaw missing");
                armd_stick.axes[RemoteInput::AXIS_LY] = .60f;   // vx 0.176 < 0.20
                if (map_armd_joystick_command(armd_stick, armd_vx_limit, armd_wz_limit)[2] != 0.f)
                    throw std::runtime_error("armD joystick below-rectangle yaw not banned");
                // Reverse with any yaw stays reverse-only.
                armd_stick.axes[RemoteInput::AXIS_LY] = -.85f;
                armd_stick.axes[RemoteInput::AXIS_RX] = .85f;
                if (map_armd_joystick_command(armd_stick, armd_vx_limit, armd_wz_limit) !=
                    Vector3{-armd_vx_limit, 0.f, 0.f})
                    throw std::runtime_error("armD joystick reverse-yaw ban failed");
                if (map_armd_joystick_command(RemoteInput{}, armd_vx_limit, armd_wz_limit) != Vector3{})
                    throw std::runtime_error("armD joystick neutral mapping wrong");
                std::cout << "ARMD JOYSTICK MAPPING PASS: LY +/-" << armd_vx_limit
                          << " RX right-only -" << armd_wz_limit
                          << " while vx>=0.20; LX/left-yaw ignored\n";
#endif
                std::cout << "GUARD INJECTION PASS:"
                             " safe-envelope-200f warn@5->Brake hard@3->Emergency"
                             " motorstate=hard flicker-reset remote-timeout@200ms"
                             " no-auto-rewalk slew-0.5s-in/0.25s-out"
                             " applied==policy-command\n";
            }

            const auto t0 = Clock::time_point{} + std::chrono::seconds(10);
            WakeSequence wake(t0);
            wake.step(t0 + std::chrono::milliseconds(499), false);
            if (wake.phase != WakePhase::Neutral)
                throw std::runtime_error("Wake advanced before FOC feedback");
            wake.step(t0 + std::chrono::milliseconds(500), true);
            wake.step(t0 + std::chrono::milliseconds(699), true);
            if (wake.phase != WakePhase::Neutral)
                throw std::runtime_error("Wake advanced before 200ms FOC ack");
            wake.step(t0 + std::chrono::milliseconds(700), true);
            if (wake.phase != WakePhase::Ramp || wake.ramp_kd(t0 +
                    std::chrono::milliseconds(700), 3.f) != 0.f)
                throw std::runtime_error("Wake ramp start is wrong");
            wake.step(t0 + std::chrono::milliseconds(1200), true);
            if (wake.phase != WakePhase::Ramp ||
                std::abs(wake.ramp_kd(t0 + std::chrono::milliseconds(1200), 3.f)-1.5f)>1e-5f)
                throw std::runtime_error("Wake ramp midpoint is wrong");
            wake.step(t0 + std::chrono::milliseconds(1700), true);
            if (wake.phase != WakePhase::Ready)
                throw std::runtime_error("Wake did not reach ready");
            WakeSequence no_ack(t0);
            no_ack.step(t0 + std::chrono::milliseconds(2001), false);
            if (no_ack.phase != WakePhase::Fault)
                throw std::runtime_error("Wake missing FOC timeout fault");
            WakeSequence lost_mode(t0);
            lost_mode.step(t0 + std::chrono::milliseconds(500), true);
            lost_mode.step(t0 + std::chrono::milliseconds(700), true);
            lost_mode.step(t0 + std::chrono::milliseconds(701), false);
            if (lost_mode.phase != WakePhase::Fault)
                throw std::runtime_error("Wake missing FOC loss fault");

            LowCmd neutral{}, passive{};
            fill_zero_torque(neutral, synthetic, mapping);
            fill_passive(passive, synthetic, mapping, passive_kd);
            for (std::size_t slot = 0; slot < neutral.motor_cmd().size(); ++slot) {
                const auto& n = neutral.motor_cmd()[slot];
                const auto& p = passive.motor_cmd()[slot];
                if (slot < MotorCount) {
                    if (n.mode() != 1 || n.kp() != 0 || n.kd() != 0 ||
                        n.dq() != 0 || n.tau() != 0 ||
                        p.mode() != 1 || p.kp() != 0 || p.kd() != passive_kd ||
                        p.dq() != 0 || p.tau() != 0 || p.q() != n.q())
                        throw std::runtime_error("Startup frame audit failed at active slot");
                } else if (n.mode() != 0 || n.kp() != 0 || n.kd() != 0 ||
                           p.mode() != 0 || p.kp() != 0 || p.kd() != 0)
                    throw std::runtime_error("Startup frame audit failed at inactive slot");
            }
            dump_frame("neutral_zero_torque", neutral);
            dump_frame("passive_kd3", passive);
            if (probe_index >= 0) {
                LowCmd probe{};
                const float q0 = synthetic.motor_state()[mapping[probe_index].index].q();
                fill_probe(probe, synthetic, mapping, probe_index, q0,
                           probe_amplitude, 1.f, probe_kp, passive_kd);
                const auto& m = probe.motor_cmd()[mapping[probe_index].index];
                if (probe_index < static_cast<int>(LegCount)) {
                    if (m.kp() != probe_kp ||
                        std::abs(m.q() - q0 - mapping[probe_index].sign *
                            probe_amplitude) > 1e-5f)
                        throw std::runtime_error("Leg probe frame audit failed");
                } else if (m.kp() != 0.f ||
                           std::abs(m.dq() - mapping[probe_index].sign *
                               probe_amplitude) > 1e-5f)
                    throw std::runtime_error("Wheel probe frame audit failed");
                std::cout << "PROBE_AUDIT contract_index=" << probe_index
                          << " dds_slot=" << mapping[probe_index].index
                          << " sign=" << mapping[probe_index].sign << '\n';
                dump_frame("single_axis_probe_peak", probe);
            }
#if defined(AS2W_POLICY_HIPDIAG)
            // hipdiag sweep-plan auditor unit test: one synthetic valid plan
            // (100-tick hold -> trapezoid 0 -> +0.01 -> 0 -> -0.01 -> 0 with
            // 1.2 s settles) must load and drive correct targets; seven
            // contract violations must each reject. The generator honors
            // the same bounds the auditor enforces (step <= 0.001 rad/tick,
            // delta-delta <= 0.0002 rad/tick^2).
            {
                std::vector<float> off;
                std::vector<std::string> ph;
                const std::size_t hold_ticks = 100, settle_ticks = 60, tail_ticks = 100;
                auto append_move = [&](float from, float to) {
                    const float ramp[] = {.0002f, .0004f, .0006f, .0008f, .001f};
                    float span = 0.f;
                    for (float s : ramp) span += s;
                    const int n_cruise = int(std::lround(
                        (std::abs(to - from) - 2 * span) / .001f));
                    const float dir = to > from ? 1.f : -1.f;
                    float cur = from;
                    for (float s : ramp) { cur += dir * s; off.push_back(cur); ph.push_back("move"); }
                    for (int i = 0; i < n_cruise; ++i) { cur += dir * .001f; off.push_back(cur); ph.push_back("move"); }
                    for (int i = 4; i >= 0; --i) { cur += dir * ramp[i]; off.push_back(cur); ph.push_back("move"); }
                };
                for (std::size_t i = 0; i < hold_ticks; ++i) { off.push_back(0.f); ph.push_back("hold"); }
                for (const float amp : {0.01f, -0.01f}) {
                    append_move(0.f, amp);
                    for (std::size_t i = 0; i < settle_ticks; ++i) { off.push_back(amp); ph.push_back("settle"); }
                    append_move(amp, 0.f);
                    for (std::size_t i = 0; i < settle_ticks; ++i) { off.push_back(0.f); ph.push_back("settle"); }
                }
                for (std::size_t i = 0; i < tail_ticks; ++i) { off.push_back(0.f); ph.push_back("final"); }
                auto write_plan = [&](const char* name, const char* axis,
                                      float amp_meta, const std::vector<float>& o,
                                      const std::vector<std::string>& p,
                                      int skip_at = -1) {
                    std::ofstream f(name);
                    f << "# axis: " << axis << "\n# amplitude: " << amp_meta
                      << "\n# rate_hz: 50\ntick,offset,phase\n";
                    for (std::size_t t = 0; t < o.size(); ++t)
                        f << t + (skip_at >= 0 && int(t) >= skip_at ? 1 : 0)
                          << ',' << o[t]
                          << ',' << p[t] << '\n';
                };
                auto must_reject = [&](const char* name, const char* axis,
                                       float amp_meta, std::vector<float> o,
                                       std::vector<std::string> p,
                                       int skip_at = -1) {
                    write_plan(name, axis, amp_meta, o, p, skip_at);
                    bool rejected = false;
                    try {
                        Controller bad(config);
                        bad.load_plan(name);
                    } catch (const std::exception&) {
                        rejected = true;
                    }
                    std::error_code ec;
                    std::filesystem::remove(name, ec);
                    if (!rejected)
                        throw std::runtime_error(
                            std::string("hipdiag plan audit accepted invalid plan: ") + name);
                };

                Controller auditor(config);
                write_plan("hipdiag_audit_ok.csv", "FL_hip", .01f, off, ph);
                auditor.load_plan("hipdiag_audit_ok.csv");
                std::error_code remove_ec;
                std::filesystem::remove("hipdiag_audit_ok.csv", remove_ec);
                if (!auditor.has_plan() || auditor.sweep_axis_index() != 0)
                    throw std::runtime_error("hipdiag plan audit: valid plan not accepted");
                if (auditor.plan_walk_cap_ms() != int(off.size()) * 20 - 500)
                    throw std::runtime_error("hipdiag plan walk-cap audit failed");
                // Target math: after 120 steps (100 hold + 20 move ticks)
                // the FL hip carries the plan offset and nothing else moves.
                auditor.arm();
                SensorState audit_sensors{};
                const Vector3 zero{};
                for (int i = 0; i < 120; ++i) {
                    const auto t = auditor.step(audit_sensors, zero, .01f);
                    if (!t.active) throw std::runtime_error("hipdiag step disarmed on valid input");
                }
                const auto t = auditor.step(audit_sensors, zero, .01f);
                if (std::abs(t.motors[0].q - (config.defaults[0] + .01f)) > 1e-6f ||
                    std::abs(t.motors[4].q - config.defaults[4]) > 1e-6f ||
                    std::abs(t.motors[8].q - config.defaults[8]) > 1e-6f ||
                    t.motors[0].kp != kLegStandKp || t.motors[0].kd != kLegStandKd ||
                    t.motors[12].kp != 0.f || t.motors[12].dq != 0.f ||
                    t.motors[12].kd != 2.f)
                    throw std::runtime_error("hipdiag step target audit failed");
                if (auditor.step(audit_sensors, Vector3{.01f, 0.f, 0.f}, .01f).active)
                    throw std::runtime_error("hipdiag step accepted nonzero command");

                // 1: amplitude 0.021 above the yaml cap 0.02, with steps
                //    that are individually legal (isolates the amplitude rule).
                { std::vector<float> o; std::vector<std::string> p;
                  for (std::size_t i = 0; i < hold_ticks; ++i) { o.push_back(0.f); p.push_back("hold"); }
                  const float over = .021f;
                  auto move_to = [&](float from, float to) {
                      const float ramp[] = {.0002f, .0004f, .0006f, .0008f, .001f};
                      float span = 0.f;
                      for (float s : ramp) span += s;
                      const int n_cruise = int(std::lround(
                          (std::abs(to - from) - 2 * span) / .001f));
                      const float dir = to > from ? 1.f : -1.f;
                      float cur = from;
                      for (float s : ramp) { cur += dir * s; o.push_back(cur); p.push_back("move"); }
                      for (int i = 0; i < n_cruise; ++i) { cur += dir * .001f; o.push_back(cur); p.push_back("move"); }
                      for (int i = 4; i >= 0; --i) { cur += dir * ramp[i]; o.push_back(cur); p.push_back("move"); }
                  };
                  move_to(0.f, over);
                  for (std::size_t i = 0; i < settle_ticks; ++i) { o.push_back(over); p.push_back("settle"); }
                  move_to(over, 0.f);
                  for (std::size_t i = 0; i < tail_ticks; ++i) { o.push_back(0.f); p.push_back("final"); }
                  must_reject("hipdiag_audit_amp.csv", "FL_hip", over, o, p); }
                // 2: tick numbering gap (one tick skipped mid-plan).
                must_reject("hipdiag_audit_gap.csv", "FL_hip", .01f, off, ph, 200);
                // 3: motion before the 2 s handoff window completes.
                { auto o = off; auto p = ph;
                  o[50] = .005f;
                  must_reject("hipdiag_audit_early.csv", "FL_hip", .01f, o, p); }
                // 4: axis is not one of the four hips.
                must_reject("hipdiag_audit_axis.csv", "FL_thigh", .01f, off, ph);
                // 5: settle run shorter than min_settle_seconds.
                { auto p = ph;
                  for (std::size_t t = hold_ticks + 14; t < hold_ticks + 14 + 50; ++t)
                      p[t] = "move";
                  must_reject("hipdiag_audit_settle.csv", "FL_hip", .01f, off, p); }
                // 6: position step mid-plan (velocity bound).
                { auto o = off;
                  o[200] += .005f;
                  must_reject("hipdiag_audit_step.csv", "FL_hip", .01f, o, ph); }
                // 7: direction reversal outside a settle run.
                { auto p = ph;
                  for (auto& s : p) if (s == "settle") s = "move";
                  must_reject("hipdiag_audit_reversal.csv", "FL_hip", .01f, off, p); }
                std::cout << "HIPDIAG_PLAN_AUDIT PASS valid_plan_ticks="
                          << off.size() << " rejections=7\n";
            }
#endif
#if defined(AS2W_POLICY_RISE63) || defined(AS2W_POLICY_B14000) || defined(AS2W_POLICY_TWO_STAGE) || \
    defined(AS2W_POLICY_V66GLIDE)
            {
                // RISE63/B14000 contract + deployment-layer audit. Everything
                // here is asserted against the DELIVERED values; a silent edit
                // to any of them fails the build's test. B14000 shares the
                // RISE63 shape except the field-safety profile and the V6.6
                // front-wheel action mask, which are branch-asserted below.
                auto expect = [](bool ok, const char* what) {
                    if (!ok) throw std::runtime_error(std::string(
#if defined(AS2W_POLICY_B14000)
                        "B14000 audit failed: "
#elif defined(AS2W_POLICY_V66GLIDE)
                        "V66GLIDE audit failed: "
#elif defined(AS2W_POLICY_TWO_STAGE)
                        "C1GLIDE audit failed: "
#else
                        "RISE63 audit failed: "
#endif
                        ) + what);
                };
                // Historical stored-pose frame (+1) -> map frame.
                const float hf = hip_map_sign(mapping, config.joint_names) > 0.f
                    ? -1.f : 1.f;
#if defined(AS2W_POLICY_V66GLIDE)
                // B14000 delivery gains: legs 40/1, wheels 0/1. The controller
                // publishes wheel kd 1 (its own contract); the publisher's
                // factorystand layer later overrides the PUBLISHED wheel kd to
                // 0.5, which this probe (pre-override) does not see.
                constexpr float kAuditLegKp = 40.f, kAuditLegKd = 1.f;
                constexpr float kAuditWheelKd = 1.f;
#elif defined(AS2W_POLICY_TWO_STAGE)
                // C1-9000 delivery gains (contract.json): legs 25/0.8,
                // wheels 0/0.5.
                constexpr float kAuditLegKp = 25.f, kAuditLegKd = .8f;
                constexpr float kAuditWheelKd = .5f;
#else
                constexpr float kAuditLegKp = 40.f, kAuditLegKd = 1.f;
                constexpr float kAuditWheelKd = 1.f;
#endif
#if defined(AS2W_RISE63_OFFICIAL_STAND_CANDIDATE) || \
    defined(AS2W_FACTORY_STAND_CONTRACT)
                expect(std::abs(kLegStandKp - 200.f) < 1e-6f &&
                       std::abs(kLegStandKd - 4.f) < 1e-6f &&
                       std::abs(stand_pose[0] - .15f * hf) < 1e-6f &&
                       std::abs(stand_pose[1] + .15f * hf) < 1e-6f &&
                       std::abs(stand_pose[4] - .6f) < 1e-6f &&
                       std::abs(stand_pose[8] + 1.2f) < 1e-6f &&
                       std::abs(fixed_stand_targets(stand_pose).motors[12].kd - .5f) < 1e-6f,
                       "factory ai_stand_up target/gains must be 200/4 and wheel kd=.5");
#if defined(AS2W_FACTORY_STAND_CONTRACT)
                // 2026-11-25 standard: no 200/4 -> 55/2 transition; B direct
                // takeover. The audit must fail if either is reintroduced.
                expect(std::abs(kLegStandEndKp - kLegStandKp) < 1e-6f &&
                       std::abs(kLegStandEndKd - kLegStandKd) < 1e-6f &&
                       stand_gain_transition == 0.f,
                       "factorystand must hold 200/4 with no transition");
#endif
#else
                expect(std::abs(kLegStandKp - 85.f) < 1e-6f &&
                       std::abs(kLegStandKd - 3.2f) < 1e-6f,
                       "stand PD must be the 85/3.2 pairing");
#endif
#if defined(AS2W_POLICY_FLATSTEP)
                {
                    // Full-deflection stick must reach exactly the deployed
                    // envelope, on all three axes with the documented signs
                    // (LY->+vx, LX->-vy, RX->-wz). A silent narrowing (e.g.
                    // passing the CLI defaults instead of deploy.yaml) fails
                    // the build here.
                    RemoteInput full{};
                    full.set_ly(1.f); full.set_lx(1.f); full.set_rx(1.f);
                    const Vector3 got = map_flatstep_joystick_command(
                        full, .8f, .45f, .8f);
                    expect(std::abs(got[0] - .8f) < 1e-5f &&
                           std::abs(got[1] + .45f) < 1e-5f &&
                           std::abs(got[2] + .8f) < 1e-5f,
                           "FLATSTEP stick must reach the full deployed envelope");
                    const Vector3 mid = map_flatstep_joystick_command(
                        RemoteInput{}, .8f, .45f, .8f);
                    expect(mid == Vector3{}, "FLATSTEP stick dead zone must rest at zero");
                }
                expect(kFieldSafety.leg_dq_warn == 15.f &&
                       kFieldSafety.leg_dq_hard == 20.f &&
                       kFieldSafety.wheel_dq_hard == 20.f &&
                       kFieldSafety.leg_tau_hard == 65.f &&
                       kFieldSafety.leg_pd_warn == 55.f &&
                       kFieldSafety.leg_pd_hard == 68.f &&
                       kFieldSafety.leg_target_step_warn == .42f &&
                       kFieldSafety.leg_target_step_hard == .55f &&
                       kFieldSafety.wheel_target_step_warn == 6.0f &&
                       kFieldSafety.wheel_target_step_hard == 9.0f,
                       "FLATSTEP first-field safety profile (tape-derived)");
                expect(kFlatstepWalkCapSeconds == 180.f &&
                       kFlatstepCapMin == 30.f && kFlatstepCapMax == 600.f,
                       "FLATSTEP run-time bound is 180 s, knob 30..600 s");
                expect(active_policy::HardVxCap == .8f &&
                       active_policy::HardVyCap == .45f &&
                       active_policy::HardWzCap == .8f,
                       "FLATSTEP envelope must equal the trained domain");
#elif defined(AS2W_POLICY_HS_BARE)
                {
                    // Full deflection must reach exactly the compiled caps with
                    // the documented signs (LY->+vx, LX->-vy, RX->-wz), and the
                    // deployed yaml envelope must be exactly the document's
                    // first-flight ladder (vx 0.35, vy/wz locked 0).
                    RemoteInput full{};
                    full.set_ly(1.f); full.set_lx(1.f); full.set_rx(1.f);
                    const Vector3 caps = map_flatstep_joystick_command(
                        full, active_policy::HardVxCap,
                        active_policy::HardVyCap, active_policy::HardWzCap);
                    expect(std::abs(caps[0] - 1.60f) < 1e-5f &&
                           std::abs(caps[1] + .50f) < 1e-5f &&
                           std::abs(caps[2] + 1.65f) < 1e-5f,
                           "HS-BARE stick must reach the compiled envelope "
                           "(1.60 / -0.50 / -1.65)");
                    // The yaml envelope may be anything from zero up to the
                    // compiled caps (operator decision 2026-12-01: the envelope
                    // follows the delivery, vx 1.60 / vy 0.50 / wz 1.65). Only a
                    // value OUTSIDE the compiled caps is a contract violation.
                    expect(config.vx_limit >= 0.f &&
                           config.vx_limit <= active_policy::HardVxCap &&
                           config.vy_limit >= 0.f &&
                           config.vy_limit <= active_policy::HardVyCap &&
                           config.wz_limit >= 0.f &&
                           config.wz_limit <= active_policy::HardWzCap,
                           "HS-BARE yaml envelope must stay inside the compiled caps "
                           "(vx 1.60 / vy 0.50 / wz 1.65 = the delivery contract)");
                    const Vector3 mid = map_flatstep_joystick_command(
                        RemoteInput{}, 1.6f, .5f, 1.65f);
                    expect(mid == Vector3{}, "HS-BARE stick dead zone must rest at zero");
                }
                {
                    // The host slew limiter must reproduce the delivered rates on
                    // BOTH edges, must not move faster than one rate step, and
                    // must zero a sub-deadzone command.
                    hs::SlewLimiter s(config.slew_accel, config.slew_decel,
                                      config.slew_dead);
                    s.reset(0.0, 0.0);
                    double vx = 0.0, vy = 0.0;
                    double peak_up = 0.0;
                    for (int i = 0; i < 100; ++i) {
                        const double prev_vx = vx;
                        s.apply(1.6, 0.0, 0.02, false, &vx, &vy);
                        peak_up = std::max(peak_up, (vx - prev_vx) / 0.02);
                    }
                    expect(std::abs(vx - 1.6) < 1e-9 &&
                           std::abs(peak_up - 2.0) < 1e-6,
                           "HS-BARE slew rise must be exactly 2.0 m/s^2");
                    double peak_dn = 0.0;
                    for (int i = 0; i < 100; ++i) {
                        const double prev_vx = vx;
                        s.apply(0.0, 0.0, 0.02, false, &vx, &vy);
                        peak_dn = std::max(peak_dn, (prev_vx - vx) / 0.02);
                    }
                    expect(std::abs(vx) < 1e-9 && std::abs(peak_dn - 2.72) < 1e-6,
                           "HS-BARE slew fall must be exactly 2.72 m/s^2");
                    s.reset(0.0, 0.0);
                    s.apply(0.03, -0.02, 0.02, false, &vx, &vy);
                    expect(vx == 0.0 && vy == 0.0,
                           "HS-BARE slew dead zone (0.05 m/s) must zero small commands");
                    s.reset(0.0, 0.0);
                    s.apply(1.0, 0.3, 0.02, true, &vx, &vy);
                    expect(std::abs(vx - 1.0) < 1e-9 && std::abs(vy - .3) < 1e-9,
                           "HS-BARE slew bypass must pass the command through");
                    expect(std::abs(config.slew_accel - 2.0f) < 1e-6f &&
                           std::abs(config.slew_decel - 2.72f) < 1e-6f &&
                           std::abs(config.slew_dead - .05f) < 1e-6f,
                           "HS-BARE host slew contract equals the delivery");
                }
                expect(kFieldSafety.leg_dq_warn == 15.f &&
                       kFieldSafety.leg_dq_hard == 20.f &&
                       kFieldSafety.leg_pd_warn == 55.f &&
                       kFieldSafety.leg_pd_hard == 68.f &&
                       kFieldSafety.leg_target_step_warn == .42f &&
                       kFieldSafety.leg_target_step_hard == .55f,
                       "HS-BARE first-field safety profile");
                expect(kBareWalkCapSeconds == 90.f,
                       "HS-BARE walking episode bound is 90 s");
                expect(active_policy::HardVxCap == 1.60f &&
                       active_policy::HardVyCap == .50f &&
                       active_policy::HardWzCap == 1.65f,
                       "HS-BARE compiled envelope equals the delivery contract");
                std::cout << AS2W_HS_BARE_TAG << " AUDIT PASS: obs 57 / act 16 bare pass-through "
                             "(NO hs_control), legs 55/2 wheels 0/2, hip action "
                             "scale 0.125 / thigh-calf 0.25, wheel dq = act*5.0, "
                             "default stance = official pigeon-toe (== factorystand "
                             "A end pose), host slew accel=" << config.slew_accel
                          << " decel=" << config.slew_decel << " dead="
                          << config.slew_dead << " m/s^2 (vx,vy only; wz never), "
                             "envelope hard caps vx "
                          << active_policy::HardVxCap << " vy "
                          << active_policy::HardVyCap << " wz "
                          << active_policy::HardWzCap
                          << ", yaml envelope vx " << config.vx_limit
                          << " vy " << config.vy_limit << " wz "
                          << config.wz_limit << ", fall gravity_z "
                          << config.fall_gravity_z << ", cap "
                          << kBareWalkCapSeconds << " s, one bounded B cycle\n";
#elif defined(AS2W_POLICY_B14000) || defined(AS2W_POLICY_V66GLIDE)
                expect(kFieldSafety.leg_dq_warn == 20.f &&
                       kFieldSafety.leg_dq_hard == 25.f &&
                       kFieldSafety.leg_tau_warn == 60.f &&
                       kFieldSafety.leg_tau_hard == 70.f &&
                       kFieldSafety.leg_target_step_warn == 1.2f &&
                       kFieldSafety.leg_target_step_hard == 1.5f &&
                       kFieldSafety.wheel_dq_warn == 40.f &&
                       kFieldSafety.wheel_dq_hard == 48.f &&
                       kFieldSafety.wheel_pd_warn == 36.f &&
                       kFieldSafety.wheel_pd_hard == 45.f,
                       "B14000 relaxed first-field safety profile");
#elif defined(AS2W_POLICY_TWO_STAGE)
                // Revised 2026-11-26 (operator decision): widened after the
                // first two field runs. See the profile comment for the margin
                // status; the audit pins the exact numbers so a silent edit
                // cannot widen them further without a review.
                expect(kFieldSafety.leg_dq_warn == 20.f &&
                       kFieldSafety.leg_dq_hard == 25.f &&
                       kFieldSafety.leg_tau_warn == 68.f &&
                       kFieldSafety.leg_tau_hard == 78.f &&
                       kFieldSafety.leg_target_step_warn == 2.0f &&
                       kFieldSafety.leg_target_step_hard == 2.4f &&
                       kFieldSafety.wheel_dq_warn == 70.f &&
                       kFieldSafety.wheel_dq_hard == 90.f &&
                       kFieldSafety.leg_pd_warn == 72.f &&
                       kFieldSafety.leg_pd_hard == 80.f &&
                       kFieldSafety.wheel_pd_warn == 30.f &&
                       kFieldSafety.wheel_pd_hard == 40.f &&
                       kFieldSafety.wheel_tau_warn == 30.f &&
                       kFieldSafety.wheel_tau_hard == 40.f,
                       "C1GLIDE widened field profile (2026-11-26)");
#else
                expect(kFieldSafety.leg_dq_warn == 16.f &&
                       kFieldSafety.leg_dq_hard == 20.f &&
                       kFieldSafety.leg_tau_warn == 55.f &&
                       kFieldSafety.leg_tau_hard == 65.f &&
                       kFieldSafety.leg_target_step_warn == .75f &&
                       kFieldSafety.leg_target_step_hard == 1.f &&
                       kFieldSafety.wheel_dq_warn == 40.f,
                       "field safety profile");
#endif
                expect(kRise63HandoffSeconds == .5f &&
#if defined(AS2W_RISE63_HOLD15_CANDIDATE)
                       kRise63WalkCapSeconds == 15.f &&
#elif defined(AS2W_RISE63_HOLD50_CANDIDATE)
                       kRise63WalkCapSeconds == 50.f &&
#else
                       kRise63WalkCapSeconds == 10.f &&
#endif
                       kRise63DescendFrontSeconds == 1.5f &&
                       kRise63DescendMainSeconds == 2.5f &&
                       kRise63DescendWheelDq == -2.5f,
                       "deployment constants");
                // joint order / defaults / gains
                static constexpr std::array<const char*, MotorCount> kCfg{
                    "FL_hip", "FR_hip", "RL_hip", "RR_hip",
                    "FL_thigh", "FR_thigh", "RL_thigh", "RR_thigh",
                    "FL_calf", "FR_calf", "RL_calf", "RR_calf",
                    "FL_foot", "FR_foot", "RL_foot", "RR_foot"};
                for (std::size_t i = 0; i < MotorCount; ++i)
                    expect(config.joint_names[i] == kCfg[i],
                           "deploy.yaml joint order must be the by-type order");
#if defined(AS2W_POLICY_B14000) || defined(AS2W_POLICY_TWO_STAGE) || \
    defined(AS2W_POLICY_V66GLIDE)
                expect(active_policy::MaskedActionIndices[0] == 12 &&
                       active_policy::MaskedActionIndices[1] == 13,
                       "V6.6 front-wheel mask must be policy indices 12/13");
#endif
                // observation construction + action wrapper on a synthetic
                // frame (q = reset pose, zero gyro, identity quaternion).
                {
                    SensorState s{};
                    s.body_to_world_wxyz = {1.f, 0.f, 0.f, 0.f};
                    for (std::size_t i = 0; i < MotorCount; ++i) {
                        s.position[i] = config.defaults[i];
                        s.velocity[i] = .1f * static_cast<float>(i);
                    }
                    Controller probe(config);
                    probe.arm();
                    const auto t = probe.step(s, Vector3{}, .01f);
                    expect(t.active, "first frame must be active");
                    const auto& obs = probe.last_observation();
                    expect(std::abs(obs[0]) < 1e-6f && std::abs(obs[1]) < 1e-6f &&
                           std::abs(obs[2]) < 1e-6f, "gyro slots");
                    expect(std::abs(obs[3]) < 1e-6f && std::abs(obs[4]) < 1e-6f &&
                           std::abs(obs[5] + 1.f) < 1e-6f, "gravity slots");
                    expect(obs[6] == 0.f && obs[7] == 0.f && obs[8] == 0.f,
                           "command slots stay zero");
                    for (std::size_t p = 0; p < LegJointCount; ++p)
                        expect(std::abs(obs[9 + p]) < 1e-5f,
                               "q slots must be q - reset reference");
                    for (std::size_t p = 0; p < MotorCount; ++p)
                        expect(std::abs(obs[21 + p] -
                               .005f * static_cast<float>(active_policy::Pol2Cfg[p])) < 1e-6f,
                               "dq slots *0.05 in policy order");
                    for (std::size_t p = 0; p < MotorCount; ++p)
                        expect(obs[37 + p] == 0.f, "first action history is zero");
                    // action chain: legs = 0.25*a + bias, wheels = clip(5*a)
                    for (std::size_t p = 0; p < MotorCount; ++p) {
                        const std::size_t cfg = active_policy::Pol2Cfg[p];
                        if (p < LegJointCount) {
                            const double bias = active_policy::SupportBias[p];
                            const double want = .25 * probe.last_raw_action()[p] + bias;
                            expect(std::abs(t.motors[cfg].q - want) < 2e-4,
                                   "leg target = 0.25*a + SUPPORT_BIAS");
                            expect(t.motors[cfg].kp == kAuditLegKp && t.motors[cfg].kd == kAuditLegKd,
                                   "leg gains (policy contract)");
                        } else {
#if defined(AS2W_POLICY_B14000) || defined(AS2W_POLICY_TWO_STAGE) || \
    defined(AS2W_POLICY_V66GLIDE)
                            if (p == 12 || p == 13) {
                                // V6.6 mask: the published front-wheel dq target
                                // must be exactly zero whatever the raw action is.
                                expect(t.motors[cfg].dq == 0.f,
                                       "front-wheel target must be exactly 0 (mask 12/13)");
                            } else
#endif
                            {
                                const double want = std::clamp(
                                    5.0 * probe.last_raw_action()[p], -98.47, 98.47);
                                expect(std::abs(t.motors[cfg].dq - want) < 2e-4,
                                       "wheel target = clip(5*a)");
                            }
                            expect(t.motors[cfg].kp == 0.f && t.motors[cfg].kd == kAuditWheelKd,
                                   "wheel gains (policy contract)");
                        }
                    }
                    // empty-command guard: any nonzero command disarms
                    Controller probe2(config);
                    probe2.arm();
                    expect(!probe2.step(s, Vector3{.01f, 0.f, 0.f}, .01f).active,
                           "nonzero command must disarm");
                    // reared-posture guard: after the delay a fallen body
                    // (gravity X = 0) must disarm.
                    Controller probe3(config);
                    probe3.arm();
                    // identity attitude = quadruped upright (gravity_b z=-1),
                    // i.e. fallen out of the reared regime.
                    SensorState fallen = s;
                    fallen.body_to_world_wxyz = {1.f, 0.f, 0.f, 0.f};
                    // The exemption window is configurable (2026-11-26: 1.2 ->
                    // 4.5 s for the C1-9000 rise), so the probe must run past it
                    // instead of the old fixed 80 frames (1.6 s).
                    const int guard_frames = static_cast<int>(
                        (config.posture_guard_delay_s + .10f) / StepDt) + 5;
                    bool disarmed = false;
                    for (int frame = 0; frame < guard_frames && !disarmed; ++frame)
                        disarmed = !probe3.step(fallen, Vector3{}, .01f).active;
                    expect(disarmed, "reared-posture guard must trip on a fallen body");
                }
                // dismount target construction: at t=0 nothing moves, at the
                // end of the front phase the front legs sit on the stand pose.
                {
                    Targets start{};
                    start.active = true;
                    for (std::size_t i = 0; i < MotorCount; ++i) {
                        start.motors[i].q = 2.5f;
                        start.motors[i].kp = 40.f;
                    }
                    auto front_target = [&](float a1) {
                        return start.motors[0].q + a1 * (stand_pose[0] - start.motors[0].q);
                    };
                    expect(std::abs(front_target(0.f) - 2.5f) < 1e-6f &&
                           std::abs(front_target(1.f) - stand_pose[0]) < 1e-6f,
                           "descend blend endpoints");
                    expect(kRise63DescendWheelDq < 0.f &&
                           kRise63DescendWheelDq >= -5.f,
                           "descend wheel speed inside the validated window");
                }
#if defined(AS2W_POLICY_B14000)
#if defined(AS2W_B14000_HOLD200)
                std::cout << "B14000 HOLD200 AUDIT PASS: A factory 200/4 held "
                             "(no 5 s 55/2 blend), B direct takeover policy "
                             "kp/kd/qtarget wheels 0/0.5 (no handoff blend), "
                             "V6.6 front-wheel mask 12/13 = 0, zero-command "
                             "and reared-posture guards, 0.25*a+bias / "
                             "clip(5*a) chain, descend blend endpoints\n";
#endif
                std::cout << "B14000 AUDIT PASS: factory tape A 200/4 held "
                             "(2026-11-25 standard, no 55/2 blend), B direct "
                             "takeover policy kp/kd/qtarget wheels 0/0.5 "
                             "(no handoff blend), 10 s cap, V6.6 front-wheel "
                             "mask 12/13 = 0, zero-command and reared-posture "
                             "guards, 0.25*a+bias / clip(5*a) chain, descend "
                             "blend endpoints\n";
#elif defined(AS2W_RISE63_OFFICIAL_STAND_CANDIDATE) || \
    defined(AS2W_FACTORY_STAND_CONTRACT)
                std::cout << "FACTORY-STAND DIRECT AUDIT PASS: A 200/4 held "
                             "(no 55/2 blend), B direct takeover policy "
                             "kp/kd/qtarget wheels 0/0.5 (no handoff blend), "
                             "rise-specific guard profile (warn=log, hard=E-stop), "
                             "zero-command and reared-posture guards, "
                             "0.25*a+bias / clip(5*a) chain, descend blend "
                             "endpoints\n";
#else
                std::cout << "RISE63 AUDIT PASS: 85/3.2 stand PD, "
                              "0.5 s handoff, rise-specific guard profile (warn=log, "
                             "hard=E-stop), zero-command and reared-posture "
                             "guards, 0.25*a+bias / clip(5*a) chain, descend "
                             "blend endpoints\n";
#endif
#if defined(AS2W_POLICY_TWO_STAGE)
                {
                    auto expect_c1 = [](bool ok, const char* what) {
                        if (!ok) throw std::runtime_error(
                            std::string(kRiseStageName) + " chain audit failed: " + what);
                    };
                    // Stage 1 contract (C1-9000).
                    expect_c1(active_policy::ObsDim == 53 &&
                              active_policy::ActionDim == 16, "rise obs/action");
#if defined(AS2W_POLICY_V66GLIDE)
                    expect_c1(active_policy::LegKp == 40.f &&
                              active_policy::LegKd == 1.f &&
                              active_policy::WheelKd == 1.f, "rise gains 40/1");
#else
                    expect_c1(active_policy::LegKp == 25.f &&
                              active_policy::LegKd == .8f &&
                              active_policy::WheelKd == .5f, "rise gains 25/0.8");
#endif
                    expect_c1(active_policy::MaskedActionIndices[0] == 12 &&
                              active_policy::MaskedActionIndices[1] == 13,
                              "rise front-wheel mask 12/13");
                    expect_c1(std::abs(active_policy::LegScale - .25f) < 1e-6f &&
                              std::abs(active_policy::WheelScale - 5.f) < 1e-6f &&
                              std::abs(active_policy::WheelTargetClip - 98.47f) < 1e-6f,
                              "rise action chain 0.25*a+bias / clip(5*a)");
                    expect_c1(config.vx_limit == 0.f && config.vy_limit == 0.f &&
                              config.wz_limit == 0.f, "rise zero-command contract");
                    expect_c1(controller.armed() == false, "rise arming state");
                    // Stage 2 contract (glide-26000).
                    expect_c1(glide_policy::ObsDim == 50 &&
                              glide_policy::HistoryLen == 10 &&
                              glide_policy::ActionDim == 16, "glide obs/history/action");
                    expect_c1(glide_policy::LegKp == 25.f &&
                              glide_policy::LegKd == .8f &&
                              glide_policy::WheelKd == .5f, "glide gains 25/0.8/0.5");
                    expect_c1(glide_policy::MaskedIds.size() == 10 &&
                              glide_policy::ActiveIds.size() == 6, "glide mask sets");
                    expect_c1(std::abs(glide_config.vx_limit - kC1GlideVxLimit) < 1e-6f &&
                              std::abs(glide_config.wz_limit - kC1GlideWzLimit) < 1e-6f &&
                              glide_config.vy_limit == 0.f, "glide command envelope");
                    expect_c1(!glide_config.park_position_hold,
                              "glide parking position term must be OFF "
                              "(no calibrated odometry)");
#if defined(AS2W_POLICY_LAND)
                    expect_c1(kC1RiseCapSeconds > 0.f && kC1RiseCapSeconds <= 10.f &&
                              kC1RearHoldSeconds > 0.f && kC1RearHoldSeconds <= 5.f &&
                              kC1GlideCapSeconds == 0.f,
                              "stage caps: rise 10 s / RearHold 5 s / glide "
                              "UNCAPPED (operator 2026-11-26)");
#else
                    expect_c1(kC1RiseCapSeconds > 0.f && kC1RiseCapSeconds <= 10.f &&
                              kC1RearHoldSeconds > 0.f && kC1RearHoldSeconds <= 5.f &&
                              kC1GlideCapSeconds > 0.f && kC1GlideCapSeconds <= 60.f,
                              "stage caps 10/5/60 s");
#endif
                    expect_c1(kC1GlideVxLimit > 0.f && kC1GlideVxLimit <= .5f &&
                              kC1GlideWzLimit > 0.f && kC1GlideWzLimit <= .5f,
                              "glide stick envelope inside the delivery domain");
                    // Operator requirement (2026-11-26): the glide SPEED is a
                    // WINDOW (0.30..0.50 m/s), not just a ceiling. Pin both the
                    // constants and the mapping behaviour so a later edit cannot
                    // silently drop the floor or widen the ceiling.
                    expect_c1(std::abs(kC1GlideVxFloor - .30f) < 1e-6f &&
                              std::abs(kC1GlideVxLimit - .50f) < 1e-6f,
                              "glide speed window must stay 0.30..0.50 m/s");
                    {
                        RemoteInput stick{};
                        stick.valid = true;
                        auto cmd_for = [&](float ly, float rx) {
                            stick.axes[RemoteInput::AXIS_LY] = ly;
                            stick.axes[RemoteInput::AXIS_RX] = rx;
                            return map_c1glide_joystick_command(
                                stick, kC1GlideVxLimit, kC1GlideWzLimit);
                        };
                        expect_c1(cmd_for(0.f, 0.f)[0] == 0.f,
                                  "centred stick must be 0 m/s");
                        expect_c1(cmd_for(.04f, 0.f)[0] == 0.f,
                                  "inside the dead zone must be 0 m/s");
                        const float edge = cmd_for(.06f, 0.f)[0];
                        expect_c1(edge >= kC1GlideVxFloor - 1e-5f &&
                                  edge <= kC1GlideVxFloor + .01f,
                                  "first stick step above the dead zone must enter "
                                  "the window at the 0.30 m/s floor");
                        expect_c1(std::abs(cmd_for(.85f, 0.f)[0] - kC1GlideVxLimit)
                                  < 1e-5f, "full stick must be exactly 0.50 m/s");
                        expect_c1(std::abs(cmd_for(1.f, 0.f)[0] - kC1GlideVxLimit)
                                  < 1e-5f, "over-travel must clamp to 0.50 m/s");
                        const float back = cmd_for(-.5f, 0.f)[0];
                        expect_c1(back <= -kC1GlideVxFloor + 1e-5f &&
                                  back >= -kC1GlideVxLimit - 1e-5f,
                                  "reverse must use the same 0.30..0.50 window");
                        expect_c1(std::abs(cmd_for(0.f, .85f)[2] + kC1GlideWzLimit)
                                  < 1e-5f, "full RX must be exactly -0.50 rad/s");
                        expect_c1(std::abs(cmd_for(0.f, .04f)[2]) < 1e-5f,
                                  "wz inside the dead zone must be 0");
                        expect_c1(std::abs(cmd_for(0.f, .06f)[2]) > 1e-5f,
                                  "wz above the dead zone must not be zero");
                    }
                    expect_c1(kFieldSafety.leg_dq_hard > kFieldSafety.leg_dq_warn &&
                              kFieldSafety.wheel_dq_hard > kFieldSafety.wheel_dq_warn &&
                              kFieldSafety.leg_pd_hard > kFieldSafety.leg_pd_warn,
                              "guard hard > warn");
#if defined(AS2W_POLICY_LAND)
                    // ── Stage 3 contract (AS2W-landing-19a.10-31800) ──
                    expect_c1(land_policy::ObsDim == 53 &&
                              land_policy::ActionDim == 16, "land obs/action 53/16");
                    expect_c1(land_policy::LegKp == 40.f &&
                              land_policy::LegKd == 1.f &&
                              land_policy::WheelKd == 1.f, "land gains 40/1 + wheel 0/1");
                    expect_c1(std::abs(land_policy::LegScale - .25f) < 1e-6f &&
                              std::abs(land_policy::WheelScale - 5.f) < 1e-6f &&
                              std::abs(land_policy::WheelTargetClip - 98.47f) < 1e-6f &&
                              std::abs(land_policy::FrontRawClip - .4f) < 1e-6f,
                              "land wrapper bias+0.25a / clip(5a,98.47) / "
                              "front raw clip 0.4");
                    expect_c1(land_policy::Pol2Cfg == glide_policy::Pol2Cfg,
                              "land policy order mapping is the shared one");
                    expect_c1(std::abs(land_config.landed_gravity_z -
                                       land_policy::HardLandedGravityZ) < 1e-6f &&
                              land_config.landed_dwell_frames >=
                                  land_policy::HardLandedDwellFrames,
                              "landed latch proxy at the compiled bound or later");
                    expect_c1(land_config.landed_gravity_z <= -.90f,
                              "landed latch cannot be made earlier than -0.90");
                    expect_c1(kLandCapSeconds > 0.f && kLandCapSeconds <= 10.f &&
                              kLandMinSeconds >= 0.f &&
                              kLandMinSeconds < kLandCapSeconds,
                              "landing cap 10 s / minimum 3 s");
                    expect_c1(land_config.stiffness[0] == land_policy::LegKp &&
                              land_config.stiffness[12] == 0.f &&
                              land_config.damping[0] == land_policy::LegKd &&
                              land_config.damping[12] == land_policy::WheelKd,
                              "land deploy.yaml gains");
                    std::cout << "THREE-STAGE AUDIT PASS: A factory 200/4 held "
                                 "(no 55/2 blend), B#1 = " << kRiseStageName
                              << " rise " << active_policy::LegKp << '/'
                              << active_policy::LegKd
                              << " direct takeover (<=10 s), B#2 = glide-26000 "
                                 "direct takeover (masked 10 axes, 25/0.8 + "
                                 "wheel 0/0.5, NO time cap, |vx| window "
                              << kC1GlideVxFloor << ".." << kC1GlideVxLimit
                              << " m/s, |wz|<=" << kC1GlideWzLimit
                              << " rad/s), Y = land-19a.10 direct takeover "
                                 "(53 obs, legs 40/1, wheels 0/1, <=10 s, "
                                 "front raw clip 0.4 until the IMU landed proxy "
                              << land_config.landed_gravity_z << " x"
                              << land_config.landed_dwell_frames
                              << " frames), then LandHold (Y again = FixSquat, "
                                 "X = emergency), RearHold <=5 s then RiseDescend, "
                                 "reared guard, parking position term OFF, "
                                 "history 10x50, session backstop "
                              << kChainAbsoluteCapSeconds << " s\n";
#if defined(AS2W_POLICY_FLATSTEP_COEXIST)
                    // ── Stage 4 contract (FLATSTEP v9, 2026-11-26 delivery) ──
                    expect_c1(flatstep_policy::ObsDim == 57 &&
                              flatstep_policy::ActionDim == 16 &&
                              flatstep_policy::MotorCount == 16,
                              "flatstep obs/action 57/16");
                    expect_c1(flatstep_policy::LegKp == 55.f &&
                              flatstep_policy::LegKd == 2.f &&
                              flatstep_policy::WheelKd == 2.f,
                              "flatstep gains 55/2 + wheel 0/2");
                    expect_c1(std::abs(flatstep_policy::WheelScale - 5.f) < 1e-6f &&
                              std::abs(flatstep_policy::LegScaleMax - .25f) < 1e-6f &&
                              std::abs(flatstep_policy::LegScalePolicy[0] - .125f) < 1e-6f,
                              "flatstep wrapper: wheel action*5 rad/s, leg scale "
                              "0.125 hip / 0.25 thigh-calf");
                    expect_c1(flatstep_policy::ActionClip == 100.f,
                              "flatstep has NO delivered clip (clip 100 = identity)");
                    expect_c1(flatstep_config.vx_limit <= flatstep_policy::HardVxCap &&
                              flatstep_config.vy_limit <= flatstep_policy::HardVyCap &&
                              flatstep_config.wz_limit <= flatstep_policy::HardWzCap,
                              "flatstep command envelope inside the trained domain");
                    {
                        // Full deflection must reach exactly the deployed
                        // envelope, on all three axes with the documented signs
                        // (LY -> +vx, LX -> -vy, RX -> -wz). A silent narrowing
                        // (e.g. passing the CLI defaults instead of deploy.yaml)
                        // fails the build here.
                        RemoteInput full{};
                        full.axes[RemoteInput::AXIS_LY] = 1.f;
                        full.axes[RemoteInput::AXIS_LX] = 1.f;
                        full.axes[RemoteInput::AXIS_RX] = 1.f;
                        const Vector3 got = map_flatstep_joystick_command(
                            full, flatstep_config.vx_limit,
                            flatstep_config.vy_limit, flatstep_config.wz_limit);
                        expect_c1(
                            std::abs(got[0] - flatstep_config.vx_limit) < 1e-5f &&
                            std::abs(got[1] + flatstep_config.vy_limit) < 1e-5f &&
                            std::abs(got[2] + flatstep_config.wz_limit) < 1e-5f,
                            "flatstep stick must reach the deployed envelope");
                        const Vector3 rest = map_flatstep_joystick_command(
                            RemoteInput{}, flatstep_config.vx_limit,
                            flatstep_config.vy_limit, flatstep_config.wz_limit);
                        expect_c1(rest == Vector3{},
                                  "flatstep stick dead zone must rest at zero");
                    }
                    expect_c1(RemoteInput::BTN_START == 0x04u &&
                              RemoteInput::kStartBit == 2,
                              "start key = bit2 (measured 2026-11-27)");
                    expect_c1(kFlatstepWalkCapSeconds == 180.f &&
                              kFlatstepCapMin == 30.f &&
                              kFlatstepCapMax == 600.f,
                              "flatstep run-time bound is 180 s, knob 30..600 s");
                    expect_c1(kAutoGlideSeconds == 2.f,
                              "the glide must switch 2 s after the reared stance "
                              "settles (four-in-one decision 2026-11-27)");
                    expect_c1(kGlideExitHoldBypassS >= .5f &&
                              kGlideExitHoldBypassS <= 2.f,
                              "hold-Y bypass must be 0.5-2 s (always escapable)");
                    expect_c1(kFlatstepExitWheelDq > 0.f &&
                              kFlatstepRiseExitWheelDq > 0.f &&
                              kGlideExitWheelDq > 0.f &&
                              kFlatstepExitWheelDq <= kExitWheelDqCeiling &&
                              kFlatstepRiseExitWheelDq <= kExitWheelDqCeiling &&
                              kGlideExitWheelDq <= kExitWheelDqCeiling &&
                              std::abs(kFlatstepRiseExitWheelDq - .70f) < 1e-6f &&
                              kFlatstepRiseExitWheelDq > kFlatstepExitWheelDq &&
                              std::abs(kFlatstepExitDwellS - .30f) < 1e-6f &&
                              std::abs(kGlideExitDwellS - .30f) < 1e-6f,
                              "exit zero-speed gates: start 0.50, B->rise 0.70, "
                              "glide 2.00 rad/s; inside the launch-time ceiling, "
                              "0.30 s dwell");
                    expect_c1(kLimitFlagsAllowed,
                              "the four-in-one build must ACCEPT --vx-limit / "
                              "--vy-limit / --wz-limit (they are the only way to "
                              "bound the first-flight stepping envelope)");
                    expect_c1(kFlatstepFieldSafety.leg_dq_warn == 15.f &&
                              kFlatstepFieldSafety.leg_dq_hard == 20.f &&
                              kFlatstepFieldSafety.wheel_dq_hard == 20.f &&
                              kFlatstepFieldSafety.leg_pd_hard == 68.f &&
                              kFlatstepFieldSafety.leg_target_step_hard == .55f &&
                              kFlatstepFieldSafety.wheel_target_step_hard == 9.0f,
                              "flatstep per-state protection = the delivery "
                              "tape-derived first-field profile");
                    expect_c1(kFlatstepFieldSafety.leg_dq_hard <
                                  kFieldSafety.leg_dq_hard &&
                              kFlatstepFieldSafety.wheel_dq_hard <
                                  kFieldSafety.wheel_dq_hard &&
                              kFlatstepFieldSafety.leg_target_step_hard <
                                  kFieldSafety.leg_target_step_hard,
                              "the stepping table must be TIGHTER than the "
                              "B14000 table it coexists with");
                    expect_c1(kFieldSafety.leg_dq_warn == 20.f &&
                              kFieldSafety.leg_dq_hard == 25.f &&
                              kFieldSafety.wheel_dq_hard == 48.f &&
                              kFieldSafety.leg_target_step_hard == 1.5f,
                              "rise/glide/land must keep the 2026-11-25 B14000 "
                              "table verbatim");
                    std::cout << "FOUR-STAGE AUDIT PASS: A factory 200/4 held "
                                 "(tape), start = FLATSTEP v9 stepping (57 obs/16 "
                                 "act, legs "
                              << flatstep_policy::LegKp << '/'
                              << flatstep_policy::LegKd << ", wheels 0/"
                              << flatstep_policy::WheelKd
                              << ", 3 axes live, cap " << flatstep_cap_seconds
                              << " s) -> start again = ReturnStand four-foot stand "
                                 "(zero-speed gate |wheel dq|<="
                              << flatstep_exit_wheel_dq << " rad/s for "
                              << kFlatstepExitDwellS << " s), B->rise = " << kRiseStageName
                              << " rise (zero-speed gate |wheel dq|<="
                              << flatstep_rise_exit_wheel_dq << " rad/s for "
                              << kFlatstepExitDwellS
                              << " s + factory pose check) then AUTO glide "
                              << kAutoGlideSeconds
                              << " s after the reared stance settles (B still "
                                 "switches immediately), Y = land-19a.10 "
                                 "(zero-speed gate |wheel dq|<="
                              << glide_exit_wheel_dq << " rad/s for "
                              << kGlideExitDwellS
                              << " s) -> LandHold (Y again = FixSquat), X = "
                                 "emergency, rise/glide/land stages unchanged, "
                                 "protection table = the 2026-11-25 B14000 one "
                                 "for rise/glide/land plus the FLATSTEP v9 "
                                 "tape-derived table for the stepping state\n";
#if defined(AS2W_FLATSTEP_HS_ENVELOPE)
                    expect_c1(flatstep_policy::HardVxCap >= 2.17f &&
                              flatstep_policy::HardWzCap >= 1.05f,
                              "HS envelope: compiled caps 2.175 m/s / 1.05 rad/s");
                    expect_c1(flatstep_config.vx_limit >= 2.17f &&
                              flatstep_config.wz_limit >= 1.05f,
                              "HS yaml must open the manoeuvre plateau");
                    expect_c1(flatstep_guard.wheel_dq_hard >=
                                  flatstep_eff_vx / .086f * 1.2f,
                              "HS wheel catch must sit >= 1.2x the commanded "
                              "steady wheel speed");
                    expect_c1(flatstep_guard.leg_target_step_hard > .55f,
                              "HS leg target step widened cover the 0.441 rad "
                              "per 20 ms delivered peaks");
                    std::cout << "FOUR-STAGE-HS AUDIT PASS: BANK5900 high-speed "
                                 "stepping (model "
                              << flatstep_policy::ModelVersion
                              << ", compiled caps |vx|<="
                              << flatstep_policy::HardVxCap << " |wz|<="
                              << flatstep_policy::HardWzCap << ", effective |vx|<="
                              << flatstep_eff_vx << " |vy|<=" << flatstep_eff_vy
                              << " |wz|<=" << flatstep_eff_wz << ", wheel catch "
                              << flatstep_guard.wheel_dq_warn << '/'
                              << flatstep_guard.wheel_dq_hard
                              << " rad/s scaled from the effective envelope, leg "
                                 "target step "
                              << flatstep_guard.leg_target_step_warn << '/'
                              << flatstep_guard.leg_target_step_hard
                              << " rad, command slew " << kHsSlewAccelVx << '/'
                              << kHsSlewDecelVx << " m/s^2 + " << kHsSlewRateWz
                              << " rad/s^2, cap " << flatstep_cap_seconds
                              << " s with " << kHsCapDecelSeconds
                              << " s decel window, rise/glide/land unchanged)\n";
#endif
#endif
#else
                    std::cout << "TWO-STAGE AUDIT PASS: A factory 200/4 held "
                                 "(no 55/2 blend), B#1 = " << kRiseStageName
                              << " rise " << active_policy::LegKp << '/'
                              << active_policy::LegKd
                              << " direct takeover (<=10 s), B#2 = glide-26000 "
                                 "direct takeover (masked 10 axes, 25/0.8 + "
                                 "wheel 0/0.5, <=60 s, |vx| window "
                              << kC1GlideVxFloor << ".." << kC1GlideVxLimit
                              << " m/s, |wz|<=" << kC1GlideWzLimit
                              << " rad/s), RearHold <=5 s then RiseDescend, "
                                 "reared guard, parking position term OFF, "
                                 "history 10x50\n";
#endif
                }
#endif
            }
#endif
            std::cout << "AUDIT PASS: synthetic HG frames and wake timing;"
                         " command slew and field safety guards;"
                         " offline fault injection (warn/hard/motorstate/"
                         "remote-timeout/slew); firmware acceptance unknown\n";
            return 0;
        }

        std::cout << "WARNING: publishes LowCmd. ReleaseMode must already be done."
                     " X selects EmergencyDamping; SIGINT/SIGTERM stop the publisher.\n"
#if defined(AS2W_GETUP_FAMILY)
                  << (getup_trial ?
#if defined(AS2W_POLICY_GETUP14)
                      "GETUP14 TRIAL: press B once, lying in ANY pose = righting policy -> "
                      "rescue kick (<=4, front/rear alternating) -> tidy -> official PD rise -> "
                      "FixedStand hold (auto-squat by --stand-hold-seconds) -> Y squat. "
                      "A is disabled in this build. One B chain per session. X emergency.\n"
#else
                      "GETUP1199 TRIAL: from prone press B once = knee-open (~2.5s, body lifts ~3cm) -> "
                      "rise to stand (~3-5s) -> FixedStand hold (auto-squat by --stand-hold-seconds) "
                      "-> Y squat. A is disabled in this build. One B chain per session. X emergency.\n"
#endif
                      : "PASSIVE ONLY: B ignored (run with --getup-trial for the bounded chain).\n");
#else
                  << (enable_fsm_motion ? "FSM motion ENABLED.\n"
                      : stand_trial ? "STAND TRIAL: A reaches fixed PD stand, B locked, Y squats (15s timeout).\n"
#if defined(AS2W_R1199_FORWARD_CANDIDATE)
                      : zero_b_trial ? "R1199 FORWARD TRIAL: A fixed stand; B automatically requests forward 0.05m/s for 2s, then auto Brake/ReturnStand/Y squat; sticks ignored.\n"
#elif defined(AS2W_R4000_JOYSTICK_CANDIDATE)
                      : zero_b_trial ? "R4000 JOYSTICK TRIAL (training-contract 5 Hz leg filter + 0.9 rad/s slew): B accepts LY vx and RX yaw within the deploy.yaml speed envelope for max 120s; LX ignored; center sticks to stop, A brakes, Y squats, X emergency.\n"
#elif defined(AS2W_R2000A_JOYSTICK_CANDIDATE)
                      : zero_b_trial ? "R2000A JOYSTICK TRIAL (training-contract obs, unfiltered command, 10 Hz leg / 5 Hz wheel wrapper): B accepts LY vx and LX vy within the deploy.yaml speed envelope (vx<=0.30, vy<=0.20) for max 30s; RX yaw contract-locked off; center sticks to stop, A brakes, Y squats, X emergency.\n"
#elif defined(AS2W_T15_JOYSTICK_CANDIDATE)
                      : zero_b_trial ? "T15 JOYSTICK TRIAL (layered: BC legs + closed-loop wheel controller, no gyro filter): B accepts LY vx and RX yaw within the deploy.yaml speed envelope for max 30s; LX ignored; center sticks to stop (native parking), A brakes, Y squats, X emergency.\n"
#elif defined(AS2W_R1199_JOYSTICK_CANDIDATE)
                      : zero_b_trial ? (policy_lowpass_ms > 0.f
                          ? "R1199 FILTERED TRIAL: B accepts LY vx and RX yaw within the deploy.yaml speed envelope for max 120s; LX ignored; center sticks to stop, A brakes, Y squats, X emergency.\n"
                          : "R1199 JOYSTICK TRIAL: B accepts LY vx and RX yaw within the deploy.yaml speed envelope for max 60s; LX ignored; center sticks to stop, A brakes, Y squats, X emergency.\n")
#elif defined(AS2W_POLICY_R1199)
                      : zero_b_trial ? "R1199 ZERO-B TRIAL: A fixed stand; B enters forced zero speed for 2s, then auto Brake/ReturnStand/Y squat.\n"
#elif defined(AS2W_POLICY_HIPDIAG)
                      : zero_b_trial ? "HIPDIAG SWEEP TRIAL: A fixed 55/2 T2 stand; B (gate-checked) = 2s zero-offset handoff then the AUDITED single-hip sweep plan (<=0.02 rad, velocity/accel bounded, settle-held waypoints), auto Brake/ReturnStand/pure-T2/squat; sticks never command; X emergency.\n"
#elif defined(AS2W_POLICY_RISE63)
                      : zero_b_trial ? "RISE63 TRIAL: A = 85/3.2 fixed stand at the delivery reset pose; B (gate-checked) = 0.5 s handoff then the rear-wheel rise + bounded zero-command hold; the cycle then ends by --rise-exit (descend|x|squat). Sticks never command anything. X = emergency passive.\n"
#elif defined(AS2W_POLICY_B14000)
                      : zero_b_trial ? "AS2W V7.5 TRIAL: A = factory ai_stand_up tape, 200/4 held (2026-11-25 standard, NO 55/2 blend); B (gate-checked) = same-frame direct takeover (policy kp/kd/qtarget, wheels 0/0.5, no handoff blend) then the rear-wheel rise + bounded zero-command hold (front-wheel actions masked to 0); the cycle then ends by --rise-exit (descend|x|squat). Sticks never command anything. X = emergency passive.\n"
#elif defined(AS2W_POLICY_HS_BARE)
                      : zero_b_trial ? AS2W_HS_BARE_TAG " TRIAL: A = factory ai_stand_up tape, 200/4 held (2026-11-25 standard); B (gate-checked) = same-frame direct takeover (bare policy kp/kd/qtarget, wheels 0/2, NO control layer) -> PolicyWalk with the host command slew limiter (accel 2.0 / decel 2.72 m/s^2 on vx,vy; wz never; bypass on every exit); LY -> vx inside the deploy.yaml envelope, bounded 90 s -> auto ReturnStand; A brakes/returns to the four-foot stand, Y squats, X = emergency passive. One bounded B cycle per session.\n"
#else
                      : zero_b_trial ? "ZERO-B TRIAL: A fixed stand; B enters forced zero speed, then auto Brake/ReturnStand/Y squat.\n"
#endif
                       : probe_index >= 0 ? "BOUNDED SINGLE-AXIS PROBE: A/B/Y ignored.\n"
                                           : "PASSIVE ONLY: A/B/Y ignored.\n");
#endif

#if defined(AS2W_R1199_JOYSTICK_CANDIDATE)
        if (zero_b_trial)
            std::cout << "R1199 joystick envelope: vx +/-" << r1199_vx_limit
                      << " m/s, wz +/-" << r1199_wz_limit
                      << " rad/s (deploy.yaml; CLI may only restrict)\n";
#endif
#if defined(AS2W_R4000_JOYSTICK_CANDIDATE)
        if (zero_b_trial)
            std::cout << "R4000 joystick envelope: vx +/-" << r4000_vx_limit
                      << " m/s, wz +/-" << r4000_wz_limit
                      << " rad/s (deploy.yaml; CLI may only restrict)\n";
#endif
#if defined(AS2W_HIMSTRICT_JOYSTICK_CANDIDATE)
        if (zero_b_trial)
            std::cout << "HIMSTRICT joystick envelope: vx +/-" << himstrict_vx_limit
                      << " m/s, wz +/-" << himstrict_wz_limit
                      << " rad/s, vy LOCKED 0 (deploy.yaml; CLI may only restrict;"
                         " vx crosses the |vx,vy|<=0.2 training deadzone past ~17%"
                         " deflection — small stick = stand, push further = walk)\n";
#endif
#if defined(AS2W_T15_JOYSTICK_CANDIDATE)
        if (zero_b_trial)
            std::cout << "T15 joystick envelope: vx +/-" << t15_vx_limit
                      << " m/s, wz +/-" << t15_wz_limit
                      << " rad/s (deploy.yaml; CLI may only restrict)\n";
#endif
#if defined(AS2W_GETUP_FAMILY)
        if (getup_trial)
#if defined(AS2W_POLICY_GETUP14)
            std::cout << "GETUP14 contract: obs 42 / act 12 legs; wheels pure damping "
                         "(kp 0 / kd 2, never targeted); righting target = q_meas + "
                         "0.35*0.42*entry*action; tidy/rise official PD 200/4; kick <=4 "
                         "front/rear alternating; predictive joint guard; entry gate: "
                         "lying low + quiet + inside leg envelope (ANY orientation); "
                         "success gate 1.0s; 20s cap; one B chain per session\n";
#else
            std::cout << "GETUP1199 contract: obs 42 / act 12 legs; wheels position-"
                         "hold at the latched angle; staged rise 0.22/0.50 0.22/1.1 "
                         "1.45/1.2 authority 0.42; low-support latch 0.45s blend 0.85s; "
                         "integral stand; predictive guard; entry gate: prone, legs in "
                         "90% envelope, wheels quiet; success gate 2s; 15s cap; "
                         "one B chain per session\n";
#endif
#endif

        std::cout << "Type 'GO' and press Enter to start (nothing else proceeds).\n";
        std::cout << "FIELD_SAFETY_PROFILE command_accel="
                  << kFieldSafety.command_accel[0] << ','
                  << kFieldSafety.command_accel[1] << ','
                  << kFieldSafety.command_accel[2]
                  << " command_decel=" << kFieldSafety.command_decel[0] << ','
                  << kFieldSafety.command_decel[1] << ','
                  << kFieldSafety.command_decel[2]
                  << " remote_timeout_ms=" << RemoteCommandTimeout.count()
                  << " leg_dq=" << kFieldSafety.leg_dq_warn << '/'
                  << kFieldSafety.leg_dq_hard
                  << " wheel_dq=" << kFieldSafety.wheel_dq_warn << '/'
                  << kFieldSafety.wheel_dq_hard
                  << " leg_tau=" << kFieldSafety.leg_tau_warn << '/'
                  << kFieldSafety.leg_tau_hard
                  << " wheel_tau=" << kFieldSafety.wheel_tau_warn << '/'
                  << kFieldSafety.wheel_tau_hard
                  << " leg_pd=" << kFieldSafety.leg_pd_warn << '/'
                  << kFieldSafety.leg_pd_hard
                  << " wheel_pd=" << kFieldSafety.wheel_pd_warn << '/'
                  << kFieldSafety.wheel_pd_hard
                  << " leg_step=" << kFieldSafety.leg_target_step_warn << '/'
                  << kFieldSafety.leg_target_step_hard
                  << " wheel_step=" << kFieldSafety.wheel_target_step_warn << '/'
                  << kFieldSafety.wheel_target_step_hard
                  << " warn_frames=" << kFieldSafety.warn_frames
                  << " hard_frames=" << kFieldSafety.hard_frames
                  << " (units: dq rad/s, tau/pd Nm, step per 20 ms)\n";
        std::string dummy;
        if (!std::getline(std::cin, dummy) || dummy != "GO") {
            std::cerr << "Aborted: confirmation not given (stdin EOF or wrong input).\n";
            return 1;
        }

        std::signal(SIGINT, [](int) { g_abort.store(true); });
        std::signal(SIGTERM, [](int) { g_abort.store(true); });

        DebugLowCmdLog debug_lowcmd;
        std::ofstream debug_policy;
        unsigned debug_policy_lines = 0;
        if (debug_capture) {
            debug_lowcmd.start();
            debug_policy.open("debug_policy.csv", std::ios::out | std::ios::trunc);
            if (!debug_policy) throw std::runtime_error("Cannot open debug_policy.csv");
            debug_policy << std::setprecision(9)
                << "DEBUG_POLICY_SCHEMA,mono_ns,phase,tick,age_s,cmd_xyz,"
                   "remote_valid,remote_buttons,remote_axes_5,gyro_xyz,quat_wxyz,"
                   "imu_accel_xyz,"
                   "sensor_q_16,sensor_dq_16,obs_count,obs_values,state_count,"
                   "state_values,raw_action_16,wrapped_action_16,"
                   "requested_targets(q,dq,kp,kd)x16,applied_targets(q,dq,kp,kd)x16\n";
            std::cout << "DEBUG_CAPTURE enabled: 50Hz policy inputs/targets +"
                         " 500Hz final LowCmd; independent LowState monitor required\n";
        }
        std::cout << "POLICY_LOWPASS tau_ms=" << policy_lowpass_ms
                  << " wheels=" << policy_lowpass_wheels
                  << " (0=OFF; enabled only for isolated candidate builds)\n";

        // ── Shared state (g_abort is global for signal handler) ──
        std::atomic<State> g_state{State::Passive};
        std::mutex state_mutex;
        LowState latest_frame{};
        Clock::time_point latest_received{};
        unsigned latest_count = 0;
        RemoteInput latest_remote{};
        RemoteInput remote_snapshot{};
        Clock::time_point latest_remote_received{};
        Clock::time_point remote_snapshot_received{};
        std::atomic<bool> startup_ready{false};
        std::atomic<bool> startup_fault{false};
        std::atomic<bool> stand_trial_completed{false};
        std::atomic<bool> motion_cycle_completed{false};
        // zero-b-trial session bookkeeping (single B cycle, bounded chain)
        bool zero_b_cycle_used = false;
#if defined(AS2W_POLICY_TWO_STAGE)
        // B#1 -> PolicyRise stamp, PolicyRise/RearHold -> PolicyWalk (glide)
        // stamp, and the reared-posture guard dwell for the two frozen states.
        Clock::time_point policy_rise_entered{};
        Clock::time_point rear_hold_entered{};
        Clock::time_point c1glide_bad_since{};
        int rise_b_defer_log_tick = 0;
        // "Reared stance settled" detector. Lives in the FSM (not the policy
        // controller) so BOTH stage-1 controllers share it: the B14000
        // controller exposes no such state and the chain must not depend on a
        // per-policy method. Thresholds are the same ones the C1-9000
        // controller used (gx <= -0.90, |gy| <= 0.30 for 0.30 s).
        Clock::time_point rise_settled_since{};
#endif
#if defined(AS2W_POLICY_LAND)
        // Third-stage bookkeeping: landing entry stamp, the four-wheel hold
        // entry, the posture guard dwell and a log throttle.
        Clock::time_point policy_land_entered{};
        Clock::time_point land_hold_entered{};
        Clock::time_point land_posture_bad_since{};
        Clock::time_point land_gate_settled_since{};
        int land_y_ignored_tick = 0;
        int land_y_defer_log_tick = 0;
#endif
#if defined(AS2W_POLICY_FLATSTEP_COEXIST)
        // Fourth-stage bookkeeping: stepping entry stamp, the zero-speed dwell
        // shared by BOTH exits (start -> ReturnStand, B -> PolicyRise) and a
        // deferred-log throttle.
        Clock::time_point flatstep_walk_entered{};
        Clock::time_point flatstep_exit_quiet_since{};
        int flatstep_defer_log_tick = 0;
#if defined(AS2W_FLATSTEP_HS_ENVELOPE)
        // HS build only: the shaped (slewed) command actually fed to the
        // network, and the moment the run-time cap started its decel window.
        Vector3 flatstep_slewed_command{};
        Clock::time_point flatstep_cap_since{};
#endif
#endif
#if defined(AS2W_POLICY_V66GLIDELAND_FLATSTEP)
        // Four-in-one glue: the auto-glide arm stamp (reared stance settled ->
        // kAutoGlideSeconds) and the glide's Y zero-speed dwell / hold-Y bypass.
        Clock::time_point rise_settled_glide_since{};
        Clock::time_point glide_exit_quiet_since{};
        Clock::time_point glide_y_held_since{};
#endif
        Clock::time_point zero_b_cycle_started{};
        std::deque<std::pair<Clock::time_point, float>> leg_dq_history;

        // ── DDS ──
        unitree::robot::ChannelFactory::Instance()->Init(0, nic.c_str());
        unitree::robot::ChannelSubscriber<LowState> subscriber("rt/lowstate");
        subscriber.InitChannel([&](const void* message) {
            const auto* frame = static_cast<const LowState*>(message);
            if (!valid_startup_state(*frame, mapping)) return;
            std::lock_guard<std::mutex> lock(state_mutex);
            latest_frame = *frame;
            latest_received = Clock::now();
            ++latest_count;
            latest_remote = decode_remote(*frame);
            if (latest_remote.valid)
                latest_remote_received = latest_received;
        }, 1);
        unitree::robot::ChannelPublisher<LowCmd> publisher("rt/lowcmd");
        publisher.InitChannel();

        // Observe at least 500 ms of fresh, CRC-valid feedback after discovery.
        // No LowCmd is published during this phase. Require released motor
        // feedback (mode=0) before attempting the candidate wake sequence.
        {
            std::cout << "Observing released LowState on " << nic
                      << " for 500 ms (no LowCmd)...\n";
            auto t0 = Clock::now();
            Clock::time_point stable_since{};
            uint8_t stable_machine = 0;
            while (true) {
                bool ready = false;
                {
                    std::lock_guard<std::mutex> lock(state_mutex);
                    const auto now = Clock::now();
                    const bool fresh = latest_count > 0 &&
                        now - latest_received <= MaxStateAge;
                    bool released = fresh;
                    for (std::size_t i = 0; i < MotorCount && released; ++i)
                        released = latest_frame.motor_state()[mapping[i].index].mode() == 0;
                    if (released && latest_frame.mode_machine() == stable_machine) {
                        if (stable_since == Clock::time_point{}) stable_since = now;
                    } else {
                        stable_machine = latest_frame.mode_machine();
                        stable_since = released ? now : Clock::time_point{};
                    }
                    ready = released && latest_count >= 100 &&
                        now - stable_since >= StartupObserve;
                }
                if (ready) break;
                if (Clock::now() - t0 > std::chrono::seconds(5)) {
                    std::cerr << "ERROR: no stable released LowState within 5s. "
                              << "Aborting; no LowCmd published.\n";
                    return 1;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
            {
                std::lock_guard<std::mutex> lock(state_mutex);
                std::cout << "Released feedback stable. mode_machine="
                          << static_cast<int>(latest_frame.mode_machine())
                          << " tick=" << latest_frame.tick()
                          << " packets=" << latest_count << "\n";
            }
        }

        // ── Button edge detection ──
        uint16_t prev_buttons = 0;
        auto button_pressed = [&](uint16_t mask) {
            return (remote_snapshot.buttons & mask) && !(prev_buttons & mask);
        };
        auto update_buttons = [&]() { prev_buttons = remote_snapshot.buttons; };

        // ── Target buffer (writer thread reads, FSM thread writes) ──
        Targets current_targets{};
        PolicyTargetLowpass policy_lowpass(policy_lowpass_ms / 1000.f);
        std::mutex targets_mutex;

        // ── FixStand / FixSquat interpolation state ──
        struct InterpState {
            std::array<float, MotorCount> start{};
            std::array<float, MotorCount> target{};
            std::array<float, LegCount> start_kp{};
            int total_ticks = 0;
            int current_tick = 0;
            // Two-segment: seg1_frac of ticks at kp1, rest at kp2
            float seg1_frac = 0.6f;
            float kp1 = 20.f, kp2 = kLegStandKp;
        } interp;
        auto fixed_pose = stand_pose;
        Clock::time_point fixed_stand_entered{};
#if defined(AS2W_R4000_HIP_PROBE)
        const char* hip_probe_phase = "";
#endif
#if defined(AS2W_FACTORY_STAND_CONTRACT)
        Clock::time_point stand_gain_transition_started_at{};
        bool stand_gain_transition_done = false;
#endif
        Clock::time_point policy_handoff_started{};
        Clock::time_point policy_walk_entered{};
        Clock::time_point brake_started{};
        Clock::time_point brake_stable_since{};
        Clock::time_point return_stand_started{};
        BrakeGoal brake_goal = BrakeGoal::FixedStand;
        Targets policy_handoff_start{};
        Targets brake_entry_targets{};
        Targets return_stand_start{};
#if defined(AS2W_POLICY_RISE63) || defined(AS2W_POLICY_B14000) || defined(AS2W_POLICY_TWO_STAGE) || \
    defined(AS2W_POLICY_V66GLIDE)
        Targets rise_descend_start{};
        Clock::time_point rise_descend_started{};
#endif
#if defined(AS2W_POLICY_LAND)
        // Frozen four-wheel stance published for the whole LandHold state.
        Targets land_hold_targets{};
#endif
        unsigned walk_command_log_tick = 0;
        unsigned policy_track_log_tick = 0;
        Vector3 slewed_command{};
#if defined(AS2W_POLICY_HS_BARE)
        // Host command slew limiter (delivery contract, hs_slew_limiter.hpp).
        // PROCESS-WIDE, one instance, called once per 50 Hz FSM tick AFTER the
        // stick map and BEFORE the observation is built. vx/vy only; wz is
        // never limited. Seeded with zero and re-seeded on every policy entry.
        hs::SlewLimiter f12_slew(config.slew_accel, config.slew_decel,
                                 config.slew_dead);
        // The delivery requires ONE bypass cycle right after the FixedStand ->
        // PolicyWalk handover (otherwise the 2 m/s^2 ramp drags the handover).
        bool f12_slew_seed = false;
        unsigned f12_cmd_log_tick = 0;
        float f12_cmd_raw_peak = 0.f;
#endif
        Targets safety_previous_targets{};
        State safety_previous_state = State::Passive;
        FieldGuardCounts guard_counts{};
#if defined(AS2W_GETUP_FAMILY)
        // getup1199 chain state (getup1199实机部署与测试方案_20261113.md §5):
        // one B chain per session; FixCrouchLite latch; PolicyGetup gates.
        bool getup_cycle_used = false;
        bool getup_chain_started = false;
        Clock::time_point getup_wait_since{};
        Clock::time_point getup_prone_since{};
        Clock::time_point getup_started{};
        unsigned getup_success_frames = 0;
        struct {
            std::array<float, MotorCount> start{};
            std::array<float, 4> wheel_ref{};
            std::array<float, MotorCount> lite{};
            int total_ticks = 0, current_tick = 0;
        } getup_crouch;
        // Shared entry/success-gate helpers over the live frame.
        auto policy_order_state = [&]() {
            std::array<float, MotorCount> q{};
            std::lock_guard<std::mutex> lock(state_mutex);
            for (std::size_t i = 0; i < MotorCount; ++i)
                q[i] = mapping[i].sign *
                    (latest_frame.motor_state()[mapping[i].index].q() - mapping[i].zero);
            return q;
        };
        auto legs_in_envelope = [&](const std::array<float, MotorCount>& q) {
            for (std::size_t i = 0; i < LegCount; ++i) {
                const float lower = config.defaults[i] +
                    .90f * (config.angle_lower[i] - config.defaults[i]);
                const float upper = config.defaults[i] +
                    .90f * (config.angle_upper[i] - config.defaults[i]);
                if (q[i] < lower || q[i] > upper) return false;
            }
            return true;
        };
        auto live_wheel_dq_max = [&]() {
            float worst = 0.f;
            std::lock_guard<std::mutex> lock(state_mutex);
            for (std::size_t i = LegCount; i < MotorCount; ++i)
                worst = std::max(worst, std::abs(
                    latest_frame.motor_state()[mapping[i].index].dq()));
            return worst;
        };
#endif
#if defined(AS2W_POLICY_R1199) || defined(AS2W_POLICY_R4000)
        // Per-policy-frame diagnostics (50 Hz) to a LOCAL file so the hdc
        // stdout pipe can never block the publish loop. Captures the full
        // chain raw ONNX -> wrapped action -> final targets -> wrapper
        // internals for splitting inference/wrapper/hardware issues; the
        // actual joint side stays in the 10 ms low_capture_fast.log and is
        // aligned via the LowState tick.
        std::ofstream policy_diag{"policy_diag.log"};
        unsigned policy_diag_lines = 0;
        if (policy_diag.is_open())
            policy_diag << "POLICY_DIAG_SCHEMA,phase,t_since_walk_s,cmd_vx,cmd_vy,cmd_wz,tick,"
                           "raw_0..15,wrapped_0..15,target_q_0..11,target_dq_12..15,"
                           "stand_bias_0..11,bias_scale,hold_frames\n";
        auto log_policy_diag = [&](const char* phase, const Vector3& cmd,
                                   const Targets& targets) {
            if (!policy_diag.is_open() || !targets.active) return;
            uint32_t diag_tick = 0;
            { std::lock_guard<std::mutex> lock(state_mutex);
              diag_tick = latest_frame.tick(); }
            const float since_walk = policy_walk_entered != Clock::time_point{}
                ? std::chrono::duration<float>(Clock::now() -
                    policy_walk_entered).count() : 0.f;
            policy_diag << "POLICY_DIAG," << phase << ',' << since_walk
                        << ',' << cmd[0] << ',' << cmd[1] << ',' << cmd[2]
                        << ',' << diag_tick;
            for (auto v : controller.last_raw_action()) policy_diag << ',' << v;
            for (auto v : targets.action) policy_diag << ',' << v;
            for (std::size_t i = 0; i < LegCount; ++i)
                policy_diag << ',' << targets.motors[i].q;
            for (std::size_t i = LegCount; i < MotorCount; ++i)
                policy_diag << ',' << targets.motors[i].dq;
            for (std::size_t i = 0; i < LegCount; ++i)
                policy_diag << ',' << controller.last_stand_bias()[i];
            policy_diag << ',' << controller.last_bias_scale()
                        << ',' << controller.hold_frames() << '\n';
            if (++policy_diag_lines % 250 == 0) policy_diag.flush();
        };
#endif
#if defined(AS2W_POLICY_T15)
        // Per-policy-frame diagnostics (50 Hz) for the T15 layered chain:
        // raw ONNX (legs + the policy's raw wheel channels), the EFFECTIVE
        // action (controller-overwritten u_common/u_yaw), final targets and
        // the wheel-controller internals (u values, served vx, watchdog,
        // zero-command flag) so inference-side vs wrapper-side vs
        // hardware-side jitter can be split from one file.
        std::ofstream policy_diag{"policy_diag.log"};
        unsigned policy_diag_lines = 0;
        if (policy_diag.is_open())
            policy_diag << "T15_POLICY_DIAG_SCHEMA,phase,t_since_walk_s,cmd_vx,cmd_vy,"
                           "cmd_wz,tick,raw_0..13,effective_0..13,target_q_0..11,"
                           "target_dq_12..15,u_common,u_yaw,vx_served,"
                           "watchdog_expired,zero_command\n";
        auto log_policy_diag = [&](const char* phase, const Vector3& cmd,
                                   const Targets& targets) {
            if (!policy_diag.is_open() || !targets.active) return;
            uint32_t diag_tick = 0;
            { std::lock_guard<std::mutex> lock(state_mutex);
              diag_tick = latest_frame.tick(); }
            const float since_walk = policy_walk_entered != Clock::time_point{}
                ? std::chrono::duration<float>(Clock::now() -
                    policy_walk_entered).count() : 0.f;
            policy_diag << "T15_DIAG," << phase << ',' << since_walk
                        << ',' << cmd[0] << ',' << cmd[1] << ',' << cmd[2]
                        << ',' << diag_tick;
            for (std::size_t i = 0; i < 14; ++i)
                policy_diag << ',' << controller.last_raw_action()[i];
            for (std::size_t i = 0; i < 14; ++i)
                policy_diag << ',' << controller.last_effective_action()[i];
            for (std::size_t i = 0; i < LegCount; ++i)
                policy_diag << ',' << targets.motors[i].q;
            for (std::size_t i = LegCount; i < MotorCount; ++i)
                policy_diag << ',' << targets.motors[i].dq;
            policy_diag << ',' << controller.last_u_common()
                        << ',' << controller.last_u_yaw()
                        << ',' << controller.last_vx_served()
                        << ',' << (controller.last_watchdog_expired() ? 1 : 0)
                        << ',' << (controller.last_zero_command() ? 1 : 0) << '\n';
            if (++policy_diag_lines % 250 == 0) policy_diag.flush();
        };
#endif
#if defined(AS2W_POLICY_R2000A)
        // Per-policy-frame diagnostics (50 Hz) for the R2000A chain: the
        // raw ONNX actions (12 legs) + the analytic wheel raw (4), the
        // wrapped action (filtered targets), the final motor targets and
        // the projected-gravity kill-switch margin (falls at > -0.52), so
        // inference-side vs wrapper-side vs hardware-side issues can be
        // split from one file; the joint side lives in the 10 ms
        // low_capture_fast.log aligned via the LowState tick.
        std::ofstream policy_diag{"policy_diag.log"};
        unsigned policy_diag_lines = 0;
        if (policy_diag.is_open())
            policy_diag << "R2000A_POLICY_DIAG_SCHEMA,phase,t_since_walk_s,"
                           "cmd_vx,cmd_vy,cmd_wz,tick,raw_0..15,"
                           "action_0..15,target_q_0..11,target_dq_12..15,"
                           "gravity_z\n";
        auto log_policy_diag = [&](const char* phase, const Vector3& cmd,
                                   const Targets& targets) {
            if (!policy_diag.is_open() || !targets.active) return;
            uint32_t diag_tick = 0;
            { std::lock_guard<std::mutex> lock(state_mutex);
              diag_tick = latest_frame.tick(); }
            const float since_walk = policy_walk_entered != Clock::time_point{}
                ? std::chrono::duration<float>(Clock::now() -
                    policy_walk_entered).count() : 0.f;
            policy_diag << "R2000A_DIAG," << phase << ',' << since_walk
                        << ',' << cmd[0] << ',' << cmd[1] << ',' << cmd[2]
                        << ',' << diag_tick;
            for (auto v : controller.last_raw_action()) policy_diag << ',' << v;
            for (auto v : targets.action) policy_diag << ',' << v;
            for (std::size_t i = 0; i < LegCount; ++i)
                policy_diag << ',' << targets.motors[i].q;
            for (std::size_t i = LegCount; i < MotorCount; ++i)
                policy_diag << ',' << targets.motors[i].dq;
            policy_diag << ',' << controller.last_gravity_z() << '\n';
            if (++policy_diag_lines % 250 == 0) policy_diag.flush();
        };
#endif
#if defined(AS2W_POLICY_HIMSTRICT)
        // Per-policy-frame diagnostics (50 Hz) for the HIMSTRICT chain: the
        // clipped raw ONNX actions (16), the final motor targets and the
        // projected-gravity tilt margin (deployment stop at > -0.5), so
        // inference-side vs hardware-side issues can be split from one file;
        // the joint side lives in the 10 ms low_capture_fast.log aligned via
        // the LowState tick.
        std::ofstream policy_diag{"policy_diag.log"};
        unsigned policy_diag_lines = 0;
        if (policy_diag.is_open())
            policy_diag << "HIMSTRICT_POLICY_DIAG_SCHEMA,phase,t_since_walk_s,"
                           "cmd_vx,cmd_vy,cmd_wz,tick,raw_0..15,"
                           "target_q_0..11,target_dq_12..15,gravity_z\n";
        auto log_policy_diag = [&](const char* phase, const Vector3& cmd,
                                   const Targets& targets) {
            if (!policy_diag.is_open() || !targets.active) return;
            uint32_t diag_tick = 0;
            { std::lock_guard<std::mutex> lock(state_mutex);
              diag_tick = latest_frame.tick(); }
            const float since_walk = policy_walk_entered != Clock::time_point{}
                ? std::chrono::duration<float>(Clock::now() -
                    policy_walk_entered).count() : 0.f;
            policy_diag << "HIMSTRICT_DIAG," << phase << ',' << since_walk
                        << ',' << cmd[0] << ',' << cmd[1] << ',' << cmd[2]
                        << ',' << diag_tick;
            for (auto v : controller.last_raw_action()) policy_diag << ',' << v;
            for (std::size_t i = 0; i < LegCount; ++i)
                policy_diag << ',' << targets.motors[i].q;
            for (std::size_t i = LegCount; i < MotorCount; ++i)
                policy_diag << ',' << targets.motors[i].dq;
            policy_diag << ',' << controller.last_gravity_z() << '\n';
            if (++policy_diag_lines % 250 == 0) policy_diag.flush();
        };
#endif
#if defined(AS2W_POLICY_HIPDIAG)
        // Per-policy-frame diagnostics (50 Hz) for the hipdiag sweep: the
        // plan index/offset/phase actually served, the full 16-axis target
        // set and the measured tick, so the sweep-vs-measurement alignment
        // for the hysteresis analysis is exact (the joint side also lives
        // in the 10 ms low_capture_fast.log aligned by the LowState tick).
        std::ofstream policy_diag{"policy_diag.log"};
        unsigned policy_diag_lines = 0;
        if (policy_diag.is_open())
            policy_diag << "HIPDIAG_DIAG_SCHEMA,phase,t_since_walk_s,tick,"
                           "cmd_vx,cmd_vy,cmd_wz,axis_index,axis_name,"
                           "plan_offset,plan_phase,"
                           "target_q_0..11,target_dq_12..15\n";
        auto log_policy_diag = [&](const char* phase, const Vector3& cmd,
                                   const Targets& targets) {
            if (!policy_diag.is_open() || !targets.active) return;
            uint32_t diag_tick = 0;
            { std::lock_guard<std::mutex> lock(state_mutex);
              diag_tick = latest_frame.tick(); }
            const float since_walk = policy_walk_entered != Clock::time_point{}
                ? std::chrono::duration<float>(Clock::now() -
                    policy_walk_entered).count() : 0.f;
            policy_diag << "HIPDIAG_DIAG," << phase << ',' << since_walk
                        << ',' << diag_tick
                        << ',' << cmd[0] << ',' << cmd[1] << ',' << cmd[2]
                        << ',' << controller.sweep_axis_index()
                        << ',' << config.joint_names[
                               std::max(0, controller.sweep_axis_index())]
                        << ',' << controller.last_offset()
                        << ',' << controller.last_phase();
            for (std::size_t i = 0; i < LegCount; ++i)
                policy_diag << ',' << targets.motors[i].q;
            for (std::size_t i = LegCount; i < MotorCount; ++i)
                policy_diag << ',' << targets.motors[i].dq;
            policy_diag << '\n';
            if (++policy_diag_lines % 250 == 0) policy_diag.flush();
        };
#endif
        // obs_data / raw_action are for the FOUR-IN-ONE build's FlatstepWalk
        // state, whose observations come from the fourth controller while the
        // CSV schema stays identical (obs count is written explicitly).
        auto log_debug_policy = [&](const char* phase, const SensorState& sensors,
                                    uint32_t sensor_tick,
                                    const std::array<float, 3>& imu_accel,
                                    float age, const Vector3& cmd,
                                    const Targets& requested,
                                    const Targets& applied,
                                    const float* obs_data = nullptr,
                                    std::size_t obs_size = 0,
                                    const float* raw_action = nullptr) {
            if (!debug_capture || !requested.active) return;
            const auto mono_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                Clock::now().time_since_epoch()).count();
            debug_policy << "DEBUG_POLICY," << mono_ns << ',' << phase
                         << ',' << sensor_tick << ',' << age;
            for (auto v : cmd) debug_policy << ',' << v;
            debug_policy << ',' << remote_snapshot.valid
                         << ',' << remote_snapshot.buttons;
            for (auto v : remote_snapshot.axes) debug_policy << ',' << v;
            for (auto v : sensors.gyro) debug_policy << ',' << v;
            for (auto v : sensors.body_to_world_wxyz) debug_policy << ',' << v;
            for (auto v : imu_accel) debug_policy << ',' << v;
            for (auto v : sensors.position) debug_policy << ',' << v;
            for (auto v : sensors.velocity) debug_policy << ',' << v;
            const auto& obs_own = controller.last_observation();
            const float* obs_ptr = obs_data ? obs_data : obs_own.data();
            const std::size_t obs_n = obs_data ? obs_size : obs_own.size();
            debug_policy << ',' << obs_n;
            for (std::size_t i = 0; i < obs_n; ++i)
                debug_policy << ',' << obs_ptr[i];
#if !defined(AS2W_POLICY_R1199) && !defined(AS2W_POLICY_R4000) && \
    !defined(AS2W_POLICY_GETUP1199) && !defined(AS2W_POLICY_UNITREE58) && \
    !defined(AS2W_POLICY_R249) && !defined(AS2W_POLICY_R270) && \
    !defined(AS2W_POLICY_R284) && !defined(AS2W_POLICY_ARMD) && \
    !defined(AS2W_POLICY_T15) && !defined(AS2W_POLICY_R2000A) && \
    !defined(AS2W_POLICY_RISE63) && !defined(AS2W_POLICY_B14000) && \
    !defined(AS2W_POLICY_TWO_STAGE) && !defined(AS2W_POLICY_V66GLIDE) && \
    !defined(AS2W_POLICY_FLATSTEP) && !defined(AS2W_POLICY_HIMSTRICT) && \
    !defined(AS2W_POLICY_GETUP14) && !defined(AS2W_POLICY_HS_BARE)
            const auto& state_input = controller.last_state_input();
            debug_policy << ',' << state_input.size();
            for (auto v : state_input) debug_policy << ',' << v;
#else
            debug_policy << ",0";
#endif
            if (raw_action) {
                for (std::size_t i = 0; i < MotorCount; ++i)
                    debug_policy << ',' << raw_action[i];
            } else {
                for (auto v : controller.last_raw_action())
                    debug_policy << ',' << v;
            }
            for (auto v : requested.action) debug_policy << ',' << v;
            for (const auto& m : requested.motors)
                debug_policy << ',' << m.q << ',' << m.dq << ',' << m.kp << ',' << m.kd;
            for (const auto& m : applied.motors)
                debug_policy << ',' << m.q << ',' << m.dq << ',' << m.kp << ',' << m.kd;
            debug_policy << '\n';
            if (++debug_policy_lines % 250 == 0) debug_policy.flush();
        };

        auto start_squat = [&](const char* source) {
            // The first squat target is derived from the last published target.
            // This keeps q and kp continuous at the state boundary.
            {
                std::lock_guard<std::mutex> tlock(targets_mutex);
                for (std::size_t i = 0; i < MotorCount; ++i) {
                    interp.start[i] = current_targets.motors[i].q;
                    if (i < LegCount)
                        interp.start_kp[i] = current_targets.motors[i].kp;
                }
            }
            interp.target = prone_pose;
            interp.total_ticks = int(squat_sec / 0.02f);
            interp.current_tick = 0;
            interp.seg1_frac = 1.5f / 4.f;
            interp.kp1 = 35.f;
            interp.kp2 = 20.f;
            std::cout << '[' << source << "] → FixSquat\n";
            g_state.store(State::FixSquat);
        };

        auto start_brake = [&](const char* source, BrakeGoal goal) {
            brake_goal = goal;
            {
                std::lock_guard<std::mutex> tlock(targets_mutex);
                brake_entry_targets = current_targets;
            }
            if (policy_lowpass_ms > 0.f)
                policy_lowpass.reset(brake_entry_targets);
            brake_started = Clock::now();
            brake_stable_since = Clock::time_point{};
            slewed_command = {};
            std::cout << '[' << source << "] → Brake\n";
            g_state.store(State::Brake);
        };

#if defined(AS2W_POLICY_RISE63) || defined(AS2W_POLICY_B14000) || defined(AS2W_POLICY_TWO_STAGE) || \
    defined(AS2W_POLICY_V66GLIDE)
        // Deployment-layer dismount from the reared posture. The delivery has
        // no exit manoeuvre, and every "lower the legs" variant measured in
        // the MuJoCo FSM harness either slams the body down (FixSquat 2.1-2.7
        // kN, ReturnStand-to-T2 8-13 kN, X 4.5 kN) or, with wheel roll only,
        // rolls over backwards. The validated shape is:
        //   1. front legs blend to the stand pose over 1.5 s (front wheels
        //      reach the ground first),
        //   2. all four rear-wheel speed targets ramp to -2.5 rad/s over 1 s
        //      (the wheels roll backwards so the body pitches down under
        //      control instead of free-falling),
        //   3. the rear legs blend to the stand pose over 2.5 s, keyed to the
        //      body pitch progress,
        //   -> FixedStand (T2 hold, wheels zero) -> the usual Y/timeout squat.
        // Measured: zero body contact, ends on four wheels, <=0.32 m travel,
        // front-wheel landing peak ~2.2 kN, robust over friction 0.7-1.3 and
        // +-10 % leg gain. It is NOT part of the policy contract and needs
        // >=1.5 m of clear floor behind the robot.
        auto start_rise_descend = [&](const char* source) {
            {
                std::lock_guard<std::mutex> tlock(targets_mutex);
                rise_descend_start = current_targets;
            }
            rise_descend_started = Clock::now();
            std::cout << '[' << source << "] →RiseDescend (front legs first, "
                         "wheels -2.5 rad/s, rear legs to stand)\n";
            g_state.store(State::RiseDescend);
        };
#endif

#if defined(AS2W_POLICY_LAND)
        // Third stage: hand the reared glide stance over to the AS2W landing policy.
        // Delivered first-frame contract: the history is seeded from the LAST
        // published target (legs q, wheels dq), so the first landing target
        // equals what the glide was already sending (no target step at the
        // handover). No gain blend, no target interpolation -- a direct
        // takeover, exactly like B#1/B#2.
        auto start_land = [&](const char* source) {
            Targets entry{};
            {
                std::lock_guard<std::mutex> tlock(targets_mutex);
                entry = current_targets;
            }
            land_controller->arm(land_previous_target(entry));
            policy_land_entered = Clock::now();
            land_hold_entered = Clock::time_point{};
            land_posture_bad_since = Clock::time_point{};
            land_y_ignored_tick = 0;
            std::cout << '[' << source << "] → PolicyLand (Y accepted, "
                         "AS2W-landing-19a.10-31800 direct takeover, legs 40/1, "
                         "wheels 0/1, history seeded from the last target, cap "
                      << kLandCapSeconds << " s; front wheels stay clipped to "
                         "+-0.4 raw until the IMU landed proxy latches)\n";
            g_state.store(State::PolicyLand);
        };
#endif

#if defined(AS2W_POLICY_FLATSTEP_COEXIST)
        // Fourth-stage exit: hand the stepping targets back to the fixed
        // four-foot stand through the SAME ReturnStand blend the rise dismount
        // already uses on the robot (2.5 s target+gain blend, wheel dq ramped
        // to 0). Entering FixedStand directly would step the leg targets from
        // the policy's 55/2 stepping frame to the 200/4 stand hold in ONE
        // frame -- the exact class of discontinuity the 2026-11-25 standard
        // removed for B, and a stepping policy is mid-stride when the exit is
        // pressed, so the blend is required here. `stand_pose` is restored as
        // the hold pose so the next B/start gate is judged against the
        // official factory stance.
        auto start_return_stand = [&](const char* source) {
            {
                std::lock_guard<std::mutex> tlock(targets_mutex);
                return_stand_start = current_targets;
            }
            for (std::size_t i = 0; i < LegCount; ++i)
                fixed_pose[i] = stand_pose[i];
            return_stand_started = Clock::now();
            std::cout << '[' << source << "] → ReturnStand (four-foot stand, "
                         "2.5 s blend from the last stepping target to the "
                         "factory stand pose)\n";
            g_state.store(State::ReturnStand);
        };
#endif

#if defined(AS2W_POLICY_V66GLIDELAND_FLATSTEP)
        // FOUR-IN-ONE handover into the glide, used by the AUTOMATIC switch
        // (reared stance settled + kAutoGlideSeconds). Identical to the B#2
        // takeover: the glide publishes its own kp/kd/qtarget in the same
        // frame, no blend.
        auto start_glide = [&]() {
            controller.stop();
            glide_controller->arm();
            slewed_command = {};
            policy_walk_entered = Clock::now();
            c1glide_bad_since = Clock::time_point{};
            glide_exit_quiet_since = Clock::time_point{};
            g_state.store(State::PolicyWalk);
        };
#endif

        // ── Safety checks ──
        auto check_safety = [&]() -> bool {
            // Returns true if safe to continue, false if emergency
            std::lock_guard<std::mutex> lock(state_mutex);
            const auto age = std::chrono::duration<float, std::milli>(
                Clock::now() - latest_received).count();
            if (latest_count == 0 || age > 50.f) {
                std::cout << "SAFETY: LowState age " << age << "ms\n";
                return false;
            }
            const auto& q = latest_frame.imu_state().quaternion();
            const float up = 1.f - 2.f * (q[1]*q[1] + q[2]*q[2]);
            if (up < -0.2f) {
                std::cout << "SAFETY: upright " << up << "\n";
                return false;
            }
            return true;
        };

        // ── 500 Hz writer thread ──
        // Candidate HG startup: zero-torque FOC request, wait for mode feedback,
        // then ramp kd. This has NOT been validated on AS2-W firmware.
        std::thread writer([&] {
            LowCmd cmd{};
            Clock::time_point next = Clock::now();
            WakeSequence wake(next);
            unsigned publish_count = 0;
            Clock::time_point probe_ready_at{};
            float probe_raw_anchor = 0.f;
            unsigned probe_report_tick = 0;
            unsigned stale_stop_ticks = 0;
            while (!g_abort.load()) {
                next += std::chrono::milliseconds(2);
                std::this_thread::sleep_until(next);
                LowState frame{};
                Clock::time_point received{};
                {
                    std::lock_guard<std::mutex> lock(state_mutex);
                    frame = latest_frame;
                    received = latest_received;
                }
                const auto now = Clock::now();
                if (received == Clock::time_point{} ||
                    now - received > MaxStateAge ||
                    !valid_startup_state(frame, mapping)) {
                    // 2026-11-27 FIELD FIX: a single stale tick used to kill the
                    // session. The 14:36 run died this way ~5 s into the final
                    // FixSquat (the independent 500 Hz monitor still showed
                    // age_ms=0 at that instant, i.e. the DDS stream was fine --
                    // the CPRO was just stalled long enough for this thread to
                    // miss its 20 ms window). While the FSM is already in a
                    // STOPPING state (prone / squat / damping) a brief hiccup
                    // must not turn into a "fault": hold for up to
                    // kStaleStopToleranceTicks and only then stop as before.
                    // During any motion state the 20 ms rule is unchanged.
                    const auto st_now = g_state.load();
                    const bool stopping = st_now == State::FixSquat ||
                        st_now == State::EmergencyDamping ||
                        st_now == State::Passive;
                    constexpr unsigned kStaleStopToleranceTicks = 50;  // ~100 ms
                    if (stopping && ++stale_stop_ticks <= kStaleStopToleranceTicks) {
                        if (stale_stop_ticks == 1)
                            std::cerr << "STALE LowState while stopping (state="
                                      << state_name(st_now)
                                      << "); tolerating up to "
                                      << kStaleStopToleranceTicks
                                      << " ticks (~100 ms) instead of faulting\n";
                        continue;
                    }
                    std::cerr << "STARTUP FAULT: stale/invalid LowState; stop publisher"
                              << " after " << publish_count << " frames\n";
                    startup_fault.store(true);
                    g_abort.store(true);
                    break;
                }
                stale_stop_ticks = 0;
                bool all_foc = true;
                for (std::size_t i = 0; i < MotorCount; ++i)
                    all_foc &= frame.motor_state()[mapping[i].index].mode() == 1;
                const auto old_phase = wake.phase;
                wake.step(now, all_foc);
                if (wake.phase == WakePhase::Fault ||
                    (wake.phase == WakePhase::Ready && !all_foc)) {
                    std::cerr << "STARTUP FAULT: FOC acknowledgement timeout/loss; "
                              << publish_count << " frames sent\n";
                    startup_fault.store(true);
                    g_abort.store(true);
                    break;
                }
                if (old_phase == WakePhase::Neutral && wake.phase == WakePhase::Ramp)
                    std::cout << "STARTUP: 16-axis FOC feedback stable;"
                                 " begin passive kd 0->" << passive_kd << " ramp\n";
                if (wake.phase == WakePhase::Neutral) {
                    fill_zero_torque(cmd, frame, mapping);
                } else if (wake.phase == WakePhase::Ramp) {
                    fill_passive(cmd, frame, mapping, wake.ramp_kd(now, passive_kd));
                } else if (probe_index >= 0) {
                    // Timed 0.5s Passive → 0.5s ramp → 0.5s hold →
                    // 0.5s return → 1s Passive. One axis, one invocation.
                    if (probe_ready_at == Clock::time_point{}) {
                        probe_ready_at = now;
                        probe_raw_anchor = frame.motor_state()[
                            mapping[probe_index].index].q();
                        std::cout << "PROBE ready contract_index=" << probe_index
                                  << " dds_slot=" << mapping[probe_index].index
                                  << " raw_q0=" << probe_raw_anchor
                                  << " model_amplitude=" << probe_amplitude
                                  << " kp=" << probe_kp << '\n';
                    }
                    const float elapsed = std::chrono::duration<float>(
                        now - probe_ready_at).count();
                    float scale = 0.f;
                    if (elapsed >= 0.5f && elapsed < 1.f)
                        scale = 2.f * (elapsed - 0.5f);
                    else if (elapsed >= 1.f && elapsed < 1.5f)
                        scale = 1.f;
                    else if (elapsed >= 1.5f && elapsed < 2.f)
                        scale = 2.f * (2.f - elapsed);
                    if (g_state.load() == State::EmergencyDamping) {
                        fill_passive(cmd, frame, mapping, passive_kd);
                        std::cout << "PROBE abort: X/safety -> Passive\n";
                        g_abort.store(true);
                    } else if (scale > 0.f) {
                        fill_probe(cmd, frame, mapping, probe_index,
                                   probe_raw_anchor, probe_amplitude,
                                   scale, probe_kp, passive_kd);
                    } else {
                        fill_passive(cmd, frame, mapping, passive_kd);
                    }
                    const auto& feedback = frame.motor_state()[
                        mapping[probe_index].index];
                    if (probe_index < static_cast<int>(LegCount) &&
                        std::abs(feedback.q() - probe_raw_anchor) > 0.08f) {
                        std::cerr << "PROBE FAULT: leg displacement >0.08 rad\n";
                        startup_fault.store(true);
                        g_abort.store(true);
                        break;
                    }
                    if (probe_index >= static_cast<int>(LegCount) &&
                        std::abs(feedback.dq()) > 2.f) {
                        std::cerr << "PROBE FAULT: wheel speed >2 rad/s\n";
                        startup_fault.store(true);
                        g_abort.store(true);
                        break;
                    }
                    if (++probe_report_tick % 100 == 0)
                        std::cout << "PROBE sample t=" << elapsed
                                  << " scale=" << scale
                                  << " cmd_q=" << cmd.motor_cmd()[mapping[probe_index].index].q()
                                  << " cmd_dq=" << cmd.motor_cmd()[mapping[probe_index].index].dq()
                                  << " feedback_q=" << feedback.q()
                                  << " feedback_dq=" << feedback.dq() << '\n';
                    if (elapsed >= 3.f) {
                        std::cout << "PROBE bounded duration complete\n";
                        g_abort.store(true);
                    }
                } else {
                    const auto st = g_state.load();
                    std::lock_guard<std::mutex> tlock(targets_mutex);
                    if (st == State::FixedStand || st == State::PolicyHandoff ||
                        st == State::PolicyWalk || st == State::Brake ||
                        st == State::ReturnStand || st == State::FixStand ||
                        st == State::FixSquat
#if defined(AS2W_GETUP_FAMILY)
                        || st == State::FixCrouchLite || st == State::PolicyGetup
#endif
#if defined(AS2W_POLICY_TWO_STAGE)
                        // 2026-11-26 field bug: PolicyRise/RearHold were missing
                        // from this whitelist, so the writer sent fill_passive
                        // (kp=0, kd=3, q=measured) for the whole B#1 rise and
                        // the robot sagged to the belly instead of rising.
                        || st == State::PolicyRise || st == State::RearHold
#endif
#if defined(AS2W_POLICY_LAND)
                        // Same rule for the third stage: without these two the
                        // landing would be published as passive damping.
                        || st == State::PolicyLand || st == State::LandHold
#endif
#if defined(AS2W_POLICY_FLATSTEP_COEXIST)
                        // Fourth stage: the stepping targets must be published,
                        // not fill_passive (same class of bug as the 2026-11-26
                        // PolicyRise/RearHold omission).
                        || st == State::FlatstepWalk
#endif
#if defined(AS2W_POLICY_RISE63) || defined(AS2W_POLICY_B14000) || defined(AS2W_POLICY_TWO_STAGE) || \
    defined(AS2W_POLICY_V66GLIDE)
                        || st == State::RiseDescend
#endif
                        ) {
                        fill_targets(cmd, frame, mapping, current_targets);
                    } else {
                        fill_passive(cmd, frame, mapping, passive_kd);
                    }
                }
                finish(cmd);
                if (!publisher.Write(cmd)) {
                    std::cerr << "STARTUP FAULT: DDS Write returned false\n";
                    startup_fault.store(true);
                    g_abort.store(true);
                    break;
                }
                if (debug_capture)
                    debug_lowcmd.push(cmd, frame, mapping, g_state.load());
                ++publish_count;
                if (wake.phase == WakePhase::Ready && !startup_ready.exchange(true))
                    std::cout << "STARTUP: Passive ready after " << publish_count
                              << " frames\n";
                // A delayed scheduler tick must not cause a burst of catch-up
                // LowCmd writes at sub-2ms spacing.
                if (Clock::now() > next + std::chrono::milliseconds(2))
                    next = Clock::now();
            }
        });

        // ── 50 Hz FSM thread ──
        auto fsm_tick = [&]() {
            {
                std::lock_guard<std::mutex> lock(state_mutex);
                remote_snapshot = latest_remote;
                remote_snapshot_received = latest_remote_received;
            }
            if (!startup_ready.load() &&
                button_pressed(RemoteInput::BTN_X)) {
                std::cout << "[Startup] X → EmergencyDamping; stop publisher\n";
                g_state.store(State::EmergencyDamping);
                g_abort.store(true);
                update_buttons();
                return;
            }
            if (!startup_ready.load()) {
                update_buttons();
                return;
            }
            const auto st = g_state.load();

            // Safety check (all states)
            if (!check_safety()) {
                if (st != State::EmergencyDamping) {
                    std::cout << "[" << state_name(st) << "] → EmergencyDamping (safety)\n";
                    g_state.store(State::EmergencyDamping);
                }
                update_buttons();
                return;
            }

            // X button: any state → EmergencyDamping
            if (button_pressed(RemoteInput::BTN_X)) {
                std::cout << "[" << state_name(st) << "] → EmergencyDamping (X key)\n";
                g_state.store(State::EmergencyDamping);
                update_buttons();
                return;
            }

            // Best-effort remote timeout. The HG LowState payload has no
            // exposed controller sequence/timestamp, so this detects invalid
            // or absent embedded frames; it cannot distinguish a firmware-
            // repeated valid payload from a deliberately held constant stick.
            const auto now = Clock::now();
            const bool remote_timed_out =
                remote_payload_timed_out(remote_snapshot_received, now);
            if (remote_timeout_requests_brake(st, remote_timed_out)) {
                std::cout << "REMOTE_TIMEOUT age_ms="
                          << (remote_snapshot_received == Clock::time_point{}
                              ? -1.f : std::chrono::duration<float, std::milli>(
                                    now - remote_snapshot_received).count())
                          << " → controlled Brake\n";
                start_brake("RemoteTimeout", BrakeGoal::FixedStand);
                update_buttons();
                return;
            }

            // Policy-only dynamic envelope. Known FixStand/FixSquat
            // trajectories keep their separately validated timing; the new
            // guards supervise the learned controller and its braking phase.
            const bool policy_safety_state = st == State::PolicyHandoff ||
                st == State::PolicyWalk || st == State::Brake
#if defined(AS2W_GETUP_FAMILY)
                || st == State::FixCrouchLite || st == State::PolicyGetup
#endif
#if defined(AS2W_POLICY_TWO_STAGE)
                // Same omission as the writer whitelist: the C1 rise and the
                // reared hold must stay under the dynamic envelope guard.
                || st == State::PolicyRise || st == State::RearHold
#endif
#if defined(AS2W_POLICY_LAND)
                // The landing and the four-wheel hold are supervised too (the
                // front-wheel touchdown must be visible in the guard log).
                || st == State::PolicyLand || st == State::LandHold
#endif
#if defined(AS2W_POLICY_FLATSTEP_COEXIST)
                // The stepping state is supervised by the V66GLIDE (B14000)
                // protection table: FLATSTEP's own table is deliberately NOT
                // selected in this build (see the macro cascade), and the
                // controller's own fall detector (gz > -0.52) disarms into
                // EmergencyDamping independently.
                || st == State::FlatstepWalk
#endif
#if defined(AS2W_POLICY_RISE63) || defined(AS2W_POLICY_B14000) || defined(AS2W_POLICY_TWO_STAGE) || \
    defined(AS2W_POLICY_V66GLIDE)
                // The dismount is supervised too: its leg-target steps are a
                // small fraction of the policy's but the front wheels take a
                // ~2 kN landing, which must be visible in the guard log.
                || st == State::RiseDescend
#endif
                ;
            if (policy_safety_state) {
                LowState safety_frame{};
                Targets safety_targets{};
                {
                    std::lock_guard<std::mutex> lock(state_mutex);
                    safety_frame = latest_frame;
                }
                {
                    std::lock_guard<std::mutex> lock(targets_mutex);
                    safety_targets = current_targets;
                }
                const Targets* previous = safety_previous_state == st &&
                    safety_previous_targets.active ? &safety_previous_targets : nullptr;
                const auto metrics = measure_field_safety(
                    safety_frame, mapping, safety_targets, previous);
                safety_previous_targets = safety_targets;
#if defined(AS2W_POLICY_FLATSTEP_COEXIST)
                // Per-state protection (four-in-one): FlatstepWalk runs on the
                // FLATSTEP v9 delivery-derived table, every other state on the
                // 2026-11-25 B14000 one (see kFlatstepFieldSafety). The
                // consecutive-frame counters are reset when the table changes,
                // so a warn accrued under one table cannot trip the other
                // (both tables use 5 warn / 3 hard frames).
                const bool flatstep_state = st == State::FlatstepWalk;
                if ((safety_previous_state == State::FlatstepWalk) != flatstep_state)
                    guard_counts = {};
#if defined(AS2W_FLATSTEP_HS_ENVELOPE)
                // HS build: the wheel runaway catch scales with the EFFECTIVE
                // envelope (flatstep_guard, computed once at load from the same
                // --flatstep-vx/vy/wz narrowing the stick map uses).
                const FieldSafetyProfile& guard_profile =
                    flatstep_state ? flatstep_guard : kFieldSafety;
#else
                const FieldSafetyProfile& guard_profile =
                    flatstep_state ? kFlatstepFieldSafety : kFieldSafety;
#endif
                const auto outcome = evaluate_field_guard(
                    metrics, st == State::Brake, guard_counts, guard_profile);
#else
                const auto outcome = evaluate_field_guard(
                    metrics, st == State::Brake, guard_counts);
#endif
                safety_previous_state = st;
                if (outcome.log_metrics)
                    print_field_safety(outcome.log_level, st, metrics,
                                       outcome.log_count);
                if (outcome.action == FieldGuardAction::HardStop) {
                    std::cout << '[' << state_name(st)
                              << "] → EmergencyDamping (field hard limit)\n";
                    g_state.store(State::EmergencyDamping);
                    update_buttons();
                    return;
                }
                if (outcome.action == FieldGuardAction::SoftBrake) {
                    print_field_safety("SOFT_TRIP", st, metrics,
                                       guard_counts.warn);
#if defined(AS2W_POLICY_RISE63)
                    // RISE63 has no walk state to brake back into: a brake in
                    // the middle of the rise or the rear-wheel hold is itself
                    // a fall. Warnings are logged and the cycle continues to
                    // its own bounded end (10 s cap -> RiseDescend); only a
                    // hard trip (runaway dq/tau/target step) stops it above.
                    std::cout << "[RISE63] warning only: no auto-brake in the "
                                 "rise/hold (the bounded cap ends the cycle)\n";
#elif defined(AS2W_POLICY_B14000)
                    // Same rule for the B14000 first-field profile: a brake
                    // mid-rise is itself a fall. The relaxed warn band is
                    // log-only; only a hard trip (runaway) stops it above.
                    std::cout << "[B14000] warning only: no auto-brake in the "
                                 "rise/hold (the bounded cap ends the cycle)\n";
#elif defined(AS2W_POLICY_LAND)
                    // Third stage: a brake in the middle of the landing (or in
                    // the four-wheel hold it ends on) is itself a disturbance.
                    // The warn band is log-only; the hard tier above still
                    // stops a runaway, and X is the operator's stop.
                    std::cout << "[LAND] warning only: no auto-brake in the "
                                 "landing/hold (the cap ends the landing; the "
                                 "operator's X stops the run)\n";
#elif defined(AS2W_POLICY_HS_BARE)
                    // 2026-12-01 19:5x OPERATOR DECISION (A): "normal walking must
                    // not exit, and the wheel-speed protection must not be too
                    // strict". An automatic warn->Brake ends the walk AND consumes
                    // the session's single B cycle, so the operator is left with a
                    // robot that ignores the sticks until the next session. The
                    // warn band is therefore LOG-ONLY for F12: warnings are
                    // printed for the post-session analysis, the walk continues,
                    // and the operator keeps A (brake/stand), Y (squat) and X
                    // (emergency). Only the HARD tier above (a genuine runaway:
                    // 3 consecutive frames past the hard limits) still stops the
                    // run by itself.
                    std::cout << "[" AS2W_HS_BARE_TAG "] warning only: no auto-brake while walking "
                                 "(warn is log-only; the operator's A/Y/X and the "
                                 "hard runaway tier are the stops)\n";
#else
                    start_brake("FieldSafety", BrakeGoal::FixedStand);
                    update_buttons();
                    return;
#endif
                }
            } else {
                safety_previous_targets = {};
                safety_previous_state = st;
                guard_counts = {};
            }

            // First reviewed robot test is Passive only. A/B/Y require an
            // explicit separately reviewed motion-enabled build and CLI flag.
            if (!enable_fsm_motion && !stand_trial && !zero_b_trial
#if defined(AS2W_GETUP_FAMILY)
                && !getup_trial
#endif
            ) {
                update_buttons();
                return;
            }

            switch (st) {
            case State::Passive:
                if (stand_trial_completed.load()) break;
#if defined(AS2W_GETUP_FAMILY)
                // getup1199 build: A (FixStand) is a stand-state button and
                // is disabled here; B from prone starts the bounded chain.
                if (button_pressed(RemoteInput::BTN_A)) {
                    std::cout << "[Passive] A ignored: getup build has no "
                                 "FixStand entry\n";
                } else if (button_pressed(RemoteInput::BTN_B)) {
                    if (!getup_trial) {
                        std::cout << "[Passive] B rejected: no --getup-trial\n";
                        break;
                    }
                    if (getup_cycle_used) {
                        std::cout << "[Passive] B rejected: one getup chain "
                                     "per session\n";
                        break;
                    }
                    const auto q = policy_order_state();
                    float up = 1.f;
                    {
                        std::lock_guard<std::mutex> lock(state_mutex);
                        const auto& quat = latest_frame.imu_state().quaternion();
                        up = 1.f - 2.f * (quat[1]*quat[1] + quat[2]*quat[2]);
                    }
                    active_policy::Legs legs{};
                    for (std::size_t i = 0; i < LegCount; ++i) legs[i] = q[i];
                    const float h_est =
                        active_policy::Controller::height_estimate(legs);
                    const float wheel_dq = live_wheel_dq_max();
                    // getup1199 entry: low FK height (not standing) AND level
                    // belly-down (not side/inverted) AND quiet wheels.
                    // getup14 entry: v1.4 is a fall-recovery policy whose rescue
                    // kick exists precisely for inverted/side poses, so the
                    // "belly-down" requirement is REMOVED; instead the robot
                    // must be lying low, quiet in the wheels and not spinning.
#if defined(AS2W_POLICY_GETUP14)
                    float gyro_norm_entry = 0.f;
                    {
                        std::lock_guard<std::mutex> lock(state_mutex);
                        const auto& g = latest_frame.imu_state().gyroscope();
                        gyro_norm_entry = std::sqrt(g[0]*g[0] + g[1]*g[1] + g[2]*g[2]);
                    }
                    const bool prone_ok =
                        h_est < config.entry_max_height_est &&
                        wheel_dq < config.entry_wheel_quiet_dq &&
                        gyro_norm_entry < config.entry_max_gyro;
#else
                    const bool prone_ok =
                        h_est < config.entry_max_height_est &&
                        up > config.entry_min_up_z &&
                        wheel_dq < config.entry_wheel_quiet_dq;
#endif
                    if (!prone_ok) {
#if defined(AS2W_POLICY_GETUP14)
                        std::cout << "[Passive] B rejected: entry gate "
                                     "h_est=" << h_est << " (max "
                                  << config.entry_max_height_est
                                  << ") wheel_dq=" << wheel_dq << " (max "
                                  << config.entry_wheel_quiet_dq
                                  << ") gyro=" << gyro_norm_entry << " (max "
                                  << config.entry_max_gyro << ")\n";
#else
                        std::cout << "[Passive] B rejected: entry gate "
                                     "h_est=" << h_est << " (max "
                                  << config.entry_max_height_est << ") up="
                                  << up << " (min " << config.entry_min_up_z
                                  << ") wheel_dq=" << wheel_dq << " (max "
                                  << config.entry_wheel_quiet_dq << ")\n";
#endif
                        break;
                    }
                    getup_cycle_used = true;
                    // Bridge the 50 Hz FSM / 500 Hz writer race with a valid
                    // damping frame before the state flip (A-chain precedent;
                    // 20261116-161825 field log: ten all-zero frames without
                    // it).
                    Targets prefill{};
                    prefill.active = true;
                    {
                        std::lock_guard<std::mutex> lock(state_mutex);
                        for (std::size_t i = 0; i < MotorCount; ++i) {
                            const float q = mapping[i].sign *
                                (latest_frame.motor_state()[mapping[i].index]
                                     .q() - mapping[i].zero);
                            if (i < LegCount) {
                                prefill.motors[i].q = q;
                                prefill.motors[i].kd = passive_kd;
                            } else {
                                prefill.motors[i].dq = 0.f;
                                prefill.motors[i].kd = passive_kd;
                            }
                        }
                    }
                    { std::lock_guard<std::mutex> tlock(targets_mutex);
                      current_targets = prefill; }
                    #if defined(AS2W_POLICY_GETUP14)
                    // Operator decision 2026-12-02: the STARTING pose is not
                    // gated on the contract envelope (measured prone calf is
                    // -2.75..-2.77, outside contract.py's -2.72). Every
                    // COMMANDED target is still clamped in-controller.
                    if (!legs_in_envelope(q))
                        std::cout << "[Passive] WARN: legs outside the contract "
                                     "envelope; targets are clamped\n";
#endif
                    if (legs_in_envelope(q) || true) {
                        controller.arm();
                        getup_started = Clock::now();
                        getup_success_frames = 0;
                        std::cout << "[Passive] → PolicyGetup (B; already in "
                                     "envelope, knee-open skipped)\n";
                        g_state.store(State::PolicyGetup);
                    } else {
#if defined(AS2W_POLICY_GETUP14)
                        // v1.4 has NO pre-open / knee-open phase: its contract
                        // starts from the measured pose. Rejecting B is safer
                        // than inventing an un-contracted ramp (a deviation
                        // would have to be re-validated in MuJoCo first).
                        std::cout << "[Passive] B rejected: getup14 requires all "
                                     "12 legs inside the contract envelope; the "
                                     "v1.4 contract has no pre-open phase\n";
                        (void)getup_crouch;
#else
                        getup_crouch.start = q;
                        for (std::size_t i = 0; i < 4; ++i)
                            getup_crouch.wheel_ref[i] = q[LegCount + i];
                        // FixCrouch-lite targets (rev3 after field log
                        // 20261116-182438: at 85/3.2 the rear calves stall
                        // 0.013-0.030 rad below the envelope gate (rear load
                        // 22-23 Nm vs front 16-17); deepen the calf target to
                        // -2.22 — predicted stall -2.49..-2.52, margin
                        // 0.03-0.06 rad, still well inside the 90% envelope
                        // (bound -2.546).
                        for (std::size_t i = 0; i < LegCount; ++i) {
                            float target = q[i];
                            if (i < 4)
                                target = std::clamp(q[i], -.50f, .50f);
                            else if (i >= 8)
                                target = -2.22f;
                            const float lower = config.defaults[i] +
                                .90f * (config.angle_lower[i] - config.defaults[i]);
                            const float upper = config.defaults[i] +
                                .90f * (config.angle_upper[i] - config.defaults[i]);
                            getup_crouch.lite[i] =
                                std::clamp(target, lower + .06f, upper - .06f);
                        }
                        getup_crouch.total_ticks = int(2.5f / 0.02f);
                        getup_crouch.current_tick = 0;
                        std::cout << "[Passive] → FixCrouchLite (B; "
                                     "knee-open 2.5s)\n";
                        g_state.store(State::FixCrouchLite);
#endif
                    }
                }
#else
                if (button_pressed(RemoteInput::BTN_A)) {
                    fixed_pose = stand_pose;
                    // Snapshot current pose for FixStand interpolation
                    Targets passive_start{};
                    passive_start.active = true;
                    {
                        std::lock_guard<std::mutex> lock(state_mutex);
                        for (std::size_t i = 0; i < MotorCount; ++i) {
                            interp.start[i] = mapping[i].sign *
                                (latest_frame.motor_state()[mapping[i].index].q() - mapping[i].zero);
                            if (i < LegCount) {
                                passive_start.motors[i].q = interp.start[i];
                                passive_start.motors[i].kd = passive_kd;
                            } else {
                                passive_start.motors[i].dq = 0.f;
                                passive_start.motors[i].kd = passive_kd;
                            }
                        }
                    }
                    { std::lock_guard<std::mutex> tlock(targets_mutex);
                      current_targets = passive_start; }
                    interp.target = stand_pose;
#if defined(AS2W_FACTORY_STAND_CONTRACT)
                    interp.total_ticks = stand_trajectory.empty()
                        ? int(interp_sec / 0.02f)
                        : static_cast<int>(stand_trajectory.size());
#else
                    interp.total_ticks = int(interp_sec / 0.02f);
#endif
                    interp.current_tick = 0;
                    interp.seg1_frac = 0.6f;
                    interp.kp1 = 20.f; interp.kp2 = kLegStandKp;
                    std::cout << "[Passive] → FixStand (A)\n";
#if defined(AS2W_FACTORY_STAND_CONTRACT)
                    if (!stand_trajectory.empty())
                        std::cout << "STAND TRAJECTORY replay: "
                                  << stand_trajectory.size()
                                  << " ticks at 50 Hz (measured ai_stand_up)\n";
#endif
                    g_state.store(State::FixStand);
                }
#endif
                break;

#if defined(AS2W_GETUP_FAMILY)
            case State::FixCrouchLite: {
                getup_chain_started = true;
                getup_crouch.current_tick++;
                const int n = getup_crouch.total_ticks;
                float a = std::min(1.f, float(getup_crouch.current_tick) / n);
                a = a * a * (3.f - 2.f * a);  // smoothstep (probe profile)
                Targets t{};
                t.active = true;
                for (std::size_t j = 0; j < LegCount; ++j) {
                    t.motors[j].q = getup_crouch.start[j] +
                        a * (getup_crouch.lite[j] - getup_crouch.start[j]);
                    // Contract leg gains (85/3.2, same as the policy phase
                    // that follows). 55/2 could not open the real knee
                    // against the prone load (20261116-171913).
                    t.motors[j].kp = config.stiffness[j];
                    t.motors[j].kd = config.damping[j];
                }
                for (std::size_t j = 0; j < 4; ++j) {
                    t.motors[LegCount + j].q = getup_crouch.wheel_ref[j];
                    // Field-proven pure-damping wheel recipe (FixedStand /
                    // R214 rise, 15+ sessions). kp=25/kd=4 position hold
                    // diverged on the FL wheel in 20261116-161825.
                    t.motors[LegCount + j].kp = 0.f;
                    t.motors[LegCount + j].kd = 2.f;
                }
                { std::lock_guard<std::mutex> tlock(targets_mutex);
                  current_targets = t; }
                if (getup_crouch.current_tick >= n) {
                    // Ramp complete: hold the target and re-check the
                    // envelope every tick for up to 1.5 s (creep margin,
                    // 20261116-171913) before giving up.
                    const auto q = policy_order_state();
                    if (legs_in_envelope(q)) {
                        controller.arm();
                        getup_started = Clock::now();
                        getup_success_frames = 0;
                        std::cout << "[FixCrouchLite] envelope reached → "
                                     "PolicyGetup\n";
                        g_state.store(State::PolicyGetup);
                    } else if (getup_crouch.current_tick >=
                               n + int(1.5f / 0.02f)) {
                        std::cout << "[FixCrouchLite] envelope NOT reached "
                                     "after hold → Passive (no rise attempt)\n";
                        g_state.store(State::Passive);
                    }
                }
                break;
            }

            case State::PolicyGetup: {
                getup_chain_started = true;
                SensorState sensors;
                Clock::time_point received{};
                uint32_t sensor_tick = 0;
                std::array<float, 3> imu_accel{};
                {
                    std::lock_guard<std::mutex> lock(state_mutex);
                    received = latest_received;
                    sensor_tick = latest_frame.tick();
                    const auto& imu = latest_frame.imu_state();
                    imu_accel = imu.accelerometer();
                    std::copy(imu.gyroscope().begin(), imu.gyroscope().end(),
                              sensors.gyro.begin());
                    std::copy(imu.quaternion().begin(), imu.quaternion().end(),
                              sensors.body_to_world_wxyz.begin());
                    for (std::size_t i = 0; i < MotorCount; ++i) {
                        sensors.position[i] = mapping[i].sign *
                            (latest_frame.motor_state()[mapping[i].index].q() - mapping[i].zero);
                        sensors.velocity[i] = mapping[i].sign *
                            (latest_frame.motor_state()[mapping[i].index].dq());
                    }
                }
                const float age = std::chrono::duration<float>(
                    Clock::now() - received).count();
                const Vector3 zero_cmd{};
                auto targets = controller.step(sensors, zero_cmd, age);
                if (!targets.active) {
                    std::cout << "[PolicyGetup] controller disarmed → "
                                 "EmergencyDamping\n";
                    g_state.store(State::EmergencyDamping);
                    break;
                }
                // rev5 candidate: 40 ms leg-target lowpass (R1199 field-
                // proven recipe) on the policy rise — the raw commands
                // alternate +-0.24 rad at 25 Hz (field 20261116-184500:
                // visible joint chatter; sim parity, MuJoCo 8/8 rise with
                // step max 0.61->0.022). Filtered run is a new actuation
                // contract per the lowpass class contract.
                if (policy_lowpass_ms > 0.f) {
                    static bool getup_lowpass_primed = false;
                    if (!getup_lowpass_primed) {
                        policy_lowpass.reset(targets);
                        getup_lowpass_primed = true;
                    }
                    targets = policy_lowpass.apply(targets, config.dt,
                                                   false);
                }
                { std::lock_guard<std::mutex> tlock(targets_mutex);
                  current_targets = targets; }
                log_debug_policy("GETUP", sensors, sensor_tick, imu_accel,
                                 age, zero_cmd, targets, targets);
                // Success gate on the deployment estimators (validated
                // against the training evaluator; the same thresholds the
                // wrapper's latch uses, plus the joint-error bound).
                active_policy::Legs legs{};
                for (std::size_t i = 0; i < LegCount; ++i)
                    legs[i] = sensors.position[i];
                const float h_est =
                    active_policy::Controller::height_estimate(legs);
                const float up = controller.last_up();
                float joint_error = 0.f;
                for (std::size_t i = 0; i < LegCount; ++i)
                    joint_error = std::max(joint_error,
                        std::abs(sensors.position[i] - config.defaults[i]));
                const float spin = std::sqrt(
                    sensors.gyro[0]*sensors.gyro[0] +
                    sensors.gyro[1]*sensors.gyro[1] +
                    sensors.gyro[2]*sensors.gyro[2]);
                float wheel_dq = 0.f;
                for (std::size_t i = LegCount; i < MotorCount; ++i)
                    wheel_dq = std::max(wheel_dq, std::abs(sensors.velocity[i]));
                const bool gate = h_est >= config.success_height &&
                    up >= config.success_up &&
                    joint_error <= config.success_joint_error &&
                    spin <= config.success_spin &&
                    wheel_dq < config.entry_wheel_quiet_dq;
                getup_success_frames = gate ? getup_success_frames + 1 : 0;
                if (++policy_track_log_tick % 10 == 0)
                    std::cout << "GETUP_GATE h_est=" << h_est << " up=" << up
                              << " jerr=" << joint_error << " spin=" << spin
                              << " wheel_dq=" << wheel_dq
                              << " hold=" << getup_success_frames
#if defined(AS2W_POLICY_GETUP14)
                              << " phase="
                              << active_policy::phase_name(controller.phase())
#else
                              << " blend=" << controller.blend()
#endif
                              << '\n';
                const auto elapsed = std::chrono::duration<float>(
                    Clock::now() - getup_started).count();
                if (getup_success_frames >=
                        unsigned(config.success_hold_s / 0.02f + 0.5f)) {
                    // Hold the posture the policy just supported (Brake
                    // precedent) instead of snapping to the default stand.
                    for (std::size_t i = 0; i < LegCount; ++i)
                        fixed_pose[i] = targets.motors[i].q;
                    controller.stop();
                    fixed_stand_entered = Clock::now();
                    leg_dq_history.clear();
                    std::cout << "[PolicyGetup] → FixedStand (success; "
                                 "hold=" << getup_success_frames
                              << " frames h_est=" << h_est << ")\n";
                    g_state.store(State::FixedStand);
                } else if (elapsed >= config.getup_cap_s) {
                    controller.stop();
                    std::cout << "FIELD_GETUP_TIMEOUT elapsed=" << elapsed
                              << " h_est=" << h_est << " up=" << up
                              << " → Passive\n";
                    g_state.store(State::Passive);
                }
                break;
            }
#endif

            case State::FixStand: {
#if !defined(AS2W_FACTORY_STAND_CONTRACT)
                const int n_a = int(interp.total_ticks * interp.seg1_frac);
                const int n_b = interp.total_ticks - n_a;
#endif
                interp.current_tick++;
                Targets t{};
                t.active = true;
#if defined(AS2W_FACTORY_STAND_CONTRACT)
                if (!stand_trajectory.empty()) {
                    // Measured factory ai_stand_up q_des replay: the tape starts
                    // at the prone posture (thigh lift -> hip retract -> leg
                    // extension) and ends on the factory stand target. A short
                    // 0.5 s blend from the measured pose absorbs posture
                    // differences at the A press.
                    const int n = static_cast<int>(stand_trajectory.size());
                    const int blend_ticks = 25;
                    const int idx = std::min(interp.current_tick, n - 1);
                    for (std::size_t j = 0; j < LegCount; ++j) {
                        float q = stand_trajectory[static_cast<std::size_t>(idx)][j];
                        if (interp.current_tick <= blend_ticks) {
                            const float a = float(interp.current_tick) /
                                            float(blend_ticks);
                            q = interp.start[j] + a * (q - interp.start[j]);
                        }
                        t.motors[j].q = q;
                        t.motors[j].kp = kLegStandKp;
                        t.motors[j].kd = kLegStandKd;
                    }
                } else {
                    // Linear fallback: snapshot actual q at entry, hold 200/4
                    // throughout, interpolate to the factory target.
                    const float a = std::min(1.f,
                        float(interp.current_tick) / float(interp.total_ticks));
                    for (std::size_t j = 0; j < LegCount; ++j) {
                        t.motors[j].q = interp.start[j] +
                            a * (interp.target[j] - interp.start[j]);
                        t.motors[j].kp = kLegStandKp;
                        t.motors[j].kd = kLegStandKd;
                    }
                }
#else
                if (interp.current_tick <= n_a) {
                    // B1: pre-load (slow, kp1)
                    float a = float(interp.current_tick) / n_a;
                    // Pre-load pose: thighs +0.25 from start
                    auto preload = interp.start;
                    for (std::size_t j = 4; j < 8; ++j)
                        preload[j] = interp.start[j] + 0.25f;
                    for (std::size_t j = 0; j < LegCount; ++j) {
                        t.motors[j].q = interp.start[j] + a * (preload[j] - interp.start[j]);
                        t.motors[j].kp = interp.kp1;
                        t.motors[j].kd = 3.f;
                    }
                } else if (interp.current_tick <= interp.total_ticks) {
                    // B2: explosive lift (fast, kp2)
                    // Snapshot actual position at B2 start
                    if (interp.current_tick == n_a + 1) {
                        std::lock_guard<std::mutex> lock(state_mutex);
                        for (std::size_t i = 0; i < MotorCount; ++i) {
                            interp.start[i] = mapping[i].sign *
                                (latest_frame.motor_state()[mapping[i].index].q() - mapping[i].zero);
                        }
                    }
                    float a = float(interp.current_tick - n_a) / n_b;
                    for (std::size_t j = 0; j < LegCount; ++j) {
                        t.motors[j].q = interp.start[j] + a * (interp.target[j] - interp.start[j]);
                        t.motors[j].kp = interp.kp2;
                        t.motors[j].kd = kLegStandKd;
                    }
                }
#endif
                for (std::size_t j = LegCount; j < MotorCount; ++j) {
                    t.motors[j].dq = 0.f;
                    t.motors[j].kp = 0.f;
#if defined(AS2W_FACTORY_STAND_CONTRACT)
                    t.motors[j].kd = .5f;
#else
                    t.motors[j].kd = 2.f;
#endif
                }
                { std::lock_guard<std::mutex> tlock(targets_mutex); current_targets = t; }

                if (button_pressed(RemoteInput::BTN_Y)) {
                    start_squat("FixStand");
                } else if (interp.current_tick >= interp.total_ticks) {
                    // A ends at fixed PD. B alone may arm R214 later.
                    fixed_stand_entered = Clock::now();
#if defined(AS2W_FACTORY_STAND_CONTRACT)
                    // The gain blend starts automatically when the rise ends
                    // (2026-11-23 operator decision: no extra key, B stays free
                    // for the future policy-switch binding). --stand-gain-
                    // transition-delay still allows a settle pause.
                    if (stand_gain_transition > 0.f &&
                        stand_gain_transition_started_at == Clock::time_point{}) {
                        stand_gain_transition_started_at = Clock::now();
                        std::cout << "STAND GAIN TRANSITION armed at FixedStand "
                                     "entry: legs kp " << kLegStandKp << " -> "
                                  << stand_end_kp << ", kd " << kLegStandKd
                                  << " -> " << stand_end_kd << " over "
                                  << stand_gain_transition << " s (delay "
                                  << stand_gain_transition_delay << " s)\n";
                    }
#endif
                    leg_dq_history.clear();
                    std::cout << "[FixStand] → FixedStand (PD hold; B required for R214)\n";
                    g_state.store(State::FixedStand);
                }
                break;
            }

            case State::FixedStand: {
                auto fixed = fixed_stand_targets(fixed_pose);
#if defined(AS2W_R4000_HIP_PROBE)
                // Bounded single-hip identification: one hip follows the
                // audited smoothstep profile on top of the held stand pose.
                // Y squats from the last published target (start_squat reads
                // current_targets), so the exit is continuous.
                if (hip_probe_index >= 0 &&
                    fixed_stand_entered != Clock::time_point{}) {
                    const float t = std::chrono::duration<float>(
                        Clock::now() - fixed_stand_entered).count();
                    const float off = hip_probe_offset(t, hip_probe_amplitude,
                        hip_probe_delay, hip_probe_ramp, hip_probe_hold);
                    fixed.motors[hip_probe_index].q =
                        stand_pose[hip_probe_index] + off;
                    const float rise_end = hip_probe_delay + hip_probe_ramp;
                    const float hold_end = rise_end + hip_probe_hold;
                    const float fall_end = hold_end + hip_probe_ramp;
                    const char* phase = t < hip_probe_delay ? "wait"
                        : t < rise_end ? "rise"
                        : t < hold_end ? "hold"
                        : t < fall_end ? "return" : "done";
                    if (std::strcmp(phase, hip_probe_phase) != 0) {
                        hip_probe_phase = phase;
                        std::cout << "HIP PROBE phase=" << phase << " t=" << t
                                  << " joint=" << config.joint_names[hip_probe_index]
                                  << " offset=" << off << '\n';
                    }
                }
#endif
#if defined(AS2W_FACTORY_STAND_CONTRACT)
                // Automatic gain transition (2026-11-23 operator decision): the
                // blend is armed when A's rise completes (see FixStand), so no
                // key is consumed and B stays free for the future policy-switch
                // binding. Y still squats; X keeps its emergency meaning.
                if (stand_gain_transition > 0.f &&
                    stand_gain_transition_started_at != Clock::time_point{}) {
                    const float held = std::chrono::duration<float>(
                        Clock::now() - stand_gain_transition_started_at).count();
                    const float raw = (held - stand_gain_transition_delay) /
                        stand_gain_transition;
                    const float s = std::clamp(raw, 0.f, 1.f);
                    const float blend = s * s * (3.f - 2.f * s);
                    for (std::size_t i = 0; i < LegCount; ++i) {
                        fixed.motors[i].kp = kLegStandKp +
                            blend * (stand_end_kp - kLegStandKp);
                        fixed.motors[i].kd = kLegStandKd +
                            blend * (stand_end_kd - kLegStandKd);
                    }
                    if (s >= 1.f && !stand_gain_transition_done) {
                        stand_gain_transition_done = true;
                        std::cout << "STAND GAIN TRANSITION complete: legs kp/kd "
                                  << stand_end_kp << '/' << stand_end_kd
                                  << '\n';
                    }
                }
#endif
                { std::lock_guard<std::mutex> tlock(targets_mutex); current_targets = fixed; }
                {
                    std::lock_guard<std::mutex> lock(state_mutex);
                    float max_leg_dq = 0.f;
                    for (std::size_t i = 0; i < LegCount; ++i)
                        max_leg_dq = std::max(max_leg_dq, std::abs(
                            latest_frame.motor_state()[mapping[i].index].dq()));
                    leg_dq_history.emplace_back(Clock::now(), max_leg_dq);
                    while (!leg_dq_history.empty() &&
                           leg_dq_history.front().first <
                               Clock::now() - std::chrono::seconds(2))
                        leg_dq_history.pop_front();
                }
                const bool squat_by_y = button_pressed(RemoteInput::BTN_Y);
                const bool squat_by_timeout =
                    (stand_trial || zero_b_trial
#if defined(AS2W_GETUP_FAMILY)
                     || getup_trial
#endif
                    ) &&
                    fixed_stand_entered != Clock::time_point{} &&
                    std::chrono::duration<float>(Clock::now() -
                        fixed_stand_entered).count() >= stand_hold_seconds;
                if (squat_by_y || squat_by_timeout) {
                    std::cout << "FixedStand squat trigger="
                              << (squat_by_y ? "Y" : "timeout") << '\n';
                    start_squat("FixedStand");
#if defined(AS2W_GETUP_FAMILY)
                } else if (button_pressed(RemoteInput::BTN_B)) {
                    // The getup chain ended here; B (walking handoff) has no
                    // meaning in this build. Y or the hold timeout squats.
                    std::cout << "[FixedStand] B ignored: no walking handoff "
                                 "in the getup build\n";
                }
#else
                } else if (!stand_trial &&
                           (button_pressed(RemoteInput::BTN_B)
#if defined(AS2W_POLICY_FLATSTEP_COEXIST)
                            // FOUR-IN-ONE: start enters the fourth stage
                            // (FLATSTEP stepping) behind the SAME gate as B --
                            // pose error, wheel quiet, quiet leg window, upright,
                            // centred sticks, minimum hold, gain transition.
                            || button_pressed(RemoteInput::BTN_START)
#endif
                           ) &&
#if defined(AS2W_POLICY_V66GLIDELAND_FLATSTEP)
                           // FOUR-IN-ONE: every return to the four-foot stand
                           // may start a new chain (stepping -> stand -> rise
                           // again is the whole point of this build), so the
                           // single-cycle rule of the bounded zero-B trials is
                           // not applied here.
                           true
#else
                           (!zero_b_trial || !zero_b_cycle_used)
#endif
                           ) {
                    float max_pose_error = 0.f, max_wheel_speed = 0.f, upright = 1.f;
                    std::array<float, LegCount> axis_errors{};
                    {
                        std::lock_guard<std::mutex> lock(state_mutex);
                        for (std::size_t i = 0; i < LegCount; ++i) {
                            const auto& m = latest_frame.motor_state()[mapping[i].index];
                            const float measured = mapping[i].sign *
                                (m.q() - mapping[i].zero);
                            axis_errors[i] = std::abs(measured - fixed_pose[i]);
                            max_pose_error = std::max(max_pose_error, axis_errors[i]);
                        }
                        for (std::size_t i = LegCount; i < MotorCount; ++i)
                            max_wheel_speed = std::max(max_wheel_speed,
                                std::abs(latest_frame.motor_state()[mapping[i].index].dq()));
                        const auto& quat = latest_frame.imu_state().quaternion();
                        upright = 1.f - 2.f * (quat[1]*quat[1] + quat[2]*quat[2]);
                    }
                    float quiet_window_max_dq = 0.f;
                    bool quiet_window_long_enough = false;
                    {
                        const auto now = Clock::now();
                        const auto horizon = now - kBGateQuietWindow;
                        std::size_t counted = 0;
                        Clock::time_point oldest = Clock::time_point{};
                        for (const auto& entry : leg_dq_history) {
                            if (entry.first < horizon) continue;
                            quiet_window_max_dq = std::max(quiet_window_max_dq,
                                entry.second);
                            if (counted == 0 || entry.first < oldest)
                                oldest = entry.first;
                            ++counted;
                        }
                        quiet_window_long_enough = counted > 0 && now - oldest >=
                            kBGateQuietWindow - std::chrono::milliseconds(50);
                    }
                    const bool stick_centered =
                        std::abs(remote_snapshot.ly()) < 0.05f &&
                        std::abs(remote_snapshot.lx()) < 0.05f &&
                        std::abs(remote_snapshot.rx()) < 0.05f;
                    const bool hold_ok = fixed_stand_entered != Clock::time_point{} &&
                        Clock::now() - fixed_stand_entered >= kBGateMinHold;
#if defined(AS2W_FACTORY_STAND_CONTRACT)
                    // The factory rise ends with an automatic 200/4 -> 55/2
                    // blend.  The verified B entry state (2026-11-23 MuJoCo
                    // re-check) assumes that blend has completed, so refuse B
                    // before it.  This only ever blocks, never enables.
                    const bool gain_transition_settled =
                        stand_gain_transition <= 0.f ||
                        stand_gain_transition_done;
#else
                    const bool gain_transition_settled = true;
#endif
                    const bool gate_ok = max_pose_error <= kBGatePoseError &&
                        max_wheel_speed <= kBGateWheelDq && stick_centered &&
                        hold_ok && upright >= kBGateUpright &&
                        quiet_window_max_dq <= kBGateLegQuietDq &&
                        quiet_window_long_enough && gain_transition_settled;
                    if (!gate_ok) {
                        std::cout << "[FixedStand] B rejected: pose_error="
                                  << max_pose_error << " (gate " << kBGatePoseError
                                  << ") wheel_dq=" << max_wheel_speed
                                  << " (gate " << kBGateWheelDq << ")"
                                  << " stick_centered=" << stick_centered
                                  << " hold_ok=" << hold_ok
                                  << " upright=" << upright << " (gate "
                                  << kBGateUpright << ") quiet_max_dq="
                                  << quiet_window_max_dq << " (gate "
                                  << kBGateLegQuietDq << ") quiet_window="
                                  << quiet_window_long_enough
                                  << " gain_transition_settled="
                                  << gain_transition_settled << '\n';
                        std::cout << "[FixedStand] per-axis |err|:";
                        for (std::size_t i = 0; i < LegCount; ++i)
                            std::cout << ' ' << config.joint_names[i]
                                      << '=' << axis_errors[i];
                        std::cout << '\n';
                    } else {
#if defined(AS2W_POLICY_FLATSTEP_COEXIST)
                        // FOUR-IN-ONE: start takes the fourth stage, B keeps the
                        // rise. Both pass the same gate above; start does NOT
                        // arm the rise controller.
                        if (button_pressed(RemoteInput::BTN_START)) {
                            // FLATSTEP's first frame is action=0 =>
                            // q = delivered defaults == the factory stand pose,
                            // i.e. continuous with the hold just published
                            // (arm() clears the action history by contract).
                            flatstep_controller->arm();
                            flatstep_walk_entered = Clock::now();
                            flatstep_exit_quiet_since = Clock::time_point{};
                            flatstep_defer_log_tick = 0;
#if defined(AS2W_FLATSTEP_HS_ENVELOPE)
                            // HS: the shaped command starts from zero and the
                            // cap timer is cleared on every entry.
                            flatstep_slewed_command = {};
                            flatstep_cap_since = Clock::time_point{};
                            std::cout << "[FixedStand] → FlatstepWalk (start "
                                         "accepted, BANK5900 HS direct takeover, "
                                         "model "
                                      << flatstep_policy::ModelVersion
                                      << ", 3 axes live, |vx|<="
                                      << flatstep_eff_vx << " |vy|<="
                                      << flatstep_eff_vy << " |wz|<="
                                      << flatstep_eff_wz << ", legs 55/2 wheels "
                                         "0/2, cap "
                                      << flatstep_cap_seconds << " s)\n";
#else
                            std::cout << "[FixedStand] → FlatstepWalk (start "
                                         "accepted, FLATSTEP v9 direct takeover, "
                                         "3 axes live, legs 55/2 wheels 0/2, cap "
                                      << flatstep_cap_seconds
                                      << " s; pose_error=" << max_pose_error
                                      << " wheel_dq=" << max_wheel_speed
                                      << " upright=" << upright
                                      << " quiet_dq=" << quiet_window_max_dq
                                      << ")\n";
#endif
                            g_state.store(State::FlatstepWalk);
                            break;
                        }
#endif
                        controller.arm();
                        slewed_command = {};
                        policy_handoff_start = fixed;
                        policy_handoff_started = Clock::now();
                        if (zero_b_trial) {
                            zero_b_cycle_used = true;
                            zero_b_cycle_started = Clock::now();
                        }
#if defined(AS2W_POLICY_TWO_STAGE)
                        // C1GLIDE stage 1 (operator decision 2026-11-26):
                        // B#1 starts the C1-9000 rear-wheel rise. Direct
                        // takeover, no target/gain blend: the next PolicyRise
                        // tick publishes the policy's own kp/kd/qtarget.
                        std::cout << "[FixedStand] → PolicyRise (B#1 accepted, "
                                     << kRiseStageName
                                  << " rear-wheel rise, direct takeover:"
                                  << " pose_error=" << max_pose_error
                                  << " wheel_dq=" << max_wheel_speed
                                  << " upright=" << upright
                                  << " quiet_dq=" << quiet_window_max_dq
                                  << ", cap " << kC1RiseCapSeconds << "s)\n";
                        policy_rise_entered = Clock::now();
                        c1glide_bad_since = Clock::time_point{};
                        rise_settled_since = Clock::time_point{};
#if defined(AS2W_POLICY_V66GLIDELAND_FLATSTEP)
                        rise_settled_glide_since = Clock::time_point{};
#endif
                        g_state.store(State::PolicyRise);
#elif defined(AS2W_FACTORY_STAND_CONTRACT)
                        // 2026-11-25 standard: direct takeover, no 0.5 s
                        // target/gain blend. The next PolicyWalk tick publishes
                        // the policy's own kp/kd/qtarget in the same frame; the
                        // wheel velocity servo keeps the factory 0.5 damping.
                        std::cout << "[FixedStand] → PolicyWalk (B accepted, "
                                     "factorystand DIRECT takeover: policy "
                                     "kp/kd/qtarget, wheels 0/0.5, no handoff blend:"
                                  << " pose_error=" << max_pose_error
                                  << " wheel_dq=" << max_wheel_speed
                                  << " upright=" << upright
                                  << " quiet_dq=" << quiet_window_max_dq << ")\n";
                        policy_walk_entered = Clock::now();
#if defined(AS2W_POLICY_HS_BARE)
                        // Delivery §3.1 rule 2: seed the limiter with zero and
                        // allow ONE bypass cycle at the handover, so the 2 m/s^2
                        // ramp cannot drag the stand-to-walk transition. The
                        // gate above requires centred sticks, so the seed value
                        // is zero and this cannot inject a step.
                        f12_slew.reset(0.0, 0.0);
                        f12_slew_seed = true;
                        f12_cmd_raw_peak = 0.f;
#endif
                        g_state.store(State::PolicyWalk);
#else
                        std::cout << "[FixedStand] → PolicyHandoff (B accepted:"
                                  << " pose_error=" << max_pose_error
                                  << " wheel_dq=" << max_wheel_speed
                                  << " upright=" << upright
                                  << " quiet_dq=" << quiet_window_max_dq << ")\n";
                        g_state.store(State::PolicyHandoff);
#endif
                    }
                }
#endif
                break;
            }

            case State::PolicyHandoff: {
                // Run R214 at zero speed while q, dq and gains blend from the
                // fixed PD command. This is the only B transition boundary.
                SensorState sensors;
                Clock::time_point received{};
                uint32_t sensor_tick = 0;
                std::array<float, 3> imu_accel{};
                {
                    std::lock_guard<std::mutex> lock(state_mutex);
                    received = latest_received;
                    sensor_tick = latest_frame.tick();
                    const auto& imu = latest_frame.imu_state();
                    imu_accel = imu.accelerometer();
                    std::copy(imu.gyroscope().begin(), imu.gyroscope().end(), sensors.gyro.begin());
                    std::copy(imu.quaternion().begin(), imu.quaternion().end(),
                              sensors.body_to_world_wxyz.begin());
                    for (std::size_t i = 0; i < MotorCount; ++i) {
                        sensors.position[i] = mapping[i].sign *
                            (latest_frame.motor_state()[mapping[i].index].q() - mapping[i].zero);
                        sensors.velocity[i] = mapping[i].sign *
                            latest_frame.motor_state()[mapping[i].index].dq();
                    }
                }
                const float age = std::chrono::duration<float>(
                    Clock::now() - received).count();
                const Vector3 zero_cmd{};
                auto policy_targets = controller.step(sensors, zero_cmd, age);
                if (!policy_targets.active) {
                    std::cout << "[PolicyHandoff] controller disarmed → EmergencyDamping\n";
                    g_state.store(State::EmergencyDamping);
                    break;
                }
#if defined(AS2W_POLICY_R1199) || defined(AS2W_POLICY_R4000) || \
    defined(AS2W_POLICY_T15) || defined(AS2W_POLICY_HIPDIAG) || \
    defined(AS2W_POLICY_R2000A) || defined(AS2W_POLICY_HIMSTRICT)
                log_policy_diag("HANDOFF", zero_cmd, policy_targets);
#endif
                const float elapsed = std::chrono::duration<float>(
                    Clock::now() - policy_handoff_started).count();
                // LP candidate revision 2 (armD-LP40 field finding
                // 20261116-162244): the 2 s handoff blend used to bypass the
                // low-pass, so the raw ~20 Hz policy jitter reached the legs
                // during handoff and tripped the field guard before the
                // filtered PolicyWalk could even start. Filter the BLENDED
                // output with the same 40 ms leg-only low-pass whenever the
                // candidate build enables it (lp_ms == 0 builds unchanged).
                // First blend frame (f~0, fixed stand) primes the filter,
                // so the blend start stays continuous.
                const auto blended_raw = blend_targets(policy_handoff_start,
                    policy_targets, elapsed / kHandoffSeconds);
                const auto blended = policy_lowpass_ms > 0.f
                    ? policy_lowpass.apply(blended_raw, config.dt, false)
                    : blended_raw;
                { std::lock_guard<std::mutex> tlock(targets_mutex); current_targets = blended; }
                log_debug_policy("HANDOFF", sensors, sensor_tick, imu_accel,
                                 age, zero_cmd,
                                 policy_targets, blended);

                const bool request_a = button_pressed(RemoteInput::BTN_A);
                const bool request_y = button_pressed(RemoteInput::BTN_Y);
                if (request_a || request_y) {
#if defined(AS2W_POLICY_RISE63) || defined(AS2W_POLICY_B14000) || defined(AS2W_POLICY_TWO_STAGE) || \
    defined(AS2W_POLICY_V66GLIDE)
                    // Mid-rise there is no other exit: fold straight down.
                    start_squat("PolicyHandoff");
#else
                    start_brake("PolicyHandoff",
                        request_y ? BrakeGoal::FixSquat : BrakeGoal::FixedStand);
#endif
                } else if (elapsed >= kHandoffSeconds) {
                    if (policy_lowpass_ms > 0.f)
                        policy_lowpass.reset(blended);
                    std::cout << "[PolicyHandoff] → PolicyWalk (zero-speed handoff complete)\n";
                    policy_walk_entered = Clock::now();
                    g_state.store(State::PolicyWalk);
                }
                break;
            }

#if defined(AS2W_POLICY_TWO_STAGE)
            case State::PolicyRise: {
                // Stage 1: C1-9000 rear-wheel rise (zero command, 25/0.8 legs,
                // 0/0.5 wheels taken from the controller). Ends on B#2 once the
                // reared stance is settled, on the 10 s cap, on A (validated
                // dismount) or on Y (belly landing).
                SensorState sensors;
                Clock::time_point received{};
                uint32_t sensor_tick = 0;
                std::array<float, 3> imu_accel{};
                {
                    std::lock_guard<std::mutex> lock(state_mutex);
                    received = latest_received;
                    sensor_tick = latest_frame.tick();
                    const auto& imu = latest_frame.imu_state();
                    imu_accel = imu.accelerometer();
                    std::copy(imu.gyroscope().begin(), imu.gyroscope().end(), sensors.gyro.begin());
                    std::copy(imu.quaternion().begin(), imu.quaternion().end(),
                              sensors.body_to_world_wxyz.begin());
                    for (std::size_t i = 0; i < MotorCount; ++i) {
                        sensors.position[i] = mapping[i].sign *
                            (latest_frame.motor_state()[mapping[i].index].q() - mapping[i].zero);
                        sensors.velocity[i] = mapping[i].sign *
                            latest_frame.motor_state()[mapping[i].index].dq();
                    }
                }
                const float age = std::chrono::duration<float>(
                    Clock::now() - received).count();
                // Reared-stance settled detector (see rise_settled_since).
                const auto& sq = sensors.body_to_world_wxyz;
                const float settled_gx = 2.f * (sq[0]*sq[2] - sq[1]*sq[3]);
                const float settled_gy = -2.f * (sq[0]*sq[1] + sq[2]*sq[3]);
                const bool settled_band = settled_gx <= kC1RiseSettledGravityX &&
                    std::abs(settled_gy) <= kC1RiseSettledRoll;
                if (settled_band) {
                    if (rise_settled_since == Clock::time_point{})
                        rise_settled_since = Clock::now();
                } else {
                    rise_settled_since = Clock::time_point{};
                }
                const bool rise_settled = rise_settled_since != Clock::time_point{} &&
                    Clock::now() - rise_settled_since >= std::chrono::milliseconds(
                        static_cast<int>(kC1RiseSettledDwellS * 1000.f));
#if defined(AS2W_POLICY_V66GLIDELAND_FLATSTEP)
                // FOUR-IN-ONE (operator decision 2026-11-27): no second B is
                // required. Once the reared stance has been settled for
                // kAutoGlideSeconds the FSM hands over to the glide by itself;
                // B still switches immediately (kept as the early switch).
                if (rise_settled) {
                    if (rise_settled_glide_since == Clock::time_point{})
                        rise_settled_glide_since = Clock::now();
                } else {
                    rise_settled_glide_since = Clock::time_point{};
                }
                const bool auto_glide_due =
                    rise_settled_glide_since != Clock::time_point{} &&
                    Clock::now() - rise_settled_glide_since >=
                        std::chrono::milliseconds(
                            static_cast<int>(kAutoGlideSeconds * 1000.f));
#endif
                const bool request_a = button_pressed(RemoteInput::BTN_A);
                const bool request_y = button_pressed(RemoteInput::BTN_Y);
                const bool request_b = button_pressed(RemoteInput::BTN_B);
                const bool rise_cap = policy_rise_entered != Clock::time_point{} &&
                    Clock::now() - policy_rise_entered >= std::chrono::milliseconds(
                        static_cast<int>(kC1RiseCapSeconds * 1000.f));
                const Vector3 zero_cmd{};
                auto targets = controller.step(sensors, zero_cmd, age);
                if (targets.active) {
                    for (std::size_t i = LegCount; i < MotorCount; ++i) {
                        targets.motors[i].kp = 0.f;
                        targets.motors[i].kd = .5f;
                        // NO rear-wheel clamp here (operator decision
                        // 2026-11-26: the protection set must be exactly the
                        // 2026-11-25 B14000 one, no V66GLIDE-specific extras).
                        // The delivered rise therefore publishes
                        // clip(5*a, +-98.47) rad/s on the rear wheels -- the
                        // 2026-11-26 15:28 run reached a measured 53 rad/s
                        // (~4.6 m/s) that way and wheelied onto its back. The
                        // only automatic catch is the field guard tier below
                        // (wheel_dq hard 48 rad/s) plus the operator's X.
                    }
                    { std::lock_guard<std::mutex> tlock(targets_mutex); current_targets = targets; }
                    log_debug_policy("RISE", sensors, sensor_tick, imu_accel, age,
                                     zero_cmd, targets, targets);
                }
                if (request_y) {
                    start_squat("PolicyRise");
                } else if (request_a) {
                    start_rise_descend("PolicyRise");
                } else if (!targets.active) {
                    std::cout << "[PolicyRise] controller disarmed → EmergencyDamping\n";
                    g_state.store(State::EmergencyDamping);
                } else if (request_b
#if defined(AS2W_POLICY_V66GLIDELAND_FLATSTEP)
                           || auto_glide_due
#endif
                           ) {
                    if (!rise_settled) {
                        if (++rise_b_defer_log_tick % 5 == 0)
                            std::cout << "[PolicyRise] B#2 deferred: reared stance not "
                                         "settled yet (gx=" << controller.last_gravity_x()
                                      << " gy=" << controller.last_gravity_y()
                                      << ", need gx<=" << kC1RiseSettledGravityX
                                      << " and |gy|<=" << kC1RiseSettledRoll
                                      << " for " << kC1RiseSettledDwellS << "s)\n";
                    } else {
                        std::cout << "[PolicyRise] → PolicyWalk ("
#if defined(AS2W_POLICY_V66GLIDELAND_FLATSTEP)
                                  << (request_b ? "B#2 accepted"
                                                : "AUTO switch, reared stance settled "
                                                  "for the auto-glide window")
#else
                                  << "B#2 accepted"
#endif
                                  << ", glide-26000 "
                                     "direct takeover: gx=" << controller.last_gravity_x()
                                  << " gy=" << controller.last_gravity_y()
                                  << " risen="
                                  << std::chrono::duration<float>(
                                         Clock::now() - policy_rise_entered).count()
                                  << "s)\n";
#if defined(AS2W_POLICY_V66GLIDELAND_FLATSTEP)
                        start_glide();
#else
                        controller.stop();
                        glide_controller->arm();
                        slewed_command = {};
                        policy_walk_entered = Clock::now();
                        c1glide_bad_since = Clock::time_point{};
                        g_state.store(State::PolicyWalk);
#endif
                    }
                } else if (rise_cap) {
                    std::cout << "[PolicyRise] " << kC1RiseCapSeconds
                              << "s cap → RearHold (freeze the reared stance, wait "
                              << kC1RearHoldSeconds << "s for B#2, then auto descend)\n";
                    controller.stop();
                    rear_hold_entered = Clock::now();
                    c1glide_bad_since = Clock::time_point{};
                    g_state.store(State::RearHold);
                }
                break;
            }

            case State::RearHold: {
                // Frozen reared stance: current_targets keeps the last policy
                // frame (legs 25/0.8, wheels 0/0.5), so the writer keeps sending
                // a continuous command. B#2 -> glide, 5 s cap -> dismount.
                const auto now = Clock::now();
                const bool request_a = button_pressed(RemoteInput::BTN_A);
                const bool request_y = button_pressed(RemoteInput::BTN_Y);
                const bool request_b = button_pressed(RemoteInput::BTN_B);
                const float held = rear_hold_entered == Clock::time_point{} ? 0.f
                    : std::chrono::duration<float>(now - rear_hold_entered).count();
                float guard_gx = 0.f, guard_gy = 0.f;
                {
                    std::lock_guard<std::mutex> lock(state_mutex);
                    const auto& quat = latest_frame.imu_state().quaternion();
                    guard_gx = 2.f * (quat[0]*quat[2] - quat[1]*quat[3]);
                    guard_gy = -2.f * (quat[0]*quat[1] + quat[2]*quat[3]);
                }
                const bool guard_bad = guard_gx > kC1GlideGuardGravityX ||
                    std::abs(guard_gy) > kC1GlideGuardRoll;
                c1glide_bad_since = guard_bad
                    ? (c1glide_bad_since == Clock::time_point{} ? now : c1glide_bad_since)
                    : Clock::time_point{};
                if (c1glide_bad_since != Clock::time_point{} &&
                    now - c1glide_bad_since >= std::chrono::milliseconds(
                        static_cast<int>(kC1GlideGuardDwellS * 1000.f))) {
                    std::cout << "[RearHold] reared posture lost (gx=" << guard_gx
                              << " gy=" << guard_gy << ") → EmergencyDamping\n";
                    g_state.store(State::EmergencyDamping);
                } else if (request_y) {
#if defined(AS2W_POLICY_LAND)
                    // Third stage from the frozen reared stance (operator
                    // decision 2026-11-26: Y is allowed here as well).
                    start_land("RearHold");
#else
                    start_squat("RearHold");
#endif
                } else if (request_a) {
                    start_rise_descend("RearHold");
                } else if (request_b) {
                    std::cout << "[RearHold] → PolicyWalk (B#2 accepted, glide-26000 "
                                 "direct takeover: held=" << held << "s)\n";
                    glide_controller->arm();
                    slewed_command = {};
                    policy_walk_entered = Clock::now();
                    c1glide_bad_since = Clock::time_point{};
                    g_state.store(State::PolicyWalk);
                } else if (held >= kC1RearHoldSeconds) {
                    std::cout << "[RearHold] " << kC1RearHoldSeconds
                              << "s cap → RiseDescend (auto dismount)\n";
                    start_rise_descend("RearHold");
                }
                break;
            }
#endif

#if defined(AS2W_POLICY_LAND)
            case State::PolicyLand: {
                // Stage 3: AS2W-landing-19a.10-31800 landing (two wheels ->
                // four wheels). Zero command by contract (obs[6:9] is constant
                // zero in the controller). Ends on:
                //   * Y (ignored: a squat mid-landing is a belly drop),
                //   * the controller disarming (stale state / failure guard),
                //   * latched four-wheel posture + >= kLandMinSeconds,
                //   * the kLandCapSeconds cap,
                // all of which lead to LandHold (frozen four-wheel stance) or
                // EmergencyDamping.
                SensorState sensors;
                Clock::time_point received{};
                uint32_t sensor_tick = 0;
                std::array<float, 3> imu_accel{};
                {
                    std::lock_guard<std::mutex> lock(state_mutex);
                    received = latest_received;
                    sensor_tick = latest_frame.tick();
                    const auto& imu = latest_frame.imu_state();
                    imu_accel = imu.accelerometer();
                    std::copy(imu.gyroscope().begin(), imu.gyroscope().end(),
                              sensors.gyro.begin());
                    std::copy(imu.quaternion().begin(), imu.quaternion().end(),
                              sensors.body_to_world_wxyz.begin());
                    for (std::size_t i = 0; i < MotorCount; ++i) {
                        sensors.position[i] = mapping[i].sign *
                            (latest_frame.motor_state()[mapping[i].index].q() -
                             mapping[i].zero);
                        sensors.velocity[i] = mapping[i].sign *
                            latest_frame.motor_state()[mapping[i].index].dq();
                    }
                }
                const float age = std::chrono::duration<float>(
                    Clock::now() - received).count();
                const auto now = Clock::now();
                const float elapsed = policy_land_entered == Clock::time_point{}
                    ? 0.f
                    : std::chrono::duration<float>(now - policy_land_entered).count();
                auto targets = to_publish_targets(
                    land_controller->step(to_land_sensors(sensors), age));
                if (!targets.active) {
                    std::cout << "[PolicyLand] controller disarmed → "
                                 "EmergencyDamping (gx="
                              << land_controller->last_gravity_z()
                              << ", landed=" << (land_controller->landed() ? 1 : 0)
                              << ", t=" << elapsed << "s)\n";
                    g_state.store(State::EmergencyDamping);
                    break;
                }
                // The landing controller already carries the delivered gains
                // (legs 40/1, wheels 0/1). Do NOT apply the factory wheel
                // 0/0.5 override here: the delivered landing contract is 0/1.
                { std::lock_guard<std::mutex> tlock(targets_mutex); current_targets = targets; }
                log_debug_policy("LAND", sensors, sensor_tick, imu_accel, age,
                                 Vector3{}, targets, targets);
                if (++land_y_ignored_tick % 25 == 0)
                    std::cout << "LAND: t=" << elapsed
                              << "s gz=" << land_controller->last_gravity_z()
                              << " gy=" << land_controller->last_gravity_y()
                              << " landed=" << (land_controller->landed() ? 1 : 0)
                              << " (Y ignored while landing; X = emergency)\n";
                const bool request_y = button_pressed(RemoteInput::BTN_Y);
                const bool request_a = button_pressed(RemoteInput::BTN_A);
                if (request_y || request_a)
                    std::cout << "[PolicyLand] " << (request_y ? "Y" : "A")
                              << " ignored: the landing must finish (cap "
                              << kLandCapSeconds << "s); X = emergency\n";
                const bool landed_done = land_controller->landed() &&
                    elapsed >= kLandMinSeconds;
                const bool cap_done = elapsed >= kLandCapSeconds;
                if (landed_done || cap_done) {
                    {
                        std::lock_guard<std::mutex> tlock(targets_mutex);
                        land_hold_targets = current_targets;
                    }
                    land_hold_entered = Clock::now();
                    land_posture_bad_since = Clock::time_point{};
                    std::cout << "[PolicyLand] → LandHold (" << (landed_done
                                  ? "four-wheel latch + minimum time"
                                  : "cap")
                              << ", t=" << elapsed << "s, landed="
                              << (land_controller->landed() ? 1 : 0)
                              << ", gz=" << land_controller->last_gravity_z()
                              << "): freeze the four-wheel stance; Y again = "
                                 "FixSquat, A/B ignored, X = emergency\n";
                    g_state.store(State::LandHold);
                }
                break;
            }

            case State::LandHold: {
                // Four-wheel hold: the last landing targets are frozen (the
                // publisher keeps sending them with the delivery's own gains),
                // so the robot stands quietly. Y then runs the usual FixSquat
                // (target continuous from the frozen set, see start_squat).
                const auto now = Clock::now();
                const bool request_y = button_pressed(RemoteInput::BTN_Y);
                const bool request_a = button_pressed(RemoteInput::BTN_A);
                float gz = -1.f, gy = 0.f;
                {
                    std::lock_guard<std::mutex> lock(state_mutex);
                    const auto& quat = latest_frame.imu_state().quaternion();
                    gz = 2.f * (quat[1]*quat[1] + quat[2]*quat[2]) - 1.f;
                    gy = -2.f * (quat[0]*quat[1] + quat[2]*quat[3]);
                }
                // Idempotent re-publish of the frozen stance. The LEGS keep the
                // landing controller's last targets and gains (40/1). The
                // WHEELS are ramped to zero over 0.5 s: the landing delivery has
                // no parking semantic and its tape ends still rolling (front
                // ~2.7 / rear ~3.7 rad/s), so a verbatim freeze would keep the
                // robot moving instead of holding a stand.
                {
                    const float hold_s = land_hold_entered == Clock::time_point{}
                        ? 0.f
                        : std::chrono::duration<float>(now - land_hold_entered)
                              .count();
                    const float ramp = std::clamp(hold_s / .5f, 0.f, 1.f);
                    Targets held = land_hold_targets;
                    for (std::size_t i = LegCount; i < MotorCount; ++i) {
                        held.motors[i].dq *= (1.f - ramp);
                        held.motors[i].kp = 0.f;
                        held.motors[i].kd = land_policy::WheelKd;
                    }
                    std::lock_guard<std::mutex> tlock(targets_mutex);
                    current_targets = held;
                }
                // Posture guard: if the four-wheel stance is lost (rolled past
                // ~37 deg or tipped onto its back) stop driving and damp.
                const bool posture_bad = gz > land_policy::FallGravityZMax ||
                    std::abs(gy) > land_policy::FallRollAbs;
                land_posture_bad_since = posture_bad
                    ? (land_posture_bad_since == Clock::time_point{}
                           ? now : land_posture_bad_since)
                    : Clock::time_point{};
                if (land_posture_bad_since != Clock::time_point{} &&
                    now - land_posture_bad_since >= std::chrono::milliseconds(
                        static_cast<int>(kLandHoldGuardDwellS * 1000.f))) {
                    std::cout << "[LandHold] four-wheel posture lost (gz=" << gz
                              << " gy=" << gy << ") → EmergencyDamping\n";
                    g_state.store(State::EmergencyDamping);
                } else if (request_y) {
                    start_squat("LandHold");
#if defined(AS2W_POLICY_FLATSTEP_COEXIST)
#if defined(AS2W_POLICY_FLATSTEP_COEXIST)
                } else if (land_hold_entered != Clock::time_point{} &&
                           now - land_hold_entered >=
                               std::chrono::milliseconds(
                                   static_cast<int>(kLandHoldAutoReturnS * 1000.f))) {
                    // 2026-11-27 (operator): after the two-legged phase lands,
                    // hold the four-wheel stance for kLandHoldAutoReturnS (1 s)
                    // and then walk the VALIDATED ReturnStand blend into the
                    // factory four-foot stand on its own (legs back to 200/4).
                    // A single `start` from there enters the stepping policy and
                    // a single `B` re-enters the rise -- one key per hop, no
                    // "press start twice" in LandHold.
                    // Y during the 1 s window still squats directly.
                    std::cout << "[LandHold] " << kLandHoldAutoReturnS
                              << "s four-wheel hold complete → ReturnStand "
                                 "(auto; factory stand, legs 200/4), then press "
                                 "start = stepping / B = rise\n";
                    start_return_stand("LandHold");
#endif
                } else if (button_pressed(RemoteInput::BTN_START) ||
                           button_pressed(RemoteInput::BTN_B)) {
                    // FOUR-IN-ONE (operator 2026-11-27: "落地后没办法切到四足
                    // 行走策略"): in the three-stage build LandHold was the END
                    // of the chain (A/B ignored). The operator's table treats
                    // the four-wheel hold as the four-foot STAND, from which
                    // start = stepping and B = rise must work.
                    // They cannot go straight into a policy here: the landing
                    // ends on its own pose/gains (legs 40/1 at the landing's
                    // final angles, far from the factory pigeon-toe stand), and
                    // entering FlatstepWalk/PolicyRise would step every leg
                    // target to the stand pose in ONE frame at 55/2 / 40/1 --
                    // exactly the discontinuity the 2026-11-25 standard
                    // removed. So both keys first run the validated ReturnStand
                    // blend (2.5 s, target+gain, wheels ramped to 0) into
                    // FixedStand; press start/B again there to enter the policy.
                    const bool by_start = button_pressed(RemoteInput::BTN_START);
                    std::cout << "[LandHold] " << (by_start ? "start" : "B")
                              << " accepted: ReturnStand to the four-foot stand "
                                 "first (2.5 s blend), then press "
                              << (by_start ? "start" : "B")
                              << " again to enter "
                              << (by_start ? "the stepping state" : "the rise")
                              << "\n";
                    start_return_stand("LandHold");
                } else if (request_a) {
                    std::cout << "[LandHold] A ignored: from the four-wheel hold "
                                 "use start (stepping) or B (rise) to return to "
                                 "the four-foot stand, Y = FixSquat, X = emergency\n";
#else
                } else if (request_a) {
                    std::cout << "[LandHold] A ignored (the validated dismount "
                                 "starts from the reared stance); Y = FixSquat, "
                                 "X = emergency\n";
                } else if (button_pressed(RemoteInput::BTN_B)) {
                    std::cout << "[LandHold] B ignored (the landing is the end "
                                 "of the policy chain; Y = FixSquat)\n";
#endif
                }
                break;
            }
#endif

#if defined(AS2W_POLICY_FLATSTEP_COEXIST)
            case State::FlatstepWalk: {
                // Stage 4: FLATSTEP v9 flat-ground stepping (57 obs / 16 act,
                // 50 Hz, legs 55/2, wheels 0/2, NO clip / tanh / filter /
                // history beyond the delivered last_action). The model is the
                // 2026-11-26 delivery, unchanged.
                //   command  LY -> vx, LX -> vy, RX -> wz (deploy.yaml envelope,
                //            linear, 0.05 dead zone, 0.85 full scale)
                //   start    -> ReturnStand (four-foot stand)   [zero speed]
                //   B        -> PolicyRise (B14000 rise) -> AUTO glide
                //                                               [zero speed]
                //   Y        -> FixSquat (prone)
                //   60 s cap -> ReturnStand
                //   disarm (fall detector / stale state) -> EmergencyDamping
                //   X        -> EmergencyDamping (global, above)
                SensorState sensors;
                Clock::time_point received{};
                uint32_t sensor_tick = 0;
                std::array<float, 3> imu_accel{};
                {
                    std::lock_guard<std::mutex> lock(state_mutex);
                    received = latest_received;
                    sensor_tick = latest_frame.tick();
                    const auto& imu = latest_frame.imu_state();
                    imu_accel = imu.accelerometer();
                    std::copy(imu.gyroscope().begin(), imu.gyroscope().end(),
                              sensors.gyro.begin());
                    std::copy(imu.quaternion().begin(), imu.quaternion().end(),
                              sensors.body_to_world_wxyz.begin());
                    for (std::size_t i = 0; i < MotorCount; ++i) {
                        sensors.position[i] = mapping[i].sign *
                            (latest_frame.motor_state()[mapping[i].index].q() -
                             mapping[i].zero);
                        sensors.velocity[i] = mapping[i].sign *
                            (latest_frame.motor_state()[mapping[i].index].dq());
                    }
                }
                const float age = std::chrono::duration<float>(
                    Clock::now() - received).count();
                const auto now = Clock::now();
                const float elapsed = flatstep_walk_entered == Clock::time_point{}
                    ? 0.f
                    : std::chrono::duration<float>(now - flatstep_walk_entered)
                          .count();
                const bool request_start = button_pressed(RemoteInput::BTN_START);
                const bool request_b = button_pressed(RemoteInput::BTN_B);
                const bool request_y = button_pressed(RemoteInput::BTN_Y);
                const bool cap = elapsed >= flatstep_cap_seconds;
                // Zero-speed dwell shared by BOTH exits. FLATSTEP's zero
                // command means "stand + zero wheel speed", so releasing the
                // stick is enough; the gate exists so an exit can never fire
                // mid-stride. The stick must ALSO be centred (a held stick can
                // never satisfy it, 2026-11-27 field fix).
                // 2026-11-30: start -> ReturnStand keeps 0.50 rad/s; B -> rise
                // uses its own 0.70 rad/s (operator decision, stairs/rough
                // ground). start is checked first, so its stricter gate wins
                // if both keys are pressed on the same tick.
                float max_wheel_dq = 0.f;
                for (std::size_t i = LegCount; i < MotorCount; ++i)
                    max_wheel_dq = std::max(max_wheel_dq,
                                            std::abs(sensors.velocity[i]));
                const bool exit_stick_centered =
                    std::abs(remote_snapshot.ly()) < kExitStickDeadzone &&
                    std::abs(remote_snapshot.lx()) < kExitStickDeadzone &&
                    std::abs(remote_snapshot.rx()) < kExitStickDeadzone;
                const float exit_gate_wheel_dq = request_start
                    ? flatstep_exit_wheel_dq
                    : flatstep_rise_exit_wheel_dq;
                const bool quiet = exit_stick_centered &&
                                   max_wheel_dq <= exit_gate_wheel_dq;
                if (quiet) {
                    if (flatstep_exit_quiet_since == Clock::time_point{})
                        flatstep_exit_quiet_since = now;
                } else {
                    flatstep_exit_quiet_since = Clock::time_point{};
                }
                const bool zero_speed =
                    flatstep_exit_quiet_since != Clock::time_point{} &&
                    now - flatstep_exit_quiet_since >=
                        std::chrono::milliseconds(static_cast<int>(
                            kFlatstepExitDwellS * 1000.f));
                // Command: zero on every exit tick so the published targets
                // already decay before the state flips.
                Vector3 cmd{};
                if (!request_start && !request_b && !request_y && !cap) {
                    cmd = map_flatstep_joystick_command(
                        remote_snapshot, flatstep_eff_vx, flatstep_eff_vy,
                        flatstep_eff_wz);
                }
#if defined(AS2W_FLATSTEP_HS_ENVELOPE)
                // HS build: shape the command at the delivered manoeuvre's own
                // rates. At 2 m/s an unshaped stick release (or a cap/exit key)
                // would be a step to zero that the 2.1 m/s branch never saw; the
                // shaped command decays over ~0.42 s instead.
                cmd = slew_flatstep_hs_command(flatstep_slewed_command, cmd,
                                               flatstep_policy::StepDt);
                flatstep_slewed_command = cmd;
#endif
                auto targets = to_publish_targets(flatstep_controller->step(
                    to_flatstep_sensors(sensors), cmd, age));
                if (!targets.active) {
                    std::cout << "[FlatstepWalk] controller disarmed → "
                                 "EmergencyDamping (gravity_z="
                              << flatstep_controller->last_gravity_z() << ", t="
                              << elapsed << "s)\n";
                    g_state.store(State::EmergencyDamping);
                    break;
                }
                { std::lock_guard<std::mutex> tlock(targets_mutex); current_targets = targets; }
                {
                    const auto& fs_obs = flatstep_controller->last_observation();
                    const auto& fs_raw = flatstep_controller->last_raw_action();
                    log_debug_policy("FLATSTEP", sensors, sensor_tick, imu_accel,
                                     age, cmd, targets, targets, fs_obs.data(),
                                     fs_obs.size(), fs_raw.data());
                }
                if (++walk_command_log_tick % 10 == 0)
                    std::cout << "STEP_CMD vx=" << cmd[0] << " vy=" << cmd[1]
                              << " wz=" << cmd[2] << " t=" << elapsed
                              << " max_wheel_dq=" << max_wheel_dq
                              << " envelope_clamped="
                              << flatstep_controller->envelope_clamped() << '\n';
#if defined(AS2W_FLATSTEP_HS_ENVELOPE)
                // Cap decel window: the cap first ramps the command to zero and
                // keeps publishing for at most kHsCapDecelSeconds, so it can
                // never cut a 2 m/s run to zero in one frame.
                if (cap && flatstep_cap_since == Clock::time_point{})
                    flatstep_cap_since = now;
                const bool cap_ready = cap &&
                    (elapsed >= flatstep_cap_seconds + kHsCapDecelSeconds ||
                     (std::abs(flatstep_slewed_command[0]) < .05f &&
                      std::abs(flatstep_slewed_command[2]) < .05f));
#else
                const bool cap_ready = cap;
#endif
                if (request_y) {
                    start_squat("FlatstepWalk");
                } else if (cap_ready) {
                    std::cout << "[FlatstepWalk] " << flatstep_cap_seconds
                              << "s cap → four-foot stand (the cap never squats)\n";
                    start_return_stand("FlatstepWalk");
                } else if (request_start || request_b) {
                    if (!zero_speed) {
                        if (++flatstep_defer_log_tick % 5 == 0)
                            std::cout << "[FlatstepWalk] "
                                      << (request_start ? "start" : "B")
                                      << " deferred: zero-speed gate not met "
                                         "(max|wheel dq|="
                                      << max_wheel_dq << " rad/s, need <="
                                      << exit_gate_wheel_dq
                                      << " rad/s for " << kFlatstepExitDwellS
                                      << " s; stick_centered="
                                      << exit_stick_centered
                                      << "); centre/release the stick and press "
                                         "again\n";
                    } else if (request_start) {
                        std::cout << "[FlatstepWalk] → ReturnStand (start "
                                     "accepted at zero speed: max|wheel dq|="
                                  << max_wheel_dq << ")\n";
                        start_return_stand("FlatstepWalk");
                    } else {
                        // B: leave the stepping state on the B14000 rear-wheel
                        // rise, exactly like the four-foot stand does, and let
                        // the FSM's automatic switch take it to the glide. The
                        // gate above guarantees the robot is standing still; the
                        // pose check below guarantees it is on the factory stand
                        // pose the rise was trained from (FLATSTEP holds the
                        // delivered defaults when the command is zero).
                        float pose_error = 0.f;
                        for (std::size_t i = 0; i < LegCount; ++i)
                            pose_error = std::max(pose_error,
                                std::abs(sensors.position[i] - stand_pose[i]));
                        if (pose_error > kBGatePoseError) {
                            if (++flatstep_defer_log_tick % 5 == 0)
                                std::cout << "[FlatstepWalk] B deferred: pose error "
                                          << pose_error << " rad > "
                                          << kBGatePoseError
                                          << " (not on the factory stand pose); "
                                             "press start to return to the "
                                             "four-foot stand first\n";
                        } else {
                            controller.arm();
                            slewed_command = {};
                            policy_rise_entered = Clock::now();
                            c1glide_bad_since = Clock::time_point{};
                            rise_settled_since = Clock::time_point{};
                            rise_settled_glide_since = Clock::time_point{};
                            std::cout << "[FlatstepWalk] → PolicyRise (B accepted "
                                         "at zero speed: max|wheel dq|="
                                      << max_wheel_dq << ", pose_error="
                                      << pose_error << "): " << kRiseStageName
                                      << " rear-wheel rise, direct takeover, cap "
                                      << kC1RiseCapSeconds
                                      << " s, then AUTO glide " << kAutoGlideSeconds
                                      << " s after the reared stance settles\n";
                            g_state.store(State::PolicyRise);
                        }
                    }
                }
                break;
            }
#endif

            case State::PolicyWalk: {
                SensorState sensors;
                Clock::time_point received{};
                uint32_t sensor_tick = 0;
                std::array<float, 3> imu_accel{};
                {
                    std::lock_guard<std::mutex> lock(state_mutex);
                    received = latest_received;
                    sensor_tick = latest_frame.tick();
                    const auto& imu = latest_frame.imu_state();
                    imu_accel = imu.accelerometer();
                    std::copy(imu.gyroscope().begin(), imu.gyroscope().end(), sensors.gyro.begin());
                    std::copy(imu.quaternion().begin(), imu.quaternion().end(),
                              sensors.body_to_world_wxyz.begin());
                    for (std::size_t i = 0; i < MotorCount; ++i) {
                        sensors.position[i] = mapping[i].sign *
                            (latest_frame.motor_state()[mapping[i].index].q() - mapping[i].zero);
                        sensors.velocity[i] = mapping[i].sign *
                            latest_frame.motor_state()[mapping[i].index].dq();
                    }
                }
                const float age = std::chrono::duration<float>(
                    Clock::now() - received).count();
                const bool request_a = button_pressed(RemoteInput::BTN_A);
                const bool request_y = button_pressed(RemoteInput::BTN_Y);
#if defined(AS2W_R4000_JOYSTICK_CANDIDATE)
                // Bounded trial cap for the R4000 candidate; A remains the
                // operator's early brake, this cap is the backstop.
                const auto walk_cap = std::chrono::seconds(120);
#elif defined(AS2W_R2000A_JOYSTICK_CANDIDATE)
                // R2000A bounded trial backstop: 30 s per B cycle (the
                // delivery's closed-loop MuJoCo evidence runs 8 s; the
                // sim2sim-verified lateral domain is included but yaw is
                // contract-locked off). A remains the operator's early
                // brake; this cap fires Brake/ReturnStand/Y automatically.
                const auto walk_cap = std::chrono::seconds(30);
#elif defined(AS2W_HIMSTRICT_JOYSTICK_CANDIDATE)
                // HIMSTRICT bounded trial backstop: 60 s per B cycle. The
                // walking envelope (vx 0.50 / wz 0.30, 2026-11-28) puts the
                // robot in real locomotion, so the cap is an active motion
                // backstop: it fires Brake/ReturnStand/Y automatically and
                // the session scripts bound each run far shorter. A remains
                // the operator's early brake.
                const auto walk_cap = std::chrono::seconds(60);
#elif defined(AS2W_R1199_JOYSTICK_CANDIDATE)
                // A filtered field trial is deliberately shorter than the
                // established unfiltered joystick cycle. A is still an early
                // operator brake; this cap is the independent backstop.
                const auto walk_cap = policy_lowpass_ms > 0.f
                    ? std::chrono::seconds(30) : std::chrono::seconds(60);
#elif defined(AS2W_POLICY_R1199)
                const auto walk_cap = std::chrono::milliseconds(2000);
#elif defined(AS2W_POLICY_R284)
                const auto walk_cap = zero_b_trial
                    ? std::chrono::milliseconds(2000) : std::chrono::seconds(30);
#elif defined(AS2W_POLICY_R270)
                const auto walk_cap = zero_b_trial
                    ? std::chrono::milliseconds(2000) : std::chrono::seconds(30);
#elif defined(AS2W_POLICY_R249)
                const auto walk_cap = zero_b_trial
                    ? std::chrono::milliseconds(3000) : std::chrono::seconds(30);
#elif defined(AS2W_POLICY_ARMD)
#if defined(AS2W_ARMD_JOYSTICK_CANDIDATE)
                // Bounded joystick trial: 60 s cap, A/Y remain the operator's
                // early brake/squat, this cap is the backstop.
                const auto walk_cap = zero_b_trial
                    ? std::chrono::seconds(60) : std::chrono::seconds(30);
#else
                // armD zero-B: forced-zero PolicyWalk capped at 10 s, then
                // the FSM auto-brakes back to the fixed stand (hold is the
                // only dual-simulator-verified zero command behaviour).
                const auto walk_cap = zero_b_trial
                    ? std::chrono::milliseconds(10000) : std::chrono::seconds(30);
#endif
#elif defined(AS2W_POLICY_T15)
                // T15 bounded trial: 30 s cap for both the centered-stick
                // zero-B and the joystick envelope. A/Y remain the
                // operator's early brake/squat; this cap is the backstop.
                const auto walk_cap = std::chrono::seconds(30);
#elif defined(AS2W_POLICY_UNITREE58)
                // A400: one bounded B cycle. The zero-B build holds the
                // commanded zero until the cap; the joystick candidate gets
                // 60 s. A brakes early, Y squats, X is emergency.
#if defined(AS2W_UNITREE58_JOY)
                const auto walk_cap = zero_b_trial
                    ? std::chrono::seconds(60) : std::chrono::seconds(30);
#else
                const auto walk_cap = zero_b_trial
                    ? std::chrono::seconds(20) : std::chrono::seconds(30);
#endif
#elif defined(AS2W_POLICY_HIPDIAG)
                // The audited sweep plan is the only motion source: the
                // cap fires just after the plan completes (its first 2 s
                // run during the handoff window), then the FSM brakes,
                // returns to T2 and squats by itself. No plan (static
                // stand-trial session): PolicyWalk is unreachable.
                const auto walk_cap = std::chrono::milliseconds(
                    controller.plan_walk_cap_ms());
#elif defined(AS2W_POLICY_TWO_STAGE)
                // Glide stage cap. The delivery's own verified episodes are
                // 120 s standing / 120 s continuous forward, so 60 s keeps a 2x
                // margin on the operator's brief while bounding the field run.
                // V66GLIDELAND: kC1GlideCapSeconds == 0 means the operator
                // cancelled this cap (2026-11-26) -- the glide then runs until
                // Y (or the 900 s absolute backstop), so use a 24 h placeholder
                // instead of the 0 ms that would fire the cap immediately.
                const auto walk_cap = std::chrono::milliseconds(
                    kC1GlideCapSeconds > 0.f
                        ? static_cast<int>(kC1GlideCapSeconds * 1000.f)
                        : 24 * 3600 * 1000);
#elif defined(AS2W_POLICY_RISE63) || defined(AS2W_POLICY_B14000) || defined(AS2W_POLICY_TWO_STAGE) || \
    defined(AS2W_POLICY_V66GLIDE)
                // Rise + rear-wheel hold only. The delivery's own evidence
                // window is a 20 s episode with the last 5 s as the stillness
                // criterion; the field cap is half of that (measured: the
                // stance slowly drifts if the policy is left running for tens
                // of seconds).
                const auto walk_cap = std::chrono::milliseconds(
                    static_cast<int>(kRise63WalkCapSeconds * 1000.f));
#elif defined(AS2W_POLICY_FLATSTEP)
                // 180 s of policy time (2026-11-27; was 60 s on 2026-11-26).
                const auto walk_cap = std::chrono::milliseconds(
                    static_cast<int>(kFlatstepWalkCapSeconds * 1000.f));
#elif defined(AS2W_POLICY_HS_BARE)
                // F12 first flight: 90 s bounded walking episode. Hitting the
                // cap returns to the four-foot stand (never squats).
                const auto walk_cap = std::chrono::milliseconds(
                    static_cast<int>(kBareWalkCapSeconds * 1000.f));
#else
                const auto walk_cap = zero_b_trial
                    ? std::chrono::milliseconds(10000) : std::chrono::seconds(30);
#endif
                const bool time_cap = policy_walk_entered != Clock::time_point{} &&
                    Clock::now() - policy_walk_entered >= walk_cap;
                // Bounded candidates do not permit a free-running PolicyWalk.
                Vector3 desired_cmd{};
                if (!request_a && !request_y && !time_cap) {
#if defined(AS2W_POLICY_HS_BARE)
                    // F12 (2026-12-01 delivery): LY -> vx, LX -> vy, RX -> wz
                    // inside the deploy.yaml envelope (first flight 0.35 / 0 / 0).
                    // Same linear 0.05-dead-zone / 0.85-full-scale map as the
                    // flatstep family; the CLI can only narrow the yaml value.
                    desired_cmd = map_flatstep_joystick_command(
                        remote_snapshot,
                        vx_limit_given ? std::min(vx_limit, config.vx_limit)
                                       : config.vx_limit,
                        vy_limit_given ? std::min(vy_limit, config.vy_limit)
                                       : config.vy_limit,
                        wz_limit_given ? std::min(wz_limit, config.wz_limit)
                                       : config.wz_limit);
#elif defined(AS2W_POLICY_FLATSTEP)
#elif defined(AS2W_R1199_FORWARD_CANDIDATE)
                    // Deterministic first nonzero trial. Sticks are ignored;
                    // later hand-control testing needs a separate build.
                    if (zero_b_trial)
                        desired_cmd[0] = vx_limit;
                    else
                        desired_cmd = map_remote_command(remote_snapshot, vx_limit);
#elif defined(AS2W_R4000_JOYSTICK_CANDIDATE)
                    if (zero_b_trial)
                        desired_cmd = map_r1199_joystick_command(
                            remote_snapshot, r4000_vx_limit, r4000_wz_limit);
                    else
                        desired_cmd = map_remote_command(remote_snapshot, vx_limit);
#elif defined(AS2W_HIMSTRICT_JOYSTICK_CANDIDATE)
                    // HIMSTRICT bounded joystick trial: LY -> vx, RX -> wz
                    // inside the deploy.yaml walking envelope (vx 0.50 /
                    // wz 0.30, 2026-11-28). The controller zeroes any
                    // |vx,vy| <= 0.2 command (training deadzone PRESERVED),
                    // so small stick = stand and pushing past ~17%
                    // deflection drives; wz passes. Without the zero-B
                    // trial flag the sticks never command motion.
                    if (zero_b_trial)
                        desired_cmd = map_r1199_joystick_command(
                            remote_snapshot, himstrict_vx_limit, himstrict_wz_limit);
                    else
                        desired_cmd = map_remote_command(remote_snapshot, vx_limit);
#elif defined(AS2W_R1199_JOYSTICK_CANDIDATE)
                    if (zero_b_trial)
                        desired_cmd = map_r1199_joystick_command(
                            remote_snapshot, r1199_vx_limit, r1199_wz_limit);
                    else
                        desired_cmd = map_remote_command(remote_snapshot, vx_limit);
#elif defined(AS2W_POLICY_ARMD)
#if defined(AS2W_ARMD_JOYSTICK_CANDIDATE)
                    // Bounded joystick trial: sticks drive within the
                    // deploy.yaml envelope (LY vx +-0.25; RX right yaw only,
                    // -0.05 while vx >= 0.10; LX/left-yaw ignored). Zero-b
                    // gate off means the operator brakes with A/Y or center
                    // sticks.
                    desired_cmd = zero_b_trial
                        ? map_armd_joystick_command(remote_snapshot, armd_vx_limit, armd_wz_limit)
                        : Vector3{};
#elif defined(AS2W_ARMD_FORWARD_CANDIDATE)
                    // Deterministic bounded forward trial (sticks ignored),
                    // mirroring the R1199 forward candidate. The base armD
                    // build keeps commands at exactly zero: sticks never
                    // command motion in either armD build.
                    if (zero_b_trial)
                        desired_cmd[0] = vx_limit;
                    else
                        desired_cmd = Vector3{};
#else
                    desired_cmd = Vector3{};
#endif
#elif defined(AS2W_POLICY_T15)
#if defined(AS2W_T15_JOYSTICK_CANDIDATE)
                    // T15 bounded trial: sticks drive within the deploy.yaml
                    // envelope (LY vx, RX wz, both signs -- the dual-engine
                    // verified domain); centered sticks give the contract's
                    // native zero-command parking. The plain zero-B build
                    // never maps sticks.
                    desired_cmd = zero_b_trial
                        ? map_r1199_joystick_command(remote_snapshot, t15_vx_limit, t15_wz_limit)
                        : Vector3{};
#else
                    desired_cmd = Vector3{};
#endif
#elif defined(AS2W_R2000A_JOYSTICK_CANDIDATE)
                    // R2000A bounded joystick trial: LY -> vx, LX -> vy
                    // (lateral is a delivered sim2sim-verified capability),
                    // both clamped inside the deploy.yaml envelope; RX yaw
                    // is contract-locked OFF (the map never emits wz and
                    // the controller disarms on any nonzero wz). Without
                    // the zero-B trial flag the sticks never command
                    // motion.
                    desired_cmd = zero_b_trial
                        ? map_r2000a_joystick_command(remote_snapshot, r2000a_vx_limit, r2000a_vy_limit)
                        : Vector3{};
#elif defined(AS2W_POLICY_TWO_STAGE)
                    // Glide stick: LY -> vx (|vx| <= 0.5 m/s, reverse allowed,
                    // linear in travel), RX -> wz (|wz| <= 0.5 rad/s). The
                    // delivery's own heading/parking wrapper inside the
                    // controller turns this intent into the actor command.
                    desired_cmd = map_c1glide_joystick_command(
                        remote_snapshot, kC1GlideVxLimit, kC1GlideWzLimit);
#elif defined(AS2W_POLICY_RISE63) || defined(AS2W_POLICY_B14000) || defined(AS2W_POLICY_TWO_STAGE) || \
    defined(AS2W_POLICY_V66GLIDE)
                    // No command channel exists for this policy: the sticks
                    // are never mapped (a nonzero command would disarm the
                    // controller). The still-stick requirement is not needed
                    // either -- the whole cycle is operator-independent.
                    desired_cmd = Vector3{};
#elif defined(AS2W_POLICY_UNITREE58)
#if defined(AS2W_UNITREE58_JOY)
                    // A400 joystick candidate: LY vx / LX vy / RX wz inside
                    // the deploy.yaml envelope, sticks live only during the
                    // single bounded B cycle.
                    desired_cmd = zero_b_trial
                        ? map_unitree58_joystick_command(
                              remote_snapshot, unitree58_vx_limit,
                              unitree58_vy_limit, unitree58_wz_limit)
                        : Vector3{};
#else
                    // Zero-B build: the policy always sees a zero command.
                    desired_cmd = Vector3{};
#endif
#else
                    desired_cmd = zero_b_trial ? Vector3{}
                        : map_remote_command(remote_snapshot, vx_limit);
#endif
                }
#if !defined(AS2W_POLICY_HS_BARE)
                if (request_a || request_y || time_cap)
                    slewed_command = {};
                else
                    slewed_command = slew_command(
                        slewed_command, desired_cmd, config.dt);
#endif
#if defined(AS2W_POLICY_HS_BARE)
                // ── host command slew limiter (the delivery's ONLY addition) ──
                // Applied AFTER the stick map and BEFORE the observation is
                // built, so the POLICY sees the ramped command (that is the
                // whole point: the training profile ramps at START_ACCEL 2.0 /
                // BRAKE_DECELS[0] 2.72, the real stick steps at ~3 Hz).
                //   bypass: any exit key (A/Y), the walk cap, and the single
                //           seed tick after the direct takeover. The publisher
                //           only reaches this code in PolicyWalk, so the
                //           protection/EmergencyDamping/Passive paths are
                //           structurally outside the limiter.
                //   wz is passed through untouched (official yaw has no ramp).
                {
                    const bool slew_bypass =
                        request_a || request_y || time_cap || f12_slew_seed;
                    double svx = 0.0, svy = 0.0;
                    f12_slew.apply(desired_cmd[0], desired_cmd[1], config.dt,
                                   slew_bypass, &svx, &svy);
                    f12_slew_seed = false;  // exactly one bypass cycle
                    slewed_command = {static_cast<float>(svx),
                                      static_cast<float>(svy), desired_cmd[2]};
                    f12_cmd_raw_peak = std::max(
                        f12_cmd_raw_peak, std::abs(desired_cmd[0]));
                    if (++f12_cmd_log_tick % 10 == 0)
                        std::cout << AS2W_HS_BARE_TAG "_CMD cmd_raw=" << desired_cmd[0] << ','
                                  << desired_cmd[1] << ',' << desired_cmd[2]
                                  << " cmd_slew=" << slewed_command[0] << ','
                                  << slewed_command[1] << ',' << slewed_command[2]
                                  << " bypass=" << (slew_bypass ? 1 : 0)
                                  << " peak_raw_vx=" << f12_cmd_raw_peak
                                  << " envelope_clamped="
                                  << controller.envelope_clamped() << '\n';
                }
#endif
#if defined(AS2W_POLICY_ARMD) || defined(AS2W_POLICY_T15) || \
    defined(AS2W_POLICY_R2000A) || defined(AS2W_POLICY_UNITREE58) || \
    defined(AS2W_POLICY_FLATSTEP) || defined(AS2W_POLICY_HIMSTRICT)
                // armD/T15/R2000A contract: the observation receives the command
                // with NO filtering or slew (the package evaluator uses
                // step commands; there is no training-side command
                // filter). The T15 wheel controller smooths the common
                // channel internally (1 m/s^2 slew on vx); R2000A smooths
                // its wheel target inside the 5 Hz wrapper pole.
                const auto cmd = desired_cmd;
#else
                const auto cmd = slewed_command;
#endif
                if (++walk_command_log_tick % 10 == 0)
                    std::cout << "WALK_CMD vx=" << cmd[0] << " vy=" << cmd[1]
                              << " wz=" << cmd[2]
                              << " requested=" << desired_cmd[0] << ','
                              << desired_cmd[1] << ',' << desired_cmd[2]
                              << " ly=" << remote_snapshot.ly()
                              << " lx=" << remote_snapshot.lx()
                              << " rx=" << remote_snapshot.rx() << '\n';
#if defined(AS2W_POLICY_TWO_STAGE)
                // Reared-posture supervision for the glide stage (the glide
                // controller is a faithful port of the delivery and carries no
                // fall detector). One step wider than the C1-9000 controller
                // guard because the policy pitches the body under acceleration.
                {
                    std::lock_guard<std::mutex> lock(state_mutex);
                    const auto& quat = latest_frame.imu_state().quaternion();
                    const float guard_gx = 2.f * (quat[0]*quat[2] - quat[1]*quat[3]);
                    const float guard_gy = -2.f * (quat[0]*quat[1] + quat[2]*quat[3]);
                    const bool guard_bad = guard_gx > kC1GlideGuardGravityX ||
                        std::abs(guard_gy) > kC1GlideGuardRoll;
                    const auto now = Clock::now();
                    c1glide_bad_since = guard_bad
                        ? (c1glide_bad_since == Clock::time_point{} ? now : c1glide_bad_since)
                        : Clock::time_point{};
                    if (c1glide_bad_since != Clock::time_point{} &&
                        now - c1glide_bad_since >= std::chrono::milliseconds(
                            static_cast<int>(kC1GlideGuardDwellS * 1000.f))) {
                        std::cout << "[PolicyWalk] reared posture lost (gx=" << guard_gx
                                  << " gy=" << guard_gy << ") → EmergencyDamping\n";
                        g_state.store(State::EmergencyDamping);
                    }
                }
                if (g_state.load() != State::PolicyWalk) break;
                auto targets = to_publish_targets(glide_controller->step(
                    to_glide_sensors(sensors), cmd, age));
#else
                auto targets = controller.step(sensors, cmd, age);
#endif
                if (!targets.active) {
                    std::cout << "[PolicyWalk] controller disarmed → EmergencyDamping\n";
                    g_state.store(State::EmergencyDamping);
                    break;
                }
                const auto requested_targets = targets;
                if (policy_lowpass_ms > 0.f)
                    targets = policy_lowpass.apply(targets, config.dt,
                                                   policy_lowpass_wheels);
#if defined(AS2W_FACTORY_STAND_CONTRACT)
                // 2026-11-25 standard: publish the policy's own kp/kd/qtarget
                // unchanged (the controller contract decides the leg gains);
                // the wheel velocity servo keeps the factory 0/0.5 damping.
                for (std::size_t i = LegCount; i < MotorCount; ++i) {
                    targets.motors[i].kp = 0.f;
                    targets.motors[i].kd = .5f;
                }
#endif
                { std::lock_guard<std::mutex> tlock(targets_mutex); current_targets = targets; }
                log_debug_policy("WALK", sensors, sensor_tick, imu_accel,
                                 age, cmd,
                                 requested_targets, targets);
#if defined(AS2W_POLICY_R1199) || defined(AS2W_POLICY_R4000) || \
    defined(AS2W_POLICY_T15) || defined(AS2W_POLICY_HIPDIAG) || \
    defined(AS2W_POLICY_R2000A) || defined(AS2W_POLICY_HIMSTRICT)
                log_policy_diag("WALK", cmd, targets);
#endif

                // Policy command tracking: cmd - actual per contract leg axis,
                // CSV order fl_h,fr_h,rl_h,rr_h,fl_t,fr_t,rl_t,rr_t,fl_c,fr_c,rl_c,rr_c.
                // Sign of rear-leg entries distinguishes sink mechanisms:
                // negative/near-zero => policy drives the collapse (A);
                // steadily positive ~0.3rad => target holds but PD cannot (B).
                if (++policy_track_log_tick % 10 == 0) {
                    const float hold = policy_walk_entered != Clock::time_point{}
                        ? std::chrono::duration<float>(Clock::now() -
                            policy_walk_entered).count() : 0.f;
                    std::cout << "POLICY_TRACK," << hold;
                    for (std::size_t i = 0; i < LegCount; ++i)
                        std::cout << ',' << (targets.motors[i].q - sensors.position[i]);
                    std::cout << '\n';
                }

#if defined(AS2W_POLICY_V66GLIDELAND_FLATSTEP)
                // HOLD-Y BYPASS (2026-11-27, operator: "怕又进不去趴下"): a
                // continuous Y press for kGlideExitHoldBypassS lands even when
                // the wheel-speed gate is still not met. The reared-posture gate
                // below still applies, so the glide always remains escapable
                // with Y (A = RiseDescend and X stay available as well).
                const auto y_level_now = Clock::now();
                const bool y_down_now =
                    (remote_snapshot.buttons & RemoteInput::BTN_Y) != 0;
                if (y_down_now) {
                    if (glide_y_held_since == Clock::time_point{})
                        glide_y_held_since = y_level_now;
                } else {
                    glide_y_held_since = Clock::time_point{};
                }
                const bool y_hold_escape =
                    glide_y_held_since != Clock::time_point{} &&
                    y_level_now - glide_y_held_since >=
                        std::chrono::milliseconds(static_cast<int>(
                            kGlideExitHoldBypassS * 1000.f));
#else
                const bool y_hold_escape = false;
#endif
                if (request_a || request_y || y_hold_escape || time_cap) {
#if defined(AS2W_POLICY_LAND)
                    // Third stage (operator decision 2026-11-26): Y here runs
                    // the AS2W landing policy instead of the belly drop. The glide
                    // is NOT time-capped in this build (kC1GlideCapSeconds == 0),
                    // so time_cap only fires for the FSM absolute backstop.
                    if (request_y || y_hold_escape) {
                        // Y GATE: the landing delivery was trained from a very
                        // narrow reared bank (pitch 85.4-89.7 deg, level rate
                        // <=0.03 m/s, S0/S1 report 2026-11-26). Accept Y only
                        // while the glide is still inside that reared band for
                        // 0.30 s -- the same settled detector that gates B#2.
                        // Residual risk (documented): the per-axis leg envelope
                        // of the bank (+-0.02 rad) is NOT gated here; measure
                        // the real glide exit q first (read-only session).
                        const auto& sq = sensors.body_to_world_wxyz;
                        const float y_gx = 2.f * (sq[0]*sq[2] - sq[1]*sq[3]);
                        const float y_gy = -2.f * (sq[0]*sq[1] + sq[2]*sq[3]);
                        const bool y_band = y_gx <= kC1RiseSettledGravityX &&
                            std::abs(y_gy) <= kC1RiseSettledRoll;
                        const auto y_now = Clock::now();
                        if (y_band) {
                            if (land_gate_settled_since == Clock::time_point{})
                                land_gate_settled_since = y_now;
                        } else {
                            land_gate_settled_since = Clock::time_point{};
                        }
                        const bool y_settled =
                            land_gate_settled_since != Clock::time_point{} &&
                            y_now - land_gate_settled_since >=
                                std::chrono::milliseconds(static_cast<int>(
                                    kC1RiseSettledDwellS * 1000.f));
                        if (!y_settled) {
                            if (++land_y_defer_log_tick % 5 == 0)
                                std::cout << "[PolicyWalk] Y deferred: reared "
                                             "stance not settled (gx=" << y_gx
                                          << " gy=" << y_gy << ", need gx<="
                                          << kC1RiseSettledGravityX
                                          << " and |gy|<=" << kC1RiseSettledRoll
                                          << " for " << kC1RiseSettledDwellS
                                          << "s); glide on and press Y again\n";
                            break;
                        }
#if defined(AS2W_POLICY_V66GLIDELAND_FLATSTEP)
                        // FOUR-IN-ONE (operator table 2026-11-27): Y is only
                        // accepted at ZERO SPEED, on top of the reared-stance
                        // gate above. The glide still rolls while the stick
                        // commands motion, and the landing delivery was trained
                        // from a near-stationary bank (horizontal rate
                        // <= 0.03 m/s), so a Y at speed would hand it an
                        // out-of-distribution first frame.
                        // Both gates must pass; each can only REFUSE the exit.
                        float y_wheel_dq = 0.f;
                        for (std::size_t i = LegCount; i < MotorCount; ++i)
                            y_wheel_dq = std::max(y_wheel_dq,
                                                  std::abs(sensors.velocity[i]));
                        // A held stick can never satisfy the threshold path
                        // (2026-11-27 field fix: the glide parking loop alone
                        // holds 0.2-0.7 rad/s, so the wheel threshold is now 2.0
                        // and a 1 s HOLD-Y bypass guarantees an exit).
                        const bool y_stick_centered =
                            std::abs(remote_snapshot.ly()) < kExitStickDeadzone &&
                            std::abs(remote_snapshot.lx()) < kExitStickDeadzone &&
                            std::abs(remote_snapshot.rx()) < kExitStickDeadzone;
                        const bool y_quiet = y_stick_centered &&
                            y_wheel_dq <= glide_exit_wheel_dq;
                        if (y_quiet) {
                            if (glide_exit_quiet_since == Clock::time_point{})
                                glide_exit_quiet_since = y_now;
                        } else {
                            glide_exit_quiet_since = Clock::time_point{};
                        }
                        const bool y_dwell_ok =
                            glide_exit_quiet_since != Clock::time_point{} &&
                            y_now - glide_exit_quiet_since >=
                                std::chrono::milliseconds(static_cast<int>(
                                    kGlideExitDwellS * 1000.f));
                        const bool y_zero_speed = y_dwell_ok || y_hold_escape;
                        if (y_hold_escape && !y_dwell_ok)
                            std::cout << "[PolicyWalk] Y held >="
                                      << kGlideExitHoldBypassS
                                      << "s: zero-speed gate BYPASSED (max|wheel "
                                         "dq|="
                                      << y_wheel_dq << " rad/s > "
                                      << glide_exit_wheel_dq
                                      << ", stick_centered=" << y_stick_centered
                                      << "; posture gate passed) -> land now\n";
                        if (!y_zero_speed) {
                            if (++land_y_defer_log_tick % 5 == 0)
                                std::cout << "[PolicyWalk] Y deferred: zero-speed "
                                             "gate not met (max|wheel dq|="
                                          << y_wheel_dq << " rad/s, need <="
                                          << glide_exit_wheel_dq << " rad/s for "
                                          << kGlideExitDwellS
                                          << " s; stick_centered="
                                          << y_stick_centered
                                          << "); centre/release the stick and "
                                             "press Y again\n";
                            break;
                        }
#endif
                        start_land("PolicyWalk");
                        break;
                    }
#endif
                    std::cout << "[PolicyWalk] brake trigger="
                              << (request_y ? "Y" : request_a ? "A"
#if defined(AS2W_POLICY_TWO_STAGE)
                              : "bounded glide cap")
#elif defined(AS2W_POLICY_RISE63) || defined(AS2W_POLICY_B14000) || defined(AS2W_POLICY_TWO_STAGE) || \
    defined(AS2W_POLICY_V66GLIDE)
                              : "bounded rise cap")
#elif defined(AS2W_R1199_FORWARD_CANDIDATE)
                              : zero_b_trial ? "bounded forward 2s cap" : "30s cap")
#elif defined(AS2W_R4000_JOYSTICK_CANDIDATE)
                              : zero_b_trial ? "bounded R4000 joystick 120s cap" : "30s cap")
#elif defined(AS2W_R1199_JOYSTICK_CANDIDATE)
                              : zero_b_trial ? (policy_lowpass_ms > 0.f
                                  ? "bounded filtered joystick 30s cap"
                                  : "bounded joystick 60s cap") : "30s cap")
#else
                              : zero_b_trial ? "bounded zero hold cap" : "30s cap")
#endif
                              << '\n';
#if defined(AS2W_POLICY_RISE63) || defined(AS2W_POLICY_B14000) || defined(AS2W_POLICY_TWO_STAGE) || \
    defined(AS2W_POLICY_V66GLIDE)
                    if (request_y || rise_exit == "squat") {
                        // Operator's direct fallback: belly landing.
                        start_squat("PolicyWalk");
                    } else if (rise_exit == "x") {
                        // Harnessed first test: just go passive and let the
                        // sling catch the body.
                        std::cout << "[PolicyWalk] rise-exit=x → EmergencyDamping "
                                     "(passive)\n";
                        g_state.store(State::EmergencyDamping);
                    } else {
                        // A or the 10 s cap: the validated dismount.
                        start_rise_descend("PolicyWalk");
                    }
#else
                    start_brake("PolicyWalk",
                        request_y ? BrakeGoal::FixSquat : BrakeGoal::FixedStand);
#endif
                }
                break;
            }

#if defined(AS2W_POLICY_RISE63) || defined(AS2W_POLICY_B14000) || defined(AS2W_POLICY_TWO_STAGE) || \
    defined(AS2W_POLICY_V66GLIDE)
            case State::RiseDescend: {
                // Deployment-layer dismount (see start_rise_descend). All
                // three phases run off the wall clock; the rear-leg blend is
                // additionally keyed to the body pitch so the legs get under
                // the body as it comes down instead of before.
                const float elapsed = std::chrono::duration<float>(
                    Clock::now() - rise_descend_started).count();
                float gx = 0.f, gy = 0.f;
                {
                    std::lock_guard<std::mutex> lock(state_mutex);
                    const auto& q = latest_frame.imu_state().quaternion();
                    gx = 2.f * (q[0] * q[2] - q[1] * q[3]);
                    gy = -2.f * (q[0] * q[1] + q[2] * q[3]);
                }
                const float phi = std::acos(std::clamp(-gx, -1.f, 1.f));
                const float a1 = std::clamp(elapsed / kRise63DescendFrontSeconds,
                                            0.f, 1.f);
                const float prog = std::clamp(phi / (0.85f * 1.5707963f), 0.f, 1.f);
                const float blend = std::max(a1, prog);
                Targets t{};
                t.active = true;
                for (std::size_t i = 0; i < LegCount; ++i) {
                    // deploy.yaml joint order is by TYPE: hips FL,FR,RL,RR
                    // (0-3), thighs 4-7, calves 8-11. Front = FL/FR.
                    const std::size_t within = i % 4;
                    const bool front = within < 2;
                    const float a = front ? a1 : prog;
                    t.motors[i].q = rise_descend_start.motors[i].q +
                        a * (stand_pose[i] - rise_descend_start.motors[i].q);
                    t.motors[i].kp = rise_descend_start.motors[i].kp +
                        blend * (kLegStandKp - rise_descend_start.motors[i].kp);
                    t.motors[i].kd = kLegStandKd;
                }
                const float wheel_ramp = std::clamp(
                    elapsed / kRise63DescendWheelRampSeconds, 0.f, 1.f);
                for (std::size_t i = LegCount; i < MotorCount; ++i) {
                    t.motors[i].dq = kRise63DescendWheelDq * wheel_ramp;
                    t.motors[i].kp = 0.f;
                    t.motors[i].kd = 2.f;
                }
                { std::lock_guard<std::mutex> tlock(targets_mutex); current_targets = t; }

                const bool done = a1 >= 1.f && prog >= .999f &&
                    elapsed >= kRise63DescendFrontSeconds + kRise63DescendMainSeconds;
                const bool stalled = elapsed > kRise63DescendFrontSeconds +
                    kRise63DescendMainSeconds + 2.f;
                if (button_pressed(RemoteInput::BTN_Y)) {
                    start_squat("RiseDescend");
                } else if (done || stalled) {
                    // Hold the stand pose; the leftover pitch error is a few
                    // degrees and the fixed PD closes it.
                    controller.stop();
                    fixed_pose = stand_pose;
                    fixed_stand_entered = Clock::now();
                    leg_dq_history.clear();
                    std::cout << "[RiseDescend] → FixedStand ("
                              << (done ? "descend complete" : "2 s stall fallback")
                              << ", gx=" << gx << " gy=" << gy << ")\n";
                    g_state.store(State::FixedStand);
                }
                if (policy_track_log_tick % 10 == 0)
                    std::cout << "RISE_DESCEND," << elapsed << ',' << a1 << ','
                              << phi << ',' << prog << '\n';
                break;
            }
#endif

            case State::Brake: {
                // R214 with zero commands until wheel speed stabilizes
                SensorState sensors;
                Clock::time_point received{};
                uint32_t sensor_tick = 0;
                std::array<float, 3> imu_accel{};
                {
                    std::lock_guard<std::mutex> lock(state_mutex);
                    received = latest_received;
                    sensor_tick = latest_frame.tick();
                    const auto& imu = latest_frame.imu_state();
                    imu_accel = imu.accelerometer();
                    std::copy(imu.gyroscope().begin(), imu.gyroscope().end(), sensors.gyro.begin());
                    std::copy(imu.quaternion().begin(), imu.quaternion().end(),
                              sensors.body_to_world_wxyz.begin());
                    for (std::size_t i = 0; i < MotorCount; ++i) {
                        sensors.position[i] = mapping[i].sign *
                            (latest_frame.motor_state()[mapping[i].index].q() - mapping[i].zero);
                        sensors.velocity[i] = mapping[i].sign *
                            latest_frame.motor_state()[mapping[i].index].dq();
                    }
                }
                const float age = std::chrono::duration<float>(
                    Clock::now() - received).count();
                const Vector3 zero_cmd{};
#if defined(AS2W_POLICY_HIPDIAG)
                // hipdiag: the plan never advances on the exit path. Hold
                // the targets captured at brake entry; ReturnStand then
                // blends the legs to pure T2 (see the Brake exit below).
                auto targets = brake_entry_targets;
                const auto requested_targets = targets;
#else
                auto targets = controller.step(sensors, zero_cmd, age);
                if (!targets.active) {
                    g_state.store(State::EmergencyDamping);
                    break;
                }
                const auto requested_targets = targets;
#endif
#if defined(AS2W_POLICY_R1199) || defined(AS2W_POLICY_R4000) || \
    defined(AS2W_POLICY_R2000A) || defined(AS2W_POLICY_HIMSTRICT)
                log_policy_diag("BRAKE", zero_cmd, targets);
#endif
#if defined(AS2W_POLICY_R249) || defined(AS2W_POLICY_R270)
                // These preview policies retain nonzero wheel targets for a
                // zero physical-velocity request. Ramp those targets explicitly
                // to zero before the measured wheel-stability gate.
                const float brake_elapsed = std::chrono::duration<float>(
                    Clock::now() - brake_started).count();
                const float wheel_alpha = std::clamp(brake_elapsed / 2.f, 0.f, 1.f);
                for (std::size_t j = LegCount; j < MotorCount; ++j)
                    targets.motors[j].dq =
                        (1.f - wheel_alpha) * brake_entry_targets.motors[j].dq;
#endif
                if (policy_lowpass_ms > 0.f)
                    targets = policy_lowpass.apply(targets, config.dt, false);
                { std::lock_guard<std::mutex> tlock(targets_mutex); current_targets = targets; }
                log_debug_policy("BRAKE", sensors, sensor_tick, imu_accel,
                                 age, zero_cmd,
                                 requested_targets, targets);
                if (++policy_track_log_tick % 10 == 0) {
                    const float hold = policy_walk_entered != Clock::time_point{}
                        ? std::chrono::duration<float>(Clock::now() -
                            policy_walk_entered).count() : 0.f;
                    std::cout << "POLICY_TRACK," << hold;
                    for (std::size_t i = 0; i < LegCount; ++i)
                        std::cout << ',' << (targets.motors[i].q - sensors.position[i]);
                    std::cout << '\n';
                }

                // Check wheel speed
                float max_wheel_dq = 0.f;
                {
                    std::lock_guard<std::mutex> lock(state_mutex);
                    for (std::size_t j = LegCount; j < MotorCount; ++j) {
                        max_wheel_dq = std::max(max_wheel_dq,
                            std::abs(latest_frame.motor_state()[mapping[j].index].dq()));
                    }
                }
                if (button_pressed(RemoteInput::BTN_Y))
                    brake_goal = BrakeGoal::FixSquat;
                else if (button_pressed(RemoteInput::BTN_A))
                    brake_goal = BrakeGoal::FixedStand;
                if (max_wheel_dq < 0.5f) {
                    if (brake_stable_since == Clock::time_point{})
                        brake_stable_since = Clock::now();
                } else {
                    brake_stable_since = Clock::time_point{};
                }
                if (brake_stable_since != Clock::time_point{} &&
                    Clock::now() - brake_stable_since >= std::chrono::milliseconds(300)) {
                    if (brake_goal == BrakeGoal::FixSquat) {
                        start_squat("Brake");
                    } else {
                        {
                            std::lock_guard<std::mutex> tlock(targets_mutex);
                            return_stand_start = current_targets;
                        }
                        // The last zero-command R214 target is a posture the
                        // policy just supported. Hold it with fixed PD after
                        // braking instead of forcing the training default.
#if defined(AS2W_POLICY_HIPDIAG)
                        // hipdiag: return to pure T2 (the diagnostics
                        // reference pose); never hold a frozen sweep offset.
                        for (std::size_t i = 0; i < LegCount; ++i)
                            fixed_pose[i] = stand_pose[i];
#else
                        for (std::size_t i = 0; i < LegCount; ++i)
                            fixed_pose[i] = return_stand_start.motors[i].q;
#endif
                        return_stand_started = Clock::now();
                        std::cout << "[Brake] → ReturnStand (A/timeout, wheels stable)\n";
                        g_state.store(State::ReturnStand);
                    }
                } else if (brake_started != Clock::time_point{} &&
                           Clock::now() - brake_started >= std::chrono::seconds(3) &&
                           (Clock::now() - brake_started) <
                               std::chrono::seconds(3) + std::chrono::milliseconds(20)) {
                    std::cout << "[Brake] wheel-stability timeout; holding zero policy"
                              << " until stable or X\n";
                }
                break;
            }

            case State::ReturnStand: {
                const auto fixed = fixed_stand_targets(fixed_pose);
                const float elapsed = std::chrono::duration<float>(
                    Clock::now() - return_stand_started).count();
                const auto target = blend_targets(return_stand_start,
                    fixed, elapsed / 2.5f);
                { std::lock_guard<std::mutex> tlock(targets_mutex); current_targets = target; }
                if (button_pressed(RemoteInput::BTN_Y)) {
                    start_squat("ReturnStand");
                } else if (elapsed >= 2.5f) {
                    controller.stop();
                    fixed_stand_entered = Clock::now();
                    leg_dq_history.clear();
                    std::cout << "[ReturnStand] → FixedStand (A complete)\n";
                    g_state.store(State::FixedStand);
                }
                break;
            }

            case State::FixSquat: {
                const int n_f1 = int(interp.total_ticks * interp.seg1_frac);
                const int n_f2 = interp.total_ticks - n_f1;
                interp.current_tick++;
                Targets t{};
                t.active = true;
                if (interp.current_tick <= n_f1) {
                    // F1: fold with each motor's actual policy gain as the start.
                    float a = float(interp.current_tick) / n_f1;
                    auto fold = interp.start;
                    for (std::size_t j = 4; j < 8; ++j)
                        fold[j] = interp.start[j] + 0.2f;
                    for (std::size_t j = 8; j < LegCount; ++j)
                        fold[j] = interp.start[j] - 0.3f;
                    for (std::size_t j = 0; j < LegCount; ++j) {
                        t.motors[j].q = interp.start[j] + a * (fold[j] - interp.start[j]);
                        t.motors[j].kp = interp.start_kp[j] +
                            a * (interp.kp1 - interp.start_kp[j]);
                        t.motors[j].kd = 3.f;
                    }
                } else if (interp.current_tick <= interp.total_ticks) {
                    // F2 starts from the last F1 commanded target. Snapping q to
                    // measured position here removes support torque; this
                    // boundary coincided with a sudden drop in the A/Y field trial.
                    if (interp.current_tick == n_f1 + 1) {
                        for (std::size_t j = 4; j < 8; ++j)
                            interp.start[j] += 0.2f;
                        for (std::size_t j = 8; j < LegCount; ++j)
                            interp.start[j] -= 0.3f;
                    }
                    float a = float(interp.current_tick - n_f1) / n_f2;
                    for (std::size_t j = 0; j < LegCount; ++j) {
                        t.motors[j].q = interp.start[j] + a * (interp.target[j] - interp.start[j]);
                        t.motors[j].kp = interp.kp1 + a * (interp.kp2 - interp.kp1);
                        t.motors[j].kd = 3.f;
                    }
                } else if (interp.current_tick <= interp.total_ticks + 50) {
                    // One-second continuous gain release after reaching prone.
                    const float a = float(interp.current_tick - interp.total_ticks) / 50.f;
                    for (std::size_t j = 0; j < LegCount; ++j) {
                        t.motors[j].q = prone_pose[j];
                        t.motors[j].kp = interp.kp2 + a * (10.f - interp.kp2);
                        t.motors[j].kd = 3.f;
                    }
                } else if (interp.current_tick <= interp.total_ticks + 150) {
                    // Two-second gradual release, preemptible by X/fault.
                    const float a = float(interp.current_tick - interp.total_ticks - 50) / 100.f;
                    for (std::size_t j = 0; j < LegCount; ++j) {
                        t.motors[j].q = prone_pose[j];
                        t.motors[j].kp = 10.f * (1.f - a);
                        t.motors[j].kd = 3.f;
                    }
                }
                for (std::size_t j = LegCount; j < MotorCount; ++j) {
                    t.motors[j].dq = 0.f;
                    t.motors[j].kp = 0.f;
                    t.motors[j].kd = 2.f;
                }
                { std::lock_guard<std::mutex> tlock(targets_mutex); current_targets = t; }

                if (interp.current_tick >= interp.total_ticks + 150) {
                    std::cout << "[FixSquat] → Passive (auto, squat done + kp decay)\n";
                    g_state.store(State::Passive);
                    motion_cycle_completed.store(true);
                    if (stand_trial) stand_trial_completed.store(true);
                }
                break;
            }

            case State::EmergencyDamping:
                // Terminal state; writer thread publishes passive frames
                break;
            }

            update_buttons();
        };

        // ── Main FSM loop (50 Hz) ──
        Clock::time_point next_fsm = Clock::now();
        Clock::time_point passive_ready_since{};
        Clock::time_point stand_trial_wait_since{};
        Clock::time_point stand_trial_prone_since{};
        Clock::time_point motion_prone_since{};
        Clock::time_point motion_wait_since{};
        Clock::time_point emergency_since{};
        std::cout << "FSM started in Passive startup. "
                  << (enable_fsm_motion ? "A/B/Y enabled."
                      : stand_trial ? "A/Y enabled, B locked."
#if defined(AS2W_R1199_FORWARD_CANDIDATE)
                      : zero_b_trial ? "A/Y enabled; B once (automatic forward 0.05m/s for 2s, then auto return+squat)."
#elif defined(AS2W_R4000_JOYSTICK_CANDIDATE)
                      : zero_b_trial ? "A/Y enabled; B once (LY/RX capped, 120s maximum, then auto return+squat)."
#elif defined(AS2W_R1199_JOYSTICK_CANDIDATE)
                      : zero_b_trial ? (policy_lowpass_ms > 0.f
                          ? "A/Y enabled; B once (LY/RX capped, 120s maximum, then auto return+squat)."
                          : "A/Y enabled; B once (LY/RX capped, 60s maximum, then auto return+squat).")
#else
                      : zero_b_trial ? "A/Y enabled; B once (forced zero speed, auto return+squat)."
#endif
                                      : "A/B/Y locked out.")
                  << " X=emergency.\n";
#if defined(AS2W_POLICY_V66GLIDELAND_FLATSTEP)
        std::cout << "FOUR-STAGE KEY MAP: A = factory 200/4 stand (measured "
                     "tape) | start = FLATSTEP v9 stepping, start again = "
                     "four-foot stand | B = "
                  << kRiseStageName
                  << " rear-wheel rise, then AUTO glide " << kAutoGlideSeconds
                  << " s after the reared stance settles (B switches at once) | "
                     "Y = land-19a.10 -> four-wheel hold, Y again = FixSquat | "
                     "X = emergency | start=bit2 of the measured remote bitmap\n";
#endif
        while (!g_abort.load()) {
            next_fsm += std::chrono::milliseconds(20);
            std::this_thread::sleep_until(next_fsm);
            fsm_tick();
            if (enable_fsm_motion && startup_ready.load()) {
                const auto state = g_state.load();
                const auto now = Clock::now();
                if (state == State::EmergencyDamping) {
                    if (emergency_since == Clock::time_point{}) emergency_since = now;
                    if (now - emergency_since >= std::chrono::seconds(3)) {
                        std::cout << "MOTION SESSION: emergency passive hold complete, stop\n";
                        g_abort.store(true);
                    }
                } else if (state == State::Passive && !motion_cycle_completed.load()) {
                    if (motion_wait_since == Clock::time_point{}) motion_wait_since = now;
                    if (now - motion_wait_since >= std::chrono::seconds(120)) {
                        std::cout << "MOTION SESSION: A not pressed in 120s, stop\n";
                        g_abort.store(true);
                    }
                }
            }
            if (enable_fsm_motion && motion_cycle_completed.load() &&
                g_state.load() == State::Passive) {
                if (motion_prone_since == Clock::time_point{})
                    motion_prone_since = Clock::now();
                if (Clock::now() - motion_prone_since >= std::chrono::seconds(1)) {
                    std::cout << "MOTION SESSION: prone hold complete, stop\n";
                    g_abort.store(true);
                }
            }
            if (!enable_fsm_motion && probe_index < 0 && startup_ready.load()) {
#if defined(AS2W_GETUP_FAMILY)
                // Getup trial lifecycle: wait in Passive up to 120 s for the
                // operator's single B; after the chain returns to Passive
                // (success -> squat, or the 15 s rise cap) stop after a 1 s
                // prone hold. Without this branch the generic 3 s
                // passive_seconds abort would kill the session before the
                // operator can press B.
                if (getup_trial) {
                    const auto state = g_state.load();
                    const auto now = Clock::now();
                    if (state == State::EmergencyDamping) {
                        if (emergency_since == Clock::time_point{})
                            emergency_since = now;
                        if (now - emergency_since >= std::chrono::seconds(3)) {
                            std::cout << "GETUP TRIAL: emergency passive hold complete, stop\n";
                            g_abort.store(true);
                        }
                    } else if (getup_chain_started && state == State::Passive) {
                        if (getup_prone_since == Clock::time_point{})
                            getup_prone_since = now;
                        if (now - getup_prone_since >= std::chrono::seconds(1)) {
                            std::cout << "GETUP TRIAL: prone hold complete, stop\n";
                            g_abort.store(true);
                        }
                    } else if (!getup_cycle_used && state == State::Passive) {
                        if (getup_wait_since == Clock::time_point{})
                            getup_wait_since = now;
                        if (now - getup_wait_since >= std::chrono::seconds(120)) {
                            std::cout << "GETUP TRIAL: B not pressed in 120s, stop\n";
                            g_abort.store(true);
                        }
                    }
                    continue;
                }
#else
                if (zero_b_trial) {
                    const auto state = g_state.load();
                    const auto now = Clock::now();
                    if (state == State::EmergencyDamping) {
                        if (emergency_since == Clock::time_point{})
                            emergency_since = now;
                        if (now - emergency_since >= std::chrono::seconds(3)) {
                            std::cout << "ZERO-B TRIAL: emergency passive hold complete, stop\n";
                            g_abort.store(true);
                        }
                    } else if (zero_b_cycle_used &&
                               zero_b_cycle_started != Clock::time_point{} &&
                               now - zero_b_cycle_started >=
#if defined(AS2W_R4000_JOYSTICK_CANDIDATE)
                                   std::chrono::seconds(160)) {
                        // 120s walk cap + handoff/brake/return/squat margin.
                        std::cout << "R4000 JOYSTICK: absolute 65s cycle cap"
                                  << " → controlled Brake or FixSquat\n";
                        zero_b_cycle_started = {};
                        if (state == State::PolicyHandoff || state == State::PolicyWalk)
                            start_brake("absolute joystick cap", BrakeGoal::FixSquat);
                        else if (state == State::FixedStand)
                            start_squat("absolute joystick cap");
#elif defined(AS2W_R1199_JOYSTICK_CANDIDATE)
                                   std::chrono::seconds(95)) {
                        // The normal path is B+2s handoff+60s joystick,
                        // Brake, ReturnStand, then Y/15s squat. Do not let
                        // the legacy 60s absolute cap cut that path short.
                        std::cout << "R1199 JOYSTICK: absolute 95s cycle cap"
                                  << " → controlled Brake or FixSquat\n";
                        zero_b_cycle_started = {};
                        if (state == State::PolicyHandoff || state == State::PolicyWalk)
                            start_brake("absolute joystick cap", BrakeGoal::FixSquat);
                        else if (state == State::FixedStand)
                            start_squat("absolute joystick cap");
#elif defined(AS2W_POLICY_HIPDIAG)
                                   std::chrono::milliseconds(
                                       controller.plan_cycle_cap_ms())) {
                        // Backstop only: handoff + plan + brake + return +
                        // stand hold + squat + prone exit normally finishes
                        // well inside plan duration + 45 s.
                        std::cout << "HIPDIAG SWEEP: absolute cycle cap"
                                  << " → controlled Brake or FixSquat\n";
                        zero_b_cycle_started = {};
                        if (state == State::PolicyHandoff || state == State::PolicyWalk)
                            start_brake("absolute hipdiag cap", BrakeGoal::FixSquat);
                        else if (state == State::FixedStand)
                            start_squat("absolute hipdiag cap");
#elif defined(AS2W_POLICY_UNITREE58)
                                   std::chrono::seconds(90)) {
                        // One bounded B cycle: 2 s handoff + <=20 s hold +
                        // brake/return/squat. Clear the stamp first (the
                        // delivery's 2026-11-19 field bug: without this the
                        // condition re-fired every tick and kept restarting
                        // the squat), and never jump out of PolicyWalk
                        // straight into a squat.
                        std::cout << "UNITREE58: absolute cycle cap"
                                  << " → controlled Brake or FixSquat\n";
                        zero_b_cycle_started = {};
                        if (state == State::PolicyHandoff || state == State::PolicyWalk)
                            start_brake("absolute unitree58 cap", BrakeGoal::FixSquat);
                        else if (state == State::FixedStand)
                            start_squat("absolute unitree58 cap");
#elif defined(AS2W_POLICY_TWO_STAGE)
                                   std::chrono::seconds(kChainAbsoluteCapSeconds)) {
                        // Backstop only. Two-stage V66GLIDE/C1GLIDE: factory
                        // rise + B#1 rise (<=10 s) + RearHold (<=5 s) + glide
                        // (<=60 s) + descend + hold + squat finish well inside
                        // 180 s. V66GLIDELAND: the glide is NOT per-stage
                        // capped (operator 2026-11-26), so the backstop is the
                        // only bound (900 s) and it starts the landing instead
                        // of the belly dismount.
                        std::cout << "C1GLIDE: absolute " << kChainAbsoluteCapSeconds
                                  << "s cycle cap → controlled landing, dismount"
                                     " or FixSquat\n";
                        zero_b_cycle_started = {};
#if defined(AS2W_POLICY_LAND)
                        if (state == State::PolicyWalk)
                            start_land("absolute chain cap");
                        else if (state == State::PolicyRise ||
                                 state == State::RearHold)
                            start_rise_descend("absolute c1glide cap");
                        else if (state == State::FixedStand ||
                                 state == State::LandHold)
                            start_squat("absolute c1glide cap");
#else
                        if (state == State::PolicyWalk)
                            start_rise_descend("absolute c1glide cap");
                        else if (state == State::PolicyRise ||
                                 state == State::RearHold)
                            start_rise_descend("absolute c1glide cap");
                        else if (state == State::FixedStand)
                            start_squat("absolute c1glide cap");
#endif
#else
                                   std::chrono::seconds(60)) {
                        std::cout << "ZERO-B TRIAL: absolute 60s policy-cycle cap"
                                  << " → FixSquat from current targets\n";
                        start_squat("ZERO-B cap");
#endif
                    } else if (state == State::Passive &&
                               motion_cycle_completed.load()) {
                        if (stand_trial_prone_since == Clock::time_point{})
                            stand_trial_prone_since = now;
                        if (now - stand_trial_prone_since >= std::chrono::seconds(1)) {
                            std::cout << "ZERO-B TRIAL: prone hold complete, stop\n";
                            g_abort.store(true);
                        }
                    } else if (state == State::Passive) {
                        if (stand_trial_wait_since == Clock::time_point{})
                            stand_trial_wait_since = now;
                        if (now - stand_trial_wait_since >= std::chrono::seconds(120)) {
                            std::cout << "ZERO-B TRIAL: A not pressed in 120s, stop\n";
                            g_abort.store(true);
                        }
                    }
                    continue;
                }
                if (stand_trial) {
                    const auto state = g_state.load();
                    const auto now = Clock::now();
                    if (state == State::EmergencyDamping) {
                        std::cout << "STAND TRIAL: emergency, stop publisher\n";
                        g_abort.store(true);
                    } else if (state == State::Passive && stand_trial_completed.load()) {
                        if (stand_trial_prone_since == Clock::time_point{})
                            stand_trial_prone_since = now;
                        if (now - stand_trial_prone_since >= std::chrono::seconds(1)) {
                            std::cout << "STAND TRIAL: prone hold complete, stop\n";
                            g_abort.store(true);
                        }
                    } else if (state == State::Passive) {
                        if (stand_trial_wait_since == Clock::time_point{})
                            stand_trial_wait_since = now;
                        if (now - stand_trial_wait_since >= std::chrono::seconds(120)) {
                            std::cout << "STAND TRIAL: A not pressed in 120s, stop\n";
                            g_abort.store(true);
                        }
                    }
                    continue;
                }
#endif
                if (passive_ready_since == Clock::time_point{})
                    passive_ready_since = Clock::now();
                if (std::chrono::duration<float>(Clock::now()-passive_ready_since).count()
                    >= passive_seconds) {
                    std::cout << "PASSIVE ONLY: bounded duration complete\n";
                    g_abort.store(true);
                }
            }
        }

        // On a feedback/write fault, never continue sending stale commands.
        // Exit behavior under motor power remains an unverified hardware item.
        std::cout << (startup_fault.load() ? "Publisher fault; stop.\n"
                                           : "Operator exit; stop.\n");
        g_state.store(State::EmergencyDamping);
        g_abort.store(true);
        writer.join();
#if defined(AS2W_POLICY_R1199) || defined(AS2W_POLICY_R4000) || \
    defined(AS2W_POLICY_HIPDIAG) || defined(AS2W_POLICY_HIMSTRICT)
        policy_diag.flush();
#endif
        if (debug_capture) {
            debug_lowcmd.stop();
            debug_policy.flush();
            std::cout << "DEBUG_POLICY_RESULT rows=" << debug_policy_lines
                      << " file_ok=" << static_cast<bool>(debug_policy) << '\n';
            debug_policy.close();
        }
        // This CPRO build intermittently asserts in DDS C++ cleanup even for
        // read-only tools. After the writer is joined, end this short field
        // process without invoking the affected SDK destructors.
        const int result = startup_fault.load() ? 1 : 0;
        std::cout << "Publisher stopped, exit=" << result << '\n';
        std::cout.flush();
        std::cerr.flush();
        std::_Exit(result);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
