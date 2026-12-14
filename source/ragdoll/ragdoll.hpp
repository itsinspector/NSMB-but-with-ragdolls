#pragma once

/*
	Articulated physics ragdoll for Mario/Luigi (NSMB DS, NCPatcher).

	Simulation: sub-stepped Verlet integration + distance and angle constraints
	solved iteratively, per-particle collision with the level tiles
	(solid, semisolid, slopes and ceiling slopes).

	Rendering: during the ragdoll the NSBCA animation is frozen using the body's
	NNSG3dRenderObj "recJntAnm" buffer (NNS_G3D_RENDEROBJ_FLAG_RECORD):
	the first frame records the current pose, then every frame we overwrite the
	local rotations of the physics-driven joints. NNS uses the buffer as-is
	instead of the animation.

	Units: constants are in pixels (float) and frames (60 Hz), 1 tile = 16 px;
	they are converted to fixed point (fx32) at compile time, the physics uses no floats.
	Y axis points up (like the game's coordinates).

	Every constant below can be changed.
*/

#include <nsmb.hpp>

namespace Ragdoll {

// ============================================================================
//  SIMULATION
// ============================================================================

// PERFORMANCE: the per-frame cost is roughly SUBSTEPS * ITERATIONS.
// 2 x 4 is the recommended trade-off; 3 x 6 (old value) costs more than twice as much.
constexpr int   SUBSTEPS                = 2;       // integration sub-steps per frame (more = more stable, slower)
constexpr int   ITERATIONS              = 4;       // constraint iterations per sub-step
constexpr bool  COLLIDE_EVERY_ITERATION = true;    // collisions inside the iterations too (more precise, slower)

constexpr float GRAVITY                 = 0.18f;   // px / frame^2 (the game uses ~0.1-0.2)
constexpr float MAX_SPEED               = 11.0f;   // px / frame, per-particle limit (anti-tunneling)
constexpr float AIR_DRAG                = 0.004f;  // damping per frame in the air (0 = none)

// ============================================================================
//  BOUNCE
//  Two levels:
//   - per particle: each body part bounces on its own off floors/walls;
//   - whole body: when the torso or pelvis hits the ground hard, the whole body
//     is launched back up (without this, the constraints "eat" almost all of the
//     single particles' bounce and the body stays glued to the ground).
//  To bounce more: raise RESTITUTION / BODY_BOUNCE_FACTOR, lower the *_MIN_SPEED values.
//  To restore the old behaviour: RESTITUTION 0.30, BOUNCE_MIN_SPEED 1.2,
//  WALL_RESTITUTION 0.30, ENABLE_BODY_BOUNCE false.
// ============================================================================

constexpr float RESTITUTION             = 0.45f;   // bounciness on floor/ceiling (0 = no bounce, 1 = perfect)
constexpr float WALL_RESTITUTION        = 0.55f;   // bounciness against walls
constexpr float BOUNCE_MIN_SPEED        = 0.8f;    // below this impact speed (px/frame) there is no bounce

constexpr bool  ENABLE_BODY_BOUNCE      = true;    // whole-body bounce
constexpr float BODY_BOUNCE_FACTOR      = 0.45f;   // fraction of the torso's impact speed given back upwards
constexpr float BODY_BOUNCE_MIN_SPEED   = 2.0f;    // px/frame: minimum torso impact to bounce
constexpr float BODY_BOUNCE_MAX_SPEED   = 5.0f;    // px/frame: maximum bounce speed (5 = ~4 tiles high)
constexpr int   BODY_BOUNCE_MAX_COUNT   = 3;       // maximum bounces per ragdoll
constexpr int   BODY_BOUNCE_COOLDOWN    = 8;       // minimum frames between two bounces
constexpr float BODY_BOUNCE_SPIN        = 0.6f;    // px/frame: spin given by the bounce (0 = none)
constexpr bool  FLAT_GROUND_NO_SLIDE    = true;    // on flat ground the touching parts stop right away (it only slides on slopes)
constexpr float FLAT_GROUND_NORMAL_Y    = 0.985f;  // ground is "flat" if its normal is more vertical than this (0.985 = slope < ~10°)
constexpr float GROUND_FRICTION         = 0.22f;   // friction on flat floors if FLAT_GROUND_NO_SLIDE = false
constexpr float SLOPE_FRICTION          = 0.06f;   // friction on slopes (low = slides and rolls down)
constexpr float WALL_FRICTION           = 0.10f;   // friction on walls / ceilings
constexpr float STATIC_FRICTION_SPEED   = 0.03f;   // px/sub-step: below this tangential speed on flat ground the particle stops

constexpr float BONE_STIFFNESS          = 1.00f;   // bones (0..1)
constexpr float TORSO_STIFFNESS         = 0.90f;   // pelvis/torso cross-bracing
constexpr float NECK_STIFFNESS          = 0.60f;   // neck
constexpr float NECK_SOFT_STIFFNESS     = 0.25f;   // head-torso (holds the head up without making it rigid)
constexpr float ANGLE_STIFFNESS         = 0.50f;   // strength of the angle limits (0..1)

// Angle limits in degrees, given for Mario facing RIGHT (mirrored when facing left).
// Angle = signed rotation from segment a->b to segment b->c (positive = counter-clockwise).
constexpr float KNEE_MIN_DEG            = -150.0f; // the knee bends backwards
constexpr float KNEE_MAX_DEG            =    5.0f;
constexpr float ELBOW_MIN_DEG           =   -5.0f; // the elbow bends forwards
constexpr float ELBOW_MAX_DEG           =  150.0f;
constexpr float HIP_MIN_DEG             =  -45.0f; // thigh relative to the torso (backward)
constexpr float HIP_MAX_DEG             =  130.0f; //                             (forward)
constexpr float SPINE_MIN_DEG           =  -40.0f;
constexpr float SPINE_MAX_DEG           =   40.0f;
constexpr float NECK_MIN_DEG            =  -55.0f;
constexpr float NECK_MAX_DEG            =   55.0f;

// Relative particle masses (heavier = moves less in the constraints)
constexpr float MASS_PELVIS             = 3.0f;
constexpr float MASS_CHEST              = 3.0f;
constexpr float MASS_HEAD               = 2.2f;
constexpr float MASS_NECK               = 1.5f;
constexpr float MASS_HIP_SHOULDER       = 1.5f;
constexpr float MASS_KNEE_ELBOW         = 1.0f;
constexpr float MASS_HAND_FOOT          = 0.7f;

// Collision radii (px) for big Mario; scaled automatically for small/mini
constexpr float RADIUS_PELVIS           = 4.0f;
constexpr float RADIUS_CHEST            = 5.0f;
constexpr float RADIUS_HEAD             = 6.5f;
constexpr float RADIUS_NECK             = 3.0f;
constexpr float RADIUS_HIP_SHOULDER     = 3.0f;
constexpr float RADIUS_KNEE_ELBOW       = 2.5f;
constexpr float RADIUS_HAND_FOOT        = 2.5f;
constexpr float REFERENCE_TORSO_PX      = 12.0f;   // pelvis->neck length of big Mario, used to scale the radii
constexpr float HEAD_CENTER_OFFSET      = 7.0f;    // px from the face_1 joint to the center of the head (big Mario)

// Model->pixel scale. 0 = computed automatically from the game's render matrix.
// If the bones look too big/small compared to the model, put the correct value here.
constexpr float FORCE_MODEL_SCALE       = 0.0f;

// ============================================================================
//  END OF THE RAGDOLL / GETTING UP
// ============================================================================

constexpr int   MIN_FRAMES              = 40;      // minimum ragdoll duration
constexpr int   MAX_FRAMES              = 360;     // maximum duration (6 seconds)
constexpr float SETTLE_SPEED            = 0.12f;   // average speed (px/frame) below which it counts as "still"
constexpr int   SETTLE_FRAMES           = 25;      // consecutive still frames before getting up
constexpr int   RETRIGGER_COOLDOWN      = 45;      // frames after the ragdoll before it can trigger again
constexpr int   RECORD_TIMEOUT          = 12;      // maximum frames to wait for the pose recording

// ============================================================================
//  1. HIGH FALL
//  The game caps the fall speed (~4 px/frame), so the "real" impact speed
//  is derived from the fall height: v = sqrt(2 * GRAVITY * h).
// ============================================================================

constexpr bool  ENABLE_FALL             = true;
constexpr bool  ENABLE_MIDAIR_FALL      = true;    // true = the ragdoll starts mid-air as soon as the fall is long enough
constexpr float FALL_MIDAIR_HEIGHT      = 7.0f;    // tiles of free fall after which the mid-air ragdoll starts
constexpr float FALL_RAGDOLL_HEIGHT     = 7.0f;    // tiles: only if ENABLE_MIDAIR_FALL = false, ragdoll on landing above this height
constexpr float FALL_DAMAGE_HEIGHT      = 13.0f;   // tiles of total fall (from the highest point) -> loses the power-up (or a life if small)
constexpr bool  FALL_IGNORE_GROUNDPOUND = true;    // a voluntary ground pound does not count as a fall
constexpr float FALL_TOPPLE_SPEED       = 1.2f;    // px/frame: forward push of the torso on impact (falls on its face)
constexpr float FALL_FLAIL_SPEED        = 1.5f;    // px/frame: arms flailing while falling in ragdoll

// "Thud" on the first ground contact after a ragdoll fall
constexpr float LANDING_MIN_IMPACT      = 1.0f;    // px/frame: minimum speed to count as the landing
constexpr bool  LANDING_SHAKE           = true;    // shakes the camera on landing
constexpr u8    LANDING_SHAKE_TYPE      = 0;       // ViewShaker shake type (0 = the lightest)
constexpr float LANDING_SQUASH_SPEED    = 2.0f;    // extra px/frame downwards for torso and head (squashes onto the ground)

// ============================================================================
//  2. SLOPE SLIDING AND REPEATED DAMAGE
// ============================================================================

constexpr bool  ENABLE_SLIDE_CRASH      = true;
constexpr float SLIDE_CRASH_SPEED       = 4.5f;    // px/frame: torso impact against a wall/step while sliding -> damage
constexpr int   SLIDE_CONTACT_MEMORY    = 12;      // frames after the last ground contact in which it still counts as "sliding"
constexpr int   DAMAGE_COOLDOWN         = 70;      // frames between two hits of damage dealt by the ragdoll
constexpr int   DAMAGE_GRACE_FRAMES     = 6;       // the first frames don't count for wall damage

// ============================================================================
//  3. HIGH-SPEED WALL CRASH (WALL BONK)
// ============================================================================

constexpr bool  ENABLE_WALL_BONK        = true;
constexpr float BONK_SPEED_RATIO        = 0.85f;   // required fraction of the maximum running speed
constexpr float BONK_BOUNCE_X           = 2.4f;    // px/frame: backwards bounce
constexpr float BONK_BOUNCE_Y           = 2.2f;    // px/frame: upwards bounce
constexpr float BONK_WHIP_SPEED         = 2.8f;    // extra px/frame backwards for torso/head/arms (whiplash)
constexpr float BONK_FEET_SPEED         = 1.5f;    // px/frame: the feet keep going towards the wall

// ============================================================================
//  4. SKID AND FALL (SKID FALL)
// ============================================================================

constexpr bool  ENABLE_SKID_FALL        = true;
constexpr float SKID_SPEED_RATIO        = 0.90f;   // the skid must start at this fraction of the maximum speed
constexpr int   SKID_FALL_FRAMES        = 9;       // frames holding the opposite direction before falling
constexpr float SKID_FEET_KICK          = 1.8f;    // px/frame: the feet slide forwards
constexpr float SKID_UPPER_BACK         = 1.6f;    // px/frame: the torso goes backwards (falls on its back)

// ============================================================================
//  5. ENEMY KNOCKBACK (when losing the power-up)
// ============================================================================

constexpr bool  ENABLE_KNOCKBACK        = true;
constexpr float KNOCK_SPEED_X           = 3.6f;    // px/frame: backwards push on pelvis/torso
constexpr float KNOCK_SPEED_Y           = 3.4f;    // px/frame: upwards push
constexpr float KNOCK_LIMB_FACTOR       = 0.35f;   // the limbs only get this fraction (they lag behind)

// ============================================================================
//  SOUNDS
//  Sound IDs (SeqArc::...). -1 = no sound.
//  To use custom audio: add/replace the sound in assets/sound/sound_data.sdat and put its ID here.
//  Voices have a Mario and a Luigi version.
// ============================================================================

constexpr s32   SFX_NONE                = -1;

constexpr s32   SFX_FALL_START          = SFX_NONE;                                                 // the mid-air ragdoll starts
constexpr s32   SFX_FALL_VOICE_MARIO    = SeqArc::SAR_MARIO_BASE::SE_VOC_MA_WOOO;                   // scream while falling
constexpr s32   SFX_FALL_VOICE_LUIGI    = SeqArc::SAR_LUIGI_BASE::SE_VOC_LU_WOOO;
constexpr s32   SFX_LANDING             = SeqArc::SAR_VS_COMMON_PLAYER_BASE::SE_PLY_HIP_ATTACK;     // thud on landing
constexpr s32   SFX_FALL_IMPACT         = SeqArc::SAR_VS_COMMON_PLAYER_BASE::SE_PLY_HIP_ATTACK;     // ragdoll on landing (without a mid-air fall)
constexpr s32   SFX_WALL_BONK           = SeqArc::SAR_VS_COMMON_PLAYER_BASE::SE_PLY_CLASH;
constexpr s32   SFX_SKID                = SeqArc::SAR_VS_COMMON_PLAYER_BASE::SE_PLY_SLIP;
constexpr s32   SFX_SKID_VOICE_MARIO    = SeqArc::SAR_MARIO_BASE::SE_VOC_MA_OTOTO;                  // "whoa whoa" while losing balance
constexpr s32   SFX_SKID_VOICE_LUIGI    = SeqArc::SAR_LUIGI_BASE::SE_VOC_LU_OTOTO;
constexpr s32   SFX_KNOCKBACK           = SFX_NONE;                                                 // the game already plays the damage sound
constexpr s32   SFX_THUD_BIG            = SeqArc::SAR_VS_COMMON_PLAYER_BASE::SE_PLY_HIP_ATTACK;     // loud thud during the ragdoll
constexpr s32   SFX_THUD_SMALL          = SeqArc::SAR_VS_COMMON_PLAYER_BASE::SE_PLY_FOOTNOTE_N;     // soft thud

constexpr float THUD_SFX_SPEED          = 3.0f;    // torso impact (px/frame) that makes a thud
constexpr int   THUD_SFX_COOLDOWN       = 10;


enum class Reason : u8 {
	FallImpact,		// landing after a high fall
	MidAirFall,		// very long fall, ragdoll already in the air
	WallBonk,		// crash into a wall while running
	SkidFall,		// skid that lasted too long
	Knockback,		// hit by an enemy
};

// Starts the ragdoll (returns false if the player can't enter it right now).
// impactSpeed: for FallImpact/MidAirFall it is the virtual fall speed (px/frame).
// dir: horizontal direction of the push (+1 right, -1 left), 0 = automatic.
bool start(Player* player, Reason reason, float impactSpeed = 0.0f, s32 dir = 0);

bool isActive(const Player* player);

} // namespace Ragdoll
