#include "ragdoll.hpp"
#include <cmath>

/*
	Ragdoll fisico articolato per Mario/Luigi.

	HOOK USATI (NCPatcher):
		ncp_hook(0x020FD1D4, 10)  Player::onUpdate          -> rilevamento cadute / bonk / derapata / knockback
		ncp_hook(0x02104A74, 10)  Player::damage            -> memorizza la posizione del nemico che colpisce
		ncp_hook(0x02104DC8, 10)  Player::losePowerup       -> knockback quando perde il power-up
		ncp_hook(0x0212D154, 11)  PlayerModel::render       -> sovrascrive la matrice del corpo e le rotazioni dei joint

	Il ragdoll è un vero main state del giocatore (Player::switchMainState), quindi
	input e logica di movimento del gioco sono disattivati finché dura.

	SCHELETRO (letto da /player/mario_model.nsbmd e luigi_model.nsbmd, uguale per
	modello grande e piccolo, nodi in ordine SBC = genitore prima del figlio):
		 0 mario_all_root          8 spin       (busto)
		 1 skl_root (bacino)       9 arm_l1     (spalla sx)
		 2 leg_l1  (anca sx)      10 arm_l2     (gomito sx)
		 3 leg_l2  (ginocchio sx) 11 wrist_l1   (polso sx)
		 4 ankle_l1               12 arm_r1     (spalla dx)
		 5 leg_r1  (anca dx)      13 arm_r2     (gomito dx)
		 6 leg_r2  (ginocchio dx) 14 wrist_r1   (polso dx)
		 7 ankle_r1               15 face_1     (collo / attacco della testa)
*/

using namespace Ragdoll;

namespace {

// ============================================================================
//  Scheletro
// ============================================================================

enum : u8 {
	N_AllRoot = 0, N_SklRoot = 1,
	N_LegL1 = 2, N_LegL2 = 3, N_AnkleL = 4,
	N_LegR1 = 5, N_LegR2 = 6, N_AnkleR = 7,
	N_Spin = 8,
	N_ArmL1 = 9, N_ArmL2 = 10, N_WristL = 11,
	N_ArmR1 = 12, N_ArmR2 = 13, N_WristR = 14,
	N_Face = 15,
	NodeCount = 16,

	P_Head = 16,			// particella extra: centro della testa
	ParticleCount = 17		// la particella 0 (all_root) non è simulata
};

constexpr u8 NoParent = 0xFF;
constexpr u8 nodeParent[NodeCount] = { NoParent, 0, 1, 2, 3, 1, 5, 6, 1, 8, 9, 10, 8, 12, 13, 8 };

// Joint la cui rotazione è guidata dalla fisica: direzione dalla particella "from" alla "to".
struct Bone { u8 node, from, to; };
constexpr Bone bones[] = {
	{ N_SklRoot, N_SklRoot, N_Spin   },		// 0 bacino
	{ N_Spin,    N_Spin,    N_Face   },		// 1 busto
	{ N_Face,    N_Face,    P_Head   },		// 2 testa
	{ N_LegL1,   N_LegL1,   N_LegL2  },		// 3 coscia sx
	{ N_LegL2,   N_LegL2,   N_AnkleL },		// 4 stinco sx
	{ N_LegR1,   N_LegR1,   N_LegR2  },		// 5 coscia dx
	{ N_LegR2,   N_LegR2,   N_AnkleR },		// 6 stinco dx
	{ N_ArmL1,   N_ArmL1,   N_ArmL2  },		// 7 braccio sx
	{ N_ArmL2,   N_ArmL2,   N_WristL },		// 8 avambraccio sx
	{ N_ArmR1,   N_ArmR1,   N_ArmR2  },		// 9 braccio dx
	{ N_ArmR2,   N_ArmR2,   N_WristR },		// 10 avambraccio dx
};
constexpr u32 BoneCount = sizeof(bones) / sizeof(bones[0]);

// Indice in bones[] per ogni nodo, -1 = il nodo segue il genitore con la rotazione registrata.
constexpr s8 nodeBone[NodeCount] = { -1, 0, 3, 4, -1, 5, 6, -1, 1, 7, 8, -1, 9, 10, -1, 2 };

// Vincoli di distanza
struct Link { u8 a, b; float stiffness; };
constexpr Link links[] = {
	// ossa
	{ N_SklRoot, N_Spin,   BONE_STIFFNESS },
	{ N_Spin,    N_Face,   BONE_STIFFNESS },
	{ N_Face,    P_Head,   BONE_STIFFNESS },
	{ N_LegL1,   N_LegL2,  BONE_STIFFNESS },
	{ N_LegL2,   N_AnkleL, BONE_STIFFNESS },
	{ N_LegR1,   N_LegR2,  BONE_STIFFNESS },
	{ N_LegR2,   N_AnkleR, BONE_STIFFNESS },
	{ N_ArmL1,   N_ArmL2,  BONE_STIFFNESS },
	{ N_ArmL2,   N_WristL, BONE_STIFFNESS },
	{ N_ArmR1,   N_ArmR2,  BONE_STIFFNESS },
	{ N_ArmR2,   N_WristR, BONE_STIFFNESS },
	// triangolo del bacino
	{ N_SklRoot, N_LegL1,  BONE_STIFFNESS },
	{ N_SklRoot, N_LegR1,  BONE_STIFFNESS },
	{ N_LegL1,   N_LegR1,  BONE_STIFFNESS },
	// triangolo delle spalle
	{ N_Spin,    N_ArmL1,  BONE_STIFFNESS },
	{ N_Spin,    N_ArmR1,  BONE_STIFFNESS },
	{ N_ArmL1,   N_ArmR1,  BONE_STIFFNESS },
	// controventature del tronco
	{ N_LegL1,   N_Spin,    TORSO_STIFFNESS },
	{ N_LegR1,   N_Spin,    TORSO_STIFFNESS },
	{ N_ArmL1,   N_SklRoot, TORSO_STIFFNESS },
	{ N_ArmR1,   N_SklRoot, TORSO_STIFFNESS },
	// collo e testa
	{ N_Face,    N_ArmL1,  NECK_STIFFNESS },
	{ N_Face,    N_ArmR1,  NECK_STIFFNESS },
	{ P_Head,    N_Spin,   NECK_SOFT_STIFFNESS },
};
constexpr u32 LinkCount = sizeof(links) / sizeof(links[0]);

// Limiti angolari: angolo con segno da (b-a) a (c-b), per Mario rivolto a destra
struct AngleLimit { u8 a, b, c; float minDeg, maxDeg; };
constexpr AngleLimit angleLimits[] = {
	{ N_LegL1,  N_LegL2,  N_AnkleL, KNEE_MIN_DEG,  KNEE_MAX_DEG  },
	{ N_LegR1,  N_LegR2,  N_AnkleR, KNEE_MIN_DEG,  KNEE_MAX_DEG  },
	{ N_ArmL1,  N_ArmL2,  N_WristL, ELBOW_MIN_DEG, ELBOW_MAX_DEG },
	{ N_ArmR1,  N_ArmR2,  N_WristR, ELBOW_MIN_DEG, ELBOW_MAX_DEG },
	{ N_Spin,   N_LegL1,  N_LegL2,  HIP_MIN_DEG,   HIP_MAX_DEG   },
	{ N_Spin,   N_LegR1,  N_LegR2,  HIP_MIN_DEG,   HIP_MAX_DEG   },
	{ N_SklRoot,N_Spin,   N_Face,   SPINE_MIN_DEG, SPINE_MAX_DEG },
	{ N_Spin,   N_Face,   P_Head,   NECK_MIN_DEG,  NECK_MAX_DEG  },
};
constexpr u32 AngleLimitCount = sizeof(angleLimits) / sizeof(angleLimits[0]);

constexpr float particleMass[ParticleCount] = {
	1.0f,
	MASS_PELVIS,
	MASS_HIP_SHOULDER, MASS_KNEE_ELBOW, MASS_HAND_FOOT,
	MASS_HIP_SHOULDER, MASS_KNEE_ELBOW, MASS_HAND_FOOT,
	MASS_CHEST,
	MASS_HIP_SHOULDER, MASS_KNEE_ELBOW, MASS_HAND_FOOT,
	MASS_HIP_SHOULDER, MASS_KNEE_ELBOW, MASS_HAND_FOOT,
	MASS_NECK,
	MASS_HEAD
};

constexpr float particleRadius[ParticleCount] = {
	0.0f,
	RADIUS_PELVIS,
	RADIUS_HIP_SHOULDER, RADIUS_KNEE_ELBOW, RADIUS_HAND_FOOT,
	RADIUS_HIP_SHOULDER, RADIUS_KNEE_ELBOW, RADIUS_HAND_FOOT,
	RADIUS_CHEST,
	RADIUS_HIP_SHOULDER, RADIUS_KNEE_ELBOW, RADIUS_HAND_FOOT,
	RADIUS_HIP_SHOULDER, RADIUS_KNEE_ELBOW, RADIUS_HAND_FOOT,
	RADIUS_NECK,
	RADIUS_HEAD
};

NTR_INLINE bool isTorsoParticle(u32 i) {
	return i == N_SklRoot || i == N_Spin || i == N_Face || i == P_Head;
}

NTR_INLINE bool isUpperBody(u32 i) {
	return i >= N_Spin;	// busto, braccia, collo, testa
}

NTR_INLINE bool isFoot(u32 i) {
	return i == N_LegL2 || i == N_AnkleL || i == N_LegR2 || i == N_AnkleR;
}

NTR_INLINE bool isLimbEnd(u32 i) {
	return i == N_LegL2 || i == N_AnkleL || i == N_LegR2 || i == N_AnkleR ||
	       i == N_ArmL2 || i == N_WristL || i == N_ArmR2 || i == N_WristR;
}

// ============================================================================
//  Matematica (float, convenzione a colonne: v' = M * v)
//  Le matrici NITRO sono a righe (v' = v * M), quindi M_colonne = M_nitro^T.
// ============================================================================

constexpr float Deg2Rad = 3.14159265f / 180.0f;

struct M3 {
	float m[3][3];
};

NTR_INLINE float fx2f(fx32 v) {
	return float(v) * (1.0f / 4096.0f);
}

NTR_INLINE fx32 f2fx(float f) {
	return fx32(f * 4096.0f + (f >= 0.0f ? 0.5f : -0.5f));
}

NTR_INLINE float clampf(float v, float lo, float hi) {
	return v < lo ? lo : (v > hi ? hi : v);
}

NTR_INLINE float maxf(float a, float b) {
	return a > b ? a : b;
}

M3 identity() {
	M3 r;
	for (u32 i = 0; i < 3; i++)
		for (u32 j = 0; j < 3; j++)
			r.m[i][j] = (i == j) ? 1.0f : 0.0f;
	return r;
}

M3 mul(const M3& a, const M3& b) {
	M3 r;
	for (u32 i = 0; i < 3; i++)
		for (u32 j = 0; j < 3; j++)
			r.m[i][j] = a.m[i][0] * b.m[0][j] + a.m[i][1] * b.m[1][j] + a.m[i][2] * b.m[2][j];
	return r;
}

// a^T * b
M3 mulTA(const M3& a, const M3& b) {
	M3 r;
	for (u32 i = 0; i < 3; i++)
		for (u32 j = 0; j < 3; j++)
			r.m[i][j] = a.m[0][i] * b.m[0][j] + a.m[1][i] * b.m[1][j] + a.m[2][i] * b.m[2][j];
	return r;
}

void mulVec(const M3& a, const float v[3], float out[3]) {
	for (u32 i = 0; i < 3; i++)
		out[i] = a.m[i][0] * v[0] + a.m[i][1] * v[1] + a.m[i][2] * v[2];
}

M3 fromNitro(const MtxFx33& r) {
	M3 c;
	for (u32 i = 0; i < 3; i++)
		for (u32 j = 0; j < 3; j++)
			c.m[i][j] = fx2f(r.m[j][i]);
	return c;
}

// ============================================================================
//  Virgola fissa (fx32, 1.0 = 4096, 1 px = 4096)
//
//  L'ARM9 del DS non ha FPU: ogni operazione float è emulata in software
//  (decine di cicli per + e *, migliaia per sqrtf/atan2f/sinf/cosf).
//  Il float resta solo nel codice che gira una volta (buildRef, avvio del ragdoll);
//  tutto ciò che gira ogni frame usa interi, moltiplicazioni a 64 bit, la
//  radice/divisione hardware (FX_Sqrt, FX_Div, FX_InvSqrt) e le tabelle del gioco
//  (FX_Atan2Idx, FX_SinIdx, FX_CosIdx).
// ============================================================================

constexpr fx32 FX(float f) {
	return fx32(f * 4096.0f + (f >= 0.0f ? 0.5f : -0.5f));
}

constexpr fx32 FX_1 = 0x1000;
constexpr fx32 PX16 = 16 << 12;		// un tile

NTR_INLINE fx32 mulx(fx32 a, fx32 b) {
	return fx32((s64(a) * s64(b) + 0x800) >> 12);
}

NTR_INLINE fx32 absx(fx32 v) {
	return v < 0 ? -v : v;
}

NTR_INLINE fx32 maxx(fx32 a, fx32 b) {
	return a > b ? a : b;
}

NTR_INLINE fx32 minx(fx32 a, fx32 b) {
	return a < b ? a : b;
}

NTR_INLINE fx32 clampx(fx32 v, fx32 lo, fx32 hi) {
	return v < lo ? lo : (v > hi ? hi : v);
}

// Angolo in gradi -> indice angolare NITRO (65536 = 360°)
constexpr s32 degIdx(float deg) {
	return s32(deg * (65536.0f / 360.0f));
}

// Normalizza (x, y). Il vettore viene prima riportato fra 1 e 4 px (solo shift)
// così FX_InvSqrt lavora sempre con la massima precisione.
bool normalize2(fx32& x, fx32& y) {

	u32 m = u32(maxx(absx(x), absx(y)));
	if (m == 0)
		return false;

	const s32 top = 31 - __builtin_clz(m);	// bit più alto
	if (top < 12) {
		x <<= (12 - top);
		y <<= (12 - top);
	} else if (top > 13) {
		x >>= (top - 13);
		y >>= (top - 13);
	}

	const fx32 inv = FX_InvSqrt(mulx(x, x) + mulx(y, y));
	x = mulx(x, inv);
	y = mulx(y, inv);
	return true;

}

struct M3x {
	fx32 m[3][3];
};

M3x mulx3(const M3x& a, const M3x& b) {
	M3x r;
	for (u32 i = 0; i < 3; i++)
		for (u32 j = 0; j < 3; j++)
			r.m[i][j] = fx32((s64(a.m[i][0]) * b.m[0][j] + s64(a.m[i][1]) * b.m[1][j] + s64(a.m[i][2]) * b.m[2][j] + 0x800) >> 12);
	return r;
}

// a^T * b
M3x mulTAx(const M3x& a, const M3x& b) {
	M3x r;
	for (u32 i = 0; i < 3; i++)
		for (u32 j = 0; j < 3; j++)
			r.m[i][j] = fx32((s64(a.m[0][i]) * b.m[0][j] + s64(a.m[1][i]) * b.m[1][j] + s64(a.m[2][i]) * b.m[2][j] + 0x800) >> 12);
	return r;
}

void toFx(const M3& f, M3x& o) {
	for (u32 i = 0; i < 3; i++)
		for (u32 j = 0; j < 3; j++)
			o.m[i][j] = f2fx(f.m[i][j]);
}

// Coefficienti dei vincoli precalcolati dal compilatore
struct LinkCoef { fx32 ka, kb; };
struct AngleCoef { s32 lo[2], hi[2]; fx32 shareA, shareC; };	// [0] = guarda a destra, [1] = a sinistra

struct CoefTable {

	LinkCoef link[LinkCount];
	AngleCoef angle[AngleLimitCount];

	constexpr CoefTable() : link{}, angle{} {

		for (u32 i = 0; i < LinkCount; i++) {
			const float wa = 1.0f / particleMass[links[i].a];
			const float wb = 1.0f / particleMass[links[i].b];
			link[i].ka = FX(links[i].stiffness * wa / (wa + wb));
			link[i].kb = FX(links[i].stiffness * wb / (wa + wb));
		}

		for (u32 i = 0; i < AngleLimitCount; i++) {
			const s32 lo = degIdx(angleLimits[i].minDeg);
			const s32 hi = degIdx(angleLimits[i].maxDeg);
			angle[i].lo[0] = lo;
			angle[i].hi[0] = hi;
			angle[i].lo[1] = -hi;	// specchiato
			angle[i].hi[1] = -lo;
			const float wa = 1.0f / particleMass[angleLimits[i].a];
			const float wc = 1.0f / particleMass[angleLimits[i].c];
			angle[i].shareA = FX(ANGLE_STIFFNESS * wa / (wa + wc));
			angle[i].shareC = FX(ANGLE_STIFFNESS * wc / (wa + wc));
		}

	}

};

constexpr CoefTable coef;

// Costanti della simulazione per sotto-passo
constexpr fx32 kGravity          = FX(GRAVITY / float(SUBSTEPS * SUBSTEPS));
constexpr fx32 kDrag             = FX(1.0f - AIR_DRAG / float(SUBSTEPS));
constexpr fx32 kMaxSub           = FX(MAX_SPEED / float(SUBSTEPS));
constexpr fx32 kFlatNY           = FX(FLAT_GROUND_NORMAL_Y);
constexpr fx32 kKeepGround       = FX(1.0f - GROUND_FRICTION);
constexpr fx32 kKeepSlope        = FX(1.0f - SLOPE_FRICTION);
constexpr fx32 kKeepWall         = FX(1.0f - WALL_FRICTION);
constexpr s64  kStaticSpeed2     = s64(FX(STATIC_FRICTION_SPEED)) * s64(FX(STATIC_FRICTION_SPEED));
constexpr fx32 kRestitution      = FX(RESTITUTION);
constexpr fx32 kWallRestitution  = FX(WALL_RESTITUTION);
constexpr fx32 kBounceMin        = FX(BOUNCE_MIN_SPEED);

// ============================================================================
//  Stato
// ============================================================================

// Dati di riferimento di un modello del corpo (0 = grande, 1 = piccolo)
struct ModelRef {
	bool captured;							// matrice di rendering catturata nel frame registrato
	bool valid;								// posa di riferimento costruita
	MtxFx43 renderMtx;						// matrice del corpo usata dal gioco al momento della registrazione
	float scaleX;							// scala passata a PlayerModel::render
	M3 A;									// rotazione modello -> mondo (senza scala)
	float k;								// unità modello -> pixel
	M3 M0[NodeCount];						// orientamento di riferimento di ogni nodo (spazio modello)
	float P0[NodeCount][3];					// posizione di riferimento di ogni nodo (spazio modello)
	float W0[ParticleCount][2];				// posizione di riferimento delle particelle relativa all'origine del modello (px)
	float refDir[BoneCount][2];				// direzione 2D di riferimento di ogni osso guidato
	float restLen[LinkCount];				// lunghezze a riposo dei vincoli
	float size;								// fattore di taglia rispetto a Mario grande
	NNSG3dJntAnmResult rec[NodeCount];		// buffer joint usato da NNS al posto dell'animazione
	NNSG3dJntAnmResult* savedRec;			// valore originale di renderObj.recJntAnm

	// --- versioni in virgola fissa usate ogni frame ---
	M3x M0x[NodeCount];						// M0
	M3x Lrec[NodeCount];					// rotazione locale registrata (M0[genitore]^T * M0[n]) dei nodi non guidati
	M3x ATA, KA, K2A;						// A^T Rz A = ATA + sin * KA + (1 - cos) * K2A
	fx32 W0x[ParticleCount][2];
	fx32 refDirX[BoneCount][2];
	fx32 radius[ParticleCount];				// raggi di collisione già scalati
	fx32 restX[LinkCount];					// lunghezze a riposo
	s32 invRest2[LinkCount];				// 2^24 / lunghezza^2 (px)
	fx32 pelvisOffset;						// bacino -> piedi del giocatore
};

struct RagParticle {
	fx32 x, y;			// posizione (px, fx32)
	fx32 px, py;		// posizione al sotto-passo precedente
	fx32 vxPre, vyPre;	// velocità prima di vincoli e collisioni (px / sotto-passo)
	fx32 nx, ny;		// spinta di collisione accumulata nel sotto-passo
	bool contact;
};

struct PlayerRagdoll {
	Player* player;
	bool active;			// main state ragdoll attivo e buffer installati
	bool simulating;		// posa registrata e particelle inizializzate
	bool physicsValid;		// le particelle contengono uno stato valido (per riprendere dopo un danno)
	bool resume;			// il prossimo ingresso nel main state riprende la simulazione esistente
	Reason reason;
	float impactSpeed;
	float fallApexY;		// punto più alto della caduta (px), per il danno all'atterraggio
	bool awaitingLanding;	// caduta in ragdoll: la prossima toccata a terra è la "botta"
	float baseVX, baseVY;
	s32 facing;				// +1 destra, -1 sinistra
	s32 dir;				// direzione della spinta
	u16 frames;
	u16 waitFrames;
	u16 settleFrames;
	u16 damageCooldown;
	u16 thudCooldown;
	u16 floorMemory;
	u8 bounceCount;
	u8 bounceCooldown;
	// risultati dell'ultimo frame (px/frame, fx32)
	fx32 floorImpact;
	fx32 torsoFloorImpact;
	fx32 torsoWallImpact;
	fx32 maxImpact;
	bool anyFloorContact;
	ModelRef ref[2];
	RagParticle p[ParticleCount];
};

struct PlayerTracker {
	float apexY;
	float lastVelX;
	bool wasGrounded;
	bool skidding;
	s8 skidDir;
	u8 skidFrames;
	u16 cooldown;
	bool pendingKnock;
	s8 knockDir;
	u8 attackerTimer;
	float attackerX;
};

constexpr u32 InitMagic = 0x52474431; // "RGD1"

u32 g_initMagic;
PlayerRagdoll g_rag[2];
PlayerTracker g_trk[2];
bool g_selfDamage;
fx32 g_damageImpact;	// velocità d'impatto (px/frame) equivalente a FALL_DAMAGE_HEIGHT

float fallSpeedForHeight(float tiles);

// ============================================================================
//  Utilità giocatore
// ============================================================================

void resetPlayer(u32 pid, Player* player) {

	PlayerRagdoll& r = g_rag[pid];
	r.player = player;
	r.active = false;
	r.simulating = false;
	r.physicsValid = false;
	r.resume = false;
	for (u32 i = 0; i < 2; i++) {
		r.ref[i].valid = false;
		r.ref[i].captured = false;
		r.ref[i].savedRec = nullptr;
	}

	PlayerTracker& t = g_trk[pid];
	t.apexY = player ? fx2f(player->position.y) : 0.0f;
	t.lastVelX = 0.0f;
	t.wasGrounded = true;
	t.skidding = false;
	t.skidDir = 0;
	t.skidFrames = 0;
	t.cooldown = 0;
	t.pendingKnock = false;
	t.knockDir = 0;
	t.attackerTimer = 0;
	t.attackerX = 0.0f;

}

void ensureInit() {

	if (g_initMagic == InitMagic)
		return;

	g_initMagic = InitMagic;
	g_selfDamage = false;
	g_damageImpact = f2fx(fallSpeedForHeight(FALL_DAMAGE_HEIGHT));
	resetPlayer(0, nullptr);
	resetPlayer(1, nullptr);

}

NTR_INLINE u32 playerIndex(const Player* player) {
	return player->playerID & 1;
}

NTR_INLINE u32 modelIndex(const PlayerModel& pm) {
	u32 i = u32(pm.modelState);
	return i > 1 ? 0 : i;
}

NTR_INLINE Model* bodyModel(PlayerModel& pm, u32 index) {
	return pm.models[index].body;
}

bool ragdollState(Player* self, void* arg);

Player::StateFunction ragdollStateFn() {
	return ptmf_cast(&ragdollState);
}

NTR_INLINE bool inDefaultTransition(Player* self) {
	return self->transitionState == &Player::defaultTransitState;
}

float horizontalSpeed(Player* self) {
	float a = fx2f(self->velocity.x);
	float b = fx2f(self->velH);
	return (b > 0.0f ? b : -b) > (a > 0.0f ? a : -a) ? b : a;
}

float dashMaxSpeed(Player* self) {
	if (self->constants)
		return fx2f(self->constants->dashMaxVelocity);
	return 3.0f;
}

float fallSpeedForHeight(float tiles) {
	return sqrtf(2.0f * GRAVITY * tiles * 16.0f);
}

bool canEnter(Player* self) {

	if (self->defeatedFlag || !inDefaultTransition(self))
		return false;

	if (self->physicsFlag.swimming || self->actionFlag.climbing || self->physicsFlag.climbing)
		return false;

	if (self->currentPowerup == PowerupState::Mega)
		return false;

	if (self->subActionFlag.invisible || self->subActionFlag.usingPipeCannon)
		return false;

	if (!bodyModel(self->model, 0))
		return false;

	return true;

}

void playSFX(Player* self, s32 sfx) {
	if (sfx >= 0)
		SND::playSFXUnique(sfx, &self->position);
}

// Voce del personaggio giusto (Mario o Luigi)
void playVoice(Player* self, s32 mario, s32 luigi) {
	playSFX(self, self->characterID == 1 ? luigi : mario);
}

// ============================================================================
//  Collisione con i tile
// ============================================================================

enum TileKind : u8 {
	TK_Empty,
	TK_Solid,
	TK_Semi,			// semisolido (solo dall'alto)
	TK_Slope,
	TK_SemiSlope,		// pendenza semisolida
	TK_CeilSlope
};

constexpr u8 SlopeEdge = 10;	// CollisionMgr::SlopeType::Edge
constexpr u8 SlopeTypeCount = 19;

struct TileEntry {
	s32 tx, ty;
	u8 kind, slope;
};

// Cache a indirizzamento diretto: 16 x 8 tile attorno al ragdoll senza collisioni.
// Svuotata a ogni frame (i blocchi possono rompersi).
constexpr u32 TileCacheW = 16;
constexpr u32 TileCacheH = 8;
constexpr u32 TileCacheSize = TileCacheW * TileCacheH;
TileEntry g_tileCache[TileCacheSize];

void clearTileCache() {
	for (u32 i = 0; i < TileCacheSize; i++)
		g_tileCache[i].tx = 0x7FFFFFFF;
}

void classifyTile(u32 t, u8& kind, u8& slope) {

	slope = u8(t & 0xFF);

	if (t & TileType::Slope) {
		if (slope == SlopeEdge || slope >= SlopeTypeCount)
			kind = (t & TileType::SolidOnTop) ? TK_Semi : TK_Solid;
		else
			kind = (t & TileType::SolidOnTop) ? TK_SemiSlope : TK_Slope;
		return;
	}

	if (t & TileType::CeilingSlope) {
		kind = (slope == SlopeEdge || slope >= SlopeTypeCount) ? TK_Solid : TK_CeilSlope;
		return;
	}

	if (t & TileType::SolidMask) {
		kind = TK_Solid;
		return;
	}

	if (t & TileType::SolidOnTop) {
		kind = TK_Semi;
		return;
	}

	kind = TK_Empty;

}

// tx = colonna, ty = riga verso il basso (y del mondo = -ty*16 al bordo superiore)
NTR_INLINE const TileEntry& tileAt(s32 tx, s32 ty) {

	static const TileEntry solidEdge = { 0, 0, TK_Solid, 0 };
	static const TileEntry emptyTop = { 0, 0, TK_Empty, 0 };

	if (tx < 0)			// bordo sinistro del livello
		return solidEdge;
	if (ty < 0)			// sopra il livello
		return emptyTop;

	TileEntry& e = g_tileCache[(u32(tx) & (TileCacheW - 1)) | ((u32(ty) & (TileCacheH - 1)) * TileCacheW)];
	if (e.tx != tx || e.ty != ty) {
		e.tx = tx;
		e.ty = ty;
		u32 t = CollisionMgr::getTileType(fx32((tx * 16 + 8) << 12), fx32(-((ty * 16 + 8) << 12)));
		classifyTile(t, e.kind, e.slope);
	}

	return e;

}

NTR_INLINE bool tileSolid(s32 tx, s32 ty) {
	return tileAt(tx, ty).kind == TK_Solid;
}

// Normale (verso l'alto) di una pendenza con gradiente g: (-g, 1) / sqrt(1 + g^2)
struct SlopeNormal { fx32 nx, ny; };
constexpr SlopeNormal SN_Flat   = { 0,                 FX_1 };
constexpr SlopeNormal SN_Up1    = { FX(-0.70710678f),  FX(0.70710678f) };
constexpr SlopeNormal SN_Down1  = { FX( 0.70710678f),  FX(0.70710678f) };
constexpr SlopeNormal SN_Up05   = { FX(-0.44721360f),  FX(0.89442719f) };
constexpr SlopeNormal SN_Down05 = { FX( 0.44721360f),  FX(0.89442719f) };
constexpr SlopeNormal SN_Up2    = { FX(-0.89442719f),  FX(0.44721360f) };
constexpr SlopeNormal SN_Down2  = { FX( 0.89442719f),  FX(0.44721360f) };
constexpr SlopeNormal SN_Up025  = { FX(-0.24253563f),  FX(0.97014250f) };
constexpr SlopeNormal SN_Down025= { FX( 0.24253563f),  FX(0.97014250f) };

// Altezza della superficie di una pendenza dal fondo del tile (0..16 px), u = x nel tile (0..16 px), in fx32.
// Ritorna anche la normale della superficie in quel punto.
fx32 slopeSurface(u8 type, fx32 u, SlopeNormal& n) {

	constexpr fx32 H = PX16 / 2;	// 8 px

	switch (type) {
	case 0:  n = SN_Up1;    return u;							// Up1x1
	case 1:  n = SN_Down1;  return PX16 - u;					// Down1x1
	case 2:  n = SN_Up05;   return u >> 1;						// Up2x1Part1
	case 3:  n = SN_Up05;   return H + (u >> 1);				// Up2x1Part2
	case 4:  n = SN_Down05; return PX16 - (u >> 1);				// Down2x1Part1
	case 5:  n = SN_Down05; return H - (u >> 1);				// Down2x1Part2
	case 6:  n = u >= H ? SN_Up2 : SN_Flat;   return clampx(2 * u - PX16, 0, PX16);	// Up1x2Part1   (tile superiore)
	case 7:  n = u <= H ? SN_Up2 : SN_Flat;   return clampx(2 * u, 0, PX16);			// Up1x2Part2   (tile inferiore)
	case 8:  n = u <= H ? SN_Down2 : SN_Flat; return clampx(PX16 - 2 * u, 0, PX16);	// Down1x2Part1 (tile superiore)
	case 9:  n = u >= H ? SN_Down2 : SN_Flat; return clampx(2 * PX16 - 2 * u, 0, PX16);	// Down1x2Part2 (tile inferiore)
	case 11: case 12: case 13: case 14:							// Up4x1Part1-4
		n = SN_Up025;
		return fx32(type - 11) * (PX16 / 4) + (u >> 2);
	case 15: case 16: case 17: case 18:							// Down4x1Part1-4
		n = SN_Down025;
		return PX16 - fx32(type - 15) * (PX16 / 4) - (u >> 2);
	default:
		n = SN_Flat;
		return PX16;
	}

}

// Proietta una particella fuori dai tile solidi. Ritorna true se c'è stato contatto.
bool projectParticle(RagParticle& q, fx32 r) {

	constexpr fx32 SemiTolerance = FX(0.75f);
	constexpr fx32 OnePx = FX_1;
	constexpr fx32 UMax = PX16 - 1;

	bool hit = false;

	for (u32 pass = 0; pass < 2; pass++) {

		// floor(v / 16 px) = shift aritmetico
		const s32 tx0 = (q.x - r) >> 16;
		const s32 tx1 = (q.x + r) >> 16;
		const s32 ty0 = (-(q.y + r)) >> 16;
		const s32 ty1 = (-(q.y - r)) >> 16;

		bool moved = false;

		for (s32 ty = ty0; ty <= ty1; ty++) {
			for (s32 tx = tx0; tx <= tx1; tx++) {

				const TileEntry& tile = tileAt(tx, ty);
				const u8 kind = tile.kind;
				if (kind == TK_Empty)
					continue;

				const fx32 left = fx32(tx) << 16;
				const fx32 right = left + PX16;
				const fx32 top = -(fx32(ty) << 16);
				const fx32 bottom = top - PX16;

				fx32 dx = 0, dy = 0;

				switch (kind) {

				case TK_Solid: {

					if (q.x + r <= left || q.x - r >= right || q.y + r <= bottom || q.y - r >= top)
						break;

					// Spinge verso la faccia esposta più vicina (le facce interne tra due tile pieni sono ignorate)
					fx32 best = 0x7FFFFFFF;
					if (!tileSolid(tx, ty - 1)) { fx32 pen = top - (q.y - r);    if (pen < best) { best = pen; dx = 0; dy = pen; } }
					if (!tileSolid(tx, ty + 1)) { fx32 pen = (q.y + r) - bottom; if (pen < best) { best = pen; dx = 0; dy = -pen; } }
					if (!tileSolid(tx - 1, ty)) { fx32 pen = (q.x + r) - left;   if (pen < best) { best = pen; dx = -pen; dy = 0; } }
					if (!tileSolid(tx + 1, ty)) { fx32 pen = right - (q.x - r);  if (pen < best) { best = pen; dx = pen; dy = 0; } }
					if (best == 0x7FFFFFFF)
						dy = top - (q.y - r);	// completamente dentro: verso l'alto
					break;

				}

				case TK_Semi: {

					if (q.x + r <= left || q.x - r >= right)
						break;
					if (q.y - r < top && q.py - r >= top - SemiTolerance && q.y > bottom)
						dy = top - (q.y - r);
					break;

				}

				case TK_Slope:
				case TK_SemiSlope: {

					SlopeNormal n;
					const fx32 s = bottom + slopeSurface(tile.slope, clampx(q.x - left, 0, UMax), n);

					const fx32 dist = mulx(q.y - s, n.ny);	// distanza con segno dalla superficie
					if (dist >= r || q.y < bottom - r)
						break;

					if (kind == TK_SemiSlope) {
						SlopeNormal np;
						const fx32 sp = bottom + slopeSurface(tile.slope, clampx(q.px - left, 0, UMax), np);
						if (mulx(q.py - sp, n.ny) < r - OnePx)
							break;	// arrivava da sotto: passa attraverso
					}

					const fx32 push = r - dist;
					dx = mulx(n.nx, push);
					dy = mulx(n.ny, push);
					break;

				}

				case TK_CeilSlope: {

					// superficie capovolta: altezza = 16 - h, normale verso il basso (-g, -1) / sqrt(1 + g^2)
					SlopeNormal n;
					const fx32 s = bottom + PX16 - slopeSurface(tile.slope, clampx(q.x - left, 0, UMax), n);

					const fx32 dist = mulx(s - q.y, n.ny);
					if (dist >= r || q.y > top + r)
						break;

					const fx32 push = r - dist;
					dx = mulx(n.nx, push);
					dy = -mulx(n.ny, push);
					break;

				}

				default:
					break;

				}

				if (dx != 0 || dy != 0) {
					q.x += dx;
					q.y += dy;
					q.nx += dx;
					q.ny += dy;
					q.contact = true;
					moved = true;
				}

			}
		}

		if (!moved)
			break;

		hit = true;

	}

	return hit;

}

// ============================================================================
//  Posa di riferimento
// ============================================================================

void buildRef(ModelRef& ref) {

	const MtxFx43& m = ref.renderMtx;

	float row[3][3];
	for (u32 i = 0; i < 3; i++)
		for (u32 j = 0; j < 3; j++)
			row[i][j] = fx2f(m.m[i][j]);

	float sm = sqrtf(row[0][0] * row[0][0] + row[0][1] * row[0][1] + row[0][2] * row[0][2]);
	if (sm < 1e-4f)
		sm = 1.0f;

	// colonna i di A = riga i della matrice NITRO
	for (u32 i = 0; i < 3; i++)
		for (u32 j = 0; j < 3; j++)
			ref.A.m[j][i] = row[i][j] / sm;

	float scale = ref.scaleX > 1e-4f ? ref.scaleX : 1.0f;
	ref.k = FORCE_MODEL_SCALE > 0.0f ? FORCE_MODEL_SCALE : sm * scale;

	// Cinematica diretta della posa registrata
	for (u32 n = 0; n < NodeCount; n++) {

		const NNSG3dJntAnmResult& res = ref.rec[n];
		u32 flag = u32(res.flag);

		M3 L = (flag & NNS_G3D_JNTANM_RESULTFLAG_ROT_ZERO) ? identity() : fromNitro(res.rot);
		float t[3] = { 0.0f, 0.0f, 0.0f };
		if (!(flag & NNS_G3D_JNTANM_RESULTFLAG_TRANS_ZERO)) {
			t[0] = fx2f(res.trans.x);
			t[1] = fx2f(res.trans.y);
			t[2] = fx2f(res.trans.z);
		}

		u8 p = nodeParent[n];
		if (p == NoParent) {
			ref.M0[n] = L;
			ref.P0[n][0] = t[0];
			ref.P0[n][1] = t[1];
			ref.P0[n][2] = t[2];
		} else {
			ref.M0[n] = mul(ref.M0[p], L);
			float o[3];
			mulVec(ref.M0[p], t, o);
			ref.P0[n][0] = ref.P0[p][0] + o[0];
			ref.P0[n][1] = ref.P0[p][1] + o[1];
			ref.P0[n][2] = ref.P0[p][2] + o[2];
		}

	}

	// Posizioni nel mondo relative all'origine del modello (px)
	for (u32 n = 1; n < NodeCount; n++) {
		float w[3];
		mulVec(ref.A, ref.P0[n], w);
		ref.W0[n][0] = w[0] * ref.k;
		ref.W0[n][1] = w[1] * ref.k;
	}
	ref.W0[0][0] = 0.0f;
	ref.W0[0][1] = 0.0f;

	float nx = ref.W0[N_Face][0] - ref.W0[N_Spin][0];
	float ny = ref.W0[N_Face][1] - ref.W0[N_Spin][1];
	float nl = sqrtf(nx * nx + ny * ny);
	if (nl < 1e-3f) { nx = 0.0f; ny = 1.0f; } else { nx /= nl; ny /= nl; }

	float tx = ref.W0[N_Face][0] - ref.W0[N_SklRoot][0];
	float ty = ref.W0[N_Face][1] - ref.W0[N_SklRoot][1];
	ref.size = clampf(sqrtf(tx * tx + ty * ty) / REFERENCE_TORSO_PX, 0.3f, 2.0f);

	ref.W0[P_Head][0] = ref.W0[N_Face][0] + nx * HEAD_CENTER_OFFSET * ref.size;
	ref.W0[P_Head][1] = ref.W0[N_Face][1] + ny * HEAD_CENTER_OFFSET * ref.size;

	for (u32 b = 0; b < BoneCount; b++) {
		float dx = ref.W0[bones[b].to][0] - ref.W0[bones[b].from][0];
		float dy = ref.W0[bones[b].to][1] - ref.W0[bones[b].from][1];
		float l = sqrtf(dx * dx + dy * dy);
		if (l < 1e-3f) {
			ref.refDir[b][0] = 0.0f;
			ref.refDir[b][1] = -1.0f;
		} else {
			ref.refDir[b][0] = dx / l;
			ref.refDir[b][1] = dy / l;
		}
	}

	for (u32 i = 0; i < LinkCount; i++) {
		float dx = ref.W0[links[i].b][0] - ref.W0[links[i].a][0];
		float dy = ref.W0[links[i].b][1] - ref.W0[links[i].a][1];
		ref.restLen[i] = maxf(sqrtf(dx * dx + dy * dy), 0.5f);
	}

	// --- Versioni in virgola fissa per la simulazione e il rendering ---

	for (u32 n = 0; n < NodeCount; n++) {
		toFx(ref.M0[n], ref.M0x[n]);
		const u8 p = nodeParent[n];
		if (p != NoParent && nodeBone[n] < 0)
			toFx(mulTA(ref.M0[p], ref.M0[n]), ref.Lrec[n]);
	}

	// Rotazione attorno all'asse della telecamera (z del mondo) portata nello spazio del modello:
	// A^T Rz A = A^T A + sin * A^T K A + (1 - cos) * A^T K^2 A
	M3 K = {};
	K.m[0][1] = -1.0f;
	K.m[1][0] = 1.0f;
	M3 K2 = {};
	K2.m[0][0] = -1.0f;
	K2.m[1][1] = -1.0f;
	toFx(mulTA(ref.A, ref.A), ref.ATA);
	toFx(mulTA(ref.A, mul(K, ref.A)), ref.KA);
	toFx(mulTA(ref.A, mul(K2, ref.A)), ref.K2A);

	for (u32 i = 0; i < ParticleCount; i++) {
		ref.W0x[i][0] = f2fx(ref.W0[i][0]);
		ref.W0x[i][1] = f2fx(ref.W0[i][1]);
		ref.radius[i] = f2fx(particleRadius[i] * ref.size);
	}

	for (u32 b = 0; b < BoneCount; b++) {
		ref.refDirX[b][0] = f2fx(ref.refDir[b][0]);
		ref.refDirX[b][1] = f2fx(ref.refDir[b][1]);
	}

	for (u32 i = 0; i < LinkCount; i++) {
		ref.restX[i] = f2fx(ref.restLen[i]);
		ref.invRest2[i] = s32(16777216.0f / (ref.restLen[i] * ref.restLen[i]));
	}

	ref.pelvisOffset = f2fx(RADIUS_PELVIS * ref.size);

	ref.valid = true;

}

// Costruisce i riferimenti dei modelli la cui posa è appena stata registrata
void updateRefs(PlayerRagdoll& r) {

	for (u32 i = 0; i < 2; i++) {

		ModelRef& ref = r.ref[i];
		if (ref.valid || !ref.captured)
			continue;

		Model* body = bodyModel(r.player->model, i);
		if (!body)
			continue;

		if (body->renderObj.flag & NNS_G3D_RENDEROBJ_FLAG_RECORD)
			continue;	// non ancora disegnato

		buildRef(ref);

	}

}

void installBuffers(PlayerRagdoll& r) {

	for (u32 i = 0; i < 2; i++) {

		Model* body = bodyModel(r.player->model, i);
		if (!body)
			continue;

		ModelRef& ref = r.ref[i];
		if (body->renderObj.recJntAnm != ref.rec)
			ref.savedRec = body->renderObj.recJntAnm;

		body->renderObj.recJntAnm = ref.rec;

		if (!ref.valid) {
			ref.captured = false;
			body->renderObj.flag |= NNS_G3D_RENDEROBJ_FLAG_RECORD;
		}

	}

}

void removeBuffers(PlayerRagdoll& r) {

	if (!r.player)
		return;

	for (u32 i = 0; i < 2; i++) {

		Model* body = bodyModel(r.player->model, i);
		if (!body)
			continue;

		if (body->renderObj.recJntAnm == r.ref[i].rec)
			body->renderObj.recJntAnm = r.ref[i].savedRec;

		body->renderObj.flag &= ~u32(NNS_G3D_RENDEROBJ_FLAG_RECORD);

	}

}

// ============================================================================
//  Simulazione
// ============================================================================

// Le funzioni con argomenti float sono chiamate solo agli eventi (avvio, botta, knockback)
void setVelocity(RagParticle& q, float vx, float vy) {
	q.px = q.x - f2fx(vx / float(SUBSTEPS));
	q.py = q.y - f2fx(vy / float(SUBSTEPS));
}

void addVelocity(RagParticle& q, float vx, float vy) {
	q.px -= f2fx(vx / float(SUBSTEPS));
	q.py -= f2fx(vy / float(SUBSTEPS));
}

void initParticles(PlayerRagdoll& r, const ModelRef& ref) {

	// origine del modello nel mondo = traslazione della matrice di rendering
	const fx32 ox = ref.renderMtx.m[3][0];
	const fx32 oy = ref.renderMtx.m[3][1];

	for (u32 i = 1; i < ParticleCount; i++) {
		RagParticle& q = r.p[i];
		q.x = ox + ref.W0x[i][0];
		q.y = oy + ref.W0x[i][1];
		q.contact = false;
		q.nx = q.ny = 0;
		setVelocity(q, r.baseVX, r.baseVY);
	}

	const float f = float(r.facing);
	const float d = float(r.dir);

	for (u32 i = 1; i < ParticleCount; i++) {

		RagParticle& q = r.p[i];

		switch (r.reason) {

		case Reason::FallImpact:
			setVelocity(q, r.baseVX, -r.impactSpeed);
			if (isUpperBody(i))
				addVelocity(q, f * FALL_TOPPLE_SPEED, 0.0f);
			break;

		case Reason::MidAirFall:
			setVelocity(q, r.baseVX, -r.impactSpeed);
			if (i == N_ArmL2 || i == N_WristL || i == N_ArmR2 || i == N_WristR)
				addVelocity(q, 0.0f, FALL_FLAIL_SPEED);	// braccia che si agitano
			break;

		case Reason::WallBonk:
			setVelocity(q, d * BONK_BOUNCE_X, BONK_BOUNCE_Y);
			if (isUpperBody(i))
				addVelocity(q, d * BONK_WHIP_SPEED, 0.5f);
			if (isFoot(i))
				addVelocity(q, -d * BONK_FEET_SPEED, 0.0f);
			break;

		case Reason::SkidFall:
			// d = direzione in cui scivola, l'inerzia è conservata
			if (isFoot(i))
				addVelocity(q, d * SKID_FEET_KICK, 0.6f);
			if (isUpperBody(i))
				addVelocity(q, -d * SKID_UPPER_BACK, 0.3f);
			break;

		case Reason::Knockback: {
			float factor = isLimbEnd(i) ? KNOCK_LIMB_FACTOR : 1.0f;
			setVelocity(q, d * KNOCK_SPEED_X * factor + r.baseVX * (1.0f - factor), KNOCK_SPEED_Y * factor);
			break;
		}

		}

	}

}

void solveDistance(PlayerRagdoll& r, const ModelRef& ref) {

	// (d / riposo)^2 entro questo intervallo -> approssimazione di Newton senza radice né divisione
	constexpr fx32 NewtonMin = FX(0.64f);	// d = 0.8 * riposo
	constexpr fx32 NewtonMax = FX(1.5625f);	// d = 1.25 * riposo
	constexpr fx32 Huge = FX(256.0f);
	constexpr fx32 OneHalf = FX(1.5f);

	for (u32 i = 0; i < LinkCount; i++) {

		RagParticle& a = r.p[links[i].a];
		RagParticle& b = r.p[links[i].b];

		const fx32 dx = b.x - a.x;
		const fx32 dy = b.y - a.y;

		fx32 ratio;	// riposo / d
		if (absx(dx) >= Huge || absx(dy) >= Huge) {
			// particelle lontanissime: calcolo esatto a precisione ridotta (evita l'overflow di d^2)
			const fx32 d = FX_Sqrt(mulx(dx >> 4, dx >> 4) + mulx(dy >> 4, dy >> 4)) << 4;
			ratio = FX_Div(ref.restX[i], d);
		} else {
			const fx32 d2 = mulx(dx, dx) + mulx(dy, dy);
			if (d2 <= 0)
				continue;
			const fx32 t = fx32((s64(d2) * ref.invRest2[i]) >> 24);	// (d / riposo)^2
			if (t >= NewtonMin && t <= NewtonMax)
				ratio = OneHalf - (t >> 1);		// 1/sqrt(t) ~= 1.5 - t/2
			else
				ratio = FX_Div(ref.restX[i], FX_Sqrt(d2));
		}

		const fx32 corr = FX_1 - ratio;		// (d - riposo) / d
		const fx32 cx = mulx(dx, corr);
		const fx32 cy = mulx(dy, corr);
		const LinkCoef& k = coef.link[i];

		a.x += mulx(cx, k.ka);
		a.y += mulx(cy, k.ka);
		b.x -= mulx(cx, k.kb);
		b.y -= mulx(cy, k.kb);

	}

}

NTR_INLINE void rotateAround(RagParticle& q, const RagParticle& pivot, s32 angleIdx) {
	const s32 idx = angleIdx & 0xFFFF;
	const fx32 c = FX_CosIdx(idx);
	const fx32 s = FX_SinIdx(idx);
	const fx32 x = q.x - pivot.x;
	const fx32 y = q.y - pivot.y;
	q.x = pivot.x + mulx(x, c) - mulx(y, s);
	q.y = pivot.y + mulx(x, s) + mulx(y, c);
}

void solveAngles(PlayerRagdoll& r) {

	constexpr fx32 MinLen = 8;	// ~0.002 px

	const u32 side = r.facing < 0 ? 1 : 0;

	for (u32 i = 0; i < AngleLimitCount; i++) {

		const AngleLimit& lim = angleLimits[i];
		const AngleCoef& k = coef.angle[i];
		RagParticle& a = r.p[lim.a];
		RagParticle& b = r.p[lim.b];
		RagParticle& c = r.p[lim.c];

		const fx32 ux = b.x - a.x, uy = b.y - a.y;
		const fx32 vx = c.x - b.x, vy = c.y - b.y;
		if ((absx(ux) < MinLen && absx(uy) < MinLen) || (absx(vx) < MinLen && absx(vy) < MinLen))
			continue;

		const fx32 cross = mulx(ux, vy) - mulx(uy, vx);
		const fx32 dot = mulx(ux, vx) + mulx(uy, vy);
		if (cross == 0 && dot == 0)
			continue;

		const s32 angle = s16(FX_Atan2Idx(cross, dot));	// -32768..32767 = -180°..180°

		s32 delta;
		if (angle < k.lo[side])
			delta = k.lo[side] - angle;
		else if (angle > k.hi[side])
			delta = k.hi[side] - angle;
		else
			continue;

		rotateAround(c, b, (delta * k.shareC) >> 12);
		rotateAround(a, b, -((delta * k.shareA) >> 12));

	}

}

void collisionResponse(PlayerRagdoll& r, u32 i) {

	constexpr fx32 FloorNY = FX(0.6f);
	constexpr fx32 SlopeNY = FX(0.35f);
	constexpr fx32 ContactNY = FX(0.5f);

	RagParticle& q = r.p[i];
	if (!q.contact)
		return;

	fx32 nx = q.nx, ny = q.ny;
	if (!normalize2(nx, ny))
		return;

	const fx32 vpn = mulx(q.vxPre, nx) + mulx(q.vyPre, ny);	// velocità d'impatto (negativa = verso la superficie)
	fx32 vx = q.x - q.px;
	fx32 vy = q.y - q.py;
	const fx32 vn = mulx(vx, nx) + mulx(vy, ny);
	fx32 tx = vx - mulx(vn, nx);
	fx32 ty = vy - mulx(vn, ny);

	const bool flat = ny > kFlatNY;
	const bool floor = ny > FloorNY;
	const bool wall = !floor && ny > -FloorNY;

	if (flat && (FLAT_GROUND_NO_SLIDE || s64(tx) * tx + s64(ty) * ty < kStaticSpeed2)) {
		// terreno piano: nessuno scivolamento, solo le pendenze fanno scivolare
		tx = 0;
		ty = 0;
	} else {
		const fx32 keep = flat ? kKeepGround : (ny > SlopeNY ? kKeepSlope : kKeepWall);
		tx = mulx(tx, keep);
		ty = mulx(ty, keep);
	}

	const fx32 impact = -vpn * SUBSTEPS;	// px/frame
	fx32 newVn = vn > 0 ? vn : 0;
	if (impact > kBounceMin)
		newVn = maxx(newVn, mulx(-vpn, wall ? kWallRestitution : kRestitution));

	vx = tx + mulx(newVn, nx);
	vy = ty + mulx(newVn, ny);
	q.px = q.x - vx;
	q.py = q.y - vy;

	if (impact > 0) {

		if (impact > r.maxImpact)
			r.maxImpact = impact;

		if (floor) {
			// impatto sul pavimento di qualsiasi parte (i piedi che arrivano a terra a tutta velocità contano)
			if (impact > r.floorImpact)
				r.floorImpact = impact;
			if ((i == N_SklRoot || i == N_Spin) && impact > r.torsoFloorImpact)
				r.torsoFloorImpact = impact;
		}

		// muro / gradino preso con il busto o la testa
		if (wall && isTorsoParticle(i) && impact > r.torsoWallImpact)
			r.torsoWallImpact = impact;

	}

	if (ny > ContactNY)
		r.anyFloorContact = true;

}

void simulate(PlayerRagdoll& r, const ModelRef& ref) {

	clearTileCache();

	r.floorImpact = 0;
	r.torsoFloorImpact = 0;
	r.torsoWallImpact = 0;
	r.maxImpact = 0;
	r.anyFloorContact = false;

	for (int s = 0; s < SUBSTEPS; s++) {

		// Integrazione di Verlet
		for (u32 i = 1; i < ParticleCount; i++) {

			RagParticle& q = r.p[i];
			fx32 vx = mulx(q.x - q.px, kDrag);
			fx32 vy = mulx(q.y - q.py, kDrag);

			// |v|_1 >= |v|_2: la radice serve solo quando la particella è davvero veloce
			if (absx(vx) + absx(vy) > kMaxSub) {
				const fx32 len = FX_Sqrt(mulx(vx, vx) + mulx(vy, vy));
				if (len > kMaxSub) {
					const fx32 sc = FX_Div(kMaxSub, len);
					vx = mulx(vx, sc);
					vy = mulx(vy, sc);
				}
			}

			q.px = q.x;
			q.py = q.y;
			q.x += vx;
			q.y += vy - kGravity;
			q.vxPre = vx;
			q.vyPre = vy - kGravity;
			q.nx = 0;
			q.ny = 0;
			q.contact = false;

		}

		// Vincoli
		for (int it = 0; it < ITERATIONS; it++) {

			solveDistance(r, ref);
			solveAngles(r);

			if (COLLIDE_EVERY_ITERATION || it == ITERATIONS - 1)
				for (u32 i = 1; i < ParticleCount; i++)
					projectParticle(r.p[i], ref.radius[i]);

		}

		// Attrito e rimbalzo
		for (u32 i = 1; i < ParticleCount; i++)
			collisionResponse(r, i);

	}

}

// Velocità media delle particelle (px/frame, fx32). |v| ~= max + 3/8 min (errore < 7%)
fx32 averageSpeed(const PlayerRagdoll& r) {
	fx32 sum = 0;
	for (u32 i = 1; i < ParticleCount; i++) {
		const fx32 a = absx(r.p[i].x - r.p[i].px);
		const fx32 b = absx(r.p[i].y - r.p[i].py);
		sum += maxx(a, b) + ((minx(a, b) * 3) >> 3);
	}
	return sum * SUBSTEPS / fx32(ParticleCount - 1);
}

// Rimbalzo del corpo intero: tutte le particelle ripartono verso l'alto
void bodyBounce(PlayerRagdoll& r) {

	constexpr fx32 Factor = FX(BODY_BOUNCE_FACTOR);
	constexpr fx32 MaxUp = FX(BODY_BOUNCE_MAX_SPEED);
	constexpr fx32 Spin = FX(BODY_BOUNCE_SPIN / float(SUBSTEPS));

	const fx32 up = minx(mulx(r.torsoFloorImpact, Factor), MaxUp) / SUBSTEPS;	// px / sotto-passo

	// rotola nel verso in cui si sta muovendo
	const fx32 pelvisVX = r.p[N_SklRoot].x - r.p[N_SklRoot].px;
	const fx32 spinDir = pelvisVX > FX(0.05f) ? 1 : (pelvisVX < -FX(0.05f) ? -1 : r.facing);

	for (u32 i = 1; i < ParticleCount; i++) {

		RagParticle& q = r.p[i];
		if (q.y - q.py < up)
			q.py = q.y - up;

		if (isUpperBody(i))
			q.px -= Spin * spinDir;
		else if (isFoot(i))
			q.px += Spin * spinDir;

	}

}

// ============================================================================
//  Override dei joint
// ============================================================================

void applyPose(PlayerRagdoll& r, ModelRef& ref, MtxFx43* mtx) {

	M3x cur[NodeCount];
	cur[0] = ref.M0x[0];

	for (u32 n = 1; n < NodeCount; n++) {

		const u8 parent = nodeParent[n];
		const s8 b = nodeBone[n];

		if (b < 0) {
			// segue il genitore con la rotazione locale registrata
			cur[n] = mulx3(cur[parent], ref.Lrec[n]);
			continue;
		}

		const Bone& bone = bones[b];
		fx32 dx = r.p[bone.to].x - r.p[bone.from].x;
		fx32 dy = r.p[bone.to].y - r.p[bone.from].y;

		fx32 c = FX_1, s = 0;
		if (normalize2(dx, dy)) {
			c = mulx(ref.refDirX[b][0], dx) + mulx(ref.refDirX[b][1], dy);
			s = mulx(ref.refDirX[b][0], dy) - mulx(ref.refDirX[b][1], dx);
		}

		// Rotazione attorno all'asse della telecamera nel mondo, riportata nello spazio del modello
		const fx32 omc = FX_1 - c;
		M3x B;
		for (u32 i = 0; i < 3; i++)
			for (u32 j = 0; j < 3; j++)
				B.m[i][j] = ref.ATA.m[i][j] + mulx(s, ref.KA.m[i][j]) + mulx(omc, ref.K2A.m[i][j]);

		cur[n] = mulx3(B, ref.M0x[n]);

		const M3x local = mulTAx(cur[parent], cur[n]);

		// NITRO usa la convenzione a righe: rot = local^T
		NNSG3dJntAnmResult& res = ref.rec[n];
		for (u32 i = 0; i < 3; i++)
			for (u32 j = 0; j < 3; j++)
				res.rot.m[i][j] = local.m[j][i];

		u32 flag = u32(res.flag);
		flag &= ~u32(NNS_G3D_JNTANM_RESULTFLAG_ROT_ZERO);
		flag |= u32(NNS_G3D_JNTANM_RESULTFLAG_SCALE_ONE) |
		        u32(NNS_G3D_JNTANM_RESULTFLAG_SCALEEX0_ONE) |
		        u32(NNS_G3D_JNTANM_RESULTFLAG_SCALEEX1_ONE);
		res.flag = NNSG3dJntAnmResultFlag(flag);

	}

	// Rotazione del corpo congelata a quella del momento della registrazione,
	// traslazione tale che il bacino del modello coincida con la particella del bacino.
	for (u32 i = 0; i < 3; i++)
		for (u32 j = 0; j < 3; j++)
			mtx->m[i][j] = ref.renderMtx.m[i][j];

	mtx->m[3][0] = r.p[N_SklRoot].x - ref.W0x[N_SklRoot][0];
	mtx->m[3][1] = r.p[N_SklRoot].y - ref.W0x[N_SklRoot][1];

}

// ============================================================================
//  Main state
// ============================================================================

void inflictDamage(Player* self);

void finish(Player* self) {

	PlayerRagdoll& r = g_rag[playerIndex(self)];

	if (r.simulating) {
		const ModelRef& ref = r.ref[modelIndex(self->model)].valid ? r.ref[modelIndex(self->model)] : r.ref[modelIndex(self->model) ^ 1];
		self->position.x = r.p[N_SklRoot].x;
		self->position.y = r.p[N_SklRoot].y - ref.pelvisOffset;
	}

	self->velocity.x = 0;
	self->velocity.y = 0;
	self->velH = 0;

	self->switchMainState(&Player::idleState);

}

void onEnter(Player* self) {

	PlayerRagdoll& r = g_rag[playerIndex(self)];
	r.player = self;

	if (r.resume && r.physicsValid) {
		r.resume = false;
		r.active = true;
		installBuffers(r);
		return;
	}

	r.resume = false;
	r.active = true;
	r.simulating = false;
	r.physicsValid = false;
	r.frames = 0;
	r.waitFrames = 0;
	r.settleFrames = 0;
	r.damageCooldown = 0;
	r.thudCooldown = THUD_SFX_COOLDOWN;	// il suono d'inizio è già partito
	r.floorMemory = 0;
	r.bounceCount = 0;
	r.bounceCooldown = 0;
	r.awaitingLanding = (r.reason == Reason::MidAirFall);
	for (u32 i = 0; i < 2; i++) {
		r.ref[i].valid = false;
		r.ref[i].captured = false;
	}

	installBuffers(r);

	self->velocity.x = 0;
	self->velocity.y = 0;
	self->velH = 0;

}

void onExit(Player* self) {

	PlayerRagdoll& r = g_rag[playerIndex(self)];
	removeBuffers(r);
	r.active = false;
	g_trk[playerIndex(self)].cooldown = RETRIGGER_COOLDOWN;

}

void onStep(Player* self) {

	PlayerRagdoll& r = g_rag[playerIndex(self)];

	if (!r.active) {
		finish(self);
		return;
	}

	r.frames++;
	updateRefs(r);

	const u32 mi = modelIndex(self->model);

	if (!r.simulating) {

		const ModelRef* base = r.ref[mi].valid ? &r.ref[mi] : (r.ref[mi ^ 1].valid ? &r.ref[mi ^ 1] : nullptr);

		if (!base) {
			self->velocity.x = 0;
			self->velocity.y = 0;
			self->velH = 0;
			if (++r.waitFrames > RECORD_TIMEOUT)
				finish(self);
			return;
		}

		initParticles(r, *base);
		r.simulating = true;
		r.physicsValid = true;

	}

	const ModelRef& ref = r.ref[mi].valid ? r.ref[mi] : r.ref[mi ^ 1];

	simulate(r, ref);

	if (r.thudCooldown)
		r.thudCooldown--;
	if (r.damageCooldown)
		r.damageCooldown--;
	if (r.bounceCooldown)
		r.bounceCooldown--;

	bool hurt = false;

	// Rimbalzo del corpo intero (deciso prima della botta, così non viene schiacciato a terra)
	const bool bounce = ENABLE_BODY_BOUNCE && r.bounceCount < BODY_BOUNCE_MAX_COUNT && !r.bounceCooldown &&
		r.torsoFloorImpact >= FX(BODY_BOUNCE_MIN_SPEED);

	// Botta all'atterraggio dopo una caduta in ragdoll
	bool landedNow = false;
	if (r.awaitingLanding && r.anyFloorContact && r.floorImpact >= FX(LANDING_MIN_IMPACT)) {

		r.awaitingLanding = false;
		landedNow = true;
		r.thudCooldown = THUD_SFX_COOLDOWN;

		playSFX(self, SFX_LANDING);

		if (LANDING_SHAKE)
			ViewShaker::start(LANDING_SHAKE_TYPE, self->viewID, self->playerID);

		// busto e testa si schiacciano a terra (se non rimbalza)
		if (!bounce)
			for (u32 i = 1; i < ParticleCount; i++)
				if (isTorsoParticle(i) || isUpperBody(i))
					addVelocity(r.p[i], 0.0f, -LANDING_SQUASH_SPEED);

		const fx32 fallen = f2fx(r.fallApexY) - r.p[N_SklRoot].y;
		if (ENABLE_FALL && fallen >= FX(FALL_DAMAGE_HEIGHT * 16.0f))
			hurt = true;

	}

	if (bounce) {
		bodyBounce(r);
		r.bounceCount++;
		r.bounceCooldown = BODY_BOUNCE_COOLDOWN;
	}

	// Tonfi
	if (!landedNow && r.maxImpact >= FX(THUD_SFX_SPEED) && !r.thudCooldown) {
		r.thudCooldown = THUD_SFX_COOLDOWN;
		playSFX(self, r.maxImpact >= FX(THUD_SFX_SPEED * 2.0f) ? SFX_THUD_BIG : SFX_THUD_SMALL);
	}

	// Danni da impatto
	if (r.anyFloorContact)
		r.floorMemory = SLIDE_CONTACT_MEMORY;
	else if (r.floorMemory)
		r.floorMemory--;

	if (ENABLE_FALL && !landedNow && r.floorImpact >= g_damageImpact)
		hurt = true;

	if (ENABLE_SLIDE_CRASH && r.frames > DAMAGE_GRACE_FRAMES && r.floorMemory && r.torsoWallImpact >= FX(SLIDE_CRASH_SPEED))
		hurt = true;

	// Il giocatore segue il bacino (telecamera, collisioni con i nemici, caduta nei burroni)
	self->position.x = r.p[N_SklRoot].x;
	self->position.y = r.p[N_SklRoot].y - ref.pelvisOffset;
	self->velocity.x = 0;
	self->velocity.y = 0;
	self->velH = 0;

	if (hurt && !r.damageCooldown) {
		r.damageCooldown = DAMAGE_COOLDOWN;
		inflictDamage(self);
		if (self->mainState != ragdollStateFn())
			return;
	}

	// Fine del ragdoll
	if (averageSpeed(r) < FX(SETTLE_SPEED) && r.anyFloorContact)
		r.settleFrames++;
	else
		r.settleFrames = 0;

	if ((r.frames >= MIN_FRAMES && r.settleFrames >= SETTLE_FRAMES) || r.frames >= MAX_FRAMES)
		finish(self);

}

bool ragdollState(Player* self, void* arg) {

	(void)arg;

	if (self->mainStateStep == Func::Init) {
		onEnter(self);
		self->mainStateStep = Func::Step(0);
		return true;
	}

	if (self->mainStateStep == Func::Exit) {
		onExit(self);
		return true;
	}

	onStep(self);
	return true;

}

void inflictDamage(Player* self) {

	if (self->physicsFlag.starman || self->damageCooldown)
		return;

	g_selfDamage = true;
	self->dealDamage(*self, 0, 0, PlayerDamageType::Hit);	// perde il power-up, o la vita se piccolo
	g_selfDamage = false;

	// Il danno può aver cambiato main state: se è ancora vivo riprende il ragdoll dov'era
	if (!self->defeatedFlag && inDefaultTransition(self) && self->mainState != ragdollStateFn()) {
		PlayerRagdoll& r = g_rag[playerIndex(self)];
		r.resume = true;
		self->switchMainState(ragdollStateFn());
	}

}

// ============================================================================
//  Rilevamento degli eventi
// ============================================================================

void onPlayerPreUpdate(Player* self) {

	ensureInit();

	const u32 pid = playerIndex(self);
	PlayerRagdoll& r = g_rag[pid];
	PlayerTracker& t = g_trk[pid];

	if (r.player != self)
		resetPlayer(pid, self);

	// Sicurezza: il gioco ha tolto il ragdoll (morte, transizioni)
	if (r.active && (self->mainState != ragdollStateFn() || self->defeatedFlag || !inDefaultTransition(self))) {
		removeBuffers(r);
		r.active = false;
		t.cooldown = RETRIGGER_COOLDOWN;
	}

	if (t.attackerTimer)
		t.attackerTimer--;

	const float y = fx2f(self->position.y);
	const float vx = horizontalSpeed(self);
	const float vy = fx2f(self->velocity.y);
	const bool grounded = self->collisionFlag.ground;

	// 5. Knockback da nemico
	if (t.pendingKnock) {

		t.pendingKnock = false;

		if (ENABLE_KNOCKBACK && !self->defeatedFlag) {
			if (r.active && r.simulating) {
				for (u32 i = 1; i < ParticleCount; i++) {
					float factor = isLimbEnd(i) ? KNOCK_LIMB_FACTOR : 1.0f;
					addVelocity(r.p[i], t.knockDir * KNOCK_SPEED_X * factor, KNOCK_SPEED_Y * factor);
				}
			} else if (!r.active) {
				Ragdoll::start(self, Reason::Knockback, 0.0f, t.knockDir);
			}
		}

	}

	if (r.active) {
		t.apexY = y;
		t.lastVelX = 0.0f;
		t.skidding = false;
		t.wasGrounded = true;
		return;
	}

	if (t.cooldown)
		t.cooldown--;

	bool trackable = self->isControllable() && canEnter(self) &&
		!self->actionFlag.wallSlide &&
		!(FALL_IGNORE_GROUNDPOUND && self->actionFlag.groundpounding);

	if (!trackable) {
		t.apexY = y;
		t.skidding = false;
		t.wasGrounded = grounded;
		t.lastVelX = vx;
		return;
	}

	const bool allow = t.cooldown == 0;

	// 1. Caduta da altezza elevata
	if (!grounded) {

		if (vy > 0.0f || y > t.apexY)
			t.apexY = y;

		if (allow && ENABLE_FALL && ENABLE_MIDAIR_FALL && vy < 0.0f) {
			float h = t.apexY - y;
			if (h >= FALL_MIDAIR_HEIGHT * 16.0f) {
				if (Ragdoll::start(self, Reason::MidAirFall, sqrtf(2.0f * GRAVITY * h)))
					return;
			}
		}

	} else {

		if (!t.wasGrounded && allow && ENABLE_FALL) {
			float h = maxf(t.apexY - y, 0.0f);
			float v = sqrtf(2.0f * GRAVITY * h);
			if (v >= fallSpeedForHeight(FALL_RAGDOLL_HEIGHT)) {
				if (Ragdoll::start(self, Reason::FallImpact, v))
					return;
			}
		}

		t.apexY = y;

	}

	const float runMax = dashMaxSpeed(self);

	// 3. Scontro contro un muro ad alta velocità
	if (allow && ENABLE_WALL_BONK) {

		const float bonk = runMax * BONK_SPEED_RATIO;
		bool hitRight = self->collisionFlag.wallRight && t.lastVelX >= bonk && vx < t.lastVelX * 0.5f;
		bool hitLeft = self->collisionFlag.wallLeft && t.lastVelX <= -bonk && vx > t.lastVelX * 0.5f;

		if (hitRight || hitLeft) {
			if (Ragdoll::start(self, Reason::WallBonk, 0.0f, hitRight ? -1 : 1))
				return;
		}

	}

	// 4. Derapata e caduta
	if (allow && ENABLE_SKID_FALL && grounded && (vx > 0.1f || vx < -0.1f)) {

		const s8 move = vx > 0.0f ? 1 : -1;
		const bool opposite = move > 0 ? (self->getLeftKeyHeld() != 0) : (self->getRightKeyHeld() != 0);

		if (opposite) {
			if (!t.skidding) {
				float last = t.lastVelX > 0.0f ? t.lastVelX : -t.lastVelX;
				if (last >= runMax * SKID_SPEED_RATIO) {
					t.skidding = true;
					t.skidFrames = 0;
					t.skidDir = move;
				}
			} else if (move == t.skidDir) {
				if (++t.skidFrames >= SKID_FALL_FRAMES) {
					t.skidding = false;
					if (Ragdoll::start(self, Reason::SkidFall, 0.0f, move))
						return;
				}
			} else {
				t.skidding = false;
			}
		} else {
			t.skidding = false;
		}

	} else {
		t.skidding = false;
	}

	t.lastVelX = vx;
	t.wasGrounded = grounded;

}

void onModelPreRender(PlayerModel* pm, MtxFx43* mtx, Vec3* scale) {

	ensureInit();

	for (u32 pid = 0; pid < 2; pid++) {

		PlayerRagdoll& r = g_rag[pid];
		if (!r.active || !r.player || &r.player->model != pm)
			continue;

		const u32 mi = modelIndex(*pm);
		ModelRef& ref = r.ref[mi];
		Model* body = bodyModel(*pm, mi);
		if (!body)
			return;

		if (!ref.valid) {
			// Questo frame NNS registra la posa: memorizza la matrice usata dal gioco
			if (body->renderObj.flag & NNS_G3D_RENDEROBJ_FLAG_RECORD) {
				ref.renderMtx = *mtx;
				ref.scaleX = fx2f(scale->x);
				ref.captured = true;
			}
			return;
		}

		if (r.simulating)
			applyPose(r, ref, mtx);

		return;

	}

}

} // namespace

// ============================================================================
//  API pubblica
// ============================================================================

bool Ragdoll::start(Player* player, Reason reason, float impactSpeed, s32 dir) {

	if (!player)
		return false;

	ensureInit();

	const u32 pid = playerIndex(player);
	PlayerRagdoll& r = g_rag[pid];

	if (r.player != player)
		resetPlayer(pid, player);

	if (r.active || !canEnter(player))
		return false;

	r.reason = reason;
	r.impactSpeed = impactSpeed;
	r.facing = player->direction == 0 ? 1 : -1;
	r.dir = dir ? (dir > 0 ? 1 : -1) : -r.facing;
	r.baseVX = horizontalSpeed(player);
	r.baseVY = fx2f(player->velocity.y);
	r.resume = false;

	// impactSpeed = sqrt(2 g h)  ->  h = v^2 / 2g : ricostruisce il punto più alto della caduta
	r.fallApexY = fx2f(player->position.y) + impactSpeed * impactSpeed / (2.0f * GRAVITY);

	if (player->subActionFlag.carrying)
		player->tryReleaseHeldActor();

	switch (reason) {
	case Reason::FallImpact:
		playSFX(player, SFX_FALL_IMPACT);
		break;
	case Reason::MidAirFall:
		playSFX(player, SFX_FALL_START);
		playVoice(player, SFX_FALL_VOICE_MARIO, SFX_FALL_VOICE_LUIGI);
		break;
	case Reason::WallBonk:
		playSFX(player, SFX_WALL_BONK);
		break;
	case Reason::SkidFall:
		playSFX(player, SFX_SKID);
		playVoice(player, SFX_SKID_VOICE_MARIO, SFX_SKID_VOICE_LUIGI);
		break;
	case Reason::Knockback:
		playSFX(player, SFX_KNOCKBACK);
		break;
	}

	player->switchMainState(ragdollStateFn());
	return player->mainState == ragdollStateFn();

}

bool Ragdoll::isActive(const Player* player) {
	if (!player || g_initMagic != InitMagic)
		return false;
	const PlayerRagdoll& r = g_rag[playerIndex(player)];
	return r.player == player && r.active;
}

// ============================================================================
//  Hook
// ============================================================================

// Player::onUpdate (inizio)
ncp_hook(0x020FD1D4, 10)
static void Ragdoll_playerPreUpdate(Player* self) {
	onPlayerPreUpdate(self);
}

// Player::damage(StageActor& actor, fx32 velX, fx32 velY, PlayerDamageType type) (inizio)
ncp_hook(0x02104A74, 10)
static void Ragdoll_playerDamage(Player* self, StageActor* attacker) {

	ensureInit();

	PlayerTracker& t = g_trk[playerIndex(self)];
	if (attacker && attacker != self) {
		t.attackerX = fx2f(attacker->position.x);
		t.attackerTimer = 5;
	}

}

// Player::losePowerup (inizio)
ncp_hook(0x02104DC8, 10)
static void Ragdoll_playerLosePowerup(Player* self) {

	ensureInit();

	if (g_selfDamage)
		return;

	PlayerTracker& t = g_trk[playerIndex(self)];
	const float x = fx2f(self->position.x);

	s8 dir;
	if (t.attackerTimer && t.attackerX != x)
		dir = x > t.attackerX ? 1 : -1;
	else
		dir = self->direction == 0 ? -1 : 1;	// all'indietro rispetto a dove guarda

	t.pendingKnock = true;
	t.knockDir = dir;

}

// PlayerModel::render(MtxFx43& bodyModelMatrix, Vec3& scale, ...) (inizio)
ncp_hook(0x0212D154, 11)
static void Ragdoll_modelPreRender(PlayerModel* self, MtxFx43* mtx, Vec3* scale) {
	onModelPreRender(self, mtx, scale);
}
