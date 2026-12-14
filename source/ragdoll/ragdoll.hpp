#pragma once

/*
	Ragdoll fisico articolato per Mario/Luigi (NSMB DS, NCPatcher).

	Simulazione: Verlet integration a sotto-passi + vincoli di distanza e di angolo
	risolti iterativamente, collisione per-particella con i tile del livello
	(pieni, semisolidi, pendenze e pendenze da soffitto).

	Rendering: durante il ragdoll l'animazione NSBCA viene congelata usando il buffer
	"recJntAnm" della NNSG3dRenderObj del corpo (NNS_G3D_RENDEROBJ_FLAG_RECORD):
	il primo frame registra la posa corrente, poi ogni frame sovrascriviamo le
	rotazioni locali dei joint guidati dalla fisica. NNS usa il buffer così com'è
	al posto dell'animazione.

	Unità: le costanti sono in pixel (float) e in frame (60 Hz), 1 tile = 16 px;
	vengono convertite a compile-time in virgola fissa (fx32), la fisica non usa float.
	Asse Y verso l'alto (come le coordinate del gioco).

	Tutte le costanti qui sotto sono modificabili.
*/

#include <nsmb.hpp>

namespace Ragdoll {

// ============================================================================
//  SIMULAZIONE
// ============================================================================

// PRESTAZIONI: il costo per frame è circa SUBSTEPS * ITERATIONS.
// 2 x 4 è il compromesso consigliato; 3 x 6 (vecchio valore) costa più del doppio.
constexpr int   SUBSTEPS                = 2;       // sotto-passi di integrazione per frame (più = più stabile, più lento)
constexpr int   ITERATIONS              = 4;       // iterazioni dei vincoli per sotto-passo
constexpr bool  COLLIDE_EVERY_ITERATION = true;    // collisioni anche dentro le iterazioni (più preciso, più lento)

constexpr float GRAVITY                 = 0.18f;   // px / frame^2 (il gioco usa ~0.1-0.2)
constexpr float MAX_SPEED               = 11.0f;   // px / frame, limite per particella (anti-tunneling)
constexpr float AIR_DRAG                = 0.004f;  // smorzamento per frame in aria (0 = nessuno)

// ============================================================================
//  RIMBALZO
//  Due livelli:
//   - per particella: ogni parte del corpo rimbalza da sola su pavimento/muri;
//   - del corpo intero: quando busto o bacino sbattono forte a terra, tutto il corpo
//     viene rilanciato verso l'alto (senza, i vincoli "mangiano" quasi tutto il rimbalzo
//     delle singole particelle e il corpo resta incollato a terra).
//  Per rimbalzare di più: alza RESTITUTION / BODY_BOUNCE_FACTOR, abbassa i *_MIN_SPEED.
//  Per tornare al vecchio comportamento: RESTITUTION 0.30, BOUNCE_MIN_SPEED 1.2,
//  WALL_RESTITUTION 0.30, ENABLE_BODY_BOUNCE false.
// ============================================================================

constexpr float RESTITUTION             = 0.45f;   // elasticità su pavimento/soffitto (0 = nessun rimbalzo, 1 = perfetto)
constexpr float WALL_RESTITUTION        = 0.55f;   // elasticità contro i muri
constexpr float BOUNCE_MIN_SPEED        = 0.8f;    // sotto questa velocità d'impatto (px/frame) niente rimbalzo

constexpr bool  ENABLE_BODY_BOUNCE      = true;    // rimbalzo del corpo intero
constexpr float BODY_BOUNCE_FACTOR      = 0.45f;   // frazione della velocità d'impatto del busto restituita verso l'alto
constexpr float BODY_BOUNCE_MIN_SPEED   = 2.0f;    // px/frame: impatto minimo del busto per rimbalzare
constexpr float BODY_BOUNCE_MAX_SPEED   = 5.0f;    // px/frame: velocità massima del rimbalzo (5 = ~4 tile di altezza)
constexpr int   BODY_BOUNCE_MAX_COUNT   = 3;       // rimbalzi massimi per ragdoll
constexpr int   BODY_BOUNCE_COOLDOWN    = 8;       // frame minimi tra due rimbalzi
constexpr float BODY_BOUNCE_SPIN        = 0.6f;    // px/frame: rotazione data dal rimbalzo (0 = nessuna)
constexpr bool  FLAT_GROUND_NO_SLIDE    = true;    // su terreno piano le parti a contatto si fermano subito (scivola solo sulle pendenze)
constexpr float FLAT_GROUND_NORMAL_Y    = 0.985f;  // terreno "piano" se la normale è più verticale di così (0.985 = pendenza < ~10°)
constexpr float GROUND_FRICTION         = 0.22f;   // attrito su pavimento piano se FLAT_GROUND_NO_SLIDE = false
constexpr float SLOPE_FRICTION          = 0.06f;   // attrito su pendenza (basso = scivola e rotola giù)
constexpr float WALL_FRICTION           = 0.10f;   // attrito su muri / soffitti
constexpr float STATIC_FRICTION_SPEED   = 0.03f;   // px/sotto-passo: sotto questa velocità tangenziale su terreno piano la particella si ferma

constexpr float BONE_STIFFNESS          = 1.00f;   // ossa (0..1)
constexpr float TORSO_STIFFNESS         = 0.90f;   // controventature di bacino/busto
constexpr float NECK_STIFFNESS          = 0.60f;   // collo
constexpr float NECK_SOFT_STIFFNESS     = 0.25f;   // testa-busto (tiene su la testa senza renderla rigida)
constexpr float ANGLE_STIFFNESS         = 0.50f;   // forza dei limiti angolari (0..1)

// Limiti angolari in gradi, espressi per Mario rivolto a DESTRA (vengono specchiati se guarda a sinistra).
// Angolo = rotazione con segno dal segmento a->b al segmento b->c (positivo = antiorario).
constexpr float KNEE_MIN_DEG            = -150.0f; // il ginocchio si piega all'indietro
constexpr float KNEE_MAX_DEG            =    5.0f;
constexpr float ELBOW_MIN_DEG           =   -5.0f; // il gomito si piega in avanti
constexpr float ELBOW_MAX_DEG           =  150.0f;
constexpr float HIP_MIN_DEG             =  -45.0f; // coscia rispetto al busto (indietro)
constexpr float HIP_MAX_DEG             =  130.0f; //                             (avanti)
constexpr float SPINE_MIN_DEG           =  -40.0f;
constexpr float SPINE_MAX_DEG           =   40.0f;
constexpr float NECK_MIN_DEG            =  -55.0f;
constexpr float NECK_MAX_DEG            =   55.0f;

// Masse relative delle particelle (più pesante = si muove meno nei vincoli)
constexpr float MASS_PELVIS             = 3.0f;
constexpr float MASS_CHEST              = 3.0f;
constexpr float MASS_HEAD               = 2.2f;
constexpr float MASS_NECK               = 1.5f;
constexpr float MASS_HIP_SHOULDER       = 1.5f;
constexpr float MASS_KNEE_ELBOW         = 1.0f;
constexpr float MASS_HAND_FOOT          = 0.7f;

// Raggi di collisione (px) per Mario grande; scalati in automatico per piccolo/mini
constexpr float RADIUS_PELVIS           = 4.0f;
constexpr float RADIUS_CHEST            = 5.0f;
constexpr float RADIUS_HEAD             = 6.5f;
constexpr float RADIUS_NECK             = 3.0f;
constexpr float RADIUS_HIP_SHOULDER     = 3.0f;
constexpr float RADIUS_KNEE_ELBOW       = 2.5f;
constexpr float RADIUS_HAND_FOOT        = 2.5f;
constexpr float REFERENCE_TORSO_PX      = 12.0f;   // lunghezza bacino->collo di Mario grande, usata per scalare i raggi
constexpr float HEAD_CENTER_OFFSET      = 7.0f;    // px dal joint face_1 al centro della testa (Mario grande)

// Scala modello->pixel. 0 = calcolata in automatico dalla matrice di rendering del gioco.
// Se le ossa risultano troppo grandi/piccole rispetto al modello, mettere qui il valore corretto.
constexpr float FORCE_MODEL_SCALE       = 0.0f;

// ============================================================================
//  FINE DEL RAGDOLL / RIALZARSI
// ============================================================================

constexpr int   MIN_FRAMES              = 40;      // durata minima del ragdoll
constexpr int   MAX_FRAMES              = 360;     // durata massima (6 secondi)
constexpr float SETTLE_SPEED            = 0.12f;   // velocità media (px/frame) sotto cui è "fermo"
constexpr int   SETTLE_FRAMES           = 25;      // frame consecutivi da fermo per rialzarsi
constexpr int   RETRIGGER_COOLDOWN      = 45;      // frame dopo il ragdoll prima che possa ripartire
constexpr int   RECORD_TIMEOUT          = 12;      // frame massimi di attesa della registrazione della posa

// ============================================================================
//  1. CADUTA DA ALTEZZA ELEVATA
//  Il gioco limita la velocità di caduta (~4 px/frame), quindi la velocità d'impatto
//  "reale" viene ricavata dall'altezza di caduta: v = sqrt(2 * GRAVITY * h).
// ============================================================================

constexpr bool  ENABLE_FALL             = true;
constexpr bool  ENABLE_MIDAIR_FALL      = true;    // true = il ragdoll parte già in aria appena la caduta è abbastanza lunga
constexpr float FALL_MIDAIR_HEIGHT      = 7.0f;    // tile di caduta libera dopo cui parte il ragdoll in aria
constexpr float FALL_RAGDOLL_HEIGHT     = 7.0f;    // tile: solo se ENABLE_MIDAIR_FALL = false, ragdoll all'atterraggio sopra questa altezza
constexpr float FALL_DAMAGE_HEIGHT      = 13.0f;   // tile di caduta totale (dal punto più alto) -> perde il power-up (o la vita se piccolo)
constexpr bool  FALL_IGNORE_GROUNDPOUND = true;    // lo schianto a terra volontario non conta come caduta
constexpr float FALL_TOPPLE_SPEED       = 1.2f;    // px/frame: spinta in avanti del busto all'impatto (cade di faccia)
constexpr float FALL_FLAIL_SPEED        = 1.5f;    // px/frame: braccia che si agitano durante la caduta in ragdoll

// "Botta" al primo contatto col suolo dopo una caduta in ragdoll
constexpr float LANDING_MIN_IMPACT      = 1.0f;    // px/frame: velocità minima per considerarlo l'atterraggio
constexpr bool  LANDING_SHAKE           = true;    // scuote la telecamera all'atterraggio
constexpr u8    LANDING_SHAKE_TYPE      = 0;       // tipo di scossa di ViewShaker (0 = la più leggera)
constexpr float LANDING_SQUASH_SPEED    = 2.0f;    // px/frame extra verso il basso per busto e testa (si schiaccia a terra)

// ============================================================================
//  2. SCIVOLAMENTO SU PENDENZA E DANNI MULTIPLI
// ============================================================================

constexpr bool  ENABLE_SLIDE_CRASH      = true;
constexpr float SLIDE_CRASH_SPEED       = 4.5f;    // px/frame: impatto del busto contro muro/gradino mentre scivola -> danno
constexpr int   SLIDE_CONTACT_MEMORY    = 12;      // frame dopo l'ultimo contatto col suolo in cui conta come "scivolata"
constexpr int   DAMAGE_COOLDOWN         = 70;      // frame tra due danni inflitti dal ragdoll
constexpr int   DAMAGE_GRACE_FRAMES     = 6;       // i primi frame non contano per i danni da muro

// ============================================================================
//  3. SCONTRO CONTRO MURI AD ALTA VELOCITÀ (WALL BONK)
// ============================================================================

constexpr bool  ENABLE_WALL_BONK        = true;
constexpr float BONK_SPEED_RATIO        = 0.85f;   // frazione della velocità massima di corsa necessaria
constexpr float BONK_BOUNCE_X           = 2.4f;    // px/frame: rimbalzo all'indietro
constexpr float BONK_BOUNCE_Y           = 2.2f;    // px/frame: rimbalzo verso l'alto
constexpr float BONK_WHIP_SPEED         = 2.8f;    // px/frame extra all'indietro per busto/testa/braccia (frustata)
constexpr float BONK_FEET_SPEED         = 1.5f;    // px/frame: i piedi proseguono verso il muro

// ============================================================================
//  4. DERAPATA E CADUTA (SKID FALL)
// ============================================================================

constexpr bool  ENABLE_SKID_FALL        = true;
constexpr float SKID_SPEED_RATIO        = 0.90f;   // la derapata deve iniziare a questa frazione della velocità massima
constexpr int   SKID_FALL_FRAMES        = 9;       // frame tenendo premuto il tasto opposto prima di cadere
constexpr float SKID_FEET_KICK          = 1.8f;    // px/frame: i piedi scivolano avanti
constexpr float SKID_UPPER_BACK         = 1.6f;    // px/frame: il busto va indietro (cade di schiena)

// ============================================================================
//  5. KNOCKBACK DA NEMICO (quando perde il power-up)
// ============================================================================

constexpr bool  ENABLE_KNOCKBACK        = true;
constexpr float KNOCK_SPEED_X           = 3.6f;    // px/frame: spinta all'indietro su bacino/busto
constexpr float KNOCK_SPEED_Y           = 3.4f;    // px/frame: spinta verso l'alto
constexpr float KNOCK_LIMB_FACTOR       = 0.35f;   // gli arti ricevono solo questa frazione (restano indietro)

// ============================================================================
//  SUONI
//  ID dei suoni (SeqArc::...). -1 = nessun suono.
//  Per usare audio custom: aggiungi/sostituisci il suono in assets/sound/sound_data.sdat e metti qui il suo ID.
//  Le voci hanno una versione Mario e una Luigi.
// ============================================================================

constexpr s32   SFX_NONE                = -1;

constexpr s32   SFX_FALL_START          = SFX_NONE;                                                 // parte il ragdoll in aria
constexpr s32   SFX_FALL_VOICE_MARIO    = SeqArc::SAR_MARIO_BASE::SE_VOC_MA_WOOO;                   // urlo durante la caduta
constexpr s32   SFX_FALL_VOICE_LUIGI    = SeqArc::SAR_LUIGI_BASE::SE_VOC_LU_WOOO;
constexpr s32   SFX_LANDING             = SeqArc::SAR_VS_COMMON_PLAYER_BASE::SE_PLY_HIP_ATTACK;     // botta all'atterraggio
constexpr s32   SFX_FALL_IMPACT         = SeqArc::SAR_VS_COMMON_PLAYER_BASE::SE_PLY_HIP_ATTACK;     // ragdoll all'atterraggio (senza caduta in aria)
constexpr s32   SFX_WALL_BONK           = SeqArc::SAR_VS_COMMON_PLAYER_BASE::SE_PLY_CLASH;
constexpr s32   SFX_SKID                = SeqArc::SAR_VS_COMMON_PLAYER_BASE::SE_PLY_SLIP;
constexpr s32   SFX_SKID_VOICE_MARIO    = SeqArc::SAR_MARIO_BASE::SE_VOC_MA_OTOTO;                  // "uoh uoh" mentre perde l'equilibrio
constexpr s32   SFX_SKID_VOICE_LUIGI    = SeqArc::SAR_LUIGI_BASE::SE_VOC_LU_OTOTO;
constexpr s32   SFX_KNOCKBACK           = SFX_NONE;                                                 // il gioco ha già il suono del danno
constexpr s32   SFX_THUD_BIG            = SeqArc::SAR_VS_COMMON_PLAYER_BASE::SE_PLY_HIP_ATTACK;     // tonfo forte durante il ragdoll
constexpr s32   SFX_THUD_SMALL          = SeqArc::SAR_VS_COMMON_PLAYER_BASE::SE_PLY_FOOTNOTE_N;     // tonfo leggero

constexpr float THUD_SFX_SPEED          = 3.0f;    // impatto del busto (px/frame) che produce un tonfo
constexpr int   THUD_SFX_COOLDOWN       = 10;


enum class Reason : u8 {
	FallImpact,		// atterraggio dopo una caduta alta
	MidAirFall,		// caduta lunghissima, ragdoll già in aria
	WallBonk,		// schianto contro un muro correndo
	SkidFall,		// derapata troppo lunga
	Knockback,		// colpito da un nemico
};

// Avvia il ragdoll (ritorna false se il giocatore non può entrarci adesso).
// impactSpeed: per FallImpact/MidAirFall è la velocità di caduta virtuale (px/frame).
// dir: direzione orizzontale della spinta (+1 destra, -1 sinistra), 0 = automatica.
bool start(Player* player, Reason reason, float impactSpeed = 0.0f, s32 dir = 0);

bool isActive(const Player* player);

} // namespace Ragdoll
