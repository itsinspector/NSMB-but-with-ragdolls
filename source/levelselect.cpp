#include <nsmb.hpp>

/*
	Menù di selezione livello.

	Premi START + SELECT (durante un livello o sulla mappa) per aprirlo:
		1. scegli il mondo (SU/GIÙ, A per confermare, B per chiudere)
		2. scegli il livello (SU/GIÙ, A per entrare, B per tornare ai mondi)

	Il menù è disegnato sullo schermo inferiore (BG0 del motore 2D secondario) con un
	font 5x7 incorporato. Mentre è aperto l'intero gioco è in pausa (gli oggetti non
	vengono aggiornati); chiudendolo con B tutto torna com'era: VRAM, palette e
	registri dello schermo inferiore vengono salvati e ripristinati.

	HOOK (NCPatcher, arm9):
		ncp_call(0x02004ED0)  App::gameLoop -> Input::update                    legge i tasti e gestisce il menù
		ncp_call(0x02004EE8)  App::gameLoop -> ProcessManager::updateProcessLists  saltato mentre il menù è aperto
*/

namespace {

// ============================================================================
//  Configurazione
// ============================================================================

constexpr u16 OpenKeys = Keys::Start | Keys::Select;

constexpr u16 rgb(u32 r, u32 g, u32 b) {
	return u16(r | (g << 5) | (b << 10));	// componenti 0..31
}

constexpr u16 ColorBackdrop	= rgb(2, 4, 12);	// sfondo
constexpr u16 ColorTitle	= rgb(8, 31, 31);	// titoli
constexpr u16 ColorSelected	= rgb(31, 31, 0);	// voce selezionata
constexpr u16 ColorText		= rgb(31, 31, 31);	// testo normale
constexpr u16 ColorHint		= rgb(18, 18, 22);	// istruzioni

constexpr u8 PalTitle		= 12;
constexpr u8 PalHint		= 13;
constexpr u8 PalSelected	= 14;
constexpr u8 PalText		= 15;
constexpr u8 FirstPal		= 12;
constexpr u8 PalCount		= 4;

// Area della VRAM BG secondaria usata dal menù (dentro i primi 32 KB, validi con qualsiasi banco)
constexpr u32 CharBase		= 1;	// 0x06204000
constexpr u32 ScreenBase	= 15;	// 0x06207800

// ============================================================================
//  Font 5x7 (bit 4 = colonna sinistra)
// ============================================================================

struct Glyph {
	char c;
	u8 rows[7];
};

constexpr Glyph glyphs[] = {
	{ ' ', { 0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b00000 } },	// tile 0 = vuoto
	{ 'A', { 0b01110, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001 } },
	{ 'B', { 0b11110, 0b10001, 0b10001, 0b11110, 0b10001, 0b10001, 0b11110 } },
	{ 'C', { 0b01110, 0b10001, 0b10000, 0b10000, 0b10000, 0b10001, 0b01110 } },
	{ 'D', { 0b11110, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b11110 } },
	{ 'E', { 0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b11111 } },
	{ 'F', { 0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b10000 } },
	{ 'G', { 0b01110, 0b10001, 0b10000, 0b10111, 0b10001, 0b10001, 0b01111 } },
	{ 'H', { 0b10001, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001 } },
	{ 'I', { 0b01110, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110 } },
	{ 'J', { 0b00111, 0b00010, 0b00010, 0b00010, 0b00010, 0b10010, 0b01100 } },
	{ 'K', { 0b10001, 0b10010, 0b10100, 0b11000, 0b10100, 0b10010, 0b10001 } },
	{ 'L', { 0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b11111 } },
	{ 'M', { 0b10001, 0b11011, 0b10101, 0b10101, 0b10001, 0b10001, 0b10001 } },
	{ 'N', { 0b10001, 0b10001, 0b11001, 0b10101, 0b10011, 0b10001, 0b10001 } },
	{ 'O', { 0b01110, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110 } },
	{ 'P', { 0b11110, 0b10001, 0b10001, 0b11110, 0b10000, 0b10000, 0b10000 } },
	{ 'Q', { 0b01110, 0b10001, 0b10001, 0b10001, 0b10101, 0b10010, 0b01101 } },
	{ 'R', { 0b11110, 0b10001, 0b10001, 0b11110, 0b10100, 0b10010, 0b10001 } },
	{ 'S', { 0b01111, 0b10000, 0b10000, 0b01110, 0b00001, 0b00001, 0b11110 } },
	{ 'T', { 0b11111, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100 } },
	{ 'U', { 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110 } },
	{ 'V', { 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01010, 0b00100 } },
	{ 'W', { 0b10001, 0b10001, 0b10001, 0b10101, 0b10101, 0b10101, 0b01010 } },
	{ 'X', { 0b10001, 0b10001, 0b01010, 0b00100, 0b01010, 0b10001, 0b10001 } },
	{ 'Y', { 0b10001, 0b10001, 0b01010, 0b00100, 0b00100, 0b00100, 0b00100 } },
	{ 'Z', { 0b11111, 0b00001, 0b00010, 0b00100, 0b01000, 0b10000, 0b11111 } },
	{ '0', { 0b01110, 0b10001, 0b10011, 0b10101, 0b11001, 0b10001, 0b01110 } },
	{ '1', { 0b00100, 0b01100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110 } },
	{ '2', { 0b01110, 0b10001, 0b00001, 0b00010, 0b00100, 0b01000, 0b11111 } },
	{ '3', { 0b11111, 0b00010, 0b00100, 0b00010, 0b00001, 0b10001, 0b01110 } },
	{ '4', { 0b00010, 0b00110, 0b01010, 0b10010, 0b11111, 0b00010, 0b00010 } },
	{ '5', { 0b11111, 0b10000, 0b11110, 0b00001, 0b00001, 0b10001, 0b01110 } },
	{ '6', { 0b00110, 0b01000, 0b10000, 0b11110, 0b10001, 0b10001, 0b01110 } },
	{ '7', { 0b11111, 0b00001, 0b00010, 0b00100, 0b01000, 0b01000, 0b01000 } },
	{ '8', { 0b01110, 0b10001, 0b10001, 0b01110, 0b10001, 0b10001, 0b01110 } },
	{ '9', { 0b01110, 0b10001, 0b10001, 0b01111, 0b00001, 0b00010, 0b01100 } },
	{ '-', { 0b00000, 0b00000, 0b00000, 0b11111, 0b00000, 0b00000, 0b00000 } },
	{ '>', { 0b01000, 0b00100, 0b00010, 0b00001, 0b00010, 0b00100, 0b01000 } },
	{ ':', { 0b00000, 0b01100, 0b01100, 0b00000, 0b01100, 0b01100, 0b00000 } },
	{ '/', { 0b00001, 0b00001, 0b00010, 0b00100, 0b01000, 0b10000, 0b10000 } },
	{ '.', { 0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b01100, 0b01100 } },
	{ '+', { 0b00000, 0b00100, 0b00100, 0b11111, 0b00100, 0b00100, 0b00000 } },
};
constexpr u32 GlyphCount = sizeof(glyphs) / sizeof(glyphs[0]);

u16 glyphTile(char c) {
	if (c >= 'a' && c <= 'z')
		c = char(c - 'a' + 'A');
	for (u32 i = 0; i < GlyphCount; i++)
		if (glyphs[i].c == c)
			return u16(i);
	return 0;
}

// ============================================================================
//  Livelli
// ============================================================================

struct NodeInfo {
	u8 node;			// StageNodes::*
	const char* name;	// nullptr = numero del livello
};

// Ordine in cui compaiono nel menù
constexpr NodeInfo nodeList[] = {
	{ 1, nullptr }, { 2, nullptr }, { 3, nullptr }, { 4, nullptr },
	{ 5, nullptr }, { 6, nullptr }, { 7, nullptr }, { 8, nullptr },
	{ StageNodes::A,           "A" },
	{ StageNodes::B,           "B" },
	{ StageNodes::C,           "C" },
	{ StageNodes::GhostHouse,  "CASA STREGATA" },
	{ StageNodes::Tower,       "TORRE" },
	{ StageNodes::Tower2,      "TORRE 2" },
	{ StageNodes::Castle,      "CASTELLO" },
	{ StageNodes::FinalCastle, "CASTELLO FINALE" },
	{ StageNodes::Cannon,      "CANNONE" },
};
constexpr u32 NodeListCount = sizeof(nodeList) / sizeof(nodeList[0]);

constexpr u32 WorldCount = 8;
constexpr u32 MaxLevels = NodeListCount;

// ============================================================================
//  Hardware schermo inferiore
// ============================================================================

NTR_INLINE volatile u32& regDispcnt()	{ return *reinterpret_cast<volatile u32*>(0x04001000); }
NTR_INLINE volatile u16& regBg0cnt()	{ return *reinterpret_cast<volatile u16*>(0x04001008); }
NTR_INLINE volatile u16& regBg0hofs()	{ return *reinterpret_cast<volatile u16*>(0x04001010); }
NTR_INLINE volatile u16& regBg0vofs()	{ return *reinterpret_cast<volatile u16*>(0x04001012); }
NTR_INLINE volatile u16& regBldcnt()	{ return *reinterpret_cast<volatile u16*>(0x04001050); }
NTR_INLINE volatile u16& regBright()	{ return *reinterpret_cast<volatile u16*>(0x0400106C); }

NTR_INLINE volatile u16* tileVram()		{ return reinterpret_cast<volatile u16*>(0x06200000 + CharBase * 0x4000); }
NTR_INLINE volatile u16* mapVram()		{ return reinterpret_cast<volatile u16*>(0x06200000 + ScreenBase * 0x800); }
NTR_INLINE volatile u16* bgPalette()	{ return reinterpret_cast<volatile u16*>(0x05000400); }

constexpr u32 TileWords = GlyphCount * 16;		// u16 per i tile del font
constexpr u32 MapWords = 32 * 32;

struct SavedScreen {
	u32 dispcnt;
	u16 bg0cnt;
	u16 bldcnt;
	u16 bright;
	u16 backdrop;
	u16 palettes[PalCount * 16];
	u16 tiles[TileWords];
	u16 map[MapWords];
};

// ============================================================================
//  Stato
// ============================================================================

enum class Page : u8 {
	Worlds,
	Levels
};

struct Menu {
	bool open;
	bool blockUpdate;		// salta l'aggiornamento del gioco in questo frame
	bool dirty;
	Page page;
	s32 world;
	s32 cursor;
	u32 levelCount;
	u8 levelStage[MaxLevels];
	u8 levelNode[MaxLevels];
};

constexpr u32 InitMagic = 0x4C564C31;	// "LVL1"
u32 g_initMagic;
Menu g_menu;
SavedScreen g_saved;

void ensureInit() {
	if (g_initMagic == InitMagic)
		return;
	g_initMagic = InitMagic;
	g_menu.open = false;
	g_menu.blockUpdate = false;
	g_menu.dirty = false;
	g_menu.page = Page::Worlds;
	g_menu.world = 0;
	g_menu.cursor = 0;
	g_menu.levelCount = 0;
}

// ============================================================================
//  Disegno
// ============================================================================

void saveScreen() {

	g_saved.dispcnt = regDispcnt();
	g_saved.bg0cnt = regBg0cnt();
	g_saved.bldcnt = regBldcnt();
	g_saved.bright = regBright();
	g_saved.backdrop = bgPalette()[0];

	for (u32 i = 0; i < PalCount * 16; i++)
		g_saved.palettes[i] = bgPalette()[FirstPal * 16 + i];

	for (u32 i = 0; i < TileWords; i++)
		g_saved.tiles[i] = tileVram()[i];

	for (u32 i = 0; i < MapWords; i++)
		g_saved.map[i] = mapVram()[i];

}

void restoreScreen() {

	for (u32 i = 0; i < MapWords; i++)
		mapVram()[i] = g_saved.map[i];

	for (u32 i = 0; i < TileWords; i++)
		tileVram()[i] = g_saved.tiles[i];

	for (u32 i = 0; i < PalCount * 16; i++)
		bgPalette()[FirstPal * 16 + i] = g_saved.palettes[i];

	bgPalette()[0] = g_saved.backdrop;

	regBg0hofs() = 0;
	regBg0vofs() = 0;
	regBg0cnt() = g_saved.bg0cnt;
	regBldcnt() = g_saved.bldcnt;
	regBright() = g_saved.bright;
	regDispcnt() = g_saved.dispcnt;

}

void uploadFont() {

	volatile u16* vram = tileVram();

	for (u32 g = 0; g < GlyphCount; g++) {
		for (u32 y = 0; y < 8; y++) {

			u32 row = 0;
			if (y < 7) {
				u8 bits = glyphs[g].rows[y];
				for (u32 x = 0; x < 5; x++)
					if (bits & (0x10 >> x))
						row |= 1u << ((x + 1) * 4);	// colonne 1..5, colore 1
			}

			vram[g * 16 + y * 2 + 0] = u16(row & 0xFFFF);
			vram[g * 16 + y * 2 + 1] = u16(row >> 16);

		}
	}

}

void setupPalettes() {

	volatile u16* pal = bgPalette();
	pal[0] = ColorBackdrop;

	const u16 colors[PalCount] = { ColorTitle, ColorHint, ColorSelected, ColorText };
	for (u32 p = 0; p < PalCount; p++) {
		for (u32 i = 0; i < 16; i++)
			pal[(FirstPal + p) * 16 + i] = 0;
		pal[(FirstPal + p) * 16 + 1] = colors[p];
	}

}

void applyRegisters() {

	// BG0: priorità 0, 16 colori, 256x256
	regBg0cnt() = u16((CharBase << 2) | (ScreenBase << 8));
	regBg0hofs() = 0;
	regBg0vofs() = 0;
	regBldcnt() = 0;
	regBright() = 0;

	u32 disp = g_saved.dispcnt;
	disp &= ~u32(0x7);			// modo BG 0
	disp &= ~u32(0x1F00);		// solo BG0, niente OBJ
	disp &= ~u32(0xE000);		// niente finestre
	disp &= ~u32(0x30000);
	disp |= 0x10000;			// visualizzazione normale
	disp |= 0x0100;				// BG0 attivo
	regDispcnt() = disp;

}

void clearMap() {
	volatile u16* map = mapVram();
	for (u32 i = 0; i < MapWords; i++)
		map[i] = 0;
}

void drawText(u32 x, u32 y, const char* text, u8 palette) {
	volatile u16* map = mapVram();
	for (; *text && x < 32; text++, x++)
		map[y * 32 + x] = u16(glyphTile(*text) | (u16(palette) << 12));
}

// Piccolo costruttore di stringhe
struct Text {

	char buf[33];
	u32 len = 0;

	Text() { buf[0] = 0; }

	Text& add(const char* s) {
		while (*s && len < 32)
			buf[len++] = *s++;
		buf[len] = 0;
		return *this;
	}

	Text& add(u32 n) {
		char tmp[11];
		u32 i = 0;
		do {
			tmp[i++] = char('0' + n % 10);
			n /= 10;
		} while (n && i < 10);
		while (i && len < 32)
			buf[len++] = tmp[--i];
		buf[len] = 0;
		return *this;
	}

};

void buildLevelList(u32 world) {

	g_menu.levelCount = 0;

	for (u32 i = 0; i < NodeListCount; i++) {

		s32 stage = Game::getStage(u8(world), nodeList[i].node);
		if (stage < 0)
			continue;

		bool duplicate = false;
		for (u32 j = 0; j < g_menu.levelCount; j++)
			if (g_menu.levelStage[j] == u8(stage))
				duplicate = true;
		if (duplicate)
			continue;

		g_menu.levelStage[g_menu.levelCount] = u8(stage);
		g_menu.levelNode[g_menu.levelCount] = u8(i);
		g_menu.levelCount++;

	}

}

void redraw() {

	clearMap();

	if (g_menu.page == Page::Worlds) {

		drawText(2, 1, "SELEZIONA IL MONDO", PalTitle);

		for (u32 w = 0; w < WorldCount; w++) {
			bool sel = s32(w) == g_menu.cursor;
			Text t;
			t.add("MONDO ").add(w + 1);
			if (sel)
				drawText(3, 4 + w * 2, ">", PalSelected);
			drawText(5, 4 + w * 2, t.buf, sel ? PalSelected : PalText);
		}

		drawText(2, 21, "A: CONFERMA   B: ESCI", PalHint);
		drawText(2, 22, "SU/GIU: SCEGLI", PalHint);

	} else {

		Text title;
		title.add("MONDO ").add(u32(g_menu.world + 1)).add(": SCEGLI IL LIVELLO");
		drawText(1, 1, title.buf, PalTitle);

		for (u32 i = 0; i < g_menu.levelCount; i++) {

			const NodeInfo& info = nodeList[g_menu.levelNode[i]];
			bool sel = s32(i) == g_menu.cursor;

			Text t;
			t.add(u32(g_menu.world + 1)).add("-");
			if (info.name)
				t.add(info.name);
			else
				t.add(u32(info.node));

			if (sel)
				drawText(2, 3 + i, ">", PalSelected);
			drawText(4, 3 + i, t.buf, sel ? PalSelected : PalText);

		}

		drawText(1, 21, "A: ENTRA   B: INDIETRO", PalHint);
		drawText(1, 22, "SU/GIU: SCEGLI", PalHint);

	}

	g_menu.dirty = false;

}

// ============================================================================
//  Logica
// ============================================================================

bool sceneAllowed() {

	if (Game::vsMode)
		return false;

	const u16 id = Scene::currentSceneID;
	return id == u16(SceneID::Stage) || id == u16(SceneID::Worldmap) || id == u16(SceneID::World);

}

void clearPlayerInput() {
	for (u32 p = 0; p < 2; p++) {
		Input::playerKeysPressed[p] = 0;
		Input::playerKeysRepeated[p] = 0;
		for (u32 i = 0; i < 4; i++)
			Input::playerKeysPressedStack[p][i] = 0;
	}
}

void openMenu() {

	saveScreen();
	uploadFont();
	setupPalettes();
	applyRegisters();

	g_menu.open = true;
	g_menu.page = Page::Worlds;
	g_menu.cursor = Game::stageGroup < WorldCount ? s32(Game::stageGroup) : 0;
	g_menu.dirty = true;

	SND::playSFX(SeqArc::SAR_VS_COMMON_PLAYER_BASE::SE_PLY_HIT_BLOCK);

}

void closeMenu() {
	restoreScreen();
	g_menu.open = false;
}

void enterLevel(u8 world, u8 stage) {

	Player* player = nullptr;
	if (Scene::currentSceneID == u16(SceneID::Stage))
		player = Game::getPlayer(0);

	u8 character = Game::luigiMode ? 1 : 0;
	u8 powerup = u8(PowerupState::Super);

	if (player) {
		character = player->characterID;
		PowerupState p = player->currentPowerup;
		if (p != PowerupState::Mega && s8(p) >= 0 && s8(p) <= s8(PowerupState::Hammer))
			powerup = u8(p);
	}

	Game::loadLevel(
		SceneID::StageIntro,	// scena
		0,						// vs mode
		world, stage, 0,		// mondo, livello, area
		0, 1,					// player ID, player mask
		character, character,	// personaggio 1, personaggio 2
		powerup,				// power-up
		-1,						// entrata (default)
		1,						// flag
		1,						// <inutilizzato>
		-1,						// modalità controlli
		1,						// <inutilizzato>
		0,						// challenge mode
		-1						// seed RNG
	);

}

void wrapCursor(s32 count) {
	if (count <= 0) {
		g_menu.cursor = 0;
		return;
	}
	if (g_menu.cursor < 0)
		g_menu.cursor = count - 1;
	else if (g_menu.cursor >= count)
		g_menu.cursor = 0;
}

void updateMenu(u16 pressed, u16 repeated) {

	const u16 nav = u16(pressed | repeated);

	if (g_menu.page == Page::Worlds) {

		if (nav & Keys::Up)   { g_menu.cursor--; g_menu.dirty = true; }
		if (nav & Keys::Down) { g_menu.cursor++; g_menu.dirty = true; }
		wrapCursor(WorldCount);

		if (pressed & Keys::B) {
			closeMenu();
			return;
		}

		if (pressed & Keys::A) {
			g_menu.world = g_menu.cursor;
			buildLevelList(u32(g_menu.world));
			g_menu.page = Page::Levels;
			g_menu.cursor = 0;
			g_menu.dirty = true;
		}

	} else {

		const s32 count = s32(g_menu.levelCount);

		if (nav & Keys::Up)   { g_menu.cursor--; g_menu.dirty = true; }
		if (nav & Keys::Down) { g_menu.cursor++; g_menu.dirty = true; }
		wrapCursor(count);

		if (pressed & Keys::B) {
			g_menu.page = Page::Worlds;
			g_menu.cursor = g_menu.world;
			g_menu.dirty = true;
			return;
		}

		if ((pressed & Keys::A) && count > 0) {
			u8 world = u8(g_menu.world);
			u8 stage = g_menu.levelStage[g_menu.cursor];
			closeMenu();
			enterLevel(world, stage);
			return;
		}

	}

}

void onInputUpdated() {

	ensureInit();

	g_menu.blockUpdate = false;

	const u16 held = Input::getHeldKeys();
	const u16 pressed = Input::getPressedKeys();
	const u16 repeated = Input::getRepeatedKeys();

	if (!g_menu.open) {

		if (!sceneAllowed())
			return;

		if ((held & OpenKeys) == OpenKeys && (pressed & OpenKeys)) {
			openMenu();
			g_menu.blockUpdate = true;	// il gioco non vede START (niente menù di pausa)
			clearPlayerInput();
			redraw();
		}

		return;

	}

	// Il gioco ha cambiato scena da solo mentre il menù era aperto: chiudi
	if (!sceneAllowed()) {
		closeMenu();
		return;
	}

	g_menu.blockUpdate = true;	// anche nel frame in cui si chiude, così A/B non arrivano al gioco
	clearPlayerInput();

	updateMenu(pressed, repeated);

	if (g_menu.open) {
		applyRegisters();
		if (g_menu.dirty)
			redraw();
	}

}

} // namespace

// App::gameLoop: BL Input::update
ncp_call(0x02004ED0)
static void LevelSelect_inputUpdate() {
	Input::update();
	onInputUpdated();
}

// App::gameLoop: BL ProcessManager::updateProcessLists
ncp_call(0x02004EE8)
static void LevelSelect_updateProcesses() {
	if (g_initMagic == InitMagic && g_menu.blockUpdate)
		return;
	ProcessManager::updateProcessLists();
}
