#include <nsmb.hpp>

/*
	Level select menu.

	Press START + SELECT (during a level or on the world map) to open it:
		1. pick the world (UP/DOWN, A to confirm, B to close)
		2. pick the level (UP/DOWN, A to enter, B to go back to the worlds)

	The menu is drawn on the bottom screen (BG0 of the secondary 2D engine) with a
	built-in 5x7 font. While it is open the whole game is paused (objects are not
	updated); closing it with B puts everything back as it was: the bottom screen's
	VRAM, palettes and registers are saved and restored.

	HOOKS (NCPatcher, arm9):
		ncp_call(0x02004ED0)  App::gameLoop -> Input::update                    reads the keys and runs the menu
		ncp_call(0x02004EE8)  App::gameLoop -> ProcessManager::updateProcessLists  skipped while the menu is open
*/

namespace {

// ============================================================================
//  Configuration
// ============================================================================

constexpr u16 OpenKeys = Keys::Start | Keys::Select;

constexpr u16 rgb(u32 r, u32 g, u32 b) {
	return u16(r | (g << 5) | (b << 10));	// components 0..31
}

constexpr u16 ColorBackdrop	= rgb(2, 4, 12);	// background
constexpr u16 ColorTitle	= rgb(8, 31, 31);	// titles
constexpr u16 ColorSelected	= rgb(31, 31, 0);	// selected entry
constexpr u16 ColorText		= rgb(31, 31, 31);	// normal text
constexpr u16 ColorHint		= rgb(18, 18, 22);	// instructions

constexpr u8 PalTitle		= 12;
constexpr u8 PalHint		= 13;
constexpr u8 PalSelected	= 14;
constexpr u8 PalText		= 15;
constexpr u8 FirstPal		= 12;
constexpr u8 PalCount		= 4;

// Secondary BG VRAM area used by the menu (inside the first 32 KB, valid with any bank)
constexpr u32 CharBase		= 1;	// 0x06204000
constexpr u32 ScreenBase	= 15;	// 0x06207800

// ============================================================================
//  5x7 font (bit 4 = left column)
// ============================================================================

struct Glyph {
	char c;
	u8 rows[7];
};

constexpr Glyph glyphs[] = {
	{ ' ', { 0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b00000 } },	// tile 0 = empty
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
//  Levels
// ============================================================================

struct NodeInfo {
	u8 node;			// StageNodes::*
	const char* name;	// nullptr = level number
};

// Order in which they appear in the menu
constexpr NodeInfo nodeList[] = {
	{ 1, nullptr }, { 2, nullptr }, { 3, nullptr }, { 4, nullptr },
	{ 5, nullptr }, { 6, nullptr }, { 7, nullptr }, { 8, nullptr },
	{ StageNodes::A,           "A" },
	{ StageNodes::B,           "B" },
	{ StageNodes::C,           "C" },
	{ StageNodes::GhostHouse,  "GHOST HOUSE" },
	{ StageNodes::Tower,       "TOWER" },
	{ StageNodes::Tower2,      "TOWER 2" },
	{ StageNodes::Castle,      "CASTLE" },
	{ StageNodes::FinalCastle, "FINAL CASTLE" },
	{ StageNodes::Cannon,      "CANNON" },
};
constexpr u32 NodeListCount = sizeof(nodeList) / sizeof(nodeList[0]);

constexpr u32 WorldCount = 8;
constexpr u32 MaxLevels = NodeListCount;

// ============================================================================
//  Bottom screen hardware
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

constexpr u32 TileWords = GlyphCount * 16;		// u16s for the font tiles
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
//  State
// ============================================================================

enum class Page : u8 {
	Worlds,
	Levels
};

struct Menu {
	bool open;
	bool blockUpdate;		// skips the game update this frame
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
//  Drawing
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
						row |= 1u << ((x + 1) * 4);	// columns 1..5, color 1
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

	// BG0: priority 0, 16 colors, 256x256
	regBg0cnt() = u16((CharBase << 2) | (ScreenBase << 8));
	regBg0hofs() = 0;
	regBg0vofs() = 0;
	regBldcnt() = 0;
	regBright() = 0;

	u32 disp = g_saved.dispcnt;
	disp &= ~u32(0x7);			// BG mode 0
	disp &= ~u32(0x1F00);		// BG0 only, no OBJ
	disp &= ~u32(0xE000);		// no windows
	disp &= ~u32(0x30000);
	disp |= 0x10000;			// normal display
	disp |= 0x0100;				// BG0 enabled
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

// Tiny string builder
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

		drawText(2, 1, "SELECT A WORLD", PalTitle);

		for (u32 w = 0; w < WorldCount; w++) {
			bool sel = s32(w) == g_menu.cursor;
			Text t;
			t.add("WORLD ").add(w + 1);
			if (sel)
				drawText(3, 4 + w * 2, ">", PalSelected);
			drawText(5, 4 + w * 2, t.buf, sel ? PalSelected : PalText);
		}

		drawText(2, 21, "A: CONFIRM   B: EXIT", PalHint);
		drawText(2, 22, "UP/DOWN: CHOOSE", PalHint);

	} else {

		Text title;
		title.add("WORLD ").add(u32(g_menu.world + 1)).add(": SELECT A LEVEL");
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

		drawText(1, 21, "A: ENTER   B: BACK", PalHint);
		drawText(1, 22, "UP/DOWN: CHOOSE", PalHint);

	}

	g_menu.dirty = false;

}

// ============================================================================
//  Logic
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
		SceneID::StageIntro,	// scene
		0,						// vs mode
		world, stage, 0,		// world, level, area
		0, 1,					// player ID, player mask
		character, character,	// character 1, character 2
		powerup,				// power-up
		-1,						// entrance (default)
		1,						// flag
		1,						// <unused>
		-1,						// control mode
		1,						// <unused>
		0,						// challenge mode
		-1						// RNG seed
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
			g_menu.blockUpdate = true;	// the game doesn't see START (no pause menu)
			clearPlayerInput();
			redraw();
		}

		return;

	}

	// The game changed scene on its own while the menu was open: close it
	if (!sceneAllowed()) {
		closeMenu();
		return;
	}

	g_menu.blockUpdate = true;	// also on the frame it closes, so A/B don't reach the game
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
