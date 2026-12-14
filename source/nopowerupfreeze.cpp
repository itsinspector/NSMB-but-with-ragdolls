#include <nsmb.hpp>

/*
	No freeze when getting (or losing) a power-up.

	How it works in the original game:
		bit 0x10 of the global variable 0x02085ABC is 1 in single player
		and 0 in multiplayer (Mario vs Luigi). All of the power-up change code
		checks that bit:
			- PlayerBase::freezeStage() only stops the level if the bit is set;
			- updatePowerupGain / updatePowerupState return 1 (= "Mario stays
			  still") only if the bit is set.
		That's why power-ups don't freeze anything in multiplayer.
		(Same idea used by nsmb-coop: there the bit is cleared for the whole
		 level when there is more than one player.)

	This patch clears the bit only during the power-up update
	called by Player::onUpdate, and sets it back right after. This way the
	power-up change follows the multiplayer path, while pipes, doors, death,
	the goal and the Mega Mushroom shrinking during transitions stay
	like the original.

	Also, during a power-up change the game disables particles
	(Particle::Handler::disable): that is skipped here, otherwise smoke,
	sparkles etc. would stay frozen while the level keeps going.
*/

namespace NoPowerupFreeze {

static u32& stageFreezeFlags = *rcast<u32*>(0x02085ABC);
constexpr u32 FreezeEnabledBit = 0x10;

static bool inPowerupUpdate = false;

// Player::onUpdate -> "bl Player::updatePowerupState"
ncp_call(0x020FD308, 10)
static bool updatePowerupStateNoFreeze(Player* self)
{
	const u32 saved = stageFreezeFlags & FreezeEnabledBit;
	stageFreezeFlags &= ~FreezeEnabledBit;
	inPowerupUpdate = true;

	bool ret = self->updatePowerupState();

	inPowerupUpdate = false;
	stageFreezeFlags |= saved;
	return ret;
}

// Player::disableParticles (0x021207D8) -> "bl Particle::Handler::disable"
ncp_call(0x021207F0, 10)
static void disableParticlesNoFreeze()
{
	if (!inPowerupUpdate)
		Particle::Handler::disable();
}

} // namespace NoPowerupFreeze
