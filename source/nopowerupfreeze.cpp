#include <nsmb.hpp>

/*
	Niente freeze quando si prende (o si perde) un power-up.

	Come funziona nel gioco originale:
		il bit 0x10 della variabile globale 0x02085ABC vale 1 in giocatore singolo
		e 0 in multigiocatore (Mario vs Luigi). Tutto il codice del cambio di
		power-up controlla quel bit:
			- PlayerBase::freezeStage() ferma il livello solo se il bit è attivo;
			- updatePowerupGain / updatePowerupState ritornano 1 (= "Mario resta
			  fermo") solo se il bit è attivo.
		Per questo in multigiocatore i power-up non bloccano niente.
		(Stessa idea usata da nsmb-coop: lì il bit viene azzerato per tutto il
		 livello quando ci sono più giocatori.)

	Questa patch azzera il bit solo durante l'aggiornamento del power-up
	chiamato da Player::onUpdate, e lo rimette subito dopo. Così il cambio di
	power-up segue il percorso del multigiocatore, mentre tubi, porte, morte,
	traguardo e il rimpicciolimento del Mega Fungo nelle transizioni restano
	come nell'originale.

	Inoltre durante il cambio di power-up il gioco spegne le particelle
	(Particle::Handler::disable): qui viene saltato, altrimenti fumo,
	scintille ecc. resterebbero congelati mentre il livello continua.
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
