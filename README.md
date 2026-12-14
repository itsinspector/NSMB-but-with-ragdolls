# NSMB but with ragdolls

Mod di **New Super Mario Bros. (DS) (US)** che aggiunge un ragdoll fisico articolato a Mario e Luigi: cadute, botte contro i muri, derapate e colpi dei nemici li fanno crollare come pupazzi.

Il codice è scritto in C++ e viene inserito nel gioco con [NCPatcher](https://github.com/TheGameratorT/NCPatcher), partendo dal template [NSMB-Code-Template](https://github.com/MammaMiaTeam/NSMB-Code-Template).

> Questo repository **non contiene la ROM** né file del Nitro SDK. Ti serve una tua copia legale del gioco (versione US).

---

## Funzionalità

### Ragdoll fisico (`source/ragdoll/`)
- Scheletro a particelle con integrazione Verlet, vincoli di distanza e limiti angolari per ginocchia, gomiti, collo e bacino.
- Collisione di ogni parte del corpo con i tile del livello: blocchi pieni, semisolidi, pendenze e pendenze sul soffitto.
- Il modello 3D segue la fisica: l'animazione NSBCA viene sostituita osso per osso.
- Rimbalzo delle singole parti e del corpo intero, con rotazione.
- Su terreno piano il corpo si ferma, sulle pendenze scivola e rotola.
- Tutta la fisica per frame è in virgola fissa (fx32): il DS non ha unità per i float.

**Cosa fa partire il ragdoll**

| Evento | Descrizione |
|---|---|
| Caduta da altezza elevata | Dopo ~7 tile di caduta libera il ragdoll parte in aria; all'atterraggio c'è una "botta" con suono e scossa. Oltre ~13 tile si perde il power-up. |
| Scivolata su pendenza | Sbattere forte contro un muro mentre si scivola fa danno. |
| Wall bonk | Correndo quasi alla velocità massima contro un muro si viene sbalzati all'indietro. |
| Derapata | Una derapata troppo lunga ad alta velocità fa cadere di schiena. |
| Knockback | Quando un nemico ti fa perdere il power-up vieni lanciato all'indietro. |

Ogni evento si può attivare o disattivare, e tutti i valori (gravità, elasticità, attrito, rigidità, limiti angolari, suoni…) si regolano in [`source/ragdoll/ragdoll.hpp`](source/ragdoll/ragdoll.hpp).

### Menù selezione livello (`source/levelselect.cpp`)
Premi **START + SELECT** durante un livello o sulla mappa:
1. scegli il mondo con **SU/GIÙ**, conferma con **A** (**B** chiude);
2. scegli il livello con **SU/GIÙ**, entra con **A** (**B** torna ai mondi).

Il menù compare sullo schermo inferiore e mette in pausa il gioco.

### Power-up senza freeze (`source/nopowerupfreeze.cpp`)
Prendendo o perdendo un power-up il livello non si blocca più: nemici, oggetti e particelle continuano a muoversi, come nel multiplayer. La soluzione si ispira a [nsmb-coop](https://github.com/ShaneDoyle/nsmb-coop).

### Avvio rapido (`source/instantboot.cpp`)
Utility del template per i test: salta le schermate iniziali ed entra subito nel livello 1-1. Elimina il file per avere l'avvio normale.

---

## Struttura del progetto

```
NSMB-but-with-ragdolls/
├── source/                  codice della mod (compilato da NCPatcher)
│   ├── ragdoll/
│   │   ├── ragdoll.cpp      simulazione, collisioni, posa del modello, hook
│   │   └── ragdoll.hpp      tutte le impostazioni del ragdoll
│   ├── levelselect.cpp
│   ├── nopowerupfreeze.cpp
│   └── instantboot.cpp
├── assets/
│   ├── textures/            texture e modelli (ncg, ncl, nsbmd, nmt)
│   ├── screens/             immagini degli schermi (enpg) e template GIMP
│   ├── sound/               sound_data.sdat
│   └── icons/
├── tools/
│   ├── convert_sdk.py       converte gli header del Nitro SDK per GCC
│   └── run_convert_sdk.bat
├── arm9.json                configurazione NCPatcher per l'ARM9
├── ncpatcher.json           configurazione generale di NCPatcher
└── buildrules.txt           regole per nds-build (solo modalità standalone)
```

Cartelle e file che **non** sono nel repository (vedi `.gitignore`):
- `include/`, `symbols7.x`, `symbols9.x`: Nitro SDK, Nitro System e NSMB-Code-Reference;
- `backup/`, `build/`, `__tmp/`: generati da NCPatcher;
- la ROM (`*.nds`) e i salvataggi.

---

## Compilazione

### Requisiti
- [NSMBe fork di MammaMiaTeam](https://github.com/MammaMiaTeam/NSMB-Editor/releases) (consigliato) oppure [nds-extract e nds-build](https://github.com/MammaMiaTeam/Fireflower/releases)
- [NCPatcher](https://github.com/TheGameratorT/NCPatcher/releases) nel `Path`
- [ARM GNU Toolchain](https://developer.arm.com/downloads/-/arm-gnu-toolchain-downloads) (`arm-none-eabi`) nel `Path`
- [NSMB-Code-Reference](https://github.com/MammaMiaTeam/NSMB-Code-Reference)
- [Python 3](https://www.python.org/downloads/)
- Nitro SDK 3.0 + Nitro System (librerie Nintendo, non distribuibili)

### Preparazione (una volta sola)
1. Clona il repository in un percorso **senza spazi**.
2. Copia la cartella `include` del Nitro SDK 3.0 e del Nitro System nella radice del progetto.
3. Avvia `tools/run_convert_sdk.bat` (oppure `py -3 tools/convert_sdk.py` dalla radice).
4. Dall'NSMB-Code-Reference copia `symbols7.x`, `symbols9.x` e la cartella `include` nella radice.
5. Metti nella radice una ROM **pulita** di NSMB DS (US), ad esempio `NSMB-but-with-ragdolls.nds`.

### Con NSMBe + NCPatcher (consigliato)
1. Apri la ROM con NSMBe e vai in `Tools/Options`.
2. Imposta `Code patching method` su `NCPatcher`.
3. Premi `Compile and insert`.

Se cambi molti file, `Clean build` cancella la cartella `build`. La cartella `backup` contiene i binari originali della ROM: non cancellarla finché usi la stessa ROM.

### NCPatcher standalone
1. Estrai la ROM con nds-extract nella cartella indicata da `filesystem` in `ncpatcher.json`.
2. Lancia `ncpatcher` nella radice del progetto.
3. Ricostruisci la ROM con nds-build usando `buildrules.txt` (sostituisci `FILESYSTEM_PATH`).

---

## Crediti
- [NSMB-Code-Template](https://github.com/MammaMiaTeam/NSMB-Code-Template) e [NSMB-Code-Reference](https://github.com/MammaMiaTeam/NSMB-Code-Reference): MammaMiaTeam
- [NCPatcher](https://github.com/TheGameratorT/NCPatcher) e `instantboot.cpp`: TheGameratorT
- Idea per il power-up senza freeze: [nsmb-coop](https://github.com/ShaneDoyle/nsmb-coop)

New Super Mario Bros. è un marchio di Nintendo. Progetto amatoriale senza scopo di lucro, non affiliato a Nintendo.
