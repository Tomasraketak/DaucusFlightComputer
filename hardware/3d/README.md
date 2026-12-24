# 3D modely desek

| Archiv | Obsah |
|---|---|
| `Daucus_Main_step.zip` | Kompletní sestava letového počítače (export z EasyEDA + doplněné `U28` a `U30`) |
| `Daucus_Experiment_step.zip` | Kompletní sestava experimentální desky (export z EasyEDA + doplněné `U1`, `U2`, `U3`) |
| `moduly_step.zip` | Samostatné doplněné moduly: XIAO RP2350, Voltino TriSense Pro, ADS1220 |

Jednotky mm, plocha desky v rovině XY, horní strana desky `z = 1,6`. Barvy odpovídají výrobě: Main černá, Experiment zelená maska.

## Odkud jsou rozměry doplněných modelů

- **XIAO RP2350** — obrys, pady a USB-C z footprintu v projektu, výšky a rozmístění součástek podle fotek výrobce. Připájený naplocho.
- **Voltino TriSense Pro** — obrys, díry, poloha a půdorys součástek z footprintu, vzhled podle fotek z voltinolabs.cz. Výšky pouzder jsou typické pro daný typ.
- **ADS1220 modul** — obrys a piny z footprintu, pořadí pinů z netlistu. Rozmístění pasivních součástek a fialová barva jsou **odhad**, protože k modulu není v projektu podklad.

TriSense a ADS1220 stojí na 2,54mm lištách (mezera 2,54 mm). Při stavbě krytu si tuto výšku ověřte na osazené desce.

## Opravené polohy

Modely dvoupinových lišt `1S+1` (Main) a `D5`–`D8` (Experiment) jsou v knihovně EasyEDA posunuté o 1,27 mm vedle děr. V sestavách je poloha opravená, pady ani vrtání desky se netýká. U všech THT součástek byla poloha pinů porovnaná s vrtáním v gerberech.
