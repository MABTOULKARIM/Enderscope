# EnderScope

**Une imprimante 3D Ender 3 transformée en microscope automatisé, piloté par un Raspberry Pi et une interface tactile.**

La machine se place au-dessus de chaque échantillon, fait la mise au point toute seule, prend les photos et peut les assembler en une seule grande image.

<p align="center">
  <img src="images/machine_en_scan.gif" alt="La machine en train de scanner un circuit imprimé" width="300">
</p>

`Python` · `OpenCV` · `G-code` · `Raspberry Pi` · `Picamera2` · `Pygame` · `Liaison série`

## Ce que fait la machine

- **Autofocus par vision :** la caméra descend en filmant et garde l'image la plus nette.
- **Scan de plaques de 6, 24 ou 96 puits :** un ou plusieurs passages, pour suivre des échantillons dans le temps.
- **Scan de surface et mosaïque :** les photos prises côte à côte sont assemblées automatiquement.
- **Interface tactile :** pilotage des axes, lancement des scans, galerie et arrêt d'urgence.

## Résultats

### Un circuit imprimé reconstitué à partir de plusieurs photos

![Mosaïque d'un circuit imprimé](images/mosaique_carte_pcb.jpg)

### Quatre puits d'une plaque de 96, avec mise au point automatique

![Images de quatre puits](images/puits_autofocus.jpg)

### Détail d'une carte ESP32

![Soudures d'une carte ESP32](images/detail_esp32.jpg)

## La machine en action

| Scan d'une carte ESP32 | Scan de puits, puis résultat dans la galerie |
|:---:|:---:|
| <img src="images/video_carte_esp32.gif" alt="Scan d'une carte ESP32" width="250"> | <img src="images/video_plaque_96_puits.gif" alt="Scan de puits d'une plaque de 96" width="250"> |

Extraits accélérés. Vidéos plus longues à télécharger (accélérées 4 fois) : [circuit imprimé](https://github.com/MABTOULKARIM/Enderscope/raw/main/videos/scan_carte_pcb_x4.mp4) · [carte ESP32](https://github.com/MABTOULKARIM/Enderscope/raw/main/videos/scan_carte_esp32_x4.mp4) · [plaque de 96 puits](https://github.com/MABTOULKARIM/Enderscope/raw/main/videos/scan_plaque_96_puits_x4.mp4)

## Interface tactile

| Pilotage | Scan |
|---|---|
| ![Onglet Pilotage](images/interface_pilotage.png) | ![Onglet Scan](images/interface_scan.png) |

## Le code

| Fichier | Rôle |
|---|---|
| [`IHM.py`](IHM.py) | Interface tactile et pilotage de la machine |
| [`scan_puits.py`](scan_puits.py) | Scan des plaques à puits et autofocus |
| [`scan_lame_stitching.py`](scan_lame_stitching.py) | Scan de surface et assemblage de la mosaïque |
| [`installer_icone.sh`](installer_icone.sh) | Icône de lancement sur le bureau du Raspberry Pi |

L'installation et l'utilisation sont expliquées dans le [manuel (PDF)](MANUEL_DUTILISATION_ENDERSCOPE_2026-12-12.pdf).

## Auteurs

Karim MABTOUL et Mohamed Yassine BCHIR, Master 2 EEA, Université de Haute-Alsace (IRIMAS / ENSISA).
