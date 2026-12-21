# EnderScope

Microscope automatisé construit sur une imprimante 3D Ender 3, piloté par un Raspberry Pi avec une interface tactile.

Projet de MABTOUL Karim et BCHIR Mohamed Yassine, Master 2 EEA, Université de Haute-Alsace (IRIMAS / ENSISA).

## Fichiers

| Fichier | Rôle |
|---|---|
| `IHM.py` | Interface tactile (écran 7", 800x480) : pilotage, scans, galerie |
| `scan_puits.py` | Scan de plaques de 6, 24 ou 96 puits (autofocus et time-lapse) |
| `scan_lame_stitching.py` | Scan d'une lame et assemblage des images en mosaïque |
| `installer_icone.sh` | Crée l'icône EnderScope sur le bureau du Raspberry Pi |
| `icone.png` | Image de l'icône |
| `MANUEL_DUTILISATION_ENDERSCOPE_2026-12-12.pdf` | Manuel d'utilisation complet |

Les fichiers `.py`, `installer_icone.sh` et `icone.png` doivent rester dans le même dossier.

## Matériel

- Raspberry Pi 4 et sa caméra
- Imprimante Ender 3 reliée en USB (`/dev/ttyUSB0`, 115200 bauds)
- Écran tactile 7"

## Installation

```bash
sudo apt update
sudo apt install python3-pygame python3-serial python3-opencv python3-numpy python3-picamera2
sudo usermod -aG dialout $USER
```

Redémarrer le Raspberry Pi, puis, depuis le dossier du projet :

```bash
bash installer_icone.sh
```

## Utilisation

Double-cliquer sur l'icône EnderScope, ou lancer :

```bash
python3 IHM.py
```

**Attention :** pendant le Home G28, la caméra descend jusqu'en bas. Retirer d'abord la lame ou la plaque.

Un scan peut aussi se lancer seul :

```bash
python3 scan_puits.py --puits 24 --cycles 2 --intervalle 15
python3 scan_lame_stitching.py --images 5
```

Les images sont enregistrées dans le sous-dossier `EnderScope_images`. Les détails sont dans le manuel PDF.
