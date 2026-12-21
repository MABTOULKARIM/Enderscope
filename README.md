# EnderScope

Microscope automatisé construit sur une imprimante 3D Ender 3, piloté par un Raspberry Pi.

## Fichiers

| Fichier | Rôle |
|---|---|
| `IHM.py` | Interface tactile (écran 7", 800x480) : pilotage des axes X/Y/Z/E, aperçu caméra, photos, lancement des scans |
| `scan_puits_timelapse1.py` | Scan automatique de plaques de 6, 24 ou 96 puits, avec autofocus et time-lapse |

`IHM.py` lance les scans par leur nom de fichier. Il attend, dans le même dossier :

- `scan_puits_timelapse.py` (présent ici sous le nom `scan_puits_timelapse1.py`)
- `scan_lame_stitching.py` (pas encore dans ce dépôt)

## Matériel

- Raspberry Pi avec une caméra compatible Picamera2
- Imprimante Ender 3 reliée en USB (port par défaut : `/dev/ttyUSB0`, 115200 bauds)
- Écran tactile 7"

## Dépendances

Python 3 avec `pygame`, `pyserial`, `picamera2`, `opencv-python` et `numpy`.

## Utilisation

Interface tactile (le port est facultatif) :

```bash
python3 IHM.py /dev/ttyUSB0
```

Scan seul :

```bash
python3 scan_puits_timelapse1.py --puits 24 --cycles 2 --intervalle 15 --port /dev/ttyUSB0
```

`--intervalle` est en minutes. Les images sont enregistrées dans `~/BCHIR_MABTOUL/EnderScope_images`.
