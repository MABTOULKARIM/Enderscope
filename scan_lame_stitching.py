#!/usr/bin/env python3
"""
scan_lame_stitching.py - Scan et stitching 2D d'une lame (EnderScope : Ender 3 + Picamera2).

Changements par rapport à l'ancienne version (v6) :
- Série : on n'accepte que les lignes qui commencent par "ok", on tient compte de "busy",
  et un timeout ARRÊTE le scan (plus de décalage silencieux des "ok").
- Autofocus comme le scan puits : descente Z continue en filmant, on garde le Z le plus net
  (1re descente rapide 25 -> 19 mm, 2e descente lente sur ±0,5 mm pour la précision).
  Fait UNE fois au centre de la zone, puis Z fixe pour toutes les tuiles (lame plate).
  Option --points-focus 4 : 4 points + plan, si le plateau est incliné.
- Caméra : un seul passage en mode photo 1920x1440, taille vérifiée à chaque tuile,
  exposition et balance des blancs verrouillées dans ce mode, temps de stabilisation
  et image jetée avant chaque photo.
- Calibration mm -> pixels mesurée au début du scan (deux petits déplacements de 1 mm) :
  le sens des axes et une éventuelle rotation de la caméra sont pris en compte.
- Raccords par corrélation de phase sur toute la zone de recouvrement + vérification NCC.
- Recadrage réduit (92 %) pour garder le recouvrement.
- Mode hors ligne : --assembler-seulement DOSSIER relance le stitching sans matériel.
- Vitesse : JPEG, vignette et raccords sont faits en arrière-plan pendant que la tête
  avance (la tuile suivante n'attend plus l'écriture sur la carte SD).
- STOP.flag : arrêt simple, le mouvement en cours se termine et la position reste connue (pas de G28).
- URGENCE.flag et SIGTERM : arrêt immédiat (M410), position perdue : Home G28 conseillé.
"""
import argparse
import collections
import csv
import glob
import json
import os
import re
import shutil
import signal
import subprocess
import time
from datetime import datetime
from concurrent.futures import ThreadPoolExecutor
import queue
import threading
from functools import lru_cache

os.environ.setdefault("LIBCAMERA_LOG_LEVELS", "*:ERROR")
import cv2
import numpy as np

# picamera2 et serial sont importés seulement quand on pilote le matériel,
# pour que --assembler-seulement fonctionne aussi sur un PC.

# ================================================================= ARGUMENTS
parser = argparse.ArgumentParser(description="Scan et stitching de lame EnderScope")
parser.add_argument("--images", type=int, default=5, help="1 à 4 = nombre de coupes de souris ; 5 = lame entière")
parser.add_argument("--premiere-souris", type=int, choices=(1, 2, 3, 4, 5), default=1,
                    help="Première souris scannée (1 = à gauche). Ex. --premiere-souris 2 --images 2 : souris 2 et 3")
parser.add_argument("--dossier", type=str, default=None, help="Dossier racine des images")
parser.add_argument("--port", type=str, default="/dev/ttyUSB0", help="Port série Ender 3")
parser.add_argument("--skip-home", action="store_true", help="Ignore G28 et restaure X, Y, Z via G92")
parser.add_argument("--x", type=float, default=0.0, help="Position X courante (avec --skip-home)")
parser.add_argument("--y", type=float, default=0.0, help="Position Y courante (avec --skip-home)")
parser.add_argument("--z", type=float, default=30.0, help="Position Z courante (avec --skip-home)")
parser.add_argument("--points-focus", type=int, choices=(1, 4), default=1,
                    help="1 = un autofocus au centre puis Z fixe (défaut) ; 4 = plan de focus sur 4 points")
parser.add_argument("--sens-x", type=int, choices=(-1, 1), default=1,
                    help="Secours si la calibration échoue : +1 si X+ décale la tuile vers la droite")
parser.add_argument("--sens-y", type=int, choices=(-1, 1), default=-1,
                    help="Secours si la calibration échoue : -1 si Y+ fait apparaître la tuile au-dessus")
parser.add_argument("--reduction", type=float, default=0.35, help="Échelle de la mosaïque (0.35 = 35 %%)")
parser.add_argument("--assembler-seulement", type=str, default=None, metavar="DOSSIER",
                    help="Refaire uniquement le stitching d'un dossier de scan existant (sans matériel)")
args = parser.parse_args()

DOSSIER_SCRIPTS = os.path.dirname(os.path.abspath(__file__))
DOSSIER_IMAGES = args.dossier or os.path.join(DOSSIER_SCRIPTS, "EnderScope_images")
STOP_FLAG = os.path.join(DOSSIER_SCRIPTS, "STOP.flag")          # Stop simple : position conservée
URGENCE_FLAG = os.path.join(DOSSIER_SCRIPTS, "URGENCE.flag")    # Arrêt d'urgence : position perdue
ETAT_SCAN_FILE = os.path.join(DOSSIER_SCRIPTS, "ETAT_SCAN.json")
FICHIER_CALIB_GLOBAL = os.path.join(DOSSIER_SCRIPTS, "calibration_enderscope.json")

# Repère et pas calibrés sur le FOV mesuré (6.5 mm x 4.8 mm)
X0 = 114.0
Y0 = 151.5
PAS_X = 3.5
PAS_Y = 2.5
FOV_X_MM = 6.5
FOV_Y_MM = 4.8
NB_LIGNES_Y = 10
COLONNES_PAR_COUPES = {1: 3, 2: 6, 3: 9, 4: 12, 5: 16}   # écart mesuré entre coupes ≈ 10,4 mm = 3 colonnes

Z_MIN, Z_MAX = 19.0, 25.0
Z_SECURITE = 30.0
VITESSE_XY = 3000
VITESSE_RAPIDE = 6000      # trajet X/Y vers le premier point, à Z de sécurité (mm/min)
VITESSE_Z = 300

# Autofocus "comme le scan puits" : descente Z continue en filmant, on garde le Z le plus net.
AF_VITESSE_RAPIDE = 2.0      # mm/s : 1er balayage Z_MAX -> Z_MIN
AF_VITESSE_LENTE = 0.5       # mm/s : 2e balayage court autour du meilleur Z (précision)
AF_DEMI_PLAGE_FIN = 0.5      # mm de part et d'autre du meilleur Z du 1er balayage

TAILLES_TUILE = ((1920, 1440), (1280, 960))
TEMPO_STABILISATION = 0.30   # s d'attente après chaque déplacement avant la photo
DECALAGE_CALIB_MM = 1.0

RECADRAGE = 0.92             # 0.70 en v6 : mangeait la moitié du recouvrement
REDUCTION_MOSAIQUE = float(args.reduction)
SEUIL_SCORE = 0.45           # NCC minimale pour accepter un raccord

TELEMETRIE = {
    "X": round(args.x, 2),
    "Y": round(args.y, 2),
    "Z": round(args.z, 2),
    "origine_faite": bool(args.skip_home),
    "etape": "Initialisation lame...",
    "nettete": None,
}

ser = None
picam2 = None
TAILLE_CAPTURE = None


class ErreurImprimante(RuntimeError):
    pass


def log(msg):
    print(f"[{datetime.now():%H:%M:%S}] {msg}", flush=True)


def publier_etat(x=None, y=None, z=None, etape=None, nettete=None, origine_faite=None):
    if x is not None:
        TELEMETRIE["X"] = round(float(x), 3)
    if y is not None:
        TELEMETRIE["Y"] = round(float(y), 3)
    if z is not None:
        TELEMETRIE["Z"] = round(float(z), 3)
    if etape is not None:
        TELEMETRIE["etape"] = str(etape)
    if nettete is not None:
        TELEMETRIE["nettete"] = round(float(nettete), 1)
    if origine_faite is not None:
        TELEMETRIE["origine_faite"] = bool(origine_faite)

    tmp_file = ETAT_SCAN_FILE + ".tmp"
    try:
        with open(tmp_file, "w", encoding="utf-8") as f:
            json.dump(TELEMETRIE, f)
        os.replace(tmp_file, ETAT_SCAN_FILE)
    except Exception:
        pass


class ArretUrgence(BaseException):
    """Arrêt d'urgence : moteurs coupés net, la position n'est plus fiable."""


def verifier_arret_urgence():
    """URGENCE.flag : arrêt d'urgence. STOP.flag : arrêt simple, la position reste connue."""
    if os.path.exists(URGENCE_FLAG):
        publier_etat(origine_faite=False, etape="ARRÊT D'URGENCE")
        raise ArretUrgence("ARRÊT D'URGENCE")
    if os.path.exists(STOP_FLAG):
        raise KeyboardInterrupt("Arrêt demandé (Stop)")


def gestionnaire_sigterm(signum, frame):
    # On ne nettoie pas ici (on pourrait être au milieu d'une écriture série ou d'une capture) :
    # on remonte une interruption, et le bloc finally fait l'arrêt proprement.
    raise ArretUrgence("ARRÊT D'URGENCE (processus tué)")


def lire_position_reelle():
    """Après un Stop simple : attend la fin du mouvement en cours puis lit la position (M114)."""
    if ser is None or not ser.is_open:
        return False
    try:
        ser.reset_input_buffer()
        ser.write(b"M400\n")
        ser.write(b"M114\n")
        limite = time.time() + 30.0
        while time.time() < limite:
            line = ser.readline().decode("utf-8", errors="ignore")
            m = re.search(r"X:\s*(-?[\d.]+)\s*Y:\s*(-?[\d.]+)\s*Z:\s*(-?[\d.]+)", line)
            if m:
                publier_etat(x=float(m.group(1)), y=float(m.group(2)), z=float(m.group(3)))
                return True
    except Exception:
        pass
    return False


def arret_rapide():
    """M410 : arrête immédiatement les moteurs et vide la file de mouvements de Marlin."""
    if ser is not None and ser.is_open:
        try:
            ser.write(b"M410\n")
            ser.flush()
        except Exception:
            pass


# ================================================================= SÉRIE / MARLIN
# Protocole fiable : chaque commande porte un numéro de ligne et un checksum (comme OctoPrint).
# - Ligne abîmée ou perdue sur le câble USB -> Marlin répond "Resend: N" -> on la renvoie.
# - Ligne perdue, ou "ok" perdu au retour -> au bout de TIMEOUT_SONDE s on envoie un M400 numéroté :
#   Marlin traite les lignes dans l'ordre, donc son 'ok' prouve que tout est fini (une ligne perdue
#   est redemandée par Marlin avant). Les 'ok' en double éventuels sont ensuite jetés.
# - Le journal des derniers échanges est écrit dans le log en cas d'erreur.
TIMEOUT_SONDE = 8.0
PORT_EXISTAIT = False
NUMERO_LIGNE = 0
LIGNES_ENVOYEES = {}
JOURNAL_SERIE = collections.deque(maxlen=80)


def _checksum(texte):
    cs = 0
    for octet in texte.encode("ascii"):
        cs ^= octet
    return cs


def ecrire_ligne(cmd):
    """Envoie une commande numérotée avec checksum."""
    global NUMERO_LIGNE
    NUMERO_LIGNE += 1
    corps = f"N{NUMERO_LIGNE} {cmd.strip()}"
    ligne = f"{corps}*{_checksum(corps)}\n"
    LIGNES_ENVOYEES[NUMERO_LIGNE] = ligne
    LIGNES_ENVOYEES.pop(NUMERO_LIGNE - 50, None)
    JOURNAL_SERIE.append(f"{time.time():.2f} >> {ligne.strip()}")
    ser.write(ligne.encode("ascii"))


def reinitialiser_numeros():
    """M110 : remet le compteur de lignes de Marlin à 0."""
    global NUMERO_LIGNE
    NUMERO_LIGNE = -1
    ecrire_ligne("M110 N0")
    lire_reponse(5.0)


def journal_serie():
    log("Derniers échanges série (>> envoyé, << reçu) :")
    for l in JOURNAL_SERIE:
        print("    " + l, flush=True)


def lire_reponse(timeout):
    """Lit jusqu'au 'ok' de la commande en cours. Gère Resend et busy. Retourne les lignes reçues."""
    limite = time.time() + timeout
    lignes = []
    oks_attendus = 1
    while time.time() < limite:
        verifier_arret_urgence()
        brut = ser.readline()
        if not brut:
            continue
        ligne = brut.decode("utf-8", errors="ignore").strip()
        if not ligne:
            continue
        JOURNAL_SERIE.append(f"{time.time():.2f} << {ligne}")
        bas = ligne.lower()
        if bas.startswith("ok"):
            oks_attendus -= 1
            if oks_attendus <= 0:
                return lignes
            continue
        if "busy" in bas:          # "echo:busy: processing" = Marlin travaille encore
            limite = time.time() + timeout
            continue
        if bas.startswith("resend") or bas.startswith("rs "):
            m = re.search(r"(\d+)", ligne)
            n = int(m.group(1)) if m else NUMERO_LIGNE
            if n > NUMERO_LIGNE:
                continue           # notre ligne avait bien été reçue (doublon après un 'ok' perdu)
            log(f"Marlin demande de renvoyer la ligne {n} (ligne abîmée sur le câble) : renvoi")
            oks_attendus += 1 + (NUMERO_LIGNE - n)   # 'ok' de la ligne rejetée + un par ligne renvoyée en plus
            for k in range(n, NUMERO_LIGNE + 1):
                if k in LIGNES_ENVOYEES:
                    JOURNAL_SERIE.append(f"{time.time():.2f} >> (renvoi) {LIGNES_ENVOYEES[k].strip()}")
                    ser.write(LIGNES_ENVOYEES[k].encode("ascii"))
            limite = time.time() + timeout
            continue
        if bas.startswith("error") and ("checksum" in bas or "line number" in bas or "no line" in bas):
            continue               # sera suivi d'un Resend
        if "home" in bas and "first" in bas:
            raise ErreurImprimante(f"Marlin refuse le mouvement : '{ligne}' (faire G28 ou ne pas utiliser --skip-home)")
        if bas.startswith("error") and ("halted" in bas or "kill" in bas):
            raise ErreurImprimante(f"Imprimante arrêtée : '{ligne}'")
        lignes.append(ligne)
    raise TimeoutError(f"Pas de 'ok' de Marlin après {timeout:.0f} s")


def vider_reponses_en_trop(duree=0.5):
    """Après une reprise, un 'ok' en double peut arriver : on le jette pour ne pas décaler la suite."""
    fin = time.time() + duree
    while time.time() < fin:
        brut = ser.readline()
        if brut:
            JOURNAL_SERIE.append(f"{time.time():.2f} << (ignoré) {brut.decode('utf-8', 'ignore').strip()}")
            fin = time.time() + duree


def attendre_ok(timeout):
    """Attend le 'ok' ; s'il ne vient pas, envoie un M400 numéroté pour se resynchroniser.
    Marlin traite les lignes dans l'ordre : le 'ok' du M400 prouve que tout ce qui précède est fini.
    Si la ligne précédente avait été perdue, Marlin la redemande (Resend) avant."""
    sonde_apres = TIMEOUT_SONDE if timeout <= 60.0 else timeout     # pas de sonde pendant un G28
    try:
        return lire_reponse(min(timeout, sonde_apres))
    except TimeoutError:
        pass
    for essai in (1, 2):
        if PORT_EXISTAIT and not os.path.exists(args.port):
            journal_serie()
            raise ErreurImprimante(f"Le port {args.port} a disparu : coupure USB ou chute d'alimentation du Pi ?")
        log(f"Pas de 'ok' de Marlin pour la ligne {NUMERO_LIGNE} : sonde M400 n°{essai}")
        ecrire_ligne("M400")
        try:
            lignes = lire_reponse(max(timeout, 30.0))
        except TimeoutError:
            continue
        vider_reponses_en_trop()
        log("Resynchronisation Marlin réussie, le scan continue")
        return lignes
    journal_serie()
    raise TimeoutError("Marlin ne répond plus (même après 2 sondes M400)")


def send_gcode(cmd, timeout=30.0, attendre_fin=False):
    verifier_arret_urgence()
    ecrire_ligne(cmd)
    lignes = attendre_ok(timeout)
    if attendre_fin:
        # Le 'ok' d'un G1 arrive dès qu'il est mis en file : M400 attend la fin réelle du mouvement.
        ecrire_ligne("M400")
        lignes += attendre_ok(max(timeout, 60.0))
    return lignes


def ouvrir_port_sans_reset(port, baud=115200, timeout=1.0, forcer_reset=False):
    """Ouvre le port de l'Ender SANS la faire redémarrer.
    La ligne DTR du port USB est reliée au reset de la carte (comme un Arduino) : Linux la
    bascule à chaque ouverture du port, ce qui relance Marlin (2 s perdues, position oubliée).
    'stty -hupcl' laisse DTR active à la fermeture : à l'ouverture suivante, pas de reset.
    forcer_reset=True : reset volontaire (après un M112, Marlin reste bloqué sans reset)."""
    try:
        subprocess.run(["stty", "-F", port, "-hupcl"], capture_output=True, timeout=3)
    except Exception:
        pass
    import serial
    s = serial.Serial(port, baud, timeout=0.2)
    if forcer_reset:
        try:
            s.dtr = False
            time.sleep(0.15)
            s.dtr = True          # front sur DTR -> reset de la carte
        except Exception:
            pass
    attendre_carte_prete(s)
    s.timeout = timeout
    return s


def attendre_carte_prete(s, limite=12.0):
    """Attend que Marlin réponde. Sans reset : réponse immédiate (quelques dixièmes de s).
    Si la carte vient de redémarrer (1re ouverture après l'allumage du Pi, ou reset forcé),
    on attend la fin de son démarrage. Renvoie la durée d'attente."""
    debut = time.time()
    s.reset_input_buffer()
    while time.time() - debut < limite:
        s.write(b"\nM110 N0\n")
        fin = time.time() + 0.6
        while time.time() < fin:
            ligne = s.readline()
            if ligne.startswith(b"ok"):
                time.sleep(0.1)
                s.reset_input_buffer()      # 'ok' en double du \n vide, messages de démarrage
                return time.time() - debut
            if ligne:
                fin = time.time() + 0.6     # la carte parle (démarrage en cours) : on patiente
    return time.time() - debut


def connecter_imprimante():
    global PORT_EXISTAIT
    PORT_EXISTAIT = os.path.exists(args.port)
    t0 = time.time()
    s = ouvrir_port_sans_reset(args.port)
    log(f"Carte Ender prête en {time.time() - t0:.1f} s")
    return s


def position_m114():
    for ligne in send_gcode("M114"):
        m = re.search(r"X:\s*(-?[\d.]+)\s*Y:\s*(-?[\d.]+)\s*Z:\s*(-?[\d.]+)", ligne)
        if m:
            return tuple(float(v) for v in m.groups())
    return None


def verifier_position(x, y, z):
    p = position_m114()
    if p is None:
        log("Attention : M114 n'a pas renvoyé de position, vérification impossible")
        return
    if max(abs(p[0] - x), abs(p[1] - y), abs(p[2] - z)) > 0.05:
        raise ErreurImprimante(f"Position Marlin {p} différente de la consigne {(x, y, z)}")


def movej(x=None, y=None, z=None, feedrate=VITESSE_XY):
    cmd = "G1"
    if x is not None:
        cmd += f" X{float(x):.3f}"
    if y is not None:
        cmd += f" Y{float(y):.3f}"
    if z is not None:
        cmd += f" Z{float(z):.3f}"
    cmd += f" F{feedrate:.0f}"
    send_gcode(cmd, attendre_fin=True)
    publier_etat(x=x, y=y, z=z)


def aller_xy(x, y):
    """Approche toujours par X- et Y- pour rattraper le jeu mécanique de la même façon."""
    movej(x=x - 0.5, y=y - 0.5, feedrate=VITESSE_XY)
    movej(x=x, y=y, feedrate=VITESSE_XY)


def aller_a_z(z):
    """Approche Z toujours par le haut, dans le même sens que le balayage d'autofocus (jeu de la vis Z)."""
    if abs(z - TELEMETRIE["Z"]) < 1e-3:
        return                      # déjà à la bonne hauteur (lame plate : Z identique partout)
    if z > TELEMETRIE["Z"] + 1e-3:
        movej(z=min(Z_SECURITE, z + 0.1), feedrate=VITESSE_Z)
    movej(z=z, feedrate=VITESSE_Z)


def j_depart():
    reinitialiser_numeros()
    send_gcode("G90")
    send_gcode("G21")
    if args.skip_home:
        publier_etat(etape="Synchronisation repères (G92)...")
        send_gcode(f"G92 X{args.x:.3f} Y{args.y:.3f} Z{args.z:.3f}")
        publier_etat(x=args.x, y=args.y, z=args.z, origine_faite=True, etape="Position synchronisée sans G28")
    else:
        publier_etat(etape="Prise d'origine G28...")
        send_gcode("G28", timeout=120.0)
        publier_etat(x=0.0, y=0.0, z=0.0, origine_faite=True, etape="Origine G28 atteinte")


def end():
    fermer_camera()
    try:
        if ser is not None and ser.is_open:
            if not TELEMETRIE["origine_faite"]:
                ser.write(b"M84\n")      # position perdue : on désactive les moteurs
                ser.flush()
            ser.close()
    except Exception:
        pass


# ================================================================= CAMÉRA
def ouvrir_camera():
    global picam2
    from picamera2 import Picamera2
    for tentative in range(3):
        try:
            time.sleep(1.0)
            picam2 = Picamera2()
            cfg = picam2.create_preview_configuration(
                main={"size": (640, 480), "format": "RGB888"},
                controls={"FrameRate": 30},
                queue=False,
            )
            picam2.configure(cfg)
            picam2.start()
            time.sleep(0.5)
            return
        except Exception as e:
            log(f"Caméra : tentative {tentative + 1} échouée ({e})")
            fermer_camera()
    raise RuntimeError("Caméra occupée : impossible d'initialiser Picamera2")


def fermer_camera():
    global picam2
    if picam2 is not None:
        try:
            picam2.stop()
        except Exception:
            pass
        try:
            picam2.close()
        except Exception:
            pass
        picam2 = None


def image_fraiche():
    """Jette une image puis en prend une : l'exposition commence après la fin du mouvement."""
    picam2.capture_array()
    img = picam2.capture_array()
    return img[:, :, :3] if img.ndim == 3 and img.shape[2] > 3 else img


def passer_en_mode_tuile():
    """Un seul changement de mode pour tout le scan (v6 : deux changements par tuile)."""
    global TAILLE_CAPTURE
    for taille in TAILLES_TUILE:
        try:
            cfg = picam2.create_still_configuration(
                main={"size": taille, "format": "RGB888"}, buffer_count=2, queue=False
            )
            picam2.switch_mode(cfg)
            img = image_fraiche()
            if img.shape[:2] != (taille[1], taille[0]):
                raise RuntimeError(f"taille reçue {img.shape[1]}x{img.shape[0]}")
            TAILLE_CAPTURE = taille
            log(f"Caméra en mode photo {taille[0]}x{taille[1]}")
            return
        except Exception as e:
            log(f"Mode photo {taille[0]}x{taille[1]} impossible ({e})")
    raise RuntimeError("Impossible de passer la caméra en mode photo")


def verrouiller_exposition():
    """À faire dans le mode photo, sur du tissu : fige exposition, gain et balance des blancs."""
    for _ in range(8):           # laisser l'auto-exposition converger
        picam2.capture_array()
    try:
        meta = picam2.capture_metadata()
        ctrl = {"AeEnable": False, "AwbEnable": False}
        if "ExposureTime" in meta:
            ctrl["ExposureTime"] = int(meta["ExposureTime"])
        if "AnalogueGain" in meta:
            ctrl["AnalogueGain"] = float(meta["AnalogueGain"])
        if "ColourGains" in meta:
            ctrl["ColourGains"] = tuple(float(g) for g in meta["ColourGains"])
        picam2.set_controls(ctrl)
        for _ in range(4):       # les contrôles s'appliquent avec quelques images de retard
            picam2.capture_array()
        if "ColourGains" in ctrl:
            ctrl["ColourGains"] = blancs_sur_le_verre(ctrl["ColourGains"])
        log(f"Exposition verrouillée : {ctrl}")
    except Exception as e:
        log(f"ATTENTION : verrouillage exposition impossible ({e}) : la luminosité peut varier entre tuiles")


def blancs_sur_le_verre(gains):
    """La balance auto, faite sur du tissu violet, teinte le fond (verre) en jaune-vert.
    On corrige les gains pour que les zones les plus claires (le verre) soient grises."""
    r_g, b_g = float(gains[0]), float(gains[1])
    for _ in range(3):
        img = picam2.capture_array()[:, :, :3].astype(np.float32)   # BGR en mémoire
        lum = img.mean(axis=2)
        seuil = np.percentile(lum, 92)
        clair = (lum >= seuil) & (img.max(axis=2) < 250)          # clair mais pas saturé
        if clair.sum() < 2000 or seuil < 60:
            log("Balance des blancs : pas assez de verre clair au centre, réglage auto gardé")
            return (r_g, b_g)
        b, g, r = (img[..., i][clair].mean() for i in range(3))
        r_g = float(np.clip(r_g * g / max(r, 1.0), 0.5, 8.0))
        b_g = float(np.clip(b_g * g / max(b, 1.0), 0.5, 8.0))
        picam2.set_controls({"ColourGains": (r_g, b_g)})
        for _ in range(3):
            picam2.capture_array()
        if abs(r - g) < 2 and abs(b - g) < 2:
            break
    log(f"Balance des blancs réglée sur le verre : gains R={r_g:.2f} B={b_g:.2f}")
    return (r_g, b_g)


def capturer_tuile():
    # Pause après l'arrêt (le plateau Y vibre) : l'image suivante commence forcément après
    # la pause (queue=False), donc plus besoin de jeter une image comme avant.
    time.sleep(TEMPO_STABILISATION)
    img = picam2.capture_array()
    if img.ndim == 3 and img.shape[2] > 3:
        img = img[:, :, :3]
    if img.shape[:2] != (TAILLE_CAPTURE[1], TAILLE_CAPTURE[0]):
        raise RuntimeError(f"Tuile de taille inattendue {img.shape[1]}x{img.shape[0]}")
    return img


# ================================================================= AUTOFOCUS
def calcul_score_focus(img_array) -> float:
    gray = cv2.cvtColor(img_array, cv2.COLOR_BGR2GRAY) if img_array.ndim == 3 else img_array
    h, w = gray.shape
    roi = gray[h // 4: 3 * h // 4, w // 4: 3 * w // 4]
    return float(cv2.Laplacian(roi, cv2.CV_64F).var())


def balayage_continu(z_haut, z_bas, vitesse, etiquette):
    """Même principe que le scan puits : on lance une descente Z continue et on filme.
    Le Z de chaque image est estimé par le temps écoulé ; on garde le plus net. Retourne (z, score)."""
    movej(z=z_haut, feedrate=VITESSE_Z)
    picam2.capture_array()                          # image prise avant le départ : jetée
    distance = abs(z_haut - z_bas)
    duree = distance / vitesse
    verifier_arret_urgence()
    ecrire_ligne(f"G1 Z{z_bas:.3f} F{vitesse * 60:.0f}")
    t_start = time.time()
    meilleur_score, z_optimum = -1.0, z_haut
    dernier_etat = 0.0
    while time.time() - t_start < duree + 0.2:
        verifier_arret_urgence()
        frame = picam2.capture_array()
        # milieu de l'intervalle de capture : compense en partie la latence de la caméra
        t_image = time.time() - 0.5 / 30
        z_estime = z_haut - min(vitesse * max(0.0, t_image - t_start), distance)
        score = calcul_score_focus(frame)
        if score > meilleur_score:
            meilleur_score, z_optimum = score, z_estime
        if time.time() - dernier_etat >= 0.25:
            publier_etat(z=z_estime, etape=f"Autofocus {etiquette}", nettete=meilleur_score)
            dernier_etat = time.time()
    attendre_ok(20.0)                               # 'ok' du G1 de descente
    send_gcode("M400", timeout=20.0)                # fin réelle de la descente
    publier_etat(z=z_bas)
    return z_optimum, meilleur_score


def autofocus(etiquette=""):
    """Deux descentes continues : rapide sur toute la plage, puis lente (0,5 mm/s) sur ±0,5 mm.
    La 2e descente divise par 4 l'erreur due à l'estimation du Z par le temps. Retourne (z, score)."""
    z1, _ = balayage_continu(Z_MAX, Z_MIN, AF_VITESSE_RAPIDE, f"{etiquette} (rapide)")
    haut = min(Z_MAX, z1 + AF_DEMI_PLAGE_FIN)
    bas = max(Z_MIN, z1 - AF_DEMI_PLAGE_FIN)
    z2, score = balayage_continu(haut, bas, AF_VITESSE_LENTE, f"{etiquette} (précis)")
    z2 = float(np.clip(z2, Z_MIN, Z_MAX))
    movej(z=min(Z_SECURITE, z2 + 0.2), feedrate=VITESSE_Z)   # arrivée par le haut, comme le balayage
    movej(z=z2, feedrate=VITESSE_Z)
    return z2, float(score)


def points_de_focus(xs, ys):
    """Points où l'on fait l'autofocus : le centre, ou 4 points pour mesurer l'inclinaison."""
    x_min, x_max, y_min, y_max = min(xs), max(xs), min(ys), max(ys)
    dx, dy = x_max - x_min, y_max - y_min
    if args.points_focus == 1 or dx <= 0 or dy <= 0:
        return [((x_min + x_max) / 2, (y_min + y_max) / 2)]
    return [(x_min + 0.25 * dx, y_min + 0.25 * dy), (x_max - 0.25 * dx, y_min + 0.25 * dy),
            (x_max - 0.25 * dx, y_max - 0.25 * dy), (x_min + 0.25 * dx, y_max - 0.25 * dy)]


def premier_point_focus(xs, ys):
    return points_de_focus(xs, ys)[0]


def plan_de_focus(xs, ys):
    """Autofocus sur 1 ou 4 points puis plan z = a + b*x + c*y (inclinaison de la lame)."""
    x_min, x_max, y_min, y_max = min(xs), max(xs), min(ys), max(ys)
    points = points_de_focus(xs, ys)
    mesures = []
    for i, (x, y) in enumerate(points):
        aller_xy(x, y)
        z, s = autofocus(f"{i + 1}/{len(points)}")
        mesures.append((x, y, z, s))
        log(f"Focus point {i + 1} : X={x:.2f} Y={y:.2f} -> Z={z:.3f} (score {s:.1f})")

    s_max = max(m[3] for m in mesures)
    valides = [m for m in mesures if m[3] >= 0.25 * s_max]   # verre vide = score très bas
    zs = np.array([m[2] for m in valides])
    coef = np.array([float(np.median(zs)), 0.0, 0.0])
    if len(valides) >= 3:
        A = np.array([[1.0, m[0], m[1]] for m in valides])
        c, *_ = np.linalg.lstsq(A, zs, rcond=None)
        coins = [c[0] + c[1] * x + c[2] * y for x in (x_min, x_max) for y in (y_min, y_max)]
        if np.ptp(coins) <= 1.0:
            coef = c
        else:
            log(f"Plan de focus incohérent ({np.ptp(coins):.2f} mm d'écart) : Z médian utilisé")
    log(f"Plan de focus : Z = {coef[0]:.3f} + {coef[1]:.5f}*X + {coef[2]:.5f}*Y ({len(valides)} point(s) retenu(s))")

    def z_de(x, y):
        return float(np.clip(coef[0] + coef[1] * x + coef[2] * y, Z_MIN, Z_MAX))
    return z_de, s_max


# ================================================================= OUTILS IMAGE
def preparer(img):
    petit = cv2.resize(img, None, fx=REDUCTION_MOSAIQUE, fy=REDUCTION_MOSAIQUE, interpolation=cv2.INTER_AREA)
    h, w = petit.shape[:2]
    dh, dw = int(h * (1 - RECADRAGE) / 2), int(w * (1 - RECADRAGE) / 2)
    return petit[dh: h - dh, dw: w - dw].copy()


def details(img):
    """Image des détails (image - flou large). Le flou est calculé sur l'image réduite par 4 :
    même résultat à l'œil, environ 10 fois plus rapide sur le Pi."""
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY).astype(np.float32)
    h, w = g.shape
    petit = cv2.resize(g, (max(1, w // 4), max(1, h // 4)), interpolation=cv2.INTER_AREA)
    flou = cv2.resize(cv2.GaussianBlur(petit, (0, 0), 15 / 4), (w, h), interpolation=cv2.INTER_LINEAR)
    return g - flou


def chemin_vignette(chemin_tuile):
    dossier, nom = os.path.split(chemin_tuile)
    return os.path.join(dossier, "petites", os.path.splitext(nom)[0] + ".png")


def ecrire_vignette(img, chemin_tuile):
    """Vignette réduite écrite pendant le scan (rien n'est gardé en mémoire : Pi 1 Go)."""
    chemin = chemin_vignette(chemin_tuile)
    os.makedirs(os.path.dirname(chemin), exist_ok=True)
    reglages = os.path.join(os.path.dirname(chemin), "reglages.json")
    if not os.path.exists(reglages):
        with open(reglages, "w", encoding="utf-8") as f:
            json.dump({"reduction": REDUCTION_MOSAIQUE, "recadrage": RECADRAGE}, f)
    cv2.imwrite(chemin, preparer(img), [cv2.IMWRITE_PNG_COMPRESSION, 1])


def vignettes_a_jour(dossier_p):
    """Les vignettes existantes ont-elles été faites avec les réglages actuels ?"""
    try:
        with open(os.path.join(dossier_p, "reglages.json"), encoding="utf-8") as f:
            r = json.load(f)
        return r.get("reduction") == REDUCTION_MOSAIQUE and r.get("recadrage") == RECADRAGE
    except (OSError, ValueError):
        return False


def recouvrement(a, b, d):
    """Zones communes de a et b quand b est placée en d (coin haut-gauche relatif à a)."""
    h, w = a.shape[:2]
    ex, ey = int(round(d[0])), int(round(d[1]))
    x0, x1 = max(0, ex), min(w, w + ex)
    y0, y1 = max(0, ey), min(h, h + ey)
    if x1 - x0 < 24 or y1 - y0 < 24:
        return None, None
    return a[y0:y1, x0:x1], b[y0 - ey: y1 - ey, x0 - ex: x1 - ex]


def ncc(ra, rb):
    ra = ra - ra.mean()
    rb = rb - rb.mean()
    den = float(np.sqrt((ra * ra).sum() * (rb * rb).sum()))
    return float((ra * rb).sum() / den) if den > 1e-6 else 0.0


def taille_fft(n):
    while n > 1 and cv2.getOptimalDFTSize(n) != n:
        n -= 1
    return n


def raccord(a, b, attendu, tol):
    """Mesure d = pos_b - pos_a autour de la position attendue.
    Corrélation de phase sur toute la zone de recouvrement, puis score NCC. Retourne (d, score)."""
    attendu = np.asarray(attendu, float)
    ra, rb = recouvrement(a, b, attendu)
    if ra is None:
        return attendu, 0.0
    # Taille "optimale" pour la FFT : sinon OpenCV donne un biais d'environ 0,5 px.
    hh, ww = taille_fft(ra.shape[0]), taille_fft(ra.shape[1])
    oy, ox = (ra.shape[0] - hh) // 2, (ra.shape[1] - ww) // 2
    ra, rb = ra[oy:oy + hh, ox:ox + ww], rb[oy:oy + hh, ox:ox + ww]
    fen = cv2.createHanningWindow((ww, hh), cv2.CV_32F)
    (sx, sy), _ = cv2.phaseCorrelate(np.ascontiguousarray(ra - ra.mean()),
                                     np.ascontiguousarray(rb - rb.mean()), fen)
    d = np.round(attendu) - np.array([sx, sy])   # phaseCorrelate renvoie -(pos_b - pos_a)
    if np.linalg.norm(d - attendu) > tol:
        return d, 0.0
    ra, rb = recouvrement(a, b, d)
    return (d, ncc(ra, rb)) if ra is not None else (d, 0.0)


def raccord_paire(detail_v, detail_k, att):
    """Raccord entre la tuile k et sa voisine v (gauche ou dessus), position attendue att."""
    return raccord(detail_v, detail_k, att, tol=max(20.0, 0.15 * float(np.linalg.norm(att))))


class TravailEnFond:
    """Pendant le scan : un thread écrit le JPEG, la vignette et la netteté de chaque tuile,
    un autre calcule les raccords avec les voisines dès que leurs vignettes existent.
    La tête passe à la tuile suivante sans attendre la carte SD."""

    def __init__(self, M_plein, nb_col):
        self.M = np.asarray(M_plein, float) * REDUCTION_MOSAIQUE
        self.nb_col = nb_col
        self.a_ecrire = queue.Queue(maxsize=3)       # 3 tuiles max en RAM (8 Mo chacune)
        self.a_raccorder = queue.Queue()             # seulement des clés : la vignette est relue
        self.nettete = {}
        self.liens = {}
        self.positions = {}
        self.erreur = None
        self.t_ecriture = threading.Thread(target=self._ecrire, daemon=True)
        self.t_raccords = threading.Thread(target=self._raccorder, daemon=True)
        self.t_ecriture.start()
        self.t_raccords.start()

    def ajouter(self, cle, img, chemin, pos_mm):
        if self.erreur is not None:
            raise self.erreur
        self.positions[cle] = np.asarray(pos_mm, float)
        self.a_ecrire.put((cle, img, chemin))

    def _ecrire(self):
        while True:
            item = self.a_ecrire.get()
            if item is None:
                self.a_raccorder.put(None)
                return
            cle, img, chemin = item
            try:
                self.nettete[cle] = calcul_score_focus(img)
                if not cv2.imwrite(chemin, img, [cv2.IMWRITE_JPEG_QUALITY, 95]):
                    raise RuntimeError(f"Écriture impossible : {chemin}")
                ecrire_vignette(img, chemin)
                self.a_raccorder.put((cle, chemin))
            except Exception as e:
                self.erreur = e
            del img, item

    def _raccorder(self):
        details_faits = {}
        while True:
            item = self.a_raccorder.get()
            if item is None:
                return
            cle, chemin = item
            try:
                v = cv2.imread(chemin_vignette(chemin))
                if v is None:
                    continue
                details_faits[cle] = details(v)
                l, c = cle
                for voisin in ((l, c - 1), (l - 1, c)):
                    if voisin in details_faits:
                        att = self.M @ (self.positions[cle] - self.positions[voisin])
                        self.liens[(cle, voisin)] = raccord_paire(details_faits[voisin], details_faits[cle], att)
                for vieux in [k for k in details_faits if k[0] < l - 1 or (k[0] == l - 1 and k[1] < c)]:
                    del details_faits[vieux]          # on ne garde que la ligne précédente
            except Exception as e:
                log(f"Raccord en fond impossible pour {cle} ({e}) : refait à la fin")

    def finir_ecriture(self):
        """Attend que toutes les tuiles soient sur la carte SD."""
        self.a_ecrire.put(None)
        self.t_ecriture.join()
        if self.erreur is not None:
            raise self.erreur

    def finir_raccords(self):
        self.t_raccords.join()
        return dict(self.liens)


def champ_plat(images):
    if len(images) < 4:
        return None
    pile = np.stack([cv2.cvtColor(i, cv2.COLOR_BGR2GRAY) for i in images[:25]]).astype(np.float32)
    med = np.median(pile, axis=0)
    flou = cv2.GaussianBlur(med, (0, 0), max(med.shape) / 10)
    return flou / max(float(flou.mean()), 1e-6)


# ================================================================= CALIBRATION MM -> PIXELS
def matrice_nominale(taille):
    """Matrice px/mm (pleine résolution) déduite du FOV, sens des axes donnés en argument."""
    return np.array([[args.sens_x * taille[0] / FOV_X_MM, 0.0],
                     [0.0, args.sens_y * taille[1] / FOV_Y_MM]])


def calibrer_mm_px(xc, yc, zc):
    """Photos à (xc, yc), (xc+1, yc) et (xc, yc+1) : mesure sens, échelle et rotation de la caméra.
    Retourne la matrice M (px pleine résolution par mm) telle que d_px = M @ d_mm, ou None."""
    D = DECALAGE_CALIB_MM
    aller_xy(xc, yc)
    aller_a_z(zc)
    img0 = capturer_tuile()
    aller_xy(xc + D, yc)
    img_x = capturer_tuile()
    aller_xy(xc, yc + D)
    img_y = capturer_tuile()

    a = details(preparer(img0))
    nominal = REDUCTION_MOSAIQUE * TAILLE_CAPTURE[0] / FOV_X_MM * D
    colonnes = []
    for nom, img in (("X", img_x), ("Y", img_y)):
        d, score = raccord(a, details(preparer(img)), (0.0, 0.0), tol=1e9)
        norme = float(np.linalg.norm(d))
        log(f"Calibration {nom} : +{D} mm -> {d.round(1)} px réduits (score {score:.2f})")
        if score < 0.5 or not (0.4 * nominal <= norme <= 2.5 * nominal):
            log(f"Calibration {nom} rejetée (pas assez de détails au centre ?)")
            return None
        colonnes.append(d / D / REDUCTION_MOSAIQUE)
    M = np.column_stack(colonnes)
    cos = abs(float(np.dot(M[:, 0], M[:, 1]) / (np.linalg.norm(M[:, 0]) * np.linalg.norm(M[:, 1]))))
    if cos > 0.5:
        log("Calibration rejetée : axes X et Y presque parallèles dans l'image")
        return None
    return M


def charger_calibration(chemin, taille):
    try:
        with open(chemin, encoding="utf-8") as f:
            data = json.load(f)
        M = np.array(data["M_px_par_mm"], float)
        t = data.get("taille", taille)
        return M * (taille[0] / t[0])     # remise à l'échelle si la taille de capture a changé
    except Exception:
        return None


def sauver_calibration(chemin, M, taille, source):
    with open(chemin, "w", encoding="utf-8") as f:
        json.dump({"M_px_par_mm": np.asarray(M).tolist(), "taille": list(taille), "source": source,
                   "date": datetime.now().isoformat(timespec="seconds")}, f, indent=2)


# ================================================================= ASSEMBLAGE
def optimisation_globale(cles, acceptes, tous_liens, attendu_paire):
    idx = {k: i for i, k in enumerate(cles)}
    n = len(cles)
    acceptes = dict(acceptes)

    def resoudre():
        lignes, cibles, poids = [], [], []
        for (k, v), (d, sc) in acceptes.items():
            lignes.append((idx[k], idx[v]))
            cibles.append(d)
            poids.append(max(sc, 0.05))
        for k, v in tous_liens:                 # lien faible vers la position théorique
            lignes.append((idx[k], idx[v]))
            cibles.append(attendu_paire(k, v))
            poids.append(0.01)
        A = np.zeros((len(lignes) + 1, n))
        B = np.zeros((len(lignes) + 1, 2))
        for j, ((a, b), d, p) in enumerate(zip(lignes, cibles, poids)):
            r = np.sqrt(p)
            A[j, a], A[j, b], B[j] = r, -r, r * np.asarray(d)
        A[-1, idx[cles[0]]] = 100.0             # ancre la première tuile en (0, 0)
        sol, *_ = np.linalg.lstsq(A, B, rcond=None)
        return {k: sol[idx[k]] for k in cles}

    for _ in range(5):
        pos = resoudre()
        res = {kv: float(np.linalg.norm(pos[kv[0]] - pos[kv[1]] - d)) for kv, (d, _) in acceptes.items()}
        if not res:
            break
        limite = max(3.0, 3 * float(np.median(list(res.values()))))
        mauvais = [kv for kv, e in res.items() if e > limite]
        if not mauvais:
            break
        for kv in mauvais:
            del acceptes[kv]
    else:
        pos = resoudre()                        # v6 : pas de recalcul après le dernier rejet
    return pos, acceptes


def assembler_mosaique(cases, dossier, M_plein, taille, positions_mm, liens_deja_faits=None):
    """cases : {(l, c): chemin}, M_plein : px/mm pleine résolution, positions_mm : {(l, c): (X, Y)}.
    liens_deja_faits : raccords de la passe 1 déjà calculés pendant le scan (TravailEnFond)."""
    t0 = time.time()
    dossier_p = os.path.join(dossier, "petites")
    os.makedirs(dossier_p, exist_ok=True)
    deja_faites = vignettes_a_jour(dossier_p)
    noms = {}
    for i, (k, chemin) in enumerate(sorted(cases.items())):
        verifier_arret_urgence()
        nom = chemin_vignette(chemin)
        if deja_faites and os.path.exists(nom):      # préparée pendant le scan : rien à relire
            noms[k] = nom
            continue
        img = cv2.imread(chemin)
        if img is None:
            log(f"Image illisible, ignorée : {chemin}")
            continue
        if img.shape[:2] != (taille[1], taille[0]):
            log(f"Tuile {k} en {img.shape[1]}x{img.shape[0]} au lieu de {taille[0]}x{taille[1]} : redimensionnée")
            img = cv2.resize(img, tuple(taille), interpolation=cv2.INTER_AREA)
        cv2.imwrite(nom, preparer(img), [cv2.IMWRITE_PNG_COMPRESSION, 1])
        noms[k] = nom
        if (i + 1) % 20 == 0 or i + 1 == len(cases):
            publier_etat(etape=f"Assemblage : vignettes {i + 1}/{len(cases)}")

    if not deja_faites:
        with open(os.path.join(dossier_p, "reglages.json"), "w", encoding="utf-8") as f:
            json.dump({"reduction": REDUCTION_MOSAIQUE, "recadrage": RECADRAGE}, f)
    cles = sorted(noms)
    if not cles:
        log("Aucune tuile à assembler")
        return

    choix = cles[:: max(1, len(cles) // 25)][:25]
    plat = champ_plat([cv2.imread(noms[k]) for k in choix])

    def image(k):
        img = cv2.imread(noms[k])
        if plat is not None:
            img = np.clip(img.astype(np.float32) / plat[..., None], 0, 255).astype(np.uint8)
        return img

    nb_col = max(c for _, c in cles) + 1
    detail = lru_cache(maxsize=2 * nb_col + 4)(lambda k: details(image(k)))
    h, w = image(cles[0]).shape[:2]

    M = np.asarray(M_plein, float) * REDUCTION_MOSAIQUE
    P = {k: np.asarray(positions_mm[k], float) for k in cles}

    def attendu_paire(k, v):
        return M @ (P[k] - P[v])

    paires = [((l, c), v) for (l, c) in cles for v in ((l, c - 1), (l - 1, c)) if v in noms]

    def un_raccord(kv):
        k, v = kv
        att = attendu_paire(k, v)
        return raccord_paire(detail(v), detail(k), att)

    def mesurer(liste, etiquette):
        """Raccords calculés sur 2 cœurs (compromis vitesse / mémoire pour un Pi 1 Go)."""
        out = {}
        with ThreadPoolExecutor(max_workers=2) as pool:
            for i, (kv, r) in enumerate(zip(liste, pool.map(un_raccord, liste))):
                verifier_arret_urgence()
                out[kv] = r
                if (i + 1) % 30 == 0 or i + 1 == len(liste):
                    publier_etat(etape=f"Assemblage : raccords {etiquette} {i + 1}/{len(liste)}")
        return out

    # Passe 1 avec la calibration, puis on affine M sur les raccords sûrs et on retente les échecs.
    liens = {kv: r for kv, r in (liens_deja_faits or {}).items() if kv in set(paires)}
    if liens:
        log(f"{len(liens)}/{len(paires)} raccords déjà calculés pendant le scan")
    reste = [kv for kv in paires if kv not in liens]
    if reste:
        liens.update(mesurer(reste, "1/2"))
    ok = {kv: r for kv, r in liens.items() if r[1] >= SEUIL_SCORE}
    if len(ok) >= 4:
        dmm = np.array([P[k] - P[v] for (k, v) in ok])
        dpx = np.array([ok[kv][0] for kv in ok])
        if np.linalg.matrix_rank(dmm) == 2:
            M = np.linalg.lstsq(dmm, dpx, rcond=None)[0].T
            log(f"Matrice px/mm affinée sur {len(ok)} raccords : {(M / REDUCTION_MOSAIQUE).round(2).tolist()}")
    echecs = [kv for kv in paires if liens[kv][1] < SEUIL_SCORE]
    if echecs:
        liens.update(mesurer(echecs, "2/2"))
    acceptes = {kv: r for kv, r in liens.items() if r[1] >= SEUIL_SCORE}

    log(f"Temps raccords : {time.time() - t0:.0f} s")
    publier_etat(etape="Assemblage : optimisation globale...")
    pos, gardes = optimisation_globale(cles, acceptes, list(liens), attendu_paire)
    detail.cache_clear()
    log(f"Raccords : {len(gardes)}/{len(paires)} acceptés "
        f"({len(acceptes) - len(gardes)} rejetés comme incohérents). "
        f"Les tuiles sans raccord (verre vide) sont placées à leur position théorique.")

    tous = np.array([pos[k] for k in cles])
    mini = np.floor(tous.min(axis=0)).astype(int)
    maxi = np.ceil(tous.max(axis=0)).astype(int) + [w, h]
    W, H = (maxi - mini).tolist()
    coins = {k: (np.round(pos[k]) - mini).astype(int) for k in cles}
    # Mosaïque pleine taille dans un fichier sur la carte SD (np.memmap) et non en RAM :
    # le système peut la vider de la mémoire à tout moment (Pi 1 Go : plus de plantage au collage).
    chemin_tmp = os.path.join(dossier, "mosaique_en_cours.raw")
    mosaique = np.memmap(chemin_tmp, dtype=np.uint8, mode="w+", shape=(H, W, 3))
    yy, xx = np.mgrid[0:h, 0:w]
    p = np.minimum(np.minimum(xx + 1, w - xx), np.minimum(yy + 1, h - yy)).astype(np.float32)[..., None]
    del yy, xx
    tuile = lru_cache(maxsize=3 * nb_col + 2)(image)  # une tuile touche 2 à 3 bandes : lue une seule fois

    t_collage = time.time()
    try:
        publier_etat(etape="Assemblage : collage final...")
        BANDE = 256                                       # 256 lignes à la fois (1024 avant : 4 fois plus de RAM)
        for b0 in range(0, H, BANDE):
            verifier_arret_urgence()
            b1 = min(H, b0 + BANDE)
            toile = np.zeros((b1 - b0, W, 3), np.float32)
            poids = np.zeros((b1 - b0, W, 1), np.float32)
            for k in cles:
                x, y = coins[k]
                y0, y1 = max(y, b0), min(y + h, b1)
                if y0 < y1:                          # seules les tuiles qui touchent la bande sont lues
                    pp = p[y0 - y: y1 - y]
                    toile[y0 - b0: y1 - b0, x: x + w] += tuile(k)[y0 - y: y1 - y] * pp
                    poids[y0 - b0: y1 - b0, x: x + w] += pp
            np.maximum(poids, 1e-6, out=poids)
            np.divide(toile, poids, out=toile)            # calcul sur place : pas de copie de la bande
            mosaique[b0:b1] = toile.astype(np.uint8)
            del toile, poids
        tuile.cache_clear()
        mosaique.flush()

        cv2.imwrite(os.path.join(dossier, "mosaique.jpg"), mosaique, [cv2.IMWRITE_JPEG_QUALITY, 95])
        f = min(1.0, 1600 / max(W, H))
        apercu = cv2.resize(mosaique, None, fx=f, fy=f, interpolation=cv2.INTER_AREA)   # lu depuis le fichier
        cv2.imwrite(os.path.join(dossier, "mosaique_apercu.jpg"), apercu)
    finally:
        del mosaique                                 # fichier temporaire supprimé même en cas d'arrêt
        if os.path.exists(chemin_tmp):
            os.remove(chemin_tmp)
    with open(os.path.join(dossier, "raccords.json"), "w", encoding="utf-8") as fj:
        json.dump({"acceptes": len(gardes), "total": len(paires),
                   "positions_px": {f"L{k[0] + 1:02d}_C{k[1] + 1:02d}": (pos[k] - mini).round(1).tolist() for k in cles}},
                  fj, indent=1)
    log(f"Temps collage : {time.time() - t_collage:.0f} s")
    log(f"Mosaïque {W}x{H} px écrite dans {dossier}")


def assembler_dossier_existant(dossier):
    cases = {}
    for chemin in glob.glob(os.path.join(dossier, "case_L*_C*.jpg")):
        m = re.search(r"case_L(\d+)_C(\d+)\.jpg$", chemin)
        if m:
            cases[(int(m.group(1)) - 1, int(m.group(2)) - 1)] = chemin
    if not cases:
        raise SystemExit(f"Aucune tuile case_L??_C??.jpg dans {dossier}")

    positions = {}
    csv_path = os.path.join(dossier, "positions.csv")
    if os.path.exists(csv_path):
        with open(csv_path, newline="") as f:
            for r in csv.DictReader(f, delimiter=";"):
                positions[(int(r["ligne_Y"]) - 1, int(r["colonne_X"]) - 1)] = (float(r["X_mm"]), float(r["Y_mm"]))
    for (l, c) in cases:
        positions.setdefault((l, c), (X0 + c * PAS_X, Y0 + l * PAS_Y))

    img = cv2.imread(next(iter(cases.values())))
    taille = (img.shape[1], img.shape[0])
    M = charger_calibration(os.path.join(dossier, "calibration.json"), taille)
    if M is None:
        log("Pas de calibration.json : matrice nominale (--sens-x / --sens-y)")
        M = matrice_nominale(taille)
    log(f"Assemblage hors ligne de {len(cases)} tuiles, M = {np.round(M, 2).tolist()}")
    assembler_mosaique(cases, dossier, M, taille, positions)


# ================================================================= PROGRAMME PRINCIPAL
if __name__ == "__main__":
    signal.signal(signal.SIGTERM, gestionnaire_sigterm)

    if args.assembler_seulement:
        assembler_dossier_existant(args.assembler_seulement)
        raise SystemExit(0)

    try:
        for drapeau in (STOP_FLAG, URGENCE_FLAG):
            if os.path.exists(drapeau):
                os.remove(drapeau)
                log(f"{os.path.basename(drapeau)} d'un scan précédent supprimé")

        # La lame a 5 zones (5 souris) de 3 colonnes ; la 5e prend aussi la 16e colonne (bord).
        premiere = args.premiere_souris
        nb_coupes = max(1, min(int(args.images), 6 - premiere))
        derniere = premiere + nb_coupes - 1
        est_lame_entiere = premiere == 1 and derniere == 5
        col_debut = COLONNES_PAR_COUPES[1] * (premiere - 1)
        col_fin = COLONNES_PAR_COUPES[5] if derniere == 5 else COLONNES_PAR_COUPES[1] * derniere
        nb_col = col_fin - col_debut
        nb_lig = NB_LIGNES_Y
        n_total = nb_col * nb_lig

        if est_lame_entiere:
            sous_dossier = "entiere"
        else:
            sous_dossier = f"zone{premiere}" if nb_coupes == 1 else f"zones{premiere}-{derniere}"
        dossier_sortie = os.path.join(DOSSIER_IMAGES, datetime.now().strftime(f"Lame_{sous_dossier}_%Y%m%d_%H%M%S"))
        os.makedirs(dossier_sortie, exist_ok=True)
        if shutil.disk_usage(dossier_sortie).free / 1e6 < n_total * 6 + 500:
            raise RuntimeError("Espace disque insuffisant sur la carte SD")

        t_debut = time.time()
        log(f"Début du scan : {n_total} tuiles ({nb_col} colonnes x {nb_lig} lignes)")
        publier_etat(etape="Connexion carte Ender 3...")
        ser = connecter_imprimante()
        ouvrir_camera()
        j_depart()

        if not args.skip_home or TELEMETRIE["Z"] < Z_SECURITE:
            movej(z=Z_SECURITE, feedrate=VITESSE_Z)
        if args.skip_home:
            verifier_position(TELEMETRIE["X"], TELEMETRIE["Y"], TELEMETRIE["Z"])

        xs = [round(X0 + (col_debut + c) * PAS_X, 3) for c in range(nb_col)]
        ys = [round(Y0 + l * PAS_Y, 3) for l in range(nb_lig)]
        xc, yc = (xs[0] + xs[-1]) / 2, (ys[0] + ys[-1]) / 2

        # Trajet rapide à Z de sécurité vers le premier point de focus (le balayage reste lent)
        publier_etat(etape="Trajet rapide vers la lame...")
        x_f, y_f = premier_point_focus(xs, ys)
        movej(x=x_f - 0.5, y=y_f - 0.5, feedrate=VITESSE_RAPIDE)

        # 1) Plan de focus (mode aperçu, rapide)
        z_de, score_ref = plan_de_focus(xs, ys)
        log(f"Temps connexion + origine + autofocus : {time.time() - t_debut:.0f} s")

        # 2) Mode photo une seule fois, puis exposition verrouillée sur du tissu (centre)
        passer_en_mode_tuile()
        aller_xy(xc, yc)
        aller_a_z(z_de(xc, yc))
        verrouiller_exposition()

        # 3) Calibration mm -> pixels
        publier_etat(etape="Calibration mm -> pixels...")
        M = calibrer_mm_px(xc, yc, z_de(xc, yc))
        source = "mesurée"
        if M is None:
            M = charger_calibration(FICHIER_CALIB_GLOBAL, TAILLE_CAPTURE)
            source = "dernière calibration réussie"
        if M is None:
            M = matrice_nominale(TAILLE_CAPTURE)
            source = "nominale (FOV + --sens-x/--sens-y)"
        log(f"Matrice px/mm ({source}) : {np.round(M, 2).tolist()}")
        sauver_calibration(os.path.join(dossier_sortie, "calibration.json"), M, TAILLE_CAPTURE, source)
        if source == "mesurée":
            sauver_calibration(FICHIER_CALIB_GLOBAL, M, TAILLE_CAPTURE, source)

        # 4) Scan des tuiles (écriture et raccords en arrière-plan)
        cases, positions, lignes_csv = {}, {}, []
        fond = TravailEnFond(M, nb_col)
        t_tuiles = time.time()
        n = 0
        for l in range(nb_lig):
            for c in range(nb_col):
                verifier_arret_urgence()
                n += 1
                x_c, y_c = xs[c], ys[l]
                z_c = z_de(x_c, y_c)
                publier_etat(etape=f"Tuile {n}/{n_total}", nettete=score_ref)

                if c == 0:
                    aller_xy(x_c, y_c)                 # début de ligne : approche par X- et Y-
                else:
                    movej(x=x_c, y=y_c, feedrate=VITESSE_XY)
                aller_a_z(z_c)

                img_tuile = capturer_tuile()
                chemin_tuile = os.path.join(dossier_sortie, f"case_L{l + 1:02d}_C{c + 1:02d}.jpg")
                fond.ajouter((l, c), img_tuile, chemin_tuile, (x_c, y_c))   # écrit pendant le déplacement suivant
                del img_tuile

                cases[(l, c)] = chemin_tuile
                positions[(l, c)] = (x_c, y_c)
                lignes_csv.append([l + 1, c + 1, x_c, y_c, round(z_c, 3)])

        duree_tuiles = time.time() - t_tuiles
        log(f"Temps acquisition : {duree_tuiles:.0f} s ({duree_tuiles / n_total:.2f} s par tuile)")
        fermer_camera()
        movej(z=Z_SECURITE, feedrate=VITESSE_Z)
        publier_etat(etape="Caméra coupée — Calcul stitching...")
        publier_etat(etape="Fin d'écriture des tuiles...")
        fond.finir_ecriture()
        log(f"Dernière tuile écrite {time.time() - t_tuiles - duree_tuiles:.1f} s après la fin du scan")
        with open(os.path.join(dossier_sortie, "positions.csv"), "w", newline="") as f:
            ecrivain = csv.writer(f, delimiter=";")
            ecrivain.writerow(["ligne_Y", "colonne_X", "X_mm", "Y_mm", "Z_mm", "nettete"])
            ecrivain.writerows(ligne + [round(fond.nettete.get((ligne[0] - 1, ligne[1] - 1), 0.0), 1)]
                               for ligne in lignes_csv)

        publier_etat(etape="Assemblage : fin des raccords faits pendant le scan...")
        liens_fond = fond.finir_raccords()
        assembler_mosaique(cases, dossier_sortie, M, TAILLE_CAPTURE, positions, liens_fond)
        log(f"Temps total : {time.time() - t_debut:.0f} s")
        publier_etat(etape="Scan lame et stitching terminés !")

    except KeyboardInterrupt as e:
        # Stop simple : on laisse finir le petit mouvement en cours, la position reste connue
        log(f"Stop : {e}")
        if lire_position_reelle():
            publier_etat(etape=f"Interrompu : {e} — position conservée")
        else:
            publier_etat(origine_faite=False, etape=f"Interrompu : {e} — position inconnue (Home G28)")
    except ArretUrgence as e:
        log(f"Urgence : {e}")
        arret_rapide()
        publier_etat(origine_faite=False, etape=f"Interrompu : {e}")
    except Exception as e:
        arret_rapide()
        publier_etat(origine_faite=False, etape=f"ERREUR : {e}")
        if JOURNAL_SERIE:
            journal_serie()
        raise
    finally:
        end()
