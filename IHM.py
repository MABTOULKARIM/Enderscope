#!/usr/bin/env python3
"""
IHM.py - Interface Homme-Machine tactile 7" (800x480) 100% unifiée et instantanée.
- Aperçu caméra en veille par défaut pendant les scans (puits et lame) sauf si
  l'utilisateur appuie sur "Activer Caméra" ; remise en veille auto en fin de scan.
- Verrouillage de sécurité : aucun mouvement manuel autorisé avant Home G28 ou après
  un arrêt d'urgence M112.
- Les scans sont des scripts séparés, lancés par l'IHM en sous-processus :
  * scan_puits.py : plaques 6, 24, 96 puits (autofocus au cycle 1, Z mémorisé ensuite)
  * scan_lame_stitching.py : lame (1 à 5 souris), scan + stitching
  On peut modifier un scan sans toucher à l'IHM. Contrat : voir lancer_script_scan().
"""
import json
import math
import os
import queue
import re
import shutil
import subprocess
import sys
import threading
import time
from datetime import datetime

os.environ["SDL_VIDEO_WINDOW_POS"] = "0,0"
os.environ.setdefault("LIBCAMERA_LOG_LEVELS", "*:ERROR")

import pygame
import pygame.gfxdraw

# cv2, serial et picamera2 sont longs à charger sur le Pi : ils sont importés pendant
# l'écran de démarrage animé (voir charger_modules et ecran_demarrage).
cv2 = None
serial = None
Picamera2 = None


def charger_modules(etape):
    """Importe les bibliothèques lourdes. etape(texte) affiche la progression."""
    global cv2, serial, Picamera2
    etape("Chargement d'OpenCV...")
    import cv2 as _cv2
    cv2 = _cv2
    etape("Chargement de la liaison série...")
    try:
        import serial as _serial
        serial = _serial
    except ImportError:
        serial = None
    etape("Chargement de la caméra...")
    try:
        from picamera2 import Picamera2 as _Picamera2
        Picamera2 = _Picamera2
    except ImportError:
        Picamera2 = None

# ================================================================= RÉGLAGES GÉNÉRAUX
DOSSIER_SCRIPTS = os.path.dirname(os.path.abspath(__file__))
DOSSIER_IMAGES = os.path.join(DOSSIER_SCRIPTS, "EnderScope_images")

PORT_ENDER = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB0"
BAUD = 115200

LIMITES = {"X": (0.0, 235.0), "Y": (0.0, 235.0), "Z": (0.0, 230.0)}
VITESSE = {"X": 3000, "Y": 3000, "Z": 300, "E": 600}

LARGEUR, HAUTEUR = 800, 480
APERCU = (360, 240)
APERCU_GALERIE = (320, 210)

# Les scans sont des scripts séparés lancés par l'IHM (on peut les modifier sans toucher à l'IHM) :
#   scan_lame_stitching.py (lame) et scan_puits.py (plaques à puits).
# Les valeurs LAME_* ci-dessous servent seulement à l'affichage ; les vraies sont dans le script.
SCRIPT_LAME = os.path.join(DOSSIER_SCRIPTS, "scan_lame_stitching.py")
SCRIPT_PUITS = os.path.join(DOSSIER_SCRIPTS, "scan_puits.py")
STOP_FLAG_SCAN = os.path.join(DOSSIER_SCRIPTS, "STOP.flag")        # Stop simple : position gardée
URGENCE_FLAG_SCAN = os.path.join(DOSSIER_SCRIPTS, "URGENCE.flag")  # Arrêt d'urgence du script
ETAT_SCAN_FILE_IHM = os.path.join(DOSSIER_SCRIPTS, "ETAT_SCAN.json")
LOG_SCAN = os.path.join(DOSSIER_SCRIPTS, "scan_dernier.log")
LAME_X0 = 114.0
LAME_PAS_X = 3.5
LAME_NB_LIGNES_Y = 10
LAME_COLONNES_PAR_COUPES = {1: 3, 2: 6, 3: 9, 4: 12, 5: 16}
LAME_PAS_Y = 2.5
LAME_Y0 = 151.5
# Plaques (affichage seulement ; positions réelles dans scan_puits.py) : lignes, colonnes
PLAQUES_IHM = {6: (2, 3), 24: (4, 6), 96: (8, 12)}
LETTRES_PUITS = "ABCDEFGH"
FICHIER_DUREES = os.path.join(DOSSIER_SCRIPTS, "durees_scan.json")   # temps mesurés -> estimation


def lire_secondes_par_tuile():
    try:
        with open(FICHIER_DUREES, encoding="utf-8") as f:
            return float(json.load(f)["lame_s_par_tuile"])
    except (OSError, ValueError, KeyError, TypeError):
        return 1.5          # valeur par défaut (scan + assemblage, par tuile)


def memoriser_duree_lame():
    """Après un scan lame réussi : lit le journal et retient le temps par tuile mesuré."""
    try:
        with open(LOG_SCAN, encoding="utf-8", errors="ignore") as f:
            texte = f.read()
        n = re.search(r"Début du scan : (\d+) tuiles", texte)
        t = re.search(r"Temps total : (\d+) s", texte)
        if n and t and int(n.group(1)) > 0:
            s_tuile = max(0.3, (int(t.group(1)) - 45) / int(n.group(1)))
            with open(FICHIER_DUREES, "w", encoding="utf-8") as f:
                json.dump({"lame_s_par_tuile": round(s_tuile, 3)}, f)
    except OSError:
        pass


def formater_duree(sec):
    sec = int(round(sec))
    return f"{sec // 60} min {sec % 60:02d} s" if sec >= 60 else f"{sec} s"

# Palette Thème Clair
BG_APP = (241, 245, 249)
BG_CARD = (255, 255, 255)
BG_SUB = (226, 232, 240)
BORDER = (180, 195, 212)
TXT_DARK = (15, 23, 42)
TXT_MUTED = (90, 105, 125)
BLUE = (2, 132, 199)
BLUE_LIGHT = (224, 242, 254)
TEAL = (13, 148, 136)
AMBER = (217, 119, 6)
RED = (225, 29, 72)


# ======================================================= LIAISON IMPRIMANTE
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


class Imprimante:
    def __init__(self, port, baud):
        self.port = port
        self.baud = baud
        self.ser = None
        self.lock = threading.Lock()
        self.simulation = True
        self.position = {"X": 0.0, "Y": 0.0, "Z": 22.0, "E": 0.0}
        self.origine_faite = False
        self.en_mouvement = False
        self.statut = "Prêt"
        self.consignes = queue.Queue(maxsize=1)
        self.port_prete = False   # True pendant qu'un script de scan utilise le port
        self.urgence_active = False   # après ARRÊT D'URGENCE : seuls Home et les mouvements manuels
        self.connecter()
        threading.Thread(target=self._boucle, daemon=True).start()

    def connecter(self, forcer_reset=False):
        if self.ser is not None or self.port_prete:
            return
        for p in (self.port, "/dev/ttyUSB0", "/dev/ttyUSB1", "/dev/ttyACM0"):
            try:
                if serial is None or not os.path.exists(p):
                    continue
                self.ser = ouvrir_port_sans_reset(p, self.baud, timeout=0.5, forcer_reset=forcer_reset)
                self.port = p
                self.simulation = False
                if self.origine_faite:
                    self.envoyer("G90", timeout=3)
                    self.envoyer("G21", timeout=3)
                    self.envoyer(
                        f"G92 X{self.position['X']:.3f} Y{self.position['Y']:.3f} Z{self.position['Z']:.3f}",
                        timeout=3,
                    )
                    self.statut = "Machine synchronisée"
                else:
                    self.statut = "Machine connectée (Home G28 requis)"
                return
            except Exception:
                self.ser = None
        self.simulation = True
        self.statut = "Mode hors-ligne"

    def preter_port(self):
        """Ferme le port série pour le laisser au script de scan lame. Retourne son nom."""
        with self.lock:
            self.port_prete = True
            if self.ser is not None:
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None
        return self.port

    def rendre_port(self, etat):
        """Reprend le port après le script, avec la position et l'état d'origine qu'il a publiés."""
        for axe in ("X", "Y", "Z"):
            if etat.get(axe) is not None:
                self.position[axe] = float(etat[axe])
        if "origine_faite" in etat:
            self.origine_faite = bool(etat["origine_faite"])
        if self.urgence_active:
            self.origine_faite = False    # après un arrêt d'urgence, la position n'est plus fiable
        self.port_prete = False
        self.connecter()                  # G92 de resynchronisation si l'origine est valide
        if self.urgence_active:
            self.statut = "ARRÊT D'URGENCE — Appuyez sur Home G28"
        elif not self.origine_faite and not self.simulation:
            self.statut = "Machine connectée (Home G28 requis)"

    def envoyer(self, commande, timeout=15, stop_event=None):
        if self.simulation or not self.ser:
            return []
        with self.lock:
            self.ser.reset_input_buffer()
            self.ser.write((commande + "\n").encode())
            reponse, debut = [], time.time()
            while time.time() - debut < timeout:
                if stop_event is not None and stop_event.is_set():
                    self.ser.write(b"M410\n")
                    raise InterruptedError("Arrêt demandé")
                ligne = self.ser.readline().decode(errors="ignore").strip()
                if not ligne:
                    time.sleep(0.004)
                    continue
                if "ok" in ligne.lower():
                    return reponse
                if "busy" in ligne.lower():
                    debut = time.time()
                elif "error" in ligne.lower() or "endstop" in ligne.lower():
                    self.statut = "Butée atteinte"
                    return reponse
                else:
                    reponse.append(ligne)
            return reponse

    def envoyer_sans_attente(self, commande):
        if self.simulation or not self.ser:
            return
        with self.lock:
            self.ser.reset_input_buffer()
            self.ser.write((commande.strip() + "\n").encode())

    def attendre_fin_mouvement(self, timeout=25.0, stop_event=None):
        if self.simulation or not self.ser:
            return
        with self.lock:
            debut = time.time()
            while time.time() - debut < timeout:
                if stop_event is not None and stop_event.is_set():
                    self.ser.write(b"M410\n")
                    raise InterruptedError("Arrêt demandé")
                line = self.ser.readline().decode(errors="ignore").strip()
                if "ok" in line.lower():
                    break
        self.envoyer("M400", timeout=timeout, stop_event=stop_event)

    def aller_abs(self, x=None, y=None, z=None, feedrate=3000, stop_event=None):
        """Déplacement linéaire absolu simultané sur les axes spécifiés + M400."""
        if stop_event is not None and stop_event.is_set():
            raise InterruptedError("Arrêt demandé")
        cmd = "G1"
        if x is not None:
            cmd += f" X{x:.3f}"
            self.position["X"] = round(float(x), 3)
        if y is not None:
            cmd += f" Y{y:.3f}"
            self.position["Y"] = round(float(y), 3)
        if z is not None:
            cmd += f" Z{z:.3f}"
            self.position["Z"] = round(float(z), 3)
        cmd += f" F{feedrate:.0f}"
        if self.simulation:
            time.sleep(0.02)
            return
        self.envoyer(cmd, timeout=20, stop_event=stop_event)
        self.envoyer("M400", timeout=25, stop_event=stop_event)

    def home_immediat(self, stop_event=None):
        self.statut = "Prise d'origine G28..."
        if self.simulation:
            time.sleep(0.2)
        else:
            self.envoyer("M211 S1", timeout=3, stop_event=stop_event)   # butées logicielles actives
            self.envoyer("G28", timeout=40, stop_event=stop_event)
            self.envoyer("G90", timeout=3, stop_event=stop_event)
            self.envoyer("G21", timeout=3, stop_event=stop_event)
        self.position = {"X": 0.0, "Y": 0.0, "Z": 0.0, "E": 0.0}
        self.origine_faite = True
        self.urgence_active = False
        self.statut = "Machine synchronisée"

    def deplacer_relatif(self, axe, delta):
        if not self.origine_faite and not self.urgence_active:
            self.statut = "Verrouillé : appuyez sur Home G28"
            return
        if self.en_mouvement or self.consignes.full():
            return
        if not self.origine_faite:
            # Après un arrêt d'urgence la position est inconnue : petit pas relatif, sans limites
            self.consignes.put_nowait(("MOVE_REL", axe, delta))
            return
        if axe == "E":
            cible = round(self.position["E"] + delta, 2)
            self.consignes.put_nowait(("MOVE_E", "E", cible))
        else:
            mini, maxi = LIMITES[axe]
            cible = max(mini, min(maxi, round(self.position[axe] + delta, 3)))
            if cible != self.position[axe]:
                self.consignes.put_nowait(("MOVE", axe, cible))

    def home(self):
        if not self.en_mouvement and not self.consignes.full():
            self.consignes.put_nowait(("HOME", None, None))

    def arret_urgence(self):
        with self.consignes.mutex:
            self.consignes.queue.clear()
        self.en_mouvement = False
        self.origine_faite = False
        self.urgence_active = True
        self.statut = "ARRÊT D'URGENCE — Appuyez sur Home G28"
        if self.port_prete:
            # Scan en cours : le script voit URGENCE.flag et envoie M410 lui-même.
            open(URGENCE_FLAG_SCAN, "w").close()
            return
        if not self.simulation and self.ser:
            try:
                self.ser.write(b"M112\n")
                time.sleep(0.15)
                self.ser.close()
            except Exception:
                pass
            self.ser = None
            threading.Thread(
                target=self._reinitialiser_apres_urgence, daemon=True
            ).start()

    def _reinitialiser_apres_urgence(self):
        time.sleep(0.5)
        self.connecter(forcer_reset=True)   # M112 bloque Marlin : seul un reset le relance
        if not self.simulation:
            self.statut = "ARRÊT D'URGENCE — Appuyez sur Home G28"

    def _boucle(self):
        while True:
            action, axe, valeur = self.consignes.get()
            self.en_mouvement = True
            try:
                if action == "HOME":
                    self.home_immediat()
                elif action == "MOVE":
                    self.statut = f"Axe {axe} en mouvement..."
                    if self.simulation:
                        time.sleep(0.06)
                        self.position[axe] = valeur
                    else:
                        self.envoyer("G90", timeout=3)
                        self.envoyer(
                            f"G1 {axe}{valeur:.3f} F{VITESSE[axe]}", timeout=10
                        )
                        self.envoyer("M400", timeout=10)
                        self.position[axe] = valeur
                elif action == "MOVE_REL":
                    self.statut = f"Axe {axe} (position inconnue)..."
                    if not self.simulation:
                        self.envoyer("M211 S0", timeout=3)   # pas de butées logicielles : position inconnue
                        self.envoyer("G91", timeout=3)
                        vitesse = VITESSE["E"] if axe == "E" else VITESSE[axe]
                        if axe == "E":
                            self.envoyer("M302 S0", timeout=3)
                        self.envoyer(f"G1 {axe}{valeur:.3f} F{vitesse}", timeout=10)
                        self.envoyer("M400", timeout=10)
                        self.envoyer("G90", timeout=3)
                    else:
                        time.sleep(0.06)
                elif action == "MOVE_E":
                    self.statut = "Rotation E..."
                    if self.simulation:
                        time.sleep(0.06)
                        self.position["E"] = valeur
                    else:
                        self.envoyer("M302 S0", timeout=3)
                        self.envoyer(
                            f"G1 E{valeur:.2f} F{VITESSE['E']}", timeout=10
                        )
                        self.envoyer("M400", timeout=10)
                        self.position["E"] = valeur
                if self.simulation:
                    self.statut = "Mode hors-ligne"
                elif self.urgence_active:
                    self.statut = "ARRÊT D'URGENCE — Appuyez sur Home G28"
                else:
                    self.statut = (
                        "Machine synchronisée"
                        if self.origine_faite
                        else "Machine connectée (Home G28 requis)"
                    )
            except Exception:
                self.statut = "Erreur liaison machine"
            self.en_mouvement = False

    def fermer(self):
        if not self.simulation and self.ser:
            try:
                self.envoyer("M84", timeout=2)
                self.ser.close()
            except Exception:
                pass


# ================================================================== CAMÉRA
def calculer_nettete_laplacien(frame_bgr):
    if len(frame_bgr.shape) == 3:
        gris = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
    else:
        gris = frame_bgr
    h, w = gris.shape
    roi = gris[h // 4 : 3 * h // 4, w // 4 : 3 * w // 4]
    return float(cv2.Laplacian(roi, cv2.CV_64F).var())


class CameraPartagee:
    """Caméra persistante : aperçu vidéo en veille par défaut pendant les scans."""

    def __init__(self):
        self.cam = None
        self.lock = threading.Lock()
        self.ouverte = False
        self.apercu_actif = False
        self.erreur = ""
        self.score_nettete = 0.0
        self.derniere_surface = None
        self.pleine_res = (1280, 960)
        self.controles_verrouilles = None

    def ouvrir(self):
        with self.lock:
            if self.ouverte and self.cam is not None:
                return True, "Caméra déjà active"
            if Picamera2 is None:
                self.erreur = "Module Picamera2 absent"
                return False, self.erreur
            try:
                self.cam = Picamera2()
                try:
                    self.pleine_res = tuple(self.cam.sensor_resolution)
                except Exception:
                    self.pleine_res = (1280, 960)
                cfg = self.cam.create_preview_configuration(
                    main={"size": (1280, 960), "format": "RGB888"}
                )
                self.cam.configure(cfg)
                self.cam.start()
                self.ouverte = True
                self.controles_verrouilles = None
                self.erreur = ""
                return True, "Caméra activée"
            except Exception as exc:
                self.cam = None
                self.ouverte = False
                self.erreur = f"Caméra occupée ({str(exc)[:28]})"
                return False, self.erreur

    def verrouiller_exposition(self):
        """Figer exposition, gain analogique et balance des blancs pour uniformiser la mosaïque."""
        with self.lock:
            if not self.ouverte or self.cam is None:
                return
            try:
                meta = self.cam.capture_metadata()
                ctrl = {"AeEnable": False, "AwbEnable": False}
                if "ExposureTime" in meta:
                    ctrl["ExposureTime"] = int(meta["ExposureTime"])
                if "AnalogueGain" in meta:
                    ctrl["AnalogueGain"] = float(meta["AnalogueGain"])
                if "ColourGains" in meta:
                    ctrl["ColourGains"] = tuple(float(g) for g in meta["ColourGains"])
                self.cam.set_controls(ctrl)
                self.controles_verrouilles = ctrl
            except Exception:
                self.controles_verrouilles = None

    def deverrouiller_exposition(self):
        with self.lock:
            if not self.ouverte or self.cam is None:
                return
            try:
                self.cam.set_controls({"AeEnable": True, "AwbEnable": True})
            except Exception:
                pass
            self.controles_verrouilles = None

    def basculer(self):
        if self.apercu_actif:
            self.apercu_actif = False
            self.liberer()
            return "Caméra mise en veille"
        ok, msg = self.ouvrir()
        if ok:
            self.apercu_actif = True
        return msg

    def liberer(self):
        with self.lock:
            if self.cam is not None:
                try:
                    if self.ouverte:
                        self.cam.stop()
                    self.cam.close()
                except Exception:
                    pass
                self.cam = None
                self.ouverte = False
                self.apercu_actif = False
                self.controles_verrouilles = None
                self.score_nettete = 0.0
                self.derniere_surface = None

    def vider(self, n=2):
        for _ in range(n):
            self.lire_frame_bgr()

    def lire_frame_bgr(self):
        """Capture une trame BGR (1280x960) et met à jour le score Laplacien (aperçu si actif)."""
        with self.lock:
            if not self.ouverte or self.cam is None:
                return None
            try:
                frame_bgr = self.cam.capture_array("main")[:, :, :3]
                self.score_nettete = calculer_nettete_laplacien(frame_bgr)
                if self.apercu_actif:
                    petit_rgb = cv2.resize(frame_bgr[:, :, ::-1], APERCU)
                    self.derniere_surface = pygame.image.frombuffer(
                        petit_rgb.tobytes(), APERCU, "RGB"
                    )
                else:
                    self.derniere_surface = None
                return frame_bgr
            except Exception:
                return None

    def photo_haute_res(self):
        """Capture haute résolution en conservant l'exposition et la balance des blancs verrouillées."""
        with self.lock:
            if not self.ouverte or self.cam is None:
                return None
            for taille in ((1920, 1440), (1280, 960)):
                try:
                    cfg = self.cam.create_still_configuration(
                        main={"size": taille, "format": "RGB888"}
                    )
                    if self.controles_verrouilles:
                        cfg["controls"] = dict(self.controles_verrouilles)
                    frame_bgr = self.cam.switch_mode_and_capture_array(cfg)[:, :, :3]
                    if self.apercu_actif:
                        petit_rgb = cv2.resize(frame_bgr[:, :, ::-1], APERCU)
                        self.derniere_surface = pygame.image.frombuffer(
                            petit_rgb.tobytes(), APERCU, "RGB"
                        )
                    else:
                        self.derniere_surface = None
                    return frame_bgr
                except Exception:
                    continue
            try:
                return self.cam.capture_array("main")[:, :, :3]
            except Exception:
                return None

    def image_apercu(self, scan_en_cours=False):
        if not self.apercu_actif or not self.ouverte or self.cam is None:
            return None
        if scan_en_cours:
            return self.derniere_surface
        self.lire_frame_bgr()
        return self.derniere_surface

    def capturer(self):
        if not self.apercu_actif:
            return None
        frame = self.lire_frame_bgr()
        if frame is None:
            return None
        os.makedirs(DOSSIER_IMAGES, exist_ok=True)
        chemin = os.path.join(
            DOSSIER_IMAGES, datetime.now().strftime("manuel_%Y%m%d_%H%M%S.jpg")
        )
        cv2.imwrite(chemin, frame)
        return chemin


# ======================================== SCANS : APPEL DES SCRIPTS EXTERNES
def lancer_script_scan(imprimante, camera, script, args_scan, stop_event, maj_etape,
                       message_ok, message_arret, prefixe_erreur):
    """Lance un script de scan dans un processus séparé et suit son avancement.

    Contrat commun à tous les scripts de scan (lame, puits, futurs scans) :
    - arguments --port, --dossier, et --skip-home --x --y --z si l'origine est faite ;
    - écrit ETAT_SCAN.json (X, Y, Z, etape, origine_faite), l'étape finale contient "terminé" ;
    - STOP.flag : arrêt simple, position conservée (origine_faite reste vrai) ;
    - URGENCE.flag ou SIGTERM : M410, origine_faite = False.
    L'IHM libère le port série et la caméra pendant le scan. Retourne le message de fin.
    """
    if not os.path.exists(script):
        return f"Script introuvable : {os.path.basename(script)}"
    if imprimante.simulation:
        return "Machine hors-ligne : scan impossible"

    for f in (STOP_FLAG_SCAN, URGENCE_FLAG_SCAN, ETAT_SCAN_FILE_IHM):
        try:
            os.remove(f)
        except OSError:
            pass

    camera.liberer()                      # le script ouvre lui-même la caméra
    port = imprimante.preter_port()       # le script ouvre lui-même le port série
    cmd = [sys.executable, script] + [str(a) for a in args_scan] + [
           "--port", port, "--dossier", DOSSIER_IMAGES]
    if imprimante.origine_faite:
        p = imprimante.position
        cmd += ["--skip-home", "--x", f"{p['X']:.3f}", "--y", f"{p['Y']:.3f}", "--z", f"{p['Z']:.3f}"]

    etat = {}
    proc = None
    try:
        with open(LOG_SCAN, "w", encoding="utf-8") as journal:
            proc = subprocess.Popen(cmd, cwd=DOSSIER_SCRIPTS, stdout=journal, stderr=subprocess.STDOUT)
            t_stop = None
            while proc.poll() is None:
                if stop_event.is_set():
                    if t_stop is None:          # arrêt demandé : le script fait M410 et s'arrête
                        t_stop = time.time()
                        open(STOP_FLAG_SCAN, "w").close()
                        maj_etape("Arrêt du scan en cours...")
                    elif time.time() - t_stop > 40:   # Stop simple : M400 + M114 côté script
                        proc.terminate()
                    if t_stop is not None and time.time() - t_stop > 50:
                        proc.kill()
                try:
                    with open(ETAT_SCAN_FILE_IHM, encoding="utf-8") as f:
                        etat = json.load(f)
                    for axe in ("X", "Y", "Z"):
                        if etat.get(axe) is not None:
                            imprimante.position[axe] = float(etat[axe])
                    if etat.get("etape") and t_stop is None:
                        maj_etape(str(etat["etape"]))
                except (OSError, ValueError):
                    pass
                time.sleep(0.25)
    finally:
        if proc is not None and proc.poll() is None:
            proc.kill()
        for f in (STOP_FLAG_SCAN, URGENCE_FLAG_SCAN):
            try:
                os.remove(f)
            except OSError:
                pass
        try:
            with open(ETAT_SCAN_FILE_IHM, encoding="utf-8") as f:
                etat = json.load(f)
        except (OSError, ValueError):
            pass
        imprimante.rendre_port(etat)      # reconnexion + resynchronisation G92

    etape = str(etat.get("etape", ""))
    if proc.returncode == 0 and "terminé" in etape:
        return message_ok
    if stop_event.is_set() or "Interrompu" in etape or "URGENCE" in etape:
        return message_arret
    derniere = ""
    try:
        with open(LOG_SCAN, encoding="utf-8", errors="ignore") as f:
            lignes = [l.strip() for l in f if l.strip()]
        derniere = lignes[-1] if lignes else ""
    except OSError:
        pass
    return f"{prefixe_erreur} : {(derniere or etape)[:45]}"


# ============================================================ GESTIONNAIRE GALERIE
def formater_date_dossier(nom_dossier):
    morceaux = nom_dossier.split("_")
    if len(morceaux) >= 2:
        try:
            dt = datetime.strptime(f"{morceaux[-2]}_{morceaux[-1]}", "%Y%m%d_%H%M%S")
            prefixe_info = ""
            if nom_dossier.startswith("Lame_"):
                tag = morceaux[1]
                prefixe_info = " (Lame entière)" if tag == "entiere" else f" ({tag})"
            return dt.strftime("%d/%m/%Y à %H:%M:%S") + prefixe_info
        except ValueError:
            pass
    return nom_dossier


def lister_sessions_par_categorie(prefixe):
    os.makedirs(DOSSIER_IMAGES, exist_ok=True)
    if prefixe == "MANUEL":
        fichiers = [
            f
            for f in os.listdir(DOSSIER_IMAGES)
            if f.lower().endswith((".jpg", ".jpeg", ".png"))
            and os.path.isfile(os.path.join(DOSSIER_IMAGES, f))
        ]
        if not fichiers:
            return []
        return [
            {
                "chemin": DOSSIER_IMAGES,
                "titre": "Captures manuelles (Onglet 1)",
                "nb_images": len(fichiers),
                "est_manuel": True,
            }
        ]

    sessions = []
    for nom in sorted(os.listdir(DOSSIER_IMAGES), reverse=True):
        chemin = os.path.join(DOSSIER_IMAGES, nom)
        if os.path.isdir(chemin) and nom.startswith(prefixe):
            nb = sum(
                1
                for f in os.listdir(chemin)
                if f.lower().endswith((".jpg", ".jpeg", ".png"))
            )
            sessions.append(
                {
                    "chemin": chemin,
                    "titre": formater_date_dossier(nom),
                    "nb_images": nb,
                    "est_manuel": False,
                }
            )
    return sessions


def lister_images_session(chemin_dossier):
    if not os.path.isdir(chemin_dossier):
        return []
    noms = [
        n
        for n in os.listdir(chemin_dossier)
        if n.lower().endswith((".jpg", ".jpeg", ".png"))
    ]
    prioritaires = [n for n in ("mosaique_apercu.jpg", "mosaique.jpg") if n in noms]
    autres = sorted([n for n in noms if n not in prioritaires])
    images = []
    for nom in prioritaires + autres:
        chemin_complet = os.path.join(chemin_dossier, nom)
        ts = os.path.getmtime(chemin_complet)
        heure_str = datetime.fromtimestamp(ts).strftime("%H:%M:%S")
        date_str = datetime.fromtimestamp(ts).strftime("%d/%m %H:%M:%S")
        images.append(
            {
                "nom": nom,
                "chemin": chemin_complet,
                "heure": heure_str,
                "date_heure": date_str,
            }
        )
    return images


def charger_miniature(chemin_image):
    try:
        surf = pygame.image.load(chemin_image)
        # garder les proportions (avant : l'image était étirée pour remplir le cadre)
        w, h = surf.get_size()
        f = min(APERCU_GALERIE[0] / w, APERCU_GALERIE[1] / h)
        petit = pygame.transform.smoothscale(surf, (max(1, int(w * f)), max(1, int(h * f))))
        cadre = pygame.Surface(APERCU_GALERIE)
        cadre.fill((30, 30, 30))
        cadre.blit(petit, ((APERCU_GALERIE[0] - petit.get_width()) // 2,
                           (APERCU_GALERIE[1] - petit.get_height()) // 2))
        return cadre
    except Exception:
        return None


# ============================================================ COMPOSANTS TACTILES
class BoutonTactile:
    def __init__(
        self,
        rect,
        texte,
        couleur_active,
        fond=BG_CARD,
        txt_col=TXT_DARK,
        rayon=10,
        sous_texte="",
    ):
        self.rect = pygame.Rect(rect)
        self.texte = texte
        self.sous_texte = sous_texte
        self.couleur_actif = couleur_active
        self.fond = fond
        self.txt_col = txt_col
        self.rayon = rayon
        self.appui = 0
        self.maintenu = False

    def dessiner(self, ecran, police, f_sub=None, actif=False):
        if (
            self.maintenu
            and (pygame.time.get_ticks() - self.appui > 300)
            and not pygame.mouse.get_pressed()[0]
        ):
            self.maintenu = False

        enfonce = self.maintenu or (pygame.time.get_ticks() - self.appui < 160)
        est_actif = actif or enfonce

        if not est_actif:
            pygame.draw.rect(
                ecran, (203, 213, 225), self.rect.move(0, 3), border_radius=self.rayon
            )

        draw_rect = self.rect.move(0, 2) if enfonce else self.rect
        fond = self.couleur_actif if est_actif else self.fond
        bord = self.couleur_actif if est_actif else BORDER

        pygame.draw.rect(ecran, fond, draw_rect, border_radius=self.rayon)
        pygame.draw.rect(ecran, bord, draw_rect, width=2, border_radius=self.rayon)

        col_texte = (255, 255, 255) if est_actif else self.txt_col
        if self.sous_texte and f_sub:
            lbl1 = police.render(self.texte, True, col_texte)
            lbl2 = f_sub.render(
                self.sous_texte, True, col_texte if est_actif else TXT_MUTED
            )
            ecran.blit(
                lbl1, lbl1.get_rect(center=(draw_rect.centerx, draw_rect.centery - 8))
            )
            ecran.blit(
                lbl2, lbl2.get_rect(center=(draw_rect.centerx, draw_rect.centery + 10))
            )
        else:
            lbl = police.render(self.texte, True, col_texte)
            ecran.blit(lbl, lbl.get_rect(center=draw_rect.center))

    def touche(self, pos):
        if self.rect.inflate(14, 14).collidepoint(pos):
            self.appui = pygame.time.get_ticks()
            self.maintenu = True
            return True
        return False


def dessiner_jauge_lineaire(ecran, rect, axe, valeur, f_bold, f_small):
    mini, maxi = LIMITES[axe]
    ecran.blit(f_bold.render(f"{axe} :", True, TXT_DARK), (rect.x, rect.y))
    lbl_val = f_small.render(
        f"{valeur:.1f} / {int(maxi)} mm", True, TEAL if axe == "Z" else BLUE
    )
    ecran.blit(lbl_val, lbl_val.get_rect(topright=(rect.right, rect.y)))

    piste = pygame.Rect(rect.x, rect.y + 16, rect.w, 8)
    pygame.draw.rect(ecran, BG_SUB, piste, border_radius=4)
    ratio = max(0.0, min(1.0, (valeur - mini) / (maxi - mini)))
    rempli_w = int(piste.w * ratio)
    if rempli_w > 0:
        pygame.draw.rect(
            ecran,
            TEAL if axe == "Z" else BLUE,
            (piste.x, piste.y, rempli_w, piste.h),
            border_radius=4,
        )

    cx, cy = piste.x + rempli_w, piste.centery
    pygame.gfxdraw.filled_circle(ecran, cx, cy, 5, (255, 255, 255))
    pygame.gfxdraw.aacircle(ecran, cx, cy, 5, TXT_DARK)


def dessiner_cadran_rotation(ecran, rect, angle_deg, f_small):
    angle_mod = angle_deg % 360.0
    ecran.blit(f_small.render("Rot E :", True, TXT_DARK), (rect.x, rect.y))
    lbl_ang = f_small.render(f"{angle_mod:.0f}°", True, AMBER)
    ecran.blit(lbl_ang, lbl_ang.get_rect(topright=(rect.right, rect.y)))

    cx = rect.centerx
    cy = rect.y + 26
    rayon = 14
    pygame.gfxdraw.filled_circle(ecran, cx, cy, rayon, BG_SUB)
    pygame.gfxdraw.aacircle(ecran, cx, cy, rayon, BORDER)

    rad = math.radians(angle_mod - 90)
    px = int(cx + (rayon - 2) * math.cos(rad))
    py = int(cy + (rayon - 2) * math.sin(rad))
    pygame.draw.line(ecran, AMBER, (cx, cy), (px, py), 2)
    pygame.gfxdraw.filled_circle(ecran, px, py, 3, AMBER)
    pygame.gfxdraw.filled_circle(ecran, cx, cy, 2, TXT_DARK)


def dessiner_plaque(ecran, rect, nb_puits, l0, c0, nl, nc, etape_txt, f_small):
    """Plan de la plaque : puits choisis en bleu, faits en vert, puits en cours en orange."""
    nl_max, nc_max = PLAQUES_IHM[nb_puits]
    pygame.draw.rect(ecran, BG_APP, rect, border_radius=8)
    zone = pygame.Rect(rect.x + 20, rect.y + 16, rect.w - 28, rect.h - 36)
    pas = min(zone.w / nc_max, zone.h / nl_max)
    r = max(2, int(pas * 0.4))
    x0 = zone.x + (zone.w - pas * nc_max) / 2
    y0 = zone.y + (zone.h - pas * nl_max) / 2
    ordre = [(l, c) for l in range(l0, l0 + nl) for c in range(c0, c0 + nc)]
    m = re.search(r"Puit_([A-H])(\d+)", etape_txt or "")
    en_cours = (LETTRES_PUITS.index(m.group(1)), int(m.group(2)) - 1) if m else None
    faits = set(ordre[: ordre.index(en_cours)]) if en_cours in ordre else set()
    for l in range(nl_max):
        for c in range(nc_max):
            centre = (int(x0 + (c + 0.5) * pas), int(y0 + (l + 0.5) * pas))
            if (l, c) == en_cours:
                pygame.draw.circle(ecran, AMBER, centre, r)
            elif (l, c) in faits:
                pygame.draw.circle(ecran, TEAL, centre, r)
            elif l0 <= l < l0 + nl and c0 <= c < c0 + nc:
                pygame.draw.circle(ecran, BLUE, centre, r)
            else:
                pygame.draw.circle(ecran, BORDER, centre, r, width=1)
    for l in range(nl_max):
        lbl = f_small.render(LETTRES_PUITS[l], True, TXT_MUTED)
        ecran.blit(lbl, lbl.get_rect(center=(rect.x + 10, int(y0 + (l + 0.5) * pas))))
    premier = f"{LETTRES_PUITS[l0]}{c0 + 1}"
    dernier = f"{LETTRES_PUITS[l0 + nl - 1]}{c0 + nc}"
    lbl = f_small.render(f"{premier} → {dernier} : {nl * nc} puits", True, BLUE)
    ecran.blit(lbl, lbl.get_rect(center=(rect.centerx, rect.bottom - 10)))


def dessiner_lame(ecran, rect, c_deb, n_col, etape_txt, f_small):
    """Carte des 16 x 10 tuiles de la lame : zone choisie en bleu, tuiles prises en vert."""
    n_tot, n_lig = LAME_COLONNES_PAR_COUPES[5], LAME_NB_LIGNES_Y
    pygame.draw.rect(ecran, BG_APP, rect, border_radius=8)
    zone = pygame.Rect(rect.x + 8, rect.y + 20, rect.w - 16, rect.h - 40)
    pw, ph = zone.w / n_tot, zone.h / n_lig
    m = re.search(r"Tuile (\d+)/(\d+)", etape_txt or "")
    faites = int(m.group(1)) - 1 if m else 0          # la tuile n est en cours
    for c in range(n_tot):
        for l in range(n_lig):
            ligne_ecran = n_lig - 1 - l                     # 1re ligne (Y le plus petit) en bas
            cel = pygame.Rect(int(zone.x + c * pw) + 1, int(zone.y + ligne_ecran * ph) + 1,
                              max(1, int(pw) - 2), max(1, int(ph) - 2))
            dans = c_deb <= c < c_deb + n_col
            k = l * n_col + (c - c_deb)                    # ordre de prise : ligne par ligne
            if dans and m and k < faites:
                coul = TEAL
            elif dans and m and k == faites:
                coul = AMBER
            elif dans:
                coul = BLUE_LIGHT
            else:
                coul = BG_SUB
            pygame.draw.rect(ecran, coul, cel)
            if dans and not (m and k <= faites):
                pygame.draw.rect(ecran, BLUE, cel, width=1)
    for s_ in range(1, 6):                                 # repères des 5 souris (3 colonnes chacune)
        x = int(zone.x + (s_ - 1) * 3 * pw + (2.0 if s_ == 5 else 1.5) * pw)
        lbl = f_small.render(f"Z{s_}", True, TXT_MUTED)
        ecran.blit(lbl, lbl.get_rect(center=(x, rect.y + 10)))
    texte = f"Tuiles prises : {faites}/{n_col * n_lig}" if m else "Zone scannée en bleu (vue de dessus)"
    lbl = f_small.render(texte, True, TEAL if m else TXT_MUTED)
    ecran.blit(lbl, lbl.get_rect(center=(rect.centerx, rect.bottom - 10)))


def dessiner_mouvement_tete(ecran, rect, pos_x, pos_y, pos_z, f_small):
    pygame.draw.rect(ecran, BG_APP, rect, border_radius=8)
    pygame.draw.rect(ecran, BORDER, rect, width=1, border_radius=8)

    marge = 8
    cote = rect.h - 24
    plateau = pygame.Rect(rect.x + marge, rect.y + marge, cote, cote)
    pygame.draw.rect(ecran, BG_CARD, plateau, border_radius=4)
    pygame.draw.rect(ecran, BORDER, plateau, width=1, border_radius=4)

    for k in (0.25, 0.5, 0.75):
        gx = plateau.x + int(plateau.w * k)
        gy = plateau.y + int(plateau.h * k)
        pygame.draw.line(ecran, BG_SUB, (gx, plateau.y + 1), (gx, plateau.bottom - 1), 1)
        pygame.draw.line(ecran, BG_SUB, (plateau.x + 1, gy), (plateau.right - 1, gy), 1)

    rx = plateau.x + int(
        (max(0.0, min(LIMITES["X"][1], pos_x)) / LIMITES["X"][1]) * plateau.w
    )
    ry = plateau.bottom - int(
        (max(0.0, min(LIMITES["Y"][1], pos_y)) / LIMITES["Y"][1]) * plateau.h
    )
    pygame.draw.line(ecran, BLUE, (rx, plateau.y), (rx, plateau.bottom), 1)
    pygame.draw.line(ecran, BLUE, (plateau.x, ry), (plateau.right, ry), 1)
    pygame.gfxdraw.filled_circle(ecran, rx, ry, 5, BLUE)
    pygame.gfxdraw.aacircle(ecran, rx, ry, 5, TXT_DARK)

    col_z = pygame.Rect(plateau.right + 10, plateau.y, 10, cote)
    pygame.draw.rect(ecran, BG_CARD, col_z, border_radius=4)
    pygame.draw.rect(ecran, BORDER, col_z, width=1, border_radius=4)

    zy = col_z.bottom - int(
        (max(0.0, min(LIMITES["Z"][1], pos_z)) / LIMITES["Z"][1]) * col_z.h
    )
    pygame.draw.rect(ecran, TEAL, (col_z.x - 2, zy - 3, col_z.w + 4, 6), border_radius=2)

    lbl = f_small.render(f"X:{int(pos_x)} Y:{int(pos_y)} Z:{int(pos_z)}", True, TXT_DARK)
    ecran.blit(lbl, (rect.x + marge, rect.bottom - 15))


# ======================================================================= MAIN
def ecran_demarrage(ecran, travail, duree_min=2.0):
    """Écran d'accueil animé pendant le chargement. travail(etape) tourne dans un thread ;
    le dessin reste sur le thread principal pour que l'animation soit fluide."""
    f_logo = pygame.font.SysFont("DejaVu Sans", 46, bold=True)
    f_sous = pygame.font.SysFont("DejaVu Sans", 16)
    f_etape = pygame.font.SysFont("DejaVu Sans", 13)
    etat = {"texte": "Démarrage...", "fini": False, "resultat": None, "erreur": None}

    def maj(texte):
        etat["texte"] = texte

    def tache():
        try:
            etat["resultat"] = travail(maj)
        except BaseException as e:      # remonté au thread principal
            etat["erreur"] = e
        etat["fini"] = True

    threading.Thread(target=tache, daemon=True).start()
    horloge = pygame.time.Clock()
    t0 = time.time()
    centre = (LARGEUR // 2, 250)
    while not (etat["fini"] and time.time() - t0 >= duree_min):
        for ev in pygame.event.get():
            pass                        # on vide la file : la fenêtre reste réactive
        t = time.time() - t0
        ecran.fill(BG_APP)

        # Titre qui apparaît en fondu
        alpha = min(255, int(255 * t / 0.8))
        logo = f_logo.render("EnderScope", True, TXT_DARK)
        logo.set_alpha(alpha)
        ecran.blit(logo, logo.get_rect(center=(LARGEUR // 2, 110)))
        sous = f_sous.render("Microscope automatisé", True, TXT_MUTED)
        sous.set_alpha(alpha)
        ecran.blit(sous, sous.get_rect(center=(LARGEUR // 2, 155)))

        # Anneau qui tourne + objectif qui « respire »
        pygame.draw.circle(ecran, BG_SUB, centre, 44, width=6)
        debut = t * 4.0
        for k in range(14):
            a = debut + k * 0.13
            x = centre[0] + 44 * math.cos(a)
            y = centre[1] + 44 * math.sin(a)
            pygame.draw.circle(ecran, BLUE, (int(x), int(y)), 3 + k // 4)
        r_obj = int(16 + 4 * math.sin(t * 3.0))
        pygame.draw.circle(ecran, TEAL, centre, r_obj)
        pygame.draw.circle(ecran, BG_CARD, centre, max(4, r_obj - 9))

        # Barre de progression qui glisse
        barre = pygame.Rect(250, 340, 300, 8)
        pygame.draw.rect(ecran, BG_SUB, barre, border_radius=4)
        pos = (t * 0.7) % 1.0
        x0 = barre.x + int((barre.w + 90) * pos) - 90
        seg = pygame.Rect(x0, barre.y, 90, barre.h).clip(barre)
        if seg.w > 0:
            pygame.draw.rect(ecran, BLUE, seg, border_radius=4)

        lbl = f_etape.render(etat["texte"], True, TXT_MUTED)
        ecran.blit(lbl, lbl.get_rect(center=(LARGEUR // 2, 372)))
        pygame.display.flip()
        horloge.tick(30)

    if etat["erreur"] is not None:
        raise etat["erreur"]
    return etat["resultat"]


def confirmer_quitter_dessin(ecran, btn_annuler, btn_ok, f_titre, f_btn, f_small, scan_actif):
    """Fenêtre de confirmation par-dessus l'écran courant."""
    voile = pygame.Surface((LARGEUR, HAUTEUR), pygame.SRCALPHA)
    voile.fill((15, 23, 42, 150))
    ecran.blit(voile, (0, 0))
    boite = pygame.Rect(170, 120, 460, 230)
    pygame.draw.rect(ecran, BG_CARD, boite, border_radius=14)
    pygame.draw.rect(ecran, BORDER, boite, width=1, border_radius=14)
    titre = f_titre.render("Quitter EnderScope ?", True, TXT_DARK)
    ecran.blit(titre, titre.get_rect(center=(LARGEUR // 2, 160)))
    if scan_actif:
        lignes = ["Un scan est en cours : il sera arrêté.", "La position de la tête est conservée."]
        couleur = RED
    else:
        lignes = ["Voulez-vous vraiment quitter l'application ?", "La tête restera à sa place."]
        couleur = TXT_MUTED
    for i, l in enumerate(lignes):
        lbl = f_small.render(l, True, couleur)
        ecran.blit(lbl, lbl.get_rect(center=(LARGEUR // 2, 200 + i * 22)))
    btn_annuler.dessiner(ecran, f_btn)
    btn_ok.dessiner(ecran, f_btn)


def ecran_fermeture(ecran):
    f = pygame.font.SysFont("DejaVu Sans", 18, bold=True)
    ecran.fill(BG_APP)
    lbl = f.render("EnderScope se ferme...", True, TXT_MUTED)
    ecran.blit(lbl, lbl.get_rect(center=(LARGEUR // 2, HAUTEUR // 2)))
    pygame.display.flip()


def main():
    pygame.init()
    ecran = pygame.display.set_mode((LARGEUR, HAUTEUR), pygame.FULLSCREEN)
    pygame.event.set_grab(True)
    pygame.display.set_caption("EnderScope Tactile 7\"")

    f_titre = pygame.font.SysFont("DejaVu Sans", 17, bold=True)
    f_sec = pygame.font.SysFont("DejaVu Sans", 14, bold=True)
    f_btn = pygame.font.SysFont("DejaVu Sans", 13, bold=True)
    f_small = pygame.font.SysFont("DejaVu Sans", 11)

    def demarrage(etape):
        charger_modules(etape)
        etape("Connexion à l'Ender 3...")
        imp = Imprimante(PORT_ENDER, BAUD)
        etape("Préparation de l'interface...")
        return imp, CameraPartagee()

    imprimante, camera = ecran_demarrage(ecran, demarrage)

    confirm_quitter = False
    btn_quit_annuler = BoutonTactile((200, 272, 190, 54), "Annuler", BLUE)
    btn_quit_ok = BoutonTactile(
        (410, 272, 190, 54), "Quitter", RED, fond=RED, txt_col=(255, 255, 255)
    )

    thread_scan_actif = None
    scan_stop_event = threading.Event()
    debut_scan_ts = 0.0
    dernier_clic_ts = 0
    etape_scan_en_cours = ""
    message_fin_thread = None
    doigt_actif = False

    # Barre supérieure
    onglet_actif = "PILOTAGE"
    btn_tab_pilotage = BoutonTactile((122, 6, 132, 44), "1. Pilotage", BLUE)
    btn_tab_scan = BoutonTactile((260, 6, 122, 44), "2. Scan", BLUE)
    btn_tab_galerie = BoutonTactile((388, 6, 132, 44), "3. Galerie", TEAL)
    btn_urgence = BoutonTactile(
        (528, 6, 180, 44), "ARRÊT URGENCE", RED, fond=RED, txt_col=(255, 255, 255)
    )
    btn_quitter = BoutonTactile((714, 6, 76, 44), "Quitter", BORDER, fond=BG_CARD)

    # Onglet 1 : Croix X/Y + Z+/Z- + E-/E+
    btn_yp = BoutonTactile((88, 212, 64, 54), "Y+", BLUE)
    btn_ym = BoutonTactile((88, 328, 64, 54), "Y-", BLUE)
    btn_xm = BoutonTactile((18, 270, 64, 54), "X-", BLUE)
    btn_xp = BoutonTactile((158, 270, 64, 54), "X+", BLUE)

    btn_zp = BoutonTactile((240, 212, 124, 54), "Z+ Haut", TEAL)
    btn_zm = BoutonTactile((240, 270, 124, 54), "Z- Bas", TEAL)
    btn_em = BoutonTactile((240, 328, 59, 54), "E-", AMBER)
    btn_ep = BoutonTactile((305, 328, 59, 54), "E+", AMBER)

    btn_home = BoutonTactile((18, 394, 114, 48), "Home G28", AMBER)
    pas_valeurs = [0.05, 0.5, 1.0, 10.0]
    pas_actuel = 1.0
    btns_pas = {
        val: BoutonTactile((142 + i * 56, 394, 50, 48), f"{val}", BLUE)
        for i, val in enumerate(pas_valeurs)
    }

    boutons_jog = [
        (btn_xp, "X", 1),
        (btn_xm, "X", -1),
        (btn_yp, "Y", 1),
        (btn_ym, "Y", -1),
        (btn_zp, "Z", 1),
        (btn_zm, "Z", -1),
        (btn_ep, "E", 15.0),
        (btn_em, "E", -15.0),
    ]

    # Onglet 1 : Aperçu Caméra + Bandeau dédié Score de netteté
    zone_cam = pygame.Rect(406, 94, APERCU[0], APERCU[1])
    zone_nettete_bar = pygame.Rect(406, 339, APERCU[0], 25)
    btn_cam_toggle = BoutonTactile((406, 370, 175, 64), "Activer Caméra", BLUE)
    btn_capturer = BoutonTactile((591, 370, 175, 64), "Prendre Photo", TEAL)

    # Onglet 2 : Lanceur de Scan
    types_scan = [
        ("Plaque 6 puits (2×3)", "puits", 6),
        ("Plaque 24 puits (4×6)", "puits", 24),
        ("Plaque 96 puits (8×12)", "puits", 96),
        ("Personnalisé (puits)", "perso", None),
        ("Lame de microscope", "lame", None),
    ]
    idx_type = 1
    liste_types_ouverte = False
    btn_type_scan = BoutonTactile((24, 102, 345, 52), "", BLUE)
    btns_types = [
        BoutonTactile((24, 162 + i * 56, 345, 50), nom, BLUE)
        for i, (nom, _, _) in enumerate(types_scan)
    ]
    # Personnalisé : modèle de plaque, puits de départ, nombre de lignes et colonnes
    perso_modele = 96
    perso_l0, perso_c0, perso_nl, perso_nc = 0, 0, 2, 4
    btns_modele = {m: BoutonTactile((112 + i * 86, 162, 80, 40), f"{m}", BLUE)
                   for i, m in enumerate((6, 24, 96))}

    def bouton_pm(x, y, signe):
        return BoutonTactile((x, y, 40, 40), signe, BLUE)

    btn_l0_m, btn_l0_p = bouton_pm(112, 210, "-"), bouton_pm(192, 210, "+")
    btn_c0_m, btn_c0_p = bouton_pm(240, 210, "-"), bouton_pm(320, 210, "+")
    btn_nl_m, btn_nl_p = bouton_pm(112, 258, "-"), bouton_pm(192, 258, "+")
    btn_nc_m, btn_nc_p = bouton_pm(240, 258, "-"), bouton_pm(320, 258, "+")
    btns_perso = [btn_l0_m, btn_l0_p, btn_c0_m, btn_c0_p, btn_nl_m, btn_nl_p, btn_nc_m, btn_nc_p]
    # Lame : souris choisies (zone continue) ou lame entière
    souris_choisies = {1}
    btns_souris = {k: BoutonTactile((96 + (k - 1) * 55, 162, 49, 46), f"{k}", BLUE)
                   for k in (1, 2, 3, 4, 5)}
    btn_lame_entiere = BoutonTactile((24, 214, 345, 40), "Lame entière (les 5 zones)", BLUE)
    # Galerie : refaire la mosaïque d'un scan lame existant
    btn_reassembler = BoutonTactile((617, 392, 155, 44), "Refaire mosaïque", TEAL)
    thread_assemblage = None
    galerie_a_rafraichir = False

    cycles = 2
    intervalle = 15
    btn_cyc_m = BoutonTactile((430, 145, 64, 58), "-", BLUE)
    btn_cyc_p = BoutonTactile((696, 145, 64, 58), "+", BLUE)
    btn_int_m = BoutonTactile((430, 240, 64, 58), "-", BLUE)
    btn_int_p = BoutonTactile((696, 240, 64, 58), "+", BLUE)

    btn_lancer_script = BoutonTactile(
        (430, 326, 330, 62),
        "Démarrer le Scan",
        TEAL,
        fond=TEAL,
        txt_col=(255, 255, 255),
    )
    btn_stopper_script = BoutonTactile((430, 396, 330, 46), "Arrêter le Scan", RED)

    # Onglet 3 : Galerie + Suppression sécurisée
    categories_galerie = [
        ("Plaque 6 puits", "Scan_Puits_6_"),
        ("Plaque 24 puits", "Scan_Puits_24_"),
        ("Plaque 96 puits", "Scan_Puits_96_"),
        ("Lames de microscope", "Lame_"),
        ("Photos manuelles", "MANUEL"),
    ]
    galerie_niveau = "CATEGORIES"
    galerie_cat_nom = ""
    galerie_cat_prefixe = ""
    galerie_sessions = []
    galerie_offset_sessions = 0
    galerie_session_courante = None
    galerie_images = []
    galerie_offset_images = 0
    galerie_idx_selection = 0
    galerie_miniature = None
    confirm_suppr_session_idx = -1
    confirm_suppr_image = False

    btns_gal_cats = [
        BoutonTactile((24 + (i % 2) * 382, 112 + (i // 2) * 105, 368, 86), nom, BLUE)
        for i, (nom, _) in enumerate(categories_galerie)
    ]
    btn_gal_retour = BoutonTactile((20, 72, 115, 38), "← Retour", AMBER)
    btn_gal_haut = BoutonTactile((356, 118, 76, 140), "▲", BLUE)
    btn_gal_bas = BoutonTactile((356, 278, 76, 140), "▼", BLUE)
    # Flèches de défilement de la liste des dossiers (sessions)
    btn_sess_haut = BoutonTactile((690, 118, 86, 140), "▲", BLUE)
    btn_sess_bas = BoutonTactile((690, 288, 86, 140), "▼", BLUE)
    NB_SESSIONS_PAGE = 5
    NB_IMAGES_PAGE = 7
    btn_suppr_image = BoutonTactile(
        (452, 392, 320, 44), "Supprimer cette image", RED, fond=BG_CARD, txt_col=RED
    )

    rects_sessions = [pygame.Rect(20, 118 + i * 62, 528, 54) for i in range(5)]
    rects_suppr_sessions = [pygame.Rect(556, 118 + i * 62, 120, 54) for i in range(5)]
    rects_lignes_tab = [pygame.Rect(20, 148 + i * 40, 328, 36) for i in range(7)]
    zone_apercu_gal = pygame.Rect(452, 118, APERCU_GALERIE[0], APERCU_GALERIE[1])

    tous_les_boutons = (
        [
            btn_tab_pilotage,
            btn_tab_scan,
            btn_tab_galerie,
            btn_urgence,
            btn_quitter,
            btn_yp,
            btn_ym,
            btn_xm,
            btn_xp,
            btn_zp,
            btn_zm,
            btn_em,
            btn_ep,
            btn_home,
            btn_cam_toggle,
            btn_capturer,
            btn_cyc_m,
            btn_cyc_p,
            btn_int_m,
            btn_int_p,
            btn_type_scan,
            btn_lame_entiere,
            btn_reassembler,
            btn_lancer_script,
            btn_stopper_script,
            btn_gal_retour,
            btn_gal_haut,
            btn_gal_bas,
            btn_sess_haut,
            btn_sess_bas,
            btn_suppr_image,
        ]
        + list(btns_pas.values())
        + btns_types
        + list(btns_modele.values())
        + btns_perso
        + list(btns_souris.values())
        + btns_gal_cats
    )

    message_ecran = "Prêt — Appuyez sur Home G28 pour activer le pilotage manuel"
    horloge = pygame.time.Clock()
    en_marche = True

    def relacher_tous_boutons():
        for b in tous_les_boutons:
            b.maintenu = False

    def est_scan_en_cours():
        return thread_scan_actif is not None and thread_scan_actif.is_alive()

    def assemblage_en_cours():
        return thread_assemblage is not None and thread_assemblage.is_alive()

    def zone_souris():
        """(première souris, nombre de souris) ; la zone est continue : 1 et 3 => 1 à 3."""
        return min(souris_choisies), max(souris_choisies) - min(souris_choisies) + 1

    def colonnes_lame():
        """(colonne de début, nombre de colonnes) sur les 16 colonnes de la lame.
        5 souris de 3 colonnes ; la souris 5 prend aussi la 16e colonne (bord de la lame)."""
        prem, nb = zone_souris()
        der = prem + nb - 1
        debut = 3 * (prem - 1)
        fin = LAME_COLONNES_PAR_COUPES[5] if der == 5 else 3 * der
        return debut, fin - debut

    def borner_perso():
        nonlocal perso_l0, perso_c0, perso_nl, perso_nc
        nl_max, nc_max = PLAQUES_IHM[perso_modele]
        perso_l0 = max(0, min(nl_max - 1, perso_l0))
        perso_c0 = max(0, min(nc_max - 1, perso_c0))
        perso_nl = max(1, min(nl_max - perso_l0, perso_nl))
        perso_nc = max(1, min(nc_max - perso_c0, perso_nc))

    def executer_assemblage_thread(dossier):
        nonlocal message_fin_thread, galerie_a_rafraichir
        try:
            res = subprocess.run(
                [sys.executable, SCRIPT_LAME, "--assembler-seulement", dossier],
                cwd=DOSSIER_SCRIPTS, capture_output=True, text=True, timeout=3600,
            )
            if res.returncode == 0:
                message_fin_thread = "Mosaïque refaite"
                galerie_a_rafraichir = True
            else:
                lignes = [l for l in (res.stdout + res.stderr).splitlines() if l.strip()]
                message_fin_thread = f"Erreur assemblage : {(lignes[-1] if lignes else '?')[:40]}"
        except Exception as err:
            message_fin_thread = f"Erreur assemblage : {str(err)[:40]}"

    # ======================================== WORKER 1 : PLAQUES À PUITS (script scan_puits.py)
    def executer_scan_puits_thread(args_puits):
        nonlocal etape_scan_en_cours, message_fin_thread
        imprimante.en_mouvement = True

        def maj_etape(txt):
            nonlocal etape_scan_en_cours
            etape_scan_en_cours = txt

        try:
            message_fin_thread = lancer_script_scan(
                imprimante, camera, SCRIPT_PUITS,
                args_puits,
                scan_stop_event, maj_etape,
                "Scan puits terminé — Position synchronisée", "Scan arrêté par l'utilisateur",
                "Erreur scan puits",
            )
        except Exception as err:
            message_fin_thread = f"Erreur scan : {str(err)[:45]}"
        finally:
            imprimante.en_mouvement = False
            etape_scan_en_cours = ""

    # ======================================== WORKER 2 : LAME (script scan_lame_stitching.py)
    def executer_scan_lame_thread(nb_coupes, premiere_souris=1):
        nonlocal etape_scan_en_cours, message_fin_thread
        imprimante.en_mouvement = True

        def maj_etape(txt):
            nonlocal etape_scan_en_cours
            etape_scan_en_cours = txt

        try:
            nb = max(1, min(5, int(nb_coupes)))
            message_fin_thread = lancer_script_scan(
                imprimante, camera, SCRIPT_LAME,
                ["--images", nb, "--premiere-souris", premiere_souris], scan_stop_event, maj_etape,
                "Scan lame et mosaïque terminés !", "Scan lame arrêté par l'utilisateur",
                "Erreur scan lame",
            )
            if message_fin_thread == "Scan lame et mosaïque terminés !":
                memoriser_duree_lame()          # pour l'estimation de temps des prochains scans
        except Exception as err:
            message_fin_thread = f"Erreur scan lame : {str(err)[:42]}"
        finally:
            imprimante.en_mouvement = False
            etape_scan_en_cours = ""

    def selectionner_image_galerie(idx):
        nonlocal galerie_idx_selection, galerie_miniature, confirm_suppr_image
        confirm_suppr_image = False
        if 0 <= idx < len(galerie_images):
            galerie_idx_selection = idx
            galerie_miniature = charger_miniature(galerie_images[idx]["chemin"])
        else:
            galerie_idx_selection = -1
            galerie_miniature = None

    def ouvrir_categorie_galerie(nom_cat, prefixe):
        nonlocal galerie_niveau, galerie_cat_nom, galerie_cat_prefixe
        nonlocal galerie_sessions, galerie_offset_sessions, confirm_suppr_session_idx
        galerie_cat_nom = nom_cat
        galerie_cat_prefixe = prefixe
        galerie_sessions = lister_sessions_par_categorie(prefixe)
        galerie_offset_sessions = 0
        confirm_suppr_session_idx = -1
        if prefixe == "MANUEL" and len(galerie_sessions) == 1:
            ouvrir_session_galerie(galerie_sessions[0])
        else:
            galerie_niveau = "SESSIONS"

    def ouvrir_session_galerie(session_dict):
        nonlocal galerie_niveau, galerie_session_courante, galerie_images, galerie_offset_images
        galerie_session_courante = session_dict
        galerie_images = lister_images_session(session_dict["chemin"])
        galerie_offset_images = 0
        galerie_niveau = "TABLEAU"
        selectionner_image_galerie(0 if galerie_images else -1)

    def lancer_scan():
        nonlocal thread_scan_actif, debut_scan_ts, message_ecran, etape_scan_en_cours
        if est_scan_en_cours():
            return
        if imprimante.urgence_active:
            message_ecran = "Après arrêt d'urgence : faites Home G28 avant un scan"
            return

        if assemblage_en_cours():
            message_ecran = "Attendez la fin de l'assemblage en cours"
            return

        scan_stop_event.clear()
        debut_scan_ts = time.time()
        nom_sup, type_scan, nb_puits = types_scan[idx_type]

        if type_scan in ("puits", "perso"):
            args_puits = ["--puits", nb_puits, "--cycles", cycles, "--intervalle", intervalle]
            if type_scan == "perso":
                depart = f"{LETTRES_PUITS[perso_l0]}{perso_c0 + 1}"
                args_puits = ["--puits", perso_modele, "--cycles", cycles, "--intervalle", intervalle,
                              "--depart", depart, "--lignes", perso_nl, "--colonnes", perso_nc]
                nom_sup = f"Plaque {perso_modele}, {depart} ({perso_nl}×{perso_nc})"
            etape_scan_en_cours = "Démarrage instantané..."
            message_ecran = f"Scan lancé : {nom_sup}"
            thread_scan_actif = threading.Thread(
                target=executer_scan_puits_thread, args=(args_puits,), daemon=True,
            )
            thread_scan_actif.start()
        else:
            prem, nb = zone_souris()
            if nb >= 5:
                lib_lame = "Lame entière"
            elif nb == 1:
                lib_lame = f"Zone {prem}"
            else:
                lib_lame = f"Zones {prem} à {prem + nb - 1}"
            etape_scan_en_cours = f"Démarrage instantané ({lib_lame})..."
            message_ecran = f"Stitching lancé : {lib_lame}"
            thread_scan_actif = threading.Thread(
                target=executer_scan_lame_thread, args=(nb, prem), daemon=True,
            )
            thread_scan_actif.start()

    def executer_appui(pos):
        nonlocal onglet_actif, pas_actuel, idx_type, cycles, intervalle, liste_types_ouverte
        nonlocal perso_modele, perso_l0, perso_c0, perso_nl, perso_nc, souris_choisies
        nonlocal thread_assemblage
        nonlocal message_ecran, en_marche, dernier_clic_ts, etape_scan_en_cours
        nonlocal confirm_quitter
        nonlocal galerie_niveau, galerie_sessions, galerie_offset_sessions, galerie_images, galerie_offset_images
        nonlocal galerie_miniature, confirm_suppr_session_idx, confirm_suppr_image

        maintenant = pygame.time.get_ticks()
        if maintenant - dernier_clic_ts < 140:
            return
        dernier_clic_ts = maintenant

        if confirm_quitter:                 # fenêtre de confirmation ouverte : rien d'autre
            if btn_quit_ok.touche(pos):
                scan_stop_event.set()
                en_marche = False
            elif btn_quit_annuler.touche(pos):
                confirm_quitter = False
            return

        if btn_urgence.touche(pos):
            imprimante.arret_urgence()        # URGENCE.flag d'abord, avant le STOP.flag du suivi
            scan_stop_event.set()
            etape_scan_en_cours = ""
            onglet_actif = "PILOTAGE"
            galerie_miniature = None
            message_ecran = "ARRÊT D'URGENCE — Mouvements manuels possibles, puis Home G28"
            return

        if btn_quitter.touche(pos):
            confirm_quitter = True
            return

        if btn_tab_pilotage.touche(pos):
            onglet_actif = "PILOTAGE"
            galerie_miniature = None
            return
        if imprimante.urgence_active and (
            btn_tab_scan.touche(pos) or btn_tab_galerie.touche(pos)
        ):
            onglet_actif = "PILOTAGE"
            message_ecran = "Arrêt d'urgence : seuls Home et les mouvements manuels"
            return
        if btn_tab_scan.touche(pos):
            onglet_actif = "SCAN"
            galerie_miniature = None
            return
        if btn_tab_galerie.touche(pos):
            onglet_actif = "GALERIE"
            galerie_niveau = "CATEGORIES"
            galerie_miniature = None
            confirm_suppr_session_idx = -1
            confirm_suppr_image = False
            return

        en_cours = est_scan_en_cours()

        if onglet_actif == "PILOTAGE":
            for val, btn in btns_pas.items():
                if btn.touche(pos):
                    pas_actuel = val
                    return
            if not en_cours:
                if btn_home.touche(pos):
                    imprimante.home()
                    message_ecran = "Prise d'origine G28 en cours..."
                    return
                if not imprimante.origine_faite and not imprimante.urgence_active:
                    for btn_j, _, _ in boutons_jog:
                        if btn_j.touche(pos):
                            message_ecran = "Sécurité : appuyez d'abord sur Home G28"
                            return
                else:
                    for btn_j, axe, sens in boutons_jog:
                        if btn_j.touche(pos):
                            delta = sens if axe == "E" else sens * pas_actuel
                            imprimante.deplacer_relatif(axe, delta)
                            return
                if imprimante.urgence_active:
                    if btn_cam_toggle.touche(pos) or btn_capturer.touche(pos):
                        message_ecran = "Arrêt d'urgence : faites d'abord Home G28"
                    return
                if btn_cam_toggle.touche(pos):
                    message_ecran = camera.basculer()
                elif btn_capturer.touche(pos):
                    chemin = camera.capturer()
                    message_ecran = (
                        f"Photo : {os.path.basename(chemin)}"
                        if chemin
                        else "Activez d'abord la caméra"
                    )
            else:
                if btn_cam_toggle.touche(pos):
                    if camera.apercu_actif:
                        camera.apercu_actif = False
                        camera.derniere_surface = None
                        message_ecran = "Aperçu vidéo masqué (scan actif)"
                    else:
                        camera.apercu_actif = True
                        message_ecran = "Aperçu vidéo affiché"
                else:
                    message_ecran = "Pilotage manuel verrouillé pendant le scan"

        elif onglet_actif == "SCAN":
            type_choisi = types_scan[idx_type][1]
            if btn_type_scan.touche(pos):
                if en_cours:
                    message_ecran = "Type de scan verrouillé pendant le scan"
                else:
                    liste_types_ouverte = not liste_types_ouverte
                return
            if liste_types_ouverte:
                for i, btn_t in enumerate(btns_types):
                    if btn_t.touche(pos):
                        idx_type = i
                        liste_types_ouverte = False
                        return
                if pos[0] < 384:                  # clic à côté de la liste : on la ferme
                    liste_types_ouverte = False
                    return
            elif not en_cours and type_choisi == "perso":
                for m, b in btns_modele.items():
                    if b.touche(pos):
                        perso_modele = m
                        borner_perso()
                        return
                actions = {btn_l0_m: ("l0", -1), btn_l0_p: ("l0", 1), btn_c0_m: ("c0", -1),
                           btn_c0_p: ("c0", 1), btn_nl_m: ("nl", -1), btn_nl_p: ("nl", 1),
                           btn_nc_m: ("nc", -1), btn_nc_p: ("nc", 1)}
                for b, (champ, d) in actions.items():
                    if b.touche(pos):
                        if champ == "l0":
                            perso_l0 += d
                        elif champ == "c0":
                            perso_c0 += d
                        elif champ == "nl":
                            perso_nl += d
                        else:
                            perso_nc += d
                        borner_perso()
                        return
            elif not en_cours and type_choisi == "lame":
                for k, b in btns_souris.items():
                    if b.touche(pos):
                        # La zone scannée doit rester continue :
                        # - zone voisine de la sélection : on l'ajoute ;
                        # - zone au bout de la sélection : on l'enlève ;
                        # - sinon (zone éloignée ou au milieu) : on ne garde que celle-là.
                        mini, maxi = min(souris_choisies), max(souris_choisies)
                        if k in (mini - 1, maxi + 1):
                            souris_choisies.add(k)
                        elif k in souris_choisies and k in (mini, maxi) and len(souris_choisies) > 1:
                            souris_choisies.discard(k)
                        else:
                            souris_choisies = {k}
                        return
                if btn_lame_entiere.touche(pos):
                    souris_choisies = {1} if len(souris_choisies) == 5 else {1, 2, 3, 4, 5}
                    return

            if type_choisi in ("puits", "perso"):
                if btn_cyc_m.touche(pos) and cycles > 1:
                    cycles -= 1
                elif btn_cyc_p.touche(pos) and cycles < 99:
                    cycles += 1
                elif btn_int_m.touche(pos) and intervalle > 1:
                    intervalle -= 5 if intervalle > 5 else 1
                elif btn_int_p.touche(pos) and intervalle < 240:
                    intervalle += 5

            if btn_lancer_script.touche(pos):
                lancer_scan()
            elif btn_stopper_script.touche(pos) and en_cours:
                scan_stop_event.set()
                etape_scan_en_cours = ""
                message_ecran = "Arrêt du scan demandé..."

        elif onglet_actif == "GALERIE":
            if galerie_niveau == "CATEGORIES":
                for i, btn_c in enumerate(btns_gal_cats):
                    if btn_c.touche(pos):
                        nom_cat, pref = categories_galerie[i]
                        ouvrir_categorie_galerie(nom_cat, pref)
                        return

            elif galerie_niveau == "SESSIONS":
                if btn_gal_retour.touche(pos):
                    galerie_niveau = "CATEGORIES"
                    confirm_suppr_session_idx = -1
                    return
                if btn_sess_haut.touche(pos):
                    if galerie_offset_sessions > 0:
                        galerie_offset_sessions = max(
                            0, galerie_offset_sessions - NB_SESSIONS_PAGE
                        )
                        confirm_suppr_session_idx = -1
                    return
                if btn_sess_bas.touche(pos):
                    if galerie_offset_sessions + NB_SESSIONS_PAGE < len(galerie_sessions):
                        galerie_offset_sessions += NB_SESSIONS_PAGE
                        confirm_suppr_session_idx = -1
                    return
                for i in range(5):
                    idx_s = galerie_offset_sessions + i
                    if idx_s >= len(galerie_sessions):
                        break
                    if rects_suppr_sessions[i].collidepoint(pos):
                        if confirm_suppr_session_idx == idx_s:
                            try:
                                shutil.rmtree(
                                    galerie_sessions[idx_s]["chemin"], ignore_errors=True
                                )
                                message_ecran = "Session supprimée"
                            except Exception:
                                message_ecran = "Erreur suppression session"
                            galerie_sessions = lister_sessions_par_categorie(
                                galerie_cat_prefixe
                            )
                            # Rester sur une page valide après suppression
                            dernier = max(0, len(galerie_sessions) - 1)
                            galerie_offset_sessions = min(
                                galerie_offset_sessions,
                                (dernier // NB_SESSIONS_PAGE) * NB_SESSIONS_PAGE,
                            )
                            confirm_suppr_session_idx = -1
                        else:
                            confirm_suppr_session_idx = idx_s
                            message_ecran = (
                                "Appuyez à nouveau sur Confirmer pour supprimer le dossier"
                            )
                        return
                    if rects_sessions[i].collidepoint(pos):
                        confirm_suppr_session_idx = -1
                        ouvrir_session_galerie(galerie_sessions[idx_s])
                        return

            elif galerie_niveau == "TABLEAU":
                if btn_gal_retour.touche(pos):
                    galerie_miniature = None
                    confirm_suppr_image = False
                    if galerie_cat_nom == "Photos manuelles":
                        galerie_niveau = "CATEGORIES"
                    else:
                        galerie_niveau = "SESSIONS"
                    return
                if btn_gal_haut.touche(pos):
                    if galerie_offset_images > 0:
                        galerie_offset_images = max(
                            0, galerie_offset_images - NB_IMAGES_PAGE
                        )
                    return
                if btn_gal_bas.touche(pos):
                    if galerie_offset_images + NB_IMAGES_PAGE < len(galerie_images):
                        galerie_offset_images += NB_IMAGES_PAGE
                    return
                est_lame = galerie_cat_prefixe == "Lame_" and galerie_session_courante is not None
                if est_lame and btn_reassembler.touche(pos):
                    if assemblage_en_cours():
                        message_ecran = "Assemblage déjà en cours..."
                    elif en_cours:
                        message_ecran = "Impossible pendant un scan"
                    else:
                        thread_assemblage = threading.Thread(
                            target=executer_assemblage_thread,
                            args=(galerie_session_courante["chemin"],), daemon=True,
                        )
                        thread_assemblage.start()
                        message_ecran = "Assemblage de la mosaïque en cours (sans bouger la machine)..."
                    return
                if (
                    0 <= galerie_idx_selection < len(galerie_images)
                    and btn_suppr_image.touche(pos)
                ):
                    if confirm_suppr_image:
                        cible = galerie_images[galerie_idx_selection]["chemin"]
                        try:
                            os.remove(cible)
                            message_ecran = (
                                f"Image supprimée : {os.path.basename(cible)}"
                            )
                        except Exception:
                            message_ecran = "Erreur suppression image"
                        if galerie_session_courante is not None:
                            galerie_images = lister_images_session(
                                galerie_session_courante["chemin"]
                            )
                        dernier = max(0, len(galerie_images) - 1)
                        galerie_offset_images = min(
                            galerie_offset_images,
                            (dernier // NB_IMAGES_PAGE) * NB_IMAGES_PAGE,
                        )
                        nouvel_idx = min(
                            galerie_idx_selection, len(galerie_images) - 1
                        )
                        selectionner_image_galerie(nouvel_idx)
                    else:
                        confirm_suppr_image = True
                        message_ecran = (
                            "Appuyez à nouveau sur Confirmer pour effacer l'image"
                        )
                    return

                for i, r in enumerate(rects_lignes_tab):
                    idx_img = galerie_offset_images + i
                    if idx_img < len(galerie_images) and r.collidepoint(pos):
                        selectionner_image_galerie(idx_img)
                        return

    while en_marche:
        en_cours = est_scan_en_cours()

        if galerie_a_rafraichir:
            galerie_a_rafraichir = False
            if galerie_niveau == "TABLEAU" and galerie_session_courante is not None:
                galerie_images = lister_images_session(galerie_session_courante["chemin"])
                galerie_offset_images = 0
                selectionner_image_galerie(0 if galerie_images else -1)
        if message_fin_thread is not None:
            message_ecran = message_fin_thread
            message_fin_thread = None

        for ev in pygame.event.get():
            if ev.type == pygame.QUIT:
                scan_stop_event.set()
                en_marche = False
            elif ev.type == pygame.KEYDOWN and ev.key == pygame.K_ESCAPE:
                confirm_quitter = not confirm_quitter
            elif ev.type == pygame.MOUSEBUTTONDOWN and ev.button == 1:
                executer_appui(ev.pos)
            elif ev.type == pygame.FINGERDOWN:
                doigt_actif = True
                pos_tactile = (int(ev.x * LARGEUR), int(ev.y * HAUTEUR))
                executer_appui(pos_tactile)
            elif ev.type == pygame.MOUSEBUTTONUP and ev.button == 1:
                relacher_tous_boutons()
            elif ev.type == pygame.FINGERUP:
                doigt_actif = False
                relacher_tous_boutons()

        if (
            onglet_actif == "PILOTAGE"
            and not en_cours
            and not imprimante.en_mouvement
            and (imprimante.origine_faite or imprimante.urgence_active)
        ):
            if pygame.mouse.get_pressed()[0] or doigt_actif:
                for btn_j, axe, sens in boutons_jog:
                    if btn_j.maintenu:
                        delta = sens if axe == "E" else sens * pas_actuel
                        imprimante.deplacer_relatif(axe, delta)
            else:
                relacher_tous_boutons()

        # ================================================================ DESSIN
        ecran.fill(BG_APP)

        pygame.draw.rect(ecran, BG_CARD, (0, 0, LARGEUR, 56))
        pygame.draw.line(ecran, BORDER, (0, 56), (LARGEUR, 56), 1)
        ecran.blit(f_titre.render("EnderScope", True, TXT_DARK), (10, 17))

        btn_tab_pilotage.dessiner(ecran, f_btn, actif=(onglet_actif == "PILOTAGE"))
        btn_tab_scan.dessiner(ecran, f_btn, actif=(onglet_actif == "SCAN"))
        btn_tab_galerie.dessiner(ecran, f_btn, actif=(onglet_actif == "GALERIE"))
        btn_urgence.dessiner(ecran, f_btn)
        btn_quitter.dessiner(ecran, f_small)

        if onglet_actif == "PILOTAGE":
            pygame.draw.rect(ecran, BG_CARD, (10, 64, 366, 386), border_radius=12)
            pygame.draw.rect(
                ecran, BORDER, (10, 64, 366, 386), width=1, border_radius=12
            )

            for i, axe in enumerate(("X", "Y", "Z")):
                dessiner_jauge_lineaire(
                    ecran,
                    pygame.Rect(18, 72 + i * 28, 195, 26),
                    axe,
                    imprimante.position[axe],
                    f_small,
                    f_small,
                )

            dessiner_cadran_rotation(
                ecran,
                pygame.Rect(18, 156, 195, 42),
                imprimante.position["E"],
                f_small,
            )

            dessiner_mouvement_tete(
                ecran,
                pygame.Rect(222, 72, 144, 122),
                imprimante.position["X"],
                imprimante.position["Y"],
                imprimante.position["Z"],
                f_small,
            )

            pygame.draw.line(ecran, BG_SUB, (18, 202), (366, 202), 1)

            for b in (
                btn_yp,
                btn_ym,
                btn_xm,
                btn_xp,
                btn_zp,
                btn_zm,
                btn_em,
                btn_ep,
            ):
                b.dessiner(ecran, f_btn)

            btn_home.texte = "Home OK" if imprimante.origine_faite else "Home G28"
            btn_home.dessiner(ecran, f_btn, actif=imprimante.origine_faite)

            for val, btn in btns_pas.items():
                btn.dessiner(ecran, f_small, actif=(pas_actuel == val))

            pygame.draw.rect(ecran, BG_CARD, (388, 64, 400, 386), border_radius=12)
            pygame.draw.rect(
                ecran, BORDER, (388, 64, 400, 386), width=1, border_radius=12
            )
            ecran.blit(
                f_sec.render("Aperçu Caméra en direct", True, TXT_DARK), (406, 72)
            )

            img_cam = camera.image_apercu(scan_en_cours=en_cours)
            if img_cam is not None:
                ecran.blit(img_cam, zone_cam)
            else:
                pygame.draw.rect(ecran, BG_APP, zone_cam, border_radius=8)
                pygame.draw.rect(ecran, BORDER, zone_cam, width=1, border_radius=8)
                txt_veille = (
                    f"Scan en cours : {etape_scan_en_cours}"
                    if en_cours
                    else (camera.erreur if camera.erreur else "Caméra en veille")
                )
                lbl_off = f_small.render(
                    txt_veille, True, BLUE if en_cours else TXT_MUTED
                )
                ecran.blit(lbl_off, lbl_off.get_rect(center=zone_cam.center))

            pygame.draw.rect(ecran, BG_SUB, zone_nettete_bar, border_radius=6)
            pygame.draw.rect(ecran, BORDER, zone_nettete_bar, width=1, border_radius=6)
            if camera.apercu_actif and camera.ouverte:
                txt_net = f"Score de netteté (Laplacien) : {camera.score_nettete:.1f}"
                col_net = BLUE if en_cours else TEAL
            else:
                txt_net = "Score de netteté : -- (Caméra en veille)"
                col_net = TXT_MUTED
            lbl_net = f_btn.render(txt_net, True, col_net)
            ecran.blit(lbl_net, lbl_net.get_rect(center=zone_nettete_bar.center))

            btn_cam_toggle.texte = (
                "Couper Caméra" if camera.apercu_actif else "Activer Caméra"
            )
            btn_cam_toggle.dessiner(ecran, f_btn, actif=camera.apercu_actif)
            btn_capturer.dessiner(ecran, f_btn)

        elif onglet_actif == "SCAN":
            pygame.draw.rect(ecran, BG_CARD, (12, 66, 372, 382), border_radius=12)
            pygame.draw.rect(
                ecran, BORDER, (12, 66, 372, 382), width=1, border_radius=12
            )
            ecran.blit(
                f_sec.render("1. Type de scan", True, TXT_DARK), (24, 80)
            )
            type_choisi = types_scan[idx_type][1]
            btn_type_scan.texte = ("▲  " if liste_types_ouverte else "▼  ") + types_scan[idx_type][0]
            btn_type_scan.dessiner(ecran, f_btn, actif=liste_types_ouverte)
            etape_txt = etape_scan_en_cours if en_cours else ""

            if liste_types_ouverte:
                for i, btn_t in enumerate(btns_types):
                    btn_t.dessiner(ecran, f_btn, actif=(idx_type == i))
            elif type_choisi == "puits":
                nb_p = types_scan[idx_type][2]
                nl, nc = PLAQUES_IHM[nb_p]
                dessiner_plaque(ecran, pygame.Rect(24, 166, 345, 270), nb_p, 0, 0, nl, nc,
                                etape_txt, f_small)
            elif type_choisi == "perso":
                ecran.blit(f_small.render("Modèle :", True, TXT_MUTED), (24, 174))
                for m, b in btns_modele.items():
                    b.dessiner(ecran, f_btn, actif=(perso_modele == m))
                ecran.blit(f_small.render("Départ :", True, TXT_MUTED), (24, 222))
                ecran.blit(f_small.render("Lignes ×", True, TXT_MUTED), (24, 264))
                ecran.blit(f_small.render("colonnes :", True, TXT_MUTED), (24, 278))
                for b in btns_perso:
                    b.dessiner(ecran, f_titre)
                for txt, cx, cy in ((LETTRES_PUITS[perso_l0], 172, 230), (str(perso_c0 + 1), 300, 230),
                                    (str(perso_nl), 172, 278), (str(perso_nc), 300, 278)):
                    lbl = f_titre.render(txt, True, TXT_DARK)
                    ecran.blit(lbl, lbl.get_rect(center=(cx, cy)))
                dessiner_plaque(ecran, pygame.Rect(24, 306, 345, 132), perso_modele,
                                perso_l0, perso_c0, perso_nl, perso_nc, etape_txt, f_small)
            else:
                ecran.blit(f_btn.render("Zone :", True, TXT_MUTED), (24, 177))
                for k, b in btns_souris.items():
                    b.dessiner(ecran, f_btn, actif=(k in souris_choisies))
                btn_lame_entiere.dessiner(ecran, f_btn, actif=(len(souris_choisies) == 5))
                c_deb, n_col = colonnes_lame()
                dessiner_lame(ecran, pygame.Rect(24, 262, 345, 176), c_deb, n_col, etape_txt, f_small)

            pygame.draw.rect(ecran, BG_CARD, (398, 66, 390, 382), border_radius=12)
            pygame.draw.rect(
                ecran, BORDER, (398, 66, 390, 382), width=1, border_radius=12
            )
            ecran.blit(
                f_sec.render("2. Réglages & Exécution", True, TXT_DARK), (430, 80)
            )

            if type_choisi in ("puits", "perso"):
                ecran.blit(
                    f_small.render("Nombre de cycles :", True, TXT_MUTED), (430, 122)
                )
                btn_cyc_m.dessiner(ecran, f_titre)
                lbl_c = f_titre.render(f"{cycles} cycles", True, TXT_DARK)
                ecran.blit(lbl_c, lbl_c.get_rect(center=(595, 174)))
                btn_cyc_p.dessiner(ecran, f_titre)

                ecran.blit(
                    f_small.render("Pause entre la fin d'un cycle et le suivant :", True, TXT_MUTED),
                    (430, 216),
                )
                btn_int_m.dessiner(ecran, f_titre)
                lbl_i = f_titre.render(f"{intervalle} min", True, TXT_DARK)
                ecran.blit(lbl_i, lbl_i.get_rect(center=(595, 269)))
                btn_int_p.dessiner(ecran, f_titre)
            else:
                c_deb, n_col = colonnes_lame()
                n_tuiles = n_col * LAME_NB_LIGNES_Y
                x_deb = LAME_X0 + c_deb * LAME_PAS_X
                x_fin = x_deb + (n_col - 1) * LAME_PAS_X
                y_fin = LAME_Y0 + (LAME_NB_LIGNES_Y - 1) * LAME_PAS_Y
                prem, nb = zone_souris()
                if nb >= 5:
                    titre_zone = "Lame entière"
                elif nb == 1:
                    titre_zone = f"Zone {prem}"
                else:
                    titre_zone = f"Zones {prem} à {prem + nb - 1}"
                estimation = 45 + lire_secondes_par_tuile() * n_tuiles
                infos = [
                    (f_titre, titre_zone, TXT_DARK),
                    (f_btn, f"{n_tuiles} tuiles ({n_col} colonnes × {LAME_NB_LIGNES_Y} lignes)", TXT_DARK),
                    (f_btn, f"Temps estimé : environ {formater_duree(estimation)}", BLUE),
                    (f_small, f"Zone : X {x_deb:g} → {x_fin:g}   Y {LAME_Y0:g} → {y_fin:g}", TXT_MUTED),
                ]
                m_tuile = re.search(r"Tuile (\d+)/(\d+)", etape_txt)
                if en_cours and m_tuile:
                    faites, total = int(m_tuile.group(1)), int(m_tuile.group(2))
                    reste = max(0.0, (time.time() - debut_scan_ts) / max(1, faites) * (total - faites))
                    infos[2] = (f_btn, f"Tuile {faites}/{total} — reste environ {formater_duree(reste)}", TEAL)
                for i, (police, txt, coul) in enumerate(infos):
                    lbl = police.render(txt, True, coul)
                    ecran.blit(lbl, (430, 118 + i * 38 if i < 3 else 238))

            txt_orig = (
                f"Origine OK (X:{imprimante.position['X']:.0f} Y:{imprimante.position['Y']:.0f} Z:{imprimante.position['Z']:.0f}) — Démarrage instantané"
                if imprimante.origine_faite
                else "Origine non faite — G28 auto au démarrage"
            )
            ecran.blit(
                f_small.render(
                    txt_orig, True, TEAL if imprimante.origine_faite else AMBER
                ),
                (430, 305),
            )

            if en_cours:
                duree = int(time.time() - debut_scan_ts)
                btn_lancer_script.texte = (
                    etape_scan_en_cours[:36]
                    if etape_scan_en_cours
                    else f"Scan en cours ({duree} s)..."
                )
            else:
                btn_lancer_script.texte = "Démarrer le Scan"

            btn_lancer_script.dessiner(ecran, f_btn, actif=en_cours)
            if en_cours:
                btn_stopper_script.dessiner(ecran, f_btn)

        elif onglet_actif == "GALERIE":
            pygame.draw.rect(ecran, BG_CARD, (10, 64, 780, 386), border_radius=12)
            pygame.draw.rect(
                ecran, BORDER, (10, 64, 780, 386), width=1, border_radius=12
            )

            if galerie_niveau == "CATEGORIES":
                ecran.blit(
                    f_sec.render(
                        "Dossiers d'acquisitions par type de scan :", True, TXT_DARK
                    ),
                    (24, 78),
                )
                for i, (nom_cat, pref) in enumerate(categories_galerie):
                    nb_dossiers = len(lister_sessions_par_categorie(pref))
                    btns_gal_cats[i].sous_texte = (
                        f"{nb_dossiers} session(s) enregistrée(s)"
                    )
                    btns_gal_cats[i].dessiner(ecran, f_titre, f_sub=f_small)

            elif galerie_niveau == "SESSIONS":
                btn_gal_retour.dessiner(ecran, f_btn)
                ecran.blit(
                    f_sec.render(
                        f"{galerie_cat_nom} — Choisir la date du scan :",
                        True,
                        TXT_DARK,
                    ),
                    (150, 82),
                )

                if not galerie_sessions:
                    lbl_vide = f_sec.render(
                        "Aucune acquisition enregistrée pour ce support.",
                        True,
                        TXT_MUTED,
                    )
                    ecran.blit(lbl_vide, lbl_vide.get_rect(center=(400, 260)))
                else:
                    for i in range(5):
                        idx_s = galerie_offset_sessions + i
                        if idx_s >= len(galerie_sessions):
                            break
                        sess = galerie_sessions[idx_s]
                        r = rects_sessions[i]
                        pygame.draw.rect(ecran, BG_APP, r, border_radius=8)
                        pygame.draw.rect(ecran, BORDER, r, width=1, border_radius=8)
                        ecran.blit(
                            f_btn.render(f"Scan du {sess['titre']}", True, TXT_DARK),
                            (r.x + 14, r.y + 18),
                        )
                        lbl_nb = f_btn.render(f"{sess['nb_images']} img >", True, BLUE)
                        ecran.blit(
                            lbl_nb, lbl_nb.get_rect(midright=(r.right - 14, r.centery))
                        )

                        rs = rects_suppr_sessions[i]
                        est_conf = confirm_suppr_session_idx == idx_s
                        pygame.draw.rect(
                            ecran, RED if est_conf else BG_CARD, rs, border_radius=8
                        )
                        pygame.draw.rect(ecran, RED, rs, width=2, border_radius=8)
                        lbl_sup = f_btn.render(
                            "Confirmer ?" if est_conf else "Supprimer",
                            True,
                            (255, 255, 255) if est_conf else RED,
                        )
                        ecran.blit(lbl_sup, lbl_sup.get_rect(center=rs.center))

                    btn_sess_haut.dessiner(
                        ecran, f_titre, actif=(galerie_offset_sessions > 0)
                    )
                    btn_sess_bas.dessiner(
                        ecran,
                        f_titre,
                        actif=(
                            galerie_offset_sessions + NB_SESSIONS_PAGE
                            < len(galerie_sessions)
                        ),
                    )
                    nb_pages = (len(galerie_sessions) + NB_SESSIONS_PAGE - 1) // NB_SESSIONS_PAGE
                    page = galerie_offset_sessions // NB_SESSIONS_PAGE + 1
                    lbl_page = f_small.render(f"{page}/{nb_pages}", True, TXT_MUTED)
                    ecran.blit(lbl_page, lbl_page.get_rect(center=(733, 273)))

            elif galerie_niveau == "TABLEAU":
                btn_gal_retour.dessiner(ecran, f_btn)
                titre_sess = f"{galerie_cat_nom} | {galerie_session_courante['titre']} ({len(galerie_images)} photos)"
                ecran.blit(f_sec.render(titre_sess, True, TXT_DARK), (148, 82))

                entete_tab = pygame.Rect(20, 118, 328, 26)
                pygame.draw.rect(ecran, BG_SUB, entete_tab, border_radius=6)
                ecran.blit(
                    f_small.render("Nom de l'image", True, TXT_DARK), (30, 124)
                )
                ecran.blit(f_small.render("Heure", True, TXT_DARK), (275, 124))

                if not galerie_images:
                    ecran.blit(
                        f_small.render("Dossier vide.", True, TXT_MUTED), (30, 165)
                    )
                else:
                    for i, r in enumerate(rects_lignes_tab):
                        idx_img = galerie_offset_images + i
                        if idx_img >= len(galerie_images):
                            break
                        item = galerie_images[idx_img]
                        est_sel = idx_img == galerie_idx_selection
                        pygame.draw.rect(
                            ecran,
                            BLUE_LIGHT if est_sel else BG_APP,
                            r,
                            border_radius=6,
                        )
                        pygame.draw.rect(
                            ecran,
                            BLUE if est_sel else BORDER,
                            r,
                            width=1,
                            border_radius=6,
                        )

                        nom_court = item["nom"][:28]
                        ecran.blit(
                            f_small.render(nom_court, True, TXT_DARK),
                            (r.x + 8, r.y + 11),
                        )
                        ecran.blit(
                            f_small.render(
                                item["heure"],
                                True,
                                BLUE if est_sel else TXT_MUTED,
                            ),
                            (r.right - 64, r.y + 11),
                        )

                btn_gal_haut.dessiner(
                    ecran, f_titre, actif=(galerie_offset_images > 0)
                )
                btn_gal_bas.dessiner(
                    ecran,
                    f_titre,
                    actif=((galerie_offset_images + 7) < len(galerie_images)),
                )

                pygame.draw.rect(ecran, BG_APP, zone_apercu_gal, border_radius=8)
                pygame.draw.rect(
                    ecran, BORDER, zone_apercu_gal, width=1, border_radius=8
                )
                if galerie_miniature is not None:
                    ecran.blit(galerie_miniature, zone_apercu_gal)
                    item_sel = galerie_images[galerie_idx_selection]
                    ecran.blit(
                        f_small.render(item_sel["nom"], True, TXT_DARK),
                        (zone_apercu_gal.x, zone_apercu_gal.bottom + 6),
                    )
                    ecran.blit(
                        f_small.render(
                            f"Enregistrée le {item_sel['date_heure']}", True, TEAL
                        ),
                        (zone_apercu_gal.x, zone_apercu_gal.bottom + 24),
                    )

                    btn_suppr_image.texte = (
                        "Confirmer la suppression ?"
                        if confirm_suppr_image
                        else "Supprimer cette image"
                    )
                    if galerie_cat_prefixe == "Lame_":
                        btn_suppr_image.rect.width = 155
                        btn_suppr_image.texte = "Confirmer ?" if confirm_suppr_image else "Supprimer"
                    else:
                        btn_suppr_image.rect.width = 320
                    btn_suppr_image.dessiner(
                        ecran, f_btn, actif=confirm_suppr_image
                    )
                else:
                    lbl_no = f_small.render(
                        "Sélectionnez une ligne du tableau", True, TXT_MUTED
                    )
                    ecran.blit(lbl_no, lbl_no.get_rect(center=zone_apercu_gal.center))
                if galerie_cat_prefixe == "Lame_":
                    btn_reassembler.texte = "Assemblage..." if assemblage_en_cours() else "Refaire mosaïque"
                    btn_reassembler.dessiner(ecran, f_btn, actif=assemblage_en_cours())

        info_bas = (
            etape_scan_en_cours
            if (en_cours and etape_scan_en_cours)
            else message_ecran
        )
        if en_cours and camera.apercu_actif and camera.ouverte:
            info_bas += f"  |  Netteté : {camera.score_nettete:.1f}"
        ecran.blit(
            f_small.render(
                f"État : {imprimante.statut}  |  {info_bas}", True, TXT_MUTED
            ),
            (14, 458),
        )

        if confirm_quitter:
            confirmer_quitter_dessin(
                ecran, btn_quit_annuler, btn_quit_ok, f_titre, f_btn, f_small,
                est_scan_en_cours(),
            )

        pygame.display.flip()
        horloge.tick(15)

    ecran_fermeture(ecran)
    scan_stop_event.set()
    camera.liberer()
    imprimante.fermer()
    pygame.quit()


if __name__ == "__main__":
    main()