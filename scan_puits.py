#!/usr/bin/env python3
"""
scan_puits.py - Time-lapse de plaques à puits (6, 24 ou 96 puits) pour EnderScope.

Lancé par l'IHM (IHM.py), ou seul en ligne de commande :
    python3 scan_puits.py --puits 24 --cycles 2 --intervalle 15

- Cycle 1 : autofocus par descente continue Z 25 -> 18 mm sur chaque puits,
  la photo la plus nette est gardée (Puit_A1_cycle1_OPTIMUM.jpg) et son Z est mémorisé.
- Cycles suivants : passage direct au Z mémorisé (Puit_A1_cycle2_DIRECT.jpg).
- Échanges avec l'IHM : ETAT_SCAN.json (position + étape), STOP.flag (arrêt demandé).
"""
import argparse
import json
import os
import re
import signal
import subprocess
import time
from datetime import datetime

import cv2
import serial
from picamera2 import Picamera2

# --- PARAMÈTRES DE LANCEMENT (donnés par l'IHM) ---
parser = argparse.ArgumentParser(description="Time-lapse plaque à puits EnderScope")
parser.add_argument("--puits", type=int, choices=(6, 24, 96), default=24)
parser.add_argument("--cycles", type=int, default=2)
parser.add_argument("--intervalle", type=float, default=15, help="Minutes de pause entre la fin d'un cycle et le début du suivant")
# Scan personnalisé : une partie de la plaque seulement (même point A1 et même entraxe)
parser.add_argument("--depart", type=str, default="A1", help="Puits de départ, ex. B3")
parser.add_argument("--lignes", type=int, default=0, help="Nombre de lignes à scanner (0 = toute la plaque)")
parser.add_argument("--colonnes", type=int, default=0, help="Nombre de colonnes à scanner (0 = toute la plaque)")
parser.add_argument("--dossier", type=str, default=None)
parser.add_argument("--port", type=str, default="/dev/ttyUSB0")
parser.add_argument("--skip-home", action="store_true", help="Pas de G28 : position donnée par --x --y --z")
parser.add_argument("--x", type=float, default=0.0)
parser.add_argument("--y", type=float, default=0.0)
parser.add_argument("--z", type=float, default=30.0)
args = parser.parse_args()

# --- CONFIGURATION ---
DOSSIER_SCRIPTS = os.path.dirname(os.path.abspath(__file__))
DOSSIER_IMAGES = args.dossier or os.path.join(DOSSIER_SCRIPTS, "EnderScope_images")
STOP_FLAG = os.path.join(DOSSIER_SCRIPTS, "STOP.flag")          # Stop simple : on garde la position
URGENCE_FLAG = os.path.join(DOSSIER_SCRIPTS, "URGENCE.flag")    # Arrêt d'urgence : position perdue
ETAT_SCAN = os.path.join(DOSSIER_SCRIPTS, "ETAT_SCAN.json")

# Géométrie des plaques : lignes, colonnes, entraxe (mm), X et Y du puits A1,
# et plage d'autofocus en Z (descente de z_debut vers z_fin, en mm)
PLAQUES = {
    6: {"lignes": 2, "colonnes": 3, "pas": 39.1, "x_depart": 126.5, "y_depart": 202.1,
        "z_debut": 25.0, "z_fin": 18.0},
    24: {"lignes": 4, "colonnes": 6, "pas": 19.3, "x_depart": 128.0, "y_depart": 222.3,
         "z_debut": 25.0, "z_fin": 18.0},
    96: {"lignes": 8, "colonnes": 12, "pas": 9.0, "x_depart": 127.0, "y_depart": 224.3,
         "z_debut": 20.0, "z_fin": 15.0},
}
LETTRES = "ABCDEFGH"

Z_SECURITE = 30.0       # hauteur de dégagement pour le trajet rapide vers le puits A1 (mm)
VITESSE_RAPIDE = 6000.0 # trajet rapide X/Y vers le premier puits (mm/min = 100 mm/s)
VITESSE_Z = 300.0       # montée / descente en Z hors autofocus (mm/min)
FEEDRATE_SCAN = 120.0   # vitesse de descente d'autofocus (mm/min = 2 mm/s)

# Plage d'autofocus de la plaque choisie (fixée au démarrage depuis PLAQUES)
Z_DEBUT_SCAN = PLAQUES[args.puits]["z_debut"]   # hauteur de garde et début de l'autofocus (mm)
Z_FIN_SCAN = PLAQUES[args.puits]["z_fin"]       # fin de la descente d'autofocus (mm)

ser = None
picam2 = None
numero_ligne = 0
lignes_envoyees = {}
etat = {"X": args.x, "Y": args.y, "Z": args.z, "origine_faite": args.skip_home, "etape": "", "nettete": None}


# --- ÉTAT POUR L'IHM ET ARRÊT ---
def publier_etat(etape: str = None, x: float = None, y: float = None, z: float = None, nettete: float = None):
    """Écrit ETAT_SCAN.json : l'IHM y lit l'étape et la position en direct."""
    if etape is not None:
        etat["etape"] = etape
    if x is not None:
        etat["X"] = round(x, 3)
    if y is not None:
        etat["Y"] = round(y, 3)
    if z is not None:
        etat["Z"] = round(z, 3)
    if nettete is not None:
        etat["nettete"] = round(nettete, 1)
    try:
        with open(ETAT_SCAN + ".tmp", "w", encoding="utf-8") as f:
            json.dump(etat, f)
        os.replace(ETAT_SCAN + ".tmp", ETAT_SCAN)
    except OSError:
        pass


class ArretUrgence(BaseException):
    """Arrêt d'urgence : moteurs coupés net, la position n'est plus fiable."""


def verifier_stop():
    """URGENCE.flag : arrêt d'urgence. STOP.flag : arrêt simple, la position reste connue."""
    if os.path.exists(URGENCE_FLAG):
        etat["origine_faite"] = False
        raise ArretUrgence("ARRÊT D'URGENCE")
    if os.path.exists(STOP_FLAG):
        raise KeyboardInterrupt("Arrêt demandé (Stop)")


def arret_sigterm(signum, frame):
    etat["origine_faite"] = False
    raise ArretUrgence("ARRÊT D'URGENCE (processus tué)")


def lire_position_reelle():
    """Après un Stop simple : attend la fin du mouvement en cours puis lit la position (M114)."""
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


# --- LIAISON SÉRIE MARLIN ---
def envoyer_ligne(cmd: str):
    """Envoie une commande avec numéro de ligne et checksum (Marlin redemande une ligne abîmée)."""
    global numero_ligne
    numero_ligne += 1
    corps = f"N{numero_ligne} {cmd.strip()}"
    checksum = 0
    for octet in corps.encode("ascii"):
        checksum ^= octet
    lignes_envoyees[numero_ligne] = f"{corps}*{checksum}\n"
    ser.write(lignes_envoyees[numero_ligne].encode("ascii"))


def lire_ok(timeout: float) -> bool:
    """Lit les réponses de Marlin jusqu'au 'ok'. Renvoie False si rien n'arrive à temps."""
    oks_attendus = 1
    limite = time.time() + timeout
    while time.time() < limite:
        verifier_stop()
        line = ser.readline().decode("utf-8", errors="ignore").strip()
        if line.startswith("ok"):
            oks_attendus -= 1
            if oks_attendus == 0:
                return True
        elif "busy" in line:
            limite = time.time() + timeout          # Marlin travaille encore
        elif line.startswith("Resend"):
            n = int(re.search(r"\d+", line).group())
            if n <= numero_ligne:                    # ligne abîmée ou perdue : on renvoie depuis n
                print(f"   [Série] Marlin redemande la ligne {n} : renvoi")
                for k in range(n, numero_ligne + 1):
                    ser.write(lignes_envoyees[k].encode("ascii"))
                oks_attendus += 1 + (numero_ligne - n)
    return False


def attendre_ok(timeout: float = 30.0):
    """Attend le 'ok' de Marlin. S'il ne vient pas (ligne ou 'ok' perdu sur le câble), on envoie
    un M400 numéroté : Marlin traite les lignes dans l'ordre, son 'ok' prouve que tout est fini."""
    premiere_attente = 8.0 if timeout <= 60.0 else timeout   # pas de sonde pendant un G28
    if lire_ok(premiere_attente):
        return
    for essai in (1, 2):
        print(f"   [Série] pas de 'ok' pour la ligne {numero_ligne} : sonde M400 n°{essai}")
        envoyer_ligne("M400")
        if lire_ok(max(timeout, 30.0)):
            # Un 'ok' en double peut encore arriver : on le jette pour ne pas décaler la suite
            fin = time.time() + 0.5
            while time.time() < fin:
                if ser.readline():
                    fin = time.time() + 0.5
            return
    raise TimeoutError("Marlin ne répond plus")


def send_gcode(cmd: str, timeout: float = 30.0):
    """Envoie une instruction G-code et attend l'arrêt physique complet des moteurs via M400."""
    verifier_stop()
    envoyer_ligne(cmd)
    attendre_ok(timeout)

    # M400 : synchronisation bloquante jusqu'à immobilisation réelle
    envoyer_ligne("M400")
    attendre_ok(60.0)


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


def j_depart():
    """Connexion à la carte, puis prise d'origine G28 (ou reprise de la position donnée par l'IHM)."""
    global ser, numero_ligne
    t0 = time.time()
    ser = ouvrir_port_sans_reset(args.port)  # sans redémarrer la carte (voir la fonction)
    print(f"Carte Ender prête en {time.time() - t0:.1f} s")

    numero_ligne = -1
    envoyer_ligne("M110 N0")  # Remise à zéro du compteur de lignes
    attendre_ok(5.0)
    send_gcode("G90")  # Coordonnées absolues
    send_gcode("G21")  # Unités en millimètres

    if args.skip_home:
        send_gcode(f"G92 X{args.x:.3f} Y{args.y:.3f} Z{args.z:.3f}")  # Position connue de l'IHM
        print("Position reprise de l'IHM (sans G28).")
    else:
        publier_etat("Prise d'origine G28...")
        send_gcode("G28", timeout=120.0)  # Prise d'origine X, Y, Z
        publier_etat(x=0.0, y=0.0, z=0.0)
        print("Machine au point zéro d'origine (G28 effectué).")
    etat["origine_faite"] = True


def movej(x: float, y: float, z: float, feedrate: float = 3000):
    """Déplacement linéaire contrôlé aux coordonnées cartésiennes."""
    send_gcode(f"G1 X{x:.3f} Y{y:.3f} Z{z:.3f} F{feedrate}")
    publier_etat(x=x, y=y, z=z)


def end():
    """Libération propre des actionneurs et fermeture des périphériques."""
    try:
        picam2.stop()
        picam2.close()
    except Exception:
        pass
    try:
        if not etat["origine_faite"]:
            ser.write(b"M84\n")  # Position perdue : on désactive les moteurs
        ser.close()
    except Exception:
        pass
    print("Caméra et port série libérés" + ("." if etat["origine_faite"] else " (moteurs désactivés)."))


# --- CAMÉRA ---
def demarrer_camera():
    """Caméra en 1280x960 sans fenêtre d'aperçu (l'écran appartient à l'IHM)."""
    global picam2
    picam2 = Picamera2()
    picam2.configure(picam2.create_preview_configuration(main={"size": (1280, 960), "format": "RGB888"}))
    picam2.start()
    time.sleep(0.5)


def arreter_camera():
    global picam2
    picam2.stop()
    picam2.close()
    picam2 = None


def calcul_score_focus(img_array) -> float:
    """Calcul de netteté par variance du Laplacien sur la moitié centrale de l'image."""
    if len(img_array.shape) == 3:
        gray = cv2.cvtColor(img_array, cv2.COLOR_BGR2GRAY)
    else:
        gray = img_array

    h, w = gray.shape
    roi = gray[h // 4 : 3 * h // 4, w // 4 : 3 * w // 4]

    return cv2.Laplacian(roi, cv2.CV_64F).var()


# --- SÉQUENCE 1 : AUTOFOCUS PAR FLUX VIDÉO CONTINU SUR UN PUITS ---
def scanner_puit(x_cellule: float, y_cellule: float, nom_puit: str, cycle: int, dossier: str) -> float:
    # 1. Déplacement vers le puits à la hauteur de garde (Z_DEBUT_SCAN)
    movej(x_cellule, y_cellule, Z_DEBUT_SCAN, feedrate=3000)

    # 2. Paramètres de la descente continue Z_DEBUT_SCAN -> Z_FIN_SCAN
    vitesse_mm_s = FEEDRATE_SCAN / 60.0
    distance_z = abs(Z_DEBUT_SCAN - Z_FIN_SCAN)
    duree_totale = distance_z / vitesse_mm_s

    # 3. Lancement de la descente (sans attendre : on filme pendant qu'elle se fait)
    verifier_stop()
    envoyer_ligne(f"G1 X{x_cellule:.3f} Y{y_cellule:.3f} Z{Z_FIN_SCAN:.3f} F{FEEDRATE_SCAN}")

    t_start = time.time()
    meilleur_score = -1.0
    meilleure_image = None
    z_optimum = Z_DEBUT_SCAN

    # 4. Évaluation continue de la netteté sur le flux vidéo
    while (time.time() - t_start) < duree_totale:
        verifier_stop()
        t_ecoule = time.time() - t_start
        z_estime = Z_DEBUT_SCAN - (vitesse_mm_s * t_ecoule)

        frame = picam2.capture_array()
        score = calcul_score_focus(frame)

        if score > meilleur_score:
            meilleur_score = score
            meilleure_image = frame.copy()
            z_optimum = z_estime

        publier_etat(z=z_estime, nettete=meilleur_score)

    # 5. Attente de l'arrêt réel au point bas Z_FIN_SCAN
    attendre_ok(20.0)        # 'ok' de la descente
    envoyer_ligne("M400")
    attendre_ok(20.0)        # fin réelle du mouvement
    publier_etat(z=Z_FIN_SCAN)
    print(f"   -> Position Z optimale estimée : {z_optimum:.3f} mm (Score : {meilleur_score:.2f})")

    # 6. Sauvegarde du cliché optimal gardé en mémoire
    if meilleure_image is not None:
        photo_finale = os.path.join(dossier, f"{nom_puit}_cycle{cycle}_OPTIMUM.jpg")
        cv2.imwrite(photo_finale, meilleure_image)
        print(f"   Photo enregistrée : {photo_finale}")

    # 7. Remontée de dégagement à Z_DEBUT_SCAN
    movej(x_cellule, y_cellule, Z_DEBUT_SCAN, feedrate=300)

    # Renvoyer la hauteur optimale pour qu'elle soit mémorisée
    return z_optimum


# --- SÉQUENCE 2 : CYCLES SUIVANTS (PASSAGE DIRECT SUR LE Z OPTIMAL, SANS SCAN) ---
def capturer_direct_optimum(x_cellule: float, y_cellule: float, z_optimum: float,
                            nom_puit: str, cycle: int, dossier: str):
    # 1. Déplacement vers le puits à la hauteur de garde
    movej(x_cellule, y_cellule, Z_DEBUT_SCAN, feedrate=3000)

    # 2. Descente directe sur la hauteur optimale mémorisée
    movej(x_cellule, y_cellule, z_optimum, feedrate=300)
    time.sleep(0.1)
    frame = picam2.capture_array()

    # 3. Enregistrement
    photo_finale = os.path.join(dossier, f"{nom_puit}_cycle{cycle}_DIRECT.jpg")
    cv2.imwrite(photo_finale, frame)
    print(f"   [{nom_puit}] Photo directe prise à Z={z_optimum:.3f} mm -> {photo_finale}")

    # 4. Remontée de sécurité à la hauteur de garde
    movej(x_cellule, y_cellule, Z_DEBUT_SCAN, feedrate=300)


# --- EXÉCUTION DU TIME-LAPSE ---
if __name__ == "__main__":
    signal.signal(signal.SIGTERM, arret_sigterm)
    try:
        # Un STOP.flag oublié d'un scan précédent ne doit pas bloquer ce scan
        for drapeau in (STOP_FLAG, URGENCE_FLAG):
            if os.path.exists(drapeau):
                os.remove(drapeau)

        # Paramètres de la plaque choisie
        plaque = PLAQUES[args.puits]
        lignes, colonnes, pas_puits = plaque["lignes"], plaque["colonnes"], plaque["pas"]
        x_depart, y_depart = plaque["x_depart"], plaque["y_depart"]
        nb_cycles = max(1, min(99, args.cycles))

        # Zone scannée : du puits de départ, sur N lignes x M colonnes (bornée à la plaque)
        m = re.fullmatch(r"\s*([A-Ha-h])\s*(\d{1,2})\s*", args.depart or "A1")
        if not m:
            raise ValueError(f"Puits de départ invalide : {args.depart}")
        ligne_0 = LETTRES.index(m.group(1).upper())
        col_0 = int(m.group(2)) - 1
        if ligne_0 >= lignes or not 0 <= col_0 < colonnes:
            raise ValueError(f"Le puits {args.depart} n'existe pas sur une plaque {args.puits} puits")
        nb_lignes = min(args.lignes or lignes, lignes - ligne_0)
        nb_colonnes = min(args.colonnes or colonnes, colonnes - col_0)
        total_puits = nb_lignes * nb_colonnes
        premier = f"{LETTRES[ligne_0]}{col_0 + 1}"
        dernier = f"{LETTRES[ligne_0 + nb_lignes - 1]}{col_0 + nb_colonnes}"
        print(f"Zone scannée : {premier} -> {dernier} ({nb_lignes} x {nb_colonnes} = {total_puits} puits)")
        x_premier = x_depart + col_0 * pas_puits
        y_premier = y_depart - ligne_0 * pas_puits

        dossier = os.path.join(DOSSIER_IMAGES, f"Scan_Puits_{args.puits}_{datetime.now():%Y%m%d_%H%M%S}")
        os.makedirs(dossier, exist_ok=True)

        # 1. Initialisation machine et caméra
        publier_etat("Connexion carte Ender 3...")
        j_depart()
        demarrer_camera()

        # 2. Trajet rapide vers le premier puits : montée en Z, X/Y à grande vitesse, puis descente
        publier_etat(f"Trajet rapide vers le Puit {premier}...")
        movej(etat["X"], etat["Y"], Z_SECURITE, feedrate=VITESSE_Z)
        movej(x_premier, y_premier, Z_SECURITE, feedrate=VITESSE_RAPIDE)
        movej(x_premier, y_premier, Z_DEBUT_SCAN, feedrate=VITESSE_Z)

        # Dictionnaire mémoire des hauteurs de netteté
        memoire_z_optimum = {}

        for cycle in range(1, nb_cycles + 1):
            t_debut_cycle = time.time()
            print("\n==========================================")
            print(f"       Début du cycle {cycle}/{nb_cycles}")
            print("==========================================")
            if picam2 is None:
                demarrer_camera()

            compteur = 1
            for row in range(ligne_0, ligne_0 + nb_lignes):
                for col in range(col_0, col_0 + nb_colonnes):
                    # Calcul de la position cartésienne du puits
                    x_actuel = x_depart + (col * pas_puits)
                    y_actuel = y_depart - (row * pas_puits)
                    nom_puit = f"Puit_{LETTRES[row]}{col + 1}"
                    libelle = f"Cycle {cycle}/{nb_cycles} - {nom_puit} ({compteur}/{total_puits})"

                    if cycle == 1:
                        # Cycle 1 : scan complet et recherche du focus optimal
                        publier_etat(f"{libelle} (Autofocus)")
                        print(f"\n>>> [Autofocus] {libelle} <<<")
                        memoire_z_optimum[nom_puit] = scanner_puit(x_actuel, y_actuel, nom_puit, cycle, dossier)
                    else:
                        # Cycles suivants : passage direct sur la hauteur mémorisée
                        z_cible = memoire_z_optimum[nom_puit]
                        publier_etat(f"{libelle} (Direct)")
                        print(f"\n>>> [Direct] {libelle} -> Z={z_cible:.2f} mm <<<")
                        capturer_direct_optimum(x_actuel, y_actuel, z_cible, nom_puit, cycle, dossier)

                    compteur += 1

            # 3. Pause entre les départs de cycles (caméra coupée)
            if cycle < nb_cycles:
                arreter_camera()
                # La pause compte à partir de la FIN du cycle (pas de son début)
                print(f"Cycle {cycle} terminé en {time.time() - t_debut_cycle:.0f} s, pause de {args.intervalle:g} min")
                fin_pause = time.time() + args.intervalle * 60
                while time.time() < fin_pause:
                    verifier_stop()
                    restant = int(fin_pause - time.time())
                    publier_etat(f"Pause inter-cycle ({restant} s avant Cycle {cycle + 1})")
                    time.sleep(0.25)

        publier_etat("Scan puits terminé — Position synchronisée")
        print("\n=== EXPÉRIENCE TIME-LAPSE TERMINÉE AVEC SUCCÈS ===")

    except KeyboardInterrupt as e:
        # Stop simple : on laisse finir le petit mouvement en cours, la position reste connue
        print(f"\n[STOP] {e}")
        if ser is not None and lire_position_reelle():
            publier_etat(f"Interrompu : {e} — position conservée")
        else:
            etat["origine_faite"] = False
            publier_etat(f"Interrompu : {e} — position inconnue (Home G28)")

    except ArretUrgence as e:
        print(f"\n[URGENCE] {e}")
        etat["origine_faite"] = False
        if ser is not None:
            ser.write(b"M410\n")  # Arrêt immédiat des moteurs
        publier_etat(f"Interrompu : {e}")

    except Exception as e:
        etat["origine_faite"] = False
        if ser is not None:
            ser.write(b"M410\n")
        publier_etat(f"ERREUR : {e}")
        raise

    finally:
        end()
