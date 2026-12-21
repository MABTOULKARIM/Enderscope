#!/usr/bin/env python3
"""
scan_puits_timelapse.py - Script d'acquisition automatisée et Time-Lapse sur plaques à puits.
Piloté par l'IHM tactile via arguments (--puits, --cycles, --intervalle) et sécurisé par STOP.flag.
"""
import argparse
import os
import time
from datetime import datetime
import cv2
import numpy as np
from picamera2 import Picamera2
import serial

# ================================================================= ARGUMENTS IHM
parser = argparse.ArgumentParser(description="Scan automatisé de plaque à puits EnderScope")
parser.add_argument("--puits", type=int, default=24, help="Format de la plaque (6, 24 ou 96)")
parser.add_argument("--cycles", type=int, default=2, help="Nombre de passages complets")
parser.add_argument("--intervalle", type=int, default=15, help="Intervalle entre cycles (minutes)")
parser.add_argument("--port", type=str, default="/dev/ttyUSB0", help="Port série de la carte Ender 3")
args = parser.parse_args()

DOSSIER_SCRIPTS = os.path.dirname(os.path.abspath(__file__))
STOP_FLAG = os.path.join(DOSSIER_SCRIPTS, "STOP.flag")

# ================================================================= SÉCURITÉ ARRÊT D'URGENCE
def verifier_arret_urgence(ser_conn=None):
    """Vérifie si l'IHM a déclenché l'arrêt d'urgence (STOP.flag)."""
    if os.path.exists(STOP_FLAG):
        if ser_conn is not None and ser_conn.is_open:
            ser_conn.write(b"M410\n")  # Quickstop Marlin : arrêt immédiat sans redémarrage
        raise KeyboardInterrupt("Arrêt d'urgence déclenché depuis l'interface tactile.")


# ================================================================= INITIALISATION MATÉRIEL
BAUDRATE = 115200
ser = serial.Serial(args.port, BAUDRATE, timeout=1)
time.sleep(2)
ser.reset_input_buffer()

picam2 = Picamera2()
config_cam = picam2.create_preview_configuration(main={"size": (1280, 960), "format": "RGB888"})
picam2.configure(config_cam)


def send_gcode(cmd: str):
    """Envoie une instruction G-code et attend l'arrêt complet des moteurs (M400)."""
    verifier_arret_urgence(ser)
    full_cmd = cmd.strip() + "\n"
    ser.write(full_cmd.encode("utf-8"))
    while True:
        verifier_arret_urgence(ser)
        line = ser.readline().decode("utf-8", errors="ignore").strip()
        if "ok" in line.lower():
            break

    ser.write(b"M400\n")
    while True:
        verifier_arret_urgence(ser)
        line = ser.readline().decode("utf-8", errors="ignore").strip()
        if "ok" in line.lower():
            break


def j_depart():
    """Prise d'origine absolue (Homing G28)."""
    send_gcode("G90")
    send_gcode("G21")
    send_gcode("G28")
    print("Machine au point zéro d'origine (G28 effectué).")


def movej(x: float, y: float, z: float, feedrate: float = 3000):
    """Déplacement linéaire contrôlé aux coordonnées cartésiennes."""
    cmd = f"G1 X{x:.3f} Y{y:.3f} Z{z:.3f} F{feedrate}"
    send_gcode(cmd)


def end():
    """Libération propre des moteurs et fermeture de la caméra."""
    try:
        if ser.is_open:
            ser.write(b"M84\n")
            ser.close()
    except Exception:
        pass
    try:
        picam2.stop()
        picam2.close()
    except Exception:
        pass
    print("Moteurs désactivés et caméra libérée.")


def calcul_score_focus(img_array) -> float:
    """Calcul de netteté par variance du Laplacien sur une zone centrale (ROI 300x300)."""
    if len(img_array.shape) == 3:
        gray = cv2.cvtColor(img_array, cv2.COLOR_RGB2GRAY)
    else:
        gray = img_array

    h, w = gray.shape
    cy, cx = h // 2, w // 2
    roi = gray[cy - 150 : cy + 150, cx - 150 : cx + 150]
    return cv2.Laplacian(roi, cv2.CV_64F).var()


# ================================================================= AUTOFOCUS CONTINU (CYCLE 1)
def scanner_puit(
    x_cellule: float,
    y_cellule: float,
    z_debut_scan: float,
    z_fin_scan: float,
    feedrate_scan: float,
    nom_puit: str,
    cycle: int,
    dossier_sortie: str,
):
    movej(x_cellule, y_cellule, z_debut_scan, feedrate=3000)
    time.sleep(0.2)

    vitesse_mm_s = feedrate_scan / 60.0
    distance_z = abs(z_debut_scan - z_fin_scan)
    duree_totale = distance_z / vitesse_mm_s

    cmd_scan = f"G1 X{x_cellule:.3f} Y{y_cellule:.3f} Z{z_fin_scan:.3f} F{feedrate_scan}\n"
    ser.write(cmd_scan.encode("utf-8"))

    t_start = time.time()
    meilleur_score = -1.0
    meilleure_image = None
    z_optimum = z_debut_scan

    while (time.time() - t_start) < duree_totale:
        verifier_arret_urgence(ser)
        t_ecoule = time.time() - t_start
        z_estime = z_debut_scan - (vitesse_mm_s * t_ecoule)

        frame = picam2.capture_array()
        score = calcul_score_focus(frame)

        if score > meilleur_score:
            meilleur_score = score
            meilleure_image = frame[:, :, ::-1].copy()  # Conversion RGB -> BGR pour cv2.imwrite
            z_optimum = z_estime

        print(
            f"   [{nom_puit}] Z ~ {z_estime:.2f} mm | Score : {score:.1f} | Record : {meilleur_score:.1f}",
            end="\r",
        )

    while True:
        verifier_arret_urgence(ser)
        line = ser.readline().decode("utf-8", errors="ignore").strip()
        if "ok" in line.lower():
            break

    ser.write(b"M400\n")
    while True:
        verifier_arret_urgence(ser)
        line = ser.readline().decode("utf-8", errors="ignore").strip()
        if "ok" in line.lower():
            break

    print(f"\n   -> Z optimal pour {nom_puit} : {z_optimum:.3f} mm (Score : {meilleur_score:.1f})")

    photo_finale = os.path.join(dossier_sortie, f"{nom_puit}_cycle{cycle}_OPTIMUM.jpg")
    if meilleure_image is not None:
        cv2.imwrite(photo_finale, meilleure_image)

    # Remontée de dégagement
    movej(x_cellule, y_cellule, z_debut_scan, feedrate=3000)
    return z_optimum


# ================================================================= CAPTURE DIRECTE (CYCLES >= 2)
def capturer_direct_optimum(
    x_cellule: float,
    y_cellule: float,
    z_optimum: float,
    nom_puit: str,
    cycle: int,
    dossier_sortie: str,
    z_degagement: float = 20.0,
):
    movej(x_cellule, y_cellule, z_degagement, feedrate=3000)
    movej(x_cellule, y_cellule, z_optimum, feedrate=1500)
    time.sleep(0.15)

    frame = picam2.capture_array()
    photo_finale = os.path.join(dossier_sortie, f"{nom_puit}_cycle{cycle}_DIRECT.jpg")
    cv2.imwrite(photo_finale, frame[:, :, ::-1])
    print(f"  [{nom_puit}] Photo directe à Z={z_optimum:.3f} mm -> {os.path.basename(photo_finale)}")

    movej(x_cellule, y_cellule, z_degagement, feedrate=3000)


# ================================================================= EXÉCUTION PRINCIPALE
if __name__ == "__main__":
    try:
        # 1. Configuration automatique selon le format choisi sur l'IHM
        if args.puits == 6:
            lignes, colonnes, pas_puits = 2, 3, 39.1
            lettres = ["A", "B"]
        elif args.puits == 96:
            lignes, colonnes, pas_puits = 8, 12, 9.0
            lettres = ["A", "B", "C", "D", "E", "F", "G", "H"]
        else:  # Plaque 24 puits standard
            lignes, colonnes, pas_puits = 4, 6, 19.3
            lettres = ["A", "B", "C", "D"]

        NB_CYCLES = args.cycles
        INTERVALLE_MINUTES = args.intervalle

        # Dossier horodaté pour enregistrer les acquisitions
        horodatage = datetime.now().strftime("Scan_%Y%m%d_%H%M%S")
        dossier_sortie = os.path.join(os.path.expanduser("~/BCHIR_MABTOUL/EnderScope_images"), horodatage)
        os.makedirs(dossier_sortie, exist_ok=True)

        # 2. Repères mécaniques standardisés :
        # X = 128.0 reste la colonne 1 (gauche)
        # Y_bas = 163.0 était l'ancienne rangée basse -> on remonte sur Y pour que A1 soit en haut
        x_depart = 128.0
        y_ligne_basse = 163.0
        y_depart_A = y_ligne_basse + ((lignes - 1) * pas_puits)

        z_haut = 40.0
        z_debut_scan = 20.0
        z_fin_scan = 10.0

        j_depart()
        picam2.start()
        time.sleep(0.5)

        memoire_z_optimum = {}
        total_puits = lignes * colonnes

        # Déplacement simultané multi-axes vers la garde haute au-dessus du puits A1
        print(f"\nPositionnement initial au-dessus de A1 : X={x_depart:.1f}, Y={y_depart_A:.1f}, Z={z_haut:.1f} mm")
        movej(x_depart, y_depart_A, z_haut, feedrate=3000)
        movej(x_depart, y_depart_A, z_debut_scan, feedrate=3000)

        for cycle in range(1, NB_CYCLES + 1):
            t_debut_cycle = time.time()
            print(f"\n================ CYCLE {cycle}/{NB_CYCLES} (Plaque {args.puits} puits) ================")

            compteur = 1
            for row in range(lignes):
                for col in range(colonnes):
                    # X avance de gauche à droite (col 1 -> N)
                    x_actuel = x_depart + (col * pas_puits)
                    # Y descend de la ligne haute A vers la ligne basse (row A -> D)
                    y_actuel = y_depart_A - (row * pas_puits)
                    nom_puit = f"Puit_{lettres[row]}{col + 1}"

                    if cycle == 1:
                        print(f"\n>>> [Autofocus] {nom_puit} ({compteur}/{total_puits}) | X={x_actuel:.1f}, Y={y_actuel:.1f} <<<")
                        z_trouve = scanner_puit(
                            x_cellule=x_actuel,
                            y_cellule=y_actuel,
                            z_debut_scan=z_debut_scan,
                            z_fin_scan=z_fin_scan,
                            feedrate_scan=60.0,
                            nom_puit=nom_puit,
                            cycle=cycle,
                            dossier_sortie=dossier_sortie,
                        )
                        memoire_z_optimum[nom_puit] = z_trouve
                    else:
                        z_cible = memoire_z_optimum[nom_puit]
                        print(f"\n>>> [Direct] {nom_puit} ({compteur}/{total_puits}) -> Z={z_cible:.2f} mm <<<")
                        capturer_direct_optimum(
                            x_cellule=x_actuel,
                            y_cellule=y_actuel,
                            z_optimum=z_cible,
                            nom_puit=nom_puit,
                            cycle=cycle,
                            dossier_sortie=dossier_sortie,
                            z_degagement=z_debut_scan,
                        )

                    compteur += 1

            if cycle < NB_CYCLES:
                picam2.stop()
                duree_scan = time.time() - t_debut_cycle
                temps_attente = (INTERVALLE_MINUTES * 60) - duree_scan
                if temps_attente > 0:
                    print(f"\n[PAUSE] Attente de {temps_attente/60:.1f} min avant le cycle {cycle + 1}...")
                    fin_pause = time.time() + temps_attente
                    while time.time() < fin_pause:
                        verifier_arret_urgence(ser)
                        time.sleep(0.5)
                picam2.start()
                time.sleep(0.5)

        print("\n=== ACQUISITION TERMINÉE AVEC SUCCÈS ===")

    except KeyboardInterrupt as e:
        print(f"\n[INTERRUPTION] {e}")
    finally:
        end()