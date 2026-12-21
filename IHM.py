#!/usr/bin/env python3
"""
enderscope_ihm.py - Interface tactile légère (800x480) pour écran 7" Raspberry Pi.
Inclut le cadran circulaire rotatif pour l'axe E, la carte 2D X/Y et la jauge Z.
"""
import math
import os
import queue
import subprocess
import sys
import threading
import time
from datetime import datetime
import pygame
import pygame.gfxdraw

try:
    import serial
except ImportError:
    serial = None

try:
    from picamera2 import Picamera2
except ImportError:
    Picamera2 = None

# ================================================================= RÉGLAGES
DOSSIER_SCRIPTS = os.path.dirname(os.path.abspath(__file__))
SCRIPT_PUITS = os.path.join(DOSSIER_SCRIPTS, "scan_puits_timelapse.py")
SCRIPT_LAME = os.path.join(DOSSIER_SCRIPTS, "scan_lame_stitching.py")
STOP_FLAG = os.path.join(DOSSIER_SCRIPTS, "STOP.flag")

PORT_ENDER = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB0"
BAUD = 115200

LIMITES = {"X": (0.0, 235.0), "Y": (0.0, 235.0), "Z": (0.0, 230.0)}
VITESSE = {"X": 3000, "Y": 3000, "Z": 300, "E": 600}

LARGEUR, HAUTEUR = 800, 480
DOSSIER_IMAGES = os.path.expanduser("~/BCHIR_MABTOUL/EnderScope_images")
APERCU = (360, 240)

# Palette Thème Clair
BG_APP = (241, 245, 249)
BG_CARD = (255, 255, 255)
BG_SUB = (226, 232, 240)
BORDER = (180, 195, 212)
TXT_DARK = (15, 23, 42)
TXT_MUTED = (90, 105, 125)
BLUE = (2, 132, 199)
TEAL = (13, 148, 136)
AMBER = (217, 119, 6)
RED = (225, 29, 72)


# ======================================================= LIAISON IMPRIMANTE
class Imprimante:
    def __init__(self, port, baud):
        self.port = port
        self.baud = baud
        self.ser = None
        self.simulation = True
        self.position = {"X": 0.0, "Y": 0.0, "Z": 20.0, "E": 0.0}
        self.en_mouvement = False
        self.statut = "Prêt"
        self.consignes = queue.Queue(maxsize=1)
        self.connecter()
        threading.Thread(target=self._boucle, daemon=True).start()

    def connecter(self):
        if self.ser is not None:
            return
        try:
            if serial is None:
                raise RuntimeError("pyserial absent")
            self.ser = serial.Serial(self.port, self.baud, timeout=0.5)
            time.sleep(2)
            self.ser.reset_input_buffer()
            self.simulation = False
            self.statut = "Prêt"
        except Exception:
            self.ser = None
            self.simulation = True
            self.statut = "Hors-ligne (Test)"

    def liberer_port(self):
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
            self.simulation = True
            self.statut = "Script externe actif..."

    def envoyer(self, commande, timeout=8):
        if self.simulation or not self.ser:
            return []
        self.ser.reset_input_buffer()
        self.ser.write((commande + "\n").encode())
        reponse, debut = [], time.time()
        while time.time() - debut < timeout:
            ligne = self.ser.readline().decode(errors="ignore").strip()
            if not ligne:
                time.sleep(0.01)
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

    def deplacer_relatif(self, axe, delta):
        if self.en_mouvement or self.consignes.full():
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
        self.statut = "ARRÊT URGENCE"
        if not self.simulation and self.ser:
            self.ser.write(b"M112\n")

    def _boucle(self):
        while True:
            action, axe, valeur = self.consignes.get()
            self.en_mouvement = True
            try:
                if action == "HOME":
                    self.statut = "Origine G28..."
                    if self.simulation:
                        time.sleep(0.2)
                        self.position = {
                            "X": 0.0, "Y": 0.0, "Z": 0.0, "E": 0.0}
                    else:
                        self.envoyer("G28", timeout=25)
                        self.envoyer("G90", timeout=3)
                        self.position = {
                            "X": 0.0, "Y": 0.0, "Z": 0.0, "E": 0.0}
                elif action == "MOVE":
                    self.statut = f"Mouvement {axe}..."
                    if self.simulation:
                        time.sleep(0.06)
                        self.position[axe] = valeur
                    else:
                        self.envoyer(
                            f"G1 {axe}{valeur:.3f} F{VITESSE[axe]}", timeout=10)
                        self.envoyer("M400", timeout=10)
                        self.position[axe] = valeur
                elif action == "MOVE_E":
                    self.statut = "Rotation E..."
                    if self.simulation:
                        time.sleep(0.06)
                        self.position["E"] = valeur
                    else:
                        self.envoyer("M302 S0", timeout=3)
                        self.envoyer(
                            f"G1 E{valeur:.2f} F{VITESSE['E']}", timeout=10)
                        self.envoyer("M400", timeout=10)
                        self.position["E"] = valeur
                self.statut = "Prêt" if not self.simulation else "Hors-ligne (Test)"
            except Exception as err:
                self.statut = f"Erreur : {err}"
            self.en_mouvement = False

    def fermer(self):
        if not self.simulation and self.ser:
            self.envoyer("M84", timeout=2)
            self.ser.close()


# ================================================================== CAMÉRA
class CameraLegere:
    def __init__(self):
        self.cam = None
        self.ouverte = False

    def basculer(self):
        if self.ouverte:
            self.liberer()
        else:
            try:
                if Picamera2 is None:
                    return
                self.cam = Picamera2()
                cfg = self.cam.create_preview_configuration(
                    main={"size": APERCU, "format": "RGB888"})
                self.cam.configure(cfg)
                self.cam.start()
                self.ouverte = True
            except Exception:
                self.cam = None
                self.ouverte = False

    def liberer(self):
        if self.cam is not None:
            try:
                if self.ouverte:
                    self.cam.stop()
                self.cam.close()
            except Exception:
                pass
            self.cam = None
            self.ouverte = False

    def image(self):
        if not self.ouverte or self.cam is None:
            return None
        rgb = self.cam.capture_array("main")[:, :, ::-1].copy()
        return pygame.image.frombuffer(rgb.tobytes(), (rgb.shape[1], rgb.shape[0]), "RGB")

    def capturer(self):
        if not self.ouverte or self.cam is None:
            return None
        os.makedirs(DOSSIER_IMAGES, exist_ok=True)
        chemin = os.path.join(
            DOSSIER_IMAGES, datetime.now().strftime("manuel_%Y%m%d_%H%M%S.jpg"))
        self.cam.capture_file(chemin)
        return chemin


# ============================================================ COMPOSANTS TACTILES
class BoutonTactile:
    def __init__(self, rect, texte, couleur_active, fond=BG_CARD, txt_col=TXT_DARK, rayon=10, sous_texte=""):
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
        if self.maintenu and not pygame.mouse.get_pressed()[0] and (pygame.time.get_ticks() - self.appui > 350):
            self.maintenu = False

        enfonce = self.maintenu or (pygame.time.get_ticks() - self.appui < 150)
        est_actif = actif or enfonce

        if not est_actif:
            pygame.draw.rect(ecran, (203, 213, 225), self.rect.move(
                0, 3), border_radius=self.rayon)

        draw_rect = self.rect.move(0, 2) if enfonce else self.rect
        fond = self.couleur_actif if est_actif else self.fond
        bord = self.couleur_actif if est_actif else BORDER

        pygame.draw.rect(ecran, fond, draw_rect, border_radius=self.rayon)
        pygame.draw.rect(ecran, bord, draw_rect, width=2,
                         border_radius=self.rayon)

        col_texte = (255, 255, 255) if est_actif else self.txt_col
        if self.sous_texte and f_sub:
            lbl1 = police.render(self.texte, True, col_texte)
            lbl2 = f_sub.render(self.sous_texte, True,
                                col_texte if est_actif else TXT_MUTED)
            ecran.blit(lbl1, lbl1.get_rect(
                center=(draw_rect.centerx, draw_rect.centery - 8)))
            ecran.blit(lbl2, lbl2.get_rect(
                center=(draw_rect.centerx, draw_rect.centery + 10)))
        else:
            lbl = police.render(self.texte, True, col_texte)
            ecran.blit(lbl, lbl.get_rect(center=draw_rect.center))

    def touche(self, pos):
        if self.rect.inflate(8, 8).collidepoint(pos):
            self.appui = pygame.time.get_ticks()
            self.maintenu = True
            return True
        return False


def dessiner_jauge_lineaire(ecran, rect, axe, valeur, f_bold, f_small):
    mini, maxi = LIMITES[axe]
    ecran.blit(f_bold.render(f"{axe} :", True, TXT_DARK), (rect.x, rect.y))
    lbl_val = f_small.render(
        f"{valeur:.1f} / {int(maxi)} mm", True, TEAL if axe == "Z" else BLUE)
    ecran.blit(lbl_val, lbl_val.get_rect(topright=(rect.right, rect.y)))

    piste = pygame.Rect(rect.x, rect.y + 16, rect.w, 8)
    pygame.draw.rect(ecran, BG_SUB, piste, border_radius=4)
    ratio = max(0.0, min(1.0, (valeur - mini) / (maxi - mini)))
    rempli_w = int(piste.w * ratio)
    if rempli_w > 0:
        pygame.draw.rect(ecran, TEAL if axe == "Z" else BLUE,
                         (piste.x, piste.y, rempli_w, piste.h), border_radius=4)

    cx, cy = piste.x + rempli_w, piste.centery
    pygame.gfxdraw.filled_circle(ecran, cx, cy, 5, (255, 255, 255))
    pygame.gfxdraw.aacircle(ecran, cx, cy, 5, TXT_DARK)


def dessiner_cadran_rotation(ecran, rect, angle_deg, f_small):
    """Dessine un cadran circulaire lissé indiquant l'angle réel du moteur E (0 à 360°)."""
    angle_mod = angle_deg % 360.0
    ecran.blit(f_small.render("Rot E :", True, TXT_DARK), (rect.x, rect.y))
    lbl_ang = f_small.render(f"{angle_mod:.0f}°", True, AMBER)
    ecran.blit(lbl_ang, lbl_ang.get_rect(topright=(rect.right, rect.y)))

    cx = rect.centerx
    cy = rect.y + 26
    rayon = 14

    # Cercle extérieur lissé
    pygame.gfxdraw.filled_circle(ecran, cx, cy, rayon, BG_SUB)
    pygame.gfxdraw.aacircle(ecran, cx, cy, rayon, BORDER)

    # Aiguille / repère rotatif (0° en haut, sens horaire)
    rad = math.radians(angle_mod - 90)
    px = int(cx + (rayon - 2) * math.cos(rad))
    py = int(cy + (rayon - 2) * math.sin(rad))
    pygame.draw.line(ecran, AMBER, (cx, cy), (px, py), 2)
    pygame.gfxdraw.filled_circle(ecran, px, py, 3, AMBER)
    pygame.gfxdraw.filled_circle(ecran, cx, cy, 2, TXT_DARK)


def dessiner_mouvement_tete(ecran, rect, pos_x, pos_y, pos_z, f_small):
    """Affiche en temps réel la position de la tête sur le plateau (X/Y) et sa hauteur (Z)."""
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
        pygame.draw.line(ecran, BG_SUB, (gx, plateau.y + 1),
                         (gx, plateau.bottom - 1), 1)
        pygame.draw.line(ecran, BG_SUB, (plateau.x + 1, gy),
                         (plateau.right - 1, gy), 1)

    rx = plateau.x + int((pos_x / LIMITES["X"][1]) * plateau.w)
    ry = plateau.bottom - int((pos_y / LIMITES["Y"][1]) * plateau.h)
    pygame.draw.line(ecran, BLUE, (rx, plateau.y), (rx, plateau.bottom), 1)
    pygame.draw.line(ecran, BLUE, (plateau.x, ry), (plateau.right, ry), 1)
    pygame.gfxdraw.filled_circle(ecran, rx, ry, 5, BLUE)
    pygame.gfxdraw.aacircle(ecran, rx, ry, 5, TXT_DARK)

    col_z = pygame.Rect(plateau.right + 10, plateau.y, 10, cote)
    pygame.draw.rect(ecran, BG_CARD, col_z, border_radius=4)
    pygame.draw.rect(ecran, BORDER, col_z, width=1, border_radius=4)

    zy = col_z.bottom - int((pos_z / LIMITES["Z"][1]) * col_z.h)
    pygame.draw.rect(ecran, TEAL, (col_z.x - 2, zy - 3,
                     col_z.w + 4, 6), border_radius=2)

    lbl = f_small.render(
        f"X:{int(pos_x)} Y:{int(pos_y)} Z:{int(pos_z)}", True, TXT_DARK)
    ecran.blit(lbl, (rect.x + marge, rect.bottom - 15))


# ======================================================================= MAIN
def main():
    pygame.init()
    ecran = pygame.display.set_mode((LARGEUR, HAUTEUR))
    pygame.display.set_caption("EnderScope Tactile 7\"")

    f_titre = pygame.font.SysFont("Segoe UI", 20, bold=True)
    f_sec = pygame.font.SysFont("Segoe UI", 15, bold=True)
    f_btn = pygame.font.SysFont("Segoe UI", 15, bold=True)
    f_small = pygame.font.SysFont("Segoe UI", 12)

    imprimante = Imprimante(PORT_ENDER, BAUD)
    camera = CameraLegere()
    processus_actif = None

    onglet_actif = "PILOTAGE"
    btn_tab_pilotage = BoutonTactile(
        (145, 6, 175, 44), "1. Pilotage Axes", BLUE)
    btn_tab_scan = BoutonTactile((330, 6, 175, 44), "2. Lancer Scan", BLUE)
    btn_urgence = BoutonTactile(
        (520, 6, 185, 44), "ARRÊT URGENCE", RED, fond=RED, txt_col=(255, 255, 255))
    btn_quitter = BoutonTactile(
        (715, 6, 75, 44), "Quitter", BORDER, fond=BG_CARD)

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
    btns_pas = {val: BoutonTactile(
        (142 + i * 56, 394, 50, 48), f"{val}", BLUE) for i, val in enumerate(pas_valeurs)}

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

    # Onglet 1 : Aperçu Caméra
    zone_cam = pygame.Rect(406, 96, APERCU[0], APERCU[1])
    btn_cam_toggle = BoutonTactile((406, 368, 175, 64), "Activer Caméra", BLUE)
    btn_capturer = BoutonTactile((591, 368, 175, 64), "Prendre Photo", TEAL)

    # Onglet 2 : Lanceur de Scripts Externes
    supports = [
        ("Plaque 6 puits (2×3)", "puits", "6"),
        ("Plaque 24 puits (4×6)", "puits", "24"),
        ("Plaque 96 puits (8×12)", "puits", "96"),
        ("Lame de microscope", "lame", "1"),
    ]
    idx_support = 1
    btns_supports = [BoutonTactile((24, 112 + i * 74, 345, 62), nom, BLUE)
                     for i, (nom, _, _) in enumerate(supports)]

    cycles = 2
    intervalle = 15
    btn_cyc_m = BoutonTactile((430, 145, 64, 58), "-", BLUE)
    btn_cyc_p = BoutonTactile((696, 145, 64, 58), "+", BLUE)
    btn_int_m = BoutonTactile((430, 240, 64, 58), "-", BLUE)
    btn_int_p = BoutonTactile((696, 240, 64, 58), "+", BLUE)

    btn_lancer_script = BoutonTactile(
        (430, 326, 330, 62), "Démarrer le Scan", TEAL, fond=TEAL, txt_col=(255, 255, 255))
    btn_stopper_script = BoutonTactile(
        (430, 396, 330, 46), "Arrêter le Scan", RED)

    tous_les_boutons = [
        btn_tab_pilotage, btn_tab_scan, btn_urgence, btn_quitter,
        btn_yp, btn_ym, btn_xm, btn_xp, btn_zp, btn_zm, btn_em, btn_ep, btn_home,
        btn_cam_toggle, btn_capturer, btn_cyc_m, btn_cyc_p, btn_int_m, btn_int_p,
        btn_lancer_script, btn_stopper_script
    ] + list(btns_pas.values()) + btns_supports

    message_bas = "Système prêt — Mode économie de RAM"
    horloge = pygame.time.Clock()
    en_marche = True

    def relacher_tous_boutons():
        for b in tous_les_boutons:
            b.maintenu = False

    def lancer_script_externe():
        nonlocal processus_actif, message_bas
        if processus_actif is not None and processus_actif.poll() is None:
            return
        if os.path.exists(STOP_FLAG):
            os.remove(STOP_FLAG)

        camera.liberer()
        imprimante.liberer_port()

        _, type_scan, nb_puits = supports[idx_support]
        if type_scan == "puits":
            cmd = [sys.executable, SCRIPT_PUITS, "--puits", nb_puits,
                   "--cycles", str(cycles), "--intervalle", str(intervalle)]
        else:
            cmd = [sys.executable, SCRIPT_LAME]

        if not os.path.exists(cmd[1]):
            message_bas = f"Script absent : {os.path.basename(cmd[1])}"
            imprimante.connecter()
            return

        processus_actif = subprocess.Popen(cmd)
        message_bas = f"Exécution : {os.path.basename(cmd[1])}"

    def executer_appui(pos):
        nonlocal onglet_actif, pas_actuel, idx_support, cycles, intervalle, processus_actif, message_bas, en_marche

        if btn_urgence.touche(pos):
            if processus_actif is not None and processus_actif.poll() is None:
                with open(STOP_FLAG, "w") as f:
                    f.write("STOP")
                processus_actif.kill()
                processus_actif.wait(timeout=1)
                processus_actif = None
                imprimante.connecter()
            imprimante.arret_urgence()
            message_bas = "ARRÊT D'URGENCE ACTIVÉ"
            return

        if btn_quitter.touche(pos):
            en_marche = False
            return

        if btn_tab_pilotage.touche(pos):
            onglet_actif = "PILOTAGE"
            return
        if btn_tab_scan.touche(pos):
            onglet_actif = "SCAN"
            return

        if onglet_actif == "PILOTAGE":
            for val, btn in btns_pas.items():
                if btn.touche(pos):
                    pas_actuel = val
                    return
            for btn_j, axe, sens in boutons_jog:
                if btn_j.touche(pos):
                    delta = sens if axe == "E" else sens * pas_actuel
                    imprimante.deplacer_relatif(axe, delta)
                    return
            if btn_home.touche(pos):
                imprimante.home()
            elif btn_cam_toggle.touche(pos):
                camera.basculer()
            elif btn_capturer.touche(pos):
                chemin = camera.capturer()
                message_bas = f"Photo : {os.path.basename(chemin)}" if chemin else "Activez d'abord la caméra"

        elif onglet_actif == "SCAN":
            for i, btn_s in enumerate(btns_supports):
                if btn_s.touche(pos):
                    idx_support = i
                    return
            if btn_cyc_m.touche(pos) and cycles > 1:
                cycles -= 1
            elif btn_cyc_p.touche(pos) and cycles < 99:
                cycles += 1
            elif btn_int_m.touche(pos) and intervalle > 1:
                intervalle -= 5 if intervalle > 5 else 1
            elif btn_int_p.touche(pos) and intervalle < 240:
                intervalle += 5
            elif btn_lancer_script.touche(pos):
                lancer_script_externe()
            elif btn_stopper_script.touche(pos) and processus_actif is not None:
                with open(STOP_FLAG, "w") as f:
                    f.write("STOP")
                processus_actif.terminate()
                processus_actif = None
                imprimante.connecter()
                message_bas = "Scan interrompu"

    while en_marche:
        if processus_actif is not None and processus_actif.poll() is not None:
            processus_actif = None
            imprimante.connecter()
            message_bas = "Scan terminé — Contrôle rendu à l'IHM"

        for ev in pygame.event.get():
            if ev.type == pygame.QUIT or (ev.type == pygame.KEYDOWN and ev.key == pygame.K_ESCAPE):
                en_marche = False
            elif ev.type == pygame.MOUSEBUTTONDOWN and ev.button == 1:
                executer_appui(ev.pos)
            elif ev.type == pygame.FINGERDOWN:
                executer_appui((int(ev.x * LARGEUR), int(ev.y * HAUTEUR)))
            elif ev.type in (pygame.MOUSEBUTTONUP, pygame.FINGERUP):
                relacher_tous_boutons()

        if onglet_actif == "PILOTAGE" and not imprimante.en_mouvement:
            if pygame.mouse.get_pressed()[0]:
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
        ecran.blit(f_titre.render("EnderScope", True, TXT_DARK), (14, 16))

        btn_tab_pilotage.dessiner(
            ecran, f_btn, actif=(onglet_actif == "PILOTAGE"))
        btn_tab_scan.dessiner(ecran, f_btn, actif=(onglet_actif == "SCAN"))
        btn_urgence.dessiner(ecran, f_btn)
        btn_quitter.dessiner(ecran, f_small)

        if onglet_actif == "PILOTAGE":
            pygame.draw.rect(
                ecran, BG_CARD, (10, 64, 366, 386), border_radius=12)
            pygame.draw.rect(ecran, BORDER, (10, 64, 366, 386),
                             width=1, border_radius=12)

            # 3 jauges linéaires pour les axes X, Y, Z
            for i, axe in enumerate(("X", "Y", "Z")):
                dessiner_jauge_lineaire(
                    ecran, pygame.Rect(18, 72 + i * 28, 195, 26),
                    axe, imprimante.position[axe], f_small, f_small
                )

            # Cadran rotatif circulaire pour l'axe E
            dessiner_cadran_rotation(
                ecran, pygame.Rect(18, 156, 195, 42),
                imprimante.position["E"], f_small
            )

            # Carte 2D X/Y + Hauteur Z en temps réel
            dessiner_mouvement_tete(
                ecran, pygame.Rect(222, 72, 144, 122),
                imprimante.position["X"], imprimante.position["Y"], imprimante.position["Z"], f_small
            )

            pygame.draw.line(ecran, BG_SUB, (18, 202), (366, 202), 1)

            for b in (btn_yp, btn_ym, btn_xm, btn_xp, btn_zp, btn_zm, btn_em, btn_ep, btn_home):
                b.dessiner(ecran, f_btn)

            for val, btn in btns_pas.items():
                btn.dessiner(ecran, f_small, actif=(pas_actuel == val))

            # Panneau Droit : Aperçu Caméra
            pygame.draw.rect(
                ecran, BG_CARD, (388, 64, 400, 386), border_radius=12)
            pygame.draw.rect(ecran, BORDER, (388, 64, 400, 386),
                             width=1, border_radius=12)
            ecran.blit(f_sec.render("Aperçu Caméra en direct",
                       True, TXT_DARK), (406, 72))

            img_cam = camera.image()
            if img_cam is not None:
                ecran.blit(img_cam, zone_cam)
            else:
                pygame.draw.rect(ecran, BG_APP, zone_cam, border_radius=8)
                pygame.draw.rect(ecran, BORDER, zone_cam,
                                 width=1, border_radius=8)
                lbl_off = f_sec.render(
                    "Caméra en veille (0 Mo RAM)", True, TXT_MUTED)
                ecran.blit(lbl_off, lbl_off.get_rect(center=zone_cam.center))

            btn_cam_toggle.texte = "Couper Caméra" if camera.ouverte else "Activer Caméra"
            btn_cam_toggle.dessiner(ecran, f_btn, actif=camera.ouverte)
            btn_capturer.dessiner(ecran, f_btn)

        elif onglet_actif == "SCAN":
            pygame.draw.rect(
                ecran, BG_CARD, (12, 66, 372, 382), border_radius=12)
            pygame.draw.rect(ecran, BORDER, (12, 66, 372, 382),
                             width=1, border_radius=12)
            ecran.blit(f_sec.render(
                "1. Choisir le support", True, TXT_DARK), (24, 80))

            for i, btn_s in enumerate(btns_supports):
                btn_s.dessiner(ecran, f_btn, actif=(idx_support == i))

            pygame.draw.rect(
                ecran, BG_CARD, (398, 66, 390, 382), border_radius=12)
            pygame.draw.rect(ecran, BORDER, (398, 66, 390, 382),
                             width=1, border_radius=12)
            ecran.blit(f_sec.render("2. Réglages & Exécution",
                       True, TXT_DARK), (430, 80))

            if supports[idx_support][1] == "puits":
                ecran.blit(f_small.render("Nombre de cycles :",
                           True, TXT_MUTED), (430, 122))
                btn_cyc_m.dessiner(ecran, f_titre)
                lbl_c = f_titre.render(f"{cycles} cycles", True, TXT_DARK)
                ecran.blit(lbl_c, lbl_c.get_rect(center=(595, 174)))
                btn_cyc_p.dessiner(ecran, f_titre)

                ecran.blit(f_small.render(
                    "Intervalle entre cycles :", True, TXT_MUTED), (430, 216))
                btn_int_m.dessiner(ecran, f_titre)
                lbl_i = f_titre.render(f"{intervalle} min", True, TXT_DARK)
                ecran.blit(lbl_i, lbl_i.get_rect(center=(595, 269)))
                btn_int_p.dessiner(ecran, f_titre)
            else:
                ecran.blit(f_btn.render(
                    "Scan panoramique de lame", True, BLUE), (430, 160))
                ecran.blit(f_small.render(
                    "Exécute scan_lame_stitching.py", True, TXT_MUTED), (430, 190))

            en_cours = processus_actif is not None and processus_actif.poll() is None
            btn_lancer_script.texte = "Scan en cours..." if en_cours else "Démarrer le Scan"
            btn_lancer_script.dessiner(ecran, f_btn, actif=en_cours)
            if en_cours:
                btn_stopper_script.dessiner(ecran, f_btn)

        ecran.blit(f_small.render(
            f"État : {imprimante.statut}  |  {message_bas}", True, TXT_MUTED), (14, 458))

        pygame.display.flip()
        horloge.tick(15)

    if processus_actif is not None and processus_actif.poll() is None:
        processus_actif.terminate()
    camera.liberer()
    imprimante.fermer()
    pygame.quit()


if __name__ == "__main__":
    main()
