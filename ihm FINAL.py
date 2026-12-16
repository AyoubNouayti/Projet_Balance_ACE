# ENIB ACE 2026-2027 - Groupe B-4


import argparse
import collections
import csv
import json
import math
import os
import queue
import random
import re
import statistics
import threading
import time
import tkinter as tk
from datetime import datetime
from tkinter import ttk, filedialog, messagebox

import matplotlib
matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
import numpy as np


try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None

# ---------------------------------------------------------------------------
# Modele theorique : lame console + pont de jauges + AD620
#   eps   = 6 m g (l - x_jauges) / (E b h^2)
#   Vpont = Valim K eps        (pont complet, 4 jauges actives)
#   Vm    = Vref + G Vpont     avec G = 1 + 49,4 kOhm / Rg
# Donnees du groupe : lame alu 30 x 1 mm, L = 300 mm, E = 70 GPa, l repere depuis les jauges
# ---------------------------------------------------------------------------
HERE = os.path.dirname(os.path.abspath(__file__))

PARAMETRES = {
    "E_Pa": 70e9, "b_m": 0.03, "h_m": 0.001, "L_m": 0.3, "x_jauges_m": 0.015, "nu": 0.33,
    "K_jauge": 2.0, "R_jauge_ohm": 350.0, "montage": "pont_complet_flexion", "V_alim_pont_V": 3.3,
    "Rg_ohm": 100.0, "V_ref_V": 0.3, "V_adc_max_V": 3.3, "g": 9.81, "masse_max_kg": 0.1, "l_test_m": 0.275,
    "k_g_par_V": 0.0,   # coefficient etalonne (0 = celui de la carte)
    "masse_support_g": 0.0,   # poids du support bleu, trouve par l'etalonnage Z + J
}

SERVO_MAX_DEG = 270.0      # servo 270 deg, sens horaire (gere par la carte)
MASSE_SERVO_G = 90         # masse qui donne 270 deg

MONTAGES = {
    "quart_de_pont": lambda nu: 0.25,
    "demi_pont": lambda nu: 0.5,
    "pont_complet_flexion": lambda nu: 1.0,
    "pont_complet_poisson": lambda nu: (1.0 + nu) / 2.0,
}


def charger_parametres():
    """Valeurs par defaut, remplacees par parametres.json s'il existe a cote du programme."""
    p = dict(PARAMETRES)
    chemin = os.path.join(HERE, "parametres.json")
    if os.path.exists(chemin):
        try:
            with open(chemin, encoding="utf-8") as f:
                p.update({k: v for k, v in json.load(f).items() if not k.startswith("_")})
        except (OSError, ValueError):
            pass
    return p


def gain_ad620(rg):
    return 1.0 + 49400.0 / rg


def rg_pour_gain(g):
    return 49400.0 / (g - 1.0)


def deformation(masse_kg, l_m, p):
    """Deformation au droit des jauges (sans unite)."""
    bras = max(l_m - p["x_jauges_m"], 0.0)
    F = masse_kg * p["g"]
    return 6.0 * F * bras / (p["E_Pa"] * p["b_m"] * p["h_m"] ** 2)


def fleche(masse_kg, l_m, p):
    """Fleche sous la masse (poutre console, charge a la distance l de l'encastrement)."""
    I = p["b_m"] * p["h_m"] ** 3 / 12
    return masse_kg * p["g"] * l_m ** 3 / (3 * p["E_Pa"] * I)


def contrainte(masse_kg, l_m, p):
    return deformation(masse_kg, l_m, p) * p["E_Pa"]


def tension_pont(masse_kg, l_m, p, montage=None):
    m = montage or p["montage"]
    return p["V_alim_pont_V"] * p["K_jauge"] * deformation(masse_kg, l_m, p) * MONTAGES[m](p["nu"])


def tension_mesure(masse_kg, l_m, p, montage=None, rg=None):
    """Vm en sortie AD620 (V), avec saturation approx. de l'AD620 (+/-5 V : ~ -3.8..+3.8 V)
    et pleine echelle de l'ADC."""
    G = gain_ad620(rg or p["Rg_ohm"])
    v = p["V_ref_V"] + G * tension_pont(masse_kg, l_m, p, montage)
    return min(max(v, -3.8), 3.8)


def sensibilite_g_par_V(l_m, p, rg=None):
    """Coefficient de la balance (g par volt) pour une masse posee a l."""
    dv = tension_mesure(0.1, l_m, p, rg=rg) - tension_mesure(0.0, l_m, p, rg=rg)
    return 100.0 / dv if dv else float("inf")


POSITION_ETALONNAGE_M = 0.300


def corriger_masse_position(masse_g, l_m, p):
    """Ramene la masse mesuree a la reference d'etalonnage situee a 300 mm."""
    bras_ref = POSITION_ETALONNAGE_M - p["x_jauges_m"]
    bras_mesure = l_m - p["x_jauges_m"]
    if bras_ref <= 0 or bras_mesure <= 0:
        raise ValueError("La masse doit etre placee au-dela des jauges.")
    return masse_g * bras_ref / bras_mesure


def dimensionner(p, masse_max_kg=None, l_max=None, marge_V=0.3):
    """Gain qui amene la pleine charge a (Vadc_max - marge) sans saturer."""
    masse_max_kg = masse_max_kg or p.get("masse_max_kg", 0.1)
    l_max = l_max or p.get("l_test_m", p["L_m"] - 0.01)
    vp = tension_pont(masse_max_kg, l_max, p)
    excursion = p["V_adc_max_V"] - marge_V - p["V_ref_V"]
    G = excursion / vp
    return G, rg_pour_gain(G), vp


def resume(p):
    G, rg, vp = dimensionner(p)
    mm = p.get("masse_max_kg", 0.1)
    mg = mm * 1000
    lignes = []
    lignes.append("=== Lame ===")
    lignes.append(f"E = {p['E_Pa']/1e9:.0f} GPa, b = {p['b_m']*1e3:.1f} mm, h = {p['h_m']*1e3:.2f} mm, "
                  f"L = {p['L_m']*1e3:.0f} mm, jauges a x_g = {p['x_jauges_m']*1e3:.0f} mm")
    l_max = p.get("l_test_m", p["L_m"] - 0.01)
    eps = deformation(mm, l_max, p)
    lignes.append(f"{mg:.0f} g a l = {l_max*1e3:.0f} mm : eps = {eps*1e6:.0f} um/m, "
                  f"sigma = {contrainte(mm, l_max, p)/1e6:.1f} MPa, fleche = {fleche(mm, l_max, p)*1e3:.1f} mm")
    lignes.append("=== Pont ===")
    for m in MONTAGES:
        lignes.append(f"  {m:24s} : Vpont({mg:.0f} g) = {tension_pont(mm, l_max, p, m)*1e3:7.3f} mV")
    lignes.append("=== Conditionneur ===")
    lignes.append(f"Gain ideal pour {mg:.0f} g -> {p['V_adc_max_V']-0.3:.1f} V : G = {G:.0f}  (Rg = {rg:.0f} Ohm)")
    Gc = gain_ad620(p["Rg_ohm"])
    lignes.append(f"Rg choisi = {p['Rg_ohm']:.0f} Ohm -> G = {Gc:.1f}")
    lignes.append(f"Resolution ADC : 1 LSB = {3.3/4096*1e3:.3f} mV -> "
                  f"{3.3/4096/Gc/p['V_alim_pont_V']/p['K_jauge']*1e6:.2f} um/m")
    lignes.append(f"Coefficient balance a l_max : {sensibilite_g_par_V(l_max, p):.1f} g/V "
                  f"(-> commande firmware K{int(sensibilite_g_par_V(l_max, p)*1000)})")
    lignes.append(f"Resolution en masse a l_max : {3.3/4096*sensibilite_g_par_V(l_max, p):.2f} g / LSB")
    return "\n".join(lignes)


BAUD = 115200
PLEINE_ECHELLE_G = 100.0   # boite de poids 100 g, lame 30 x 1 mm
G_TERRE = 9.81

FOND = "#eef1f5"
CARTE = "#ffffff"
BORD = "#d5dbe3"
TEXTE = "#1c2733"
GRIS = "#5f6b7a"
BLEU = "#1f5fa8"
ROUGE = "#c0392b"
VERT = "#1e8449"
ORANGE = "#ca6f1e"
VIOLET = "#6c3483"

ANCIEN_FORMAT = re.compile(r"brut\s*=\s*(-?\d+).*?volts\s*=\s*(-?[\d.]+)"
                           r"(?:.*?poids\s*=\s*(-?[\d.]+)\s*g)?(?:.*?angle\s*=\s*(-?[\d.]+))?", re.I)


# ---------------------------------------------------------------------------
# Trames serie
# ---------------------------------------------------------------------------
def decoder_trame(ligne):
    """$D,t_ms,adc*16,Vm_uV,masse_dg,angle_ddeg  /  $P,k*1000,tare_uV,fs,mode  /  $OK,.. $ERR,.. $I,..
    L'ancien format 'brut=... volts=... poids=... g angle=...' est aussi accepte."""
    ligne = ligne.strip()
    if not ligne:
        return None
    if ligne.startswith("$"):
        ch = ligne[1:].split(",")
        try:
            if ch[0] == "D" and len(ch) == 6:
                # masse deja corrigee de la position par la carte
                return {"type": "D", "adc": int(ch[2]) / 16.0, "vm": int(ch[3]) / 1e6,
                        "masse": int(ch[4]) / 10.0, "angle": int(ch[5]) / 10.0, "brut": ligne,
                        "corrige": True}
            if ch[0] == "P" and len(ch) in (5, 7, 9):
                d = {"type": "P", "g_per_v": int(ch[1]) / 1000.0, "tare": int(ch[2]) / 1e6,
                     "fs": int(ch[3]), "mode": int(ch[4]), "brut": ligne}
                if len(ch) == 7:
                    d["x_jauges_mm"] = int(ch[5]) / 10.0
                    d["l_mm"] = int(ch[6])
                if len(ch) == 9:
                    d["x_jauges_mm"] = int(ch[5]) / 10.0
                    d["l_mm"] = int(ch[6])
                    d["support_g"] = int(ch[7]) / 10.0
                    d["l_tare_mm"] = int(ch[8])
                return d
        except ValueError:
            return None
        return {"type": "MSG", "brut": ligne}
    m = ANCIEN_FORMAT.search(ligne)
    if m:
        return {"type": "D", "adc": float(m.group(1)), "vm": float(m.group(2)),
                "masse": float(m.group(3) or 0), "angle": float(m.group(4) or 0), "brut": ligne,
                "corrige": False}
    return {"type": "MSG", "brut": ligne}


class Liaison:
    def __init__(self, port):
        self.ser = serial.Serial(port, BAUD, timeout=0.1)
        self.q = queue.Queue()
        self.actif = True
        threading.Thread(target=self._lire, daemon=True).start()

    def _lire(self):
        tampon = b""
        while self.actif:
            try:
                tampon += self.ser.read(256)
            except Exception:
                if self.actif:
                    self.q.put({"type": "ERREUR"})
                break
            while b"\n" in tampon:
                l, tampon = tampon.split(b"\n", 1)
                t = decoder_trame(l.decode("ascii", "ignore"))
                if t:
                    self.q.put(t)

    def envoyer(self, cmd):
        self.ser.write((cmd + "\n").encode("ascii"))

    def fermer(self):
        self.actif = False
        try:
            self.ser.close()
        except Exception:
            pass


class Simulateur:
    """Remplace la carte : Vm calculee avec le modele de la lame + bruit + derive lente.
    Meme calcul que le firmware : position (L), jauges (X, Z/J), support (M), zero automatique."""

    SUPPORT_REEL_G = 6.0     # poids du support bleu dans la simulation

    def __init__(self, p):
        self.p = p
        self.q = queue.Queue()
        self.masse_kg, self.l_m = 0.0, p.get("l_test_m", 0.275)   # position reelle du support
        self.l_cmd, self.l_tare, self.tare_pos_connue = 300.0, 300.0, False
        self.xj = p["x_jauges_m"] * 1000
        self.ms = 0.0
        self.z = None
        self.g_per_v = sensibilite_g_par_V(0.3, p)
        self.tare, self.fs, self.mode, self.angle, self.angle_man = None, MASSE_SERVO_G, 1, 0.0, 0.0
        self.t0 = time.time()
        self._vf = 0.0
        self.hist = collections.deque(maxlen=25)
        self.actif = True
        self.q.put({"type": "MSG", "brut": "$I,simulation B-4"})
        threading.Thread(target=self._boucle, daemon=True).start()

    def _f(self, l):
        return (300.0 - self.xj) / max(l - self.xj, 5.0)

    def _lecture(self):
        return (self._vf - (self.tare or 0)) * self.g_per_v

    def _masse(self):
        f, ft = self._f(self.l_cmd), self._f(self.l_tare)
        return self._lecture() * f + self.ms * (f / ft - 1)

    def _boucle(self):
        vf = None
        while self.actif:
            derive = 0.002 * math.sin((time.time() - self.t0) / 30)
            vm = tension_mesure(self.masse_kg + self.SUPPORT_REEL_G / 1000, self.l_m, self.p) \
                + derive + random.gauss(0, 0.0003)
            vf = vm if vf is None else vf + (vm - vf) * 0.3
            self._vf = vf
            if self.tare is None:
                self.tare = vf
            m = self._masse()
            self.hist.append(m)
            kf = self.g_per_v * self._f(self.l_cmd)
            if len(self.hist) == 25 and max(self.hist) - min(self.hist) < 0.3 and abs(m) < 1.0:
                self.tare += 0.05 * m / kf
                m = self._masse()
            cible = {1: m * SERVO_MAX_DEG / self.fs, 2: self.angle_man}.get(self.mode, 0.0)
            cible = max(0.0, min(SERVO_MAX_DEG, cible))
            if abs(cible - self.angle) >= 1.0 or cible in (0.0, SERVO_MAX_DEG):
                self.angle = cible
            ligne = "$D,%d,%d,%d,%d,%d" % (int((time.time() - self.t0) * 1000), int(vf / 3.3 * 4096 * 16),
                                           int(vf * 1e6), int(round(m * 10)), int(self.angle * 10))
            self.q.put(decoder_trame(ligne))
            time.sleep(0.02)

    def envoyer(self, cmd):
        c, arg = cmd[0].upper(), cmd[1:]
        try:
            v = int(float(arg or 0))
        except ValueError:
            v = 0
        dv = self._vf - (self.tare or 0)
        ok = True
        if c == "T":
            self.tare, self.l_tare, self.tare_pos_connue = self._vf, self.l_cmd, True
            self.hist.clear()
        elif c == "C":
            f, ft = self._f(self.l_cmd), self._f(self.l_tare)
            if v > 0 and abs(dv) > 0.002:
                self.g_per_v = (v - self.ms * (f / ft - 1)) / (dv * f)
            else:
                ok = False
        elif c == "Z":
            ok = abs(self.l_cmd - self.l_tare) >= 50
            if ok:
                self.z = (self._lecture(), self.l_cmd)
        elif c == "J":
            ok = False
            if v > 0 and self.z and abs(self.l_cmd - self.z[1]) < 1:
                d = self._lecture() - self.z[0]
                if abs(v - d) > 0.5:
                    xj = (v * self.l_cmd - 300 * d) / (v - d)
                    if 0 <= xj < self.l_cmd - 10:
                        self.xj = xj
                        self.ms = max(0.0, self.z[0] * (300 - xj) / (self.z[1] - self.l_tare))
                        ok = True
        elif c == "M":
            self.ms = v / 10
        elif c == "K":
            self.g_per_v = v / 1000
        elif c == "L":
            self.l_cmd = float(v)
            if not self.tare_pos_connue:
                self.l_tare, self.tare_pos_connue = self.l_cmd, True
        elif c == "X":
            self.xj = float(v)
        elif c == "F":
            self.fs = v
        elif c == "S":
            self.mode = 1 if arg == "1" else 0
        elif c == "A":
            self.mode, self.angle_man = 2, float(v)
        if c != "?":
            self.q.put({"type": "MSG", "brut": ("$OK," if ok else "$ERR,") + c})
        self.q.put(decoder_trame("$P,%d,%d,%d,%d,%d,%d,%d,%d" % (
            self.g_per_v * 1000, (self.tare or 0) * 1e6, self.fs, self.mode, self.xj * 10 + 0.5,
            self.l_cmd, self.ms * 10 + 0.5, self.l_tare)))

    def fermer(self):
        self.actif = False


# ---------------------------------------------------------------------------
# Elements graphiques
# ---------------------------------------------------------------------------
class Cadran(tk.Canvas):
    """Cadran gradue, 0 en haut, sens horaire sur 330 degres, aiguille amortie."""
    BALAYAGE = 330.0

    def __init__(self, parent, fs=PLEINE_ECHELLE_G, taille=320):
        super().__init__(parent, width=taille, height=taille, bg=CARTE, highlightthickness=0)
        self.fs = fs
        self.valeur = 0.0
        self.cible = 0.0
        self.crete = 0.0
        self.unite = "g"
        self.coef_unite = 1.0

    def regler(self, fs=None, unite=None):
        if fs:
            self.fs = max(10.0, float(fs))
        if unite:
            self.unite = unite
            self.coef_unite = G_TERRE / 1000.0 if unite == "N" else 1.0

    def _pas(self):
        for majeur in (1, 2, 5, 10, 20, 50, 100, 200, 500, 1000):
            if self.fs / majeur <= 10:
                return majeur, majeur / 5
        return 1000, 200

    def _pt(self, cx, cy, r, g):
        a = math.radians(-90 + self.BALAYAGE * max(0.0, min(g, self.fs)) / self.fs)
        return cx + r * math.cos(a), cy + r * math.sin(a)

    def animer(self):
        d = self.cible - self.valeur
        self.valeur = self.cible if abs(d) < 0.05 else self.valeur + 0.3 * d
        self.dessiner()

    def dessiner(self):
        self.delete("all")
        w, h = self.winfo_width(), self.winfo_height()
        if w < 50:
            w = h = int(self["width"])
        cote = min(w, h) - 16
        cx, cy, r = w / 2, h / 2, cote / 2
        self.create_oval(cx - r, cy - r, cx + r, cy + r, fill="#fbfcfd", outline=BORD, width=3)
        # arc colore : vert jusqu'a 80 %, orange jusqu'a 100 %
        for debut, fin, coul in ((0, 0.8, "#b9e2c8"), (0.8, 1.0, "#f5cba7")):
            self.create_arc(cx - r * 0.92, cy - r * 0.92, cx + r * 0.92, cy + r * 0.92,
                            start=90 - self.BALAYAGE * debut, extent=-self.BALAYAGE * (fin - debut),
                            style="arc", outline=coul, width=8)
        majeur, mineur = self._pas()
        n = int(round(self.fs / mineur))
        for i in range(n + 1):
            g = i * mineur
            maj = abs(g / majeur - round(g / majeur)) < 1e-6
            x1, y1 = self._pt(cx, cy, r * (0.72 if maj else 0.80), g)
            x2, y2 = self._pt(cx, cy, r * 0.88, g)
            self.create_line(x1, y1, x2, y2, fill=TEXTE, width=3 if maj else 1)
            if maj:
                xt, yt = self._pt(cx, cy, r * 0.60, g)
                self.create_text(xt, yt, text="%g" % g, fill=TEXTE, font=("Arial", max(8, int(cote * 0.04)), "bold"))
        # repere de crete
        if self.crete > 0:
            x1, y1 = self._pt(cx, cy, r * 0.88, self.crete)
            x2, y2 = self._pt(cx, cy, r * 0.97, self.crete)
            self.create_line(x1, y1, x2, y2, fill=ORANGE, width=4)
        xa, ya = self._pt(cx, cy, r * 0.56, self.valeur)
        coul = ROUGE if self.valeur <= self.fs else "#7b241c"
        self.create_line(cx, cy, xa, ya, fill=coul, width=max(3, int(cote * 0.015)), capstyle="round")
        rc = r * 0.05
        self.create_oval(cx - rc, cy - rc, cx + rc, cy + rc, fill=coul, outline="")


class VueLame(tk.Canvas):
    """Lame encastree deformee + masse a la position l + jauges + bras du servo."""

    def __init__(self, parent, p, hauteur=230):
        super().__init__(parent, height=hauteur, bg=CARTE, highlightthickness=0)
        self.p = p
        self.masse = 0.0
        self.l_mm = p.get("l_test_m", 0.275) * 1000
        self.angle = 0.0
        self.angle_aff = 0.0
        self.fs = PLEINE_ECHELLE_G

    def animer(self):
        self.angle_aff += 0.35 * (self.angle - self.angle_aff)
        self.dessiner()

    def dessiner(self):
        self.delete("all")
        w = max(self.winfo_width(), 400)
        h = max(self.winfo_height(), 200)
        L = self.p["L_m"] * 1000
        x0, y0 = 70, max(70, int(h * 0.35))
        larg = w - 280
        ech = larg / L
        # encastrement
        self.create_rectangle(x0 - 40, y0 - 40, x0, y0 + 40, fill="#a6acaf", outline="")
        for k in range(8):
            self.create_line(x0 - 40, y0 - 40 + 10 * k, x0 - 50, y0 - 30 + 10 * k, fill="#7f8c8d")
        # deformee d'une poutre console chargee en a (fleche exageree pour la lecture)
        a = max(1.0, min(self.l_mm, L))
        fleche_max = 55.0 * max(-0.2, min(self.masse / self.fs, 1.3))
        ref = a * a * (3 * L - a)
        pts = []
        for i in range(41):
            x = L * i / 40
            if x <= a:
                y = x * x * (3 * a - x)
            else:
                y = a * a * (3 * x - a)
            pts += [x0 + x * ech, y0 + fleche_max * y / ref]
        self.create_line(*pts, fill="#566573", width=7, capstyle="round")
        # jauges (couleur selon la deformation)
        xg = max(self.p["x_jauges_m"] * 1000, 15.0)
        t = max(0.0, min(abs(self.masse) / self.fs, 1.0))
        coul = "#%02x%02x%02x" % (int(80 + 175 * t), int(160 - 120 * t), int(220 - 180 * t))
        self.create_rectangle(x0 + xg * ech - 10, y0 - 8, x0 + xg * ech + 10, y0 - 3, fill=coul, outline="")
        self.create_rectangle(x0 + xg * ech - 10, y0 + 3, x0 + xg * ech + 10, y0 + 8, fill=coul, outline="")
        self.create_text(x0 + xg * ech, y0 - 20, text="jauges", fill=GRIS, font=("Arial", 8))
        # masse posee
        i_a = min(40, int(round(a / L * 40)))
        xm, ym = pts[2 * i_a], pts[2 * i_a + 1]
        if self.masse > 0.5:
            haut = 14 + 26 * min(self.masse / self.fs, 1.2)
            self.create_rectangle(xm - 14, ym - 4 - haut, xm + 14, ym - 4, fill="#7f8c8d", outline="#566573")
            self.create_text(xm, ym - 4 - haut / 2, text="%.0f" % self.masse, fill="white", font=("Arial", 8, "bold"))
            self.create_line(xm, ym - 50 - haut, xm, ym - 10 - haut, arrow="last", width=2, fill=ROUGE)
        # cote l
        self.create_line(x0, y0 + 75, x0 + a * ech, y0 + 75, arrow="both", fill=GRIS)
        self.create_text(x0 + a * ech / 2, y0 + 88, text="l = %.0f mm" % a, fill=GRIS, font=("Arial", 9))
        # servo
        sx, sy = w - 110, y0 + 30
        self.create_rectangle(sx - 45, sy - 25, sx + 45, sy + 25, fill="#2e4053", outline="")
        self.create_text(sx, sy + 95, text="servo 270 deg (sens horaire)", fill=GRIS, font=("Arial", 9))
        ang = math.radians(225 - self.angle_aff)
        bx, by = sx + 70 * math.cos(ang), sy - 70 * math.sin(ang)
        self.create_arc(sx - 72, sy - 72, sx + 72, sy + 72, start=-45, extent=270, style="arc", outline=BORD, width=2)
        for d in (0, 90, 180, 270):
            ra = math.radians(225 - d)
            self.create_text(sx + 84 * math.cos(ra), sy - 84 * math.sin(ra), text=str(d), fill=GRIS, font=("Arial", 7))
        self.create_line(sx, sy, bx, by, width=8, fill="#f4f6f7", capstyle="round")
        self.create_line(sx, sy, bx, by, width=4, fill=VERT, capstyle="round")
        self.create_oval(sx - 7, sy - 7, sx + 7, sy + 7, fill="white", outline=TEXTE)
        self.create_text(sx, sy - 98, text="%.1f deg" % self.angle_aff, fill=VERT, font=("Arial", 11, "bold"))


class Carte(tk.Frame):
    def __init__(self, parent, titre, unite, couleur):
        super().__init__(parent, bg=CARTE, highlightbackground=BORD, highlightthickness=1, padx=12, pady=6)
        tk.Label(self, text=titre.upper(), bg=CARTE, fg=GRIS, font=("Arial", 8, "bold")).pack(anchor="w")
        self.val = tk.Label(self, text="-", bg=CARTE, fg=couleur, font=("Arial", 19, "bold"))
        self.val.pack(anchor="w")
        self.unite = tk.Label(self, text=unite, bg=CARTE, fg=GRIS, font=("Arial", 8))
        self.unite.pack(anchor="w")

    def mettre(self, texte, couleur=None):
        self.val.configure(text=texte)
        if couleur:
            self.val.configure(fg=couleur)


# ---------------------------------------------------------------------------
# Application
# ---------------------------------------------------------------------------
class Application(tk.Tk):
    def __init__(self, simu=False):
        super().__init__()
        self.title("Balance a jauges et commande haptique - ENIB ACE groupe B-4")
        self.geometry("1320x820")
        self.minsize(1150, 720)
        self.configure(bg=FOND)
        self.p = charger_parametres()
        self.liaison = None
        self.n_trames = 0
        self.t_debit = time.time()
        self.t0 = time.time()
        self.hist_t = collections.deque(maxlen=6000)
        self.hist_m = collections.deque(maxlen=6000)
        self.hist_v = collections.deque(maxlen=6000)
        self.fenetre_stab = collections.deque(maxlen=25)
        self.derniere = None
        self.decalage = 0.0
        self.crete = 0.0
        self.pause = False
        self.journal_csv = None
        self.points = []
        self.capture = None
        self.stable_depuis = None
        self.haptique_pts = collections.deque(maxlen=400)
        self.attente_sauvegarde = False
        self.t_renvoi_l = time.time()
        self._style()
        self._construire()
        self.bind("<Key-t>", lambda e: self._tare())
        self.bind("<Key-T>", lambda e: self._tare())
        self.bind("<space>", lambda e: self._basculer_pause())
        self.bind("<Control-s>", lambda e: self._export_csv())
        self.protocol("WM_DELETE_WINDOW", self._quitter)
        self.after(50, self._tick)
        self.after(30, self._animer)
        self.after(150, self._redessiner_courbes)
        self.after(100, self._verif_capture)
        if simu:
            self._lancer_simu()

    def _style(self):
        s = ttk.Style(self)
        try:
            s.theme_use("clam")
        except tk.TclError:
            pass
        s.configure(".", background=FOND, foreground=TEXTE, font=("Segoe UI", 10))
        s.configure("TNotebook", background=FOND, borderwidth=0)
        s.configure("TNotebook.Tab", padding=(14, 6), font=("Segoe UI", 10, "bold"))
        s.map("TNotebook.Tab", background=[("selected", CARTE)])
        s.configure("TButton", padding=(10, 5))
        s.configure("Bleu.TButton", foreground="white", background=BLEU)
        s.map("Bleu.TButton", background=[("active", "#174a85")])
        s.configure("Rouge.TButton", foreground="white", background=ROUGE)
        s.map("Rouge.TButton", background=[("active", "#922b21")])
        s.configure("Carte.TLabelframe", background=CARTE, bordercolor=BORD)
        s.configure("Carte.TLabelframe.Label", background=CARTE, foreground=TEXTE, font=("Segoe UI", 10, "bold"))
        s.configure("TCheckbutton", background=CARTE)
        s.configure("TRadiobutton", background=CARTE)

    def _cadre(self, parent, titre, **pack):
        f = ttk.LabelFrame(parent, text=titre, style="Carte.TLabelframe", padding=8)
        f.pack(**pack)
        return f

    # ------------------------------------------------------------------ construction
    def _construire(self):
        haut = tk.Frame(self, bg=FOND, padx=12, pady=6)
        haut.pack(fill="x")
        tk.Label(haut, text="IHM", bg=FOND, fg=TEXTE,
                 font=("Segoe UI", 17, "bold")).pack(side="left")
        tk.Label(haut, text="  ", bg=FOND, fg=GRIS).pack(side="left")
        self.led = tk.Canvas(haut, width=16, height=16, bg=FOND, highlightthickness=0)
        self.led.pack(side="right", padx=(6, 0))
        self.lb_etat = tk.Label(haut, text="DECONNECTEE", bg=FOND, fg=ROUGE, font=("Segoe UI", 10, "bold"))
        self.lb_etat.pack(side="right")
        self.lb_debit = tk.Label(haut, text="", bg=FOND, fg=GRIS)
        self.lb_debit.pack(side="right", padx=12)
        self._led(ROUGE)

        cnx = tk.Frame(self, bg=FOND, padx=12)
        cnx.pack(fill="x")
        ttk.Label(cnx, text="Port :").pack(side="left")
        self.cb_port = ttk.Combobox(cnx, width=44, state="readonly")
        self.cb_port.pack(side="left", padx=6)
        ttk.Button(cnx, text="Actualiser", command=self._lister_ports).pack(side="left")
        ttk.Label(cnx, text="  %d bauds" % BAUD).pack(side="left")
        self.bt_cnx = ttk.Button(cnx, text="Connecter", style="Bleu.TButton", command=self._connecter)
        self.bt_cnx.pack(side="right")
        ttk.Button(cnx, text="Mode simulation", command=self._lancer_simu).pack(side="right", padx=6)
        self._lister_ports()

        cartes = tk.Frame(self, bg=FOND, padx=12, pady=8)
        cartes.pack(fill="x")
        self.c_masse = Carte(cartes, "Masse", "grammes (g)", BLEU)
        self.c_force = Carte(cartes, "Force", "newtons (N)", BLEU)
        self.c_vm = Carte(cartes, "Tension Vm", "volts, sortie AD620", VIOLET)
        self.c_adc = Carte(cartes, "ADC", "sur 4095 (12 bits)", ORANGE)
        self.c_angle = Carte(cartes, "Servo", "degres", VERT)
        self.c_stab = Carte(cartes, "Etat mesure", "stabilite sur 0,5 s", GRIS)
        for i, c in enumerate((self.c_masse, self.c_force, self.c_vm, self.c_adc, self.c_angle, self.c_stab)):
            c.grid(row=0, column=i, sticky="ew", padx=(0 if i == 0 else 8, 0))
            cartes.columnconfigure(i, weight=1)

        bas = tk.Frame(self, bg=FOND, padx=12, pady=6)
        bas.pack(side="bottom", fill="x")
        ttk.Button(bas, text="TARE  (T)", style="Bleu.TButton", command=self._tare).pack(side="left")
        ttk.Button(bas, text="Zero d'affichage", command=self._zero_affichage).pack(side="left", padx=6)
        ttk.Button(bas, text="RAZ crete / stats", command=self._raz_stats).pack(side="left")
        self.bt_rec = ttk.Button(bas, text="Enregistrer les mesures", command=self._basculer_enregistrement)
        self.bt_rec.pack(side="left", padx=6)
        self.lb_info = tk.Label(bas, text="", bg=FOND, fg=GRIS)
        self.lb_info.pack(side="left", padx=8)

        self.nb = ttk.Notebook(self)
        self.nb.pack(fill="both", expand=True, padx=12)
        self._onglet_balance()
        self._onglet_courbes()
        self._onglet_essais()
        self._onglet_haptique()
        self._onglet_reglages()
        self._onglet_journal()

    def _onglet_balance(self):
        f = tk.Frame(self.nb, bg=FOND)
        self.nb.add(f, text="Balance")
        g = self._cadre(f, "Cadran", side="left", fill="y", padx=(0, 8), pady=8)
        self.cadran = Cadran(g)
        self.cadran.pack()
        self.lb_lecture = tk.Label(g, text="0 g", bg=CARTE, fg=TEXTE, font=("Arial", 26, "bold"))
        self.lb_lecture.pack()
        self.lb_cadran = tk.Label(g, text="En attente des mesures", bg=CARTE, fg=GRIS)
        self.lb_cadran.pack(pady=(4, 0))
        u = tk.Frame(g, bg=CARTE)
        u.pack(pady=4)
        self.unite = tk.StringVar(value="g")
        for txt in ("g", "N"):
            ttk.Radiobutton(u, text="affichage en " + txt, value=txt, variable=self.unite,
                            command=lambda: self.cadran.regler(unite=self.unite.get())).pack(side="left", padx=6)
        self.barre = tk.Canvas(g, height=22, bg=CARTE, highlightthickness=0)
        self.barre.pack(fill="x", pady=(6, 0))

        d = tk.Frame(f, bg=FOND)
        d.pack(side="left", fill="both", expand=True, pady=8)
        v = self._cadre(d, "Lame et servomoteur ", fill="both", expand=True)
        self.vue = VueLame(v, self.p)
        self.vue.pack(fill="both", expand=True)
        pos = tk.Frame(v, bg=CARTE)
        pos.pack(fill="x")
        tk.Label(pos, text="Position de la masse l (mm) :", bg=CARTE).pack(side="left")
        self.sc_l = tk.Scale(pos, from_=0, to=int(self.p["L_m"] * 1000), orient="horizontal", resolution=5,
                             bg=CARTE, highlightthickness=0, command=self._changer_l)
        self.sc_l.set(int(self.p.get("l_test_m", 0.275) * 1000))
        self.sc_l.pack(side="left", fill="x", expand=True, padx=6)
        self.cadre_simu = tk.Frame(v, bg=CARTE)
        tk.Label(self.cadre_simu, text="Simulation, masse posee (g) :", bg=CARTE, fg=BLEU).pack(side="left")
        self.sc_m = tk.Scale(self.cadre_simu, from_=0, to=110, orient="horizontal", resolution=1, bg=CARTE,
                             highlightthickness=0, command=self._changer_masse_simu)
        self.sc_m.pack(side="left", fill="x", expand=True, padx=6)

        st = self._cadre(d, "Statistiques depuis la derniere RAZ", fill="x", pady=(8, 0))
        self.lb_stats = {}
        for i, nom in enumerate(("Minimum", "Maximum (crete)", "Moyenne", "Ecart-type", "Nombre de points")):
            tk.Label(st, text=nom, bg=CARTE, fg=GRIS, font=("Arial", 8, "bold")).grid(row=0, column=i, sticky="w", padx=10)
            lb = tk.Label(st, text="-", bg=CARTE, fg=TEXTE, font=("Arial", 13, "bold"))
            lb.grid(row=1, column=i, sticky="w", padx=10)
            st.columnconfigure(i, weight=1)
            self.lb_stats[nom] = lb
        self.stats = []

    def _onglet_courbes(self):
        f = tk.Frame(self.nb, bg=FOND)
        self.nb.add(f, text="Courbes temps reel")
        barre = tk.Frame(f, bg=FOND, pady=6)
        barre.pack(fill="x")
        self.bt_pause = ttk.Button(barre, text="Pause  (Espace)", command=self._basculer_pause)
        self.bt_pause.pack(side="left")
        ttk.Label(barre, text="   Fenetre :").pack(side="left")
        self.duree = tk.IntVar(value=30)
        for s in (10, 30, 60, 120):
            ttk.Radiobutton(barre, text="%d s" % s, value=s, variable=self.duree).pack(side="left", padx=3)
        self.voir_th = tk.BooleanVar(value=True)
        ttk.Checkbutton(barre, text="Afficher Vm theorique pour (masse, l)", variable=self.voir_th).pack(side="left", padx=14)
        ttk.Button(barre, text="Exporter l'image", command=lambda: self._sauver_fig(self.fig_rt, "B-4-courbes.png")).pack(side="right")
        c = self._cadre(f, "Masse et tension de mesure", fill="both", expand=True)
        self.fig_rt = Figure(figsize=(8, 4.5), dpi=90)
        self.fig_rt.patch.set_facecolor(CARTE)
        self.ax_m = self.fig_rt.add_subplot(211)
        self.ax_v = self.fig_rt.add_subplot(212, sharex=self.ax_m)
        for a, lab in ((self.ax_m, "Masse (g)"), (self.ax_v, "Vm (V)")):
            a.set_ylabel(lab)
            a.grid(alpha=.3)
            a.set_facecolor("#f8fafc")
        self.ax_v.set_xlabel("Temps (s)")
        (self.ln_m,) = self.ax_m.plot([], [], color=BLEU, lw=1.5)
        (self.ln_v,) = self.ax_v.plot([], [], color=VIOLET, lw=1.5)
        self.ln_th = self.ax_v.axhline(np.nan, color=ORANGE, ls="--", lw=1, label="theorie")
        self.fig_rt.tight_layout()
        self.cv_rt = FigureCanvasTkAgg(self.fig_rt, c)
        self.cv_rt.get_tk_widget().pack(fill="both", expand=True)

    def _onglet_essais(self):
        f = tk.Frame(self.nb, bg=FOND, pady=6)
        self.nb.add(f, text="Essais Vm = f(P) et f(l)")
        h = tk.Frame(f, bg=FOND)
        h.pack(fill="x")
        ttk.Label(h, text="Masse P (g) :").pack(side="left")
        self.e_P = ttk.Combobox(h, width=6, values=[0, 5, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100])
        self.e_P.set("50")
        self.e_P.pack(side="left", padx=4)
        ttk.Label(h, text="l (mm) :").pack(side="left")
        self.e_l = ttk.Entry(h, width=6)
        self.e_l.insert(0, str(int(self.p.get("l_test_m", 0.275) * 1000)))
        self.e_l.pack(side="left", padx=4)
        ttk.Button(h, text="Mesurer le point", style="Bleu.TButton", command=self._mesurer_point).pack(side="left", padx=6)
        self.auto = tk.BooleanVar(value=False)
        ttk.Checkbutton(h, text="capture auto quand stable", variable=self.auto).pack(side="left", padx=4)
        ttk.Button(h, text="Supprimer le dernier", command=self._suppr_point).pack(side="left", padx=6)
        ttk.Button(h, text="Tout effacer", command=self._effacer_points).pack(side="left")
        ttk.Button(h, text="Exporter CSV", command=self._export_csv).pack(side="left", padx=6)
        ttk.Button(h, text="Importer CSV", command=self._import_csv).pack(side="left")
        ttk.Button(h, text="Exporter l'image", command=lambda: self._sauver_fig(self.fig_ex, "B-4-essais.png")).pack(side="left", padx=6)
        self.lb_capture = tk.Label(f, text="Poser la masse, attendre l'etat STABLE puis mesurer.", bg=FOND, fg=GRIS)
        self.lb_capture.pack(anchor="w", pady=(4, 0))
        corps = tk.Frame(f, bg=FOND)
        corps.pack(fill="both", expand=True, pady=4)
        gauche = tk.Frame(corps, bg=FOND)
        gauche.pack(side="left", fill="y")
        self.tv = ttk.Treeview(gauche, columns=("P", "l", "vm", "th", "err"), show="headings", height=14)
        for c, t, w in (("P", "P (g)", 55), ("l", "l (mm)", 55), ("vm", "Vm mes. (V)", 85),
                        ("th", "Vm th. (V)", 85), ("err", "Ecart %", 60)):
            self.tv.heading(c, text=t)
            self.tv.column(c, width=w, anchor="center")
        self.tv.pack(fill="y", expand=True)
        self.lb_reg = tk.Label(gauche, text="", bg=FOND, fg=TEXTE, justify="left", font=("Consolas", 9))
        self.lb_reg.pack(anchor="w", pady=4)
        self.fig_ex = Figure(figsize=(8, 4), dpi=90)
        self.fig_ex.patch.set_facecolor(FOND)
        self.ax_P = self.fig_ex.add_subplot(121)
        self.ax_l = self.fig_ex.add_subplot(122)
        self.cv_ex = FigureCanvasTkAgg(self.fig_ex, corps)
        self.cv_ex.get_tk_widget().pack(side="left", fill="both", expand=True, padx=(8, 0))
        self._tracer_essais()

    def _onglet_haptique(self):
        f = tk.Frame(self.nb, bg=FOND, pady=6)
        self.nb.add(f, text="Commande haptique")
        g = self._cadre(f, "Servomoteur MG90S", side="left", fill="y", padx=(0, 8))
        self.mode_servo = tk.StringVar(value="asservi")
        for txt, val, cmd in (("Asservi a l'effort", "asservi", "S1"), ("Arret", "arret", "S0")):
            ttk.Radiobutton(g, text=txt, value=val, variable=self.mode_servo,
                            command=lambda c=cmd: self._cmd(c)).pack(anchor="w", pady=2)
        ttk.Radiobutton(g, text="Manuel", value="manuel", variable=self.mode_servo,
                        command=lambda: self._cmd("A%d" % self.sc_ang.get())).pack(anchor="w", pady=2)
        tk.Label(g, text="Angle manuel (degres)", bg=CARTE).pack(anchor="w", pady=(10, 0))
        self.sc_ang = tk.Scale(g, from_=0, to=int(SERVO_MAX_DEG), orient="horizontal", length=240, bg=CARTE, highlightthickness=0,
                               command=self._angle_manuel)
        self.sc_ang.pack(anchor="w")
        tk.Label(g, text="Masse donnant 270 degres (g)", bg=CARTE).pack(anchor="w", pady=(10, 0))
        l = tk.Frame(g, bg=CARTE)
        l.pack(anchor="w")
        self.e_fs = ttk.Entry(l, width=7)
        self.e_fs.insert(0, str(MASSE_SERVO_G))
        self.e_fs.pack(side="left")
        ttk.Button(l, text="Appliquer", command=self._appliquer_fs).pack(side="left", padx=6)
        tk.Label(g, text="Loi de commande (calculee par la carte) :\nangle = 270 x masse / masse_max\n"
                         "masse deja corrigee de la position l\nzone morte 1 deg, sens horaire, 50 Hz",
                 bg=CARTE, fg=GRIS, justify="left").pack(anchor="w", pady=10)
        self.lb_haptique = tk.Label(g, text="", bg=CARTE, fg=TEXTE, justify="left", font=("Consolas", 9))
        self.lb_haptique.pack(anchor="w")
        ttk.Button(g, text="Effacer le nuage de points", command=self.haptique_pts.clear).pack(anchor="w", pady=6)

        c = self._cadre(f, "Angle du servo en fonction de la masse mesuree", side="left", fill="both", expand=True)
        self.fig_h = Figure(figsize=(6, 4), dpi=90)
        self.fig_h.patch.set_facecolor(CARTE)
        self.ax_h = self.fig_h.add_subplot(111)
        self.ax_h.set_xlabel("Masse mesuree (g)")
        self.ax_h.set_ylabel("Angle servo (deg)")
        self.ax_h.grid(alpha=.3)
        (self.ln_hc,) = self.ax_h.plot([], [], color=ORANGE, lw=1.5, label="consigne")
        (self.ln_hp,) = self.ax_h.plot([], [], ".", color=VERT, ms=5, alpha=0.5, label="mesure")
        self.ax_h.set_xlim(-5, 110)
        self.ax_h.set_ylim(-5, SERVO_MAX_DEG + 15)
        self.ax_h.legend(loc="upper left")
        self.fig_h.tight_layout()
        self.cv_h = FigureCanvasTkAgg(self.fig_h, c)
        self.cv_h.get_tk_widget().pack(fill="both", expand=True)
        self._maj_consigne(MASSE_SERVO_G)

    def _onglet_reglages(self):
        f = tk.Frame(self.nb, bg=FOND, pady=6)
        self.nb.add(f, text="Reglages")
        col1 = tk.Frame(f, bg=FOND)
        col1.pack(side="left", fill="both", expand=True, padx=(0, 8))
        e = self._cadre(col1, "Etalonnage de la balance", fill="x")
        tk.Label(e, text="1) support VIDE a l = 300 mm (l regle sur 300) : TARE\n"
                         "2) masse connue dans le support, toujours a 300 mm : Etalonner\n"
                         "3) retirer la masse, glisser le support VIDE a 100 mm, regler l sur 100 : Support vide\n"
                         "4) remettre la meme masse dans le support (toujours a 100 mm) : Jauges + support\n"
                         "A faire une seule fois : les resultats sont gardes dans parametres.json.",
                 bg=CARTE, justify="left").grid(row=0, column=0, columnspan=6, sticky="w")
        ttk.Button(e, text="TARE", command=self._tare).grid(row=1, column=0, pady=6, sticky="w")
        self.e_cal = ttk.Combobox(e, width=6, values=[20, 50, 100])
        self.e_cal.set("50")
        self.e_cal.grid(row=1, column=1)
        ttk.Button(e, text="Etalonner (g)", command=self._etalonnage).grid(row=1, column=2, padx=6)
        ttk.Button(e, text="Coefficient theorique", command=self._coef_theorique).grid(row=1, column=3)
        ttk.Button(e, text="Support vide", command=self._support_vide).grid(row=1, column=4, padx=6)
        ttk.Button(e, text="Jauges + support", command=self._etalonnage_jauges).grid(row=1, column=5)
        self.lb_param = tk.Label(e, text="Parametres carte : -", bg=CARTE, fg=GRIS)
        self.lb_param.grid(row=2, column=0, columnspan=6, sticky="w")

        a = self._cadre(col1, "Affichage", fill="x", pady=8)
        tk.Label(a, text="Pleine echelle du cadran (g) :", bg=CARTE).grid(row=0, column=0, sticky="w")
        self.e_fs_cad = ttk.Entry(a, width=7)
        self.e_fs_cad.insert(0, "%g" % PLEINE_ECHELLE_G)
        self.e_fs_cad.grid(row=0, column=1, padx=6)
        tk.Label(a, text="Seuil de stabilite (g) :", bg=CARTE).grid(row=1, column=0, sticky="w", pady=4)
        self.e_seuil = ttk.Entry(a, width=7)
        self.e_seuil.insert(0, "0.5")
        self.e_seuil.grid(row=1, column=1, padx=6)
        ttk.Button(a, text="Appliquer", command=self._appliquer_affichage).grid(row=0, column=2, rowspan=2)

        lp = self._cadre(col1, "Parametres de la lame (parametres.json)", fill="x")
        self.champs = {}
        defs = (("b_m", "Largeur b (mm)", 1000), ("h_m", "Epaisseur h (mm)", 1000), ("L_m", "Longueur L (mm)", 1000),
                ("x_jauges_m", "Position jauges x (mm)", 1000), ("E_Pa", "Module E (GPa)", 1e-9),
                ("Rg_ohm", "Rg (ohm)", 1), ("V_ref_V", "Vref (V)", 1))
        for i, (cle, nom, k) in enumerate(defs):
            tk.Label(lp, text=nom, bg=CARTE).grid(row=i // 2, column=(i % 2) * 2, sticky="w", padx=(0, 4), pady=2)
            en = ttk.Entry(lp, width=9)
            en.insert(0, "%g" % (self.p[cle] * k))
            en.grid(row=i // 2, column=(i % 2) * 2 + 1, padx=(0, 14))
            self.champs[cle] = (en, k)
        ttk.Button(lp, text="Enregistrer et recalculer", command=self._sauver_parametres).grid(row=4, column=0, columnspan=4, pady=6, sticky="w")

        t = self._cadre(f, "Modele theorique", side="left", fill="both", expand=True)
        self.txt_th = tk.Text(t, height=18, font=("Consolas", 9), relief="flat", wrap="none")
        self.txt_th.pack(fill="both", expand=True)
        self._maj_resume()

    def _onglet_journal(self):
        f = tk.Frame(self.nb, bg=FOND, pady=6)
        self.nb.add(f, text="Journal")
        h = tk.Frame(f, bg=FOND)
        h.pack(fill="x")
        ttk.Label(h, text="Commande manuelle :").pack(side="left")
        self.e_cmd = ttk.Entry(h, width=20)
        self.e_cmd.pack(side="left", padx=6)
        self.e_cmd.bind("<Return>", lambda e: self._envoyer_manuel())
        ttk.Button(h, text="Envoyer", command=self._envoyer_manuel).pack(side="left")
        self.voir_d = tk.BooleanVar(value=False)
        ttk.Checkbutton(h, text="afficher aussi les trames de mesure", variable=self.voir_d).pack(side="left", padx=12)
        ttk.Button(h, text="Effacer", command=lambda: self.txt_j.delete("1.0", "end")).pack(side="right")
        tk.Label(f, text="Commandes : T tare, C90 etalonnage, J90 position jauges, K75000 coefficient, L100 position, "
                         "X15 jauges (mm), Z support vide, M60 support (dg), F90 pleine echelle servo, S1/S0 servo, A90 angle manuel, ? parametres",
                 bg=FOND, fg=GRIS).pack(anchor="w", pady=4)
        self.txt_j = tk.Text(f, font=("Consolas", 9), bg="#1c2733", fg="#d5dbe3", insertbackground="white")
        self.txt_j.pack(fill="both", expand=True)

    # ------------------------------------------------------------------ liaison
    def _led(self, coul):
        self.led.delete("all")
        self.led.create_oval(2, 2, 14, 14, fill=coul, outline="")

    def _lister_ports(self):
        self.ports = []
        if serial is not None:
            self.ports = [(p.device, "%s - %s" % (p.device, p.description)) for p in serial.tools.list_ports.comports()]
        self.cb_port.configure(values=[n for _, n in self.ports] or ["Aucun port detecte"])
        self.cb_port.current(0)
        for i, (_, n) in enumerate(self.ports):
            if "stlink" in n.lower().replace("-", ""):
                self.cb_port.current(i)

    def _etat(self, texte, coul):
        self.lb_etat.configure(text=texte, fg=coul)
        self._led(coul)

    def _deconnecter(self):
        if self.liaison:
            self.liaison.fermer()
        self.liaison = None
        self.bt_cnx.configure(text="Connecter")
        self._etat("DECONNECTEE", ROUGE)
        self.cadre_simu.pack_forget()

    def _connecter(self):
        if self.liaison:
            self._deconnecter()
            return
        if serial is None:
            messagebox.showerror("pyserial", "Module manquant : python -m pip install pyserial")
            return
        if not self.ports:
            messagebox.showwarning("Port", "Brancher la Nucleo puis cliquer sur Actualiser.")
            return
        port = self.ports[self.cb_port.current()][0]
        try:
            self.liaison = Liaison(port)
        except Exception as e:
            messagebox.showerror("Connexion", "%s\n\nLe port est peut-etre deja ouvert (PuTTY ?)." % e)
            return
        self.bt_cnx.configure(text="Deconnecter")
        self._etat("CONNECTEE  " + port, VERT)
        self._log("connexion a " + port)
        self.after(300, self._envoyer_config)

    def _lancer_simu(self):
        if self.liaison:
            self._deconnecter()
        self.liaison = Simulateur(self.p)
        self.liaison.l_m = self.sc_l.get() / 1000
        self.liaison.masse_kg = self.sc_m.get() / 1000
        self.bt_cnx.configure(text="Deconnecter")
        self._etat("SIMULATION", BLEU)
        self.cadre_simu.pack(fill="x", pady=(4, 0))
        self._envoyer_config()

    def _cmd(self, c, journal=True):
        if not self.liaison:
            if journal:
                self.lb_info.configure(text="Pas de carte connectee")
            return
        try:
            self.liaison.envoyer(c)
            if journal:
                self._log(">> " + c)
        except Exception as e:
            self._log("erreur d'envoi : %s" % e)

    def _envoyer_config(self):
        """Envoie a la carte : coefficient etalonne, position des jauges, pleine echelle servo, position l."""
        if self.p.get("k_g_par_V"):
            self._cmd("K%d" % round(self.p["k_g_par_V"] * 1000))
        self._cmd("X%d" % round(self.p["x_jauges_m"] * 1000))
        self._cmd("M%d" % round(self.p.get("masse_support_g", 0) * 10))
        try:
            self._cmd("F%d" % int(float(self.e_fs.get())))
        except ValueError:
            pass
        self._cmd("L%d" % self.sc_l.get())
        self._cmd("?")

    def _log(self, txt):
        self.txt_j.insert("end", datetime.now().strftime("%H:%M:%S.%f")[:-3] + "  " + txt + "\n")
        if int(self.txt_j.index("end-1c").split(".")[0]) > 2000:
            self.txt_j.delete("1.0", "500.0")
        self.txt_j.see("end")

    def _envoyer_manuel(self):
        c = self.e_cmd.get().strip()
        if c:
            self._cmd(c)
            self.e_cmd.delete(0, "end")

    # ------------------------------------------------------------------ boucles
    def _tick(self):
        if self.liaison:
            n = 0
            while not self.liaison.q.empty() and n < 500:
                t = self.liaison.q.get()
                n += 1
                if t["type"] == "D":
                    self._mesure(t)
                    if self.voir_d.get():
                        self._log("<< " + t["brut"])
                elif t["type"] == "P":
                    self._log("<< " + t["brut"])
                    txt = "Parametres carte : k = %.1f g/V, tare = %.4f V, servo %d g pour 270 deg, mode %s" % (
                        t["g_per_v"], t["tare"], t["fs"], ("arret", "asservi", "manuel")[min(t["mode"], 2)])
                    if "x_jauges_mm" in t:
                        txt += ", jauges a %.1f mm, l = %d mm" % (t["x_jauges_mm"], t["l_mm"])
                    if "support_g" in t:
                        txt += ", support %.1f g (tare a %d mm)" % (t["support_g"], t["l_tare_mm"])
                    self.lb_param.configure(text=txt)
                    if self.attente_sauvegarde:
                        self._memoriser_etalonnage(t)
                elif t["type"] == "MSG":
                    self._log("<< " + t["brut"])
                    if t["brut"].startswith("$ERR"):
                        self.attente_sauvegarde = False
                        self.lb_info.configure(text="La carte a refuse la commande : " + t["brut"])
                    elif t["brut"].startswith("$I") and not isinstance(self.liaison, Simulateur):
                        self.after(1500, self._envoyer_config)   # la carte a redemarre
                elif t["type"] == "ERREUR":
                    self._deconnecter()
                    self._etat("ERREUR DE LIAISON", ROUGE)
                    self._log("liaison perdue")
                    break
        if self.liaison and time.time() - self.t_renvoi_l >= 2.0:
            self._cmd("L%d" % self.sc_l.get(), journal=False)   # securite si une commande s'est perdue
            self.t_renvoi_l = time.time()
        if time.time() - self.t_debit >= 1.0:
            self.lb_debit.configure(text="%d trames/s" % self.n_trames if self.liaison else "")
            if self.liaison and self.n_trames == 0 and not isinstance(self.liaison, Simulateur):
                self._led(ORANGE)
            elif self.liaison:
                self._led(BLEU if isinstance(self.liaison, Simulateur) else VERT)
            self.n_trames = 0
            self.t_debit = time.time()
        self.after(40, self._tick)

    def _mesure(self, t):
        self.n_trames += 1
        if t.get("corrige", True):
            m = t["masse"] - self.decalage      # la carte a deja corrige la position
        else:
            try:                                 # ancien firmware : correction faite ici
                m = corriger_masse_position(t["masse"] - self.decalage, self.sc_l.get() / 1000, self.p)
            except ValueError as e:
                self.lb_cadran.configure(text=str(e), fg=ROUGE)
                return
        self.derniere = t
        now = time.time() - self.t0
        if not self.pause:
            self.hist_t.append(now)
            self.hist_m.append(m)
            self.hist_v.append(t["vm"])
        self.fenetre_stab.append(m)
        self.stats.append(m)
        if len(self.stats) > 20000:
            self.stats = self.stats[-10000:]
        self.crete = max(self.crete, m)
        if self.capture and time.time() >= self.capture[4]:
            self.capture[1].append(t["vm"])
        if self.journal_csv:
            self.journal_csv[1].writerow(["%.3f" % now, "%.2f" % m, "%.6f" % t["vm"], "%.1f" % t["adc"], "%.1f" % t["angle"]])
        self.haptique_pts.append((m, t["angle"]))

        fs = self.cadran.fs
        self.c_masse.mettre("%.1f" % m)
        self.c_force.mettre("%.3f" % (m * G_TERRE / 1000))
        self.c_vm.mettre("%.4f" % t["vm"])
        self.c_adc.mettre("%.0f" % t["adc"])
        self.c_angle.mettre("%.1f" % t["angle"])
        stable = self._est_stable()
        if t["vm"] < 0.03 or t["vm"] > 3.25:
            self.c_stab.mettre("HORS PLAGE", ROUGE)
            self.lb_cadran.configure(text="Vm = %.2f V : regler UNE FOIS le potentiometre pour ~0,5 V a vide" % t["vm"],
                                     fg=ROUGE)
        elif m > fs:
            self.c_stab.mettre("SURCHARGE", ROUGE)
            self.lb_cadran.configure(text="Hors echelle : retirer de la masse", fg=ROUGE)
        elif stable:
            self.c_stab.mettre("STABLE", VERT)
            self.lb_cadran.configure(text="Mesure stable", fg=VERT)
        else:
            self.c_stab.mettre("EN COURS", ORANGE)
            self.lb_cadran.configure(text="Mesure en cours de stabilisation", fg=ORANGE)
        self.cadran.cible = m
        self.cadran.crete = self.crete
        self.vue.masse = m
        self.vue.angle = t["angle"]
        self._auto_capture(stable, m)

    def _est_stable(self):
        if len(self.fenetre_stab) < self.fenetre_stab.maxlen:
            return False
        try:
            seuil = float(self.e_seuil.get())
        except ValueError:
            seuil = 0.5
        return statistics.pstdev(self.fenetre_stab) < seuil

    def _animer(self):
        self.cadran.animer()
        v = self.cadran.valeur
        self.lb_lecture.configure(text=("%.3f N" % (v * G_TERRE / 1000)) if self.unite.get() == "N" else ("%.0f g" % v),
                                  fg=ROUGE if v > self.cadran.fs else TEXTE)
        self.vue.animer()
        self._barre()
        self.after(30, self._animer)

    def _barre(self):
        c = self.barre
        c.delete("all")
        w = max(c.winfo_width(), 100)
        frac = max(0.0, min(self.cadran.valeur / self.cadran.fs, 1.0))
        c.create_rectangle(0, 4, w, 18, fill="#e5e8e8", outline="")
        coul = VERT if frac < 0.8 else (ORANGE if frac < 1 else ROUGE)
        c.create_rectangle(0, 4, w * frac, 18, fill=coul, outline="")
        c.create_text(w / 2, 11, text="%d %% de la pleine echelle" % (100 * frac), font=("Arial", 8))

    def _redessiner_courbes(self):
        onglet = self.nb.index(self.nb.select())
        if onglet == 0:
            self._maj_stats()
        elif onglet == 1 and len(self.hist_t) > 1:
            d = self.duree.get()
            tf = self.hist_t[-1]
            i0 = 0
            while i0 < len(self.hist_t) and self.hist_t[i0] < tf - d:
                i0 += 1
            ts = list(self.hist_t)[i0:]
            ms = list(self.hist_m)[i0:]
            vs = list(self.hist_v)[i0:]
            if len(ts) > 1:
                self.ln_m.set_data(ts, ms)
                self.ln_v.set_data(ts, vs)
                self.ax_m.set_xlim(tf - d, tf)
                for ax, ys, mini in ((self.ax_m, ms, 2.0), (self.ax_v, vs, 0.005)):
                    lo, hi = min(ys), max(ys)
                    if ax is self.ax_v and self.voir_th.get():
                        th = tension_mesure(max(ms[-1], 0) / 1000, self.sc_l.get() / 1000, self.p) \
                            - self.p["V_ref_V"] + self._zero_mesure()
                        self.ln_th.set_ydata([th, th])
                        lo, hi = min(lo, th), max(hi, th)
                    else:
                        self.ln_th.set_ydata([np.nan, np.nan])
                    marge = max((hi - lo) * 0.15, mini)
                    ax.set_ylim(lo - marge, hi + marge)
                self.cv_rt.draw_idle()
        elif onglet == 3 and self.haptique_pts:
            xs, ys = zip(*self.haptique_pts)
            self.ln_hp.set_data(xs, ys)
            self.cv_h.draw_idle()
            if self.derniere:
                self.lb_haptique.configure(text="masse  : %7.1f g\nangle  : %7.1f deg" % (
                    self.vue.masse, self.derniere["angle"]))
        self.after(150, self._redessiner_courbes)

    def _maj_stats(self):
        s = self.stats
        if not s:
            return
        self.lb_stats["Minimum"].configure(text="%.1f g" % min(s))
        self.lb_stats["Maximum (crete)"].configure(text="%.1f g" % self.crete)
        self.lb_stats["Moyenne"].configure(text="%.1f g" % (sum(s) / len(s)))
        self.lb_stats["Ecart-type"].configure(text="%.2f g" % (statistics.pstdev(s[-500:]) if len(s) > 1 else 0))
        self.lb_stats["Nombre de points"].configure(text=str(len(s)))

    # ------------------------------------------------------------------ actions
    def _tare(self):
        self._cmd("T")
        self.decalage = 0.0
        self._raz_stats()

    def _zero_affichage(self):
        if self.derniere:
            self.decalage = self.derniere["masse"]
            self.lb_info.configure(text="Zero d'affichage : seule l'IHM est modifiee, pas la carte")
            self._raz_stats()

    def _raz_stats(self):
        self.stats = []
        self.crete = 0.0
        self.fenetre_stab.clear()

    def _basculer_pause(self):
        self.pause = not self.pause
        self.bt_pause.configure(text="Reprendre  (Espace)" if self.pause else "Pause  (Espace)")

    def _basculer_enregistrement(self):
        if self.journal_csv:
            self.journal_csv[0].close()
            self.lb_info.configure(text="Enregistrement termine : " + self.journal_csv[2])
            self.journal_csv = None
            self.bt_rec.configure(text="Enregistrer les mesures", style="TButton")
            return
        nom = filedialog.asksaveasfilename(defaultextension=".csv",
                                           initialfile=datetime.now().strftime("B-4-acquisition-%Y%m%d-%H%M%S.csv"))
        if not nom:
            return
        fh = open(nom, "w", newline="", encoding="utf-8")
        w = csv.writer(fh, delimiter=";")
        w.writerow(["t_s", "masse_g", "vm_V", "adc", "angle_deg"])
        self.journal_csv = (fh, w, nom)
        self.bt_rec.configure(text="Arreter l'enregistrement", style="Rouge.TButton")
        self.lb_info.configure(text="Enregistrement en cours : " + os.path.basename(nom))

    def _changer_l(self, v):
        self.vue.l_mm = float(v)
        if isinstance(self.liaison, Simulateur):
            self.liaison.l_m = float(v) / 1000
        if self.liaison:
            self._cmd("L%d" % float(v), journal=False)
            self.t_renvoi_l = time.time()
        if hasattr(self, "e_l"):
            self.e_l.delete(0, "end")
            self.e_l.insert(0, "%d" % float(v))

    def _changer_masse_simu(self, v):
        if isinstance(self.liaison, Simulateur):
            self.liaison.masse_kg = float(v) / 1000

    def _angle_manuel(self, v):
        if self.mode_servo.get() == "manuel":
            self._cmd("A%d" % int(float(v)))

    def _appliquer_fs(self):
        try:
            fs = int(float(self.e_fs.get()))
        except ValueError:
            return
        self._cmd("F%d" % fs)
        self._maj_consigne(fs)

    def _maj_consigne(self, fs):
        x = np.linspace(-5, 110, 100)
        self.ln_hc.set_data(x, np.clip(SERVO_MAX_DEG * x / fs, 0, SERVO_MAX_DEG))
        self.cv_h.draw_idle()

    def _coef_theorique(self):
        k = sensibilite_g_par_V(POSITION_ETALONNAGE_M, self.p)
        self.attente_sauvegarde = True
        self._cmd("K%d" % (k * 1000))

    def _etalonnage(self):
        if abs(self.sc_l.get() - POSITION_ETALONNAGE_M * 1000) > 2.5:
            messagebox.showwarning("Etalonnage", "Placer la masse et regler l sur 300 mm avant l'etalonnage.")
            return
        self.attente_sauvegarde = True
        self._cmd("C" + self.e_cal.get().strip())

    def _support_vide(self):
        if self.sc_l.get() > 200:
            messagebox.showwarning("Support vide", "Glisser le support VIDE vers 100 mm et regler l sur 100.")
            return
        self._cmd("Z")
        self.lb_info.configure(text="Support vide memorise : remettre la masse dans le support puis 'Jauges + support'")

    def _etalonnage_jauges(self):
        if self.sc_l.get() > 200:
            messagebox.showwarning("Jauges + support", "Laisser le support a 100 mm (l regle sur 100).")
            return
        self.attente_sauvegarde = True
        self._cmd("J" + self.e_cal.get().strip())

    def _memoriser_etalonnage(self, t):
        """Garde dans parametres.json le coefficient et la position des jauges trouves par la carte."""
        self.attente_sauvegarde = False
        self.p["k_g_par_V"] = t["g_per_v"]
        if "support_g" in t:
            self.p["masse_support_g"] = t["support_g"]
        if "x_jauges_mm" in t:
            self.p["x_jauges_m"] = t["x_jauges_mm"] / 1000
            en, k = self.champs["x_jauges_m"]
            en.delete(0, "end")
            en.insert(0, "%g" % round(t["x_jauges_mm"], 1))
        self._ecrire_parametres()
        self._maj_resume()
        self._rafraichir_table()
        self.lb_info.configure(text="Etalonnage enregistre : k = %.1f g/V, jauges a %.1f mm, support %.1f g"
                                    % (self.p["k_g_par_V"], self.p["x_jauges_m"] * 1000,
                                       self.p.get("masse_support_g", 0)))

    def _appliquer_affichage(self):
        try:
            self.cadran.regler(fs=float(self.e_fs_cad.get()))
            self.vue.fs = self.cadran.fs
            float(self.e_seuil.get())
        except ValueError:
            messagebox.showerror("Affichage", "Valeurs numeriques attendues.")

    def _sauver_parametres(self):
        try:
            for cle, (en, k) in self.champs.items():
                self.p[cle] = float(en.get().replace(",", ".")) / k
        except ValueError:
            messagebox.showerror("Parametres", "Valeurs numeriques attendues.")
            return
        self._ecrire_parametres()
        self._cmd("X%d" % round(self.p["x_jauges_m"] * 1000))
        self.sc_l.configure(to=int(self.p["L_m"] * 1000))
        self._maj_resume()
        self._rafraichir_table()
        self.lb_info.configure(text="Parametres enregistres dans parametres.json")

    def _ecrire_parametres(self):
        chemin = os.path.join(HERE, "parametres.json")
        try:
            with open(chemin, encoding="utf-8") as fh:
                brut = json.load(fh)
        except Exception:
            brut = {}
        brut.update({k: v for k, v in self.p.items()})
        try:
            with open(chemin, "w", encoding="utf-8") as fh:
                json.dump(brut, fh, indent=2)
        except OSError as e:
            self.lb_info.configure(text="Impossible d'ecrire parametres.json : %s" % e)

    def _maj_resume(self):
        self.txt_th.configure(state="normal")
        self.txt_th.delete("1.0", "end")
        self.txt_th.insert("1.0", resume(self.p))
        self.txt_th.configure(state="disabled")

    def _sauver_fig(self, fig, nom):
        f = filedialog.asksaveasfilename(defaultextension=".png", initialfile=nom)
        if f:
            fig.savefig(f, dpi=200)

    def _quitter(self):
        if self.journal_csv:
            self.journal_csv[0].close()
        if self.liaison:
            self.liaison.fermer()
        self.destroy()

    # ------------------------------------------------------------------ essais
    def _mesurer_point(self):
        if not self.liaison:
            messagebox.showinfo("Essai", "Connecter la carte ou lancer le mode simulation.")
            return
        try:
            P, l = float(self.e_P.get()), float(self.e_l.get())
        except ValueError:
            messagebox.showerror("Essai", "P et l doivent etre des nombres.")
            return
        self.capture = (time.time() + 1.5, [], P, l, time.time() + 0.5)
        self.lb_capture.configure(text="Mesure en cours (moyenne sur 1 s)...", fg=ORANGE)

    def _auto_capture(self, stable, m):
        # capture automatique : la masse est stable depuis 1 s et proche de P
        if not self.auto.get() or self.capture:
            self.stable_depuis = None
            return
        try:
            P = float(self.e_P.get())
        except ValueError:
            return
        if stable and abs(m - P) < max(2.0, 0.05 * P):
            if self.stable_depuis is None:
                self.stable_depuis = time.time()
            elif time.time() - self.stable_depuis > 1.0:
                deja = any(abs(q["P_g"] - P) < 0.5 and abs(q["l_mm"] - float(self.e_l.get())) < 0.5 for q in self.points)
                if not deja:
                    self._mesurer_point()
                self.stable_depuis = None
        else:
            self.stable_depuis = None

    def _verif_capture(self):
        if self.capture and time.time() >= self.capture[0]:
            self._fin_capture()
        self.after(100, self._verif_capture)

    def _fin_capture(self):
        fin, vals, P, l, _ = self.capture
        self.capture = None
        if not vals:
            return
        vm = sum(vals) / len(vals)
        self.points.append({"P_g": P, "l_mm": l, "vm_mes": vm, "vm_th": 0.0, "n": len(vals)})
        self.lb_capture.configure(text="Point enregistre : P = %g g, l = %g mm, Vm = %.4f V" % (P, l, vm), fg=VERT)
        self._rafraichir_table()

    def _suppr_point(self):
        if self.points:
            self.points.pop()
            self._rafraichir_table()

    def _effacer_points(self):
        if self.points and messagebox.askyesno("Essais", "Effacer tous les points ?"):
            self.points = []
            self._rafraichir_table()

    def _zero_mesure(self):
        z = [q["vm_mes"] for q in self.points if q["P_g"] == 0]
        return sum(z) / len(z) if z else self.p["V_ref_V"]

    def _theorie(self, P_kg, l_m):
        return tension_mesure(P_kg, l_m, self.p) - self.p["V_ref_V"] + self._zero_mesure()

    def _rafraichir_table(self):
        self.tv.delete(*self.tv.get_children())
        z = self._zero_mesure()
        for pt in self.points:
            pt["vm_th"] = self._theorie(pt["P_g"] / 1000, pt["l_mm"] / 1000)
            dth = pt["vm_th"] - z
            err = 100 * (pt["vm_mes"] - pt["vm_th"]) / dth if abs(dth) > 1e-4 else float("nan")
            self.tv.insert("", "end", values=("%.0f" % pt["P_g"], "%.0f" % pt["l_mm"], "%.4f" % pt["vm_mes"],
                                              "%.4f" % pt["vm_th"], "-" if math.isnan(err) else "%.1f" % err))
        self._tracer_essais()

    def _tracer_essais(self):
        p = self.p
        self.ax_P.clear()
        self.ax_l.clear()
        try:
            l_ref = float(self.e_l.get()) / 1000
            P_ref = float(self.e_P.get()) / 1000
        except (ValueError, AttributeError):
            l_ref, P_ref = p.get("l_test_m", 0.275), 0.05
        m = np.linspace(0, p.get("masse_max_kg", 0.1), 50)
        self.ax_P.plot(m * 1000, [self._theorie(x, l_ref) for x in m], color=BLEU, label="theorie l = %.0f mm" % (l_ref * 1000))
        ls = np.linspace(0, p["L_m"], 50)
        self.ax_l.plot(ls * 1000, [self._theorie(P_ref, x) for x in ls], color=BLEU, label="theorie P = %.0f g" % (P_ref * 1000))
        pts_l = [q for q in self.points if abs(q["l_mm"] - l_ref * 1000) < 1]
        pts_P = [q for q in self.points if abs(q["P_g"] - P_ref * 1000) < 0.5]
        texte = []
        if pts_l:
            x = np.array([q["P_g"] for q in pts_l])
            y = np.array([q["vm_mes"] for q in pts_l])
            self.ax_P.plot(x, y, "o", color=ROUGE, label="mesures")
            if len(set(x)) >= 2:
                a, b = np.polyfit(x, y, 1)
                r2 = 1 - np.sum((y - (a * x + b)) ** 2) / max(np.sum((y - y.mean()) ** 2), 1e-12)
                xx = np.linspace(0, max(x.max(), 100), 10)
                self.ax_P.plot(xx, a * xx + b, "--", color=ROUGE, lw=0.8, label="regression")
                a_th = (self._theorie(0.01, l_ref) - self._theorie(0, l_ref)) / 10
                texte.append("Vm = f(P), l = %.0f mm" % (l_ref * 1000))
                texte.append("  pente mesuree : %.3f mV/g" % (a * 1000))
                texte.append("  pente theorie : %.3f mV/g" % (a_th * 1000))
                texte.append("  ecart         : %+.1f %%" % (100 * (a - a_th) / a_th if a_th else 0))
                texte.append("  R2            : %.4f" % r2)
                texte.append("  k balance     : %.1f g/V" % (1 / a if a else 0))
        if pts_P:
            x = np.array([q["l_mm"] for q in pts_P])
            y = np.array([q["vm_mes"] for q in pts_P])
            self.ax_l.plot(x, y, "s", color=ROUGE, label="mesures")
            if len(set(x)) >= 2:
                a, b = np.polyfit(x, y, 1)
                texte.append("Vm = f(l), P = %.0f g" % (P_ref * 1000))
                texte.append("  pente mesuree : %.3f mV/mm" % (a * 1000))
                if a:
                    texte.append("  x jauges est. : %.0f mm" % (-(b - self._zero_mesure()) / a))
        self.lb_reg.configure(text="\n".join(texte))
        self.ax_P.set_title("Vm = f(P) a l constant", fontsize=10)
        self.ax_P.set_xlabel("P (g)")
        self.ax_P.set_ylabel("Vm (V)")
        self.ax_l.set_title("Vm = f(l) a P constant", fontsize=10)
        self.ax_l.set_xlabel("l (mm)")
        for a in (self.ax_P, self.ax_l):
            a.grid(alpha=.3)
            a.legend(fontsize=8)
        self.fig_ex.tight_layout()
        self.cv_ex.draw_idle()

    def _export_csv(self):
        if not self.points:
            messagebox.showinfo("Essais", "Aucun point a exporter.")
            return
        f = filedialog.asksaveasfilename(defaultextension=".csv", initialfile="B-4-mesures.csv")
        if not f:
            return
        with open(f, "w", newline="", encoding="utf-8") as fh:
            w = csv.DictWriter(fh, fieldnames=["P_g", "l_mm", "vm_mes", "vm_th", "n"], delimiter=";")
            w.writeheader()
            w.writerows(self.points)
        self.lb_info.configure(text="Essais exportes : " + os.path.basename(f))

    def _import_csv(self):
        f = filedialog.askopenfilename(filetypes=[("CSV", "*.csv")])
        if not f:
            return
        with open(f, encoding="utf-8") as fh:
            for r in csv.DictReader(fh, delimiter=";"):
                self.points.append({"P_g": float(r["P_g"]), "l_mm": float(r["l_mm"]), "vm_mes": float(r["vm_mes"]),
                                    "vm_th": 0.0, "n": int(r.get("n", 0) or 0)})
        self._rafraichir_table()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--simu", action="store_true", help="sans carte, avec le modele theorique")
    Application(simu=ap.parse_args().simu).mainloop()
