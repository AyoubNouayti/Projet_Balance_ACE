<div align="center">

# ⚖️ Balance à jauges et commande haptique

![STM32](https://img.shields.io/badge/STM32-F411RE-03234B?style=for-the-badge&logo=stmicroelectronics&logoColor=white)
![Python](https://img.shields.io/badge/Python-IHM-3776AB?style=for-the-badge&logo=python&logoColor=white)
![KiCad](https://img.shields.io/badge/KiCad-PCB-314CB0?style=for-the-badge&logo=kicad&logoColor=white)
![ENIB](https://img.shields.io/badge/ENIB-ACE_S7-E67E22?style=for-the-badge)

*Mesure d'effort par jauges de déformation et commande d'un servomoteur*

</div>

---

## 🎬 Démonstration

> [!TIP]
> Regardez la vidéo ci-dessous pour voir le système en action.

<!-- Glisse demo.m

https://github.com/user-attachments/assets/7bd3b77a-2399-4c98-9dba-03494cb846fe



https://github.com/user-attachments/assets/516f2f68-73fc-481d-b732-5e2897bfc7f6





p4 sur la ligne vide ci-dessous -->
# Projet Balance Haptique ACE

Projet de balance électronique permettant de mesurer une masse, d'afficher les informations sur une interface homme-machine et de commander un système haptique à partir d'une carte STM32 NUCLEO-F411RE.

## Demonstration

Une demonstration complete du fonctionnement est disponible dans .

## Conception CAO

Vue de simulation du mecanisme :

![Conception CAO](./CAO_simulation.png)

Le projet comprend egalement la conception electronique KiCad :

- [Fichier schematique](./schema.kicad_sch)
- [Fichier PCB](./schema.kicad_pcb)
- [Archive KiCad](./kicad.rar)

## Fonctionnalites

- Mesure periodique d'une tension analogique sur PA0 avec l'ADC1
- Conversion de la tension en masse dans la plage 0-100 g
- Commande PWM du servo-moteur sur PB8 avec TIM4
- Mise a jour periodique de l'etat toutes les 100 ms avec TIM2
- Communication avec l'ordinateur par USART2 a 115200 bauds
- Reception de la distance du mecanisme entre 50 mm et 275 mm
- Correction par table de calibration selon la masse et la distance
- Applications IHM Qt C++ et Python disponibles dans le depot

## Materiel

- Carte NUCLEO-F411RE
- Servo-moteur 270 degres
- Entrée analogique sur PA0/ADC1_IN0
- Sortie PWM sur PB8/TIM4
- Liaison USB-ST-Link USART2 : PA2/PA3
- Horloge/resolution ADC adaptee a une tension de 3,3 V
- Ecran LCD, capteur I2C et LEDs disponibles dans les sources fournis

## Structure du depot

```text
.
├── README.md
├── demo.mp4
├── CAO_simulation.png
├── schema.kicad_sch
├── schema.kicad_pcb
├── kicad.rar
├── ihm FINAL.py
├── ihm_B4.py
└── WORKSPACE_F411_HAL_STM32CUBE/
    ├── nucleoF411_base/
    │   ├── src/
    │   ├── STM32F4xx_HAL_Driver/
    │   ├── mbed_shield/
    │   └── startup/
    └── qt_serial/
```

## Firmware STM32

Le code principal se trouve dans [main.c](./WORKSPACE_F411_HAL_STM32CUBE/nucleoF411_base/src/main.c).

Le firmware initialise :

- TIM2 pour une periode periodique de 100 ms
- L'ADC1 sur PA0 pour mesurer la masse
- USART2 pour la communication serie
- TIM4 sur PB8 pour le servo-moteur

### Compilation

Le projet `nucleoF411_base` est configure pour STM32CubeIDE.

1. Ouvrir STM32CubeIDE.
2. Importer le dossier `WORKSPACE_F411_HAL_STM32CUBE/nucleoF411_base`.
3. Selectionner la cible STM32F411RE.
4. Compiler avec le bouton `Build Project`.
5. Televerser le binaire avec ST-Link.

Le dossier contient deja des fichiers de compilation tels que `main.bin`, `main.hex` et `main.elf`.

## Interface Qt

Une application Qt C++ permet de tester la liaison serie binaire. Son code se trouve dans [qt_serial/main.cpp](./WORKSPACE_F411_HAL_STM32CUBE/qt_serial/main.cpp).

Par defaut, l'application utilise :

- Port serie : `COM3`
- Debit : 115200 bauds
- Donnees : 8 bits
- Parite : aucune
- Bits d'arret : 1

Sous Linux, remplacer `COM3` par `/dev/ttyACM0` dans `main.cpp`.

## Interface Python

Les scripts `ihm FINAL.py` et `ihm_B4.py` sont deux versions de l'interface Python.

Installer les dependances :

```bash
pip install -r WORKSPACE_F411_HAL_STM32CUBE/nucleoF411_base/requirements.txt
```

Puis lancer l'IHM choisie :

```bash
python "ihm FINAL.py"
```

Verifier et adapter le nom du port serie selon votre ordinateur.

## Protocole serie

Le firmware utilise deux modes de communication :

- `BIN\n` active le mode binaire
- `DIST:<distance_mm>` envoie une distance comprise entre 50 et 275 mm
- Une valeur binaire de 16 bits est envoyée en deux octets : poids fort puis poids faible
- Le STM32 répond par un écho des deux octets reçus

En mode textuel, les mesures sont envoyées toutes les secondes sous la forme :

```text
Tache2: brut=<ADC> volts=<tension> poids=<masse> g distance=<distance> mm angle=<angle> deg
```

## Documentation du projet

- [Rapport du projet](./Groupe%204%20-%20Rapport.docx)
- [Analyse du sujet](./Analyse_Sujet_Commande_Haptique%20(3).docx)
- [Presentation soutenance](./Soutenance%20ACE%20B-4%20-%20Balance%20à%20jauges%20et%20commande%20haptique%20(1).pptx)
- [Donnees de mesures](./Groupe%204%20-%20Données.xlsx)

## Auteur

Projet réalisé dans le cadre du module ACE - Balance à jauges et commande haptique.
