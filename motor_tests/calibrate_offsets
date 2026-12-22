#!/usr/bin/env python3
"""
Calibration interactive précise des offsets mécaniques (palonniers)
pour hexapode équipé de servomoteurs Feetech STS3215-C018 (Protocole 0).

Pose de référence géométrique (issues de hexapod_geometry.hpp) :
  - coxa  = 0.0°
  - femur = 0.0°
  - tibia = -atan2(19.5, 118.405) ≈ -9.3522°

À cette pose, l'axe genou -> pied est strictement vertical :
  - rayon horizontal depuis l'axe coxa : 135.0 mm (45 + 90)
  - hauteur sous l'axe fémur           : -120.0 mm
  - sensibilité : coxa ~2.36 mm/° | fémur ~1.57 mm/° | tibia ~2.09 mm/° radial

Le script NE modifie AUCUN registre EEPROM (ni ID, ni PID, ni offset matériel).
Il enregistre toutes les mesures brutes dans JSON après chaque servo validé,
puis affiche les offsets calculés en degrés, en radians et en ticks.

Usage :
  python3 calibrate_sts3215_offsets.py
  python3 calibrate_sts3215_offsets.py --dry-run
  python3 calibrate_sts3215_offsets.py --port /dev/ttyAMA0 --baud 1000000
  python3 calibrate_sts3215_offsets.py --report sts3215_calibration_raw.json
"""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
from datetime import datetime
import json
import math
from pathlib import Path
import select
import statistics
import sys
import time
from typing import Any, Dict, List, Optional, Tuple

try:
    import termios
    import tty

    HAS_TERMIOS = True
except ImportError:
    HAS_TERMIOS = False

try:
    from scservo_sdk import COMM_SUCCESS, PacketHandler, PortHandler

    HAS_SCSERVO = True
except ImportError:
    COMM_SUCCESS = 0
    PacketHandler = None  # type: ignore[assignment]
    PortHandler = None  # type: ignore[assignment]
    HAS_SCSERVO = False


# ==============================================================================
# PARAMÈTRES MATÉRIELS & GÉOMÉTRIQUES (À ADAPTER SI BESOIN)
# ==============================================================================

DEVICENAME = "/dev/ttyAMA0"
BAUDRATE = 1000000
CALIB_JSON_DEFAULT = "sts3215_calibration_raw.json"

# Registres ST3215 (Protocole 0)
ADDR_P_GAIN = 21             # 1 octet (Proportionnel)
ADDR_D_GAIN = 22             # 1 octet (Dérivé)
ADDR_I_GAIN = 23             # 1 octet (Intégral)
ADDR_DEADBAND_CW = 26        # 1 octet (Zone morte horaire)
ADDR_DEADBAND_CCW = 27       # 1 octet (Zone morte anti-horaire)

ADDR_TORQUE_ENABLE = 40      # 1 octet (1 = actif, 0 = libre)
ADDR_ACCELERATION = 41       # 1 octet (0 à 254)
ADDR_GOAL_POSITION = 42      # 2 octets (0 à 4095)
ADDR_GOAL_SPEED = 46         # 2 octets (pas/seconde)

ADDR_PRESENT_POSITION = 56   # 2 octets (0..4095, 2048 = 0°)
TELEMETRY_LEN = 15           # 56..70 inclus

TICKS_PER_REV = 4096.0
CENTER_TICKS = 2048.0
DEG_PER_TICK = 360.0 / TICKS_PER_REV  # ~0.087890625°/tick

# Géométrie de patte (mètres)
COXA_LENGTH_M = 0.045
FEMUR_LENGTH_M = 0.090
TIBIA_FOOT_X_M = 0.0195
TIBIA_FOOT_Z_M = 0.118405
TIBIA_EFF_LEN_M = math.hypot(TIBIA_FOOT_X_M, TIBIA_FOOT_Z_M)
TIBIA_VERTICAL_TARGET_DEG = -math.degrees(math.atan2(TIBIA_FOOT_X_M, TIBIA_FOOT_Z_M))
NOMINAL_REACH_M = COXA_LENGTH_M + FEMUR_LENGTH_M  # 0.135 m
BODY_TO_FEMUR_Z_M = 0.017546
FOOT_Z_FROM_BODY_AT_REF_M = BODY_TO_FEMUR_Z_M - TIBIA_EFF_LEN_M  # -0.102454 m

# Réglages mouvement / échantillonnage pour la calibration
CALIB_ACCEL = 30             # Doux pour éviter les à-coups
CALIB_SPEED = 400            # Lent (~35°/s)
SETTLE_TIME_SEC = 0.18       # Attente minimale après un petit ajustement
MOVE_SETTLE_SEC = 0.60       # Attente après un déplacement groupé
N_SAMPLES_VALIDATE = 30      # Nombre de lectures moyennées à la validation
SAMPLE_INTERVAL_SEC = 0.015  # 30 * 15 ms ≈ 0.45 s
APPROACH_OVERSHOOT_DEG = 2.0 # Décalage pour approche monotone (touche 'p')
STEP_PRESETS_DEG = [0.1, 0.2, 0.5, 1.0, 2.0, 5.0]


# ==============================================================================
# TABLE DES 18 SERVOS — IMPORTANT : VÉRIFIEZ ID, DIRECTION ET MULTIPLIER !
# ==============================================================================
# - target_ik_deg : angle cinématique logique à la pose de calibration
#                   (coxa=0.0, femur=0.0, tibia=-9.3522°).
# - direction     : +1 ou -1 (comme dans hardware_params.yaml).
# - multiplier    : +1 ou -1 (comme dans locomotion_controller.yaml, ex.
#                   tibia_multiplier = -1.0 si applicable à votre chaîne).
#
# Relation utilisée pour la pré-pose et le calcul d'offset :
#   eff_sign = direction * multiplier  (∈ {+1, -1})
#   raw_ideal_deg = eff_sign * target_ik_deg
#
# Si vous vous apercevez après coup qu'un signe (direction/multiplier) est
# inversé, corrigez simplement SERVOS ci-dessous puis relancez avec :
#   python3 calibrate_sts3215_offsets.py --report sts3215_calibration_raw.json
# Toutes les mesures brutes (mean_present_ticks) étant sauvegardées, le
# recalcul se fait sans refaire les mesures physiques.

@dataclass
class ServoConfig:
    servo_id: int
    leg: str
    joint: str
    target_ik_deg: float
    direction: int = 1
    multiplier: int = 1

    @property
    def eff_sign(self) -> int:
        s = self.direction * self.multiplier
        if s not in (-1, 1):
            raise ValueError(f"direction * multiplier invalide pour ID {self.servo_id}: {s}")
        return s

    @property
    def label(self) -> str:
        return f"ID {self.servo_id:2d} | {self.leg:<6s} | {self.joint:<5s}"


def build_default_servos() -> List[ServoConfig]:
    """
    Configuration par défaut (IDs 0..17, 6 pattes x 3 joints).
    À ADAPTER impérativement à votre câblage réel (IDs, noms de pattes,
    direction dans hardware_params.yaml et *_multiplier dans
    locomotion_controller.yaml).
    """
    leg_names = ["leg_0", "leg_1", "leg_2", "leg_3", "leg_4", "leg_5"]
    servos: List[ServoConfig] = []
    for leg_idx, leg_name in enumerate(leg_names):
        base_id = leg_idx * 3
        servos.extend([
            ServoConfig(base_id + 0, leg_name, "coxa",  0.0,                      direction=1, multiplier=1),
            ServoConfig(base_id + 1, leg_name, "femur", 0.0,                      direction=1, multiplier=1),
            ServoConfig(base_id + 2, leg_name, "tibia", TIBIA_VERTICAL_TARGET_DEG, direction=1, multiplier=-1),
        ])
    return servos


SERVOS: List[ServoConfig] = build_default_servos()


# ==============================================================================
# CONVERSIONS & DÉCODAGE ST3215
# ==============================================================================

def deg_to_ticks(angle_deg: float) -> int:
    ticks = round(CENTER_TICKS + (angle_deg * TICKS_PER_REV / 360.0))
    return max(0, min(4095, int(ticks)))


def ticks_to_deg(ticks: float) -> float:
    return (ticks - CENTER_TICKS) * 360.0 / TICKS_PER_REV


def ticks_to_rad(ticks: float) -> float:
    return (ticks - CENTER_TICKS) * (2.0 * math.pi) / TICKS_PER_REV


def decode_error_flags(err: int) -> str:
    if err == 0:
        return "OK (0x00)"
    flags = []
    if err & (1 << 0):
        flags.append("Tension")
    if err & (1 << 1):
        flags.append("Capteur")
    if err & (1 << 2):
        flags.append("Surchauffe")
    if err & (1 << 3):
        flags.append("Surintensité")
    if err & (1 << 5):
        flags.append("Surcharge")
    return f"0x{err:02X} ({', '.join(flags) if flags else 'Inconnu'})"


def compute_offsets(
    raw_present_ticks: float,
    target_ik_deg: float,
    eff_sign: int,
) -> Dict[str, float]:
    """
    Calcule les deux conventions d'offset les plus courantes à partir de la
    position codeur mesurée (raw_present_ticks) lorsque la patte est
    physiquement à l'angle cinématique `target_ik_deg`.

    Convention A (offset côté moteur / zéro codeur) :
      raw_deg = eff_sign * target_ik_deg + offset_raw_deg
      raw_ticks = zero_ticks + eff_sign * target_ik_ticks
      (Lecture inverse : joint_deg = eff_sign * (raw_deg - offset_raw_deg))

    Convention B (offset côté articulation / URDF-IK) :
      raw_deg = eff_sign * (target_ik_deg + offset_joint_deg)
      (Lecture inverse : joint_deg = eff_sign * raw_deg - offset_joint_deg)
    """
    raw_deg = ticks_to_deg(raw_present_ticks)
    offset_raw_deg = raw_deg - eff_sign * target_ik_deg
    offset_joint_deg = eff_sign * raw_deg - target_ik_deg
    zero_ticks = CENTER_TICKS + offset_raw_deg * TICKS_PER_REV / 360.0

    # Auto-vérification algébrique
    check_a = eff_sign * target_ik_deg + offset_raw_deg
    check_b = eff_sign * (target_ik_deg + offset_joint_deg)
    assert math.isclose(check_a, raw_deg, abs_tol=1e-9)
    assert math.isclose(check_b, raw_deg, abs_tol=1e-9)

    return {
        "raw_deg": raw_deg,
        "offset_raw_deg": offset_raw_deg,
        "offset_raw_rad": math.radians(offset_raw_deg),
        "offset_joint_deg": offset_joint_deg,
        "offset_joint_rad": math.radians(offset_joint_deg),
        "zero_ticks": zero_ticks,
    }


# ==============================================================================
# ABSTRACTION BUS ST3215 (+ MODE SIMULATION --dry-run)
# ==============================================================================

@dataclass
class PidInfo:
    p_gain: int
    i_gain: int
    d_gain: int
    deadband_cw: int
    deadband_ccw: int


@dataclass
class Telemetry:
    pos_ticks: int
    speed: int
    load_pct: float
    voltage_v: float
    temp_c: int
    moving: bool
    current_ma: float
    error_flags: int


class ST3215Bus:
    def __init__(self, port_name: str, baudrate: int) -> None:
        if not HAS_SCSERVO:
            raise RuntimeError(
                "Module 'scservo_sdk' introuvable. Installez-le ou utilisez --dry-run."
            )
        self.port_name = port_name
        self.baudrate = baudrate
        self.port_handler = PortHandler(port_name)
        self.packet_handler = PacketHandler(0)
        self.opened = False

    def open(self) -> None:
        if not self.port_handler.openPort():
            raise RuntimeError(f"Impossible d'ouvrir {self.port_name}")
        if not self.port_handler.setBaudRate(self.baudrate):
            self.port_handler.closePort()
            raise RuntimeError(f"Impossible de régler le baudrate à {self.baudrate}")
        self.opened = True

    def close(self) -> None:
        if self.opened:
            self.port_handler.closePort()
            self.opened = False

    def ping(self, servo_id: int) -> Tuple[bool, int, int]:
        model, comm_res, err = self.packet_handler.ping(self.port_handler, servo_id)
        return (comm_res == COMM_SUCCESS), model, err

    def read_pid(self, servo_id: int) -> Optional[PidInfo]:
        data, comm_res, _ = self.packet_handler.readTxRx(
            self.port_handler, servo_id, ADDR_P_GAIN, 7
        )
        if comm_res != COMM_SUCCESS or not data or len(data) < 7:
            return None
        return PidInfo(
            p_gain=data[0],
            d_gain=data[1],
            i_gain=data[2],
            deadband_cw=data[5],
            deadband_ccw=data[6],
        )

    def read_telemetry(self, servo_id: int) -> Optional[Telemetry]:
        data, comm_res, err = self.packet_handler.readTxRx(
            self.port_handler, servo_id, ADDR_PRESENT_POSITION, TELEMETRY_LEN
        )
        if comm_res != COMM_SUCCESS or not data or len(data) < TELEMETRY_LEN:
            return None
        pos_ticks = data[0] | (data[1] << 8)
        raw_speed = data[2] | (data[3] << 8)
        speed = -(raw_speed & 0x7FFF) if (raw_speed & 0x8000) else (raw_speed & 0x7FFF)
        raw_load = data[4] | (data[5] << 8)
        load = -(raw_load & 0x03FF) if (raw_load & 0x0400) else (raw_load & 0x03FF)
        voltage_v = data[6] * 0.1
        temp_c = data[7]
        hw_status = data[9]
        moving = bool(data[10])
        raw_current = data[13] | (data[14] << 8)
        current_ma = (
            -(raw_current & 0x7FFF) if (raw_current & 0x8000) else (raw_current & 0x7FFF)
        ) * 6.5

        return Telemetry(
            pos_ticks=pos_ticks,
            speed=speed,
            load_pct=load / 10.0,
            voltage_v=voltage_v,
            temp_c=temp_c,
            moving=moving,
            current_ma=current_ma,
            error_flags=hw_status | err,
        )

    def configure_motion(
        self, servo_id: int, accel: int = CALIB_ACCEL, speed: int = CALIB_SPEED
    ) -> None:
        self.packet_handler.write1ByteTxRx(self.port_handler, servo_id, ADDR_ACCELERATION, accel)
        self.packet_handler.write2ByteTxRx(self.port_handler, servo_id, ADDR_GOAL_SPEED, speed)

    def set_torque(self, servo_id: int, enable: bool) -> bool:
        comm_res, _ = self.packet_handler.write1ByteTxRx(
            self.port_handler, servo_id, ADDR_TORQUE_ENABLE, 1 if enable else 0
        )
        return comm_res == COMM_SUCCESS

    def set_goal_ticks(self, servo_id: int, ticks: int) -> Tuple[bool, int]:
        ticks = max(0, min(4095, int(ticks)))
        comm_res, err = self.packet_handler.write2ByteTxRx(
            self.port_handler, servo_id, ADDR_GOAL_POSITION, ticks
        )
        return (comm_res == COMM_SUCCESS), err


class MockST3215Bus:
    """Bus simulé pour tester le flux sans matériel (--dry-run)."""

    def __init__(self) -> None:
        self.positions: Dict[int, int] = {}
        self.torque: Dict[int, bool] = {}
        for cfg in SERVOS:
            self.positions[cfg.servo_id] = deg_to_ticks(cfg.eff_sign * cfg.target_ik_deg) + (
                (cfg.servo_id % 5) - 2
            ) * 8
            self.torque[cfg.servo_id] = False

    def open(self) -> None:
        print("[DRY-RUN] Mode simulation actif (aucun port série ouvert).")

    def close(self) -> None:
        print("[DRY-RUN] Fin de la simulation.")

    def ping(self, servo_id: int) -> Tuple[bool, int, int]:
        return (servo_id in self.positions), 777, 0

    def read_pid(self, servo_id: int) -> Optional[PidInfo]:
        return PidInfo(p_gain=32, i_gain=0, d_gain=32, deadband_cw=1, deadband_ccw=1)

    def read_telemetry(self, servo_id: int) -> Optional[Telemetry]:
        pos = self.positions.get(servo_id, 2048)
        return Telemetry(
            pos_ticks=pos,
            speed=0,
            load_pct=0.0,
            voltage_v=11.8,
            temp_c=28,
            moving=False,
            current_ma=0.0,
            error_flags=0,
        )

    def configure_motion(
        self, servo_id: int, accel: int = CALIB_ACCEL, speed: int = CALIB_SPEED
    ) -> None:
        pass

    def set_torque(self, servo_id: int, enable: bool) -> bool:
        self.torque[servo_id] = enable
        return True

    def set_goal_ticks(self, servo_id: int, ticks: int) -> Tuple[bool, int]:
        self.torque[servo_id] = True
        self.positions[servo_id] = max(0, min(4095, int(ticks)))
        return True, 0


# ==============================================================================
# UTILITAIRES CLAVIER & MESURE
# ==============================================================================

def read_key() -> str:
    """
    Lit une touche unique sans devoir appuyer sur Entrée (POSIX/Raspberry Pi).
    Retombe sur input() si stdin n'est pas un TTY.
    """
    if not HAS_TERMIOS or not sys.stdin.isatty():
        line = input("Commande : ").strip()
        return line if line else "\n"

    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        ch = sys.stdin.read(1)
        if ch == "\x03":
            raise KeyboardInterrupt
        if ch == "\x1b":
            ready, _, _ = select.select([fd], [], [], 0.05)
            if not ready:
                return "ESC"
            seq = sys.stdin.read(1)
            if seq != "[":
                return "ESC"
            ready2, _, _ = select.select([fd], [], [], 0.05)
            if not ready2:
                return "ESC"
            code = sys.stdin.read(1)
            if code == "A":
                return "UP"
            if code == "B":
                return "DOWN"
            if code == "C":
                return "RIGHT"
            if code == "D":
                return "LEFT"
            return "ESC"
        return ch
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)


def sample_telemetry(
    bus: Any,
    servo_id: int,
    n_samples: int = N_SAMPLES_VALIDATE,
    interval_sec: float = SAMPLE_INTERVAL_SEC,
) -> Optional[Dict[str, Any]]:
    ticks_list: List[int] = []
    last_tel: Optional[Telemetry] = None
    for _ in range(n_samples):
        tel = bus.read_telemetry(servo_id)
        if tel is not None:
            if tel.pos_ticks > 4095:
                print(f"  [Attention] Valeur brute hors plage 0..4095 : {tel.pos_ticks}")
            else:
                ticks_list.append(tel.pos_ticks)
            last_tel = tel
        time.sleep(interval_sec)

    if not ticks_list or last_tel is None:
        return None

    mean_ticks = statistics.fmean(ticks_list)
    std_ticks = statistics.pstdev(ticks_list) if len(ticks_list) > 1 else 0.0
    return {
        "n_samples": len(ticks_list),
        "mean_ticks": mean_ticks,
        "std_ticks": std_ticks,
        "min_ticks": min(ticks_list),
        "max_ticks": max(ticks_list),
        "voltage_v": last_tel.voltage_v,
        "temp_c": last_tel.temp_c,
        "load_pct": last_tel.load_pct,
        "current_ma": last_tel.current_ma,
        "error_flags": last_tel.error_flags,
    }


def wait_until_settled(bus: Any, servo_id: int, timeout_sec: float = 2.0) -> Optional[Telemetry]:
    t0 = time.monotonic()
    last_tel: Optional[Telemetry] = None
    while (time.monotonic() - t0) < timeout_sec:
        tel = bus.read_telemetry(servo_id)
        if tel is not None:
            last_tel = tel
            if not tel.moving and (time.monotonic() - t0) >= SETTLE_TIME_SEC:
                return tel
        time.sleep(0.05)
    return last_tel


def move_with_monotone_approach(
    bus: Any,
    servo_id: int,
    target_ticks: int,
    eff_sign: int,
    overshoot_deg: float = APPROACH_OVERSHOOT_DEG,
) -> Tuple[bool, int]:
    """
    Approche la consigne toujours par le même côté (précharge engrenages) :
    recule de `overshoot_deg` dans le sens négatif de l'angle articulaire
    puis revient vers `target_ticks`.
    """
    overshoot_ticks = round(overshoot_deg * TICKS_PER_REV / 360.0)
    pre_ticks = max(0, min(4095, target_ticks - eff_sign * overshoot_ticks))
    ok1, err1 = bus.set_goal_ticks(servo_id, pre_ticks)
    if not ok1:
        return False, err1
    wait_until_settled(bus, servo_id, timeout_sec=1.2)
    time.sleep(0.10)
    ok2, err2 = bus.set_goal_ticks(servo_id, target_ticks)
    wait_until_settled(bus, servo_id, timeout_sec=1.2)
    return ok2, err2


# ==============================================================================
# PERSISTANCE JSON & AFFICHAGE DES RÉSULTATS
# ==============================================================================

def load_calibration_file(path: Path) -> Dict[str, Any]:
    if not path.exists():
        return {"created_at": datetime.now().isoformat(timespec="seconds"), "servos": {}}
    with path.open("r", encoding="utf-8") as f:
        data = json.load(f)
    if "servos" not in data:
        data["servos"] = {}
    return data


def save_calibration_file(path: Path, data: Dict[str, Any]) -> None:
    data["updated_at"] = datetime.now().isoformat(timespec="seconds")
    data["geometry"] = {
        "coxa_m": COXA_LENGTH_M,
        "femur_m": FEMUR_LENGTH_M,
        "tibia_foot_x_m": TIBIA_FOOT_X_M,
        "tibia_foot_z_m": TIBIA_FOOT_Z_M,
        "tibia_vertical_target_deg": round(TIBIA_VERTICAL_TARGET_DEG, 4),
        "nominal_reach_m": NOMINAL_REACH_M,
    }
    tmp_path = path.with_suffix(path.suffix + ".tmp")
    with tmp_path.open("w", encoding="utf-8") as f:
        json.dump(data, f, indent=2, ensure_ascii=False)
    tmp_path.replace(path)


def print_reference_banner() -> None:
    print("=" * 78)
    print("CALIBRATION DES OFFSETS — FEETECH STS3215-C018 (HEXAPODE)")
    print("=" * 78)
    print("Pose géométrique de référence (châssis calé à plat, pattes en l'air) :")
    print(f"  - coxa  :   0.00°  (sensibilité tangentielle ~{NOMINAL_REACH_M * math.pi / 180 * 1000:.2f} mm/°)")
    print(f"  - femur :   0.00°  (sensibilité verticale    ~{FEMUR_LENGTH_M * math.pi / 180 * 1000:.2f} mm/°)")
    print(
        f"  - tibia : {TIBIA_VERTICAL_TARGET_DEG:+7.3f}° "
        f"(sensibilité radiale ~{TIBIA_EFF_LEN_M * math.pi / 180 * 1000:.2f} mm/°, verticale ~0.02 mm/°)"
    )
    print(f"  - Pointe de pied attendue : r = {NOMINAL_REACH_M * 1000:.1f} mm de l'axe coxa,")
    print(f"                              z = {-TIBIA_EFF_LEN_M * 1000:.1f} mm sous l'axe fémur")
    print(f"                              (z = {FOOT_Z_FROM_BODY_AT_REF_M * 1000:.2f} mm sous l'origine châssis)")
    print(f"Résolution servo : 1 tick = {DEG_PER_TICK:.5f}° ({TICKS_PER_REV / 360:.3f} ticks/°)")
    print("Rappel : aucun registre EEPROM n'est modifié. Ctrl+C sauvegarde l'avancement.")
    print("=" * 78)


def print_summary_report(calib_data: Dict[str, Any], servos: List[ServoConfig]) -> None:
    entries = calib_data.get("servos", {})
    if not entries:
        print("\nAucune calibration enregistrée pour le moment.")
        return

    print("\n" + "=" * 102)
    print("BILAN DES OFFSETS (calculés depuis mean_present_ticks et la table SERVOS courante)")
    print("=" * 102)
    print("ATTENTION AUX SIGNES :")
    print("  - Convention A (offset moteur)       : raw_deg = eff_sign * joint_deg + offset_raw_deg")
    print("                                         (joint_deg = eff_sign * (raw_deg - offset_raw_deg))")
    print("  - Convention B (offset articulation) : raw_deg = eff_sign * (joint_deg + offset_joint_deg)")
    print("                                         (joint_deg = eff_sign * raw_deg - offset_joint_deg)")
    print("  - eff_sign = direction * multiplier (modifiez SERVOS puis relancez --report pour recalculer)")
    print("-" * 102)
    print(
        f"{'ID':>2s} {'Patte':<6s} {'Joint':<5s} {'Sign':>4s} "
        f"{'Target°':>8s} {'PresTick':>8s} {'G-P':>6s} "
        f"{'zeroTick':>8s} {'offRaw°':>8s} {'offRawRad':>10s} {'offJnt°':>8s} {'offJntRad':>10s}"
    )
    print("-" * 102)

    rows_for_yaml: List[Tuple[ServoConfig, Dict[str, float]]] = []
    sign_changed_notes: List[str] = []

    for cfg in servos:
        rec = entries.get(str(cfg.servo_id))
        if not rec:
            continue
        mean_ticks = float(rec["mean_present_ticks"])
        goal_ticks = float(rec["goal_ticks"])
        saved_sign = int(rec.get("eff_sign", cfg.eff_sign))
        eff_sign = cfg.eff_sign  # Utilise toujours la table SERVOS courante
        if saved_sign != eff_sign:
            sign_changed_notes.append(
                f"ID {cfg.servo_id}: recalculé avec eff_sign={eff_sign:+d} (mesuré avec {saved_sign:+d})"
            )
        target_ik = cfg.target_ik_deg
        off = compute_offsets(mean_ticks, target_ik, eff_sign)
        gp_err = goal_ticks - mean_ticks
        warn = " !" if abs(gp_err) > 4.0 else ""
        print(
            f"{cfg.servo_id:2d} {cfg.leg:<6s} {cfg.joint:<5s} {eff_sign:+4d} "
            f"{target_ik:+8.3f} {mean_ticks:8.2f} {gp_err:+6.2f} "
            f"{off['zero_ticks']:8.2f} {off['offset_raw_deg']:+8.3f} {off['offset_raw_rad']:+10.5f} "
            f"{off['offset_joint_deg']:+8.3f} {off['offset_joint_rad']:+10.5f}{warn}"
        )
        rows_for_yaml.append((cfg, off))

    print("-" * 102)
    print("Note : '!' signale un écart |goal - present| > 4 ticks (~0.35°) à la validation.")
    for note in sign_changed_notes:
        print(f"Info : {note}")

    print("\n--- Copier-coller Convention A (raw = eff_sign * joint + offset_raw) ---")
    print("OFFSETS_RAW_DEG = {")
    for cfg, off in rows_for_yaml:
        print(
            f"    {cfg.servo_id:2d}: {off['offset_raw_deg']:+8.4f},  "
            f"# {cfg.leg} {cfg.joint} (zero_ticks={off['zero_ticks']:.2f})"
        )
    print("}")
    print("OFFSETS_RAW_RAD = {")
    for cfg, off in rows_for_yaml:
        print(f"    {cfg.servo_id:2d}: {off['offset_raw_rad']:+9.6f},  # {cfg.leg} {cfg.joint}")
    print("}")

    print("\n--- Copier-coller Convention B (raw = eff_sign * (joint + offset_joint)) ---")
    print("OFFSETS_JOINT_DEG = {")
    for cfg, off in rows_for_yaml:
        print(f"    {cfg.servo_id:2d}: {off['offset_joint_deg']:+8.4f},  # {cfg.leg} {cfg.joint}")
    print("}")
    print("OFFSETS_JOINT_RAD = {")
    for cfg, off in rows_for_yaml:
        print(f"    {cfg.servo_id:2d}: {off['offset_joint_rad']:+9.6f},  # {cfg.leg} {cfg.joint}")
    print("}")


# ==============================================================================
# MODES DE CALIBRATION & DIAGNOSTIC DE JEU (BACKLASH)
# ==============================================================================

def preflight_scan(bus: Any, servos: List[ServoConfig]) -> List[ServoConfig]:
    print("\nScan et diagnostic des servos configurés...")
    online: List[ServoConfig] = []
    voltages: List[float] = []

    for cfg in servos:
        ok, model, err = bus.ping(cfg.servo_id)
        if not ok:
            print(f"  [ABSENT] {cfg.label}")
            continue
        pid = bus.read_pid(cfg.servo_id)
        tel = bus.read_telemetry(cfg.servo_id)
        pid_str = (
            f"P={pid.p_gain:2d} I={pid.i_gain:2d} D={pid.d_gain:2d} DB={pid.deadband_cw}/{pid.deadband_ccw}"
            if pid else "PID=?"
        )
        if tel:
            voltages.append(tel.voltage_v)
            tel_str = (
                f"Pos={tel.pos_ticks:4d} ({ticks_to_deg(tel.pos_ticks):+6.2f}°) | "
                f"{tel.voltage_v:.1f}V | {tel.temp_c}°C | {decode_error_flags(tel.error_flags | err)}"
            )
        else:
            tel_str = f"Télémétrie indispo | {decode_error_flags(err)}"
        print(f"  [OK m{model}] {cfg.label} | {pid_str} | {tel_str}")
        online.append(cfg)

    print(f"Total en ligne : {len(online)} / {len(servos)} servos.")
    if voltages:
        print(
            f"Tension mesurée : min={min(voltages):.1f}V | moy={statistics.fmean(voltages):.1f}V | max={max(voltages):.1f}V"
        )
    return online


def move_group_to_initial_pose(
    bus: Any,
    servos: List[ServoConfig],
    calib_data: Dict[str, Any],
) -> None:
    print("\nMise en pose de référence des servos sélectionnés...")
    for cfg in servos:
        bus.configure_motion(cfg.servo_id, accel=CALIB_ACCEL, speed=CALIB_SPEED)
        rec = calib_data.get("servos", {}).get(str(cfg.servo_id))
        if rec:
            start_ticks = int(round(float(rec["goal_ticks"])))
        else:
            start_ticks = deg_to_ticks(cfg.eff_sign * cfg.target_ik_deg)
        bus.set_torque(cfg.servo_id, True)
        ok, err = bus.set_goal_ticks(cfg.servo_id, start_ticks)
        if not ok:
            print(f"  [Erreur envoi] {cfg.label}")
        elif err != 0:
            print(f"  [Alerte] {cfg.label} : {decode_error_flags(err)}")
        time.sleep(0.03)
    time.sleep(MOVE_SETTLE_SEC)
    print("Pose initiale atteinte.")


def calibrate_single_servo(
    bus: Any,
    cfg: ServoConfig,
    calib_data: Dict[str, Any],
    json_path: Path,
    index_str: str = "",
) -> str:
    """
    Retourne 'next', 'prev' ou 'quit'.
    """
    eff_sign = cfg.eff_sign
    pid = bus.read_pid(cfg.servo_id)
    deadband_info = f"DB CW={pid.deadband_cw} CCW={pid.deadband_ccw}" if pid else "DB=?"

    existing = calib_data.get("servos", {}).get(str(cfg.servo_id))
    base_goal_deg = cfg.target_ik_deg
    if existing:
        goal_ticks = int(round(float(existing["goal_ticks"])))
        goal_deg_float = eff_sign * ticks_to_deg(goal_ticks)
    else:
        goal_deg_float = base_goal_deg
        goal_ticks = deg_to_ticks(eff_sign * goal_deg_float)

    initial_goal_deg = goal_deg_float
    step_idx = 0  # 0.1°
    torque_on = True

    bus.configure_motion(cfg.servo_id, accel=CALIB_ACCEL, speed=CALIB_SPEED)
    bus.set_torque(cfg.servo_id, True)
    bus.set_goal_ticks(cfg.servo_id, goal_ticks)
    wait_until_settled(bus, cfg.servo_id, timeout_sec=1.2)

    print("\n" + "-" * 78)
    print(
        f"Calibration {index_str}: {cfg.label} | "
        f"dir={cfg.direction:+d} mult={cfg.multiplier:+d} (eff={eff_sign:+d}) | {deadband_info}"
    )
    if cfg.joint == "coxa":
        print("Repère : aligner le plan coxa->genou->pied sur l'angle 0° du gabarit (~2.36 mm/°).")
    elif cfg.joint == "femur":
        print("Repère : même hauteur d'axe entre centre fémur et centre genou (~1.57 mm/°).")
    elif cfg.joint == "tibia":
        print(
            f"Repère : axe genou->pied vertical (pointe à r={NOMINAL_REACH_M * 1000:.1f} mm, ~2.09 mm/° radial)."
        )
        print(
            "         Si le tibia part vers l'extérieur au lieu de rentrer légèrement, "
            "vérifiez direction/multiplier."
        )
    print("Touches : [+ / -> / ↑] +pas | [- / <- / ↓] -pas | ] / [ changer pas | p précharge engrenages")
    print("          t angle exact | l couple ON/OFF | r relire | 0 reset | m inverser sens touches")
    print("          Entrée/s valider | b précédent | x quitter")
    print("-" * 78)

    nudge_sign = 1

    def print_status(prefix: str = "") -> None:
        tel = bus.read_telemetry(cfg.servo_id)
        if tel is None:
            print(f"{prefix}[Erreur lecture télémétrie ID {cfg.servo_id}]")
            return
        err_ticks = goal_ticks - tel.pos_ticks
        err_deg = err_ticks * DEG_PER_TICK
        delta_deg = goal_deg_float - base_goal_deg
        t_str = "ON " if torque_on else "OFF"
        print(
            f"{prefix}pas={STEP_PRESETS_DEG[step_idx]:.1f}° | torque={t_str} | "
            f"consigne={goal_deg_float:+7.2f}° (Δ={delta_deg:+6.2f}°, {goal_ticks:4d} tk) | "
            f"lu={tel.pos_ticks:4d} tk ({ticks_to_deg(tel.pos_ticks):+7.2f}°) | "
            f"G-P={err_ticks:+3d} tk ({err_deg:+5.2f}°) | "
            f"{tel.load_pct:+5.1f}% {tel.voltage_v:.1f}V"
        )

    print_status("  ")

    while True:
        key = read_key()

        if key in ("+", "=", "RIGHT", "UP"):
            goal_deg_float = max(-180.0, min(180.0, goal_deg_float + nudge_sign * STEP_PRESETS_DEG[step_idx]))
            goal_ticks = deg_to_ticks(eff_sign * goal_deg_float)
            torque_on = True
            bus.set_torque(cfg.servo_id, True)
            bus.set_goal_ticks(cfg.servo_id, goal_ticks)
            time.sleep(SETTLE_TIME_SEC)
            print_status("  ")

        elif key in ("-", "_", "LEFT", "DOWN"):
            goal_deg_float = max(-180.0, min(180.0, goal_deg_float - nudge_sign * STEP_PRESETS_DEG[step_idx]))
            goal_ticks = deg_to_ticks(eff_sign * goal_deg_float)
            torque_on = True
            bus.set_torque(cfg.servo_id, True)
            bus.set_goal_ticks(cfg.servo_id, goal_ticks)
            time.sleep(SETTLE_TIME_SEC)
            print_status("  ")

        elif key in ("]", "}"):
            step_idx = min(len(STEP_PRESETS_DEG) - 1, step_idx + 1)
            print(f"  Pas réglé à {STEP_PRESETS_DEG[step_idx]:.1f}°")

        elif key in ("[", "{"):
            step_idx = max(0, step_idx - 1)
            print(f"  Pas réglé à {STEP_PRESETS_DEG[step_idx]:.1f}°")

        elif key.lower() == "m":
            nudge_sign = -nudge_sign
            print(f"  Sens des touches +/- inversé (nudge_sign={nudge_sign:+d}).")

        elif key.lower() == "p":
            torque_on = True
            bus.set_torque(cfg.servo_id, True)
            ok, err = move_with_monotone_approach(
                bus, cfg.servo_id, goal_ticks, eff_sign, APPROACH_OVERSHOOT_DEG
            )
            if not ok:
                print("  [Erreur pendant précharge]")
            elif err != 0:
                print(f"  [Alerte servo] {decode_error_flags(err)}")
            print_status("  [Préchargé] ")

        elif key.lower() == "l":
            torque_on = not torque_on
            bus.set_torque(cfg.servo_id, torque_on)
            time.sleep(0.1)
            if torque_on:
                tel = bus.read_telemetry(cfg.servo_id)
                if tel is not None:
                    goal_ticks = tel.pos_ticks
                    goal_deg_float = eff_sign * ticks_to_deg(goal_ticks)
                    bus.set_goal_ticks(cfg.servo_id, goal_ticks)
            print_status("  [Couple basculé] ")

        elif key.lower() == "r":
            print_status("  [Lecture] ")

        elif key == "0":
            goal_deg_float = initial_goal_deg
            goal_ticks = deg_to_ticks(eff_sign * goal_deg_float)
            torque_on = True
            bus.set_torque(cfg.servo_id, True)
            bus.set_goal_ticks(cfg.servo_id, goal_ticks)
            wait_until_settled(bus, cfg.servo_id, timeout_sec=1.2)
            print_status("  [Reset] ")

        elif key.lower() == "t":
            val_str = input(
                "  Nouvel angle (absolu ex '-9.35', ou relatif ex 'r+1.5' / 'r-0.5') : "
            ).strip()
            if not val_str:
                continue
            try:
                if val_str.lower().startswith("r"):
                    new_deg = goal_deg_float + float(val_str[1:])
                else:
                    new_deg = float(val_str)
            except ValueError:
                print("  Valeur invalide (exemples : -12.4 ou r+1.5).")
                continue
            if not (-180.0 <= new_deg <= 180.0):
                print("  Angle hors plage [-180°, +180°].")
                continue
            goal_deg_float = new_deg
            goal_ticks = deg_to_ticks(eff_sign * goal_deg_float)
            torque_on = True
            bus.set_torque(cfg.servo_id, True)
            bus.set_goal_ticks(cfg.servo_id, goal_ticks)
            wait_until_settled(bus, cfg.servo_id, timeout_sec=1.5)
            print_status("  [Saisi] ")

        elif key in ("\r", "\n", "s", "S"):
            if not torque_on:
                print("  [Attention] Couple OFF : la lecture est faite à l'état libre (verrouillez avec 'l' si besoin).")
            print(f"  Échantillonnage ({N_SAMPLES_VALIDATE} lectures)...")
            stats = sample_telemetry(bus, cfg.servo_id)
            if stats is None:
                print("  [Erreur] Impossible de lire la position moyenne.")
                continue

            mean_ticks = stats["mean_ticks"]
            gp_err_ticks = goal_ticks - mean_ticks
            max_db = max(pid.deadband_cw, pid.deadband_ccw) if pid else 2
            if abs(gp_err_ticks) > max(max_db + 2, 4):
                print(
                    f"  [ALERTE] Écart goal - present = {gp_err_ticks:+.2f} ticks "
                    f"({gp_err_ticks * DEG_PER_TICK:+.2f}°). Vérifiez absence de frottement/charge."
                )
                conf = input("  Valider quand même ? [o/N] : ").strip().lower()
                if conf != "o":
                    continue

            off = compute_offsets(mean_ticks, cfg.target_ik_deg, eff_sign)
            if abs(off["offset_joint_deg"]) > 15.0:
                print(
                    f"  [ALERTE] Offset élevé ({off['offset_joint_deg']:+.2f}°). "
                    "Vérifiez le cran du palonnier ou direction/multiplier."
                )

            calib_data.setdefault("servos", {})[str(cfg.servo_id)] = {
                "servo_id": cfg.servo_id,
                "leg": cfg.leg,
                "joint": cfg.joint,
                "target_ik_deg": cfg.target_ik_deg,
                "direction": cfg.direction,
                "multiplier": cfg.multiplier,
                "eff_sign": eff_sign,
                "goal_ticks": goal_ticks,
                "mean_present_ticks": round(mean_ticks, 4),
                "std_present_ticks": round(stats["std_ticks"], 4),
                "min_present_ticks": stats["min_ticks"],
                "max_present_ticks": stats["max_ticks"],
                "n_samples": stats["n_samples"],
                "voltage_v": round(stats["voltage_v"], 2),
                "temp_c": stats["temp_c"],
                "load_pct": round(stats["load_pct"], 2),
                "current_ma": round(stats["current_ma"], 1),
                "error_flags": stats["error_flags"],
                "pid": asdict(pid) if pid else None,
                "computed": {k: round(v, 6) for k, v in off.items()},
                "timestamp": datetime.now().isoformat(timespec="seconds"),
            }
            save_calibration_file(json_path, calib_data)
            print(
                f"  [SAUVEGARDÉ] ID {cfg.servo_id} : pres={mean_ticks:.2f}±{stats['std_ticks']:.2f} tk | "
                f"offRaw={off['offset_raw_deg']:+.3f}° ({off['offset_raw_rad']:+.5f} rad) | "
                f"offJoint={off['offset_joint_deg']:+.3f}° ({off['offset_joint_rad']:+.5f} rad)"
            )
            return "next"

        elif key.lower() == "b":
            return "prev"

        elif key.lower() == "x":
            return "quit"

        else:
            print(f"  Touche ignorée ({repr(key)}).")


def run_backlash_check(bus: Any, servos: List[ServoConfig]) -> None:
    """
    Mesure rapide du décalage codeur (compliance PID / jeu interne codeur)
    en poussant doucement la patte vers le haut puis vers le bas à la main.
    """
    raw_id = input("\nID du servo à tester pour le jeu / tenue PID : ").strip()
    if not raw_id.isdigit():
        print("ID invalide.")
        return
    sid = int(raw_id)
    cfg = next((s for s in servos if s.servo_id == sid), None)
    ok, _, _ = bus.ping(sid)
    if not ok:
        print(f"Servo ID {sid} absent.")
        return

    tel0 = bus.read_telemetry(sid)
    if tel0 is None:
        print("Erreur lecture télémétrie.")
        return

    bus.set_torque(sid, True)
    bus.set_goal_ticks(sid, tel0.pos_ticks)
    label = cfg.label if cfg else f"ID {sid}"
    print(f"\nTest sur {label} (consigne figée à {tel0.pos_ticks} ticks = {ticks_to_deg(tel0.pos_ticks):+.2f}°).")
    input("1) Laissez la patte au repos puis appuyez sur [Entrée]... ")
    s_rest = sample_telemetry(bus, sid, n_samples=15)

    input("2) Poussez DOUCEMENT le pied vers le HAUT (sens stance) puis [Entrée]... ")
    s_up = sample_telemetry(bus, sid, n_samples=15)

    input("3) Poussez DOUCEMENT le pied vers le BAS puis [Entrée]... ")
    s_down = sample_telemetry(bus, sid, n_samples=15)

    if s_rest and s_up and s_down:
        span_ticks = s_up["mean_ticks"] - s_down["mean_ticks"]
        print(f"\nRésultat {label} :")
        print(f"  Repos : {s_rest['mean_ticks']:.2f} tk ({ticks_to_deg(s_rest['mean_ticks']):+.2f}°) | charge {s_rest['load_pct']:+.1f}%")
        print(f"  Haut  : {s_up['mean_ticks']:.2f} tk ({ticks_to_deg(s_up['mean_ticks']):+.2f}°) | charge {s_up['load_pct']:+.1f}%")
        print(f"  Bas   : {s_down['mean_ticks']:.2f} tk ({ticks_to_deg(s_down['mean_ticks']):+.2f}°) | charge {s_down['load_pct']:+.1f}%")
        print(f"  Écart codeur total : {span_ticks:+.2f} ticks ({span_ticks * DEG_PER_TICK:+.2f}°)")
        print("  Interprétation : si la pointe bouge de plusieurs mm au réglet alors que")
        print("  l'écart codeur reste faible, la perte vient du jeu pignons/flexion hors boucle.")


# ==============================================================================
# PROGRAMME PRINCIPAL
# ==============================================================================

def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Calibration interactive des offsets ST3215.")
    parser.add_argument("--port", default=DEVICENAME, help=f"Port série (défaut : {DEVICENAME})")
    parser.add_argument("--baud", type=int, default=BAUDRATE, help=f"Baudrate (défaut : {BAUDRATE})")
    parser.add_argument(
        "--output",
        default=CALIB_JSON_DEFAULT,
        help=f"Fichier JSON de sauvegarde des mesures brutes (défaut : {CALIB_JSON_DEFAULT})",
    )
    parser.add_argument(
        "--report",
        metavar="JSON_FILE",
        help="Affiche seulement le bilan recalculé depuis un JSON existant (sans ouvrir le port).",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Mode simulation sans port série matériel.",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    json_path = Path(args.output)

    if args.report:
        data = load_calibration_file(Path(args.report))
        print_summary_report(data, SERVOS)
        return

    print_reference_banner()
    calib_data = load_calibration_file(json_path)
    if calib_data.get("servos"):
        print(f"Mesures existantes chargées depuis {json_path} ({len(calib_data['servos'])} servo(s)).")

    bus: Any = MockST3215Bus() if args.dry_run else ST3215Bus(args.port, args.baud)
    try:
        bus.open()
    except Exception as exc:
        print(f"Erreur d'ouverture bus : {exc}")
        return

    online_servos: List[ServoConfig] = []
    try:
        online_servos = preflight_scan(bus, SERVOS)
        if not online_servos:
            print("Aucun servo de la table SERVOS détecté.")
            return

        while True:
            print("\nMenu :")
            print("  1) Calibrer TOUS les servos en ligne (mise en pose de référence globale)")
            print("  2) Calibrer un seul servo (par ID)")
            print("  3) Afficher le bilan des offsets (degrés, radians, ticks)")
            print("  4) Test rapide de jeu mécanique / compliance PID sur un servo")
            print("  q) Quitter")
            choice = input("Choix : ").strip().lower()

            if choice == "q":
                break

            elif choice == "3":
                print_summary_report(calib_data, SERVOS)

            elif choice == "4":
                run_backlash_check(bus, online_servos)

            elif choice == "1":
                input(
                    "\nVérifiez que le châssis est calé à plat et que les 6 pattes sont libres,\n"
                    "puis appuyez sur [Entrée] pour activer le couple et aller à la pose de référence..."
                )
                move_group_to_initial_pose(bus, online_servos, calib_data)
                idx = 0
                while 0 <= idx < len(online_servos):
                    action = calibrate_single_servo(
                        bus,
                        online_servos[idx],
                        calib_data,
                        json_path,
                        index_str=f"[{idx + 1}/{len(online_servos)}]",
                    )
                    if action == "next":
                        idx += 1
                    elif action == "prev":
                        idx = max(0, idx - 1)
                    elif action == "quit":
                        break
                print_summary_report(calib_data, SERVOS)

            elif choice == "2":
                raw_id = input("ID du servo à calibrer : ").strip()
                if not raw_id.isdigit():
                    print("ID invalide.")
                    continue
                sid = int(raw_id)
                cfg = next((s for s in online_servos if s.servo_id == sid), None)
                if cfg is None:
                    print(f"ID {sid} absent ou non listé dans SERVOS.")
                    continue
                calibrate_single_servo(bus, cfg, calib_data, json_path, index_str="[1/1]")
                print_summary_report(calib_data, SERVOS)

            else:
                print("Choix non reconnu.")

    except KeyboardInterrupt:
        print("\nInterruption clavier — progression sauvegardée dans", json_path)
    finally:
        if online_servos and not args.dry_run:
            try:
                ans = input("\nRelâcher le couple sur tous les servos en ligne ? [o/N] : ").strip().lower()
                if ans == "o":
                    for cfg in online_servos:
                        bus.set_torque(cfg.servo_id, False)
                    print("Couple désactivé.")
            except EOFError:
                pass
        bus.close()
        print("Port série fermé.")


if __name__ == "__main__":
    main()