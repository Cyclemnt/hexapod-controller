import math
import time
from scservo_sdk import COMM_SUCCESS, PacketHandler, PortHandler

DEVICENAME = '/dev/ttyAMA0'
BAUDRATE = 1000000

# Registres de commande ST3215 (Protocole 0)
ADDR_TORQUE_ENABLE = 40      # 1 octet  (1 = actif, 0 = libre)
ADDR_ACCELERATION  = 41      # 1 octet  (0 à 254)
ADDR_GOAL_POSITION = 42      # 2 octets (0 à 4095)
ADDR_GOAL_SPEED    = 46      # 2 octets (pas/seconde)

# Registres de télémétrie ST3215 (bloc contigu 56..70 = 15 octets)
ADDR_PRESENT_POSITION = 56   # 2 octets (0..4095, 2048 = 0°)
TELEMETRY_LEN = 15           # 56..70 inclus


def deg_to_ticks(angle_deg: float) -> int:
    ticks = round(2048.0 + (angle_deg * 4096.0 / 360.0))
    return max(0, min(4095, int(ticks)))


def ticks_to_deg(ticks: int) -> float:
    return (ticks - 2048) * 360.0 / 4096.0


def ticks_to_rad(ticks: int) -> float:
    return (ticks - 2048) * (2.0 * math.pi) / 4096.0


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


def read_all_feedback(packet_handler: PacketHandler, port_handler: PortHandler, servo_id: int) -> bool:
    data, comm_result, error = packet_handler.readTxRx(
        port_handler, servo_id, ADDR_PRESENT_POSITION, TELEMETRY_LEN
    )
    if comm_result != COMM_SUCCESS:
        print(f"  [Erreur lecture] {packet_handler.getTxRxResult(comm_result)}")
        return False

    pos_ticks = data[0] | (data[1] << 8)
    raw_speed = data[2] | (data[3] << 8)
    speed = -(raw_speed & 0x7FFF) if (raw_speed & 0x8000) else (raw_speed & 0x7FFF)

    raw_load = data[4] | (data[5] << 8)
    load = -(raw_load & 0x03FF) if (raw_load & 0x0400) else (raw_load & 0x03FF)

    voltage_v = data[6] * 0.1
    temp_c = data[7]
    async_flag = data[8]
    hw_status = data[9]
    moving = data[10]

    raw_current = data[13] | (data[14] << 8)
    current_ma = (-(raw_current & 0x7FFF) if (raw_current & 0x8000) else (raw_current & 0x7FFF)) * 6.5

    print(f"\n--- Retour complet Servo ID {servo_id} ---")
    print(f"  Position    : {pos_ticks} ticks | {ticks_to_deg(pos_ticks):+7.2f}° | {ticks_to_rad(pos_ticks):+6.3f} rad")
    print(f"  Vitesse     : {speed:+d} pas/s")
    print(f"  Charge      : {load / 10.0:+6.1f} % (brut: {raw_load})")
    print(f"  Tension     : {voltage_v:.1f} V")
    print(f"  Température : {temp_c} °C")
    print(f"  Courant     : {current_ma:+.0f} mA")
    print(f"  En mouvement: {'Oui' if moving else 'Non'} (async={async_flag})")
    print(f"  Statut/Err  : {decode_error_flags(hw_status | error)}")
    print(f"  Octets bruts: {[hex(b) for b in data]}")
    return True


def scan_bus(packet_handler: PacketHandler, port_handler: PortHandler, max_id: int = 17) -> None:
    print(f"Scan des IDs 0 à {max_id}...")
    found = []
    for sid in range(max_id + 1):
        model, comm_result, _ = packet_handler.ping(port_handler, sid)
        if comm_result == COMM_SUCCESS:
            found.append((sid, model))
    if not found:
        print("Aucun servomoteur détecté.")
    else:
        for sid, model in found:
            print(f"  -> ID {sid:2d} détecté (Modèle: {model})")


def main() -> None:
    port_handler = PortHandler(DEVICENAME)
    packet_handler = PacketHandler(0)

    if not port_handler.openPort():
        print(f"Erreur : impossible d'ouvrir {DEVICENAME}")
        return

    if not port_handler.setBaudRate(BAUDRATE):
        print("Erreur : impossible de régler le baudrate")
        port_handler.closePort()
        return

    try:
        while True:
            raw_id = input("\nID du servo à tester (0-253, 's' pour scanner 0..17, 'q' pour quitter) : ").strip().lower()
            if raw_id == 'q':
                break
            if raw_id == 's':
                scan_bus(packet_handler, port_handler)
                continue
            if not raw_id.isdigit() or not (0 <= int(raw_id) <= 253):
                print("Entrée invalide.")
                continue

            servo_id = int(raw_id)
            model_number, comm_result, error = packet_handler.ping(port_handler, servo_id)
            if comm_result != COMM_SUCCESS:
                print(f"Échec du Ping sur ID {servo_id} : {packet_handler.getTxRxResult(comm_result)}")
                continue

            print(f"Servo ST3215 connecté (ID: {servo_id}, Modèle: {model_number}, Erreur ping: {decode_error_flags(error)})")
            packet_handler.write1ByteTxRx(port_handler, servo_id, ADDR_ACCELERATION, 50)
            packet_handler.write2ByteTxRx(port_handler, servo_id, ADDR_GOAL_SPEED, 1000)
            read_all_feedback(packet_handler, port_handler, servo_id)

            # Boucle de pilotage sur le servo sélectionné
            while True:
                cmd = input(
                    f"\n[Servo {servo_id}] Angle en degrés (-180..180), 'r'=relire, 'l'=couple libre, 'id'=changer ID, 'q'=quitter : "
                ).strip().lower()

                if cmd == 'q':
                    return
                if cmd == 'id':
                    break
                if cmd == 'r':
                    read_all_feedback(packet_handler, port_handler, servo_id)
                    continue
                if cmd == 'l':
                    packet_handler.write1ByteTxRx(port_handler, servo_id, ADDR_TORQUE_ENABLE, 0)
                    print(f"Couple désactivé sur ID {servo_id} (palonnier libre).")
                    read_all_feedback(packet_handler, port_handler, servo_id)
                    continue

                try:
                    angle_deg = float(cmd)
                except ValueError:
                    print("Commande non reconnue.")
                    continue

                if not (-180.0 <= angle_deg <= 180.0):
                    print("Angle hors plage [-180°, +180°].")
                    continue

                target_ticks = deg_to_ticks(angle_deg)
                print(f"Envoi : {angle_deg:+.2f}° -> {target_ticks} ticks")
                packet_handler.write1ByteTxRx(port_handler, servo_id, ADDR_TORQUE_ENABLE, 1)
                _, comm_res, err = packet_handler.write2ByteTxRx(
                    port_handler, servo_id, ADDR_GOAL_POSITION, target_ticks
                )
                if comm_res != COMM_SUCCESS:
                    print(f"Erreur d'envoi : {packet_handler.getTxRxResult(comm_res)}")
                    continue
                if err != 0:
                    print(f"Alerte servo : {decode_error_flags(err)}")

                time.sleep(0.8)
                read_all_feedback(packet_handler, port_handler, servo_id)

    except KeyboardInterrupt:
        print("\nInterruption clavier.")
    finally:
        port_handler.closePort()
        print("Port série fermé.")


if __name__ == '__main__':
    main()