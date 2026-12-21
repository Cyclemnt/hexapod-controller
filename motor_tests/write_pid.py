import time
from scservo_sdk import COMM_SUCCESS, PacketHandler, PortHandler

DEVICENAME = '/dev/ttyAMA0'
BAUDRATE = 1000000

# Registres ST3215 (Protocole 0)
ADDR_P_GAIN = 21        # 1 octet (0..254)
ADDR_D_GAIN = 22        # 1 octet (0..254)
ADDR_I_GAIN = 23        # 1 octet (0..254)
ADDR_LOCK = 55          # 1 octet (0 = déverrouillé pour écriture EEPROM, 1 = verrouillé)

# Valeurs d'usine relevées sur ton ST3215-C018 (Modèle 777)
DEFAULT_P = 32
DEFAULT_I = 0
DEFAULT_D = 32

PARAM_MAP = {
    'p': ("P (Proportionnel)", ADDR_P_GAIN),
    'i': ("I (Intégral)", ADDR_I_GAIN),
    'd': ("D (Dérivé)", ADDR_D_GAIN),
}


def read_pid(packet_handler: PacketHandler, port_handler: PortHandler, servo_id: int) -> tuple[int, int, int] | None:
    for _ in range(3):
        data, comm_res, _ = packet_handler.readTxRx(port_handler, servo_id, ADDR_P_GAIN, 3)
        if comm_res == COMM_SUCCESS and len(data) >= 3:
            p_val, d_val, i_val = data[0], data[1], data[2]
            return p_val, i_val, d_val
        time.sleep(0.01)

    print(f"  [ID {servo_id:2d}] Erreur lecture : {packet_handler.getTxRxResult(comm_res)}")
    return None


def write_eeprom_bytes(
    packet_handler: PacketHandler,
    port_handler: PortHandler,
    servo_id: int,
    start_addr: int,
    payload: list[int],
    label: str,
) -> bool:
    for attempt in range(1, 3):
        # 1. Déverrouiller l'EEPROM (registre 55 -> 0)
        comm_res, _ = packet_handler.write1ByteTxRx(port_handler, servo_id, ADDR_LOCK, 0)
        if comm_res != COMM_SUCCESS:
            time.sleep(0.015)
            continue
        time.sleep(0.01)

        # 2. Écrire en EEPROM
        if len(payload) == 1:
            comm_res, err = packet_handler.write1ByteTxRx(port_handler, servo_id, start_addr, payload[0])
        else:
            comm_res, err = packet_handler.writeTxRx(port_handler, servo_id, start_addr, len(payload), payload)

        # Laisser le temps au contrôleur interne de flasher l'EEPROM
        time.sleep(0.025)

        # 3. Reverrouiller l'EEPROM (registre 55 -> 1)
        packet_handler.write1ByteTxRx(port_handler, servo_id, ADDR_LOCK, 1)
        time.sleep(0.01)

        if comm_res == COMM_SUCCESS and err == 0:
            return True

        if attempt == 2:
            print(f"  [ID {servo_id:2d}] Échec écriture {label} : {packet_handler.getTxRxResult(comm_res)} (err={err})")

    return False


def write_single_pid(
    packet_handler: PacketHandler,
    port_handler: PortHandler,
    servo_id: int,
    param_key: str,
    new_value: int,
) -> bool:
    label, addr = PARAM_MAP[param_key]
    write_ok = write_eeprom_bytes(packet_handler, port_handler, servo_id, addr, [new_value], label)

    updated = read_pid(packet_handler, port_handler, servo_id)
    if updated is not None:
        p_val, i_val, d_val = updated
        print(f"  [ID {servo_id:2d}] Valeurs confirmées -> P={p_val}, I={i_val}, D={d_val}")
    return write_ok


def reset_pid(packet_handler: PacketHandler, port_handler: PortHandler, servo_id: int) -> bool:
    payload = [DEFAULT_P, DEFAULT_D, DEFAULT_I]
    write_ok = write_eeprom_bytes(packet_handler, port_handler, servo_id, ADDR_P_GAIN, payload, "Reset PID")

    updated = read_pid(packet_handler, port_handler, servo_id)
    if updated is not None:
        p_val, i_val, d_val = updated
        print(f"  [ID {servo_id:2d}] Reset confirmé     -> P={p_val}, I={i_val}, D={d_val}")
    return write_ok


def scan_online_ids(packet_handler: PacketHandler, port_handler: PortHandler, max_id: int = 17) -> list[int]:
    online = []
    for sid in range(max_id + 1):
        _, comm_res, _ = packet_handler.ping(port_handler, sid)
        if comm_res == COMM_SUCCESS:
            online.append(sid)
    return online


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
            raw_id = input(
                "\nID du servo à modifier (0-253, 'all' pour tous les servos 0..17, 'q' pour quitter) : "
            ).strip().lower()

            if raw_id == 'q':
                break

            if raw_id == 'all':
                target_ids = scan_online_ids(packet_handler, port_handler, max_id=17)
                if not target_ids:
                    print("Aucun servo détecté sur 0..17.")
                    continue
                print(f"Servos détectés ({len(target_ids)}) : {target_ids}")
            elif raw_id.isdigit() and (0 <= int(raw_id) <= 253):
                sid = int(raw_id)
                _, comm_res, _ = packet_handler.ping(port_handler, sid)
                if comm_res != COMM_SUCCESS:
                    print(f"Servo ID {sid} hors ligne ({packet_handler.getTxRxResult(comm_res)}).")
                    continue
                current = read_pid(packet_handler, port_handler, sid)
                if current:
                    print(f"Valeurs actuelles ID {sid} -> P={current[0]}, I={current[1]}, D={current[2]}")
                target_ids = [sid]
            else:
                print("Entrée invalide.")
                continue

            while True:
                choice = input(
                    "\nAction ('p', 'i', 'd', 'reset' pour P=32 I=0 D=32, 'id' pour changer de servo, 'q' pour quitter) : "
                ).strip().lower()

                if choice == 'q':
                    return
                if choice == 'id':
                    break
                if choice == 'reset':
                    for sid in target_ids:
                        reset_pid(packet_handler, port_handler, sid)
                    continue
                if choice not in PARAM_MAP:
                    print("Choix invalide. Tape 'p', 'i', 'd' ou 'reset'.")
                    continue

                raw_val = input(f"Nouvelle valeur pour {choice.upper()} (0 à 254) : ").strip()
                if not raw_val.isdigit() or not (0 <= int(raw_val) <= 254):
                    print("Valeur invalide (entier entre 0 et 254 attendu).")
                    continue

                val = int(raw_val)
                for sid in target_ids:
                    write_single_pid(packet_handler, port_handler, sid, choice, val)

    except KeyboardInterrupt:
        print("\nInterruption clavier.")
    finally:
        port_handler.closePort()
        print("Port série fermé.")


if __name__ == '__main__':
    main()
