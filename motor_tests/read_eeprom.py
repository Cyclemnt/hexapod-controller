from scservo_sdk import COMM_SUCCESS, PacketHandler, PortHandler

DEVICENAME = '/dev/ttyAMA0'
BAUDRATE = 1000000

# Registres EEPROM / RAM du ST3215 (Protocole 0)
ADDR_P_GAIN = 21             # 1 octet (Proportionnel)
ADDR_D_GAIN = 22             # 1 octet (Dérivé)
ADDR_I_GAIN = 23             # 1 octet (Intégral)
ADDR_DEADBAND_CW = 26        # 1 octet (Zone morte horaire)
ADDR_DEADBAND_CCW = 27       # 1 octet (Zone morte anti-horaire)
ADDR_PRESENT_POSITION = 56   # 2 octets (0..4095)


def ticks_to_deg(ticks: int) -> float:
    return (ticks - 2048) * 360.0 / 4096.0


def read_servo_pid(packet_handler: PacketHandler, port_handler: PortHandler, servo_id: int) -> bool:
    model_number, comm_result, error = packet_handler.ping(port_handler, servo_id)
    if comm_result != COMM_SUCCESS:
        print(f"  [ID {servo_id:2d}] Hors ligne ({packet_handler.getTxRxResult(comm_result)})")
        return False

    # Lecture contiguë des registres 21 à 27 (7 octets : P, D, I, ..., deadband CW/CCW)
    pid_data, comm_res, _ = packet_handler.readTxRx(port_handler, servo_id, ADDR_P_GAIN, 7)
    if comm_res != COMM_SUCCESS:
        print(f"  [ID {servo_id:2d}] Erreur lecture PID : {packet_handler.getTxRxResult(comm_res)}")
        return False

    p_gain = pid_data[0]
    d_gain = pid_data[1]
    i_gain = pid_data[2]
    cw_dead = pid_data[5]
    ccw_dead = pid_data[6]

    # Lecture télémétrie rapide (56..63 = 8 octets)
    tel_data, comm_tel, _ = packet_handler.readTxRx(port_handler, servo_id, ADDR_PRESENT_POSITION, 8)
    if comm_tel == COMM_SUCCESS:
        pos_ticks = tel_data[0] | (tel_data[1] << 8)
        voltage_v = tel_data[6] * 0.1
        temp_c = tel_data[7]
        info_tel = f"| Pos: {pos_ticks:4d} ({ticks_to_deg(pos_ticks):+6.1f}°) | {voltage_v:.1f}V | {temp_c}°C"
    else:
        info_tel = ""

    print(
        f"  [ID {servo_id:2d} | Modèle {model_number}] "
        f"P={p_gain:3d}, I={i_gain:3d}, D={d_gain:3d} "
        f"(Deadband CW={cw_dead}, CCW={ccw_dead}) {info_tel}"
    )
    return True


def scan_and_read_all(packet_handler: PacketHandler, port_handler: PortHandler, max_id: int = 17) -> None:
    print(f"\nLecture de tous les servos (IDs 0 à {max_id})...")
    count = 0
    for sid in range(max_id + 1):
        _, comm_result, _ = packet_handler.ping(port_handler, sid)
        if comm_result == COMM_SUCCESS:
            read_servo_pid(packet_handler, port_handler, sid)
            count += 1
    print(f"Total détecté : {count} servomoteur(s).")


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
                "\nID du servo à lire (0-253, 'a' pour lire tous 0..17, 'q' pour quitter) : "
            ).strip().lower()

            if raw_id == 'q':
                break
            if raw_id == 'a':
                scan_and_read_all(packet_handler, port_handler, max_id=17)
                continue
            if not raw_id.isdigit() or not (0 <= int(raw_id) <= 253):
                print("Entrée invalide.")
                continue

            read_servo_pid(packet_handler, port_handler, int(raw_id))

    except KeyboardInterrupt:
        print("\nInterruption clavier.")
    finally:
        port_handler.closePort()
        print("Port série fermé.")


if __name__ == '__main__':
    main()
