from scservo_sdk import COMM_SUCCESS, PacketHandler, PortHandler

DEVICENAME = '/dev/ttyAMA0'
BAUDRATE = 1000000

# Registres EEPROM / SRAM du Feetech ST3215 (Protocole 0)
ADDR_ID = 5        # 1 octet (EEPROM, 0..253, défaut usine = 1)
ADDR_LOCK = 55     # 1 octet (SRAM, 0 = EEPROM déverrouillée, 1 = verrouillée)


def scan_bus(packet_handler: PacketHandler, port_handler: PortHandler, max_id: int = 20) -> list[int]:
    print(f"Scan des IDs 0 à {max_id}...")
    found = []
    for sid in range(max_id + 1):
        model, comm_res, _ = packet_handler.ping(port_handler, sid)
        if comm_res == COMM_SUCCESS:
            found.append(sid)
            print(f"  -> ID {sid:2d} détecté (Modèle: {model})")
    if not found:
        print("  Aucun servomoteur détecté.")
    return found


def change_servo_id(
    packet_handler: PacketHandler, port_handler: PortHandler, current_id: int, new_id: int
) -> bool:
    # 1. Vérifier que le servo actuel répond
    model, comm_res, _ = packet_handler.ping(port_handler, current_id)
    if comm_res != COMM_SUCCESS:
        print(f"Erreur : aucun servo ne répond sur l'ID {current_id} ({packet_handler.getTxRxResult(comm_res)}).")
        return False

    if current_id == new_id:
        print(f"Le servo est déjà configuré sur l'ID {new_id}.")
        return True

    # 2. Vérifier qu'aucun autre servo n'occupe déjà le nouvel ID
    _, conflict_res, _ = packet_handler.ping(port_handler, new_id)
    if conflict_res == COMM_SUCCESS:
        confirm = input(
            f"Attention : un servo répond déjà sur l'ID {new_id} ! Continuer quand même ? (o/N) : "
        ).strip().lower()
        if confirm != 'o':
            print("Opération annulée.")
            return False

    # 3. Déverrouiller l'EEPROM (registre 55 = 0)
    comm_res, err = packet_handler.write1ByteTxRx(port_handler, current_id, ADDR_LOCK, 0)
    if comm_res != COMM_SUCCESS or err != 0:
        print(f"Erreur déverrouillage EEPROM : {packet_handler.getTxRxResult(comm_res)} (err={err})")
        return False

    # 4. Écrire le nouvel ID dans l'EEPROM (registre 5)
    comm_res, err = packet_handler.write1ByteTxRx(port_handler, current_id, ADDR_ID, new_id)
    if comm_res != COMM_SUCCESS or err != 0:
        print(f"Erreur écriture nouvel ID : {packet_handler.getTxRxResult(comm_res)} (err={err})")
        packet_handler.write1ByteTxRx(port_handler, current_id, ADDR_LOCK, 1)
        return False

    # 5. Reverrouiller l'EEPROM sur le nouvel ID (le servo répond déjà sur new_id)
    comm_res, err = packet_handler.write1ByteTxRx(port_handler, new_id, ADDR_LOCK, 1)
    if comm_res != COMM_SUCCESS or err != 0:
        print(f"Avertissement verrouillage EEPROM sur ID {new_id} : {packet_handler.getTxRxResult(comm_res)}")

    # 6. Vérification finale par Ping sur le nouvel ID
    model_after, ping_res, _ = packet_handler.ping(port_handler, new_id)
    if ping_res == COMM_SUCCESS:
        print(f"Succès ! Servo (Modèle {model_after}) passé de l'ID {current_id} -> ID {new_id} (sauvegardé en EEPROM).")
        return True

    print(f"Échec de vérification sur le nouvel ID {new_id}.")
    return False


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
            raw_cur = input("\nID actuel du servo (0-253, 's'=scanner le bus, 'q'=quitter) : ").strip().lower()
            if raw_cur == 'q':
                break
            if raw_cur == 's':
                scan_bus(packet_handler, port_handler)
                continue
            if not raw_cur.isdigit() or not (0 <= int(raw_cur) <= 253):
                print("Entrée invalide (entier entre 0 et 253 attendu).")
                continue

            current_id = int(raw_cur)

            raw_new = input(f"Nouvel ID à attribuer au servo {current_id} (0-253, 'c'=annuler) : ").strip().lower()
            if raw_new == 'c':
                continue
            if not raw_new.isdigit() or not (0 <= int(raw_new) <= 253):
                print("Entrée invalide (entier entre 0 et 253 attendu).")
                continue

            new_id = int(raw_new)
            change_servo_id(packet_handler, port_handler, current_id, new_id)

    except KeyboardInterrupt:
        print("\nInterruption clavier.")
    finally:
        port_handler.closePort()
        print("Port série fermé.")


if __name__ == '__main__':
    main()