import re
import sys
import time
import tempfile
import zlib
import binascii
import os

import serial
from serial.tools.miniterm import Miniterm, key_description
from serial.tools.list_ports import comports
import microfs

MICROBIT_PID = 516     # 0x0204
MICROBIT_VID = 3368    # 0x0D28
BAUDRATE = 115200
PARITY = 'N'
ARM = 'https://developer.mbed.org/handbook/Windows-serial-configuration'
EXIT_CHAR = chr(0x1D)    # GS/CTRL+]

# Regular expression to match the device id of the micro:bit
RE_VID_PID = re.compile("VID:PID=([0-9A-F]+):([0-9A-F]+)", re.I)

def find_microbit():
    """
    Returns the port for the first micro:bit found connected to the computer
    running this script. If no micro:bit is found, returns None.
    """
    for port, desc, opts in comports():
        match = RE_VID_PID.search(opts)
        if match:
            vid, pid = match.groups()
            vid, pid = int(vid, 16), int(pid, 16)
            if vid == MICROBIT_VID and pid == MICROBIT_PID:
                return port
    if sys.platform.startswith('win'):
        # No COM port found, so give an informative prompt.
        sys.stderr.write('Have you installed the micro:bit driver?\n')
        sys.stderr.write('For more details see: {}\n'.format(ARM))
    return None


def connect_miniterm(ser):
    try:
        return Miniterm(
            ser,
            echo=False,
            #convert_outgoing=2,
            #repr_mode=0,
        )
    except serial.SerialException as e:
        if e.errno == 16:
            # Device is busy. Explain what to do.
            sys.stderr.write(
                "Found micro:bit, but the device is busy. "
                "Wait up to 20 seconds, or "
                "press the reset button on the "
                "back of the device next to the yellow light; "
                "then try again.\n"
            )
        elif e.errno == 13:
            print("Found micro:bit, but could not connect.".format(port), file=sys.stderr)
            print(e, file=sys.stderr)
            print('On linux, try adding yourself to the "dialout" group', file=sys.stderr)
            print('sudo usermod -a -G dialout <your-username>', file=sys.stderr)

        else:
            # Try to be as helpful as possible.
            sys.stderr.write("Found micro:bit, but could not connect via" +
                             " port %r: %s\n" % (port, e))
            sys.stderr.write("I'm not sure what to suggest. :-(\n")
        sys.exit(1)


def crc32_file(path):
    h = 0
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(8192), b""):
            h = zlib.crc32(chunk, h)
    return h & 0xFFFFFFFF  # unsigned 32-bit


if __name__ == '__main__':

    print("\nStarting deployment to micro:bit...")

    # Find the micro:bit com port
    port = find_microbit()
    if port:
        print("Found micro:bit on port: {}".format(port))
    else:
        sys.stderr.write('No micro:bit found connected to the computer.\n')
        sys.exit(1)

    # Get local files and their CRCs
    local_files = {}
    total_size = 0
    print("\nLocal files:")
    for f in os.listdir('src'):
        fp = os.path.join('src', f)
        size = os.path.getsize(fp)
        crc = binascii.hexlify(crc32_file(fp).to_bytes(4, 'little')).decode('utf-8')
        local_files[f] = crc
        total_size += size
        print(f"\t{f} - {crc} - {size}")
    print(f"Total size: {total_size} bytes\n")

    # Get remote files and their CRCs
    remote_files = {}
    with serial.Serial(port, BAUDRATE) as ser:

        print("Stop micro:bit to run deploy")
        ser.write(b'\x03\x03')
        time.sleep(1)

        # fetch the manifest file from the micro:bit
        with tempfile.NamedTemporaryFile(delete=False, mode='w') as tmp:
            try:
                microfs.get("manifest", target=tmp.name, serial=ser)
                time.sleep(0.1)
                tmp.flush()
                print("Remote manifest file downloaded.")

                print("Remote files:")
                with open(tmp.name, 'r') as f:
                    for line in f:
                        line = line.strip()
                        if not line:
                            continue
                        fname, fcrc = line.split(':', 1)
                        remote_files[fname] = fcrc
                        print(f"\t{line}")
            except:
                print("No manifest file found on micro:bit.")
        os.unlink(tmp.name)

        # Compare local and remote files, upload if different or missing
        for fname, fcrc in local_files.items():
            if fname not in remote_files:
                print(f"Uploading missing file: {fname}")
                microfs.put(os.path.join('src', fname), target=fname, serial=ser)
                time.sleep(0.1)
            elif remote_files[fname] != fcrc:
                print(f"Uploading modified file: {fname}")
                microfs.put(os.path.join('src', fname), target=fname, serial=ser)
                time.sleep(0.1)
            else:
                print(f"File up-to-date: {fname}")

        # Remove files that are on the micro:bit but not locally
        for fname in remote_files:
            if fname not in local_files:
                print(f"Removing obsolete file: {fname}")
                microfs.rm(fname, serial=ser)
                time.sleep(0.1)

        # Create and upload manifest file
        with tempfile.NamedTemporaryFile(delete=False, mode='w') as tmp:
            for fname, fcrc in local_files.items():
                tmp.writelines([f"{fname}:{fcrc}\n"])
            tmp.flush()
            microfs.put(tmp.name, target="manifest", serial=ser)
            time.sleep(1)
            print("Manifest file uploaded.\n")
        os.unlink(tmp.name)

        # Reset the micro:bit to run the new code
        print("Resetting micro:bit to  run new code...")
        ser.write(b'\x03\x03')
        time.sleep(0.1)
        ser.write(b'\x04')
        time.sleep(0.1)

        miniterm = connect_miniterm(ser)
        # Emit some helpful information about the program and MicroPython.
        shortcut_message = 'Quit: {} | Stop program: Ctrl+C | Reset: Ctrl+D\n'
        help_message = 'Type \'help()\' (without the quotes) then press ENTER.\n'
        sys.stderr.write(shortcut_message.format(key_description(EXIT_CHAR)))
        sys.stderr.write(help_message)
        # Start everything.
        miniterm.exit_character = EXIT_CHAR
        miniterm.set_rx_encoding('utf-8')
        miniterm.set_tx_encoding('utf-8')
        miniterm.start()
        #miniterm.serial.write(b'\x03')  # Connecting stops the running program.
        try:
            miniterm.join(True)
        except KeyboardInterrupt:
            pass
        sys.stderr.write('\nEXIT - see you soon... :-)\n')

    print("Done.")
