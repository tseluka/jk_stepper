#!/usr/bin/env python3
"""Hold-to-run keyboard + gamepad control for the jk_stepper sketch.

    python3 jk_keys.py [port] [--device /dev/input/js0]     default port: auto-detected Uno

  keyboard: hold J = move left, hold K = move right, let go = stop,
            S or space = stop, X = emergency stop, Q or Ctrl-C = stop and quit.
  gamepad:  hold L1 = move left, hold R1 = move right, let go = stop.

The gamepad reports real press/release. A terminal can't see key releases, so for the keyboard
"held" is detected from auto-repeat: while repeat characters keep arriving the motor runs; when they
stop, it stops. Before auto-repeat kicks in (repeat_delay, 250-600 ms) the key counts as held for
FIRST_HOLD_S, so a quick tap gives a short spin. If the pad is missing, the keyboard still works.

Uses only the Python standard library (no pyserial). Close the Arduino Serial Monitor first:
only one program can use the port at a time.
"""
import argparse
import errno
import glob
import os
import select
import struct
import sys
import termios
import time
import tty

HEARTBEAT_S = 0.05      # resend the held direction this often (the Uno stops after 200 ms of silence)
FIRST_HOLD_S = 0.70     # wait this long for auto-repeat to start (must exceed Hyprland repeat_delay)
REPEAT_GAP_S = 0.12     # once repeating, a gap this long means the key was released

# ---- Gamepad mapping (same pad and rail buttons as z1_gamepad.py; check with its --identify) ----
DEVICE = "/dev/input/js0"
PAD_BUTTONS = {4: "j", 5: "k"}      # L1 = left, R1 = right
# --------------------------------------------------------------------------------------------------

JS_EVENT = struct.Struct("IhBB")    # time(ms), value, type, number
JS_BUTTON, JS_INIT = 0x01, 0x80

LABELS = {"j": "<-  LEFT (J)", "k": "RIGHT (K)  ->", None: "STOPPED"}


def find_uno():
    """First Arduino in /dev/serial/by-id, else the first /dev/ttyACM*, else /dev/ttyACM0."""
    ports = sorted(glob.glob("/dev/serial/by-id/*Arduino*")) or sorted(glob.glob("/dev/ttyACM*"))
    return ports[0] if ports else "/dev/ttyACM0"


def open_serial(port):
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    tty.setraw(fd)
    attrs = termios.tcgetattr(fd)
    attrs[2] |= termios.CLOCAL | termios.CREAD          # cflag
    attrs[4] = attrs[5] = termios.B115200                # ispeed, ospeed
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    return fd


def read_events(fd):
    data = os.read(fd, JS_EVENT.size * 64)
    if not data:
        raise OSError(errno.ENODEV, "device closed")
    for off in range(0, len(data) - JS_EVENT.size + 1, JS_EVENT.size):
        yield JS_EVENT.unpack_from(data, off)


def say(msg):
    sys.stdout.write("\r\x1b[K" + msg + "\r\n")         # raw mode: needs explicit \r
    sys.stdout.flush()


def run(ser, js):
    stdin = sys.stdin.fileno()
    kb_held = None          # keyboard: 'j', 'k' or None
    kb_repeating = False    # has auto-repeat started for the held key?
    kb_last = 0.0
    pad_held = []           # pad directions held down, most recent last
    sent = None             # what the motor is doing: 'j', 'k' or None
    last_beat = 0.0
    serial_buf = b""

    def write(b):
        try:
            os.write(ser, b)
        except OSError:
            pass

    say("keyboard: hold J = left / K = right.  pad: hold L1 = left / R1 = right.")
    say("S/space = stop, X = e-stop, Q = quit" + ("" if js is not None else "   (no gamepad)"))
    while True:
        fds = [stdin, ser] + ([js] if js is not None else [])
        r, _, _ = select.select(fds, [], [], 0.01)
        now = time.monotonic()

        if stdin in r:
            for ch in os.read(stdin, 64).decode(errors="ignore").lower():
                if ch in "jk":
                    if ch == kb_held:
                        kb_repeating = True
                    else:
                        kb_held, kb_repeating = ch, False
                    kb_last = now
                elif ch in "s ":
                    kb_held = None
                    pad_held.clear()
                elif ch == "x":
                    kb_held = None
                    pad_held.clear()
                    write(b"x")
                    sent = None
                    say("E-STOP")
                elif ch in "q\x03\x04":         # q, Ctrl-C, Ctrl-D
                    return

        if js is not None and js in r:
            try:
                for _, value, etype, num in read_events(js):
                    if etype & JS_INIT or etype != JS_BUTTON or num not in PAD_BUTTONS:
                        continue
                    d = PAD_BUTTONS[num]
                    if d in pad_held:
                        pad_held.remove(d)
                    if value:
                        pad_held.append(d)
            except BlockingIOError:
                pass
            except OSError:
                os.close(js)
                js = None
                pad_held.clear()
                say("pad disconnected; keyboard still works")

        if ser in r:
            try:
                serial_buf += os.read(ser, 256)
            except BlockingIOError:
                pass
            except OSError:
                say("Uno disconnected")
                return
            *lines, serial_buf = serial_buf.split(b"\n")
            for line in lines:
                if line.strip():
                    say("  Uno: " + line.decode(errors="replace").strip())

        if kb_held and now - kb_last > (REPEAT_GAP_S if kb_repeating else FIRST_HOLD_S):
            kb_held = None

        want = pad_held[-1] if pad_held else kb_held
        if want != sent:
            write(want.encode() if want else b"s")
            sent, last_beat = want, now
            say(LABELS[want])
        elif sent and now - last_beat >= HEARTBEAT_S:
            write(sent.encode())
            last_beat = now


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("port", nargs="?", help="Uno serial port (default: auto-detect)")
    ap.add_argument("--device", default=DEVICE, help="gamepad joystick device")
    args = ap.parse_args()
    args.port = args.port or find_uno()
    if not sys.stdin.isatty():
        sys.exit("run this in a terminal")
    try:
        ser = open_serial(args.port)
    except OSError as e:
        sys.exit(f"cannot open {args.port}: {e}")
    try:
        js = os.open(args.device, os.O_RDONLY | os.O_NONBLOCK)
        print(f"gamepad: {args.device}")
    except OSError as e:
        js = None
        print(f"no gamepad ({args.device}: {e.strerror}); keyboard only")
    print(f"opened {os.path.realpath(args.port)}, waiting for the Uno to restart...")
    time.sleep(2)                                         # opening the port resets the Uno
    old = termios.tcgetattr(sys.stdin)
    tty.setraw(sys.stdin)
    try:
        run(ser, js)
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        try:
            os.write(ser, b"s")
        except OSError:
            pass
        os.close(ser)
        if js is not None:
            try:
                os.close(js)
            except OSError:
                pass


if __name__ == "__main__":
    main()
