#!/usr/bin/env python3
"""Collect both arms' serial output at the same time, on disk and on the console.

    python3 ~/serialLogger/collectBothSerial.py
    python3 ~/serialLogger/collectBothSerial.py /dev/ttyUSB0 /dev/ttyUSB3 --seconds 300
    python3 ~/serialLogger/collectBothSerial.py --reset none      # watch a board that is already running

WHAT IT DOES, AND WHY IN THAT ORDER

It resets both boards before it reads anything, so the two logs begin together and the boot -- which role each
board took, whether it found a network in the air, how long the association took -- is in the same files.  A log
that starts after the boot cannot answer the question asked of every log so far: who made the network, and who
joined it.

Both ports are read on their own thread.  Everything is written line by line, flushed, to two files, one
interleaved file, and the console.  Line by line matters twice: a program that buffers writes nothing when it is
killed, and these runs are killed; and a console printing partial lines shows two boards interleaved mid-word,
which reads as garbage and is worse than nothing.

THE CONSOLE CARRIES THE SAME LINES AS THE FILES

    USB0 14:49:17.165  [link] sent 99/s (0 resends, 0 endPacket failures)
    USB1 14:49:17.168  [link] 84/s used (0 stale), gap 60 ms

One writer, one lock, whole lines.  Two threads writing on their own would cut one board's line with the other's,
which cannot be told apart from a board misbehaving.  --quiet for the files alone.

TIMESTAMPS

Every line carries the time it was READ BY THIS PROGRAM, in the host's clock, to the millisecond.  That is the
only clock the two boards share.  The bracketed number the sketch prints -- [ 21749] -- is the tick counter since
reset: it restarts on every reboot, so two boards' counters can never be lined up, and a board that has rebooted
has no way to say when.

THE RESET, AND WHAT IT COSTS

    --reset both    the default: hold EN low, release with DTR asserted, idle.  This is what resets these boards.
    --reset dtr     pulse DTR only
    --reset rts     pulse RTS only
    --reset none    do not reset -- for a board already running and already paired with its pad

Resetting is why a run starts with the boot, and it is also why the pads drop: Bluetooth pairing is not in flash
on these boards, so a reset means the controller has to be connected again.  If the pad does not come back that
is the reset talking, not the program, and --reset none is the way to watch a board that is already working.

WHY A RUN CAN BE EMPTY, AND WHAT NOW SAYS SO

The buffer is cleared once, BEFORE the pulse, to drop whatever the bridge had buffered from before.  It is NOT
cleared afterwards: the sketch starts printing within a few milliseconds of the reset and the whole boot is
inside the first few hundred of them, so clearing afterwards throws the boot away.  That was the first version's
fault, and it is why a run showed almost nothing.

After five seconds of silence the program says so, in the files and on the console, and names what silence could
mean -- because an empty file read later says "the arm never printed that", which is wrong about the only thing
that matters.  A board that opens and then says nothing is a different fault from a port that will not open, and
the two used to look the same.
"""

import argparse
import os
import sys
import threading
import time
from datetime import datetime

try:
    import serial
except ImportError:
    sys.stderr.write("pyserial is needed:  source ~/venvp312/bin/activate\n")
    raise

BAUD = 921600            # what the sketch opens Serial at; anything else gives bytes, not lines
SILENCE_WARN_S = 5.0     # after this long with nothing from a board, say so and say what it could mean
STALL_WARN_S = 30.0      # a board that spoke and then went quiet


class Sink:
    """One writer for every line, from every board, to two files, one combined file, and the console.

    A single lock and whole lines only.  Notes about the capture itself go to the combined file and to the
    console, and also to the file of the board they are about -- so a per-board file is never silently empty and
    the reason is written in it.
    """

    def __init__(self, f0, f1, fboth, echo):
        self.f0, self.f1, self.fboth, self.echo = f0, f1, fboth, echo
        self.lock = threading.Lock()

    def _stamp(self):
        return datetime.now().strftime("%H:%M:%S.%f")[:-3]

    def note(self, who, text):
        """A line about the capture -- opened, failed, silent -- for one board and for the pair.

        Same shape as line(): time everywhere, board name in the combined file.  A note and a board line must
        read the same way, or a reader cannot tell what the board said from what the capture said about it.
        """
        stamp = self._stamp()
        own = self.f0 if who == "USB0" else (self.f1 if who == "USB1" else None)
        with self.lock:
            self.fboth.write(("%s %s  %s\n" % (stamp, who, text)).encode("utf-8", "replace"))
            self.fboth.flush()
            if own is not None:
                own.write(("%s %s\n" % (stamp, text)).encode("utf-8", "replace"))
                own.flush()
            if self.echo:
                print("%s %s  %s" % (stamp, who, text), flush=True)

    def line(self, who, text):
        """A line from a board.

        Every file gets the time.  The combined file gets the board as well, because lining two arms up is the
        only reason to have them in one file: the capture of 15:59:36 had a hole of 23955 ms in one arm and the
        answer in the other, and nothing in that file could say when either happened.  The per-board file gets
        the time and nothing else, so a stall in one boot has a time and a line can still be pasted out of it
        whole.  Both are flushed, so a board that dies takes its own file with it rather than losing the tail.
        """
        stamp = self._stamp()
        own = (self.f0 if who == "USB0" else self.f1)
        with self.lock:
            own.write(("%s %s\n" % (stamp, text)).encode("utf-8", "replace"))
            own.flush()
            self.fboth.write(("%s %s  %s\n" % (stamp, who, text)).encode("utf-8", "replace"))
            self.fboth.flush()
            if self.echo:
                print("%s %s  %s" % (stamp, who, text), flush=True)


def reset_pulse(ser, how):
    """Put the board through a reset, or leave it alone.

    The sequences differ because the reset circuit is a pair of diodes and capacitors between the two
    handshaking lines and EN, and boards are built with different pieces missing.  Rather than guess which one
    this board answers to, they are all here and the one used is printed: a log that claims a reset it did not
    perform is worse than a log that says there was none.
    """
    if how == "none":
        return "not reset -- the boot is not in this file, and the pad stays paired"
    if how == "dtr":
        ser.dtr = True
        time.sleep(0.2)
        ser.dtr = False
    elif how == "rts":
        ser.rts = True
        time.sleep(0.2)
        ser.rts = False
    else:                                  # both: the sequence that demonstrably resets these boards
        ser.dtr = False
        ser.rts = True                     # hold EN low
        time.sleep(0.2)
        ser.dtr = True                     # let go with DTR asserted -- this is what starts the sketch
        time.sleep(0.05)
        ser.dtr = False
        ser.rts = False                    # idle
    return "reset with --reset %s -- the boot is in this file" % how


def open_port(path, baud, how):
    """Open the port without asserting reset at open, then pulse it.

    Opening with RTS asserted holds most boards in reset for as long as the port stays open, which is a way to
    capture nothing at all.  So the port is opened idle and the reset is a separate, deliberate step.
    """
    def make(touch_lines):
        ser = serial.Serial()
        ser.port = path
        ser.baudrate = baud
        ser.timeout = 0.2          # read() returns rather than blocking forever, so the thread can check its stop
        if touch_lines:
            ser.dtr = False
            ser.rts = False
        else:
            ser.dtr = None         # None leaves the line alone: some bridges reject the ioctl, and a port that
            ser.rts = None         # cannot be pulsed is still worth capturing.
        ser.open()
        return ser

    touched = True
    try:
        ser = make(True)
    except Exception as exc:
        sys.stderr.write("%s: the port refused the handshaking lines (%s) -- capturing without them\n" % (path, exc))
        ser = make(False)
        touched = False

    # Cleared BEFORE the pulse, to drop whatever the bridge had from before.  It is NOT cleared after: the
    # sketch starts printing within a few milliseconds of the reset and the boot is inside the first few hundred
    # of them, so clearing afterwards throws the boot away.  That is what the first version did.
    ser.reset_input_buffer()
    if not touched:
        return ser, "not reset -- the handshaking lines were refused"
    try:
        how_done = reset_pulse(ser, how)
    except Exception as exc:
        how_done = "reset FAILED (%s) -- the boot may not be here" % exc
    return ser, how_done


def reader(who, path, baud, how, sink, stop_at, state):
    state[who] = {"lines": 0, "bytes": 0, "opened": None, "error": None, "last": None}
    try:
        ser, how_done = open_port(path, baud, how)
    except Exception as exc:
        state[who]["error"] = str(exc)
        sink.note(who, "-- COULD NOT OPEN %s: %s" % (path, exc))
        return

    state[who]["opened"] = time.time()
    state[who]["last"] = time.time()
    sink.note(who, "-- opened %s at %d baud, %s" % (path, baud, how_done))

    buf = bytearray()
    warned_silent = warned_stall = False
    while time.time() < stop_at:
        try:
            chunk = ser.read(4096)
        except Exception as exc:
            state[who]["error"] = str(exc)
            sink.note(who, "-- READ FAILED: %s" % exc)
            break

        if chunk:
            state[who]["bytes"] += len(chunk)
            state[who]["last"] = time.time()
            warned_stall = False
            buf += chunk
            # Split on newlines and keep the remainder: a line straddling two reads must not be stamped twice,
            # and a board rebooting emits partial lines that are not lines at all.
            while True:
                nl = buf.find(b"\n")
                if nl < 0:
                    break
                line = bytes(buf[:nl]).rstrip(b"\r")
                del buf[:nl + 1]
                if not line:
                    continue
                state[who]["lines"] += 1
                sink.line(who, line.decode("utf-8", "replace"))
        elif not warned_silent and time.time() - state[who]["opened"] > SILENCE_WARN_S and state[who]["bytes"] == 0:
            warned_silent = True
            sink.note(who, "-- NOTHING AT ALL from %s in %g s.  The port opened, so this is the board or the "
                           "wiring: it may be held in reset by this port, it may not be the board, or the baud "
                           "may be wrong.  Try --reset none, then the other port, then --baud 115200."
                           % (path, SILENCE_WARN_S))
        elif not warned_stall and time.time() - state[who]["last"] > STALL_WARN_S and state[who]["bytes"]:
            warned_stall = True
            sink.note(who, "-- %d lines so far, then nothing for %g s.  A board that stops printing is worth "
                           "looking at: a reboot with nothing on the wire is a crash."
                           % (state[who]["lines"], STALL_WARN_S))

    try:
        ser.close()
    except Exception:
        pass


def list_ports():
    return ", ".join("/dev/" + n for n in sorted(os.listdir("/dev"))
                     if n.startswith("ttyUSB") or n.startswith("ttyACM")) or "none"


def main():
    ap = argparse.ArgumentParser(description="capture two ESP32 arms at once, on disk and on the console")
    ap.add_argument("port0", nargs="?", default="/dev/ttyUSB0")
    ap.add_argument("port1", nargs="?", default="/dev/ttyUSB1")
    ap.add_argument("--baud", type=int, default=BAUD)
    ap.add_argument("--seconds", type=float, default=0.0,
                    help="how long to capture; 0 (the default) runs until Ctrl-C")
    ap.add_argument("--outdir", default=".")
    ap.add_argument("--reset", choices=("both", "dtr", "rts", "none"), default="both",
                    help="how to reset the boards before reading (default both)")
    ap.add_argument("--quiet", action="store_true", help="files only, nothing on the console")
    ap.add_argument("--list", action="store_true", help="show the serial ports and leave")
    args = ap.parse_args()

    if args.list:
        print("ports present: %s" % list_ports())
        return 0

    for path in (args.port0, args.port1):
        if not os.path.exists(path):
            sys.stderr.write("no such port: %s\nports present: %s\n" % (path, list_ports()))
            return 2
    if args.port0 == args.port1:
        sys.stderr.write("both ports are the same: %s\n" % args.port0)
        return 2

    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    os.makedirs(args.outdir, exist_ok=True)
    path0 = os.path.join(args.outdir, "log-USB0-%s.txt" % stamp)
    path1 = os.path.join(args.outdir, "log-USB1-%s.txt" % stamp)
    both = os.path.join(args.outdir, "log-both-%s.txt" % stamp)

    f0 = open(path0, "wb")
    f1 = open(path1, "wb")
    fb = open(both, "wb")
    sink = Sink(f0, f1, fb, not args.quiet)

    fb.write(("=== both arms, %s ===\nUSB0 = %s\nUSB1 = %s\nbaud %d, reset %s\n"
              "Every line is stamped with this program's clock; that is the only clock the two boards share.\n"
              % (stamp, args.port0, args.port1, args.baud, args.reset)).encode())
    fb.flush()

    print("capturing %s and %s at %d baud, reset %s, for %s"
          % (args.port0, args.port1, args.baud, args.reset,
             "%g s" % args.seconds if args.seconds else "until Ctrl-C"))
    print("writing %s and %s, plus the interleaved %s" % (path0, path1, both))

    stop_at = time.time() + args.seconds if args.seconds > 0 else time.time() + 3650 * 24 * 365
    state = {}
    threads = [threading.Thread(target=reader, args=(w, p, args.baud, args.reset, sink, stop_at, state),
                                daemon=True) for w, p in (("USB0", args.port0), ("USB1", args.port1))]
    for t in threads:
        t.start()

    try:
        while any(t.is_alive() for t in threads):
            if time.time() >= stop_at:
                break
            time.sleep(0.2)
    except KeyboardInterrupt:
        print("\nstopping -- what each board said is already on disk", flush=True)
        stop_at = time.time()

    for t in threads:
        t.join(timeout=3)

    for who in ("USB0", "USB1"):
        s = state.get(who, {})
        print("%s: %d lines, %d bytes%s" % (who, s.get("lines", 0), s.get("bytes", 0),
                                            "  -- " + s["error"] if s.get("error") else ""))
    f0.close(); f1.close(); fb.close()
    print("%s" % both)
    return 0


if __name__ == "__main__":
    sys.exit(main())
