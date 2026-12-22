#!/usr/bin/env python3
"""BarTone bar path viewer.

Reads the reps the M5StickC Plus sends over USB, draws each rep's bar path
(side view) and the mean concentric velocity of every rep in the set, and saves
everything it receives to a log file so it can be replayed later.

Setup (once):
    pip3 install pyserial matplotlib

Live (close the Arduino Serial Monitor first, only one program can use the port):
    python3 bar_path_plot.py                 # finds the stick's port automatically
    python3 bar_path_plot.py /dev/cu.usbserial-XXXX

Replay a saved log:
    python3 bar_path_plot.py --replay bartone_log_20261105_183000.csv

Add --flip if the J-curve comes out mirrored (or change HEAD_SIGN in the sketch).
"""

import argparse
import glob
import sys
import time

import matplotlib.pyplot as plt

REP_FIELDS = ["set", "rep", "rom_cm", "mcv", "pcv", "ecc_s", "conc_s",
              "pause_s", "h_bottom_cm", "h_range_cm", "vel_loss_pct"]


class Session:
    def __init__(self, flip):
        self.flip = -1 if flip else 1
        self.reps = {}       # (set, rep) -> stats dict
        self.paths = {}      # (set, rep) -> list of (t, h, z)
        self.current_set = None

    def feed(self, line):
        """Handle one line from the stick. Returns True when a rep has finished."""
        parts = line.strip().split(",")
        kind = parts[0]
        try:
            if kind == "SET":
                self.current_set = int(parts[1])
                print(f"--- Set {parts[1]} (bar tilt {parts[2]} deg) ---")
            elif kind == "REP":
                stats = dict(zip(REP_FIELDS, map(float, parts[1:])))
                key = (int(stats["set"]), int(stats["rep"]))
                self.reps[key] = stats
                self.paths[key] = []
                self.current_set = key[0]
            elif kind == "PATH":
                key = (int(parts[1]), int(parts[2]))
                t, h, z = map(float, parts[3:6])
                self.paths.setdefault(key, []).append((t, h * self.flip, z))
            elif kind == "END":
                key = (int(parts[1]), int(parts[2]))
                r = self.reps.get(key)
                if r:
                    print(f"Set {key[0]} rep {key[1]}: ROM {r['rom_cm']:.0f} cm, "
                          f"mean up {r['mcv']:.2f} m/s, peak {r['pcv']:.2f} m/s, "
                          f"down {r['ecc_s']:.1f} s, up {r['conc_s']:.1f} s, "
                          f"pause {r['pause_s']:.1f} s, loss {r['vel_loss_pct']:.0f}%")
                return True
        except (ValueError, IndexError):
            pass  # half a line (e.g. plugged in mid-message): ignore it
        return False

    def draw(self, fig, ax_path, ax_vel):
        ax_path.clear()
        ax_vel.clear()
        keys = sorted(k for k in self.reps if k[0] == self.current_set)
        cmap = plt.get_cmap("viridis")
        for i, key in enumerate(keys):
            pts = self.paths.get(key, [])
            if not pts:
                continue
            h = [p[1] for p in pts]
            z = [p[2] for p in pts]
            colour = cmap(i / max(len(keys) - 1, 1))
            ax_path.plot(h, z, color=colour, lw=2 if key == keys[-1] else 1,
                         alpha=1 if key == keys[-1] else 0.5, label=f"rep {key[1]}")
        ax_path.plot(0, 0, "ko", ms=4)
        ax_path.set_aspect("equal", adjustable="datalim")
        ax_path.set_xlabel("horizontal (cm)   feet ←  → head")
        ax_path.set_ylabel("height from lockout (cm)")
        ax_path.set_title(f"Bar path - set {self.current_set}")
        ax_path.grid(alpha=0.3)
        if keys:
            ax_path.legend(fontsize=8, loc="lower right")

        mcv = [self.reps[k]["mcv"] for k in keys]
        ax_vel.bar([k[1] for k in keys], mcv, color="tab:green")
        for k, v in zip(keys, mcv):
            ax_vel.text(k[1], v, f"{v:.2f}\n-{self.reps[k]['vel_loss_pct']:.0f}%",
                        ha="center", va="bottom", fontsize=8)
        ax_vel.set_xlabel("rep")
        ax_vel.set_ylabel("mean concentric velocity (m/s)")
        ax_vel.set_title("Speed per rep (and loss vs fastest)")
        ax_vel.set_ylim(0, max(mcv + [0.5]) * 1.3)
        fig.tight_layout()


def find_port():
    ports = glob.glob("/dev/cu.usbserial-*") + glob.glob("/dev/cu.wchusbserial*")
    if not ports:
        sys.exit("Couldn't find the stick. Plug it in, or give the port, e.g. /dev/cu.usbserial-XXXX")
    return ports[0]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", nargs="?", help="serial port (found automatically if left out)")
    ap.add_argument("--replay", help="plot a saved log file instead of reading the stick")
    ap.add_argument("--flip", action="store_true", help="mirror the horizontal direction")
    ap.add_argument("--baud", type=int, default=115200)
    args = ap.parse_args()

    session = Session(args.flip)
    fig, (ax_path, ax_vel) = plt.subplots(1, 2, figsize=(11, 5), gridspec_kw={"width_ratios": [1.2, 1]})

    if args.replay:
        with open(args.replay) as f:
            for line in f:
                session.feed(line)
        session.draw(fig, ax_path, ax_vel)
        plt.show()
        return

    import serial  # only needed for live mode
    port = args.port or find_port()
    log_name = time.strftime("bartone_log_%Y%m%d_%H%M%S.csv")
    print(f"Reading {port}, saving to {log_name}. Close the window or Ctrl+C to stop.")
    plt.ion()
    session.draw(fig, ax_path, ax_vel)
    plt.show()

    def connect():
        ser = serial.Serial()
        ser.port = port
        ser.baudrate = args.baud
        ser.timeout = 0.05
        # Keep the reset lines quiet, so connecting doesn't restart the stick
        # (which would make it recalibrate and start a new set)
        ser.dtr = False
        ser.rts = False
        ser.open()
        return ser

    ser = None
    with open(log_name, "w") as log:
        while plt.fignum_exists(fig.number):
            if ser is None:
                try:
                    ser = connect()
                    print("Connected.")
                except (serial.SerialException, OSError):
                    plt.pause(1)  # not plugged in (yet): keep the window alive and try again
                    continue
            try:
                line = ser.readline().decode(errors="ignore")
            except (serial.SerialException, OSError):
                print("Lost the stick (USB unplugged or loose cable). Waiting for it to come back...")
                ser.close()
                ser = None
                continue
            if line:
                if line.split(",")[0] in ("SET", "REP", "PATH", "END"):
                    log.write(line)
                    log.flush()
                if session.feed(line):
                    session.draw(fig, ax_path, ax_vel)
            plt.pause(0.01)
    if ser:
        ser.close()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
