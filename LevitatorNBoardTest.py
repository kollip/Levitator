"""
LevitatorNBoardTest.py - minimal N-board hardware demo for Levitator.dll.

Self-contained (numpy + ctypes only; no acoustools / torch). Exercises exactly
what N-board support touches: connecting an arbitrary number of boards, packing
a per-board message for each, and streaming many frames with hardware timing.

It is intentionally geometry-free (planar, phase = 0): a real focal point needs
world-space transducer coordinates from your array calibration, which is out of
scope for a driver smoke test. The two checks here are:

  * allon  - drive every transducer (phase 0, amp 1). Confirms every one of the
             N boards is addressed and fires.
  * chirp  - swept amplitude-modulated (AM) tone. Confirms multi-frame streaming
             timing is clean across N boards (the audible "chirp").

The DLL reads board_<id>.pat for each board id from its working directory, so
Levitator.dll, AsierInho_V2.dll, pthreadVC2.dll and the board_<id>.pat files
must all sit next to each other (system ftd2xx.dll / FTDI driver also required).

Examples:
  python LevitatorNBoardTest.py --boards 71,76,73,72,74,77 --mode allon
  python LevitatorNBoardTest.py --boards 71,76,73,72,74,77 --mode chirp --f0 100 --f1 10000
"""
from __future__ import annotations

import argparse
import ctypes
import os
import sys
from ctypes import POINTER, c_bool, c_float, c_int, c_void_p
from pathlib import Path

import numpy as np


def identity_mat(num_boards: int) -> np.ndarray:
    """Identity board->world per board (driver demo uses precomputed phases)."""
    eye = np.eye(4, dtype=np.float32).reshape(-1)
    return np.tile(eye, num_boards)


def load_dll(dll_path: Path):
    lib = ctypes.CDLL(str(dll_path))
    lib.connect_to_levitator.restype = c_void_p
    lib.connect_to_levitator.argtypes = [POINTER(c_int), POINTER(c_float), c_int, c_bool]
    lib.send_message.argtypes = [c_void_p, POINTER(c_float), POINTER(c_float), c_float,
                                 c_int, c_int, c_bool, c_int]
    lib.send_message.restype = c_int
    lib.set_new_frame_rate.argtypes = [c_void_p, c_int]
    lib.turn_off.argtypes = [c_void_p]
    lib.disconnect.argtypes = [c_void_p]
    return lib


def fptr(arr: np.ndarray):
    return arr.astype(np.float32, copy=False).ctypes.data_as(POINTER(c_float))


def main() -> int:
    ap = argparse.ArgumentParser(description="Minimal N-board Levitator.dll hardware demo")
    ap.add_argument("--dll", default=str(Path(__file__).resolve().parent / "x64" / "Debug" / "Levitator.dll"))
    ap.add_argument("--boards", default="71,76,73,72,74,77", help="comma-separated board ids")
    ap.add_argument("--mode", choices=["allon", "chirp"], default="allon")
    ap.add_argument("--rate", type=int, default=10000, help="frame rate (Hz) for chirp")
    ap.add_argument("--duration", type=float, default=2.0, help="chirp duration (s)")
    ap.add_argument("--f0", type=float, default=100.0, help="chirp start freq (Hz)")
    ap.add_argument("--f1", type=float, default=10000.0, help="chirp end freq (Hz)")
    ap.add_argument("--print", action="store_true", help="verbose DLL prints")
    args = ap.parse_args()

    dll_path = Path(args.dll).resolve()
    if not dll_path.exists():
        sys.exit(f"Levitator.dll not found at {dll_path}")
    board_ids = [int(b) for b in args.boards.split(",") if b.strip()]
    n_boards = len(board_ids)
    n_trans = 256 * n_boards

    bin_dir = dll_path.parent  # DLL reads board_<id>.pat from its working dir
    missing = [b for b in board_ids if not (bin_dir / f"board_{b}.pat").exists()]
    if missing:
        sys.exit(f"Missing board_<id>.pat for ids {missing} in {bin_dir}")

    ids_arr = (c_int * n_boards)(*board_ids)
    mat = identity_mat(n_boards)

    cwd = Path.cwd()
    os.chdir(str(bin_dir))
    try:
        lib = load_dll(dll_path)
        print(f"Connecting {n_boards} boards {board_ids} ({n_trans} transducers)...")
        ctrl = c_void_p(lib.connect_to_levitator(ids_arr, fptr(mat), n_boards, args.print))
        if not ctrl:
            sys.exit("connect_to_levitator returned NULL")

        if args.mode == "allon":
            phases = np.zeros(n_trans, dtype=np.float32)
            amps = np.ones(n_trans, dtype=np.float32)
            lib.send_message(ctrl, fptr(phases), fptr(amps), 1.0, 1, 0, False, 1)
            input(f"ALL ON: every transducer on all {n_boards} boards. Press Enter to stop...")

        else:  # chirp: swept AM, planar (phase 0)
            lib.set_new_frame_rate(ctrl, args.rate)
            num_frames = int(args.rate * args.duration)
            t = np.linspace(0, args.duration, num_frames, endpoint=False)
            inst = 2 * np.pi * (args.f0 * t + 0.5 * (args.f1 - args.f0) * t * t / args.duration)
            mod = (0.5 * (1.0 + np.sin(inst))).astype(np.float32)       # AM envelope [0,1]
            phases = np.zeros((num_frames, n_trans), dtype=np.float32)
            amps = np.repeat(mod[:, None], n_trans, axis=1)             # (frames, n_trans)
            print(f"Chirp {args.f0:.0f}->{args.f1:.0f} Hz over {args.duration}s @ {args.rate} fps "
                  f"({num_frames} frames, {n_boards} boards)...")
            input("Press Enter to start chirp...")
            # single blocking call: DLL streams all frames as 32-frame USB packets (clean timing)
            lib.send_message(ctrl, fptr(phases.reshape(-1)), fptr(amps.reshape(-1)),
                             1.0, num_frames, 0, False, 1)
            print("Chirp done.")

        lib.turn_off(ctrl)
        lib.disconnect(ctrl)
    finally:
        os.chdir(str(cwd))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
