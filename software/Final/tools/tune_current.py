"""Calculate stopped-state A1 tuning values from measured per-phase R and L."""
import argparse
import math


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--r-ohm", required=True, type=float, help="per-phase ohms. 2808: use 4.5, not the 9 ohm line-to-line reading")
    parser.add_argument("--l-mh", required=True, type=float, help="per-phase inductance, mH")
    parser.add_argument("--hz", default=400, type=float, help="nominal bandwidth, 400..800 Hz")
    args = parser.parse_args()
    if not 400 <= args.hz <= 800 or not all(
        math.isfinite(x) and x > 0 for x in (args.r_ohm, args.l_mh)
    ):
        parser.error("supply positive, finite phase R/L and 400..800 Hz")
    wc = 2 * math.pi * args.hz
    kp, ki = wc * args.l_mh * 0.001, wc * args.r_ohm
    if not 0 < kp <= 10 or not 0 < ki <= 24000:
        parser.error(f"Kp={kp:.7g}, Ki={ki:.7g} exceed the A1 ranges; no clipping")
    print(f"20 kHz FP32, R_phase={args.r_ohm:g} ohm, L_phase={args.l_mh:g} mH, Ki*dt={ki/20000:.7g}")
    print(f"A1 #1 Kp={kp:.7g} V/A, #2 Ki={ki:.7g} V/(A s)")
    print(f"-DMOTOR_PHASE_R_OHM={args.r_ohm:.8e}f -DMOTOR_PHASE_L_H={args.l_mh*.001:.8e}f "
          f"-DMOTOR_CURRENT_BANDWIDTH_HZ={args.hz:.8e}f")
    print("For evaluation only. No connection or parameter write.")


if __name__ == "__main__":
    main()
