#!/usr/bin/env python3
"""Generate a Marble `vibr:` RTP command for a voltage waveform.

Usage:
    python gen_vibr.py --freq 300 --vpp 4.2 --wave sine
    python gen_vibr.py --freq 180 --vpp 8.4 --wave square --duty 0.3 --ms 40

Prints one `vibr:<hex>` line (signed 8-bit samples at 12 kHz) to stdout.
Feed it to the USB Serial/JTAG console. Voltages use a theoretical
full-scale mapping (--full-scale-vpp, default 8.4 Vpp for 4.2 V bypass);
they are estimates, not measurements.
"""

import argparse
import math
import sys

SAMPLE_RATE = 12000
MAX_SAMPLES = 4096
DEFAULT_FULL_SCALE_VPP = 8.4
WAVES = ("sine", "square", "triangle", "sawtooth")


def waveform_value(wave, phase, duty):
    """Return one cycle value in [-1, 1]; phase is in [0, 1)."""
    if wave == "sine":
        return math.sin(2.0 * math.pi * phase)
    if wave == "square":
        return 1.0 if phase < duty else -1.0
    if wave == "triangle":
        return 4.0 * abs(phase - 0.5) - 1.0
    # sawtooth
    return 2.0 * phase - 1.0


def build_command(args):
    if not 0.0 < args.freq <= SAMPLE_RATE / 2:
        raise ValueError(f"freq must be in (0, {SAMPLE_RATE // 2:g}] Hz")
    if args.full_scale_vpp <= 0:
        raise ValueError("full-scale-vpp must be positive")
    if not 0.0 < args.vpp <= args.full_scale_vpp:
        raise ValueError(f"vpp must be in (0, {args.full_scale_vpp:g}] V")
    if args.wave == "square" and not 0.0 < args.duty < 1.0:
        raise ValueError("duty must be in (0, 1) for a square wave")
    if args.ms <= 0:
        raise ValueError("ms must be positive")

    samples = round(args.ms * SAMPLE_RATE / 1000.0)
    if not 1 <= samples <= MAX_SAMPLES:
        raise ValueError(f"duration yields {samples} samples; allowed 1..{MAX_SAMPLES}")

    peak_code = args.vpp / args.full_scale_vpp * 127.0
    if peak_code > 127.0:
        raise ValueError("vpp exceeds the full-scale mapping")

    hex_parts = []
    for index in range(samples):
        phase = (args.freq * index / SAMPLE_RATE) % 1.0
        code = int(round(waveform_value(args.wave, phase, args.duty) * peak_code))
        code = max(-127, min(127, code))
        hex_parts.append(f"{code & 0xFF:02X}")
    return "vibr:" + "".join(hex_parts), samples


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Generate a vibr: command for the Marble RTP haptic driver.")
    parser.add_argument("--freq", type=float, required=True, help="waveform frequency in Hz")
    parser.add_argument("--vpp", type=float, required=True, help="target peak-to-peak voltage")
    parser.add_argument("--wave", choices=WAVES, default="sine", help="waveform shape")
    parser.add_argument("--duty", type=float, default=0.5,
                        help="high-level fraction, square wave only (default 0.5)")
    parser.add_argument("--ms", type=float, default=20.0, help="playback duration in ms")
    parser.add_argument("--full-scale-vpp", type=float, default=DEFAULT_FULL_SCALE_VPP,
                        help="Vpp mapped to +/-127 (theoretical, default 8.4)")
    args = parser.parse_args(argv)

    try:
        command, samples = build_command(args)
    except ValueError as error:
        sys.stderr.write(f"error: {error}\n")
        return 2

    print(command)
    sys.stderr.write(
        f"{samples} samples ({args.ms:g} ms) at {SAMPLE_RATE} Hz, "
        f"{args.wave}, {args.freq:g} Hz, {args.vpp:g} Vpp (theoretical)\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
