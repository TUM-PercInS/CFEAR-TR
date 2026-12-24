"""Evaluate CFEAR-TR localization results with pyboreas and compare them with the paper.

Same evaluation as the README command (pyboreas/eval/localization.py, radar to radar, SE(2)), followed by a check of the
RMSE of every sequence against fixed limits.
"""
import argparse
import os
import sys

from pyboreas.eval.localization import eval_local

# Limits per sequence. Reference values of the paper: training mean (Table III, "full") 0.053 m, 0.080 m, 0.085 deg;
# range over the ten test sequences (Table V) 0.043-0.070 m, 0.050-0.182 m, 0.072-0.119 deg.
# (name, unit, column of the pyboreas error vector, limit, training mean of the paper)
METRICS = (
    ("lateral", "m", 0, 0.070, 0.053),
    ("longitudinal", "m", 1, 0.120, 0.080),
    ("heading", "deg", 5, 0.119, 0.085),
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pred", required=True)
    parser.add_argument("--gt", required=True)
    parser.add_argument("--ref_seq", default="boreas-2020-11-26-13-58")
    parser.add_argument("--plot", required=True)
    args = parser.parse_args()
    os.makedirs(args.plot, exist_ok=True)

    errors, sequences = eval_local(args.pred, args.gt, args.ref_seq, "radar", "radar", 2, args.plot)

    passed = len(sequences) > 0
    for sequence, rmse in zip(sequences, errors):
        print(f"[demo] {sequence} in the map of {args.ref_seq}, RMSE:")
        for name, unit, column, limit, paper in METRICS:
            good = rmse[column] <= limit
            passed = passed and good
            print(f"[demo]   {name:<12} {rmse[column]:.4f} {unit:<3} (limit {limit:.3f}, paper's training mean {paper:.3f})"
                  f" {'ok' if good else 'TOO HIGH'}")
    print(f"[demo] RESULT: {'PASS' if passed else 'FAIL'}")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
