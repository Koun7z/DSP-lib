#!/usr/bin/env python3

import argparse
import os
import shutil
from pathlib import Path
import pandas as pd
import scipy as sp
from scipy.spatial.transform import Rotation
import numpy as np
from matplotlib import pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages


def get_reference_from_output(fname):
    """
    Read reference input path from the first comment line:
    # input_file=/path/to/reference.csv
    """
    with open(fname, "r") as f:
        first_line = f.readline().strip()

    if first_line.startswith("#"):
        return first_line.split(" ", 1)[1]

    return None


g_world = np.array([0, 0, 1])


def gravity_from_quat(q_wxyz):
    q_xyzw = q_wxyz[:, [1, 2, 3, 0]]  # scipy wants x,y,z,w
    R = Rotation.from_quat(q_xyzw)
    return R.inv().apply(g_world)


# ===============================
# Source configuration
# ===============================

DATA_SOURCES = {
    "RepoIMU": {
        "sep": ";",
        "skiprows": 2,
    },
    "Robo": {
        "sep": ";",
        "skiprows": 2,
    },
    "synth": {
        "sep": ";",
        "skiprows": 2,
    },
}

# Central registry of supported filters
AVAILABLE_FILTERS = [
    "AQUA",
    "ekf",
    "madgwick",
    "mahony",
]

IMAGE_TMP_DIR = Path("./tmp/img").resolve()

# ===============================
# Main
# ===============================


def main():
    parser = argparse.ArgumentParser(description="Plot AHRS output vs reference data")

    parser.add_argument(
        "--source",
        choices=DATA_SOURCES.keys(),
        required=True,
        help="Data source (e.g. synth, RepoIMU)",
    )

    parser.add_argument(
        "--filter",
        nargs="+",
        required=False,
        default="all",
        help='Filter name(s) or "all" (e.g. ekf madgwick | all)',
    )

    args = parser.parse_args()

    # Resolve filter list
    if "all" in args.filter:
        filters = AVAILABLE_FILTERS
    else:
        filters = args.filter

    source_cfg = DATA_SOURCES[args.source]

    LW_MAIN = 1.6
    LW_REF = 1.2

    PALETTE = {
        "main": ["#1f77b4", "#d62728", "#2ca02c", "#9467bd"],
        "ref": ["#7ab8e8", "#f4908f", "#8dd58d", "#c9aee3"],
    }

    ref_columns = [
        "Time_s",
        "q_W",
        "q_X",
        "q_Y",
        "q_Z",
        "Acc_X",
        "Acc_Y",
        "Acc_Z",
        "Gyro_X",
        "Gyro_Y",
        "Gyro_Z",
        "Mag_X",
        "Mag_Y",
        "Mag_Z",
    ]

    ahrs_columns = ["W", "X", "Y", "Z"]
    IMAGE_TMP_DIR.mkdir(parents=True, exist_ok=True)
    pdf = PdfPages(IMAGE_TMP_DIR / Path(f"ahrs_comparison_{args.source}.pdf"))

    for filt in filters:
        fname = f"data/ahrs_{filt}_{args.source}_output.csv"
        title = f"{filt.upper()} filter ({args.source})"

        # -------------------------------
        # Read reference input
        # -------------------------------
        ref_path = get_reference_from_output(fname)
        if ref_path is None:
            print(f"Skipping {filt}: no reference file in {fname}")
            continue

        print(f"\nFilter     : {filt}")
        print(f"AHRS file  : {fname}")
        print(f"Reference  : {ref_path}")

        df_ref = pd.read_csv(
            ref_path,
            sep=source_cfg["sep"],
            skiprows=source_cfg["skiprows"],
            names=ref_columns,
        )

        df_ahrs = pd.read_csv(
            fname,
            sep=",",
            comment="#",
            names=ahrs_columns,
        )

        g_ref = gravity_from_quat(df_ref[["q_W", "q_X", "q_Y", "q_Z"]].to_numpy())
        g_ahrs = gravity_from_quat(df_ahrs[["W", "X", "Y", "Z"]].to_numpy())

        pitch_ref = np.arctan2(-g_ref[:, 0], np.sqrt(g_ref[:, 1]**2 + g_ref[:, 2]**2))
        roll_ref = np.arctan2(g_ref[:, 1], g_ref[:, 2])

        pitch_ahrs = np.arctan2(-g_ahrs[:, 0], np.sqrt(g_ahrs[:, 1]**2 + g_ahrs[:, 2]**2))
        roll_ahrs = np.arctan2(g_ahrs[:, 1], g_ahrs[:, 2])

        g_ref_unit = g_ref / np.linalg.norm(g_ref, axis=1, keepdims=True)
        g_ahrs_unit = g_ahrs / np.linalg.norm(g_ahrs, axis=1, keepdims=True)

        dot = np.sum(g_ref_unit * g_ahrs_unit, axis=1)
        err_angle = np.rad2deg(np.arccos(np.clip(dot, -1.0, 1.0)))

        err_avg = np.mean(err_angle)
        err_max = np.max(err_angle)
        err_std = np.std(err_angle)
        err_rms = np.sqrt(np.mean(err_angle**2))

        err_text_str = (f"Mean: {err_avg:.4f} deg\n"
                        f"Max: {err_max:.4f} deg\n"
                        f"Std: {err_std:.4f} deg\n"
                        f"RMS: {err_rms:.4f} deg")

        # -------------------------------
        # Plot
        # -------------------------------
        fig, ax = plt.subplots(3, 1, figsize=(10, 8), sharex=True)

        ax[0].set_prop_cycle(color=PALETTE["main"])
        ax[0].plot(
            df_ref["Time_s"],
            df_ahrs[["W", "X", "Y", "Z"]],
            linewidth=LW_MAIN,
        )
        ax[0].set_prop_cycle(color=PALETTE["ref"])
        ax[0].plot(
            df_ref["Time_s"],
            df_ref[["q_W", "q_X", "q_Y", "q_Z"]],
            "--",
            linewidth=LW_REF,
        )
        ax[0].set_ylabel("Quaternion Components")
        ax[0].set_title(title)
        ax[0].legend(["W", "X", "Y", "Z"])
        ax[0].grid(True)

        ax[1].plot(df_ref["Time_s"], err_angle)
        ax[1].set_xlabel("Time (s)")
        ax[1].set_ylabel("Angle (deg)")
        ax[1].set_title(f"Estimation Error")
        props = dict(boxstyle='round', facecolor='lightgray', alpha=0.5)
        ax[1].text(0.85, 0.95, err_text_str, transform=ax[1].transAxes, verticalalignment="top", bbox=props)
        ax[1].grid(True)

        ax[2].plot(df_ref["Time_s"], np.rad2deg(pitch_ahrs), label="Pitch (ahrs)", color=PALETTE["main"][0])
        ax[2].plot(df_ref["Time_s"], np.rad2deg(roll_ahrs), label="Roll (ahrs)", color=PALETTE["main"][1])
        ax[2].plot(df_ref["Time_s"],
                   np.rad2deg(pitch_ref),
                   label="Pitch (ref)",
                   color=PALETTE["ref"][0],
                   linestyle="--")
        ax[2].plot(df_ref["Time_s"], np.rad2deg(roll_ref), label="Roll (ref)", color=PALETTE["ref"][1], linestyle="--")
        ax[2].set_xlabel("Time (s)")
        ax[2].set_ylabel("Angle (deg)")
        ax[2].set_title(f"Pitch and Roll Comparison ({filt.upper()})")
        ax[2].legend()
        ax[2].grid(True)

        plt.tight_layout()
        if (pdf):
            pdf.savefig(fig, bbox_inches="tight")

    pdf.close()

    plt.show()


if __name__ == "__main__":
    main()
