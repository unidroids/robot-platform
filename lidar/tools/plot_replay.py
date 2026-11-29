"""Plot diagnostic charts from lidar_replay output directories."""
from __future__ import annotations

import argparse
import csv
import glob
import json
from pathlib import Path
import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


def load_csv(path: Path) -> dict[str, np.ndarray]:
    with path.open("r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        cols: dict[str, list[float]] = {k: [] for k in (reader.fieldnames or [])}
        for row in reader:
            for k, v in row.items():
                cols[k].append(float(v))
    return {k: np.array(v) for k, v in cols.items()}


def plot_run(run_dir: Path, compare_no_odm_dir: Path | None = None) -> None:
    data = load_csv(run_dir / "trajectory.csv")
    summary = json.loads((run_dir / "summary.json").read_text(encoding="utf-8"))

    # 1. Trajectory vs RTK vs ODM DR (when RTK available)
    fig, axes = plt.subplots(1, 2, figsize=(13, 5.5))
    ax = axes[0]
    has_rtk = np.any(data["pos_err_m"] >= 0.0)
    if has_rtk:
        # Align ODO into ENU by subtracting fine yaw using logged gt alignment
        ax.plot(data["gt_x"], data["gt_y"], "k-", lw=2.0, label="RTK GNSS (GT)")
        # Reconstruct approximate aligned odo from gt+err not directly stored, plot local frame if rotated:
        # Compute best 2D rigid Yaw alignment over first half for visual overlay
        mask = data["pos_err_m"] >= 0.0
        ox, oy = data["odo_x"][mask], data["odo_y"][mask]
        gx, gy = data["gt_x"][mask], data["gt_y"][mask]
        # Kabsch 2D
        H = np.vstack([ox, oy]) @ np.vstack([gx, gy]).T
        U, _, Vt = np.linalg.svd(H)
        R = Vt.T @ U.T
        if np.linalg.det(R) < 0:
            Vt[-1, :] *= -1
            R = Vt.T @ U.T
        odo_aligned = (R @ np.vstack([data["odo_x"], data["odo_y"]])).T
        odm_aligned = (R @ np.vstack([data["odm_x"], data["odm_y"]])).T
        ax.plot(odo_aligned[:, 0], odo_aligned[:, 1], "b-", lw=1.6, label="LIDAR-ODO (with ODM)")
        ax.plot(odm_aligned[:, 0], odm_aligned[:, 1], "r--", lw=1.2, alpha=0.8, label="ODM + L2 IMU DR")
    else:
        ax.plot(data["odo_x"], data["odo_y"], "b-", lw=1.6, label="LIDAR-ODO")
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(True, alpha=0.3)
    ax.set_xlabel("X / East [m]")
    ax.set_ylabel("Y / North [m]")
    ax.set_title(f"Trajektorie ({run_dir.name}, L={summary['path_len_m']:.1f} m)")
    ax.legend()

    ax2 = axes[1]
    if has_rtk:
        m = data["pos_err_m"] >= 0.0
        ax2.plot(data["path_len_m"][m], data["pos_err_m"][m], "b-", label="LIDAR-ODO (with ODM)")
        ax2.plot(data["path_len_m"][m], data["odm_pos_err_m"][m], "r--", alpha=0.8, label="ODM + IMU DR")
        if compare_no_odm_dir and (compare_no_odm_dir / "trajectory.csv").exists():
            d2 = load_csv(compare_no_odm_dir / "trajectory.csv")
            m2 = d2["pos_err_m"] >= 0.0
            ax2.plot(d2["path_len_m"][m2], d2["pos_err_m"][m2], "g-.", label="LIDAR-ODO (--no-odm)")
        ax2.axhline(0.20, color="gray", ls=":", label="Cíl 20 cm")
        ax2.set_xlabel("Ujetá dráha [m]")
        ax2.set_ylabel("Chyba polohy vůči RTK [m]")
        ax2.set_title("Vývoj chyby polohy podél trasy")
        ax2.legend()
    else:
        ax2.plot(data["rel_s"], data["min_corridor_cor_m"], "b-", label="Přední koridor od CoR [m]")
        ax2.set_xlabel("Čas [s]")
        ax2.set_ylabel("Vzdálenost překážky [m]")
        ax2.set_title("Bezpečnostní koridor & statický test")
        ax2.legend()
    ax2.grid(True, alpha=0.3)
    fig.tight_layout()
    fig.savefig(run_dir / "trajectory_and_drift.png", dpi=140)
    plt.close(fig)

    # 2. Sample SurfacePatch snapshots if dumped
    patch_files = sorted(glob.glob(str(run_dir / "patch_*.csv")))[:4]
    if patch_files:
        fig, paxes = plt.subplots(1, len(patch_files), figsize=(4.2 * len(patch_files), 4.2))
        if len(patch_files) == 1:
            paxes = [paxes]
        for pax, pf in zip(paxes, patch_files):
            pd = load_csv(Path(pf))
            sc = pax.scatter(pd["x"], pd["y"], c=pd["cls"], s=6, cmap="RdYlGn_r", vmin=1, vmax=6)
            pax.set_xlim(-6, 6)
            pax.set_ylim(-6, 6)
            pax.set_aspect("equal")
            pax.set_title(Path(pf).stem)
            pax.grid(True, alpha=0.25)
        fig.colorbar(sc, ax=paxes[-1], label="CellClass (1=smooth..6=obs)")
        fig.tight_layout()
        fig.savefig(run_dir / "surface_patches.png", dpi=130)
        plt.close(fig)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--compare-no-odm", default="")
    args = ap.parse_args()
    plot_run(Path(args.run_dir), Path(args.compare_no_odm) if args.compare_no_odm else None)
    print(f"Saved plots in {args.run_dir}")


if __name__ == "__main__":
    main()
