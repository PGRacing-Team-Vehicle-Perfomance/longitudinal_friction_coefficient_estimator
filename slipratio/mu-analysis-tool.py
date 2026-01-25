#!/usr/bin/env python3
import numpy as np
import pandas as pd
from pathlib import Path
import matplotlib.pyplot as plt
from scipy.optimize import least_squares

INPUT_FILE = "out_3d_mu_plot_data.csv"
OUTDIR = Path("out_global_mu_fit")
OUTDIR.mkdir(exist_ok=True)

# Slip binning
SLIP_BIN = 0.005
MIN_BIN_COUNT = 10

# Envelope within slip bin
TOP_FRAC = 0.15     # mean of top 15% mu in each slip bin

# Outlier filter (global)
MAD_K = 6.0

# Use mu from Fx/Fz (recommended)
FORCE_MU = True

# Slip handling
DROP_NEGATIVE_SLIP = True
USE_ABS_SLIP = False

# Fit model choice
MODEL = "burckhardt"   # "burckhardt" or "pacejka"

def mad_mask(x: np.ndarray, k: float) -> np.ndarray:
    x = x.astype(float)
    med = np.nanmedian(x)
    mad = np.nanmedian(np.abs(x - med))
    if mad == 0 or not np.isfinite(mad):
        return np.ones_like(x, dtype=bool)
    z = np.abs(x - med) / (1.4826 * mad)
    return z <= k

def envelope_top_frac_mean(mu: np.ndarray, top_frac: float) -> float:
    mu = np.asarray(mu, float)
    mu = mu[np.isfinite(mu)]
    if len(mu) == 0:
        return np.nan
    mu_sorted = np.sort(mu)
    k = max(1, int(np.ceil(top_frac * len(mu_sorted))))
    return float(np.mean(mu_sorted[-k:]))

def burckhardt(kappa, c1, c2, c3):
    kappa = np.clip(kappa, 0, None)
    return c1 * (1.0 - np.exp(-c2 * kappa)) - c3 * kappa

def pacejka_like(kappa, B, C, D, E):
    kappa = np.clip(kappa, 0, None)
    x = B * kappa
    return D * np.sin(C * np.arctan(x - E * (x - np.arctan(x))))

def fit_model(k, mu, model="burckhardt"):
    k = np.asarray(k, float)
    mu = np.asarray(mu, float)

    # mild weighting towards high mu (envelope intent)
    w = 1.0 + 2.0 * (mu - np.nanmin(mu)) / (np.nanmax(mu) - np.nanmin(mu) + 1e-9)
    w = np.clip(w, 1.0, 3.0)

    if model == "burckhardt":
        p0 = np.array([1.5, 30.0, 2.0])
        lb = np.array([0.1,  1.0, 0.0])
        ub = np.array([3.0, 200.0, 20.0])
        def resid(p): return (burckhardt(k, *p) - mu) * np.sqrt(w)

    elif model == "pacejka":
        p0 = np.array([15.0, 1.6, 1.5, 0.0])
        lb = np.array([0.1,  0.5, 0.1, -2.0])
        ub = np.array([200.0, 2.5, 3.0,  2.0])
        def resid(p): return (pacejka_like(k, *p) - mu) * np.sqrt(w)
    else:
        raise ValueError("model must be 'burckhardt' or 'pacejka'")

    res = least_squares(resid, p0, bounds=(lb, ub), loss="soft_l1", f_scale=0.05)
    return res.x, res.cost, res.success

def compute_peak(model, params, k_max=0.15):
    k_grid = np.linspace(0.0, k_max, 800)
    if model == "burckhardt":
        mu_grid = burckhardt(k_grid, *params)
    else:
        mu_grid = pacejka_like(k_grid, *params)
    i = int(np.nanargmax(mu_grid))
    return float(k_grid[i]), float(mu_grid[i]), k_grid, mu_grid

def main():
    df = pd.read_csv(INPUT_FILE)

    req = ["speed_kph", "slip_ratio", "mu", "Fx_N", "Fz_N"]
    missing = [c for c in req if c not in df.columns]
    if missing:
        raise ValueError(f"Missing columns: {missing}")

    for c in req:
        df[c] = pd.to_numeric(df[c], errors="coerce")
    df = df.dropna(subset=req).copy()

    if USE_ABS_SLIP:
        df["slip_ratio"] = df["slip_ratio"].abs()
    if DROP_NEGATIVE_SLIP:
        df = df[df["slip_ratio"] >= 0].copy()

    df["mu_from_forces"] = df["Fx_N"] / df["Fz_N"]
    if FORCE_MU:
        df["mu"] = df["mu_from_forces"]

    # Global robust outlier removal on mu and slip
    keep = mad_mask(df["mu"].to_numpy(), MAD_K) & mad_mask(df["slip_ratio"].to_numpy(), MAD_K)
    df = df.loc[keep].copy().reset_index(drop=True)

    df.to_csv(OUTDIR / "cleaned.csv", index=False)

    # Slip bins
    kmin, kmax = df["slip_ratio"].min(), df["slip_ratio"].max()
    edges = np.arange(np.floor(kmin / SLIP_BIN) * SLIP_BIN,
                      np.ceil(kmax / SLIP_BIN) * SLIP_BIN + SLIP_BIN,
                      SLIP_BIN)
    df["k_bin"] = pd.cut(df["slip_ratio"], edges, include_lowest=True)

    # Envelope per slip bin
    rows = []
    for kb, g in df.groupby("k_bin", observed=True):
        if len(g) < MIN_BIN_COUNT:
            continue
        k_center = 0.5 * (kb.left + kb.right)
        mu_env = envelope_top_frac_mean(g["mu"].to_numpy(), TOP_FRAC)
        rows.append((k_center, mu_env, len(g)))

    env = pd.DataFrame(rows, columns=["k_center", "mu_env", "count"]).dropna().sort_values("k_center")
    env.to_csv(OUTDIR / "envelope_vs_slip.csv", index=False)

    if len(env) < 8:
        print(f"Not enough envelope bins to fit (have {len(env)}). Try SLIP_BIN=0.01 and/or MIN_BIN_COUNT=5.")
        return

    model_key = "pacejka" if MODEL.lower().startswith("p") else "burckhardt"
    params, cost, ok = fit_model(env["k_center"].to_numpy(), env["mu_env"].to_numpy(), model=model_key)
    k_peak, mu_peak, k_grid, mu_grid = compute_peak(model_key, params)

    # Save summary
    summary = pd.DataFrame([{
        "model": model_key,
        "kappa_peak": k_peak,
        "mu_peak": mu_peak,
        "params": params.tolist(),
        "fit_cost": float(cost),
        "success": bool(ok),
        "n_rows": int(len(df)),
        "n_env_bins": int(len(env)),
        "SLIP_BIN": SLIP_BIN,
        "MIN_BIN_COUNT": MIN_BIN_COUNT,
        "TOP_FRAC": TOP_FRAC,
        "MAD_K": MAD_K
    }])
    summary.to_csv(OUTDIR / "fit_summary.csv", index=False)

    # Plot
    plt.figure()
    plt.scatter(env["k_center"], env["mu_env"], s=35, label="envelope points (top-frac mean)")
    plt.plot(k_grid, mu_grid, label=f"fit ({model_key})")
    plt.axvline(k_peak, linestyle="--", label=f"peak k={k_peak:.4f}")
    plt.xlabel("slip ratio kappa")
    plt.ylabel("mu")
    plt.title(f"Global mu-slip envelope + fit | peak k={k_peak:.4f}, mu={mu_peak:.3f}")
    plt.grid(True, alpha=0.3)
    plt.legend()
    plt.tight_layout()
    plt.savefig(OUTDIR / "global_mu_slip_fit.png", dpi=200)
    plt.close()

    print(f"Done. Peak kappa ≈ {k_peak:.4f}, mu_peak ≈ {mu_peak:.3f}")
    print(f"Outputs in: {OUTDIR.resolve()}")

if __name__ == "__main__":
    main()
