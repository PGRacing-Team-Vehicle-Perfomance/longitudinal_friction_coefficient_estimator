import argparse
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from scipy import stats

def pick_col(df, candidates):
    for c in candidates:
        if c in df.columns:
            return c
    return None

def finite_series(x):
    x = np.asarray(x, dtype=float)
    return x[np.isfinite(x)]

def normality_report(x, name):
    x = finite_series(x)
    if len(x) < 20:
        print(f"{name}: not enough samples for meaningful normality tests ({len(x)})")
        return
    # D’Agostino K^2 (works best with n>=20)
    k2, p = stats.normaltest(x)
    jb, pjb = stats.jarque_bera(x)
    print(f"{name}: n={len(x)}")
    print(f"  normaltest (K^2): stat={k2:.3f}, p={p:.3e}")
    print(f"  Jarque–Bera:      stat={jb:.3f}, p={pjb:.3e}")

def qqplot(ax, x, title):
    stats.probplot(x, dist="norm", plot=ax)
    ax.set_title(title)

def design_matrix(speed, slip):
    # Simple 2D polynomial basis up to degree 2 (you can extend later)
    s = np.asarray(speed)
    k = np.asarray(slip)
    return np.column_stack([
        np.ones_like(s),
        s, k,
        s*s, k*k, s*k
    ])

def r2_score(y, yhat):
    y = np.asarray(y)
    yhat = np.asarray(yhat)
    ss_res = np.sum((y - yhat)**2)
    ss_tot = np.sum((y - np.mean(y))**2)
    return 1.0 - ss_res/ss_tot if ss_tot > 0 else np.nan

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", default="out_3d_mu_plot_data.csv",
                    help="Path to CSV (default: out_3d_mu_plot_data.csv)")
    ap.add_argument("--min_speed", type=float, default=None,
                    help="Optional: drop rows with speed < this (km/h)")
    ap.add_argument("--slip_min", type=float, default=None,
                    help="Optional: drop rows with slip < this")
    ap.add_argument("--slip_max", type=float, default=None,
                    help="Optional: drop rows with slip > this")
    args = ap.parse_args()

    df = pd.read_csv(args.csv)
    df.columns = [c.strip() for c in df.columns]

    c_speed = pick_col(df, ["speed_kph", "v_front_kph", "speed"])
    c_slip  = pick_col(df, ["slip_ratio", "slip_relative", "slipRel"])
    c_mu    = pick_col(df, ["mu", "Mu", "MU"])
    c_fx    = pick_col(df, ["Fx_N", "fx", "Fx"])
    c_fz    = pick_col(df, ["Fz_N", "fz", "Fz"])

    if c_speed is None or c_slip is None:
        raise SystemExit(f"Couldn’t find speed/slip columns. Have: {list(df.columns)}")

    if c_mu is None:
        if c_fx is None or c_fz is None:
            raise SystemExit("No 'mu' column and can't compute it (need Fx_N and Fz_N).")
        df["mu"] = df[c_fx] / df[c_fz]
        c_mu = "mu"

    # Clean basics
    df = df.replace([np.inf, -np.inf], np.nan).dropna(subset=[c_speed, c_slip, c_mu])

    # Optional filtering (useful for matching your tool’s gates)
    if args.min_speed is not None:
        df = df[df[c_speed] >= args.min_speed]
    if args.slip_min is not None:
        df = df[df[c_slip] >= args.slip_min]
    if args.slip_max is not None:
        df = df[df[c_slip] <= args.slip_max]

    speed = df[c_speed].to_numpy(dtype=float)
    slip  = df[c_slip].to_numpy(dtype=float)
    mu    = df[c_mu].to_numpy(dtype=float)

    print("\n=== Raw data stats ===")
    print(df[[c_speed, c_slip, c_mu]].describe().to_string())

    normality_report(mu, "mu (raw)")

    # -----------------------
    # Box–Cox (requires > 0)
    # -----------------------
    eps = 1e-9
    mu_min = np.nanmin(mu)
    shift = 0.0
    if mu_min <= 0:
        shift = -mu_min + eps
    mu_pos = mu + shift

    mu_bc, lam_bc = stats.boxcox(mu_pos)  # MLE lambda
    print("\n=== Box–Cox ===")
    print(f"mu min={mu_min:.6g}, shift applied={shift:.6g}")
    print(f"best lambda (MLE) = {lam_bc:.6g}")

    normality_report(mu_bc, "mu (Box–Cox)")

    # -----------------------
    # Yeo–Johnson (handles <=0)
    # -----------------------
    mu_yj, lam_yj = stats.yeojohnson(mu)
    print("\n=== Yeo–Johnson ===")
    print(f"best lambda (MLE) = {lam_yj:.6g}")
    normality_report(mu_yj, "mu (Yeo–Johnson)")

    # Correlations (raw vs transformed)
    print("\n=== Correlations ===")
    for name, y in [("mu raw", mu), ("mu Box–Cox", mu_bc), ("mu YJ", mu_yj)]:
        pear_slip = stats.pearsonr(slip, y)[0]
        pear_spd  = stats.pearsonr(speed, y)[0]
        spear_slip = stats.spearmanr(slip, y).correlation
        spear_spd  = stats.spearmanr(speed, y).correlation
        print(f"{name:12s} | Pearson(slip)={pear_slip:+.3f}  Pearson(speed)={pear_spd:+.3f} "
              f"| Spearman(slip)={spear_slip:+.3f}  Spearman(speed)={spear_spd:+.3f}")

    # Simple surface fit (least squares) on transformed targets
    X = design_matrix(speed, slip)
    def fit_and_report(y, label):
        beta, *_ = np.linalg.lstsq(X, y, rcond=None)
        yhat = X @ beta
        r2 = r2_score(y, yhat)
        resid = y - yhat
        print(f"\n=== 2D poly fit on {label} ===")
        print(f"R^2 = {r2:.4f}")
        normality_report(resid, f"residuals ({label})")
        return yhat, resid

    yhat_raw, resid_raw = fit_and_report(mu, "mu raw")
    yhat_bc, resid_bc   = fit_and_report(mu_bc, "mu Box–Cox")
    yhat_yj, resid_yj   = fit_and_report(mu_yj, "mu Yeo–Johnson")

    # -----------------------
    # Plots
    # -----------------------
    fig, axes = plt.subplots(3, 2, figsize=(12, 14))

    axes[0,0].hist(mu, bins=80)
    axes[0,0].set_title("mu (raw) histogram")
    qqplot(axes[0,1], finite_series(mu), "mu (raw) QQ")

    axes[1,0].hist(mu_bc, bins=80)
    axes[1,0].set_title(f"mu (Box–Cox) histogram, λ={lam_bc:.3g}")
    qqplot(axes[1,1], finite_series(mu_bc), f"mu (Box–Cox) QQ, λ={lam_bc:.3g}")

    axes[2,0].hist(mu_yj, bins=80)
    axes[2,0].set_title(f"mu (Yeo–Johnson) histogram, λ={lam_yj:.3g}")
    qqplot(axes[2,1], finite_series(mu_yj), f"mu (Yeo–Johnson) QQ, λ={lam_yj:.3g}")

    plt.tight_layout()
    plt.savefig("mu_boxcox_diagnostics.png", dpi=200)
    print("\nSaved: mu_boxcox_diagnostics.png")

    # Residual comparison plot
    plt.figure(figsize=(12, 4))
    plt.hist(resid_raw[np.isfinite(resid_raw)], bins=80, alpha=0.5, label="raw residuals")
    plt.hist(resid_bc[np.isfinite(resid_bc)], bins=80, alpha=0.5, label="Box–Cox residuals")
    plt.hist(resid_yj[np.isfinite(resid_yj)], bins=80, alpha=0.5, label="YJ residuals")
    plt.legend()
    plt.title("Residual distributions (2D poly fit)")
    plt.tight_layout()
    plt.savefig("mu_residuals_compare.png", dpi=200)
    print("Saved: mu_residuals_compare.png")

    plt.show()

if __name__ == "__main__":
    main()
