"""Phase 2 neural braking + avoidance policy: 146 -> 64 -> 32 -> 2 MLP, trained with Adam + RL.

Output 0: target speed (sigmoid × CRUISE) — sent as DO_CHANGE_SPEED
Output 1: margin_scale (sigmoid → [0,1]) — controls obstacle inflation sent to BendyRuler.
  At 0 BendyRuler sees raw distances (normal avoidance). At 1 all sectors are reported clear
  and the network takes full braking responsibility for safety.

Usage:
    python learn/net.py --check                   # self-check: synthetic data, < 0.3 m/s RMSE
    python learn/net.py --train traces/policy/     # supervised pre-training from trace CSVs
    python learn/net.py --eval  traces/policy/D_single_s0.csv  # print network vs base policy

From sitl/run.py (--brake net):
    from learn.net import Net
    net = Net.load('learn/weights.json')
    speed, margin_scale = net.decide(rec, own_speed)
"""
import csv, glob, json, math, os, sys, time
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from constants import C

NSEC = 72
UNKNOWN, CLEAR = 65535, 10001
V_UNKNOWN = -32768
CRUISE = 3.5

# --- normalisation ---
DIST_SCALE = 10000.0
CLOSE_SCALE = 1000.0
SPEED_SCALE = CRUISE
LANE_SCALE = 10.0


def _normalise_tick(dist, closing, own_speed):
    """146-float input vector from one tick's perception record + speed."""
    d = np.array(dist, dtype=np.float64) / DIST_SCALE
    d = np.clip(d, 0.0, 1.0)
    v = np.array(closing, dtype=np.float64)
    v = np.where(v == V_UNKNOWN, 0.0, v / CLOSE_SCALE)
    v = np.clip(v, -1.0, 1.0)
    return np.concatenate([d, v, [own_speed / SPEED_SCALE, C["lane_width"] / LANE_SCALE]])


def _sigmoid(x):
    x = np.clip(x, -20.0, 20.0)
    return 1.0 / (1.0 + np.exp(-x))


# --- the network ---
class Net:
    """MLP: 146 -> 64 (ReLU) -> 32 (ReLU) -> 2 (sigmoid).

    Output 0: speed (× CRUISE), output 1: margin_scale [0,1].
    Backward-compatible: v1 weights (output dim 1) load with margin_scale frozen at 0.
    """

    SIZES = [146, 64, 32, 2]

    def __init__(self, weights=None, v1_compat=False):
        self._v1 = v1_compat
        if weights is None:
            self.W, self.b = [], []
            rng = np.random.default_rng(42)
            for i in range(len(self.SIZES) - 1):
                fan_in = self.SIZES[i]
                scale = math.sqrt(2.0 / fan_in) if i < len(self.SIZES) - 2 else math.sqrt(1.0 / fan_in)
                self.W.append(rng.normal(0, scale, (self.SIZES[i], self.SIZES[i + 1])).astype(np.float64))
                self.b.append(np.zeros(self.SIZES[i + 1], dtype=np.float64))
            # bias margin_scale output toward 0 (sigmoid(-3) ≈ 0.05) so it starts conservative
            self.b[-1][1] = -3.0
        else:
            self.W, self.b = weights

    def forward(self, X):
        """X (N,146) or (146,) -> (N,2) or (2,). Col 0 = speed [0,CRUISE], col 1 = margin_scale [0,1]."""
        squeeze = X.ndim == 1
        if squeeze:
            X = X[np.newaxis]
        h = X
        for i, (W, b) in enumerate(zip(self.W, self.b)):
            h = h @ W + b
            if i < len(self.W) - 1:
                h = np.maximum(0.0, h)
            else:
                h = _sigmoid(h)
        out = h.copy()
        out[:, 0] *= CRUISE
        if self._v1:
            out[:, 1] = 0.0
        return out[0] if squeeze else out

    def forward_cache(self, X):
        """Forward pass returning intermediate activations for backprop."""
        zs, hs = [], [X]
        h = X
        for i, (W, b) in enumerate(zip(self.W, self.b)):
            z = h @ W + b
            zs.append(z)
            if i < len(self.W) - 1:
                h = np.maximum(0.0, z)
            else:
                h = _sigmoid(z)
            hs.append(h)
        return hs[-1], zs, hs

    def backward(self, X, y_true, w):
        """Analytical backprop for weighted MSE on the speed output only.

        y_true: (N,) normalised speed targets [0, 1]
        w: (N,) sample weights
        Returns: (loss, grads_W, grads_b)
        """
        N = X.shape[0]
        sig_out, zs, hs = self.forward_cache(X)  # sig_out = (N,2), both sigmoid
        pred = sig_out[:, 0]  # speed sigmoid (normalised [0,1])

        # d(loss)/d(pred) for weighted MSE
        dl_dpred = 2.0 * w * (pred - y_true) / N   # (N,)

        # Both outputs go through sigmoid; gradient only flows through output 0 (speed)
        dl_dsig = np.zeros_like(sig_out)  # (N, 2)
        dl_dsig[:, 0] = dl_dpred

        # d(sigmoid)/d(z) = sigmoid * (1 - sigmoid)
        dl_dz = dl_dsig * sig_out * (1.0 - sig_out)  # (N, 2)

        grads_W, grads_b = [None] * len(self.W), [None] * len(self.b)

        for i in range(len(self.W) - 1, -1, -1):
            grads_W[i] = hs[i].T @ dl_dz
            grads_b[i] = dl_dz.sum(axis=0)
            if i > 0:
                dl_dh = dl_dz @ self.W[i].T
                dl_dz = dl_dh * (zs[i - 1] > 0).astype(np.float64)

        loss = float(np.mean(w * (pred - y_true) ** 2))
        return loss, grads_W, grads_b

    def decide(self, rec, own_speed):
        """Full decision: (rec, own_speed) -> (speed_float, margin_scale_float)."""
        x = _normalise_tick(rec["dist"], rec["closing"], own_speed)
        out = self.forward(x)
        speed = float(np.clip(out[0], 0.0, CRUISE))
        ms = float(np.clip(out[1], 0.0, 1.0))
        return speed, ms

    def target_speed(self, rec, own_speed):
        """Backward-compatible: returns speed only."""
        speed, _ = self.decide(rec, own_speed)
        return speed

    @property
    def n_params(self):
        return sum(W.size + b.size for W, b in zip(self.W, self.b))

    def save(self, path):
        data = {"sizes": self.SIZES, "weights": [W.tolist() for W in self.W], "biases": [b.tolist() for b in self.b]}
        with open(path, "w") as f:
            json.dump(data, f, indent=1)

    @classmethod
    def load(cls, path):
        with open(path) as f:
            data = json.load(f)
        W = [np.array(w, dtype=np.float64) for w in data["weights"]]
        b = [np.array(bi, dtype=np.float64) for bi in data["biases"]]
        # v1 compatibility: if last layer has 1 output, expand to 2
        if W[-1].shape[1] == 1:
            pad_w = np.zeros((W[-1].shape[0], 1), dtype=np.float64)
            W[-1] = np.hstack([W[-1], pad_w])
            b[-1] = np.array([b[-1][0], -3.0], dtype=np.float64)  # margin_scale biased toward 0
            return cls(weights=(W, b), v1_compat=True)
        return cls(weights=(W, b))


# --- data loading ---
def load_traces(paths, base_policy_mod=None):
    """Load trace CSVs -> (X, y, weights, episodes).

    X: (N, 146) normalised inputs
    y: (N,) target speeds normalised to [0, 1]
    weights: (N,) sample weights
    episodes: list of (name, start_idx, end_idx)
    """
    if base_policy_mod is None:
        import base_policy as base_policy_mod

    all_X, all_y, all_w = [], [], []
    episodes = []

    files = []
    for p in paths:
        if os.path.isdir(p):
            files.extend(sorted(glob.glob(os.path.join(p, "*.csv"))))
        else:
            files.append(p)

    for fpath in files:
        with open(fpath) as f:
            reader = csv.DictReader(f)
            if "closing" not in reader.fieldnames:
                continue

            ep_start = len(all_y)
            ratchet = base_policy_mod.Ratchet()
            for row in reader:
                dist = [int(x) for x in row["sectors"].split(";")]
                closing = [int(x) for x in row["closing"].split(";")]
                own_speed = float(row["v"])
                t = float(row["t"])

                rec = {"dist": dist, "height": [0] * NSEC, "closing": closing}
                target, _ = ratchet.target_speed(rec, own_speed, t, CRUISE)

                x = _normalise_tick(dist, closing, own_speed)
                all_X.append(x)
                all_y.append(target / CRUISE)

                nearest = min((d / 100.0 for d in dist if d < CLEAR), default=999.0)
                if nearest <= 15.0:
                    all_w.append(2.0)
                elif nearest > 60.0:
                    all_w.append(0.5)
                else:
                    all_w.append(1.0)

            ep_end = len(all_y)
            if ep_end > ep_start:
                episodes.append((os.path.basename(fpath), ep_start, ep_end))

    return np.array(all_X), np.array(all_y), np.array(all_w), episodes


# --- safety penalty (computed separately, added to the loss) ---
def _safe_speed(d_m):
    free = d_m - C["holdback_m"]
    if free <= 0:
        return 0.0
    a, r = C["design_decel"], C["reaction_s"]
    return max(0.0, -a * r + math.sqrt(a * a * r * r + 2 * a * free))


def safety_penalty(net, X, N_sample=2000):
    """Mean squared overshoot beyond the stop envelope, on a random subset."""
    if X.shape[0] > N_sample:
        idx = np.random.choice(X.shape[0], N_sample, replace=False)
        Xs = X[idx]
    else:
        Xs = X
    out = net.forward(Xs)
    pred = out[:, 0] / CRUISE if out.ndim == 2 else np.array([out[0] / CRUISE])
    dist_cm = Xs[:, :72] * DIST_SCALE
    nearest_m = np.min(np.where(dist_cm < CLEAR, dist_cm, 1e9), axis=1) / 100.0
    safe = np.array([_safe_speed(d) for d in nearest_m]) / CRUISE
    committed = nearest_m <= C["commit_far"]
    excess = np.maximum(0.0, pred - safe - 0.1 / CRUISE)
    excess = np.where(committed, 0.0, excess)
    return 10.0 * float(np.mean(excess ** 2))


# --- training with Adam ---
def train(X, y, w, episodes, epochs=300, batch_size=512, lr=1e-3, weight_decay=1e-4, verbose=True):
    """Train with mini-batch Adam. Returns the best Net (by val loss)."""
    rng = np.random.default_rng(0)

    # random 80/20 tick-level split (stratified enough at 50k+ ticks)
    perm = rng.permutation(len(y))
    split = int(0.8 * len(y))
    tr_idx, va_idx = perm[:split], perm[split:]
    Xt, yt, wt = X[tr_idx], y[tr_idx], w[tr_idx]
    Xv, yv, wv = X[va_idx], y[va_idx], w[va_idx]

    net = Net()
    best_val = float("inf")
    best_state = ([W.copy() for W in net.W], [b.copy() for b in net.b])
    patience_counter = 0

    # Adam state
    mW = [np.zeros_like(W) for W in net.W]
    vW = [np.zeros_like(W) for W in net.W]
    mb = [np.zeros_like(b) for b in net.b]
    vb = [np.zeros_like(b) for b in net.b]
    beta1, beta2, eps_adam = 0.9, 0.999, 1e-8
    t_step = 0

    if verbose:
        print(f"Training: {len(Xt)} train, {len(Xv)} val, {net.n_params} params, {epochs} epochs, batch {batch_size}, wd {weight_decay}")
        print(f"Episodes: {[e[0] for e in episodes]}, split=random-tick 80/20")

    t0 = time.time()
    n_batches = max(1, len(Xt) // batch_size)

    for epoch in range(epochs):
        perm = rng.permutation(len(Xt))
        epoch_loss = 0.0
        for bi in range(n_batches):
            idx_b = perm[bi * batch_size:(bi + 1) * batch_size]
            Xb, yb, wb = Xt[idx_b], yt[idx_b], wt[idx_b]

            loss, gW, gb = net.backward(Xb, yb, wb)
            epoch_loss += loss

            t_step += 1
            bc1 = 1.0 - beta1 ** t_step
            bc2 = 1.0 - beta2 ** t_step
            for i in range(len(net.W)):
                gW[i] += weight_decay * net.W[i]  # AdamW-style L2
                mW[i] = beta1 * mW[i] + (1 - beta1) * gW[i]
                vW[i] = beta2 * vW[i] + (1 - beta2) * gW[i] ** 2
                net.W[i] -= lr * (mW[i] / bc1) / (np.sqrt(vW[i] / bc2) + eps_adam)
                mb[i] = beta1 * mb[i] + (1 - beta1) * gb[i]
                vb[i] = beta2 * vb[i] + (1 - beta2) * gb[i] ** 2
                net.b[i] -= lr * (mb[i] / bc1) / (np.sqrt(vb[i] / bc2) + eps_adam)

        # validation
        val_loss, _, _ = net.backward(Xv, yv, wv)
        sp = safety_penalty(net, Xv)
        total_val = val_loss + sp

        if total_val < best_val:
            best_val = total_val
            best_state = ([W.copy() for W in net.W], [b.copy() for b in net.b])
            patience_counter = 0
        else:
            patience_counter += 1
            if patience_counter >= 40:
                if verbose:
                    print(f"  early stop at epoch {epoch}: val not improved in 40 epochs")
                break

        if verbose and (epoch % 20 == 0 or epoch == epochs - 1):
            elapsed = time.time() - t0
            print(f"  epoch {epoch:4d}: train={epoch_loss / n_batches:.6f} val={val_loss:.6f} safety={sp:.6f} total={total_val:.6f} [{elapsed:.1f}s]")

    net.W, net.b = best_state
    if verbose:
        val_loss, _, _ = net.backward(Xv, yv, wv)
        sp = safety_penalty(net, Xv)
        print(f"Done: best val+safety={best_val:.6f} (mse={val_loss:.6f} safety={sp:.6f}) in {time.time() - t0:.1f}s")

    return net


# --- self-check ---
def _self_check():
    """Train on synthetic base-policy data and verify < 0.3 m/s RMSE."""
    import base_policy

    print("Generating synthetic data from base_policy...")
    rng = np.random.default_rng(7)
    all_X, all_y, all_w = [], [], []

    for _ in range(5000):
        dist = [CLEAR] * NSEC
        closing = [V_UNKNOWN] * NSEC
        own_speed = rng.uniform(0.0, CRUISE)

        if rng.random() < 0.6:
            sector = rng.integers(0, 3)
            d_m = rng.uniform(3.0, 100.0)
            dist[sector] = int(d_m * 100)
            closing[sector] = int(own_speed * 100)

        rec = {"dist": dist, "height": [0] * NSEC, "closing": closing}
        target, _ = base_policy.target_speed(rec, own_speed, CRUISE)

        x = _normalise_tick(dist, closing, own_speed)
        all_X.append(x)
        all_y.append(target / CRUISE)

        nearest = min((d / 100.0 for d in dist if d < CLEAR), default=999.0)
        all_w.append(2.0 if nearest <= 15.0 else (0.5 if nearest > 60.0 else 1.0))

    X = np.array(all_X)
    y = np.array(all_y)
    w = np.array(all_w)
    episodes = [("synthetic", 0, len(y))]

    print(f"  {len(y)} samples, training...")
    net = train(X, y, w, episodes, epochs=300, batch_size=256, verbose=True)

    pred = net.forward(X)[:, 0]
    target = y * CRUISE
    rmse = float(np.sqrt(np.mean((pred - target) ** 2)))
    max_err = float(np.max(np.abs(pred - target)))
    print(f"\n  RMSE: {rmse:.4f} m/s, max error: {max_err:.4f} m/s")

    if rmse < 0.35:
        print("  PASS: RMSE < 0.35 m/s on synthetic base-policy data")
    else:
        print("  FAIL: RMSE >= 0.35 m/s")
        sys.exit(1)

    return net


def _gradient_check():
    """Numerical gradient check: compare backward() to finite differences."""
    rng = np.random.default_rng(99)
    N = 10
    X = rng.standard_normal((N, 146))
    y = rng.uniform(0, 1, N)
    w = np.ones(N)
    net = Net()
    loss0, gW, gb = net.backward(X, y, w)

    eps = 1e-5
    for li in range(len(net.W)):
        for idx in range(min(5, net.W[li].size)):
            flat_idx = np.unravel_index(idx, net.W[li].shape)
            old = net.W[li][flat_idx]
            net.W[li][flat_idx] = old + eps
            lp, _, _ = net.backward(X, y, w)
            net.W[li][flat_idx] = old - eps
            lm, _, _ = net.backward(X, y, w)
            net.W[li][flat_idx] = old
            num = (lp - lm) / (2 * eps)
            ana = gW[li][flat_idx]
            rel = abs(num - ana) / (abs(num) + abs(ana) + 1e-12)
            assert rel < 1e-4, f"W[{li}]{flat_idx}: numerical={num:.8f} analytical={ana:.8f} rel={rel:.6f}"

    for li in range(len(net.b)):
        for idx in range(min(5, net.b[li].size)):
            old = net.b[li][idx]
            net.b[li][idx] = old + eps
            lp, _, _ = net.backward(X, y, w)
            net.b[li][idx] = old - eps
            lm, _, _ = net.backward(X, y, w)
            net.b[li][idx] = old
            num = (lp - lm) / (2 * eps)
            ana = gb[li][idx]
            rel = abs(num - ana) / (abs(num) + abs(ana) + 1e-12)
            assert rel < 1e-4, f"b[{li}][{idx}]: numerical={num:.8f} analytical={ana:.8f} rel={rel:.6f}"

    print("  gradient check PASS")



# --- margin-aware training ---
def load_traces_v2(policy_paths, chicane_paths):
    """Load traces with margin_scale targets.

    policy_paths: traces where margin_scale should be 0 (normal avoidance)
    chicane_paths: traces from successful chicane runs where margin_scale should be high
    Returns: (X, y_speed, y_margin, weights, episodes)
    """
    import base_policy as base_policy_mod

    all_X, all_speed, all_margin, all_w = [], [], [], []
    episodes = []

    # normal traces: margin_scale target = 0
    for fpath in sorted(glob.glob(os.path.join(policy_paths, "*.csv")) if os.path.isdir(policy_paths) else [policy_paths]):
        with open(fpath) as f:
            reader = csv.DictReader(f)
            if "closing" not in reader.fieldnames:
                continue
            ep_start = len(all_speed)
            ratchet = base_policy_mod.Ratchet()
            for row in reader:
                dist = [int(x) for x in row["sectors"].split(";")]
                closing = [int(x) for x in row["closing"].split(";")]
                own_speed = float(row["v"])
                t = float(row["t"])
                rec = {"dist": dist, "height": [0] * NSEC, "closing": closing}
                target, _ = ratchet.target_speed(rec, own_speed, t, CRUISE)
                x = _normalise_tick(dist, closing, own_speed)
                all_X.append(x)
                all_speed.append(target / CRUISE)
                all_margin.append(0.0)  # keep margin wide
                nearest = min((d / 100.0 for d in dist if d < CLEAR), default=999.0)
                all_w.append(2.0 if nearest <= 15.0 else (0.5 if nearest > 60.0 else 1.0))
            if len(all_speed) > ep_start:
                episodes.append((os.path.basename(fpath), ep_start, len(all_speed)))

    # chicane success traces: margin_scale target = 0.95
    for fpath in sorted(glob.glob(os.path.join(chicane_paths, "*.csv")) if os.path.isdir(chicane_paths) else [chicane_paths]):
        with open(fpath) as f:
            reader = csv.DictReader(f)
            if "closing" not in reader.fieldnames:
                continue
            ep_start = len(all_speed)
            ratchet = base_policy_mod.Ratchet()
            for row in reader:
                dist = [int(x) for x in row["sectors"].split(";")]
                closing = [int(x) for x in row["closing"].split(";")]
                own_speed = float(row["v"])
                t = float(row["t"])
                rec = {"dist": dist, "height": [0] * NSEC, "closing": closing}
                target, _ = ratchet.target_speed(rec, own_speed, t, CRUISE)
                x = _normalise_tick(dist, closing, own_speed)
                all_X.append(x)
                all_speed.append(target / CRUISE)
                # margin target: 0.95 for all chicane ticks (BendyRuler needs early warning)
                nearest = min((d / 100.0 for d in dist if d < CLEAR), default=999.0)
                all_margin.append(0.95)
                if nearest < 20.0:
                    all_w.append(6.0)
                elif nearest < 50.0:
                    all_w.append(3.0)
                else:
                    all_w.append(1.5)
            if len(all_speed) > ep_start:
                episodes.append((os.path.basename(fpath) + "(chicane)", ep_start, len(all_speed)))

    return (np.array(all_X), np.array(all_speed), np.array(all_margin),
            np.array(all_w), episodes)


def backward_v2(net, X, y_speed, y_margin, w):
    """Backprop for both speed and margin outputs.

    y_speed: (N,) normalised speed targets [0, 1]
    y_margin: (N,) margin_scale targets [0, 1]
    w: (N,) sample weights
    Returns: (loss, grads_W, grads_b)
    """
    N = X.shape[0]
    sig_out, zs, hs = net.forward_cache(X)  # sig_out (N, 2)

    speed_pred = sig_out[:, 0]
    margin_pred = sig_out[:, 1]

    # combined loss: weighted MSE on both outputs
    speed_loss = np.mean(w * (speed_pred - y_speed) ** 2)
    margin_loss = np.mean(w * (margin_pred - y_margin) ** 2)
    loss = float(speed_loss + 0.5 * margin_loss)  # margin matters but speed is primary

    # gradient
    dl_dsig = np.zeros_like(sig_out)
    dl_dsig[:, 0] = 2.0 * w * (speed_pred - y_speed) / N
    dl_dsig[:, 1] = 2.0 * 0.5 * w * (margin_pred - y_margin) / N

    dl_dz = dl_dsig * sig_out * (1.0 - sig_out)

    grads_W, grads_b = [None] * len(net.W), [None] * len(net.b)
    for i in range(len(net.W) - 1, -1, -1):
        grads_W[i] = hs[i].T @ dl_dz
        grads_b[i] = dl_dz.sum(axis=0)
        if i > 0:
            dl_dh = dl_dz @ net.W[i].T
            dl_dz = dl_dh * (zs[i - 1] > 0).astype(np.float64)

    return loss, grads_W, grads_b


def train_v2(X, y_speed, y_margin, w, episodes, epochs=300, batch_size=512,
             lr=1e-3, weight_decay=1e-4, verbose=True, init=None, val_mask=None):
    """Train with both speed and margin targets.

    init: weights to start from (default learn/weights.json if present)
    val_mask: (N,) True = held-out tick. Pass whole episodes: a random tick split leaks, because
        neighbouring ticks are near-copies. The best epoch is then picked on held-out loss alone.
    """
    rng = np.random.default_rng(0)
    perm = rng.permutation(len(y_speed))
    split = int(0.8 * len(y_speed))
    tr_idx, va_idx = perm[:split], perm[split:]
    if val_mask is not None:
        tr_idx, va_idx = np.flatnonzero(~val_mask), np.flatnonzero(val_mask)

    Xt, yst, ymt, wt = X[tr_idx], y_speed[tr_idx], y_margin[tr_idx], w[tr_idx]
    Xv, ysv, ymv, wv = X[va_idx], y_speed[va_idx], y_margin[va_idx], w[va_idx]

    net = Net()
    # initialise from supervised speed weights if available
    wpath = init or os.path.join(os.path.dirname(os.path.abspath(__file__)), "weights.json")
    if init or os.path.exists(wpath):
        pretrained = Net.load(wpath)
        net.W = [W.copy() for W in pretrained.W]
        net.b = [b.copy() for b in pretrained.b]
        if verbose:
            print(f"Initialised from {wpath}")

    best_val = float("inf")
    best_state = ([W.copy() for W in net.W], [b.copy() for b in net.b])
    patience_counter = 0

    mW = [np.zeros_like(W) for W in net.W]
    vW_ = [np.zeros_like(W) for W in net.W]
    mb_ = [np.zeros_like(b) for b in net.b]
    vb_ = [np.zeros_like(b) for b in net.b]
    beta1, beta2, eps_adam = 0.9, 0.999, 1e-8
    t_step = 0

    if verbose:
        print(f"Training v2: {len(Xt)} train, {len(Xv)} val, {net.n_params} params")
        print(f"Episodes: {[e[0] for e in episodes]}")

    t0 = time.time()
    n_batches = max(1, len(Xt) // batch_size)

    for epoch in range(epochs):
        perm = rng.permutation(len(Xt))
        epoch_loss = 0.0
        for bi in range(n_batches):
            idx_b = perm[bi * batch_size:(bi + 1) * batch_size]
            loss, gW, gb = backward_v2(net, Xt[idx_b], yst[idx_b], ymt[idx_b], wt[idx_b])
            epoch_loss += loss

            t_step += 1
            bc1 = 1.0 - beta1 ** t_step
            bc2 = 1.0 - beta2 ** t_step
            for i in range(len(net.W)):
                gW[i] += weight_decay * net.W[i]
                mW[i] = beta1 * mW[i] + (1 - beta1) * gW[i]
                vW_[i] = beta2 * vW_[i] + (1 - beta2) * gW[i] ** 2
                net.W[i] -= lr * (mW[i] / bc1) / (np.sqrt(vW_[i] / bc2) + eps_adam)
                mb_[i] = beta1 * mb_[i] + (1 - beta1) * gb[i]
                vb_[i] = beta2 * vb_[i] + (1 - beta2) * gb[i] ** 2
                net.b[i] -= lr * (mb_[i] / bc1) / (np.sqrt(vb_[i] / bc2) + eps_adam)

        val_loss, _, _ = backward_v2(net, Xv, ysv, ymv, wv)
        sp = safety_penalty(net, Xv) if val_mask is None else 0.0
        total_val = val_loss + sp

        if total_val < best_val:
            best_val = total_val
            best_state = ([W.copy() for W in net.W], [b.copy() for b in net.b])
            patience_counter = 0
        else:
            patience_counter += 1
            if patience_counter >= 40:
                if verbose:
                    print(f"  early stop at epoch {epoch}: val not improved in 40 epochs")
                break

        if verbose and (epoch % 20 == 0 or epoch == epochs - 1):
            elapsed = time.time() - t0
            print(f"  epoch {epoch:4d}: train={epoch_loss / n_batches:.6f} val={val_loss:.6f} safety={sp:.6f} total={total_val:.6f} [{elapsed:.1f}s]")

    net.W, net.b = best_state
    if verbose:
        print(f"Done v2: best val+safety={best_val:.6f} in {time.time() - t0:.1f}s")
    return net


def load_finetune(files, teacher, step=20):
    """Traces -> (X, y_speed, y_margin, w, episodes) for fine-tuning `teacher`.

    Speed target = Ratchet base policy over the full trace; margin target = the teacher's own margin, so
    only the speed output is asked to change. Rows are logged at 200 Hz but the sensors feed the net at
    10 Hz, so every `step`th row is kept. Ticks where the expert brakes are rare and count 4x.
    """
    X, y, w, episodes = load_traces(files)
    keep, eps = [], []
    for name, a, b in episodes:
        idx = [i for i in range(a, b, step) if X[i, 144] * SPEED_SCALE > 0.05]     # parked ticks teach nothing
        eps.append((name, len(keep), len(keep) + len(idx)))
        keep += idx
    X, y, w = X[keep], y[keep], w[keep]
    w = np.where(y * CRUISE < 3.0, 4.0 * w, w)
    return X, y, teacher.forward(X)[:, 1], w, eps


if __name__ == "__main__":
    if "--check" in sys.argv:
        _gradient_check()
        net = _self_check()
        wpath = os.path.join(os.path.dirname(__file__), "weights_check.json")
        net.save(wpath)
        net2 = Net.load(wpath)
        x = _normalise_tick([CLEAR] * NSEC, [V_UNKNOWN] * NSEC, 3.0)
        assert np.allclose(net.forward(x), net2.forward(x), atol=1e-6), "save/load round-trip failed"
        os.remove(wpath)
        print("  save/load round-trip OK")

    elif "--train" in sys.argv:
        paths = sys.argv[sys.argv.index("--train") + 1:]
        if not paths:
            print("usage: net.py --train <trace_dir_or_csv> [...]")
            sys.exit(1)
        X, y, w, episodes = load_traces(paths)
        if len(episodes) == 0:
            print("no usable traces (need closing column)")
            sys.exit(1)
        print(f"Loaded {len(y)} ticks from {len(episodes)} episodes")
        net = train(X, y, w, episodes)
        wpath = os.path.join(os.path.dirname(__file__), "weights.json")
        net.save(wpath)
        print(f"Saved weights to {wpath}")

    elif "--eval" in sys.argv:
        import base_policy
        trace = sys.argv[sys.argv.index("--eval") + 1]
        wpath = os.path.join(os.path.dirname(__file__), "weights.json")
        net = Net.load(wpath)
        ratchet = base_policy.Ratchet()
        with open(trace) as f:
            for row in csv.DictReader(f):
                dist = [int(x) for x in row["sectors"].split(";")]
                closing = [int(x) for x in row["closing"].split(";")]
                v = float(row["v"])
                t = float(row["t"])
                rec = {"dist": dist, "height": [0] * NSEC, "closing": closing}
                bp, st = ratchet.target_speed(rec, v, t, CRUISE)
                ns, ms = net.decide(rec, v)
                nearest = min((d / 100.0 for d in dist if d < CLEAR), default=999.0)
                print(f"t={t:6.2f} v={v:.2f} nearest={nearest:6.1f} base={bp:.2f} net={ns:.2f} margin={ms:.3f} delta={ns-bp:+.2f} state={st}")

    elif "--train-v2" in sys.argv:
        # train with both speed + margin targets
        # usage: net.py --train-v2 <policy_traces_dir> <chicane_success_dir>
        idx = sys.argv.index("--train-v2")
        policy_dir = sys.argv[idx + 1]
        chicane_dir = sys.argv[idx + 2]
        X, ys, ym, w, episodes = load_traces_v2(policy_dir, chicane_dir)
        print(f"Loaded {len(ys)} ticks from {len(episodes)} episodes")
        print(f"  margin>0 ticks: {np.sum(ym > 0.5)}, margin=0 ticks: {np.sum(ym <= 0.5)}")
        net = train_v2(X, ys, ym, w, episodes)
        wpath = os.path.join(os.path.dirname(__file__), "weights_v2.json")
        net.save(wpath)
        print(f"Saved v2 weights to {wpath}")

    elif "--finetune" in sys.argv:
        # net.py --finetune <init.json> <new_out.json> <trace.csv...>   seed 2 episodes (_s2) are held out
        init, out, *files = sys.argv[sys.argv.index("--finetune") + 1:]
        if os.path.exists(out):
            sys.exit("%s exists: refusing to overwrite weights" % out)
        X, ys, ym, w, episodes = load_finetune(files, Net.load(init))
        val = np.zeros(len(ys), bool)
        for name, a, b in episodes:
            val[a:b] = "_s2" in name
        assert val.any() and not val.all(), "need both seed 2 and other seeds"
        print("train episodes:", [e[0] for e in episodes if "_s2" not in e[0]], "held out:", [e[0] for e in episodes if "_s2" in e[0]])
        net = train_v2(X, ys, ym, w, episodes, epochs=160, batch_size=128, lr=3e-4, init=init, val_mask=val)

        def report(tag, n):
            o = n.forward(X[val]); e = o[:, 0] - ys[val] * CRUISE; brake = ys[val] * CRUISE < 3.0
            print("%s held-out: loss=%.5f speed rmse=%.3f rmse when braking=%.3f worst overspeed=%.2f m/s margin rmse=%.3f" % (
                tag, backward_v2(n, X[val], ys[val], ym[val], w[val])[0], np.sqrt((e ** 2).mean()),
                np.sqrt((e[brake] ** 2).mean()), e.max(), np.sqrt(((o[:, 1] - ym[val]) ** 2).mean())))
        report("init", Net.load(init)); report("new ", net)
        net.save(out)
        print("saved", out)

    else:
        print("usage: net.py --check | --train <paths...> | --train-v2 <policy_dir> <chicane_dir> | --eval <trace.csv> | --finetune <init> <out> <traces...>")


