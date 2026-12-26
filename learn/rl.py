"""Reinforcement learning fine-tuning for the neural braking+avoidance policy.

After supervised pre-training (net.py --train-v2), this module fine-tunes the
network in CARLA with policy gradient (REINFORCE with baseline).

Reward design: episode return is negative on collision, positive on goal.
  - Collision: -1.0 (terminal, episode ends)
  - Goal reached: +1.0 + clearance_bonus
  - Per-tick: nothing (avoids survival reward drowning terminal signal)
  - Clearance bonus: min_clearance / 2.0 capped at 0.5 (prefer wider passes)

Usage:
    python learn/rl.py --weights learn/weights_v2.json --rig A --scenario chicane
"""
import csv, json, math, os, subprocess, sys, time
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from net import Net, _normalise_tick, NSEC, CLEAR, V_UNKNOWN, CRUISE, _sigmoid
from constants import C

VM = os.path.expanduser("~/carla-vm/vmssh")
HERE = os.path.dirname(os.path.abspath(__file__))
SIGMA = (0.05, 0.3)   # exploration noise on the two output logits: speed, margin


def run_episode(net, rig, scenario, seed, trace_path=None):
    """Run one CARLA episode, return (states, result_dict)."""
    tmp_w = os.path.join(HERE, "weights_rl_tmp.json")
    net.save(tmp_w)

    with open(tmp_w, "rb") as f:
        subprocess.run([VM, "cat > ~/ardu-sim/learn/weights_rl_tmp.json"], input=f.read(),
                       check=True, capture_output=True)

    trace_arg = f" --trace ~/ardu-sim/{trace_path}" if trace_path else ""
    cmd = (f"cd ~/ardu-sim/sitl && flock -w 300 ~/ardu-sim/carla.lock "
           f"~/carla-env/bin/python run.py --rig {rig} --scenario {scenario} --seed {seed} "
           f"--brake net --weights ../learn/weights_rl_tmp.json{trace_arg}")
    try:
        r = subprocess.run([VM, cmd], capture_output=True, text=True, timeout=600)
    except subprocess.TimeoutExpired:
        return [], {"reached": False, "end_reason": "timeout", "min_clearance_m": -1,
                    "avg_speed_kmh": 0, "collisions": 1}
    stdout = r.stdout.strip()
    if not stdout:
        return [], {"reached": False, "end_reason": "no_output", "min_clearance_m": -1,
                    "avg_speed_kmh": 0, "collisions": 1}
    lines = stdout.split("\n")
    try:
        result = json.loads(lines[-1])
    except json.JSONDecodeError:
        return [], {"reached": False, "end_reason": "bad_json", "min_clearance_m": -1,
                    "avg_speed_kmh": 0, "collisions": 1}

    if trace_path:
        r2 = subprocess.run([VM, f"cat ~/ardu-sim/{trace_path}"], capture_output=True)
        os.makedirs(os.path.dirname(trace_path), exist_ok=True)
        with open(trace_path, "wb") as f:
            f.write(r2.stdout)

    states = []
    if trace_path and os.path.exists(trace_path):
        with open(trace_path) as f:
            for row in csv.DictReader(f):
                dist = [int(x) for x in row["sectors"].split(";")]
                closing_raw = row.get("closing", "")
                closing = [int(x) for x in closing_raw.split(";")] if closing_raw else [V_UNKNOWN] * NSEC
                v = float(row["v"])
                states.append(_normalise_tick(dist, closing, v))

    return states, result


def episode_return(result):
    """Scalar return for an episode: negative on crash, positive on goal."""
    if result.get("end_reason") == "collision":
        return -1.0
    if result.get("reached"):
        clr = result.get("min_clearance_m", 0)
        return 1.0 + min(clr / 2.0, 0.5)
    return -0.5  # timeout or other failure


def policy_gradient_update(net, episodes, lr=3e-4):
    """REINFORCE: shift outputs toward what worked, away from what didn't.

    episodes: list of (states, result, noise_applied)
    noise_applied: (2,) array added to last-layer bias during collection
    """
    if not episodes:
        return 0.0

    returns = np.array([episode_return(r) for _, r, _ in episodes])
    baseline = returns.mean()
    advantages = returns - baseline
    std = np.std(advantages) + 1e-8
    advantages = advantages / std

    # Collect all states and per-state advantages
    all_X, all_push = [], []
    for (states, result, noise), adv in zip(episodes, advantages):
        for s in states:
            all_X.append(s)
            all_push.append(adv * noise / SIGMA)

    X = np.array(all_X)
    push = np.array(all_push)
    N = len(X)
    if N == 0:
        return 0.0

    _, zs, hs = net.forward_cache(X)

    # Move the output logits along the noise that did better than average and against the noise that did worse.
    dl_dz = -push / N

    grads_W, grads_b = [None] * len(net.W), [None] * len(net.b)
    for i in range(len(net.W) - 1, -1, -1):
        grads_W[i] = hs[i].T @ dl_dz
        grads_b[i] = dl_dz.sum(axis=0)
        if i > 0:
            dl_dh = dl_dz @ net.W[i].T
            dl_dz = dl_dh * (zs[i - 1] > 0).astype(np.float64)

    for i in range(len(net.W)):
        grads_W[i] += 1e-4 * net.W[i]
        net.W[i] -= lr * grads_W[i]
        net.b[i] -= lr * grads_b[i]

    return float(np.mean(advantages ** 2))


def add_exploration_noise(net, sigma_speed=SIGMA[0], sigma_margin=SIGMA[1]):
    rng = np.random.default_rng()
    noise = np.array([rng.normal(0, sigma_speed), rng.normal(0, sigma_margin)])
    net.b[-1] = net.b[-1] + noise
    return noise


def rl_finetune(weights_path, rig, scenario, seeds, n_rounds=15, episodes_per_round=3,
                lr=3e-4, verbose=True):
    net = Net.load(weights_path)
    best_net_state = ([W.copy() for W in net.W], [b.copy() for b in net.b])
    best_score = -float("inf")

    os.makedirs("traces/rl", exist_ok=True)

    for rnd in range(n_rounds):
        episodes = []

        for ep in range(episodes_per_round):
            seed = seeds[ep % len(seeds)]
            trace_path = f"traces/rl/rl_r{rnd}_e{ep}.csv"

            noisy_net = Net(weights=([W.copy() for W in net.W], [b.copy() for b in net.b]))
            noise = add_exploration_noise(noisy_net)

            states, result = run_episode(noisy_net, rig, scenario, seed, trace_path)
            ret = episode_return(result)
            episodes.append((states, result, noise))

            reached = result.get("reached", False)
            reason = result.get("end_reason", "?")
            clr = result.get("min_clearance_m", -1)
            if verbose:
                print(f"  round {rnd} ep {ep}: seed={seed} reached={reached} reason={reason} "
                      f"clearance={clr:.3f} return={ret:+.3f} noise=[{noise[0]:+.4f},{noise[1]:+.4f}]",
                      flush=True)

        adv_var = policy_gradient_update(net, episodes, lr=lr)

        # eval without noise
        eval_seed = seeds[0]
        trace_path = f"traces/rl/rl_eval_r{rnd}.csv"
        _, eval_result = run_episode(net, rig, scenario, eval_seed, trace_path)
        eval_ret = episode_return(eval_result)
        reached = eval_result.get("reached", False)
        clr = eval_result.get("min_clearance_m", -1)

        score = eval_ret
        if verbose:
            print(f"Round {rnd}: eval reached={reached} clearance={clr:.3f} "
                  f"return={eval_ret:+.3f} score={score:+.3f} adv_var={adv_var:.4f}",
                  flush=True)

        if score > best_score:
            best_score = score
            best_net_state = ([W.copy() for W in net.W], [b.copy() for b in net.b])
            if verbose:
                print(f"  ** new best score: {best_score:+.3f}", flush=True)

    net.W, net.b = best_net_state
    return net


def _self_check():
    """If the slower episode did better, an update must lower the speed output (and the reverse)."""
    X = list(np.random.default_rng(0).uniform(0, 1, (20, 146)))
    good = {"reached": True, "end_reason": "goal", "min_clearance_m": 1.0}
    bad = {"reached": False, "end_reason": "collision"}
    for sign in (-1, 1):
        net = Net(); before = net.forward(np.array(X)).mean(axis=0)
        noise = np.array([0.05, 0.3]) * sign
        policy_gradient_update(net, [(X, good, noise), (X, bad, -noise)], lr=1e-3)
        moved = net.forward(np.array(X)).mean(axis=0) - before
        assert (moved * sign > 0).all(), (sign, moved)
    print("rl update direction OK")


if __name__ == "__main__":
    if "--check" in sys.argv:
        _self_check(); sys.exit(0)
    import argparse
    p = argparse.ArgumentParser()
    p.add_argument("--weights", default="learn/weights_v2.json")
    p.add_argument("--rig", default="A")
    p.add_argument("--scenario", default="chicane")
    p.add_argument("--rounds", type=int, default=15)
    p.add_argument("--episodes-per-round", type=int, default=3)
    p.add_argument("--lr", type=float, default=3e-4)
    p.add_argument("--seeds", default="0,1,2")
    a = p.parse_args()

    seeds = [int(s) for s in a.seeds.split(",")]
    print(f"RL fine-tuning: rig={a.rig} scenario={a.scenario} rounds={a.rounds} "
          f"eps/round={a.episodes_per_round} lr={a.lr} seeds={seeds}", flush=True)

    net = rl_finetune(a.weights, a.rig, a.scenario, seeds,
                      n_rounds=a.rounds, episodes_per_round=a.episodes_per_round,
                      lr=a.lr)

    out_path = os.path.join(os.path.dirname(a.weights), "weights_rl.json")
    net.save(out_path)
    print(f"Saved RL-finetuned weights to {out_path}")
