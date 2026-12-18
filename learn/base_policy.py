"""Deterministic braking policy: the three-channel perception record -> one target speed per tick.

This is the base policy the learner specified: it exists to be safe, to be inspectable, and to generate the
trials a network can later be trained on and judged against. It makes exactly the four decisions the cart
was specified to make, and nothing else:

    is it moving?            closing speed vs our own speed (the radars measure this)
    how wide is it?          span of adjacent sectors returning a similar range
    go round or stay behind? the state machine
    is anyone oncoming?      returns in the oncoming lane that are closing faster than we are

It never reads obstacle ground truth. Its only inputs are the rig record, our own speed, and the lane width.
Every threshold comes from rules/hug.pl via learn.constants, so the policy and the rules that grade it cannot
drift apart.

Self-check: ~/cart-asset/venv/bin/python learn/base_policy.py
"""
import math, os, sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from constants import C

NSEC = 72
UNKNOWN, CLEAR = 65535, 10001          # perception/rigs.py distance sentinels
H_UNKNOWN, V_UNKNOWN = -1, -32768      # height / closing sentinels
CRUISE = 3.5                           # m/s, matches rover.parm CRUISE_SPEED
SAME_RANGE_M = 1.0                     # two adjacent sectors belong to one thing if within this in range


def _bearing_span(i):
    """(start, end) bearing of sector i in radians, clockwise from straight ahead."""
    return math.radians(i * 5), math.radians(i * 5 + 5)


def lateral_of(i, d):
    """Smallest lateral offset a return in sector i at range d could have (+ = right).

    The sector is a 5 deg wedge, 8.7 m across at 100 m. Taking the centre bearing would place a return
    that is dead ahead at 48 m 2.09 m "sideways" and the cart would ignore it. Mirrors in_my_lane/3.
    """
    a1, a2 = _bearing_span(i)
    l1, l2 = d * math.sin(a1), d * math.sin(a2)
    if l1 * l2 <= 0.0:
        return 0.0
    return l1 if abs(l1) < abs(l2) else l2


def in_my_lane(i, d, lane_width=None):
    w = C["lane_width"] if lane_width is None else lane_width
    return abs(lateral_of(i, d)) <= w / 2


def lateral_range(i, d):
    """(lowest, highest) lateral offset a return in sector i at range d could have.

    Needed where the question is "could any part of this wedge be in <some band>", which the single
    nearest-to-centre value cannot answer: sector 0's minimum lateral is 0, yet at 48 m the wedge also
    reaches 4.2 m out, well into the oncoming lane.
    """
    a1, a2 = _bearing_span(i)
    vals = [d * math.sin(a1), d * math.sin(a2)]
    for extreme in (math.pi / 2, 3 * math.pi / 2):      # sin peaks inside the wedge
        if a1 <= extreme <= a2:
            vals.append(d * math.sin(extreme))
    return min(vals), max(vals)


def in_oncoming_lane(i, d):
    """Left-hand drive: the oncoming lane sits to our RIGHT, from our lane edge out one lane width.
    True when any part of the wedge falls in that band."""
    lo, hi = lateral_range(i, d)
    half = C["lane_width"] / 2
    return hi > half and lo <= half + C["lane_width"]


def is_stationary(closing_m_s, own_speed):
    """A thing is stationary when it closes at exactly the speed we are doing."""
    return abs(closing_m_s - own_speed) <= C["stationary_tol"]


def speed_for_gap(gap):
    """Speed permitted for a given side gap (UK instructor's rule of thumb, via rules/hug.pl).

    1 m of room is the normal gap and allows full speed; 0.5 m means 10 mph; anything tighter is a
    squeeze and means walking pace. This is the coupling the 1.42 m margin trial was missing: it
    narrowed the gap without slowing for it, and collided.
    """
    if gap >= C["hug_gap"]:
        return C["speed_gap_1m"]
    if gap >= C["tight_gap"]:
        return C["speed_gap_tight"]
    return C["speed_gap_squeeze"]


def gap_if_passing(target):
    """The side gap the cart will have if it passes `target` at the margin it is actually holding.

    Uses the measured width, so a wide thing in a narrow lane yields a small gap and the speed
    tiers bite automatically.
    """
    if target is None:
        return None
    rng, _closing, width_m, _sector = target
    room = C["lane_width"] / 2 + C["lane_width"] - C["cart_half"]   # how far right the cart's centre may sit
    return max(0.0, room - width_m / 2)


def safe_speed(d):
    """Fastest we may go at range d and still stop holdback_m short of it."""
    free = d - C["holdback_m"]
    if free <= 0:
        return 0.0
    a, r = C["design_decel"], C["reaction_s"]
    return max(0.0, -a * r + math.sqrt(a * a * r * r + 2 * a * free))


def width_of(rec, i):
    """Width in metres of the thing occupying sector i, by walking outwards while the range stays similar.

    No classification and no tracking: this is extent, not identity.
    """
    dist = rec["dist"]
    if dist[i] >= CLEAR:
        return 0.0
    d0, lo, hi = dist[i], i, i
    while dist[(lo - 1) % NSEC] < CLEAR and abs(dist[(lo - 1) % NSEC] - d0) <= SAME_RANGE_M * 100:
        lo -= 1
        if i - lo > NSEC // 2:
            break
    while dist[(hi + 1) % NSEC] < CLEAR and abs(dist[(hi + 1) % NSEC] - d0) <= SAME_RANGE_M * 100:
        hi += 1
        if hi - i > NSEC // 2:
            break
    return (hi - lo + 1) * math.radians(5) * (d0 / 100.0)


def in_my_path(i, d):
    """Is a return in the corridor the CART occupies, rather than merely somewhere in the lane?

    The lane is 3.35 m wide; the cart is 1.2 m. A thing 1.63 m to the side is inside the lane and still
    a metre clear of the cart's flank - it needs clearance, not braking. Using the lane for this froze
    the cart 3 m from roadside clutter (2026-11-20). The corridor is the cart's own half-width plus the
    safety floor, so anything that would come closer than the floor counts, and nothing else does.
    """
    half = C["cart_half"] + C["safety_floor"]
    lo, hi = lateral_range(i, d)
    return lo <= half and hi >= -half


def nearest_in_lane(rec, own_speed):
    """(range_m, closing_m_s, width_m, sector) of the nearest return in the cart's path, or None."""
    best = None
    for i in range(NSEC):
        d = rec["dist"][i]
        if d >= CLEAR:
            continue
        dm = d / 100.0
        if not in_my_path(i, dm):
            continue
        if best is None or dm < best[0]:
            v = rec["closing"][i]
            best = (dm, None if v == V_UNKNOWN else v / 100.0, width_of(rec, i), i)
    return best


RADAR_HALF_FOV_DEG = 15.0          # perception/rigs.py: each radar is a 30 deg cone
RADAR_SECTORS = [i for i in range(NSEC)                             # sectors whose wedge overlaps the cone
                 if i * 5 < RADAR_HALF_FOV_DEG or i * 5 + 5 > 360 - RADAR_HALF_FOV_DEG]


def oncoming_clear(rec, own_speed):
    """True when nothing in the oncoming lane ahead is closing faster than our own speed.

    Only the FORWARD RADAR CONE is consulted, and that is not a shortcut - it is where oncoming traffic is.
    A vehicle approaching head-on appears at a small bearing off the nose and stays there as it closes;
    something at 30 deg and 3 m is beside the cart, not coming at it.

    This matters because closing speed is measured by the radars alone, which cover 30 deg at the front and
    30 deg at the back - 60 of 360 degrees. Every other bearing reports V_UNKNOWN by construction. Treating
    unknown as "might be oncoming" therefore deadlocks the cart against any roadside clutter: measured
    2026-11-20, it stopped 3 m from an object at 30 deg and never moved again.

    Inside the cone, unknown is still NOT clear - there the sensor should have an answer, so not having one
    is a real reason to wait.
    """
    for i in RADAR_SECTORS:
        d = rec["dist"][i]
        if d >= CLEAR:
            continue
        dm = d / 100.0
        if not in_oncoming_lane(i, dm):
            continue
        v = rec["closing"][i]
        if v == V_UNKNOWN:
            return False
        if v / 100.0 > own_speed + C["stationary_tol"]:
            return False
    return True


def fits_beside(width_m, rng):
    """Can the cart pass this thing at the hug margin without leaving the road?"""
    needed = width_m / 2 + C["margin"] + C["cart_half"]
    return needed <= C["lane_width"] / 2 + C["lane_width"]


def path_clear(rec, own_speed, target):
    """True = definitely passable, False = definitely not, None = cannot tell yet.

    Width from sectors is bounded, not exact: a thing filling N sectors is at most N arcs wide and at
    least N-1. At 80 m one 5 deg arc is 7 m, so a single-sector return there could be a trash can or a
    truck. Claiming either would be a lie, so we return None and the cart keeps approaching (and keeps
    its stop achievable) until the geometry resolves - about 69 m for this road, inside the 100 m
    decide range and outside the 60 m commit point.
    """
    if target is None:
        return True
    rng, _, width_m, sector = target
    arc = math.radians(5) * rng
    if not oncoming_clear(rec, own_speed):
        return False
    if fits_beside(width_m, rng):                   # even the upper bound fits
        return True
    if not fits_beside(max(0.0, width_m - arc), rng):   # even the lower bound does not
        return False
    return None


def state(rec, own_speed):
    """One of cruise / deciding / going_round / holding, plus the target it refers to."""
    t = nearest_in_lane(rec, own_speed)
    if t is None or t[0] > C["decide_range_m"]:
        return "cruise", t
    rng, closing, _, _ = t
    if closing is not None and not is_stationary(closing, own_speed) and closing > own_speed:
        return "holding", t                          # something is approaching us: never go round it
    clear = path_clear(rec, own_speed, t)
    if clear is False:
        return "holding", t
    if clear is None or rng > C["slow_range_m"]:     # unresolved, or not yet at the commit point
        return "deciding", t
    return "going_round", t


def target_speed(rec, own_speed, cruise=CRUISE):
    """The speed command for this tick, and why."""
    st, t = state(rec, own_speed)
    if st == "cruise":
        return cruise, st
    # Every other state caps at the stop envelope, INCLUDING going_round. The guarantee is "I can always
    # stop one car length short of whatever is in my lane"; dropping it while steering past is what the
    # 1.42 m margin trial did, and it collided. As BendyRuler steers out, the obstacle leaves our in-lane
    # sectors on its own and the cap lifts - the envelope relaxes because the geometry changed, not because
    # the policy stopped checking.
    #
    # Two caps apply and the lower wins:
    #   safe_speed(range)  - can I still stop one car length short of it?
    #   speed_for_gap(gap) - am I slow enough for how close I am going to pass?
    # The 1.42 m margin trial had only the first, narrowed the gap without slowing for it, and collided.
    caps = [cruise, safe_speed(t[0])]
    gap = gap_if_passing(t)
    if gap is not None and st in ("deciding", "going_round"):
        caps.append(speed_for_gap(gap))
    # ...except once the pass is COMMITTED (hug.pl committed/3): inside the commit band, against
    # something that is not coming at us, the envelope is dropped and the gap speed alone governs.
    # Keeping both is a cart arguing with itself - on the chicane the envelope braked it to 0.65 m/s
    # while BendyRuler was steering round, and with a 2.9 m turning radius it had no authority left
    # to finish the turn and ground into the can. Committed means committed.
    if st == "going_round" and t[0] <= C["commit_far"] and gap is not None:
        caps = [cruise, speed_for_gap(gap)]
        st = "committed"
    return min(caps), st


# Hold time for the brake ratchet, seconds. The policy is otherwise stateless: it recomputes from the
# current record every tick. That failed on the chicane - a can at +0.8 m seen at 2.6 m / 20 deg has a
# wedge spanning 0.89-1.10 m against the 0.9 m path corridor, so it flickered in and out of the path.
# One tick with it out commanded full cruise 2 m short of the can, and the cart hit it. Dropouts are
# normal here (cameras fire every 4th tick, radar returns are sparse up close), so a brake command has
# to outlive the measurement that caused it.
RATCHET_HOLD_S = 2.0


class Ratchet:
    """target_speed, but a cut in the command is held for RATCHET_HOLD_S before it may rise again.

    Minimal memory: one speed and one deadline. It does not track objects or identify anything - it
    only refuses to forget that it was braking.
    """

    def __init__(self, hold_s=RATCHET_HOLD_S):
        self.hold_s = hold_s
        self.held = None
        self.until = 0.0

    def target_speed(self, rec, own_speed, t, cruise=CRUISE):
        want, st = target_speed(rec, own_speed, cruise)
        if self.held is None or want <= self.held:
            self.held, self.until = want, t + self.hold_s
            return want, st
        if t < self.until:
            return self.held, st + "+held"
        self.held, self.until = want, t + self.hold_s
        return want, st


# Lower-bound width above which a thing cannot be a roadside prop (the can is 0.64 m) and BendyRuler
# cannot get round it inside the road (car_then_can 2026-12-13: it steered at 5 m and hit the car).
BLOCK_W = 1.2


def lane_blocked(rec, own_speed):
    """The in-path target if it is wide, not coming at us, and dead ahead of the cart's body, else None.

    Dead ahead = some part of the wedge sits within cart_half of our centreline, so driving on means
    contact. When BendyRuler is already swinging out (parked_car) the target slides off-centre first
    and this stays None.
    """
    t = nearest_in_lane(rec, own_speed)
    if t is None:
        return None
    rng, closing, width_m, i = t
    if NSEC // 4 <= i < 3 * NSEC // 4:
        return None                                   # behind us: already passed
    if closing is not None and closing > own_speed + C["stationary_tol"]:
        return None                                   # oncoming: state() already holds for it
    if width_m - math.radians(5) * rng < BLOCK_W or abs(lateral_of(i, rng)) >= C["cart_half"]:
        return None
    return t


class BlockedLane:
    """Full stop short of a blocked lane, latched until the lane clears.

    Caps at the stop envelope safe_speed(range), so the cart halts holdback_m short in its own lane.
    Once halted it stays at 0 until no wide thing is in the path at all: an Ackermann cart at rest
    cannot steer out, so the off-centre test must not release it.
    """

    def __init__(self):
        self.stopped = False

    def cap(self, rec, own_speed):
        if self.stopped:
            t = nearest_in_lane(rec, own_speed)
            if t is not None and t[2] - math.radians(5) * t[0] >= BLOCK_W:
                return 0.0, "blocked+stopped"
            self.stopped = False                      # lane clear: resume
        t = lane_blocked(rec, own_speed)
        if t is None:
            return None, ""
        v = safe_speed(t[0])
        self.stopped = v <= 0.05
        return v, "blocked"


# ---------- self-check ----------
def _rec(pairs, closing=None, n=NSEC):
    r = {"dist": [CLEAR] * n, "height": [H_UNKNOWN] * n, "closing": [V_UNKNOWN] * n}
    for i, dm in pairs:
        r["dist"][i] = int(dm * 100)
        if closing is not None:
            r["closing"][i] = int(closing * 100)
    return r


if __name__ == "__main__":
    # the envelope agrees with the Prolog rule it was generated from
    assert abs(safe_speed(C["holdback_m"])) < 1e-9
    assert safe_speed(2.0) == 0.0
    assert safe_speed(60.0) > 3.5
    assert safe_speed(10.0) < safe_speed(20.0) < safe_speed(40.0)

    # a sector's wedge counts even when its centre bearing does not
    assert abs(48.0 * math.sin(math.radians(2.5))) > C["lane_width"] / 2
    assert in_my_lane(0, 48.0) and lateral_of(0, 48.0) == 0.0
    assert not in_my_lane(6, 48.0)

    # the oncoming lane is on our right under left-hand drive. At 48 m it spans bearings 2.0-6.0 deg,
    # so sectors 0 (0-5) and 1 (5-10) overlap it and anything further round does not.
    assert in_oncoming_lane(0, 48.0) and in_oncoming_lane(1, 48.0)
    assert not in_oncoming_lane(4, 48.0)          # 20-25 deg = 16 m sideways
    assert not in_oncoming_lane(36, 48.0)         # directly behind
    lo, hi = lateral_range(0, 48.0)
    assert abs(lo) < 1e-9 and abs(hi - 4.18) < 0.02, (lo, hi)

    # stationary = closes at our own speed
    assert is_stationary(3.45, 3.44) and not is_stationary(7.0, 3.4)

    # width: one sector at 10 m is ~0.87 m, three adjacent are ~2.6 m
    w1 = width_of(_rec([(0, 10.0)]), 0)
    w3 = width_of(_rec([(71, 10.0), (0, 10.0), (1, 10.0)]), 0)
    assert abs(w1 - 0.873) < 0.01, w1
    assert abs(w3 - 2.618) < 0.01, w3
    # a neighbour at a very different range is a different thing
    w2 = width_of(_rec([(0, 10.0), (1, 40.0)]), 0)
    assert abs(w2 - 0.873) < 0.01, w2

    # states
    far = _rec([(0, 120.0)], closing=3.4)
    assert state(far, 3.4)[0] == "cruise"
    mid = _rec([(0, 80.0)], closing=3.4)
    assert state(mid, 3.4)[0] == "deciding"
    near = _rec([(0, 40.0)], closing=3.4)
    assert state(near, 3.4)[0] == "going_round"
    coming = _rec([(0, 40.0)], closing=9.0)
    assert state(coming, 3.4)[0] == "holding"

    # an unmeasured return in the oncoming lane blocks the pass: unknown is not clear
    blocked = _rec([(0, 40.0)], closing=3.4)
    # at 40 m the oncoming lane spans bearings 2.4-7.2 deg, i.e. sectors 0 and 1 - inside the radar cone
    blocked["dist"][1] = 4000           # a return in the oncoming lane with no measured speed
    assert state(blocked, 3.4)[0] == "holding"

    # every non-cruise state obeys the envelope
    v, st = target_speed(_rec([(0, 20.0)], closing=3.4), 3.4)
    assert st == "going_round" and abs(v - min(CRUISE, safe_speed(20.0))) < 1e-9, (v, st)
    v, st = target_speed(blocked, 3.4)
    assert st == "holding" and abs(v - min(CRUISE, safe_speed(40.0))) < 1e-9
    v, st = target_speed(far, 3.4)
    assert st == "cruise" and v == CRUISE

    # At the holdback line with NO way past, the command is a full stop. (With a way past it is a
    # committed pass instead - that is the point of committed/3. The old version of this check
    # asserted a stop "whatever the state thinks", which is exactly the contradiction that ground
    # the cart into the chicane can: committed to go round, and braked to zero at the same time.)
    wall = _rec([(i, C["holdback_m"]) for i in range(0, 12)], closing=0.1)   # 0-60 deg: no gap
    wall["dist"][71] = int(C["holdback_m"] * 100)
    v, st = target_speed(wall, 0.1)
    assert v == 0.0 and st != "committed", (v, st)

    # the obstacle leaving our in-lane sectors is what lifts the cap, not the policy relaxing
    beside = _rec([(14, 2.0)], closing=0.0)          # 70-75 deg: abeam, not in our lane
    v, st = target_speed(beside, 3.4)
    assert st == "cruise" and v == CRUISE, (v, st)

    # --- the UK instructor's speed/clearance coupling ---
    assert speed_for_gap(1.2) == C["speed_gap_1m"]
    assert speed_for_gap(0.7) == C["speed_gap_tight"]
    assert speed_for_gap(0.2) == C["speed_gap_squeeze"]
    assert speed_for_gap(1.2) > speed_for_gap(0.7) > speed_for_gap(0.2)

    # a narrow thing leaves a wide gap; a parked car leaves a tight one, and the speed follows
    can = (40.0, 3.4, 0.64, 0)
    car = (40.0, 3.4, 1.84, 0)
    g_can, g_car = gap_if_passing(can), gap_if_passing(car)
    assert g_can > g_car, (g_can, g_car)
    assert speed_for_gap(g_can) >= speed_for_gap(g_car)

    # --- the deadlock that froze chicane s0 on 2026-11-20 ---
    # radar coverage is the forward and rear cones only; everything else reports V_UNKNOWN always
    assert 0 in RADAR_SECTORS and 71 in RADAR_SECTORS, RADAR_SECTORS
    assert 6 not in RADAR_SECTORS and 18 not in RADAR_SECTORS
    assert len(RADAR_SECTORS) == 6, RADAR_SECTORS          # 30 deg of 360
    # roadside clutter abeam, speed unmeasurable there, must NOT stop the cart
    clutter = _rec([(0, 40.0)], closing=3.4)
    clutter["dist"][6] = 301                                # 30 deg, 3.01 m: exactly what froze it
    assert oncoming_clear(clutter, 3.4)
    v_c, st_c = target_speed(clutter, 3.4)
    assert st_c != "holding" and v_c > 0.0, (v_c, st_c)
    # but an unmeasured return INSIDE the cone still blocks: there the sensor should have an answer
    assert not oncoming_clear(blocked, 3.4)
    # the corridor is the cart, not the lane: a return 1.63 m abeam is in the lane but not in the path
    assert in_my_lane(6, 3.01) and not in_my_path(6, 3.01)
    assert in_my_path(0, 40.0)                              # dead ahead is always in the path
    assert nearest_in_lane(clutter, 3.4)[0] == 40.0         # the can, not the clutter

    # a very wide obstacle must drag the commanded speed below cruise even far out
    wide = _rec([(0, 40.0)], closing=3.4)
    v_wide, st_wide = target_speed(wide, 3.4)
    assert st_wide in ("deciding", "going_round")
    assert v_wide <= min(CRUISE, safe_speed(40.0)) + 1e-9

    # commitment: inside the commit band the envelope no longer caps a pass
    close = _rec([(0, C["commit_far"] - 1.0)], closing=3.4)
    v_com, st_com = target_speed(close, 3.4)
    assert st_com == "committed", st_com
    assert v_com > safe_speed(C["commit_far"] - 1.0) + 0.5, (v_com,)   # the envelope was dropped
    assert v_com >= C["speed_gap_squeeze"]                              # but the gap speed still binds
    # just outside the band the envelope still applies
    far = _rec([(0, C["commit_far"] + 2.0)], closing=3.4)
    v_far, st_far = target_speed(far, 3.4)
    assert st_far != "committed"
    assert v_far <= safe_speed(C["commit_far"] + 2.0) + 1e-9

    # the ratchet: a dropout must not release the brake for RATCHET_HOLD_S
    # closing 9.0 against own 3.4 = coming at us, so this is a hold, not a committed pass
    near = _rec([(0, 5.0)], closing=9.0)                    # in the path, forces a hard cut
    gone = _rec([], closing=None)                           # nothing measured at all -> cruise
    r = Ratchet(hold_s=2.0)
    v_near, _ = r.target_speed(near, 3.4, 10.0)
    assert v_near < 1.0, v_near
    v_hold, st_hold = r.target_speed(gone, 3.4, 11.0)        # 1 s later, obstacle dropped out
    assert v_hold == v_near and st_hold.endswith("+held"), (v_hold, st_hold)
    v_free, st_free = r.target_speed(gone, 3.4, 12.5)        # 2.5 s later the hold has expired
    assert v_free == CRUISE and st_free == "cruise", (v_free, st_free)
    # a cut is always taken at once, even inside a hold
    r2 = Ratchet(hold_s=2.0)
    r2.target_speed(gone, 3.4, 0.0)
    assert r2.target_speed(near, 3.4, 0.5)[0] < 1.0

    # blocked lane: a wide thing dead ahead -> envelope stop, latched until the path is clear
    carwall = _rec([(71, 8.0), (0, 8.0), (1, 8.0), (70, 8.0)])     # ~2.8 m wide, straddling the centre
    assert lane_blocked(carwall, 2.0) is not None
    assert lane_blocked(_rec([(0, 8.0)]), 2.0) is None              # one sector: could be a can
    bl = BlockedLane()
    assert bl.cap(carwall, 2.0)[0] == safe_speed(8.0) and not bl.stopped
    stop = _rec([(i, 4.4) for i in (69, 70, 71, 0, 1, 2)])
    assert bl.cap(stop, 0.0) == (0.0, "blocked") and bl.stopped
    assert bl.cap(stop, 0.0) == (0.0, "blocked+stopped")
    assert bl.cap(_rec([]), 0.0) == (None, "") and not bl.stopped   # lane clears -> resume

    print("base_policy self-check ok (%d constants from rules/hug.pl)" % len(C))
