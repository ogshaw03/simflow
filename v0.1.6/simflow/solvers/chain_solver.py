# -*- coding: utf-8 -*-
"""Coupled chain solver (Chain Mode).

Pure Python, deterministic, no Maya dependency.

The chain is an articulated system of rigid segments solved *together* every
sub step, so a child pulls back on its parent (the old one-way chain let every
segment be driven by the previous one at the same natural frequency, which
amplified the motion towards the tip without bound).

Model
-----
Segment ``i`` (one controller) has a world orientation ``q_i`` and angular
velocity ``w_i``.  Its pivot is fixed in the parent segment::

    P_0 = animated pivot of the first controller (kinematic)
    P_i = P_{i-1} + q_{i-1} * o_i            o_i = animated offset in the parent frame

A point mass ``m_i`` sits at ``T_i = P_i + q_i * tip_i * L_i`` (``Pendulum
Length`` along the aim axis, or up to the next controller with auto length).
Mass velocities depend on all angular velocities up the chain::

    v_j = v_0 + sum_{i<j} w_i x (P_{i+1} - P_i) + w_j x (T_j - P_j)

which gives the mass matrix ``M(q)`` (3N x 3N).  Generalised forces:

* gravity and the inertial pseudo force of the accelerating root pivot on
  every mass, plus the centripetal terms;
* a joint spring ``tau = k_i * log(q_i^target * q_i^-1)`` and a joint damper
  ``-c_i (w_i - w_i^target)``, applied to segment ``i`` and with the opposite
  sign to its parent (action / reaction).  ``q_i^target = q_{i-1} * L_i``
  (animated local rotation on the *simulated* parent).

``k_i = I * omega_i^2`` where ``I`` is the inertia of the whole chain about
the root pivot (first frame).  Damping is a ratio per joint:
``c_i = 2 zeta_i w_i I_i`` with ``I_i`` the inertia of everything below joint
``i`` and ``w_i`` that joint's own frequency (spring + gravity of the part
below), so light tip joints are not over-damped.  With equal
settings every joint is equally stiff, like a uniform rod: the chain bends
most at the root and the tip follows smoothly, and Stiffness keeps its
meaning (natural frequency of the whole chain swinging rigidly about the
root).  A single segment chain is the single controller Spring model.  A
twist inertia ``m L^2`` about each segment's own axis keeps ``M`` regular.

Joint springs / dampers are integrated implicitly (linearised in the joint
velocity), so the stiff internal modes of short segments cannot blow up;
gravity, the pivot pseudo force and centripetal terms are explicit
(``M + h D^T C' D``) a = f is solved every sub step.  Twist about a segment
axis has no gravity / inertia torque, so it follows the animation through
the joint spring.

Strength blends each segment's *local* rotation (relative to its parent)
between the animation and the simulation, so 0 % on every segment returns the
original animation exactly.
"""
from __future__ import annotations

import math

from ..utils import math_utils as mu
from . import collision as col
from . import overlap
from . import sideways
from .base_solver import BaseSolver, Progress, SolverError, SolverResult
from .spring_solver import MIN_FREQUENCY_HZ, PhysicalParams, _align_sequence

CHAIN_SAFETY = 2.0      # coupled modes can be faster than a single segment
MAX_TURN_PER_STEP = 0.02  # radians a segment may turn in one sub-step (0.2 let a fast whipping tip
#                          gain energy every step: short segments flailed and blew up with low Damping)
SIDE_GAIN_DOWN = 20.0    # 横揺れ抑え: 1/s, fading out while its reference runs through a collider
SIDE_GAIN_UP = 2.0       # 横揺れ抑え: 1/s, fading back in once it does not
SIDE_FROM_ANIM = True    # アニメの側へ逃がす (setting collision_side) can work at all (_side_reference)
SIDE_IN_ROOT = False     # that side kept in the frame of the chain's root (True) or of the collider
KEEP_OUT_TOL =0.05      # 形を保つ: cm of penetration the kept shape may add before it is slid in from the normal pass
KEEP_OUT_STEPS = 40      # 形を保つ: most steps of that sliding in
KEEP_OUT_STEP_DEG = 4.0  # 形を保つ: largest turn of a segment in one step of it
SIDE_GAIN_FULL = 0.999   # 横揺れ抑え: at or above this (never blocked, or back long since) it works as in 0.1.3
SIDE_K_MIN = 1.0e-4      # 横揺れ抑え: below this pull a sub step is left alone (no extra collision pass)
SIDE_VEL_BLOCKED = 1.0   # 横揺れ抑え: part of its slowing of the sideways turning kept while faded out
SIDE_LIFT_EPS = 1.0e-4  # 横揺れ抑え: a pull that lifts the chain by more than this (cm, mass weighted) is dropped
SIDE_VELOCITY = 0.05     # 横揺れ抑え: part of each segment's own horizontal turning speed removed (x strength)
MIN_ZETA = 0.01          # Damping 0 still damps like 1 (see _prepare)
MAX_SUBSTEPS = 4000     # per frame (keeps a pathological input from hanging Maya)
# 振れ幅の上限: a segment turned further from its animated world orientation than
# WALL_START x the limit meets a soft wall (a spring growing with the cube of the
# way into the band, plus damping that takes the whip's energy).  At the limit
# the wall is a spring of WALL_HZ on everything below the joint.
# Tuned on a user's ponytail with a fast head turn (2026-11-18): a late, hard
# wall (from 70 %, 20 Hz, square) stopped the middle of the chain at once and
# the tip flicked on (38 deg in one frame); starting at half the limit, a softer
# cubic spring and 3 x critical damping slow the swing down before the limit
# (largest change per frame 24 deg, no new stops).
WALL_START = 0.5
WALL_HZ = 8.0
WALL_POWER = 3.0
WALL_DAMP = 3.0


def _pivot_acceleration(pos, f, dt):
    """Upper estimate of the root pivot acceleration between frame index f and
    f + 1 (Catmull-Rom interpolation of the sampled positions)."""
    n = len(pos)
    best = 0.0
    for k in (f, f + 1):
        if 1 <= k < n - 1:
            d2 = mu.v_add(mu.v_sub(pos[k + 1], mu.v_scale(pos[k], 2.0)), pos[k - 1])
            best = max(best, mu.v_length(d2))
    # Catmull-Rom can overshoot the finite difference (up to ~3x on a step)
    return 3.0 * best / (dt * dt)


LIMP_STIFFNESS = 1.0     # 形を保つ: a hanging bundle's joint this soft (UI 硬さ) hangs by gravity
CURL_DAMP = 0.5          # 形を保つ: the curl pass is damped at least this x critical
TWIST_HZ = 1.0           # the twist of a joint without spring enough returns to the animation at this rate (1/s / 2 pi)
CURL_NEAR = 1.0       # 形を保つ: a curl centre nearer its pivot than the sagged one's turns slowly
CLOTH_CARRY = 2.0       # 布の当たり: a push may speed a chain up to this x the pushing collider's speed
CLOTH_PIVOT = 1.0        # ... or the chain root's own speed (else the user's skirt shook a little more: 107 -> 124)
OVERLAP_TARGETS_OUT = True  # オーバーラップ: the pose followed is the animation pushed out of the colliders オーバーラップ: the pose followed is the animation pushed out of the colliders
OVERSHOOT_CAP = math.radians(45.0)  # オーバーシュート: a joint turned at most this by it (no 曲がりの上限)
# 布の当たり: two chains parted round a collider that moves with their roots
# (hair parted over the head) are no cloth across it (_Linker._parted)
CLOTH_PARTED = True
PARTED_DEPTH = 0.5       # the animated cloth comes this near the collider's core (x its radius) ...
PARTED_SHARE = 0.5       # ... in more than this part of the frames
PARTED_MOVE = 0.25       # the collider moves less than this x its radius as seen from the root
PARTED_SPREAD = 1.75     # the chains open to this x the distance of their roots (parallel ones are a cloth)
PARTED_FRAMES = 60       # looked at on about this many frames
CLOTH_ROOT_EXCUSE = True # 布の当たり: roots inside a collider -> only the tip edge is kept out at the top level
LINK_RATE = 20.0        # "横のつながり" s (below 100): fraction s of the over-stretch is removed per 1/20 s
LINK_NEAR = 1.5          # chains whose roots are within 1.5 x the nearest root distance are neighbours
LINK_BRIDGE = 2.0        # separate sets of linked chains are joined when their roots are at most this x the longest link apart
LINK_BRIDGE_MOVE = 0.25  # ... and their roots keep that distance within this fraction over the animation


def find_links(roots, tracks=None):
    """Neighbouring chains from their root pivots: every chain is linked to
    its nearest chain and to the nearest one on the OTHER side, when that is
    about as near (a row of chains -> A-B, B-C; a skirt ring -> a closed
    ring; never across a chain in between).

    Chains of a dense bundle (the user's hair: 29 chains) fell into separate
    sets that were not linked to each other and swung apart.  The sets are
    then joined at their nearest roots, nearest gap first, when the gap is no
    longer than the longest link made above (x LINK_BRIDGE); sets further
    apart (two sleeves in one swing group) stay apart.

    ``tracks``: every chain's root pivot per frame.  Two sets whose roots move
    apart or together in the animation (by more than LINK_BRIDGE_MOVE x their
    distance) are separate things and are not joined: the user's kimono
    sleeve (two sets of 3 chains, 15 cm apart on the first frame, 95 cm at the
    tips later) was tied into one cloth that caught on the thigh and held the
    sleeve up against gravity.  Returns sorted (a, b) pairs."""
    pairs = _neighbour_links(roots)
    if LINK_BRIDGE <= 0.0 or not pairs:
        return pairs
    return _bridge_links(roots, pairs, tracks)


def _moves_apart(tracks, i, j, d0):
    """The roots of chains i / j change their distance by more than
    LINK_BRIDGE_MOVE x ``d0`` over the frames."""
    if not tracks:
        return False
    lim = LINK_BRIDGE_MOVE * d0
    for p, q in zip(tracks[i], tracks[j]):
        if abs(mu.v_length(mu.v_sub(p, q)) - d0) > lim:
            return True
    return False


def _bridge_links(roots, pairs, tracks=None):
    n = len(roots)
    up = list(range(n))

    def top(i):
        while up[i] != i:
            up[i] = up[up[i]]
            i = up[i]
        return i

    for a, b in pairs:
        up[top(a)] = top(b)
    reach = LINK_BRIDGE * max(mu.v_length(mu.v_sub(roots[a], roots[b])) for a, b in pairs) + 1.0e-9
    gaps = sorted((mu.v_length(mu.v_sub(roots[i], roots[j])), i, j)
                  for i in range(n) for j in range(i + 1, n))
    out = set(pairs)
    for d, i, j in gaps:            # nearest first (Kruskal): one bridge per two sets
        if d > reach:
            break
        if d < 1.0e-6:              # same root: not neighbours (as above)
            continue
        a, b = top(i), top(j)
        if a != b and not _moves_apart(tracks, i, j, d):
            out.add((i, j))
            up[a] = b
    return sorted(out)


def _neighbour_links(roots):
    pairs = set()
    n = len(roots)
    for i in range(n):
        d = sorted((mu.v_length(mu.v_sub(roots[i], roots[j])), j) for j in range(n) if j != i)
        if not d or d[0][0] < 1.0e-6:
            continue
        near, first = d[0]
        pairs.add((min(i, first), max(i, first)))
        u = mu.v_scale(mu.v_sub(roots[first], roots[i]), 1.0 / near)
        for dist, j in d[1:]:
            if dist > near * LINK_NEAR + 1.0e-9:
                break
            if mu.v_dot(u, mu.v_sub(roots[j], roots[i])) < 0.0:
                pairs.add((min(i, j), max(i, j)))
                break
    return sorted(pairs)


# ---------------------------------------------------------------------------
# 横のつながり on chains that hang from a simulated chain (thin bundles of a
# ponytail): they take the swing of the chain they hang from
# ---------------------------------------------------------------------------
def follow_segments(arcs, lengths, start):
    """For a chain hanging from a solved chain: which segment of the solved
    chain each of its segments lies beside, by the length along the hair.
    ``arcs``: length from the solved chain's root to each of its pivots,
    ``start``: that length at the hanging chain's root, ``lengths``: the
    hanging chain's segment lengths.  The middle of every segment is taken;
    past the end, the last segment."""
    out = []
    s = start
    for L in lengths:
        mid = s + 0.5 * L
        i = 0
        while i + 1 < len(arcs) and arcs[i + 1] <= mid:
            i += 1
        out.append(i)
        s += L
    return out


def follow_rotations(raws, ins, beside, weight):
    """横のつながり on a chain that hangs from a solved chain: every joint
    keeps the angle to the segment of the solved chain beside it that it has
    on the first frame (its own settled / animated start), plus how that
    angle changes in the animation, i.e. from there on it turns exactly like
    that segment.  ``beside[j]``: (result, animation) world rotations per
    frame of that segment, with the joint's animated world rotations: (Q, S,
    T); None = keep the joint's own result.  ``weight`` 1 = exactly (the
    chains move as one), 0 = the chain's own result.  ``raws``: the chain's
    SolverResults (changed in place), ``ins``: its SolverInputs (the pivots
    follow the root through the animated offsets)."""
    if weight <= 0.0:
        return
    n = len(raws)
    start = []
    for j in range(n):
        if beside[j] is None:
            start.append(None)
            continue
        Q, S, T = beside[j]
        # the joint relative to the segment: own result on frame 0 vs the animation
        own0 = mu.q_mul(mu.q_conj(Q[0]), raws[j].rot[0])
        start.append(mu.q_mul(own0, mu.q_conj(mu.q_mul(mu.q_conj(S[0]), T[0]))))
    for f in range(len(raws[0].rot)):
        for j in range(n):
            own = raws[j].rot[f]
            if beside[j] is not None:
                Q, S, T = beside[j]
                rel = mu.q_mul(start[j], mu.q_mul(mu.q_conj(S[f]), T[f]))
                q = mu.q_align(mu.q_mul(Q[f], rel), own)
                if weight < 1.0:
                    q = mu.q_slerp(own, q, weight)
                q = mu.q_normalize(q)
                if f > 0:
                    q = mu.q_align(q, raws[j].rot[f - 1])
                raws[j].rot[f] = q
            if j > 0:
                off = mu.q_rotate(mu.q_conj(ins[j - 1].orig_rot[f]), mu.v_sub(ins[j].orig_pos[f], ins[j - 1].orig_pos[f]))
                raws[j].pos[f] = mu.v_add(raws[j - 1].pos[f], mu.q_rotate(raws[j - 1].rot[f], off))


def delay_rotations(raws, ins, delay):
    """タイミングのずれ: the chain's swing comes ``delay`` frames later
    (negative = earlier) while the animation itself stays where it is.  The
    swing of every joint is its result relative to the animated pose, taken
    joint by joint down the chain (the root: relative to its own animated
    orientation, which already rides on a simulated parent); that relative
    turn is read ``delay`` frames earlier (between frames: slerp; before the
    first / after the last frame: the first / last value) and put back on
    the animation of this frame.  ``raws`` (SolverResults) are changed in
    place, the pivots follow the root through the animated offsets."""
    if not raws or abs(delay) < 1.0e-9:
        return
    n = len(raws)
    frames = list(ins[0].frames)
    nf = len(raws[0].rot)

    def anim_rel(j, f):
        if j == 0:
            return ins[0].orig_rot[f]
        return mu.q_mul(mu.q_conj(ins[j - 1].orig_rot[f]), ins[j].orig_rot[f])

    swing = []
    for j in range(n):
        row = []
        for f in range(nf):
            res = raws[j].rot[f] if j == 0 else mu.q_mul(mu.q_conj(raws[j - 1].rot[f]), raws[j].rot[f])
            q = mu.q_mul(mu.q_conj(anim_rel(j, f)), res)
            if row:
                q = mu.q_align(q, row[-1])
            row.append(q)
        swing.append(row)

    def at(row, t):
        if t <= frames[0]:
            return row[0]
        if t >= frames[-1]:
            return row[-1]
        i = 0
        while i + 1 < nf and frames[i + 1] <= t:
            i += 1
        if i + 1 >= nf:
            return row[-1]
        u = (t - frames[i]) / max(1.0e-9, frames[i + 1] - frames[i])
        return mu.q_normalize(mu.q_slerp(row[i], row[i + 1], u))

    prev = [None] * n
    for f in range(nf):
        t = frames[f] - delay
        for j in range(n):
            q = mu.q_mul(anim_rel(j, f), at(swing[j], t))
            if j > 0:
                q = mu.q_mul(raws[j - 1].rot[f], q)
            q = mu.q_normalize(q)
            if prev[j] is not None:
                q = mu.q_align(q, prev[j])
            raws[j].rot[f] = prev[j] = q
            if j > 0:
                off = mu.q_rotate(mu.q_conj(ins[j - 1].orig_rot[f]), mu.v_sub(ins[j].orig_pos[f], ins[j - 1].orig_pos[f]))
                raws[j].pos[f] = mu.v_add(raws[j - 1].pos[f], mu.q_rotate(raws[j - 1].rot[f], off))


class ChainSolver(BaseSolver):
    """``assign`` takes a list of SolverInput (root first), ``configure`` a
    list of SimSettings (one per segment) and ``lengths`` (pendulum length
    per segment).  ``get_result`` returns a list of SolverResult.

    Several chains of one swing group (a sleeve / skirt) can be solved in the
    same sub steps with :meth:`assign_chains` / :meth:`configure_chains`;
    ``link`` (0-100, "横のつながり") then keeps the tips of the same joint of
    neighbouring chains from moving further apart than in the animated pose
    (cloth does not stretch, but it may bunch up).  ``get_result`` is then a
    list (per chain) of lists of SolverResult."""

    name = "chain"

    def __init__(self):
        BaseSolver.__init__(self)
        self._chains = None
        self._settings_chains = None
        self._link = 0.0
        self._links = None
        self._multi = False

    def assign(self, inputs):
        self.assign_chains([inputs])
        self._multi = False

    def assign_chains(self, chains):
        if not chains:
            raise ValueError("ChainSolver needs at least one chain")
        n = len(chains[0][0].frames) if chains[0] else 0
        for inputs in chains:
            if len(inputs) < 1:
                raise ValueError("ChainSolver needs at least one segment")
            for inp in inputs:
                inp.validate()
                if len(inp.frames) != n:
                    raise ValueError("chain inputs must share the same frames")
        self._chains = [list(c) for c in chains]
        self._input = self._chains[0][0]
        self._result = None
        self._multi = True

    def configure(self, settings_list):
        self.configure_chains([settings_list])

    def configure_chains(self, settings_lists, link=0.0):
        if self._chains is not None:
            if len(settings_lists) != len(self._chains) or any(
                    len(s) != len(c) for s, c in zip(settings_lists, self._chains)):
                raise ValueError("one settings object per segment is required")
        self._settings_chains = [list(s) for s in settings_lists]
        self._settings = self._settings_chains[0][0]
        # one value for every chain, or one per chain ("チェーンごとの値":
        # a pair of chains is linked as loosely as the looser of the two)
        if isinstance(link, (list, tuple)):
            self._links = [min(100.0, max(0.0, float(x))) / 100.0 for x in link]
            self._link = max(self._links) if self._links else 0.0
        else:
            self._link = min(100.0, max(0.0, float(link))) / 100.0
            self._links = None
        self._result = None

    def cleanup(self):
        BaseSolver.cleanup(self)
        self._chains = None
        self._settings_chains = None

    # ------------------------------------------------------------------
    def _prepare(self, ins, settings_list):
        """Per chain constants, interpolation and the initial state."""
        r = _Run()
        r.ins = ins
        r.settings_list = settings_list
        N = r.N = len(ins)
        n_frames = r.n_frames = len(ins[0].frames)
        P = r.P = [PhysicalParams(s) for s in settings_list]
        for i, p in enumerate(P):
            if p.length <= 1.0e-6:
                raise SolverError("チェーンでは振り子の長さを 0 より大きくしてください（%s）。" % ins[i].name)
        fps = ins[0].fps
        # オーバーラップ: the spring and the drag of each joint from 遅れ / 戻りの強さ
        r.overlap = bool(getattr(settings_list[0], "overlap", False))
        if r.overlap:
            overlap.apply(P, settings_list, fps)

        # ---- per frame input -----------------------------------------
        orig_rot = r.orig_rot = [_align_sequence(inp.orig_rot) for inp in ins]
        tgt_rot = r.tgt_rot = [_align_sequence(inp.target_rot) for inp in ins]
        orig_pos = r.orig_pos = [list(inp.orig_pos) for inp in ins]
        root_pos = r.root_pos = orig_pos[0]
        root_tgt = tgt_rot[0]
        # local target / original rotation and pivot offset of segment i in
        # the (animated) frame of segment i-1
        loc_tgt = [None] * N
        loc_orig = r.loc_orig = [None] * N
        offs = r.offs = [None] * N
        for i in range(1, N):
            lt, lo, of = [], [], []
            for f in range(n_frames):
                inv_parent = mu.q_conj(orig_rot[i - 1][f])
                lt.append(mu.q_mul(inv_parent, tgt_rot[i][f]))
                lo.append(mu.q_mul(inv_parent, orig_rot[i][f]))
                of.append(mu.q_rotate(inv_parent, mu.v_sub(orig_pos[i][f], orig_pos[i - 1][f])))
            loc_tgt[i] = _align_sequence(lt)
            loc_orig[i] = _align_sequence(lo)
            offs[i] = of
        tips = r.tips = [mu.v_normalize(inp.tip_local, (1.0, 0.0, 0.0)) for inp in ins]
        masses = [p.mass for p in P]
        lengths = r.lengths = [p.length for p in P]
        # たわみ (overlap.sag): only the shape - the overlap's swing is worked out
        # on the chain as animated and the bend is laid on it after (_sag_offsets)
        r.gdir = mu.v_normalize(tuple(settings_list[0].gravity_direction), (0.0, -1.0, 0.0))
        r.sag = overlap.sag(settings_list) if r.overlap else None
        grav = [p.gravity for p in P]
        follow = [p.follow for p in P]
        inertia = [1.0 - x for x in follow]

        def pos_at(arr, f, t):
            return mu.catmull_rom(arr[max(f - 1, 0)], arr[f], arr[f + 1], arr[min(f + 2, n_frames - 1)], t)

        col_frames = ins[0].colliders if any(p.collision for p in P) else None

        def frame_inputs(f, t):
            """Interpolated kinematic input at frame index f + t."""
            if f >= n_frames - 1:
                f, t = n_frames - 2, 1.0
            p0 = pos_at(root_pos, f, t)
            qt0 = mu.q_slerp(root_tgt[f], root_tgt[f + 1], t)
            lt = [None] + [mu.q_slerp(loc_tgt[i][f], loc_tgt[i][f + 1], t) for i in range(1, N)]
            of = [None] + [mu.v_lerp(offs[i][f], offs[i][f + 1], t) for i in range(1, N)]
            cols = col.lerp_colliders(col_frames[f], col_frames[f + 1], t, col_frames[max(f - 1, 0)],
                                      col_frames[min(f + 2, n_frames - 1)]) if col_frames else None
            return p0, qt0, lt, of, cols
        r.frame_inputs = frame_inputs

        # ---- initial state ---------------------------------------------
        q = [None] * N
        p0, qt0, lt0, of0, cols0 = r.frozen = frame_inputs(0, 0.0)
        q[0] = qt0
        for i in range(1, N):
            q[i] = mu.q_mul(q[i - 1], lt0[i])
        # joint inertia about each pivot (first frame) -> spring / damper constants
        piv, tipp = _kinematics(q, p0, of0, tips, lengths)
        # every joint uses the inertia of the whole chain about the root, so
        # equal settings give a uniformly stiff rod (bends most at the root)
        chain_inertia = sum(masses[j] * _len2(mu.v_sub(tipp[j], piv[0])) for j in range(N))
        k_j = [chain_inertia * p.omega2 for p in P]
        # Damping ratio per joint: relative to that joint swinging everything
        # below it (its own spring + the gravity pendulum of the part below).
        # Using the whole chain's inertia here would over-damp the light tip
        # joints by orders of magnitude and lock the tip straight (a chain
        # could never become as soft as hair, even with Stiffness 0).
        sub_inertia = [sum(masses[j] * _len2(mu.v_sub(tipp[j], piv[i])) for j in range(i, N)) for i in range(N)]
        if r.overlap:
            # オーバーラップ: each joint against the part below it (which its drag
            # brakes), so every joint lags its own share of 遅れ; ``reach``: the
            # masses below move faster when the whole chain turns (overlap.py)
            lever = [[mu.v_sub(tipp[j], piv[i]) if j >= i else None for j in range(N)] for i in range(N)]
            lever0 = [mu.v_sub(tipp[j], piv[0]) for j in range(N)]
            drag, k_j, _inert = overlap.chain_constants(settings_list, fps, masses, lever, lever0)
            for i, p in enumerate(P):
                p.air_drag = drag[i]
                p.omega2 = k_j[i] / sub_inertia[i]
                p.omega = p.omega_t = p.omega_r = math.sqrt(p.omega2)
                # each joint's swing against its parent damped (critically):
                # without it a soft tip joint whipped about its parent.  Not the
                # root joint: its "parent" is the animation (the chain's bounce)
                if i > 0:
                    p.zeta = overlap.JOINT_ZETA
        sub_lever = [sum(masses[j] * math.sqrt(_len2(mu.v_sub(tipp[j], piv[i]))) for j in range(i, N))
                     for i in range(N)]
        floor = 2.0 * math.pi * MIN_FREQUENCY_HZ
        c_j, damping_omega, settle_c = [], [], []
        for i, p in enumerate(P):
            inertia_i = sub_inertia[i]
            w_r = math.sqrt(k_j[i] / inertia_i + p.gravity_mag * sub_lever[i] / inertia_i)
            damping_omega.append(w_r)
            # Damping 0 keeps a trace (as 1): with none at all, a thin bundle
            # hanging from a flailing thick one (its root input sampled once a
            # frame) gained energy until it blew up.
            c_j.append(inertia_i * 2.0 * max(p.zeta, MIN_ZETA) * max(w_r, floor))
            # settling always uses (at least) critical damping, also with Damping 0
            settle_c.append(inertia_i * 2.0 * max(1.0, p.zeta) * max(w_r, floor))
        r.settle_c = settle_c
        # how stiff gravity holds each joint of the hanging chain (形を保つ)
        r.k_grav = [P[i].gravity_mag * sub_lever[i] for i in range(N)]

        dt0 = (ins[0].frames[1] - ins[0].frames[0]) / fps
        w = [(0.0, 0.0, 0.0)] * N
        p1, qt1, lt1, _of1, _cols1 = frame_inputs(1, 0.0)
        if settings_list[0].initial_velocity == "animation":
            vp = mu.v_scale(mu.v_sub(p1, p0), 1.0 / dt0)
        else:
            vp = (0.0, 0.0, 0.0)
        tgt_rate0 = [mu.v_scale(mu.q_to_rotvec(mu.q_align(mu.q_mul(qt1, mu.q_conj(qt0)), mu.Q_IDENTITY)), 1.0 / dt0)]
        for i in range(1, N):
            tgt_rate0.append(mu.v_scale(mu.q_to_rotvec(mu.q_align(mu.q_mul(lt1[i], mu.q_conj(lt0[i])), mu.Q_IDENTITY)), 1.0 / dt0))
        w_par = (0.0, 0.0, 0.0)
        for i in range(N):
            # world angular velocity of the animated chain, inertial part only
            if i == 0:
                total = tgt_rate0[0]
            else:
                total = mu.v_add(w_par, mu.q_rotate(q[i - 1], tgt_rate0[i]))
            w_par = total
            if settings_list[i].initial_velocity == "animation":
                w[i] = mu.v_scale(total, inertia[i])

        r.info = {"settled": None, "substeps": [], "segments": N, "damping_omega": damping_omega,
                  "joint_inertia": [k / P[i].omega2 if P[i].omega2 > 0 else None for i, k in enumerate(k_j)]}

        # Joint springs / dampers are implicit (unconditionally stable).  The
        # explicit gravity / pseudo force terms set the step: a light segment
        # carrying the rest of the chain swings at up to
        # sqrt((m_i + m_below) / m_i * g / L_i).
        w_grav = 0.0
        for i in range(N):
            m_tot = sum(masses[i:])
            g_i = max(P[j].gravity_mag for j in range(i, N))
            w_grav = max(w_grav, math.sqrt(m_tot / masses[i] * g_i / lengths[i]))

        # bones / panels of other swing groups: no point of them (and no tip
        # of this chain) may move more than half the reach in one sub step
        bone_disp, bone_reach = col.bone_motion(col_frames, min([p.thickness for p in P if p.collision] or [0.0]))
        r.bone_reach = bone_reach
        r.max_len = max(lengths)

        def n_sub(dt, zeta=None, f=None, w_now=None):
            n = max(1, int(math.ceil(dt * P[0].substep_rate - 1.0e-9)))
            if bone_disp and f is not None and f < len(bone_disp):
                n = max(n, int(math.ceil(bone_disp[f] / (0.5 * bone_reach))))
            n = max(n, int(math.ceil(dt * CHAIN_SAFETY * w_grav / 0.35)))
            if f is not None:
                # a violent pivot motion (e.g. moved a lot in ONE frame) swings the
                # chain like a stronger gravity: sqrt(a / L), plus keep the turn per
                # step small (explicit centripetal terms)
                a = _pivot_acceleration(root_pos, f, dt)
                n = max(n, int(math.ceil(dt * CHAIN_SAFETY * math.sqrt(a / min(lengths)) / 0.35)))
                if w_now:
                    n = max(n, int(math.ceil(dt * max(mu.v_length(x) for x in w_now) / MAX_TURN_PER_STEP)))
            return min(n, MAX_SUBSTEPS)
        r.n_sub = n_sub

        r.state = _State(q, w, vp, p0)
        r.sim = _Stepper(N, masses, lengths, tips, grav, inertia, follow, k_j, c_j, [p.air_drag for p in P],
                         [p.collision for p in P], [p.thickness for p in P], [p.shape_frac for p in P],
                         ins[0].hangs)
        # 振れ幅の上限 (degrees, 0 = none) and its wall per joint
        w_wall = 2.0 * math.pi * WALL_HZ
        r.sim.limit = [math.radians(min(180.0, max(0.0, float(getattr(s, "swing_limit", 0.0) or 0.0))))
                       for s in settings_list]
        r.sim.wall_k = [sub_inertia[i] * w_wall * w_wall for i in range(N)]
        r.sim.wall_c = [sub_inertia[i] * 2.0 * w_wall for i in range(N)]
        # Twist about the hair's own axis goes back to the animation even where
        # 硬さ is 0: gravity never untwists a strand, so with no spring a twist
        # put in by a whip or a collider push stayed for good (a user's ponytail
        # tip, 硬さ 0 by the curve: twisted 100 deg for the rest of the shot).
        w_tw = 2.0 * math.pi * TWIST_HZ
        # Only the part of that spring the joint lacks is added, with damping
        # in the same proportion (a joint stiff enough is left as it was).
        # The twist inertia about segment i's axis: its own and the segments'
        # below (m L^2, as in the mass matrix: they twist along) and the masses
        # below by their distance from the axis.  The joint's spring gives it
        # a twist rate k / I; where that is below w_tw, the rest is made up by
        # taking the twist (and its speed) back towards the animation in the
        # step - not a spring: as a force it fed the swing (a tapered strand
        # with 減衰 0 gained 33 % energy after its root stopped).
        tw_frac = []
        for i in range(N):
            ax = mu.v_normalize(mu.v_sub(tipp[i], piv[i]), (1.0, 0.0, 0.0))
            t = masses[i] * lengths[i] * lengths[i]
            for j in range(i + 1, N):
                d = mu.v_sub(tipp[j], piv[i])
                t += masses[j] * (max(0.0, _len2(d) - mu.v_dot(d, ax) ** 2) + lengths[j] * lengths[j])
            own = math.sqrt(k_j[i] / t) if t > 0.0 else w_tw
            tw_frac.append(max(0.0, 1.0 - own / w_tw))
        r.sim.twist_rate = [w_tw * x for x in tw_frac]
        # the side of every sphere / capsule each segment is on in the animation
        # (アニメの側へ逃がす, off by default: the nearest way out as before)
        on = any(getattr(s, "collision_side", False) for s in settings_list)
        r.side_in = []
        r.side_ref = (_side_reference(r, col_frames, r.side_in) if SIDE_FROM_ANIM and on and col_frames and any(r.sim.collide_on)
                      else None)
        if r.overlap and OVERLAP_TARGETS_OUT and col_frames and any(r.sim.collide_on):
            _overlap_targets_out(r, col_frames, root_pos, root_tgt, loc_tgt, offs)
            q = [root_tgt[0]]
            for i in range(1, N):
                q.append(mu.q_mul(q[i - 1], loc_tgt[i][0]))
            r.state.q = q
            r.frozen = frame_inputs(0, 0.0)
        _set_prefer(r, 0, r.frozen[4], swung=False)
        return r

    def calculate(self, progress=None):
        if self._chains is None or self._settings_chains is None:
            raise RuntimeError("Solver needs assign() and configure() before calculate()")
        progress = progress or Progress()
        runs = [self._prepare(ins, sl) for ins, sl in zip(self._chains, self._settings_chains)]
        frames = runs[0].ins[0].frames
        fps = runs[0].ins[0].fps
        n_frames = len(frames)
        linker = None
        if self._link > 0.0 and len(runs) > 1:
            pairs = find_links([r.root_pos[0] for r in runs], [r.root_pos for r in runs])
            if self._links is not None and len(self._links) == len(runs):
                strength = [min(self._links[a], self._links[b]) for a, b in pairs]
                keep = [k for k, x in enumerate(strength) if x > 0.0]
                pairs, strength = [pairs[k] for k in keep], [strength[k] for k in keep]
            else:
                strength = self._link
            if pairs:
                linker = _Linker(runs, pairs, strength)

        if runs[0].overlap:
            # オーバーラップ: the frame step (スプリングマジック型), no physics
            self._run_overlap(runs, linker, progress)
            for r in runs:
                r.info["collision_hits"] = r.sim.hits
                r.info["links"] = linker.links_of(runs.index(r)) if linker is not None else 0
                r.info["link_hits"] = linker.hits if linker is not None else 0
            progress.check(1.0, "計算が終わりました")
            results = [self._blend(r) for r in runs]
            self._result = results if self._multi else results[0]
            return self._result

        # めり込んで始まる: start outside the colliders, keeping the shape
        # (pushing one segment alone bends the chain sharply and the joint
        # springs snap it back: the chain went wild on the first frames)
        inside = [r for r in runs if r.frozen[4] and
                  r.sim.start_outside(r.state, r.frozen[0], r.frozen[3], r.frozen[4])]
        for r in runs:
            r.info["start_inside"] = r in inside
        lean = [r for r in inside if all(s.start_state != "settled" for s in r.settings_list)]
        if lean:
            # then lean on the colliders: relax without gravity (the joint
            # springs rest against the colliders), keep the animated velocity
            w0 = [list(r.state.w) for r in lean]
            vp0 = [r.state.vp for r in lean]
            self._settle(lean, None, (), max_seconds=5.0, gravity=False)
            for r, w_, vp in zip(lean, w0, vp0):
                r.state.w, r.state.vp = w_, vp
        sides = [_Sideways(r) for r in runs]
        sides = [(k, sd) for k, sd in enumerate(sides) if sd.active]
        settle = any(s.start_state == "settled" for r in runs for s in r.settings_list)
        # 形を保つ takes the rest sag out of the result: the chain must start
        # sagged (at rest) also when it starts from the animated pose, or the
        # first frames are "corrected" for a sag that is not there yet (the
        # curl flew up).  The animated velocity is kept.
        keep = [r for r in runs if any(p.shape_frac > 0.0 for p in r.P)]
        if settle or keep:
            w0 = [list(r.state.w) for r in runs]
            vp0 = [r.state.vp for r in runs]
            settled = self._settle(runs, linker, sides)
            for r, w_, vp in zip(runs, w0, vp0):
                r.info["settled"] = settled
                if not any(s.start_state == "settled" for s in r.settings_list):
                    r.state.w, r.state.vp = w_, vp
        # 形を保つ: a second pass simulates the animated shape itself (the curl)
        # without gravity, its joints held by springs as stiff as gravity holds
        # a hanging chain: the swing and delay of the curl's own weight.
        curl = [r for r in keep if any(mu.v_length(g) > 0.0 for g in r.sim.g)]
        split = 0.5 if curl else 1.0
        self._run_frames(runs, linker, sides, progress, 0.0, split)
        for r in runs:
            r.info["collision_hits"] = r.sim.hits
            r.info["swing_limit_hits"] = r.sim.wall_hits
            r.info["links"] = linker.links_of(runs.index(r)) if linker is not None else 0
            r.info["link_hits"] = linker.hits if linker is not None else 0
        for k, sd in sides:
            runs[k].info["side_worst"] = sd.worst
        if curl:
            zs = []
            for r in curl:
                z = self._prepare(r.ins, r.settings_list)
                z.sim.g = [(0.0, 0.0, 0.0)] * z.N
                z.sim.k = [a + b for a, b in zip(z.sim.k, z.k_grav)]
                # the curl settles like a kept shape, not like a limp strand:
                # at least CURL_DAMP x critical.  (With the 減衰 of the chain
                # the curl of a user's limp ponytail (硬さ 0 from 25 %) whipped
                # by the head kept swinging over 100 deg for 20 frames after
                # the head had stopped - the kept shape tangled.)
                z.sim.c = [max(c, CURL_DAMP * sc) for c, sc in zip(z.sim.c, z.settle_c)]
                # the curl follows the animation into the body where the animation
                # goes in (a head-fixed strand when the character bends): sent to
                # the animation's side from deep inside, it jumped (up to 97 deg
                # in a frame).  It comes out the nearest way; the result keeps its
                # side by sliding in from the normal pass (_keep_shape).
                z.side_ref = None
                z.sim.prefer = None
                zs.append(z)
            self._run_frames(zs, None, (), progress, split, 1.0)
            for r, z in zip(curl, zs):
                _keep_shape(r, z)
        progress.check(1.0, "計算が終わりました")
        results = [self._blend(r) for r in runs]
        self._result = results if self._multi else results[0]
        return self._result

    def _run_frames(self, runs, linker, sides, progress, p_from, p_to):
        """Time stepping of ``runs`` (all chains together) -> r.out_q."""
        frames = runs[0].ins[0].frames
        fps = runs[0].ins[0].fps
        n_frames = len(frames)
        for r in runs:
            r.out_q = [[r.state.q[i]] for i in range(r.N)]
        prev = [r.frozen for r in runs]
        n_int = max(1, n_frames - 1)
        span = p_to - p_from
        for f in range(n_frames - 1):
            progress.check(p_from + span * float(f) / n_int, "フレーム %g（%d / %d）" % (frames[f + 1], f + 1, n_int))
            dt = (frames[f + 1] - frames[f]) / fps
            n = max(r.n_sub(dt, f=f, w_now=r.state.w) for r in runs)
            # The chain can speed up a lot INSIDE a frame (pivot moved a lot in
            # one frame): when a segment turns too far in one sub-step, redo the
            # frame with twice as many sub-steps.
            saved = [(list(r.state.q), list(r.state.w), r.state.vp, r.state.piv_prev, r.sim.hits,
                      [dict(d) for d in r.sim.sides]) for r in runs]
            saved_prev = list(prev)
            while True:
                h = dt / n
                diverged = too_fast = False
                for s in range(1, n + 1):
                    t = float(s) / n
                    if s % 200 == 0:
                        # a violent frame takes many sub steps: keep the dialog alive and honest
                        progress.check(p_from + span * (f + t) / n_int, "フレーム %g（%d / %d）激しい動きのため細かく計算中（%d / %d）"
                                       % (frames[f + 1], f + 1, n_int, s, n))
                    cur = [r.frame_inputs(f, t) for r in runs]
                    for r, cu in zip(runs, cur):
                        _set_prefer(r, f + 1 if t >= 0.5 else f, cu[4])
                    try:
                        for r, pv, cu in zip(runs, prev, cur):
                            r.sim.step(r.state, pv, cu, h)
                        if linker is not None:
                            linker.apply(cur, f, t, h)
                        for k, sd in sides:
                            sd.apply(cur[k], f, t, h, dt)
                        if linker is not None:
                            linker.cloth(cur, prev, h)
                    except (ValueError, OverflowError, ZeroDivisionError):
                        diverged = True        # non-finite values reached math functions
                        break
                    prev = cur
                    turn = max(mu.v_length(x) for r in runs for x in r.state.w) * h
                    if not math.isfinite(turn):
                        diverged = True
                        break
                    if turn > 2.0 * MAX_TURN_PER_STEP:
                        too_fast = True
                        break
                    if any(r.bone_reach and max(mu.v_length(x) for x in r.state.w) * r.max_len * h > 0.5 * r.bone_reach
                           for r in runs):
                        too_fast = True        # a tip would jump over a thin bone / panel
                        break
                if not (diverged or too_fast) or n >= MAX_SUBSTEPS:
                    break
                for r, sv in zip(runs, saved):
                    r.state.q, r.state.w, r.state.vp, r.state.piv_prev, r.sim.hits = (
                        list(sv[0]), list(sv[1]), sv[2], sv[3], sv[4])
                    r.sim.sides = [dict(d) for d in sv[5]]
                prev = list(saved_prev)
                n = min(MAX_SUBSTEPS, n * 2)
            for r in runs:
                r.info["substeps"].append(n)
                for i in range(r.N):
                    for v in r.state.q[i] + r.state.w[i]:
                        if diverged or not math.isfinite(v):
                            raise SolverError(
                                "フレーム %s でチェーンのシミュレーションが発散しました（%s）。"
                                "硬さを下げるか、減衰または内部ステップレートを上げてください。\n"
                                "キャラを 1 フレームで大きく動かしている（カメラ合わせのワープ）場合は、"
                                "「カメラ合わせ（ワープ吸収）」をオンにしてください。"
                                % (frames[f + 1], r.ins[i].name))
                    r.out_q[i].append(r.state.q[i])

    def _run_overlap(self, runs, linker, progress):
        """オーバーラップ: one step per frame, root -> tip.
        Every joint's tip keeps (1 - d) of its motion of the last frame and is
        pulled the part s of the way to where the animation puts it, seen from
        the joint's moved pivot and its parent's new rotation (so the lags of
        the joints add up along the chain, each its share of 遅れ in time); the
        joint then turns the least way from its animated rotation to point at
        that tip (the twist is the animation's), at most its 曲がりの上限.
        The root joint swings in the world (スプリングマジック型); the joints
        below it swing about their pivots, carried along by their parents, and
        stay behind by 振られ方 (overlap.inertia, see INERTIA) of their own pivot's move:
        the lag travels from the root to the tip.
        Colliders and 横のつながり push the result, and the next frame goes on
        from where they left it.  -> r.out_q"""
        frames = runs[0].ins[0].frames
        n_frames = len(frames)
        for r in runs:
            q0a = list(r.state.q)                  # the first frame as followed
            if r.sag:
                r.sag_D = _sag_offsets(r, *r.frozen[:4])
                first = _sag_apply(r.state.q, r.sag_D)
            else:
                first = r.state.q
            r.out_q = [[first[i]] for i in range(r.N)]
            r.state.w = [(0.0, 0.0, 0.0)] * r.N
            # the tips on the first two frames of the animation (as followed):
            # the chain starts moving with the animation
            tips0 = _kinematics(r.state.q, r.frozen[0], r.frozen[3], r.tips, r.lengths)[1]
            r.fc = overlap.chain_frame_constants(r.settings_list)
            r.ang_lim = overlap.bend_limits(r.settings_list)
            r.inertia = overlap.inertia(r.settings_list)
            r.fling = overlap.fling(r.settings_list)
            r.rise = overlap.rise(r.settings_list)
            r.rise_p0 = r.frozen[0]               # the root's animated pivot last frame
            r.rise_v = None                       # how fast the chain falls with it (per frame)
            r.rise_g = overlap.RISE_FALL / float(r.ins[0].fps) ** 2
            # 落下: every joint falls back as the whole chain would, a rigid
            # pendulum (its swing gathers g / (2/3 of its length) a frame^2):
            # falling on their own the short tip joints of a spun strand
            # turned 26 deg in a frame
            r.fall_a = overlap.FALL / float(r.ins[0].fps) ** 2 / max(2.0 / 3.0 * sum(r.lengths), 1.0e-6)
            # 重力: the same pendulum, turning a joint that points higher than
            # as animated (overlap.gravity; 0 = none)
            r.grav_a = overlap.gravity(r.settings_list) / float(r.ins[0].fps) ** 2 / max(2.0 / 3.0 * sum(r.lengths), 1.0e-6)
            r.grav_keep = 1.0
            r.grav_p0 = r.frozen[0]               # the root's animated pivot last frame
            r.grav_w = [0.0] * r.N                # how fast each joint turns down (radians per frame)
            r.grav_on = [False] * r.N             # turned down this frame
            r.travel = overlap.travel(r.settings_list)
            if r.travel < 1.0:
                r.travel_to = overlap.travel_ways(r.root_pos, r.gdir, float(r.ins[0].fps))
            r.travel_p0 = r.frozen[0]
            r.travel_v = None                     # the move across the chain is carried along with (per frame)
            # 根元の垂れ下がり: the angle to straight down the chain hung at on the first frame (overlap.hang)
            r.hang = overlap.hang(r.settings_list)
            if r.hang:
                r.hang_ref = _hang_angle(r, *r.frozen[:4])[0]
            c1 =r.frame_inputs(min(1, n_frames - 2), 0.0) if n_frames > 1 else r.frozen
            q1 = [c1[1]]
            for i in range(1, r.N):
                q1.append(mu.q_mul(q1[i - 1], c1[2][i]))
            tips1 = _kinematics(q1, c1[0], c1[3], r.tips, r.lengths)[1]
            r.tip_now = list(tips0)
            piv0 = _kinematics(r.state.q, r.frozen[0], r.frozen[3], r.tips, r.lengths)[0]
            piv1 = _kinematics(q1, c1[0], c1[3], r.tips, r.lengths)[0]
            r.piv_now = list(piv0)
            r.piv_before = [mu.v_sub(mu.v_scale(a, 2.0), b) for a, b in zip(piv0, piv1)]
            r.tip_before = [mu.v_sub(mu.v_scale(a, 2.0), b) for a, b in zip(tips0, tips1)]
            r.fall_h = [0.0] * r.N                # 落下: how far each tip was above its place last frame
            r.fall_v = [0.0] * r.N                # and how fast it falls back (radians per frame)
            r.fall_left = [0.0] * r.N             # how far above it was left this frame
            r.fall_at = [None] * r.N              # its place this frame
            r.fall_held = [False] * r.N           # held up by a collider / 横のつながり: no fall
            # 遠心力: the paths of the tips as animated (the body's motion;
            # the chain's own swing fed back made it chatter) - without たわみ
            apiv0, atips0 = _kinematics(q0a, r.frozen[0], r.frozen[3], r.tips, r.lengths)
            apiv1, atips1 = _kinematics(q1, c1[0], c1[3], r.tips, r.lengths)
            r.atip_now = list(atips0)
            r.atip_before = [mu.v_sub(mu.v_scale(a, 2.0), b) for a, b in zip(atips0, atips1)]
            r.apiv_now = list(apiv0)
            r.apiv_before = [mu.v_sub(mu.v_scale(a, 2.0), b) for a, b in zip(apiv0, apiv1)]
            # オーバーシュート: an offset of each joint's followed tip, swinging on as
            # its animation slows down (overlap.overshoot)
            # 戻りの強さ: pulled back faster by the lag a stopped motion left (overlap.return_pull)
            r.ret = overlap.return_pull(r.settings_list)
            r.ret_end = None
            r.ret_v = None
            r.ret_rho = 0.0
            r.ret_a = 1.0 / (1.0 + max(float(r.settings_list[0].overlap_delay), 1.0))   # smoothed over 遅れ
            r.os = overlap.overshoot(r.settings_list)
            if r.os:
                r.os_o = [(0.0, 0.0, 0.0)] * r.N
                r.os_u = [(0.0, 0.0, 0.0)] * r.N
                r.os_v = [None] * r.N        # each tip's motion, smoothed (overlap.OVERSHOOT_SMOOTH)
                r.os_a = overlap.overshoot_smoothing(r.settings_list)
                r.aq_now = list(q0a)
                r.aq_before = [mu.q_normalize(mu.q_mul(a, mu.q_mul(mu.q_conj(b), a))) for a, b in zip(q0a, q1)]
        prev = [r.frozen for r in runs]
        n_int = max(1, n_frames - 1)
        for f in range(n_frames - 1):
            progress.check(float(f) / n_int, "フレーム %g（%d / %d）" % (frames[f + 1], f + 1, n_int))
            dt = (frames[f + 1] - frames[f]) / runs[0].ins[0].fps
            cur = [r.frame_inputs(f, 1.0) for r in runs]
            for r, cu in zip(runs, cur):
                p0, qt0, lt, of, cols = cu
                if r.hang:
                    qt0 = _hang_root(r, p0, qt0, lt, of)
                if r.rise < 1.0:
                    _rise_shift(r, p0)
                if r.travel < 1.0:
                    _travel_shift(r, p0, f + 1)
                if r.grav_a > 0.0:
                    # 重力 against the air: the root moving fast, the speed the joints
                    # turn down at is lost quickly (the hair streams behind a run;
                    # stopped, it falls freely)
                    r.grav_keep = math.exp(-overlap.GRAVITY_AIR * mu.v_length(mu.v_sub(p0, r.grav_p0)))
                    r.grav_p0 = p0
                q = r.state.q
                pivot = p0
                if r.os:
                    # オーバーシュート: the animation slowing down (its tip's acceleration
                    # against its motion so far) drives each joint's offset, a
                    # spring of the chain's 遅れ - the chain carries on past the
                    # pose and comes back at the pace it followed (戻りの強さ: the
                    # joints' own lags, a few frames each, made a quick flick)
                    qa_all = [qt0]
                    for i in range(1, r.N):
                        qa_all.append(mu.q_mul(qa_all[i - 1], lt[i]))
                    apivs, atips2 = _kinematics(qa_all, p0, of, r.tips, r.lengths)
                    g, w, z = r.os
                    for i in range(r.N):
                        if i == 0:
                            # the root joint: the chain's end, as animated (its
                            # offset turns the whole chain, see below)
                            a2, a1, a0 = atips2[-1], r.atip_now[-1], r.atip_before[-1]
                        else:
                            # its own swing: seen in its parent's (animated) frame
                            a2 = mu.q_rotate(mu.q_conj(qa_all[i - 1]), mu.v_sub(atips2[i], apivs[i]))
                            a1 = mu.q_rotate(mu.q_conj(r.aq_now[i - 1]), mu.v_sub(r.atip_now[i], r.apiv_now[i]))
                            a0 = mu.q_rotate(mu.q_conj(r.aq_before[i - 1]), mu.v_sub(r.atip_before[i], r.apiv_before[i]))
                        acc = mu.v_add(mu.v_sub(a2, mu.v_scale(a1, 2.0)), a0)
                        vel = mu.v_sub(a1, a0)          # its motion so far (a sudden stop leaves none after it)
                        # its motion smoothed over a part of 遅れ: the animation's
                        # small jitter (its acceleration, a second difference, is
                        # mostly noise) no longer drives the offset - only slowing
                        # down that lasts does (overlap.OVERSHOOT_SMOOTH)
                        vs = r.os_v[i]
                        if vs is None:
                            vs = vel
                        vs2 = mu.v_add(vs, mu.v_scale(mu.v_sub(mu.v_sub(a2, a1), vs), r.os_a))
                        r.os_v[i] = vs2
                        vel, acc = vs, mu.v_sub(vs2, vs)
                        vv = mu.v_dot(vel, vel)
                        drive = (0.0, 0.0, 0.0)
                        if vv > 1.0e-12:
                            k = mu.v_dot(acc, vel) / vv
                            if k < 0.0:
                                drive = mu.v_scale(vel, -k * g)
                        o, u = r.os_o[i], r.os_u[i]
                        u = mu.v_add(u, mu.v_sub(drive, mu.v_add(mu.v_scale(o, w * w), mu.v_scale(u, 2.0 * z * w))))
                        o = mu.v_add(o, u)
                        # held to what turns the joint by its cap (below): the
                        # offset grew unbounded past it (a 32 cm strand walked
                        # and stopped: 43 cm, run and stopped: 108 cm) and the
                        # chain stayed bent at the cap for 40 frames and more
                        # before it came back (the user: 「なぜか浮いたままだったり」)
                        arm_l = mu.v_length(mu.v_sub(atips2[-1], p0)) if i == 0 else r.lengths[i]
                        most = (r.ang_lim[i] if r.ang_lim else OVERSHOOT_CAP) * arm_l
                        ol = mu.v_length(o)
                        if ol > most:
                            oh = mu.v_scale(o, 1.0 / ol)
                            o = mu.v_scale(oh, most)
                            out_u = mu.v_dot(u, oh)
                            if out_u > 0.0:
                                u = mu.v_sub(u, mu.v_scale(oh, out_u))
                        r.os_u[i] = u
                        r.os_o[i] = o
                    if r.fling <= 0.0:
                        r.atip_before, r.atip_now = r.atip_now, atips2
                    r.apiv_before, r.apiv_now = r.apiv_now, apivs
                    r.aq_before, r.aq_now = r.aq_now, qa_all
                if r.fling > 0.0:
                    qa_all = [qt0]
                    for i in range(1, r.N):
                        qa_all.append(mu.q_mul(qa_all[i - 1], lt[i]))
                    atips = _kinematics(qa_all, p0, of, r.tips, r.lengths)[1]
                    fling = []
                    for i in range(r.N):
                        # the acceleration of the animated tip across its velocity
                        # (towards the centre of its curve), per frame^2
                        acc = mu.v_add(mu.v_sub(atips[i], mu.v_scale(r.atip_now[i], 2.0)), r.atip_before[i])
                        vel = mu.v_sub(atips[i], r.atip_before[i])
                        vv = mu.v_dot(vel, vel)
                        if vv > 1.0e-12:
                            acc = mu.v_sub(acc, mu.v_scale(vel, mu.v_dot(acc, vel) / vv))
                        fling.append(mu.v_scale(acc, -r.fling))
                    r.atip_before, r.atip_now = r.atip_now, atips
                rho = 0.0
                if r.ret:
                    # 戻りの強さ: the animated chain end moving slower than it did
                    # over 遅れ (stopped, turned back): that part of the lag is
                    # left over, and pulled back faster (overlap.return_share)
                    qa_l = [qt0]
                    for i in range(1, r.N):
                        qa_l.append(mu.q_mul(qa_l[i - 1], lt[i]))
                    aend = _kinematics(qa_l, p0, of, r.tips, r.lengths)[1][-1]
                    if r.ret_end is None:
                        r.ret_end = aend
                    v = mu.v_sub(aend, r.ret_end)
                    r.ret_end = aend
                    if r.ret_v is None:
                        r.ret_v = v
                    share = overlap.return_share(v, r.ret_v)
                    r.ret_v = mu.v_add(r.ret_v, mu.v_scale(mu.v_sub(v, r.ret_v), r.ret_a))
                    # held while it comes back: let go at once, the speed it came
                    # back with carried it past the pose
                    r.ret_rho = max(share, r.ret_rho * overlap.RETURN_HOLD)
                    rho = r.ret * r.ret_rho
                fa = [None] * r.N                     # 落下: the animated rotations
                for i in range(r.N):
                    if i > 0:
                        pivot = mu.v_add(pivot, mu.q_rotate(q[i - 1], of[i]))
                    qa = qt0 if i == 0 else mu.q_mul(q[i - 1], lt[i])
                    s, d = r.fc[i]
                    if rho > 0.0:
                        # pulled more of the way back, losing at least as much of
                        # its motion as keeps it from swinging past
                        s = s + rho * (1.0 - s)
                        d = max(d, overlap.critical_keep(s))
                    target = mu.v_add(pivot, mu.v_scale(mu.q_rotate(qa, r.tips[i]), r.lengths[i]))
                    target0 = target          # the joint turns from its animated direction
                    if r.os:
                        # turned about its pivot by the offset over its length (moved
                        # by it, the short tip segments of a user's long hair swung
                        # round their pivots: 43 turns of over 20 deg in a frame),
                        # at most its share of 曲がりの上限
                        o = r.os_o[i] if i == 0 else mu.q_rotate(q[i - 1], r.os_o[i])
                        arm = mu.v_sub(target, pivot)
                        if i == 0:
                            # the root joint's offset comes from the chain end's
                            # path in the world (the body's move): it is the whole
                            # chain's overshoot, so it turns the root by the offset
                            # over the distance to the chain's end.  Driven by its
                            # own tip and turned over the root segment's length,
                            # the body's small moves swung a chain of many short
                            # segments far (a user's ponytail of 3-5 cm segments,
                            # 遅れ 15, オーバーシュート 100: offsets of 30-86 cm, the hair
                            # swinging +-50 deg on and on after the head had
                            # stopped; now it settles to 2 deg)
                            endv = mu.v_sub(atips2[-1], p0)
                            rv = mu.v_scale(mu.v_cross(endv, o), 1.0 / max(mu.v_dot(endv, endv), 1.0e-12))
                        else:
                            rv = mu.v_scale(mu.v_cross(arm, o), 1.0 / max(mu.v_dot(arm, arm), 1.0e-12))
                        th = mu.v_length(rv)
                        cap = r.ang_lim[i] if r.ang_lim else OVERSHOOT_CAP
                        if th > 1.0e-9:
                            if th > cap:
                                rv = mu.v_scale(rv, cap / th)
                            target = mu.v_add(pivot, mu.q_rotate(mu.q_from_rotvec(rv), arm))
                    if i > 0:
                        # its own swing about its (moved) pivot, and behind its pivot's move
                        rn = mu.v_sub(r.tip_now[i], r.piv_now[i])
                        rb = mu.v_sub(r.tip_before[i], r.piv_before[i])
                        moving = mu.v_add(pivot, mu.v_add(rn, mu.v_scale(mu.v_sub(rn, rb), 1.0 - d)))
                        moving = mu.v_sub(moving, mu.v_scale(mu.v_sub(pivot, r.piv_now[i]), r.inertia))
                    else:
                        vel = mu.v_sub(r.tip_now[i], r.tip_before[i])
                        moving = mu.v_add(r.tip_now[i], mu.v_scale(vel, 1.0 - d))
                    if r.fling > 0.0:
                        # 遠心力: pushed away from the centre of the curve its
                        # animated tip goes round
                        moving = mu.v_add(moving, fling[i])
                    tip = mu.v_add(moving, mu.v_scale(mu.v_sub(target, moving), s))
                    # 落下: "above its place" in the world - from its moved pivot,
                    # pointing as animated (seen from its parent's swung frame,
                    # a strand flung up whole had every joint but the root at
                    # its place, and it floated on: 74 frames at 遅れ 60)
                    fa[i] = qt0 if i == 0 else mu.q_mul(fa[i - 1], lt[i])
                    place = mu.v_add(pivot, mu.v_scale(mu.q_rotate(fa[i], r.tips[i]), r.lengths[i]))
                    up = mu.v_dot(mu.v_sub(place, tip), r.gdir)
                    if up <= 0.0:
                        r.fall_held[i] = False        # back at its place: falls again next time
                    r.fall_at[i] = place
                    rising = up > r.fall_h[i] + 1.0e-9
                    r.fall_h[i] = max(up, 0.0)        # (before the fall: did the lag still lift it?)
                    if up > 0.0 and not rising and not r.fall_held[i]:
                        # 落下 (overlap.FALL): above its place and no longer going
                        # up from it, the tip falls back as a weight would on
                        # top of the lag's way back, gathering speed from where it
                        # turned, never below its place.  While it is still
                        # going up (a quick drop, a landing) it is left as the
                        # lag has it: the hair goes up as far as before
                        r.fall_v[i] += r.fall_a
                        drop = min(r.fall_v[i] * r.lengths[i], up)
                        r.fall_v[i] = drop / max(r.lengths[i], 1.0e-9)   # come down on its place: no speed kept
                        tip = mu.v_add(tip, mu.v_scale(r.gdir, drop))
                        up -= drop
                    else:
                        r.fall_v[i] = 0.0
                    turn =_turn_between(mu.v_sub(target0, pivot), mu.v_sub(tip, pivot))
                    if r.ang_lim:
                        # 曲がりの上限: the joint bends off its animated
                        # direction softly up to its share of the limit
                        rv = mu.q_to_rotvec(turn)
                        th = mu.v_length(rv)
                        if th > 1.0e-9:
                            turn = mu.q_from_rotvec(mu.v_scale(rv, overlap.soft_limit(th, r.ang_lim[i]) / th))
                    q[i] = mu.q_normalize(mu.q_mul(turn, qa))
                    r.grav_on[i] = False
                    if r.grav_a > 0.0:
                        _gravity_turn(r, q, fa, i)
                    if r.fall_v[i] > 0.0 or r.grav_on[i]:
                        # 落下: how far above its place the joint now points (its
                        # tip at its length), to see whether a collider pushes it back
                        r.fall_left[i] = mu.v_dot(mu.v_sub(place, mu.v_add(
                            pivot, mu.v_scale(mu.q_rotate(q[i], r.tips[i]), r.lengths[i]))), r.gdir)
                if r.sag:
                    # たわみ laid on the swung chain: colliders and 横のつながり
                    # push the bent shape (taken off again below)
                    r.sag_D = _sag_offsets(r, p0, qt0, lt, of)
                    r.state.q = _sag_apply(r.state.q, r.sag_D)
                if cols:
                    _set_prefer(r, f + 1, cols)
                    r.sim.collide(r.state, p0, of, cols)
            if linker is not None:
                linker.apply(cur, f, 1.0, dt)
                linker.cloth(cur, prev, dt)
            prev = cur
            for r, cu in zip(runs, cur):
                r.state.w = [(0.0, 0.0, 0.0)] * r.N
                if r.sag:
                    # the result is the bent chain; the swing goes on without the bend
                    bent = list(r.state.q)
                    r.state.q = _sag_apply(bent, r.sag_D, undo=True)
                else:
                    bent = r.state.q
                pivs, tips = _kinematics(r.state.q, cu[0], cu[3], r.tips, r.lengths)
                r.piv_before, r.piv_now = r.piv_now, pivs
                r.tip_before, r.tip_now = r.tip_now, tips
                for i in range(r.N):
                    if (r.fall_v[i] > 0.0 or r.grav_on[i]) and r.fall_at[i] is not None:
                        # 落下: a collider or 横のつながり pushed the falling tip back
                        # up - it rests there (falling into it again every
                        # frame, a chain lying on a ball shook 2.3 deg a frame)
                        now = mu.v_dot(mu.v_sub(r.fall_at[i], tips[i]), r.gdir)
                        if now > r.fall_left[i] + 1.0e-6:
                            r.fall_held[i] = True
                            r.fall_v[i] = 0.0
                            r.grav_w[i] = 0.0
                r.info["substeps"].append(1)
                for i in range(r.N):
                    if not all(math.isfinite(v) for v in bent[i]):
                        raise SolverError("フレーム %s でオーバーラップの計算が発散しました（%s）。" % (frames[f + 1], r.ins[i].name))
                    r.out_q[i].append(bent[i])

    def _blend(self, r):
        """Strength blend (local, root first) -> SolverResults of one chain."""
        N, n_frames, P = r.N, r.n_frames, r.P
        out_q = r.out_q
        results = []
        out_rot = [[None] * n_frames for _ in range(N)]
        out_pos = [[None] * n_frames for _ in range(N)]
        for f in range(n_frames):
            for i in range(N):
                p = P[i]
                s_i = p.strength if p.rotate_on else 0.0
                if i == 0:
                    qo = mu.q_slerp(r.orig_rot[0][f], out_q[0][f], s_i)
                    po = r.root_pos[f]
                else:
                    sim_local = mu.q_mul(mu.q_conj(out_q[i - 1][f]), out_q[i][f])
                    sim_local = mu.q_align(sim_local, r.loc_orig[i][f])
                    qo = mu.q_mul(out_rot[i - 1][f], mu.q_slerp(r.loc_orig[i][f], sim_local, s_i))
                    po = mu.v_add(out_pos[i - 1][f], mu.q_rotate(out_rot[i - 1][f], r.offs[i][f]))
                if f > 0:
                    qo = mu.q_align(qo, out_rot[i][f - 1])
                out_rot[i][f] = mu.q_normalize(qo)
                out_pos[i][f] = po
        for i in range(N):
            seg_info = dict(r.info)
            seg_info["index"] = i
            results.append(SolverResult(frames=list(r.ins[i].frames), pos=out_pos[i], rot=out_rot[i], info=seg_info))
        return results

    # ------------------------------------------------------------------
    def _settle(self, runs, linker, sides=(), max_seconds=30.0, gravity=True):
        """Relax under gravity with a static target, (at least) critically
        damped per joint (all chains together when they are linked)."""
        zeta = max(1.0, max(p.zeta for r in runs for p in r.P))
        saved = []
        for r in runs:
            sim = r.sim
            saved.append((list(sim.c), list(sim.inertia), list(sim.follow), list(sim.g)))
            if not gravity:
                sim.g = [(0.0, 0.0, 0.0)] * sim.N
            # light joint damping: the kinetic damping below stops the swings.
            # (Critical damping sized for the whole chain made a short first
            # segment creep so slowly that it never settled.)
            sim.c = [0.1 * x for x in r.settle_c]
            sim.inertia = [1.0] * sim.N
            sim.follow = [0.0] * sim.N
            r.state.w = [(0.0, 0.0, 0.0)] * sim.N
            r.state.vp = (0.0, 0.0, 0.0)
            r.state.piv_prev = r.frozen[0]
        n = max(r.n_sub(1.0, zeta) for r in runs)
        h = 1.0 / n
        converged = False
        min_steps = int(0.25 * n)
        frozen = [r.frozen for r in runs]
        # kinetic damping: a swing is stopped where it moves fastest (the
        # bottom of the swing, nearest the rest pose).  The joint dampers alone
        # left a slow swing of a long ponytail with Stiffness 0 that had not
        # stopped after 30 s.  Linked chains are one system.
        groups = [list(range(len(runs)))] if linker is not None else [[k] for k in range(len(runs))]
        peak = [0.0] * len(groups)
        for step in range(int(max_seconds * n)):
            before = [list(r.state.q) for r in runs]
            for r, fz in zip(runs, frozen):
                r.sim.step(r.state, fz, fz, h)
            if linker is not None:
                linker.apply(frozen, 0, 0.0, h)
            for k, sd in sides:
                # 横揺れ抑え also while settling (the first frame is the settled pose)
                sd.apply(frozen[k], 0, 0.0, h, None)
            if linker is not None:
                # 布の当たり also while settling: the settled pose is the first
                # frame (without it the cloth between the chains rested 3 cm
                # inside a leg on the first frame only)
                linker.cloth(frozen, frozen, h)
            if linker is not None or sides:
                # the corrections move the pose: the velocity is what really
                # moved (else the spring and the correction fight for ever with
                # a speed left over that never moves anything)
                for r, qs in zip(runs, before):
                    r.state.w = [mu.v_scale(mu.q_to_rotvec(mu.q_align(mu.q_mul(b, mu.q_conj(a)), mu.Q_IDENTITY)), n)
                                 for a, b in zip(qs, r.state.q)]
            for gi, grp in enumerate(groups):
                e = sum(_kinetic(runs[k], frozen[k]) for k in grp)
                if e < peak[gi]:
                    for k in grp:
                        runs[k].state.w = [(0.0, 0.0, 0.0)] * runs[k].N
                    peak[gi] = 0.0
                else:
                    peak[gi] = e
            if step > min_steps:
                # at rest = the pose no longer moves.  (横のつながり holds the
                # chains in place but leaves a tiny angular velocity that it
                # takes back every step: judging by that never settled.)
                moved = max(_q_dist(a, b) for r, qs in zip(runs, before) for a, b in zip(qs, r.state.q))
                if moved / h < 1.0e-6:
                    converged = True
                    break
        for r, sv in zip(runs, saved):
            r.sim.c, r.sim.inertia, r.sim.follow, r.sim.g = sv
            r.state.w = [(0.0, 0.0, 0.0)] * r.sim.N
            r.state.vp = (0.0, 0.0, 0.0)
            r.state.piv_prev = r.frozen[0]
        if linker is not None:
            linker.hits = 0
        return converged


class _Run(object):
    """One chain of a (possibly multi chain) solve."""


class _Sideways(object):
    """「横揺れ抑え」 of one chain (see simflow.solvers.sideways): the END of
    the chain may not move horizontally (left / right, front / back) away
    from the animated end of the same frame.  Judged at the end only: the
    segments in between may bend; the correction is shared by all segments
    (by how far each can move the end along the axis).  Done along two
    horizontal axes, one after the other."""

    def __init__(self, r):
        self.r = r
        self.s = r.P[0].side
        self.active = False
        if self.s <= 0.0 or not r.P[0].rotate_on:
            return
        N = r.N
        # the animated pivots below each segment and the animated end
        self.anim = [[r.orig_pos[j + 1][f] for j in range(N - 1)] + [_Linker._pose_tip(r, N - 1, f)]
                     for f in range(r.n_frames)]
        self.piv = [list(r.orig_pos[j]) for j in range(N)]
        scene = r.ins[0].scene_root
        if r.P[0].side_down:
            # 基準「真下」: the chain hanging straight down from its root pivot
            down = mu.v_scale(r.P[0].up, -1.0)
            cum = [0.0]
            for L in r.lengths:
                cum.append(cum[-1] + L)
            for f in range(r.n_frames):
                root = r.orig_pos[0][f]
                self.anim[f] = [mu.v_add(root, mu.v_scale(down, cum[j + 1])) for j in range(N)]
                for j in range(N):
                    self.piv[j][f] = mu.v_add(root, mu.v_scale(down, cum[j]))
            scene = None
        if scene:
            # carried by a simulated parent: back to the scene animation (the
            # whole chain is carried rigidly with its root)
            for f in range(r.n_frames):
                qd = mu.q_mul(scene[1][f], mu.q_conj(r.ins[0].orig_rot[f]))
                p0, s0 = r.ins[0].orig_pos[f], scene[0][f]

                def back(x):
                    return mu.v_add(s0, mu.q_rotate(qd, mu.v_sub(x, p0)))
                self.anim[f] = [back(x) for x in self.anim[f]]
                for j in range(N):
                    self.piv[j][f] = back(self.piv[j][f])
        self.axes = sideways.horizontal_axes(r.P[0].up)
        self.gain = 1.0
        self.lifts = 0
        # m g (1 cm) of the whole chain: the energy scale of SIDE_LIFT_EPS
        self._weight = sum(m * mu.v_length(g) for m, g in zip(r.sim.m, r.sim.g))
        self.active = True
        self.worst = 0.0

    def apply(self, cur, f, t, h, dt):
        if cur[4]:
            # The reference (straight down from the root, or the animation)
            # can run through a collider: long hair down the back, straight
            # down from its root through the spine collider.  The chain cannot
            # get there - it stops on the collider - so it is not pulled while
            # the reference is blocked (fading out fast, back in slowly).
            # (Pulled into the spine collider every sub step and pushed out
            # again, a user's hair (横揺れ抑え 23, 基準「真下」) whipped.)
            target = 0.0 if self._ref_blocked(cur, f, t) else 1.0
            rate = SIDE_GAIN_DOWN if target < self.gain else SIDE_GAIN_UP
            self.gain += (target - self.gain) * (1.0 - math.exp(-rate * h))
        k_full = sideways.alpha(self.s, h)
        k = k_full * self.gain
        if k <= SIDE_K_MIN and self.gain < SIDE_GAIN_FULL:
            if SIDE_VEL_BLOCKED > 0.0:
                for n in self.axes:
                    self._along(n, 0.0, cur, f, t, dt, k_vel=k_full * SIDE_VEL_BLOCKED)
            # faded out: nothing to pull, and no extra collision pass either.
            # (Pushed out a second time every sub step, a bundle of that hair
            # pressed on the spine collider gained energy - about twice as
            # much every frame - until it was flung over the collider.)
            return
        worst = 0.0
        cols = cur[4]
        st = self.r.state
        if cols and self.gain < SIDE_GAIN_FULL:
            saved = (list(st.q), list(st.w))
            e0 = self._height(cur)
        for n in self.axes:
            worst += self._along(n, k, cur, f, t, dt) ** 2
        self.worst = max(self.worst, math.sqrt(worst))
        if cols:
            self.r.sim.collide(st, cur[0], cur[3], cols)
            # 横揺れ抑え only takes energy out.  Pulled against a collider and
            # pushed out along its curved surface, the chain was lifted a
            # little every sub step (a user's long hair down the back, 基準
            # 「真下」 through the spine collider: it climbed above its root
            # and fell off whipping - 382 turns of over 20 deg in a frame in 5
            # bundles, 1 without the 横揺れ抑え).  A pull that lifts the chain
            # is dropped: the chain stops on the collider instead.
            # Only where the reference has been blocked (faded): elsewhere the
            # 横揺れ抑え works as it did (0.1.3), e.g. a skirt against a leg.
            if self.gain < SIDE_GAIN_FULL and self._height(cur) > e0 + SIDE_LIFT_EPS * self._weight:
                st.q, st.w = saved
                self.lifts += 1
                self.r.sim.collide(st, cur[0], cur[3], cols)

    def _height(self, cur):
        """potential energy of the chain (masses x height against gravity)"""
        sim = self.r.sim
        _piv, tipp = _kinematics(self.r.state.q, cur[0], cur[3], sim.tips, sim.L)
        return -sum(sim.m[j] * mu.v_dot(sim.g[j], tipp[j]) for j in range(sim.N))

    def _ref_blocked(self, cur, f, t):
        """the reference (straight down from the root / the animation) runs
        through a sphere / capsule at this moment.  Not the floor: pushed
        straight up there, a chain does not climb (and a long chain whose
        straight-down reference reaches the floor swings as it did)."""
        r = self.r
        f1 = min(f + 1, r.n_frames - 1)
        th = r.sim.thickness
        cols = [c for c in cur[4] if not col.is_floor(c)]
        if not cols:
            return False
        for j in range(r.N):
            if not r.sim.collide_on[j]:
                continue
            p = mu.v_lerp(self.anim[f][j], self.anim[f1][j], t)
            if col.penetration(p, cols, th[j]) is not None:
                return True
        return False

    def _along(self, n, k, cur, f, t, dt, k_vel=None):
        """Remove part of the end's deviation along the horizontal axis ``n``.
        Returns that deviation."""
        r = self.r
        f1 = min(f + 1, r.n_frames - 1)
        N = r.N
        piv, tipp = _kinematics(r.state.q, cur[0], cur[3], r.tips, r.lengths)
        pts = list(piv) + [tipp[N - 1]]
        segs = [mu.v_sub(pts[j + 1], pts[j]) for j in range(N)]
        # sideways deviation and relative velocity of the end
        a0, a1 = self.anim[f][N - 1], self.anim[f1][N - 1]
        dev = mu.v_dot(mu.v_sub(pts[N], mu.v_lerp(a0, a1, t)), n)
        # how far each segment can move the end sideways: its length across n
        lever = [math.sqrt(max(0.0, _len2(d) - mu.v_dot(d, n) ** 2)) for d in segs]
        left = sum(lever)
        want = k * dev             # sideways move of the end still to do
        for j in range(N):
            if lever[j] <= 1.0e-9 or left <= 1.0e-9:
                continue
            share = lever[j] / left
            left -= lever[j]
            p = pts[j + 1]
            # position only: the velocities are left alone.  Slowing every
            # segment's own horizontal turning also stopped the bending that
            # lets the end move up / down on its own (4 segments at 100: the
            # up / down movement went from 23 to 0.1 cm); removing the end's
            # velocity shared out diverged.  The position correction alone
            # takes the energy of the horizontal swing out every step.
            s0, s1 = self.piv[j][f], self.piv[j][f1]
            e0, e1 = self.anim[f][j], self.anim[f1][j]
            anim_rate = mu.v_dot(mu.v_sub(mu.v_sub(e1, s1), mu.v_sub(e0, s0)), n) / dt if dt else 0.0
            rate = mu.v_dot(mu.v_cross(r.state.w[j], segs[j]), n) - anim_rate
            rot = _turn_to(r, j, pts[j], p, mu.v_sub(p, mu.v_scale(n, want * share)), n,
                           -(k if k_vel is None else k_vel) * SIDE_VELOCITY * rate)
            if rot is not None:
                # the segments below keep their world orientation: they move
                # with the end of segment j
                moved = mu.v_sub(mu.v_add(pts[j], mu.q_rotate(rot, mu.v_sub(p, pts[j]))), p)
                want += mu.v_dot(moved, n)
                for m in range(j + 1, N + 1):
                    pts[m] = mu.v_add(pts[m], moved)
        return dev


class _Linker(object):
    """"横のつながり": the tip of joint j of a chain must not move further
    from the tip of joint j of a neighbouring chain than in the target
    (animated / rest) pose.  Position based: after every sub step the
    over-stretch is removed by turning the two segments about their pivots
    (root -> tip), and the speed at which the two tips move apart is removed
    from the angular velocities (inelastic: no speed towards each other is
    added, so a partly linked sleeve does not bounce inwards)."""

    def __init__(self, runs, pairs, strength):
        self.runs = runs
        self.pairs = pairs
        # one strength (0..1) for every pair, or one per pair
        self.strength = list(strength) if isinstance(strength, (list, tuple)) else [strength] * len(pairs)
        self.hits = 0
        self._cvel = None              # collider velocities of the pair being pushed (cloth)
        n_frames = runs[0].n_frames
        self.rest = []
        for a, b in pairs:
            ra, rb = runs[a], runs[b]
            levels = min(ra.N, rb.N)
            per = []
            for f in range(n_frames):
                per.append([mu.v_length(mu.v_sub(self._pose_tip(ra, j, f), self._pose_tip(rb, j, f)))
                            for j in range(levels)])
            self.rest.append(per)

    @staticmethod
    def _pose_tip(r, j, f):
        pushed = getattr(r, "pose_tips", None)
        if pushed is not None:
            # オーバーラップ: the pose followed is the animation pushed out of the
            # colliders - its distances (from the animation's own, the link
            # yanked the strands apart on the first frame: 24-32 deg)
            return pushed[f][j]
        return mu.v_add(r.orig_pos[j][f], mu.v_scale(mu.q_rotate(r.tgt_rot[j][f], r.tips[j]), r.lengths[j]))

    def links_of(self, idx):
        return sum(1 for a, b in self.pairs if idx in (a, b))

    def apply(self, cur, f, t, h):
        # The correction of one segment's angular velocity also moves every
        # segment below it: it could ADD swing energy (Stiffness 0 + Damping 0
        # blew up).  It only ever takes energy away: when a chain would move
        # faster afterwards, its angular velocities are scaled back.
        w_before = [list(r.state.w) for r in self.runs]
        self._apply(cur, f, t, h)
        self._no_energy(cur, w_before)

    def _no_energy(self, cur, w_before, carry=None):
        """keep each chain's change of angular velocity since ``w_before`` only
        as far as it does not add swing energy (relative to its pivot).
        ``carry`` (per chain, speed or None): the chain may gain energy up to
        moving everywhere at that speed (a collider carrying it along)."""
        for k, (r, c, w0) in enumerate(zip(self.runs, cur, w_before)):
            dw = [mu.v_sub(a, b) for a, b in zip(r.state.w, w0)]
            if not any(mu.v_length(x) > 0.0 for x in dw):
                continue
            # the change dw is kept only as far as it does not add energy:
            # E(w0 + s dw) = E(w0) + 2 s B + s^2 A <= E(w0) + D
            # (D = 0, or up to the energy of moving at the carrying speed)
            v0 = _mass_velocities(r, c, w0, r.state.vp)
            vd = _mass_velocities(r, c, dw, (0.0, 0.0, 0.0))
            A = sum(m * mu.v_dot(x, x) for m, x in zip(r.sim.m, vd))
            B = sum(m * mu.v_dot(x, y) for m, x, y in zip(r.sim.m, v0, vd))
            D = 0.0
            if carry is not None:
                e0 = sum(m * mu.v_dot(x, x) for m, x in zip(r.sim.m, v0))
                v_cap = CLOTH_CARRY * max(carry[k], CLOTH_PIVOT * mu.v_length(r.state.vp))
                D = max(0.0, sum(r.sim.m) * v_cap * v_cap - e0)
            s = 1.0 if A <= 0.0 else min(1.0, max(0.0, (-B + math.sqrt(B * B + A * D)) / A))
            if s < 1.0:
                r.state.w = [mu.v_add(a, mu.v_scale(d, s)) for a, d in zip(w0, dw)]

    def _apply(self, cur, f, t, h):
        n_frames = self.runs[0].n_frames
        f1 = min(f + 1, n_frames - 1)
        touched = set()
        for (a, b), rest, strength in zip(self.pairs, self.rest, self.strength):
            alpha = 1.0 if strength >= 1.0 else 1.0 - (1.0 - strength) ** (h * LINK_RATE)
            ra, rb = self.runs[a], self.runs[b]
            ca, cb = cur[a], cur[b]
            for j in range(len(rest[f])):
                d0 = rest[f][j] + (rest[f1][j] - rest[f][j]) * t
                piv_a, tip_a = _kinematics(ra.state.q, ca[0], ca[3], ra.tips, ra.lengths)
                piv_b, tip_b = _kinematics(rb.state.q, cb[0], cb[3], rb.tips, rb.lengths)
                d_vec = mu.v_sub(tip_b[j], tip_a[j])
                d = mu.v_length(d_vec)
                if d <= d0 + 1.0e-9:
                    continue
                self.hits += 1
                move = alpha * (d - d0) * 0.5
                dirv = mu.v_scale(d_vec, 1.0 / d)
                sep = mu.v_dot(mu.v_sub(_tip_velocity(rb, piv_b, tip_b, j), _tip_velocity(ra, piv_a, tip_a, j)), dirv)
                dv = alpha * sep * 0.5 if sep > 0.0 else 0.0
                _turn_to(ra, j, piv_a[j], tip_a[j], mu.v_add(tip_a[j], mu.v_scale(dirv, move)), dirv, dv)
                _turn_to(rb, j, piv_b[j], tip_b[j], mu.v_sub(tip_b[j], mu.v_scale(dirv, move)), dirv, -dv)
                touched.add(a)
                touched.add(b)
        # the correction must not push a segment into a collider
        for k in touched:
            c = cur[k]
            if c[4]:
                self.runs[k].sim.collide(self.runs[k].state, c[0], c[3], c[4])

    # -- the cloth between linked chains vs spheres / capsules ---------------
    def cloth(self, cur, prev=None, h=None, iterations=2):
        """横のつながり makes the chains one cloth (a skirt): the two triangles
        between segment j of two neighbouring chains must stay outside the
        scene's spheres / capsules too, not only the controllers (a leg went
        through the skirt BETWEEN two chains).  The tips of the two segments
        are turned out along the contact normal, by as much as the contact
        point needs (shared by its weight on the tips), and their speed into
        the collider is removed.  A collider core that went through the cloth
        is pushed back to the side the cloth was on before (remembered per
        triangle and collider)."""
        if not hasattr(self, "_side"):
            self._side = {}
            # 布の当たり (cloth_collision) of both chains of a pair
            self._cloth_on = [all(getattr(s, "cloth_collision", True)
                                  for s in list(self.runs[a].settings_list) + list(self.runs[b].settings_list))
                              for a, b in self.pairs]
            self._apart = [self._parted(a, b) if on else frozenset()
                           for (a, b), on in zip(self.pairs, self._cloth_on)]
        if not any(self._cloth_on):
            return
        self._kin_cache = {}
        # The pushes may speed a chain up only as far as the colliders that
        # push it carry it (a leg kicking the skirt): up to moving everywhere
        # at the pushing collider's speed relative to the chain's pivot.
        # (Without a bound, a head sphere pressing on the short tip segments
        # of a ponytail's cloth doubled their speed at every push - more
        # pushes as the sub steps got finer - until it blew up.)
        w_before = [list(r.state.w) for r in self.runs]
        self._carry = [0.0] * len(self.runs)
        try:
            self._cloth(cur, prev, h, iterations)
        finally:
            self._no_energy(cur, w_before, self._carry)

    def _parted(self, a, b):
        """Indices of the spheres / capsules the cloth between chains a and b
        goes right through as animated, though they move with the chains'
        roots: two strands of hair whose roots are side by side at the parting
        and that open out to hang down on either side of the head.  There is no cloth
        across the head there: pushed out of it, a user's side strands stood
        off the face by up to 12 cm, also once everything had stopped, and
        spun (179 deg in a frame).  A leg under a skirt moves against the
        waist the skirt hangs from, so it still pushes the cloth."""
        ra, rb = self.runs[a], self.runs[b]
        frames = ra.ins[0].colliders if CLOTH_PARTED else None
        if not frames:
            return frozenset()
        deep, where, seen, spread = {}, {}, 0, 0.0
        for f in range(0, ra.n_frames, max(1, ra.n_frames // PARTED_FRAMES)):
            seen += 1
            rows = []
            for r in (ra, rb):
                rows.append([r.orig_pos[0][f]] + [self._pose_tip(r, j, f) for j in range(r.N)])
            gaps = [mu.v_length(mu.v_sub(x, y)) for x, y in zip(*rows)]
            spread += max(gaps) / max(gaps[0], 1.0e-6)
            cols = [c for c in (frames[f] or ()) if len(c) == 4 or col.is_ell(c)]
            for ci, c in enumerate(cols):
                q0 = mu.q_conj(ra.orig_rot[0][f])
                where.setdefault(ci, []).append((mu.q_rotate(q0, mu.v_sub(c[0], ra.orig_pos[0][f])), c[3]))
                e = col.as_ell(c)
                core = ((0.0, -e[8], 0.0), (0.0, e[8], 0.0))
                la, lb = ([col.ell_local(e, p) for p in row] for row in rows)
                for j in range(min(ra.N, rb.N)):
                    if not (ra.sim.collide_on[j] and rb.sim.collide_on[j]):
                        continue
                    near = min(mu.v_length(mu.v_sub(y, x)) for _s, x, y in
                               (col.segment_triangle(core[0], core[1], la[j], la[j + 1], lb[j + 1]),
                                col.segment_triangle(core[0], core[1], la[j], lb[j + 1], lb[j])))
                    if near < PARTED_DEPTH * e[7]:
                        deep[ci] = deep.get(ci, 0) + 1
                        break
        if not seen or spread / seen < PARTED_SPREAD:
            return frozenset()
        out = set()
        for ci, n in deep.items():
            p0 = where[ci][0][0]
            moved = max(mu.v_length(mu.v_sub(p, p0)) for p, _r in where[ci])
            if n > PARTED_SHARE * seen and moved < PARTED_MOVE * where[ci][0][1]:
                out.add(ci)
        return frozenset(out)

    def _cloth(self, cur, prev, h, iterations):
        for _ in range(iterations):
            moved = False
            for pi, (a, b) in enumerate(self.pairs):
                if not self._cloth_on[pi]:
                    continue
                ra, rb = self.runs[a], self.runs[b]
                ca, cb = cur[a], cur[b]
                cols = [c for c in (ca[4] or ()) if len(c) == 4 or col.is_ell(c)]
                if not cols:
                    continue
                self._cvel = _col_vel(ca[4], prev[a][4] if prev else None, h)
                n_j = min(ra.N, rb.N)
                thick_max = max(0.5 * (ra.sim.thickness[j] + rb.sim.thickness[j]) for j in range(n_j))
                near, near_key = None, None
                for j in range(n_j):
                    if not (ra.sim.collide_on[j] and rb.sim.collide_on[j]):
                        continue
                    if near_key is None or near_key[0] is not ra.state.q or near_key[1] is not rb.state.q:
                        near = self._near_colliders(ra, rb, ca, cb, cols, thick_max)
                        near_key = (ra.state.q, rb.state.q)
                    thick = 0.5 * (ra.sim.thickness[j] + rb.sim.thickness[j])
                    for ci, c in near:
                        if ci in self._apart[pi]:
                            continue
                        if self._cloth_one(pi, j, ci, c, ra, rb, ca, cb, thick):
                            moved = True
            if not moved:
                break

    def _near_colliders(self, ra, rb, ca, cb, cols, thick_max):
        """The colliders (index, collider) that can reach a quad of the pair:
        a broad phase on the bounding sphere (centre m, radius R) of both
        chains.  A quad's middle is within R of m and its points within 2R
        of its middle, so a collider farther than reach + 3R from m fails
        every quad's own broad phase (_cloth_one): skipping it changes nothing."""
        piv_a, tip_a = self._kin(ra, ca)
        piv_b, tip_b = self._kin(rb, cb)
        pts = list(piv_a) + list(tip_a) + list(piv_b) + list(tip_b)
        n = float(len(pts))
        m = (sum(p[0] for p in pts) / n, sum(p[1] for p in pts) / n, sum(p[2] for p in pts) / n)
        R = max(mu.v_length(mu.v_sub(p, m)) for p in pts)
        out = []
        for ci, c in enumerate(cols):
            center, axis, half, radius = c[:4]          # an "ell" collider: the capsule that contains it
            e0 = mu.v_sub(center, mu.v_scale(axis, half))
            e1 = mu.v_add(center, mu.v_scale(axis, half))
            _s, near, _k = col.closest_on_segments(e0, e1, m, m)
            if mu.v_length(mu.v_sub(near, m)) <= radius + thick_max + 3.0 * R + 1.0e-6:
                out.append((ci, c))
        return out

    def _cloth_ell(self, c, tri, thick, key):
        """_cloth_one for one triangle against an "ell" (non-uniformly scaled)
        collider: the same tests in the collider's unscaled space (an affine
        map keeps triangles triangles), the push in world space along the
        drawn surface's normal.  (need, normal, contact point) or None."""
        lr, lh = c[7], c[8]
        tl = tuple(col.ell_local(c, v) for v in tri)
        nt_l = mu.v_cross(mu.v_sub(tl[1], tl[0]), mu.v_sub(tl[2], tl[0]))
        ln = mu.v_length(nt_l)
        if ln < 1.0e-12:
            return None
        nt_l = mu.v_scale(nt_l, 1.0 / ln)
        _s, xl, yl = col.segment_triangle((0.0, -lh, 0.0), (0.0, lh, 0.0), *tl)
        dl_vec = mu.v_sub(yl, xl)
        dl = mu.v_length(dl_vec)
        y = col.ell_world_point(c, yl)
        x = col.ell_world_point(c, xl)
        pierced = dl < 1.0e-9
        if not pierced:
            across = mu.v_dot(dl_vec, nt_l)
            if abs(abs(across) - dl) < 1.0e-6 * max(1.0, dl):
                self._side[key] = 1 if across > 0.0 else -1      # in front of the face (local side)
        if pierced or (key in self._side and mu.v_dot(dl_vec, nt_l) * self._side[key] < 0.0
                       and abs(abs(mu.v_dot(dl_vec, nt_l)) - dl) < 1.0e-6 * max(1.0, dl)):
            side = self._side.get(key)
            if side is None:
                side = 1 if mu.v_dot(yl, nt_l) >= 0.0 else -1
            n = col.ell_world_normal(c, mu.v_scale(nt_l, side))
            return thick + col.ell_reach_along(c, n) - mu.v_dot(mu.v_sub(y, x), n), n, y
        # the triangle's point nearest the core (unscaled space): its exact distance to the drawn surface
        if not col.ell_near(c, y, thick):
            return None
        dist, _s, n = col.ell_surface(c, y)
        if dist >= thick:
            return None
        return thick - dist, n, y

    def _kin(self, r, cc):
        """_kinematics of run r, reused until its rotations change (_turn_to
        always puts a NEW list in state.q, so the list itself is the key)"""
        hit = self._kin_cache.get(id(r))
        if hit is not None and hit[0] is r.state.q:
            return hit[1]
        out = _kinematics(r.state.q, cc[0], cc[3], r.tips, r.lengths)
        self._kin_cache[id(r)] = (r.state.q, out)
        return out

    def _cloth_one(self, pi, j, ci, c, ra, rb, ca, cb, thick):
        piv_a, tip_a = self._kin(ra, ca)
        piv_b, tip_b = self._kin(rb, cb)
        pa, ta, tb, pb = piv_a[j], tip_a[j], tip_b[j], piv_b[j]
        center, axis, half, radius = c[:4]         # "ell": the capsule that contains it (broad phase)
        ell = col.is_ell(c)
        reach = radius + thick
        e0 = mu.v_sub(center, mu.v_scale(axis, half))
        e1 = mu.v_add(center, mu.v_scale(axis, half))
        # broad phase: the quad's bounding sphere against the capsule
        mid = mu.v_scale(mu.v_add(mu.v_add(pa, ta), mu.v_add(tb, pb)), 0.25)
        size = max(mu.v_length(mu.v_sub(x, mid)) for x in (pa, ta, tb, pb))
        _s, near, _k = col.closest_on_segments(e0, e1, mid, mid)
        if mu.v_length(mu.v_sub(near, mid)) > reach + size:
            return False
        best = None
        for ti, tri in enumerate(((pa, ta, tb), (pa, tb, pb))):
            if ell:
                hit = self._cloth_ell(c, tri, thick, (pi, j, ti, ci))
                if hit is not None and (best is None or hit[0] > best[0]):
                    best = hit + (ti, tri)
                continue
            nt = mu.v_cross(mu.v_sub(tri[1], tri[0]), mu.v_sub(tri[2], tri[0]))
            ln = mu.v_length(nt)
            if ln < 1.0e-12:
                continue
            nt = mu.v_scale(nt, 1.0 / ln)
            _s, x, y = col.segment_triangle(e0, e1, *tri)
            d = mu.v_sub(y, x)
            dist = mu.v_length(d)
            key = (pi, j, ti, ci)
            pierced = dist < 1.0e-9
            if not pierced:
                across = mu.v_dot(d, nt)
                if abs(abs(across) - dist) < 1.0e-6 * max(1.0, dist):
                    self._side[key] = 1 if across > 0.0 else -1      # in front of the face
            if pierced or (key in self._side and mu.v_dot(d, nt) * self._side[key] < 0.0
                           and abs(abs(mu.v_dot(d, nt)) - dist) < 1.0e-6 * max(1.0, dist)):
                # through the cloth: back to the side it was on (else away from the capsule's middle)
                side = self._side.get(key)
                if side is None:
                    side = 1 if mu.v_dot(mu.v_sub(y, center), nt) >= 0.0 else -1
                n = mu.v_scale(nt, side)
                need = reach - mu.v_dot(mu.v_sub(y, x), n)
            else:
                if dist >= reach:
                    continue
                n = mu.v_scale(d, 1.0 / dist)
                need = reach - dist
            if best is None or need > best[0]:
                best = (need, n, y, ti, tri)
        if best is None:
            return False
        need, n, y, ti, tri = best
        w = _barycentric(y, *tri)
        # weights of the corners: (pa, ta, tb, pb)
        wq = (w[0], w[1], w[2], 0.0) if ti == 0 else (w[0], 0.0, w[1], w[2])
        share = wq[1] + wq[2]                # on the tips (this level); the rest on the pivots
        # The pivots of this level are the tips of the level above: the
        # contact point moves by a (level j-1 turned: the whole quad moves)
        # + share * b (level j turned).  a + share b = need, split by the
        # weights, so the push changes smoothly while the contact point slides
        # from the bottom edge (share 1: b = need) to the top edge (share 0:
        # a = need).  (Before, contacts near the top edge were left alone and
        # sank in, then kicked by need / share as the contact moved down: the
        # skirt shook.)  The top level's pivots are the roots: b only.
        s = max(0.0, min(1.0, share))
        v_part = 1.0
        if j == 0 or not (ra.sim.collide_on[j - 1] and rb.sim.collide_on[j - 1]):
            if s < 0.15:
                return False                # at the roots
            # The pivots here are not moved by the cloth.  Where they are in
            # the collider themselves (a cape tied on inside the back), the
            # contact point is in because of them: only the tip edge (the same
            # point across, between the two tips) is kept out, the tips moved
            # by as much as it is in.  (Pushed by need / s, a cape whose roots
            # were 0.2-1.8 cm inside the back kicked its first segment - 41
            # turns of over 20 deg in a frame, up to 35 deg, 962 jitter flips;
            # now 0, 13 deg, 140.  Taking off only the roots' share of the
            # need left 950 flips.)
            wr = wq[0] + wq[3]
            if CLOTH_ROOT_EXCUSE and wr > 1.0e-9:
                pr = mu.v_scale(mu.v_add(mu.v_scale(pa, wq[0]), mu.v_scale(pb, wq[3])), 1.0 / wr)
                if self._depth(c, ell, e0, e1, reach, thick, pr) > 0.0:
                    pt = mu.v_scale(mu.v_add(mu.v_scale(ta, wq[1]), mu.v_scale(tb, wq[2])), 1.0 / s)
                    left = min(need, self._depth(c, ell, e0, e1, reach, thick, pt))
                    if left <= 0.0:
                        return False
                    # need / s = left on the tips, the speed into it by the same part
                    v_part = s * left / need
                    need = s * left
            fa, fb = 0.0, 1.0 / s
        else:
            den = (1.0 - s) ** 2 + s * s
            fa, fb = (1.0 - s) ** 2 / den, s / den
        cap = 0.5 * min(ra.lengths[j], rb.lengths[j])
        a_move, b_move = min(need * fa, cap), min(need * fb, cap)
        # the contact point's speed into the collider, RELATIVE to the moving
        # collider (a leg kicking the skirt carries it along; a leg moving
        # away does not stop it), removed with the same split
        v = self._corner_velocity(ra, rb, ca, cb, j, wq)
        if self._cvel is not None:
            vc = self._cvel(c, y)
            v = mu.v_sub(v, vc)
            # how fast this collider may carry the two chains (see cloth())
            carry = getattr(self, "_carry", None)
            if carry is not None:
                for idx, r in zip(self.pairs[pi], (ra, rb)):
                    carry[idx] = max(carry[idx], mu.v_length(mu.v_sub(vc, r.state.vp)))
        vin = mu.v_dot(v, n) * v_part
        a_vel = -vin * fa if vin < 0.0 else 0.0
        b_vel = -vin * fb if vin < 0.0 else 0.0
        if a_move > 0.0 or a_vel > 0.0:
            for r, cc in ((ra, ca), (rb, cb)):
                piv_r, _t = self._kin(r, cc)
                _turn_to(r, j - 1, piv_r[j - 1], piv_r[j], mu.v_add(piv_r[j], mu.v_scale(n, a_move)), n, a_vel)
        for r, cc in ((ra, ca), (rb, cb)):
            piv_r, tips_r = self._kin(r, cc)
            _turn_to(r, j, piv_r[j], tips_r[j], mu.v_add(tips_r[j], mu.v_scale(n, b_move)), n, b_vel)
        self.hits += 1
        return True

    @staticmethod
    def _depth(c, ell, e0, e1, reach, thick, p):
        """how far point ``p`` is inside collider ``c`` plus the thickness (> 0: in)"""
        if ell:
            return thick - col.ell_surface(c, p)[0]
        _s, cn, _k = col.closest_on_segments(e0, e1, p, p)
        return reach - mu.v_length(mu.v_sub(p, cn))

    def _corner_velocity(self, ra, rb, ca, cb, j, wq):
        """World velocity of the point of quad j with the corner weights
        ``wq`` (pa, ta, tb, pb)."""
        out = (0.0, 0.0, 0.0)
        for r, cc, w_piv, w_tip in ((ra, ca, wq[0], wq[1]), (rb, cb, wq[3], wq[2])):
            piv, tips = self._kin(r, cc)
            if w_piv:
                out = mu.v_add(out, mu.v_scale(_pivot_velocity(r, piv, j), w_piv))
            if w_tip:
                out = mu.v_add(out, mu.v_scale(_tip_velocity(r, piv, tips, j), w_tip))
        return out


def _col_vel(cols, cols_prev, h):
    """col_vel(collider, point) for the cloth: the velocity of a collider of
    ``cols`` at a point, from the same collider in ``cols_prev`` (the sub
    step before).  None when that is unknown."""
    if not cols or not cols_prev or not h or len(cols) != len(cols_prev):
        return None
    before = {id(c): b for c, b in zip(cols, cols_prev)}

    def vel(c, p):
        return col.collider_velocity(c, before.get(id(c)), p, h)
    return vel


def _q_dist(a, b):
    """about the angle (rad) between two rotations, exact to rounding (q_angle
    has ~4e-8 rad of noise on equal rotations)"""
    b = mu.q_align(b, a)
    return 2.0 * math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


def _mass_velocities(r, cur, w, vp):
    """velocity of every mass relative to the moving pivot (vp subtracted)
    for the angular velocities ``w`` (linear in w)"""
    piv, tipp = _kinematics(r.state.q, cur[0], cur[3], r.tips, r.lengths)
    out = []
    v = (0.0, 0.0, 0.0)
    for j in range(r.N):
        out.append(mu.v_add(v, mu.v_cross(w[j], mu.v_sub(tipp[j], piv[j]))))
        if j + 1 < r.N:
            v = mu.v_add(v, mu.v_cross(w[j], mu.v_sub(piv[j + 1], piv[j])))
    return out


def _kinetic(r, cur):
    """twice the kinetic energy of the chain's masses relative to its pivot"""
    piv, tipp = _kinematics(r.state.q, cur[0], cur[3], r.tips, r.lengths)
    e = 0.0
    for j in range(r.N):
        v = mu.v_sub(_tip_velocity(r, piv, tipp, j), r.state.vp)
        e += r.sim.m[j] * mu.v_dot(v, v)
    return e


def _barycentric(p, a, b, c):
    """weights of a, b, c for the point p (on / near triangle abc)"""
    v0, v1, v2 = mu.v_sub(b, a), mu.v_sub(c, a), mu.v_sub(p, a)
    d00, d01, d11 = mu.v_dot(v0, v0), mu.v_dot(v0, v1), mu.v_dot(v1, v1)
    d20, d21 = mu.v_dot(v2, v0), mu.v_dot(v2, v1)
    den = d00 * d11 - d01 * d01
    if abs(den) < 1.0e-18:
        return (1.0, 0.0, 0.0)
    v = (d11 * d20 - d01 * d21) / den
    w = (d00 * d21 - d01 * d20) / den
    return (1.0 - v - w, v, w)


def _tip_velocity(r, piv, tipp, j):
    """World velocity of the tip of segment j (inertial angular velocities)."""
    w = r.state.w
    v = r.state.vp
    for i in range(j):
        v = mu.v_add(v, mu.v_cross(w[i], mu.v_sub(piv[i + 1], piv[i])))
    return mu.v_add(v, mu.v_cross(w[j], mu.v_sub(tipp[j], piv[j])))


def _pivot_velocity(r, piv, j):
    """World velocity of the pivot of segment j (inertial angular velocities)."""
    w = r.state.w
    v = r.state.vp
    for i in range(j):
        v = mu.v_add(v, mu.v_cross(w[i], mu.v_sub(piv[i + 1], piv[i])))
    return v


def _turn_to(r, j, pivot, tip, target, dirv, dv):
    """Turn segment j of run r about its pivot so its tip moves towards
    ``target``, and slow its tip by ``dv`` along ``dirv``."""
    st = r.state
    st.q = list(st.q)
    st.w = list(st.w)
    v0 = mu.v_sub(tip, pivot)
    v1 = mu.v_sub(target, pivot)
    axis = mu.v_cross(v0, v1)
    s = mu.v_length(axis)
    rot = None
    if s > 1.0e-12:
        angle = math.atan2(s, mu.v_dot(v0, v1))
        rot = mu.q_from_rotvec(mu.v_scale(axis, angle / s))
        st.q[j] = mu.q_normalize(mu.q_mul(rot, st.q[j]))
    l2 = _len2(v0)
    if dv != 0.0 and l2 > 1.0e-12:
        # tip velocity change w x r = dv * dirv (its part across the segment)
        st.w[j] = mu.v_add(st.w[j], mu.v_scale(mu.v_cross(v0, mu.v_scale(dirv, dv)), 1.0 / l2))
    return rot


# ---------------------------------------------------------------------------
# 形を保つ: the curl pass (no gravity) turned to hang like the normal chain
# ---------------------------------------------------------------------------
def _centre(sim, q, p0, of):
    """mass centre of the chain (world rotations ``q``) relative to the root pivot"""
    _piv, tipp = _kinematics(q, p0, of, sim.tips, sim.L)
    m = sum(sim.m) or 1.0
    c = (0.0, 0.0, 0.0)
    for j in range(sim.N):
        c = mu.v_add(c, mu.v_scale(mu.v_sub(tipp[j], p0), sim.m[j] / m))
    return c


def _centre_from(sim, q, of, j):
    """mass centre of segments j .. N-1 (world rotations ``q``) relative to the pivot of segment j"""
    piv = (0.0, 0.0, 0.0)
    m = sum(sim.m[j:]) or 1.0
    c = (0.0, 0.0, 0.0)
    for i in range(j, sim.N):
        if i > j:
            piv = mu.v_add(piv, mu.q_rotate(q[i - 1], of[i]))
        tip = mu.v_add(piv, mu.v_scale(mu.q_rotate(q[i], sim.tips[i]), sim.L[i]))
        c = mu.v_add(c, mu.v_scale(tip, sim.m[i] / m))
    return c


def _turn_between(a, b):
    """the smallest rotation taking direction a to direction b"""
    la, lb = mu.v_length(a), mu.v_length(b)
    if la < 1.0e-9 or lb < 1.0e-9:
        return mu.Q_IDENTITY
    x = mu.v_cross(a, b)
    sx = mu.v_length(x)
    ang = math.atan2(sx, mu.v_dot(a, b))
    if sx < 1.0e-12:
        return mu.Q_IDENTITY        # same direction (straight opposite cannot happen at rest)
    return mu.q_from_rotvec(mu.v_scale(x, ang / sx))


def _turn_like(a, b, prev):
    """a rotation taking direction a to direction b.  The smallest one flips
    its axis when a and b are near opposite: a user's ponytail kept in shape
    turned by 106 deg in one frame (the head barely moved) - it flipped from
    its first soft controller down.  So the more a and b point apart (from
    90 deg to opposite), the more of the turn about b is taken from ``prev``
    (the turn of the previous frame) - of all the rotations taking a to b
    (the smallest one, then any turn about b), the one nearest it.  Up to
    90 deg it is the smallest one (no turn about b stays behind)."""
    q = _turn_between(a, b)
    la, lb = mu.v_length(a), mu.v_length(b)
    if prev is None or la < 1.0e-9 or lb < 1.0e-9:
        return q
    cos = mu.v_dot(a, b) / (la * lb)
    if cos >= 0.0:
        return q
    n = mu.v_scale(b, 1.0 / lb)
    d = mu.q_mul(prev, mu.q_conj(q))          # prev = d * q; d's part about b
    c = d[0] * n[0] + d[1] * n[1] + d[2] * n[2]
    tw = (n[0] * c, n[1] * c, n[2] * c, d[3])
    if mu.q_dot(tw, tw) < 1.0e-12:
        return q
    tw = mu.q_align(mu.q_normalize(tw), mu.Q_IDENTITY)
    k = min(1.0, math.acos(max(-1.0, cos)) / (0.5 * math.pi) - 1.0)
    return mu.q_normalize(mu.q_mul(mu.q_slerp(mu.Q_IDENTITY, tw, k), q))


def _slerp_as_given(a, b, t):
    """slerp from a to b along the way the signs of a and b give (the long way
    round when their dot product is negative; mu.q_slerp always goes short)"""
    d = max(-1.0, min(1.0, sum(x * y for x, y in zip(a, b))))
    if d > 0.9995:
        return mu.q_normalize(tuple(x + (y - x) * t for x, y in zip(a, b)))
    if d < -0.9995:
        return mu.q_slerp(a, b, t)      # the same rotation: the long way would be a full turn
    theta = math.acos(d)
    sn = math.sin(theta)
    wa, wb = math.sin((1.0 - t) * theta) / sn, math.sin(t * theta) / sn
    return mu.q_normalize(tuple(x * wa + y * wb for x, y in zip(a, b)))


def _keep_shape(r, z):
    """形を保つ: the result is the curl pass ``z`` (the animated shape swinging
    by its own inertia, no sag), turned about the root so that its centre of
    mass points where the normal chain's does (it still hangs, swings and
    drops by its weight as with 0 - tilting the head lets the curl drop).
    A bundle hanging from a simulated controller is not turned (its angle to
    the thick bundle is part of the hair's shape).  Blended by s per joint."""
    s = [p.shape_frac for p in r.P]
    sim = r.sim
    N, n = r.N, r.n_frames
    out = [list(x) for x in r.out_q]
    worst = 0.0
    prev_local = [None] * N
    prev_turn = None
    prev_out = None
    # The turn happens at the first joint gravity can bend (its spring weaker
    # than gravity's hold), not always at the root: the stiff joints above it
    # keep the normal pass.  (A user's ponytail with a stiff root (硬さ 100)
    # and a soft rest (the curve 0 from 25 %): turning the whole curl about the
    # root threw the stiff root segment up by 50 deg and the hair floated
    # above where it hangs.)  A chain stiff or soft all along turns at the
    # root as before.
    # A bundle hanging from a simulated controller keeps its angle to the
    # thick bundle (a stiff thin bundle sticking out sideways stays out), but
    # not where it is limp (硬さ about 0, e.g. by the stiffness curve): there it
    # turns too.  (With shape kept, the limp thin bundles of that ponytail did
    # not hang at all - they stayed where the animation put them.)
    if r.ins[0].hangs:
        pivot = next((i for i in range(N) if r.settings_list[i].stiffness <= LIMP_STIFFNESS), None)
    else:
        pivot = next((i for i in range(N) if sim.k[i] < r.k_grav[i]), 0)
    for f in range(n):
        p0, _qt0, _lt, of, _c = r.frame_inputs(f, 0.0) if f < n - 1 else r.frame_inputs(n - 2, 1.0)
        zq = [z.out_q[i][f] for i in range(N)]
        sq = [r.out_q[i][f] for i in range(N)]
        if pivot is not None:
            if pivot == 0:
                a, b = _centre(sim, zq, p0, of), _centre(sim, sq, p0, of)
            else:
                a, b = _centre_from(sim, zq, of, pivot), _centre_from(sim, sq, of, pivot)
            turn = _turn_like(a, b, prev_turn)
            # A curl whose centre is nearer its pivot than the sagged chain's
            # (curled back on itself) has less of a direction, and gravity
            # turns it less: the turn moves on from the previous frame's only
            # by that fraction.  (That ponytail: the curl pass folded over, its
            # centre 3.4 cm from the pivot (18 cm sagged) - its direction and
            # the turn swung over 100 deg in a frame.)
            la, lb = mu.v_length(a), mu.v_length(b)
            if prev_turn is not None and lb > 1.0e-9 and la < CURL_NEAR * lb:
                turn = mu.q_slerp(prev_turn, mu.q_align(turn, prev_turn), la / (CURL_NEAR * lb))
            if pivot == 0:
                zq = [mu.q_normalize(mu.q_mul(turn, x)) for x in zq]
            else:
                zq = sq[:pivot] + [mu.q_normalize(mu.q_mul(turn, x)) for x in zq[pivot:]]
            prev_turn = turn
        new = [None] * N
        for i in range(N):
            if i == 0:
                ls, lk = sq[0], zq[0]
            else:
                ls = mu.q_mul(mu.q_conj(sq[i - 1]), sq[i])
                lk = mu.q_mul(mu.q_conj(zq[i - 1]), zq[i])
            if s[i] <= 0.0:
                local = ls
            elif s[i] >= 1.0:
                local = lk
            else:
                # between the two shapes: of the two ways round, the one that
                # continues the previous frame.  (The shorter way flips when
                # the shapes are near 180 deg apart - a user's ponytail sagged
                # 144 deg - and the half-way pose jumped: with 50 the bundles
                # hanging from it were flung about until they blew up.)
                a = _slerp_as_given(ls, lk, s[i])
                b = _slerp_as_given(ls, tuple(-x for x in lk), s[i])
                if prev_local[i] is None:
                    local = mu.q_slerp(ls, mu.q_align(lk, ls), s[i])
                else:
                    local = a if mu.q_angle(a, prev_local[i]) <= mu.q_angle(b, prev_local[i]) else b
                prev_local[i] = local
            worst = max(worst, mu.q_angle(ls, lk))
            new[i] = mu.q_normalize(local if i == 0 else mu.q_mul(new[i - 1], local))
        # The kept shape is the curl turned about a pivot: the turn can carry
        # it into a collider both passes stayed out of (a user's hair, 形を保つ
        # 71: 28 % of the head sphere's radius deep for 5 frames; 0 kept out).
        # Push the result out as the passes do (root -> tip).
        if _c and any(sim.collide_on):
            # the side is kept by sliding in from the previous frame (below);
            # the animation's side here flipped a segment near the top of the
            # spine collider back and forth (60-84 deg for a frame)
            sim.prefer = None
            # A curl turned deep into a collider was pushed out on its own,
            # frame by frame: deep inside, the nearest way out flips from frame
            # to frame (a user's long hair, 形を保つ 93, the turned curl 9 cm
            # into the spine collider: the 2nd segment flipped 90 deg for one
            # frame).  The kept shape is moved there from the normal pass
            # (which stays out) in small steps, pushed out after each.
            if _inside(sim, new, p0, of, _c) > _inside(sim, sq, p0, of, _c) + KEEP_OUT_TOL:
                new = _out_towards(sim, prev_out if prev_out is not None else sq, new, p0, of, _c)
            st = _State(new, [(0.0, 0.0, 0.0)] * N, (0.0, 0.0, 0.0), p0)
            hits = sim.hits
            sim.collide(st, p0, of, _c)
            sim.hits = hits
            new = st.q
        prev_out = new
        for i in range(N):
            out[i][f] = new[i]
    r.out_q = out
    r.info["shape_sag_max"] = math.degrees(worst)


def _side_reference(r, col_frames, inside=None):
    """Per segment and frame: collider index -> the side of that sphere /
    capsule the segment's tip is on in the animation (from its core), as a
    direction in the frame of the chain's (animated) root, so it turns with
    what the chain hangs from.  (In the collider's own frame, a skirt in front
    of a thigh was sent down under the thigh once the knee came up.)
    Where the animated tip is inside a collider (a head-fixed strand when the
    character bends: a user's long hair went 8-11 cm into the waist and the
    legs), the side it was last on outside it holds; before the first time
    outside, the first side it is on.
    A strand down the back stays behind the back, a fringe in front - by the
    animation, nothing to set.  (Pushed out the nearest way, a user's long
    hair, 形を保つ 93, came out in front of the body.)
    `inside`: a list to get, per segment and frame, the set of colliders the
    animated tip is inside (None for a segment that does not collide)."""
    N, n = r.N, r.n_frames
    out = []
    for j in range(N):
        if not r.sim.collide_on[j]:
            out.append(None)
            if inside is not None:
                inside.append(None)
            continue
        th = r.sim.thickness[j]
        ins = []
        last = {}
        per = []
        first = {}
        for f in range(n):
            tip = _Linker._pose_tip(r, j, f)
            ins.append(set())
            for ci, c in enumerate(col_frames[f] or ()):
                if col.is_floor(c) or col.is_bone(c) or (len(c) > 5 and c[4] == "tri"):
                    continue
                if col.penetration(tip, [c], th) is not None:
                    ins[-1].add(ci)
                    continue
                if SIDE_IN_ROOT:
                    v = mu.v_sub(tip, col.core_point(c, tip))
                    ln = mu.v_length(v)
                    if ln < 1.0e-9:
                        continue
                    last[ci] = mu.q_rotate(mu.q_conj(r.orig_rot[0][f]), mu.v_scale(v, 1.0 / ln))
                else:
                    e = col.as_ell(c)
                    u = col.ell_local(e, tip)
                    ky = max(-e[8], min(e[8], u[1]))
                    v = (u[0], u[1] - ky, u[2])
                    ln = mu.v_length(v)
                    if ln < 1.0e-9:
                        continue
                    last[ci] = mu.v_scale(v, 1.0 / ln)
                first.setdefault(ci, last[ci])
            per.append(dict(last))
        for d in per:
            for ci, v in first.items():
                d.setdefault(ci, v)
        out.append(per)
        if inside is not None:
            inside.append(ins)
    return out


def _set_prefer(r, f, cols, swung=True):
    """sim.prefer for frame index ``f`` with the colliders ``cols`` (world
    directions of the remembered sides).  `swung`: a strand touching a
    collider far round from its side where the animation is outside it is
    taken to have swung round it (collision._side_exit) - not while settling
    at the start: it only falls from the animated pose there.  (Taken there
    too, a bundle of a user's hair settled differently in mayapy and jumped
    33 deg later on.)"""
    ref = getattr(r, "side_ref", None)
    if not ref or not cols:
        r.sim.prefer = None
        return
    f = max(0, min(r.n_frames - 1, f))
    q0 = r.orig_rot[0][f]
    ins = getattr(r, "side_in", None) or None
    pref = []
    for j in range(r.N):
        if ref[j] is None:
            pref.append(None)
            continue
        if SIDE_IN_ROOT:
            pref.append({ci: mu.q_rotate(q0, v) for ci, v in ref[j][f].items() if ci < len(cols)})
            continue
        d = {}
        for ci, v in ref[j][f].items():
            if ci >= len(cols):
                continue
            A = col.as_ell(cols[ci])[5]
            w = mu.v_add(mu.v_add(mu.v_scale(A[0], v[0]), mu.v_scale(A[1], v[1])), mu.v_scale(A[2], v[2]))
            ln = mu.v_length(w)
            if ln > 1.0e-12:
                w = mu.v_scale(w, 1.0 / ln)
                # the animation outside it now: the strand is taken to have swung
                # round where it touches it far round (collision._side_exit)
                outside = swung and ins is not None and ins[j] is not None and ci not in ins[j][f]
                d[ci] = ("outside", w) if outside else w
        pref.append(d)
    r.sim.prefer = pref


def _overlap_targets_out(r, col_frames, root_pos, root_tgt, loc_tgt, offs):
    """オーバーラップ: the pose the chain follows late is the animation pushed
    out of the colliders (frame by frame, with the same collision as the
    calculation; in place).  Its joint springs are stiff: pulled towards an
    animated pose inside the body (a user's hair went 8-11 cm into the
    waist), they fought the collision and the tips flailed - 37 turns of
    over 20 deg in a frame (preset values; with the bounce correction
    uncapped 140), now none.  Tried and dropped: moving the target there
    from last frame's in small steps along the surface (no better), and
    softening the springs of joints whose animation is inside instead (the
    soft tips flopped: up to 127 deg in a frame)."""
    sim, N = r.sim, r.N
    keep_sides, keep_prefer = sim.sides, sim.prefer
    sim.sides = [dict() for _ in range(N)]
    hits = sim.hits
    tips_f = []
    try:
        for f in range(len(root_tgt)):
            q = [root_tgt[f]]
            for i in range(1, N):
                q.append(mu.q_mul(q[i - 1], loc_tgt[i][f]))
            of = [None] + [offs[i][f] for i in range(1, N)]
            _set_prefer(r, f, col_frames[f], swung=False)
            st = _State(q, [(0.0, 0.0, 0.0)] * N, (0.0, 0.0, 0.0), root_pos[f])
            sim.collide(st, root_pos[f], of, col_frames[f])
            q = st.q
            tips_f.append(_kinematics(q, root_pos[f], of, sim.tips, sim.L)[1])
            root_tgt[f] = q[0]
            for i in range(1, N):
                loc_tgt[i][f] = mu.q_mul(mu.q_conj(q[i - 1]), q[i])
    finally:
        sim.sides, sim.prefer, sim.hits = keep_sides, keep_prefer, hits
    r.pose_tips = tips_f
    root_tgt[:] = _align_sequence(root_tgt)
    for i in range(1, N):
        loc_tgt[i][:] = _align_sequence(loc_tgt[i])


def _inside(sim, q, p0, of, cols):
    """deepest penetration (cm) of the segment tips that collide"""
    _piv, tipp = _kinematics(q, p0, of, sim.tips, sim.L)
    worst = 0.0
    for i in range(sim.N):
        if not sim.collide_on[i]:
            continue
        res = col.penetration(tipp[i], cols, sim.thickness[i])
        if res is not None:
            worst = max(worst, mu.v_length(mu.v_sub(res[0], tipp[i])))
    return worst


def _out_towards(sim, safe, q, p0, of, cols):
    """``q`` (world rotations), moved there from ``safe`` in small steps and
    pushed out after each: it slides along the colliders' surface from the
    side ``safe`` is on."""
    cur = list(safe)
    hits = sim.hits
    step = math.radians(KEEP_OUT_STEP_DEG)
    for _ in range(KEEP_OUT_STEPS):
        nxt = []
        for a, b in zip(cur, q):
            b = mu.q_align(b, a)
            ang = mu.q_angle(a, b)
            nxt.append(b if ang <= step else mu.q_normalize(mu.q_slerp(a, b, step / ang)))
        st = _State(nxt, [(0.0, 0.0, 0.0)] * sim.N, (0.0, 0.0, 0.0), p0)
        sim.collide(st, p0, of, cols)
        moved = max(mu.q_angle(a, b) for a, b in zip(cur, st.q))
        cur = st.q
        if moved < 1.0e-4:
            break
    sim.hits = hits
    return cur


# ---------------------------------------------------------------------------
class _State(object):
    def __init__(self, q, w, vp, p0):
        self.q = list(q)
        self.w = list(w)
        self.vp = vp
        self.piv_prev = p0


def _hang_angle(r, p0, qt0, lt, of):
    """the angle (rad) of the chain's middle (its animated tips' mean, seen
    from the root's pivot) to straight down, and that direction (or None)"""
    qa = [qt0]
    for i in range(1, r.N):
        qa.append(mu.q_mul(qa[i - 1], lt[i]))
    tips = _kinematics(qa, p0, of, r.tips, r.lengths)[1]
    c = mu.v_sub(mu.v_scale(reduce_add(tips), 1.0 / len(tips)), p0)
    cl = mu.v_length(c)
    if cl < 1.0e-9:
        return 0.0, None
    c = mu.v_scale(c, 1.0 / cl)
    return math.acos(min(1.0, max(-1.0, mu.v_dot(c, r.gdir)))), c


def _hang_root(r, p0, qt0, lt, of):
    """垂れ下がり: the root's animated rotation turned (the whole chain with
    it, as one shape) towards straight down by r.hang of the angle its middle
    is tilted past the first frame's (overlap.hang)."""
    ang, c = _hang_angle(r, p0, qt0, lt, of)
    over = ang - r.hang_ref
    if c is None or over <= 0.0:
        return qt0
    axis = mu.v_cross(c, r.gdir)
    al = mu.v_length(axis)
    if al < 1.0e-9:
        return qt0                    # straight up: no way down is the one
    rot = mu.q_from_axis_angle(mu.v_scale(axis, 1.0 / al), over * r.hang)
    return mu.q_normalize(mu.q_mul(rot, qt0))


def reduce_add(vs):
    x = y = z = 0.0
    for v in vs:
        x += v[0]
        y += v[1]
        z += v[2]
    return (x, y, z)

def _rise_shift(r, p0):
    """浮き上がり (overlap.rise): the chain's root going DOWN this frame (sitting,
    crouching) moves the lag's memory of the last two frames (where the tips
    and pivots were) down with it, all but 浮き上がり / 100 of it - the chain
    follows the body down instead of trailing up over its roots.  The memory
    is seen from a frame that goes down with the root: both move by this
    frame's descent (the one before was moved last frame already, when it was
    the last frame), so the descent is not in the motion the tips carry on
    either.  The body going up, or only
    moving across, is left to lag as before (a spun chain flares up as it
    did: taking off every lag that left a tip above its animated place took
    a fifth of a swung ponytail's swing)."""
    down = mu.v_dot(mu.v_sub(p0, r.rise_p0), r.gdir)
    r.rise_p0 = p0
    # the chain falls with the body only as fast as it can gather speed
    # (overlap.RISE_FALL): dropped quicker than that, the rest of the descent
    # stays in the lag and the chain goes up
    r.rise_v = down if r.rise_v is None else min(down, r.rise_v + r.rise_g)
    k = max(r.rise_v, 0.0) * (1.0 - r.rise)
    if k > 0.0:
        _carry(r, mu.v_scale(r.gdir, k))


def _carry(r, a):
    """the lag's memory of the last two frames moved by ``a``: the chain is
    carried along by it instead of left behind"""
    r.tip_now = [mu.v_add(x, a) for x in r.tip_now]
    r.piv_now = [mu.v_add(x, a) for x in r.piv_now]
    r.tip_before = [mu.v_add(x, a) for x in r.tip_before]
    r.piv_before = [mu.v_add(x, a) for x in r.piv_before]


def _gravity_turn(r, q, fa, i):
    """重力 (overlap.gravity): joint ``i`` (its swung rotation ``q[i]``, its
    animated one ``fa[i]``), pointing further from straight down than as
    animated, turns down on top of the lag as a pendulum would, gathering
    speed by how much higher it points (cos animated - cos now), never past
    its animated angle to straight down.  Held up by a collider (落下's
    fall_held) it is left there."""
    if r.fall_held[i]:
        r.grav_w[i] = 0.0
        return
    u = mu.q_rotate(q[i], r.tips[i])
    ua = mu.q_rotate(fa[i], r.tips[i])
    cu = min(max(mu.v_dot(u, r.gdir), -1.0), 1.0)
    ca = min(max(mu.v_dot(ua, r.gdir), -1.0), 1.0)
    room = math.acos(cu) - math.acos(ca)
    if room <= 1.0e-9:
        r.grav_w[i] = 0.0
        return
    r.grav_w[i] = min(r.grav_w[i] * r.grav_keep + r.grav_a * max(ca - cu, 0.0), room)
    axis = mu.v_cross(u, r.gdir)
    sn = mu.v_length(axis)
    if sn > 1.0e-9 and r.grav_w[i] > 0.0:
        q[i] = mu.q_normalize(mu.q_mul(mu.q_from_axis_angle(mu.v_scale(axis, 1.0 / sn), r.grav_w[i]), q[i]))
        r.grav_on[i] = True


def _travel_shift(r, p0, f):
    """移動の遅れ (overlap.travel): the chain is carried along with its root's
    move ACROSS gravity while the body is getting somewhere (walking;
    overlap.travel_ways), all but its share of it.  The speed it is carried at
    follows the root's only as quickly as overlap.TRAVEL_GATHER / TRAVEL_LOSE
    let it: what a quick start, a dash or a run moves more than that is
    lagged as before, and stopped suddenly the chain swings on.  Seen from a
    frame moving at that speed, as _rise_shift.  ``f``: the frame of ``p0``."""
    fps = float(r.ins[0].fps)
    d = mu.v_sub(p0, r.travel_p0)
    r.travel_p0 = p0
    want = (0.0, 0.0, 0.0)
    to = r.travel_to[f]
    if to is not None:
        way, most, share = to
        want = mu.v_scale(way, min(max(mu.v_dot(d, way), 0.0) * share, most))
    if r.travel_v is None:
        r.travel_v = want                         # it starts moving with the animation
    else:
        dv = mu.v_sub(want, r.travel_v)
        n = mu.v_length(dv)
        lim = (overlap.TRAVEL_LOSE if mu.v_dot(dv, r.travel_v) < 0.0 else overlap.TRAVEL_GATHER) / fps ** 2
        r.travel_v = mu.v_add(r.travel_v, mu.v_scale(dv, lim / n)) if n > lim else want
    _carry(r, mu.v_scale(r.travel_v, 1.0 - r.travel))


def _sag_offsets(r, p0, qt0, lt, of):
    """たわみ of a frame as each joint's own turn (in its animated frame): the
    whole chain turned about its root towards straight down, as one rigid
    shape (only the root joint's turn; curls and bends keep their shape -
    the user: 「たわみを入れるとカールとか崩れない？」「形のままにしないと」).
    The chain's middle (its animated tips' mean, seen from the root's pivot,
    as 根元の垂れ下がり) at the angle theta to straight down is turned by d =
    c sin(theta - d), c = overlap.sag: the root's spring holding the chain's
    weight.  Hanging straight down it is left as it is.  (Before 2026-12-15
    each joint was bent by its own angle to straight down: the joints lying
    across bent, those hanging did not, and curls opened.)
    Laid on the swung chain (_sag_apply) it turns that as it turns the
    animation, whichever way the chain has swung - bent before the swing
    instead, a drooping chain swung less (the user: 「たわみを大きくすると
    動き自体が小さくなる」)."""
    out = [(0.0, 0.0, 0.0, 1.0)] * r.N
    th, c = _hang_angle(r, p0, qt0, lt, of)
    if c is None or r.sag <= 0.0:
        return out
    axis = mu.v_cross(c, r.gdir)
    sn = mu.v_length(axis)
    if sn < 1.0e-9:
        return out
    lo, hi = 0.0, th
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        if mid - r.sag * math.sin(th - mid) < 0.0:
            lo = mid
        else:
            hi = mid
    rot = mu.q_from_axis_angle(mu.v_scale(axis, 1.0 / sn), 0.5 * (lo + hi))
    out[0] = mu.q_normalize(mu.q_mul(mu.q_conj(qt0), mu.q_mul(rot, qt0)))
    return out

def _sag_apply(q, D, undo=False):
    """the chain's world rotations ``q`` with each joint's たわみ turn ``D``
    added on its own (local) rotation - or taken off (``undo``)"""
    out = []
    for i in range(len(q)):
        d = mu.q_conj(D[i]) if undo else D[i]
        loc = q[0] if i == 0 else mu.q_mul(mu.q_conj(q[i - 1]), q[i])
        loc = mu.q_mul(loc, d)
        out.append(mu.q_normalize(loc if i == 0 else mu.q_mul(out[i - 1], loc)))
    return out


def _len2(v):
    return v[0] * v[0] + v[1] * v[1] + v[2] * v[2]


def _kinematics(q, p0, offs, tips, lengths):
    piv = [p0]
    for i in range(1, len(q)):
        piv.append(mu.v_add(piv[i - 1], mu.q_rotate(q[i - 1], offs[i])))
    tipp = [mu.v_add(piv[i], mu.v_scale(mu.q_rotate(q[i], tips[i]), lengths[i])) for i in range(len(q))]
    return piv, tipp


def _block(a, b):
    """3x3 block ``(a.b) I - b a^T`` (row-major list of 9)."""
    d = a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
    return [d - b[0] * a[0], -b[0] * a[1], -b[0] * a[2],
            -b[1] * a[0], d - b[1] * a[1], -b[1] * a[2],
            -b[2] * a[0], -b[2] * a[1], d - b[2] * a[2]]


def _solve_spd(A, b):
    """Cholesky solve of a symmetric positive definite system (lists)."""
    n = len(b)
    L = [[0.0] * n for _ in range(n)]
    for i in range(n):
        Li = L[i]
        Ai = A[i]
        for j in range(i + 1):
            Lj = L[j]
            s = Ai[j]
            for k in range(j):
                s -= Li[k] * Lj[k]
            if i == j:
                if s <= 0.0:
                    raise SolverError("チェーンの質量行列が正定値ではありません（長さか質量が 0 ですか？）。")
                Li[i] = math.sqrt(s)
            else:
                Li[j] = s / Lj[j]
    y = [0.0] * n
    for i in range(n):
        s = b[i]
        Li = L[i]
        for k in range(i):
            s -= Li[k] * y[k]
        y[i] = s / Li[i]
    x = [0.0] * n
    for i in range(n - 1, -1, -1):
        s = y[i]
        for k in range(i + 1, n):
            s -= L[k][i] * x[k]
        x[i] = s / L[i][i]
    return x


class _Stepper(object):
    """One semi-implicit Euler sub step of the coupled chain."""

    def __init__(self, N, masses, lengths, tips, grav, inertia, follow, k, c, drag=None, collide=None,
                 thickness=None, shape=None, hangs=False):
        self.N = N
        self.hangs = hangs
        self.shape = list(shape) if shape else [0.0] * N     # 形を保つ (0..1) per joint
        self.collide_on = list(collide) if collide else [False] * N
        self.thickness = list(thickness) if thickness else [0.0] * N
        self.hits = 0
        self.sides = [dict() for _ in range(N)]     # remembered side of every panel (collision.push_segment)
        # per segment: collider index -> world direction, the side of each sphere /
        # capsule it comes out on (set every sub step, see _side_reference), or None
        self.prefer = None
        self.m = masses
        self.drag = list(drag) if drag else [0.0] * N     # air drag per mass (1/s)
        self.L = lengths
        self.tips = tips
        self.g = grav
        self.inertia = inertia
        self.follow = follow
        self.k = k
        self.c = c
        # mass of everything strictly below segment i
        self.m_below = [sum(masses[i + 1:]) for i in range(N)]
        # 振れ幅の上限 (radians per joint, 0 = none) and the wall (set by _prepare)
        self.limit = [0.0] * N
        self.wall_k = [0.0] * N
        self.wall_c = [0.0] * N
        self.wall_hits = 0
        # how fast the twist of each joint is taken back to the animation
        # (1/s, set by _prepare; 0 where the joint's spring does it)
        self.twist_rate = [0.0] * N

    def _weighted_matrix(self, weights, r, ol, twist):
        """sum_j w_j J_j^T J_j (3N x 3N) for point masses with weights
        ``weights`` (the mass matrix for weights = masses)."""
        N = self.N
        below = [sum(weights[i + 1:]) for i in range(N)]
        n3 = 3 * N
        A = [[0.0] * n3 for _ in range(n3)]
        for i in range(N):
            blk = [x * weights[i] for x in _block(r[i], r[i])]
            if i < N - 1 and below[i] > 0.0:
                b2 = _block(ol[i], ol[i])
                blk = [x + below[i] * y for x, y in zip(blk, b2)]
            if twist:
                d = mu.v_scale(r[i], 1.0 / self.L[i])
                tw = weights[i] * self.L[i] * self.L[i]
                for a_ in range(3):
                    for b_ in range(3):
                        blk[3 * a_ + b_] += tw * d[a_] * d[b_]
            _put(A, i, i, blk)
            for k in range(i + 1, N):
                blk = [x * weights[k] for x in _block(ol[i], r[k])]
                if k < N - 1 and below[k] > 0.0:
                    b2 = _block(ol[i], ol[k])
                    blk = [x + below[k] * y for x, y in zip(blk, b2)]
                _put(A, i, k, blk)
                _put(A, k, i, [blk[0], blk[3], blk[6], blk[1], blk[4], blk[7], blk[2], blk[5], blk[8]])
        return A

    def step(self, st, prev, cur, h):
        N = self.N
        inv_h = 1.0 / h
        p0, qt0, lt, of, cols = cur
        _pp0, qt0_prev, lt_prev, _of_prev, _cols_prev = prev
        q, w = st.q, st.w

        # root pivot acceleration (pseudo force)
        vp_new = mu.v_scale(mu.v_sub(p0, st.piv_prev), inv_h)
        ap = mu.v_scale(mu.v_sub(vp_new, st.vp), inv_h)
        st.vp = vp_new
        st.piv_prev = p0

        piv, tipp = _kinematics(q, p0, of, self.tips, self.L)
        r = [mu.v_sub(tipp[i], piv[i]) for i in range(N)]               # pivot -> own mass
        ol = [mu.v_sub(piv[i + 1], piv[i]) for i in range(N - 1)] + [None]  # pivot -> next pivot

        # target rotations / rates (child targets ride on the simulated parent)
        tgt_rate_local = [mu.v_scale(mu.q_to_rotvec(mu.q_align(mu.q_mul(qt0, mu.q_conj(qt0_prev)), mu.Q_IDENTITY)), inv_h)]
        for i in range(1, N):
            tgt_rate_local.append(mu.v_scale(mu.q_to_rotvec(mu.q_align(mu.q_mul(lt[i], mu.q_conj(lt_prev[i])), mu.Q_IDENTITY)), inv_h))
        qt = [qt0] + [mu.q_mul(q[i - 1], lt[i]) for i in range(1, N)]
        w_tot = []
        w_tgt = []
        for i in range(N):
            if i == 0:
                wt = tgt_rate_local[0]
            else:
                wt = mu.v_add(w_tot[i - 1], mu.q_rotate(q[i - 1], tgt_rate_local[i]))
            w_tgt.append(wt)
            w_tot.append(mu.v_add(w[i], mu.v_scale(wt, self.follow[i])))

        # joint torques, linearised implicit Euler in the joint velocity:
        #   tau' = k e - (c + h k) (D w' + phi)      D w = w_i - w_{i-1}
        # (phi = the rest of the relative velocity: target rate, Follow)
        f = [(0.0, 0.0, 0.0)] * N
        cimp = [self.c[i] + h * self.k[i] for i in range(N)]
        for i in range(N):
            e = mu.q_to_rotvec(mu.q_align(mu.q_mul(qt[i], mu.q_conj(q[i])), mu.Q_IDENTITY))
            v_rel = mu.v_sub(w_tot[i], w_tgt[i])
            # explicit part evaluated with the current velocity; the implicit
            # correction -h C' D a is moved to the left hand side below
            tau = mu.v_sub(mu.v_scale(e, self.k[i]), mu.v_scale(v_rel, cimp[i]))
            f[i] = mu.v_add(f[i], tau)
            if i > 0:
                f[i - 1] = mu.v_sub(f[i - 1], tau)
        # 振れ幅の上限: each segment is held near its ANIMATED world orientation
        # (the animation carried by the animated head, not by the simulated
        # parent): beyond WALL_START x the limit a soft wall (a spring growing
        # with the cube of the way into the band, plus damping that takes the whip's
        # energy) pulls the segment back.  Linearised implicit like the joints
        # (diagonal only), so it is stable however hard it gets.
        wall_diag = None
        if any(x > 0.0 for x in self.limit):
            wall_diag = [0.0] * N
            qa, wa = qt0, tgt_rate_local[0]
            for i in range(N):
                if i > 0:
                    wa = mu.v_add(wa, mu.q_rotate(qa, tgt_rate_local[i]))
                    qa = mu.q_mul(qa, lt[i])
                if self.limit[i] <= 0.0:
                    continue
                e = mu.q_to_rotvec(mu.q_align(mu.q_mul(qa, mu.q_conj(q[i])), mu.Q_IDENTITY))
                th = mu.v_length(e)
                th0 = WALL_START * self.limit[i]
                if th <= th0:
                    continue
                span = self.limit[i] - th0
                u = (th - th0) / span
                p = WALL_POWER
                # torque k span u^p (k at the limit, growing past it), its slope
                # k p u^(p-1) is the implicit stiffness
                k_lin = self.wall_k[i] * p * u ** (p - 1.0)
                # the damping acts on the whole motion relative to the animation,
                # also on the way back (tried: damping only while the swing grows,
                # with 0.3 of it on the way back - the spring then threw the
                # ponytail back: 74 deg in one frame)
                c_w = WALL_DAMP * self.wall_c[i] * min(1.0, u) + h * k_lin
                tau = mu.v_sub(mu.v_scale(e, self.wall_k[i] * span * u ** p / th),
                               mu.v_scale(mu.v_sub(w_tot[i], wa), c_w))
                f[i] = mu.v_add(f[i], tau)
                wall_diag[i] = h * c_w
                self.wall_hits += 1
        # point mass forces (gravity, pivot pseudo force, centripetal, air drag)
        cent_acc = (0.0, 0.0, 0.0)
        v_through = vp_new                        # world velocity of the current pivot
        has_drag = any(x > 0.0 for x in self.drag)
        F = []
        for j in range(N):
            cj = mu.v_add(cent_acc, mu.v_cross(w[j], mu.v_cross(w[j], r[j])))
            a = mu.v_sub(mu.v_sub(self.g[j], mu.v_scale(ap, self.inertia[0])), cj)
            if has_drag and self.drag[j] > 0.0:
                # air drag opposes the WORLD velocity of the mass (explicit
                # part; the implicit part is added to the matrix below)
                v_mass = mu.v_add(v_through, mu.v_cross(w_tot[j], r[j]))
                a = mu.v_sub(a, mu.v_scale(v_mass, self.drag[j]))
            F.append(mu.v_scale(a, self.m[j]))
            if j < N - 1:
                cent_acc = mu.v_add(cent_acc, mu.v_cross(w[j], mu.v_cross(w[j], ol[j])))
                v_through = mu.v_add(v_through, mu.v_cross(w_tot[j], ol[j]))
        F_below = (0.0, 0.0, 0.0)
        for i in range(N - 1, -1, -1):
            gi = mu.v_cross(r[i], F[i])
            if i < N - 1:
                gi = mu.v_add(gi, mu.v_cross(ol[i], F_below))
            f[i] = mu.v_add(f[i], gi)
            F_below = mu.v_add(F_below, F[i])
        # the twist inertia m L^2 about each segment's axis turns with the
        # segment: its gyroscopic term -d/dt(I) w = -m L^2 (d.w) (w x d).
        # (Without it the chain gained energy whenever a segment swung and
        # twisted at once: short segments flailed and blew up with low Damping.)
        for i in range(N):
            d = mu.v_scale(r[i], 1.0 / self.L[i])
            tw = self.m[i] * self.L[i] * self.L[i]
            f[i] = mu.v_sub(f[i], mu.v_scale(mu.v_cross(w[i], d), tw * mu.v_dot(d, w[i])))

        # mass matrix (+ h * drag matrix: implicit air drag)
        A = self._weighted_matrix(self.m, r, ol, twist=True)
        if has_drag:
            Ad = self._weighted_matrix([m_ * c_ * h for m_, c_ in zip(self.m, self.drag)], r, ol, twist=False)
            for row, drow in zip(A, Ad):
                for jj in range(len(row)):
                    row[jj] += drow[jj]
        # implicit joint stiffness / damping: + h D^T C' D
        for i in range(N):
            ci = h * cimp[i]
            for a_ in range(3):
                A[3 * i + a_][3 * i + a_] += ci
                if i > 0:
                    A[3 * (i - 1) + a_][3 * (i - 1) + a_] += ci
                    A[3 * i + a_][3 * (i - 1) + a_] -= ci
                    A[3 * (i - 1) + a_][3 * i + a_] -= ci
        if wall_diag:
            for i in range(N):
                if wall_diag[i] > 0.0:
                    for a_ in range(3):
                        A[3 * i + a_][3 * i + a_] += wall_diag[i]
        rhs = []
        for v in f:
            rhs.extend(v)
        acc = _solve_spd(A, rhs)

        # integrate (inertial part), then Follow carry root -> tip
        new_q = []
        for i in range(N):
            wi = (w[i][0] + acc[3 * i] * h, w[i][1] + acc[3 * i + 1] * h, w[i][2] + acc[3 * i + 2] * h)
            w[i] = wi
            new_q.append(mu.q_normalize(mu.q_mul(mu.q_from_rotvec(mu.v_scale(wi, h)), q[i])))
        # the twist about each segment's own axis goes back towards the
        # animation (turning a segment about its axis does not move its mass)
        if any(x > 0.0 for x in self.twist_rate):
            for i in range(N):
                if self.twist_rate[i] <= 0.0:
                    continue
                a = 1.0 - math.exp(-self.twist_rate[i] * h)
                d = mu.v_normalize(mu.q_rotate(new_q[i], self.tips[i]), (1.0, 0.0, 0.0))
                tq = qt0 if i == 0 else mu.q_mul(new_q[i - 1], lt[i])
                qe = mu.q_align(mu.q_mul(tq, mu.q_conj(new_q[i])), mu.Q_IDENTITY)
                ang = 2.0 * math.atan2(qe[0] * d[0] + qe[1] * d[1] + qe[2] * d[2], qe[3])
                new_q[i] = mu.q_normalize(mu.q_mul(mu.q_from_rotvec(mu.v_scale(d, ang * a)), new_q[i]))
                v_tw = mu.v_dot(mu.v_sub(w[i], w_tgt[i]), d)
                w[i] = mu.v_sub(w[i], mu.v_scale(d, v_tw * a))
        if any(x > 0.0 for x in self.follow):
            for i in range(N):
                if self.follow[i] <= 0.0:
                    continue
                if i == 0:
                    old_t, new_t = qt0_prev, qt0
                else:
                    old_t = mu.q_mul(q[i - 1], lt_prev[i])
                    new_t = mu.q_mul(new_q[i - 1], lt[i])
                dqt = mu.q_align(mu.q_mul(new_t, mu.q_conj(old_t)), mu.Q_IDENTITY)
                new_q[i] = mu.q_normalize(mu.q_mul(mu.q_slerp(mu.Q_IDENTITY, dqt, self.follow[i]), new_q[i]))
        st.q = new_q
        if cols:
            self.collide(st, p0, of, cols)

    def _hold_shape_unused(self, f, r, ol):
        """形を保つ: gravity does not bend the joints between controllers.
        Joint j (j >= 1, and the root joint of a chain that hangs from a
        simulated controller) holds up s of the gravity load of everything
        below it at the CURRENT pose, so the springs keep the animated shape
        of this moment (a tilted neck is part of it): a curl does not sag.
        The chain root still carries the whole weight (it hangs / swings and
        falls with the head as before); the inertia of the head's motion still
        bends the chain.
        (Holding the load of the ANIMATED pose made a curl held up level an
        upside-down pendulum: it flipped over (180 deg) when swung up.)"""
        N = self.N
        F_below = (0.0, 0.0, 0.0)
        load = (0.0, 0.0, 0.0)
        for i in range(N - 1, -1, -1):
            Fi = mu.v_scale(self.g[i], self.m[i])
            g_i = mu.v_cross(r[i], Fi)
            if i < N - 1:
                g_i = mu.v_add(g_i, mu.v_cross(ol[i], F_below))
            F_below = mu.v_add(F_below, Fi)
            load = mu.v_add(load, g_i)            # gravity torque of segments i .. N-1
            if i == 0 and not self.hangs:
                break
            s = self.shape[i]
            if s <= 0.0:
                continue
            tau = mu.v_scale(load, -s)
            f[i] = mu.v_add(f[i], tau)
            if i > 0:
                f[i - 1] = mu.v_sub(f[i - 1], tau)

    def start_outside(self, st, p0, of, cols, passes=4):
        """Push the start pose out of the colliders, root -> tip.  A pushed
        segment turns everything below it by the same rotation (the shape is
        kept), so no joint is bent by the push."""
        q, w = st.q, st.w
        pushed = False
        for _ in range(passes):
            moved = False
            pivot = p0
            for i in range(self.N):
                if i > 0:
                    pivot = mu.v_add(pivot, mu.q_rotate(q[i - 1], of[i]))
                if not self.collide_on[i]:
                    continue
                q_new, w[i], hit = col.push_segment(q[i], w[i], pivot, self.tips[i], self.L[i],
                                                    cols, self.thickness[i], iterations=4,
                                                    prefer=self.prefer[i] if self.prefer else None)
                if not hit:
                    continue
                d = mu.q_mul(q_new, mu.q_conj(q[i]))
                q[i] = q_new
                for j in range(i + 1, self.N):
                    q[j] = mu.q_normalize(mu.q_mul(d, q[j]))
                moved = True
            if not moved:
                break
            pushed = True
        self.sides = [dict() for _ in range(self.N)]
        return pushed

    def collide(self, st, p0, of, cols):
        """Push every segment tip out of the colliders, root -> tip (a pushed
        segment moves the pivots below it)."""
        q, w = st.q, st.w
        pivot = p0
        for i in range(self.N):
            if i > 0:
                pivot = mu.v_add(pivot, mu.q_rotate(q[i - 1], of[i]))
            if self.collide_on[i]:
                q[i], w[i], hit = col.push_segment(q[i], w[i], pivot, self.tips[i], self.L[i],
                                                   cols, self.thickness[i], sides=self.sides[i],
                                                   prefer=self.prefer[i] if self.prefer else None)
                self.hits += int(hit)


def _put(A, i, k, blk):
    r0, c0 = 3 * i, 3 * k
    for a in range(3):
        row = A[r0 + a]
        for b in range(3):
            row[c0 + b] = blk[3 * a + b]
