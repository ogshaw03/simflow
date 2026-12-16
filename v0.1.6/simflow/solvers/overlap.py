# -*- coding: utf-8 -*-
"""作り方「オーバーラップ」: overlap made from three animator values instead
of physical ones (pure Python, no Maya).

The controllers are solved by the same solvers as the simulation (chains:
chain_solver, single controllers: spring_solver), so collision, 横のつながり,
適用率 and the bake are the same.  Only the physical constants are made here:

* no gravity, every controller as heavy (mass 1);
* each joint is a spring towards its animated pose ``w^2`` and its masses are
  braked against their WORLD velocity ``D`` (an air drag; the simulation's
  damping works against the velocity relative to the animation and leaves
  no lag behind a steady motion).  A joint turning steadily then lags
  ``tau = D / w^2`` seconds behind, and settles with the damping ratio
  ``zeta = D / (2 w)``:  w = 2 zeta / tau,  D = 4 zeta^2 / tau;
* 遅れ (frames) is how late the TIP follows: the joints' lags add up along
  the chain, so it is shared between the joints as 遅れの分け方 (a curve,
  root -> tip, as the simulation's 硬さのカーブ) draws it - flat: evenly;
  the old 先ほど大きく value was a straight line up to the tip (100: the tip
  joint TIP_RATIO x the root joint);
* 戻りの強さ 0..100: how quickly it gets back to its pose after a stop,
  never past it (return_pull); the joints are critically damped.

A chain's joints carry the part below them, which moves faster the further
out it is: chain_constants() gives the chain one drag and sets each joint's
spring from the chain's rest pose so that every joint lags its share
(measured: the tip of chains of 2-8 lags 3.85-3.87 frames for 遅れ 4, of a
chain of 5 3.05 / 6.05 for 3 / 6; a single controller 0.9 / 2.9 / 5.9 for
1 / 3 / 6).
"""
from __future__ import annotations

import math

from ..core import curve
from ..core.settings import TIP_RATIO, tip_curve  # noqa: F401 (TIP_RATIO: 先ほど大きく 100, tip / root lag)

ZETA_CALM = 1.0          # 戻りの強さ 0: critically damped
ZETA_BOUNCY = 0.2        # 戻りの強さ 100 (0.15: past the pose by 1.8 x the lag after a stop)
# a chain: the joints damp each other - zeta x 1 / (1 + CHAIN_ZETA x
# min(n - 1, CHAIN_ZETA_N)), so a chain overshoots too (without it, chains
# of 5 / 8 did not overshoot at 戻りの強さ 30).  Capped: lowered with the
# whole length of a user's 10-joint hair strands, the joints rang wherever
# the collider pushed them (戻りの強さ 25: 140 turns of over 20 deg in a frame;
# capped at 2: none, at 4: none / 28 with 遅れ 8 戻りの強さ 60)
# 0.25 before JOINT_ZETA; that damps a chain's bounce too (chains of 2-8 at
# 戻りの強さ 30-60 hardly overshot), 1.0 gives it back (overshoot after a stop,
# 戻りの強さ 30 / 60: chain of 2 0.04 / 0.34, of 3 0.26 / 0.70, of 5 0.13 / 0.48,
# of 8 0.03 / 0.25 x the lag; the same 戻りの強さ now bounces a long chain
# as 4 x it did - the long hair preset: 戻りの強さ 10)
CHAIN_ZETA = 1.0
CHAIN_ZETA_N = 2
REACH_MAX = 8.0         # a chain joint far out from the root: its drag counted at most x this
MIN_LAG = 1.0e-3        # seconds (a joint with no lag share at all is still a stiff spring)
# a chain: each joint's swing against its parent is damped with this ratio
# (on top of the world drag).  The drag alone left the light tip joints of a
# soft chain free to whip about their parents: the user's long hair with 遅れ
# 48 / 戻りの強さ 30 turned its tips by over 20 deg in a frame 371 times (the
# simulation of the same hair: 7); with 1 (not the root joint, whose bounce
# is the chain's): 11 at 遅れ 60 and the same bounce, and the hair moves as far
# as the simulation (the tips 46 deg off the animation on average, the
# simulation 44; 0.3 / 0.5: 160 / 79 turns).  It does not slow a steady turn
# (the joints do not turn against each other then), only a joint swinging
# against its parent.
JOINT_ZETA = 1.0
MIN_FRAME_LAG = 1.0e-3   # frames: a joint lagging less follows the animation exactly
# the frame step: the joints below a chain's root keep at most 1 - this of
# their motion of the last frame.  Without it the joints of a user's 10-joint
# hair strands swung each other on (遅れ 20 / 戻りの強さ 30: turns of over 20
# deg in a frame 375 times, up to 46 deg, where the animation turns at most 4)
# 戻りの強さ 0 .. 100: FRAME_SWING_DAMP .. FRAME_SWING_DAMP_BOUNCY.  With the
# joints swinging about their pivots (INERTIA) one value did not do: 0.9 took
# the bounce out of chains (戻りの強さ 30: none), 0.5 gave it back but made the
# long hair at 戻りの強さ 0 flail (39 turns of over 20 deg in a frame, 0.9: 1).
FRAME_SWING_DAMP = 0.9
FRAME_SWING_DAMP_BOUNCY = 0.3
# the frame step: the joints below a chain's root swing about their own
# pivots (carried along by their parents) and stay behind by this part of
# their own pivot's move in the frame (their inertia).  Behind the chain
# root's move instead (all joints at once), the lag did not travel down the
# chain: the user's long hair bent as one C (「根元から末端にかけて遅れていって
# ほしい」「途中で S 字に」): the tip segments' turns followed the root
# segment's 7 frames late (the simulation 23; 遅れ 40: 6), bent both ways at
# once by over 10 deg in 10 % of the frames (the simulation 20 %).  Behind
# their own pivots: 24 frames, 51 %; tips 33 deg off the animation (0.6: 34 /
# 8 turns of over 20 deg in a frame, 0.8: 38 / 35).  All in the world, as
# スプリングマジック (1.0): the move of the pivots made each joint's lag, and
# the joints' own steps had to be shortened by their reach to keep the tip's
# lag - the user's long hair took its lagging shape far too quickly
# (「遅れたシルエットになるまでが速い」「クイックイ」: 遅れ 25 at 63 % after 8
# frames; its tips' turn speed changing twice the simulation's).  About the
# pivot only (0): the lag builds up in 17 frames but the hair barely moved as
# the body moved (tips 15 deg off the animation on average, the simulation
# 44).  0.5: 45 deg, 1 turn of over 20 deg in a frame (the simulation 7), the
# turn speed changing a little less than the simulation's (0.3: 34 deg, 0.6:
# 49 deg / 12 turns).
INERTIA = 0.5


def inertia(settings_list):
    """How much of its pivot's move a joint below the root stays behind:
    the chain's 振られ方 (overlap_swing) / 100; 50 = INERTIA."""
    v = getattr(settings_list[0], "overlap_swing", None)
    if v is None:
        return INERTIA
    return min(max(float(v), 0.0), 100.0) / 100.0


# オーバーシュート (overshoot): each joint's followed tip gets an offset that the
# animation slowing down drives - o'' = -w^2 o - 2 zeta w o' + g x (the
# tip's deceleration along its motion), per frame; w = OVERSHOOT_W / 遅れ, so
# the chain swings past and back at the pace it follows (the joints' own
# lags are a share of 遅れ: 戻りの強さ on them made a quick flick, back from
# the peak in 5 frames for 遅れ 6, 4 deg/frame where the chain came up at 6).
# Chain of 5, 遅れ 6, a 60 deg turn eased in 12 frames, then held:
# オーバーシュート 50 / 100 -> 15 / 30 % past, back from the peak in 13 frames, at
# most 0.9 / 1.7 deg a frame; the tip half way as late as without it (12 F).
# Only slowing down drives it: speeding up, the chain is as late as without.
OVERSHOOT_W = 1.0
OVERSHOOT_ZETA = 0.5


def overshoot(settings_list):
    """オーバーシュート (overlap_overshoot) -> (gain, omega per frame, zeta), or None
    for 0."""
    v = min(max(float(getattr(settings_list[0], "overlap_overshoot", 0.0) or 0.0), 0.0), 100.0)
    if v <= 0.0:
        return None
    lag = max(float(settings_list[0].overlap_delay), 1.0)
    return v / 100.0, OVERSHOOT_W / lag, OVERSHOOT_ZETA


# the animated tip's motion that drives オーバーシュート is smoothed over this x 遅れ
# frames (a first-order filter).  Unsmoothed, the deceleration (a second
# difference of the tip's path) of a held pose with a little jitter or
# breathing drove the offset every other frame - only slowing down counts,
# so it never averaged out - and the offset grows to 遅れ^2 x the drive (on
# a user's ponytail, 遅れ 15, オーバーシュート 100, with the root's offset over the
# chain's length (chain_solver) as well: after the head stopped the hair
# turned 0.67 deg a frame on average, before both 2.46, swinging +-50 deg).
OVERSHOOT_SMOOTH = 0.25


def overshoot_smoothing(settings_list):
    """the filter's share per frame (1 = none) for the chain's 遅れ"""
    lag = max(float(settings_list[0].overlap_delay), 1.0)
    return 1.0 / (1.0 + OVERSHOOT_SMOOTH * lag)


def fling(settings_list):
    """遠心力 (overlap_fling) / 100: the part of the centripetal acceleration
    of a joint's tip (the bend of its path, per frame^2) it is pushed the
    other way each frame; 1 = as a free mass would fly out.  0 = none."""
    v = getattr(settings_list[0], "overlap_fling", 0.0) or 0.0
    return min(max(float(v), 0.0), 100.0) / 100.0


# たわみ (overlap_sag): the user's 「重力による下方向への形状変化」 - the whole chain
# is turned about its root towards straight down as one rigid shape (curls
# keep their shape: 「形のままにしないと」, 2026-12-15), as a spring at the root
# holding the chain's weight would: by d where d = c sin(theta - d) (theta:
# the angle of the chain's middle to straight down, c: SAG_MAX x たわみ / 100),
# so a chain lying across droops the most and one hanging straight down is
# left alone (chain_solver._sag_offsets).  It replaces 下への引き (overlap_pull;
# removed 2026-12-11: 「下への引きは無しにして」).
# SAG_MAX 1.8: a level chain at たわみ 50 / 100 turns 40 / 57 deg down (the
# joint-by-joint bend before had its tip joint 32 / 54 deg down, its root 11 /
# 21); a chain 48 deg off straight down hangs 26 / 17 deg off.  (The
# joint-by-joint bend had 0.4; 3 at first was far too strong - 「数値が少し
# 変わるだけで動きが大きく変わる」.)
SAG_MAX = 1.8


def sag(settings_list):
    """たわみ (overlap_sag) -> c of the chain's turn at its root (0 .. SAG_MAX), or None for 0."""
    v = min(max(float(getattr(settings_list[0], "overlap_sag", 0.0) or 0.0), 0.0), 100.0)
    return v / 100.0 * SAG_MAX if v > 0.0 else None


# 根元の垂れ下がり (overlap_hang; 垂れ下がり before 2026-12-11): the overlap follows the animated pose, so a head
# tilted slowly carried the ponytail tilted with it (40 deg of tilt: the tip
# 40 deg off straight down).  The user: 「落ちついた動きで首を傾けた場合ポニテなどは下に
# 垂れ下がるはず」.  The chain's pose is turned about its root, as one rigid
# shape (curls and a full root keep their shape), back towards the angle to
# straight down that its middle had on the first frame: by this share of
# the angle it was tilted past that.  Tilted less than that (towards straight
# down) it is left alone.  The overlap follows that pose late as before, so a
# quick move still swings.
def hang(settings_list):
    """根元の垂れ下がり -> the share 0..1, or None for 0.  Since 2026-12-16 it is
    the 重力 (overlap_gravity): one slider for all that pulls down."""
    v = min(max(float(getattr(settings_list[0], "overlap_gravity", 0.0) or 0.0), 0.0), 100.0)
    return v / 100.0 if v > 0.0 else None


# 浮き上がり (overlap_rise, 2026-12-11): the lag trails behind the body's move
# in every direction, so a body going down slowly (sitting) left the hair's
# tips above where the animation puts them, and with a long 遅れ over their
# roots (hair hanging 15 deg back: a joint turned 114 deg, the tip up 16 cm
# with 遅れ 15).  The user: 「ゆっくり腰を落として座るようなアニメーションの時に髪の毛の遅れ
# によって髪の毛が上に上がってしまう」.  Of the chain root's going DOWN only this
# share is lagged (chain_solver._rise_shift: gravity holds the hair down, it
# follows the body down); going up and moving across lag as before (a tail
# still trails down on the way up, a spun ponytail still flares).  100 = as
# before.
RISE_DEFAULT = 0.0
# The descent is followed only as fast as a weight falls: gathering at most
# this much speed (cm/s^2; a quarter of 1 G: light hair the air holds up - with
# half of 1 G a 40 cm sit in 10 frames lifted the tips by 1.4 cm only).
# A body dropped quicker leaves the rest of its descent in the lag, so the
# hair goes up (the user: 「勢いよく腰を下げたときにはちゃんと髪の毛があがるように」).
# A 40 cm sit, eased, 24 fps, 遅れ 15: 30 frames 0 cm, 16: 0.6, 12: 3.9, 8: 17.
RISE_FALL = 0.25 * 980.665


# 落下 (2026-12-15): the overlap has no gravity, so a joint the lag left ABOVE
# its animated place (hair flung up by a landing, a quick sit, a sudden stop)
# came down only at the pace of 遅れ: a 32 cm strand stayed over 2 cm up for
# 22 frames after a landing at 遅れ 15, 76 at 遅れ 60 (the user: 「なぜか浮いたまま」).
# Above its place a joint's tip now comes down at least as fast as a weight
# falls from where it stopped going down (cm/s^2; half of 1 G, as the user
# sets the simulation's gravity), never below its place.  Below it, or moving
# across, the lag is as before.
FALL = 0.5 * 980.665


# 重力 (overlap_gravity, 2026-12-16): 落下 alone left the overlap with no weight
# (the user: 「重力感が無い」) - it only acts once a tip stopped going up and
# up to its place, losing its speed whenever the lag lifted it again, and the
# lag keeps ~10 % of a frame's motion: a 32 cm strand flung 24 cm up by a run
# stopped short came back in 51-87 frames (the simulation at 0.5 G: 4-16).
# With 重力 a joint pointing further from straight down than as animated turns
# down on top of the lag as a rigid pendulum of the chain's length would
# (2/3 of it), gathering speed by how much higher it points (cos animated -
# cos now: a hanging joint swung a little to the side is left to the lag),
# never past its animated angle to straight down.  100 = 1 G.
# The air (GRAVITY_AIR): the root moving, that speed is lost by e^-(AIR x cm
# moved) a frame - with none, the strand of a steady run hung straight down
# within a second (the lag lifts it a little a frame, the fall gathers on).
# Stopped, it falls freely.  That run-stop: 23 cm up while running at 0,
# 18 at 50, 14 at 100; back from its peak in 44 frames at 50 (87 at 0, 23
# with no air); a hop in 10 (19).  遠心力 / 移動の遅れ / 浮き上がり lift a
# little less the higher it is.
GRAVITY_G = 980.665                  # cm/s^2 at 100
GRAVITY_AIR = 0.03                   # 1/cm the root moves (a 350 cm/s run at 24 fps: keeps 64 % a frame)


def gravity(settings_list):
    """重力 (overlap_gravity) -> the acceleration in cm/s^2 (0 = none)."""
    v = getattr(settings_list[0], "overlap_gravity", 0.0)
    v = 0.0 if v is None else v
    return min(max(float(v), 0.0), 100.0) / 100.0 * GRAVITY_G


def rise(settings_list):
    """浮き上がり (overlap_rise) -> the share 0..1 of the upward lag kept."""
    v = getattr(settings_list[0], "overlap_rise", RISE_DEFAULT)
    v = RISE_DEFAULT if v is None else v
    return min(max(float(v), 0.0), 100.0) / 100.0


# 移動の遅れ (overlap_travel, 2026-12-14): the lag also trails behind a steady
# walk: with 遅れ 15 a 50 cm strand stood out level behind the body at 1.3 m/s.
# The user: 「歩きみたいなゆっくり前に進むような動きのときは髪の毛が後ろにおいてかれたりしないはず」.
# The chain is carried along with the root's move ACROSS gravity
# (chain_solver._travel_shift), all but this share of it, where:
# * the body is getting somewhere (travel_ways): over TRAVEL_WINDOW seconds
#   before and after, it moved nearly straight on (TRAVEL_STRAIGHT: the way made
#   good / the path gone, not at all .. whole).  A body swaying on the spot is
#   lagged as before - carried along with every slow move the hair of a
#   swaying body was dead (no S shape) - and walking it keeps its sway across;
# * not much quicker than over that time (TRAVEL_BURST x): a turned head's or a
#   side step's quick move is left to the lag;
# * at most TRAVEL_MAX fast (a brisk walk): a run still leaves the hair behind;
# * gathering speed at most TRAVEL_GATHER (as RISE_FALL; a start to 1.3 m/s in
#   0.8 s: followed whole), losing it at most TRAVEL_LOSE - stopped quicker,
#   the chain swings on forwards.
TRAVEL_DEFAULT = 0.0
TRAVEL_WINDOW = 1.0                  # s
TRAVEL_STRAIGHT = (0.5, 0.9)
TRAVEL_BURST = 1.5
TRAVEL_GATHER = 0.25 * 980.665       # cm/s^2
TRAVEL_LOSE = 0.5 * 980.665          # cm/s^2
TRAVEL_MAX = 200.0                   # cm/s


def travel_ways(pos, gdir, fps):
    """Where the chain's root (``pos`` per frame) is getting to: per frame
    (unit direction across gravity, the fastest the chain is carried that way
    per frame, the share it is carried 0..1), or None for nowhere."""
    flat = []
    for p in pos:
        k = _dot(p, gdir)
        flat.append((p[0] - k * gdir[0], p[1] - k * gdir[1], p[2] - k * gdir[2]))
    n = len(flat)
    gone = [0.0]
    for p, q in zip(flat, flat[1:]):
        gone.append(gone[-1] + math.dist(p, q))
    w = max(1, int(round(TRAVEL_WINDOW * fps)))
    lo, hi = TRAVEL_STRAIGHT
    out = []
    for k in range(n):
        # straight on: over the whole window, moved inwards at the ends of the
        # range (cut off there, the last half of a swing counted as a move)
        a = min(max(k - w, 0), max(n - 1 - 2 * w, 0))
        b = min(a + 2 * w, n - 1)
        path = gone[b] - gone[a]
        share = smoothstep((math.dist(flat[a], flat[b]) / path - lo) / (hi - lo)) if path > 1.0e-9 else 0.0
        # the way: as many frames before as after (along a curve the way of a
        # window to one side points elsewhere: the hair of a body walking round
        # a 1.5 m curve swung out 32 cm at the ends of the range)
        h = max(min(w, k, n - 1 - k), w // 2)
        a, b = max(k - h, 0), min(k + h, n - 1)
        way = [y - x for x, y in zip(flat[a], flat[b])]
        net = math.sqrt(_dot(way, way))
        if share <= 0.0 or net <= 1.0e-9:
            out.append(None)
            continue
        out.append((tuple(x / net for x in way), min(TRAVEL_BURST * net / (b - a), TRAVEL_MAX / fps), share))
    return out


def travel(settings_list):
    """移動の遅れ (overlap_travel) -> the share 0..1 of a calm move the chain lags
    behind: the square of the slider, as a strand soon stands out level (a
    quarter of a walk's speed already leaves it 32 of 51 cm behind)."""
    v = getattr(settings_list[0], "overlap_travel", TRAVEL_DEFAULT)
    v = TRAVEL_DEFAULT if v is None else v
    return (min(max(float(v), 0.0), 100.0) / 100.0) ** 2


def smoothstep(x):
    x = min(max(x, 0.0), 1.0)
    return x * x * (3.0 - 2.0 * x)


def zeta(bounce=None):
    """The joints' damping ratio: always ZETA_CALM (critically damped, no
    overshoot).  戻りの強さ used to lower it (100: ZETA_BOUNCY) and so made the
    chain bounce past its pose; the user: 「戻りの強さは元の形状に戻ろうとする力
    のみにして戻る力が強くてもオーバーシュートしないように」 - the overshoot is
    オーバーシュート's alone now (overshoot()), 戻りの強さ is return_pull()."""
    return ZETA_CALM


# 戻りの強さ (overlap_bounce): how quickly the chain gets back to its pose once
# the animation stops (or turns back), never past it.  While the animation
# moves on steadily, the chain lags 遅れ as before.  When the animated chain
# end moves slower than it did over the last 遅れ frames (return_share), that
# part of the lag is left over, and each joint is pulled up to RETURN_MAX more
# of the rest of the way back each frame, losing at least as much of its
# motion as keeps it from swinging past (critical_keep).  0: it comes back at
# the pace it followed, as 戻りの強さ 0 did.
RETURN_MAX = 0.5
RETURN_HOLD = 0.8        # the pull back eases off by this a frame once nothing is left over


def return_pull(settings_list):
    """戻りの強さ (overlap_bounce) -> the share of the way back pulled per frame
    at most (0 .. RETURN_MAX), or None for 0."""
    v = min(max(float(getattr(settings_list[0], "overlap_bounce", 0.0) or 0.0), 0.0), 100.0)
    return v / 100.0 * RETURN_MAX if v > 0.0 else None


def return_share(v_now, v_lag):
    """How much of the chain's lag is left over from a motion that has
    stopped or turned back, 0..1: ``v_now`` the animated chain end's motion
    this frame, ``v_lag`` its motion smoothed over 遅れ (what the lag the
    chain has now was built by).  Moving on as fast: 0; slower: the part it
    slowed down by; stopped or turned back: 1; speeding up: 0.  Only the
    speed counts, not the turn of the path (along a curve the smoothed motion
    points elsewhere: compared as vectors, a steady turn of 遅れ 12 lagged
    8.8 frames instead of 13.6)."""
    vv = v_lag[0] * v_lag[0] + v_lag[1] * v_lag[1] + v_lag[2] * v_lag[2]
    if vv <= 1.0e-18:
        return 0.0
    if v_now[0] * v_lag[0] + v_now[1] * v_lag[1] + v_now[2] * v_lag[2] <= 0.0:
        return 1.0
    nn = v_now[0] * v_now[0] + v_now[1] * v_now[1] + v_now[2] * v_now[2]
    return min(max(1.0 - math.sqrt(nn / vv), 0.0), 1.0)


def critical_keep(s):
    """The least ``d`` (the part of its motion a joint loses each frame) with
    which the frame step pulled the part ``s`` of the way does not swing past
    its target: (1 - s)(2 - d)^2 >= 4 (1 - d)."""
    c = 1.0 - min(max(float(s), 0.0), 1.0)
    if c <= 1.0e-12:
        return 1.0
    m = 4.0 * (1.0 - c) / c
    return min(1.0, (-m + math.sqrt(m * m + 4.0 * m)) / 2.0)


def shares(n, tip):
    """Share of the tip's lag of each of ``n`` joints (root first, sum 1).
    ``tip``: the 遅れの分け方 curve (points, root x 0 -> tip x 1; each joint
    takes the curve's height at i / (n - 1)), or a 先ほど大きく value 0..100
    (its straight line, settings.tip_curve).  A curve at 0 everywhere shares
    it evenly."""
    if n <= 1:
        return [1.0]
    pts = tip_curve(tip) if isinstance(tip, (int, float)) else tip
    w = [max(curve.evaluate(pts, i / (n - 1.0)), 0.0) for i in range(n)]
    s = sum(w)
    if s <= 1.0e-9:
        return [1.0 / n] * n
    return [x / s for x in w]

def _discrete_zeta(s, d):
    """damping ratio of the frame step  e' = (1 - s) (e + (1 - d) (e - e_prev))
    (its poles as a continuous system's: -ln|z| / |ln z|)."""
    a = (1.0 - s) * (2.0 - d)
    b = (1.0 - s) * (1.0 - d)
    disc = a * a - 4.0 * b
    if disc >= 0.0:
        return 1.0 + math.sqrt(disc)        # real poles: critically / over-damped (grows with it)
    mod = math.sqrt(b)
    if mod <= 0.0:
        return 1.0
    ang = math.atan2(math.sqrt(-disc), a)
    lr = -math.log(mod)
    return lr / math.hypot(lr, ang)


def frame_constants(lag, zeta_):
    """(s, d) of one joint for the frame step (スプリングマジック型): every
    frame its tip keeps (1 - d) of its last frame's motion and is pulled the
    part s of the way to where the animation puts it.  Turning steadily it
    then lags  d (1 - s) / s  frames; s is searched so that the step settles
    with the damping ratio ``zeta_`` (as near as d <= 1 allows)."""
    lag = float(lag)
    if lag <= MIN_FRAME_LAG:
        return 1.0, 1.0
    best = None
    for k in range(600):
        s = 10.0 ** (-6.0 + 6.0 * k / 600.0)          # 1e-6 .. 1 (log steps: long lags need tiny s)
        d = lag * s / (1.0 - s)
        if d > 1.0:
            break
        err = abs(_discrete_zeta(s, d) - zeta_)
        if best is None or err < best[0]:
            best = (err, s, d)
    if best is None:                       # lag too short for any s: follow almost fully
        return 1.0 / (1.0 + lag), 1.0
    return best[1], best[2]


def chain_frame_constants(settings_list, reach=None):
    """(s, d) per joint for a chain (or one controller): 遅れ shared out by
    先ほど大きく, every joint settling with the 戻りの強さ's damping ratio.

    ``reach`` per joint (>= 1): how far its tip is from the chain's root, in
    its own lengths.  The chain turning about its root, the joint's tip is
    carried by its pivot too, and the step leaves it behind by its lag times
    that whole way: the joint's own lag is its share / reach (without it the
    tip of a chain of 5 lagged 2.9 x 遅れ)."""
    n = len(settings_list)
    s0 = settings_list[0]
    total = max(float(s0.overlap_delay), 0.0)
    z = zeta()
    reach = list(reach) if reach else [1.0] * n
    floor = FRAME_SWING_DAMP
    out = []
    for i, (sh, rc) in enumerate(zip(shares(n, s0.overlap_tip_curve), reach)):
        lag = total * sh / rc
        s, d = frame_constants(lag, z)
        if i > 0 and d < floor and lag > MIN_FRAME_LAG:
            # the joints below the root keep little of their motion (the root's
            # bounce is the chain's): the pull for the same lag
            d = floor
            s = d / (lag + d)
        out.append((s, d))
    return out


def bend_limits(settings_list):
    """曲がりの上限 per joint (radians, root first) or None (no limit): the
    chain's ``overlap_bend`` shared evenly by its joints.  (Tried: more of it
    on the tip joints, as 先ほど大きく - the tips of a user's long hair then
    whipped more: 122 turns of over 20 deg in a frame for 47.)"""
    n = len(settings_list)
    total = max(float(getattr(settings_list[0], "overlap_bend", 0.0) or 0.0), 0.0)
    if total <= 0.0 or n == 0:
        return None
    return [math.radians(total) / n] * n


BEND_KNEE = 0.5          # a joint bends freely up to this part of its limit, then ever more stiffly


def soft_limit(angle, limit):
    """``angle`` (>= 0) held under ``limit`` softly: unchanged up to
    BEND_KNEE x limit, then bending ever harder towards the limit (a tanh;
    smooth, no hard stop that would bounce the joint back)."""
    knee = BEND_KNEE * limit
    if angle <= knee:
        return angle
    room = limit - knee
    return knee + room * math.tanh((angle - knee) / room)


def joint_constants(settings_list, fps, reach=None):
    """(omega, drag) per joint (rad/s, 1/s) for a chain (or one controller)
    whose joints have the SimSettings ``settings_list``.  The chain's lag is
    its root joint's 遅れ / 先ほど大きく (a chain has one set of values).

    ``reach`` per joint (>= 1, default 1): when the whole chain turns about
    its root, the masses below joint i move faster than they would turning
    about joint i - by sum m (r_i . r_0) / sum m |r_i|^2 (r_i from joint i,
    r_0 from the root) - and the drag on them turns joint i that much
    further.  With it, the joint's equation is
        I th'' + D I th' + k th = D (reach I) W
    for the chain turning at W: lag tau = D reach I / k and damping ratio
    zeta = D I / (2 sqrt(k I))  ->  w = 2 zeta reach / tau,
    D = 4 zeta^2 reach / tau.  (Without it the tip of a chain of 5 lagged
    2.3 x 遅れ.)"""
    n = len(settings_list)
    s0 = settings_list[0]
    total = max(float(s0.overlap_delay), 0.0) / float(fps)
    reach = list(reach) if reach else [1.0] * n
    out = []
    for sh, s, rc in zip(shares(n, s0.overlap_tip_curve), settings_list, reach):
        tau = max(total * sh, MIN_LAG)
        z = zeta()
        w = 2.0 * z * rc / tau
        out.append((w, 4.0 * z * z * rc / tau))
    return out


def chain_constants(settings_list, fps, masses, lever, lever0):
    """(drag per mass, joint spring k, joint inertia I) for a chain.

    ``lever[i][j]``: vector from joint i's pivot to mass j (j >= i);
    ``lever0[j]``: from the root's pivot to mass j (the rest pose).
    One drag D for the whole chain (it moves through one medium).  Turning
    the whole chain about its root at W, the masses below joint i move at
    |r_0j| W, so the drag turns the joint by about  D reach_i I_i W  (reach_i
    = sum m |r_ij| |r_0j| / sum m |r_ij|^2, kept to 1 .. REACH_MAX); the
    spring  k_i = D reach_i I_i / tau_i  makes it lag its share tau_i of 遅れ.
    Its own swing is braked by D I_i: damping ratio zeta_i = sqrt(D tau_i /
    reach_i) / 2.  D is set so that the median joint has the chain's zeta.
    (Tried: a drag per mass solved joint by joint for the exact lag and
    zeta - on a user's curved hair the drags of most joints came out 0 and
    the short, bent-back tip joints of a strand had almost no spring: the
    tip flailed, up to 179 deg in a frame.)"""
    n = len(settings_list)
    s0 = settings_list[0]
    total = max(float(s0.overlap_delay), 0.0) / float(fps)
    sh = shares(n, s0.overlap_tip_curve)
    z = zeta() / (1.0 + CHAIN_ZETA * min(n - 1, CHAIN_ZETA_N))
    inertia, reach, tau = [], [], []
    for i in range(n):
        I = sum(masses[j] * _dot(lever[i][j], lever[i][j]) for j in range(i, n))
        far = sum(masses[j] * math.sqrt(_dot(lever[i][j], lever[i][j]) * _dot(lever0[j], lever0[j]))
                  for j in range(i, n))
        inertia.append(max(I, 1.0e-12))
        reach.append(min(REACH_MAX, max(1.0, far / max(I, 1.0e-12))))
        tau.append(max(total * sh[i], MIN_LAG))
    ratio = sorted(rc / t for rc, t in zip(reach, tau))[n // 2]
    D = 4.0 * z * z * ratio
    k = [D * rc * I / t for rc, I, t in zip(reach, inertia, tau)]
    return [D] * n, k, inertia


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def apply(params, settings_list, fps, reach=None):
    """Put the overlap constants into the PhysicalParams ``params`` (one per
    joint; in place).  Returns the list of (omega, drag)."""
    consts = joint_constants(settings_list, fps, reach)
    for p, (w, d) in zip(params, consts):
        p.overlap = True
        p.mass = 1.0
        p.omega = w
        p.omega2 = w * w
        p.zeta = 0.0                     # no damping relative to the animation: the drag does it all
        p.follow = 0.0
        p.air_drag = d
        p.gravity = (0.0, 0.0, 0.0)
        p.gravity_mag = 0.0
        p.side = 0.0
        p.shape_frac = 0.0
        p.start_state = "animated"
        p.omega_t = p.omega_r = w
        p.c_t = p.c_r = 0.0
        # the drag brakes the swing only (the tip's velocity): the twist about
        # the bone's own axis is damped against the animation instead (one
        # controller; a chain has its own twist rate) - undamped, the twist of
        # an ear kept swinging and the loop never repeated itself (1.8 deg)
        p.twist_c = d                    # 2 zeta w: the same damping ratio as the swing
    return consts
