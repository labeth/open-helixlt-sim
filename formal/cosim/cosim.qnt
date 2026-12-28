// -*- mode: Bluespec; -*-
// Quantum co-simulation scheduling (crates/board/src/cosim.rs Board::run_until_with / step_to,
// Io::call, advance_pair, catch_up; docs/architecture.md "Co-simulation"; docs/user-guide.md
// §3 timing modes): with --exact no synchronous call or signal reaches its receiver later
// than the 100 ns threshold, and the two DSPs stay within the lockstep bound of each other.
//
// Abstractions: three chips in board order, the host (0) and the two DSPs (1, 2), which are
// lockstep partners. Time is in integer units. A chip's run is a sequence of points: at each
// it may make a synchronous call or send a signal to another chip at its own current time.
// Chip models themselves (instructions, peripherals) are not modelled; overshoot by part of an
// instruction (late_tolerance) is taken as 0. The idle-time jump is not modelled (it only
// happens when no chip has an event before the jump target).
module cosim {
  const Q: int           // quantum
  const L: int           // lockstep bound (one link word in --exact), 0 = no lockstep
  const THRESH: int      // lateness counted as late (LATE_CALL_PS)
  const HORIZON: int     // time to simulate
  const MAXEV: int       // calls and signals per run

  pure val CHIPS = 0.to(2)
  pure def partner(c: int): int = if (c == 1) 2 else if (c == 2) 1 else -1

  var now: int -> int    // local time of each chip
  var end: int           // end of the current quantum
  var cur: int           // chip being run in board order (3: the quantum is complete)
  var nev: int
  var maxLate: int       // largest lateness of a call or signal (receiver ahead of its time)
  var maxPairLate: int   // the same, for calls and signals between the lockstep partners
  var maxSkew: int       // largest |now(1) - now(2)| while both run in lockstep

  pure def abs(x: int): int = if (x < 0) -x else x

  action init = all {
    // slot 3 is a dummy, so that every lookup in the translated guards is defined
    now' = 0.to(3).mapBy(_ => 0), end' = Q, cur' = 0, nev' = 0, maxLate' = 0, maxPairLate' = 0,
    maxSkew' = 0,
  }

  // The chip being run, or (in a lockstep pair) the member behind, advances to `t`.
  // advance_pair: while the pair runs in lockstep, a member runs only up to the other's time
  // plus L, the one behind first.
  def mayRunTo(c: int, t: int): bool =
    t > now.get(c) and t <= end and
    (L == 0 or c == 0 or t <= now.get(3 - c) + L)

  def pairActive(c: int): bool = L > 0 and partner(c) >= 0

  // a chip of the pair being run: either member (the one behind first) can move
  def runner(c: int): Set[int] =
    if (pairActive(c)) Set(1, 2).filter(x => now.get(x) < end) else Set(c)

  // run the current chip (or its partner) to a point t, then optionally a call / signal to
  // `dst` at t (dst = 3: none; sync: a call, which first brings the callee to t)
  action runWith(x: int, t: int, dst: int, sync: bool): bool = all {
    cur < 3, runner(cur).contains(x), mayRunTo(x, t),
    dst == 3 or (dst != x and nev < MAXEV),
    val has = dst < 3
    val d = if (has) dst else x
    val n1 = now.set(x, t)
    // Io::call: a lockstep partner answers at its own time without running; any other callee
    // is first caught up to t (if it is behind)
    val inStep = pairActive(x) and d == partner(x)
    val caught = if (has and sync and not(inStep) and n1.get(d) < t) n1.set(d, t) else n1
    // advance_pair(callee, partner, t, 0): the callee's lockstep partner comes along to
    // within L of t
    val pd = 3 - d
    val n2 = if (has and sync and not(inStep) and L > 0 and d > 0 and caught.get(pd) < t - L)
               caught.set(pd, t - L) else caught
    val late = if (has and n2.get(d) > t) n2.get(d) - t else 0
    val skew = abs(n2.get(1) - n2.get(2))
    all {
      now' = n2,
      maxLate' = if (late > maxLate) late else maxLate,
      maxPairLate' = if (has and partner(x) == d and late > maxPairLate) late else maxPairLate,
      maxSkew' = if (L > 0 and skew > maxSkew) skew else maxSkew,
      nev' = if (has) nev + 1 else nev,
    },
    end' = end, cur' = cur,
  }
  action run_ = {
    nondet x = CHIPS.oneOf()
    nondet t = 1.to(HORIZON).oneOf()
    nondet dst = 0.to(3).oneOf()
    nondet sync = Set(false, true).oneOf()
    runWith(x, t, dst, sync)
  }

  // the current chip (and its partner when paired) has reached the end: next in order
  action nextChip = all {
    cur < 3, runner(cur).forall(x => now.get(x) >= end),
    cur' = cur + 1,
    now' = now, end' = end, nev' = nev, maxLate' = maxLate, maxPairLate' = maxPairLate,
    maxSkew' = maxSkew,
  }

  action nextQuantum = all {
    cur == 3, end + Q <= HORIZON,
    end' = end + Q, cur' = 0,
    now' = now, nev' = nev, maxLate' = maxLate, maxPairLate' = maxPairLate, maxSkew' = maxSkew,
  }

  action step = any { run_, nextChip, nextQuantum }

  // ---- properties ----
  // Nothing reaches its receiver more than one quantum late.
  val lateWithinQuantum = maxLate <= Q
  // Between the lockstep partners, within the lockstep bound.
  val pairWithinBound = L == 0 or (maxPairLate <= L and maxSkew <= L)
  // --exact: nothing counted as late (quantum <= threshold).
  val noLateCall = maxLate <= THRESH
  val safety = lateWithinQuantum and pairWithinBound
}

// --exact: 100 ns steps (2 units of 50 ns), lockstep 1 link word (1 unit), threshold 100 ns
module cosimExact { import cosim(Q = 2, L = 1, THRESH = 2, HORIZON = 6, MAXEV = 3).* }
// default / fast: steps longer than the threshold (here 2x), no lockstep: calls and signals
// may be late by up to a quantum, as docs/user-guide.md §3 says
module cosimDefault { import cosim(Q = 4, L = 0, THRESH = 2, HORIZON = 8, MAXEV = 2).* }
