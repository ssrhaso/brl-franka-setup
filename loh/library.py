"""The library of hands: one entry for each hand seen so far, and recall of the hands that come back (numpy only).

Data. A reading is (cmd [5, 2], prev [5, 2], eff [2], cov [2, 2]): the raw command block, the raw block executed
before it, the block sum that the sensor read, and the covariance of that reading.

Sources. On the readings D of the current segment, every stored entry k and a "new" source compete:

    log w(k, h)   = log pi_k   + log p(h | entry k) + log Z(D | h, map prior = posterior of h on entry k)
    log w(new, h) = log pi_new + log p_new(h)       + log Z(D | h, base prior)

for the 30 models h of loh.maps. The planner uses the best model of the source with the most posterior mass.

Prior. Hands usually stay. Between episodes the last hand gets 1 - h, the new source h q, and each other entry
h (1 - q) n_k / sum n. The rates h (a switch) and q (a new hand, given a switch) are Beta(1, 1) posterior means over
the last 20 events. Inside an episode (the window test and the segments after a cut) the prior is a Chinese
restaurant process with a sticky factor kappa on the current source.

Switch inside an episode. When a segment has more than 4 readings, the last 4 are also scored alone. If another
source wins them with a posterior above 0.6, a new segment starts at the first reading from which the window map
explains every reading better than the segment map.

Learning, at the end of an episode, for each segment. A new entry is made when the new source has a responsibility
above 0.5 and the segment has at least 4 readings. Otherwise the readings go to each entry with a responsibility of
0.5 or more. Two entries merge when the log Bayes factor of one hand against two is above 3. Use counts decay by 0.98
per episode. An entry is removed when its use count is below 0.2 and it has not won for 50 episodes, or when it has
not won within 20 episodes of its creation. An entry keeps at most 64 readings and the library at most 16 entries.

Floor. A map whose smallest singular value is below 0.2 says that the commands had no effect (an obstruction or a
lost reading), not a hand. The planner never uses such a map, and a segment that such a map explains best is not
stored.

Clip. Where the actuator clips each applied value to [-1, 1] (clip=True), every fit uses the effective commands of
loh.maps: a fresh fit iterates to a fixed point, and a stored entry uses the effective commands of its own map.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from . import maps
from .maps import BLOCK, DELAYS, MODELS, Prior

NEW = "new"                  # the source of a new hand
LAST = "last"                # the sticky source of an episode: the winner of the last episode


@dataclass(frozen=True)
class Constants:
    """The constants of the library (the values of the paper)."""
    prior_identity: float = 0.5      # the prior of (identity, no delay)
    model_prior_mix: float = 0.5     # the weight of the stored entries in the model prior of a new hand
    alpha: float = 1.0               # the weight of a new hand in the prior inside an episode
    kappa: float = 3.0               # the sticky factor inside an episode
    rate_window: int = 20            # the events that set the switch rate h and the new-hand rate q
    window: int = 4                  # the readings of the window test
    p_switch: float = 0.6            # the window posterior that cuts a segment
    p_create: float = 0.5            # the responsibility of the new source that makes a new entry
    min_create: int = 4              # the readings that a new entry needs
    min_resp: float = 0.5            # the responsibility that writes the readings of a segment to an entry
    merge_logbf: float = 3.0         # the log Bayes factor that merges two entries
    gamma: float = 0.98              # the decay of the use counts per episode
    prune_n: float = 0.2             # an entry with a smaller use count ...
    prune_age: int = 50              # ... and no win for this many episodes is removed
    confirm_age: int = 20            # an entry with no win within this many episodes of its creation is removed
    capacity: int = 64               # the readings of one entry
    max_entries: int = 16            # the entries of the library
    keep_decay: float = 0.9          # the age factor of the priority of a reading when an entry is full
    old_age: int = 200               # readings older than this many episodes ...
    old_decay: float = 0.98          # ... lose weight at this rate per episode
    ref_window: int = 400            # the readings that set the scale of the noise shapes
    floor: float = 0.2               # the smallest singular value of a map that the planner can use (0: no floor)


def _lse(x) -> float:
    x = np.asarray(x, np.float64)
    m = float(x.max())
    return m + math.log(float(np.exp(x - m).sum()))


def _same(a, b) -> bool:
    """True when two sources are the same (entry ids compare as integers, "new" only with "new")."""
    if a is None or b is None:
        return False
    if isinstance(a, str) or isinstance(b, str):
        return isinstance(a, str) and isinstance(b, str) and a == b
    return int(a) == int(b)


def as_data(readings) -> dict:
    """dict(cmd [N, 5, 2], prev [N, 5, 2], eff [N, 2], cov [N, 2, 2]) of float64 arrays (cov: identity if missing)."""
    if readings is None or len(readings["eff"]) == 0:
        return dict(cmd=np.zeros((0, BLOCK, 2)), prev=np.zeros((0, BLOCK, 2)), eff=np.zeros((0, 2)),
                    cov=np.zeros((0, 2, 2)))
    eff = np.asarray(readings["eff"], np.float64).reshape(-1, 2)
    cov = readings.get("cov")
    return dict(cmd=np.asarray(readings["cmd"], np.float64).reshape(-1, BLOCK, 2),
                prev=np.asarray(readings["prev"], np.float64).reshape(-1, BLOCK, 2), eff=eff,
                cov=(np.broadcast_to(np.eye(2), (len(eff), 2, 2)).copy() if cov is None
                     else np.asarray(cov, np.float64).reshape(-1, 2, 2)))


def take(data: dict, lo: int, hi: int) -> dict:
    return {k: v[lo:hi] for k, v in data.items()}


class Entry:
    """One stored hand: its readings (each with a weight and an episode), its use count and its history."""

    def __init__(self, eid: int, episode: int):
        self.id = int(eid)
        self.cmd, self.prev = np.zeros((0, BLOCK, 2)), np.zeros((0, BLOCK, 2))
        self.eff, self.cov = np.zeros((0, 2)), np.zeros((0, 2, 2))
        self.w, self.ep = np.zeros(0), np.zeros(0, np.int64)
        self.n = 0.0
        self.created = self.last_win = int(episode)
        self.cache = None            # (fits [30], log posterior over the models [30], log evidence) on its own data

    def __len__(self) -> int:
        return len(self.eff)

    def data(self) -> dict:
        return dict(cmd=self.cmd, prev=self.prev, eff=self.eff, cov=self.cov)

    def add(self, data: dict, w, episode):
        n = len(data["eff"])
        self.cmd = np.concatenate([self.cmd, data["cmd"]], 0)
        self.prev = np.concatenate([self.prev, data["prev"]], 0)
        self.eff = np.concatenate([self.eff, data["eff"]], 0)
        self.cov = np.concatenate([self.cov, np.asarray(data["cov"], np.float64).reshape(n, 2, 2)], 0)
        self.w = np.concatenate([self.w, np.clip(np.broadcast_to(np.asarray(w, np.float64), (n,)), 0.0, 1.0)])
        self.ep = np.concatenate([self.ep, np.broadcast_to(np.asarray(episode, np.int64), (n,))])
        self.cache = None

    def trim(self, capacity: int, episode: int, keep_decay: float):
        """Keep the readings with the largest priority w x keep_decay^age (the most recent first on a tie)."""
        if len(self) <= capacity:
            return
        pri = self.w * keep_decay ** np.maximum(episode - self.ep, 0)
        idx = np.sort(np.lexsort((np.arange(len(self)), pri))[-capacity:])
        self.cmd, self.prev, self.eff, self.cov = self.cmd[idx], self.prev[idx], self.eff[idx], self.cov[idx]
        self.w, self.ep = self.w[idx], self.ep[idx]
        self.cache = None


class Library:
    """The library of hands (see the module docstring).

        lib = Library(Prior.for_actions(mean, std), clip=False)
        lib.start_episode()
        res = lib.decide(readings, start=segment_start)     before each plan: plan with res["M"], res["b"], res["d"]
        lib.end_episode(readings, i, cuts)                  learn, merge, forget (i: the index of the episode)

    memory: "library" (the method), "one" (keep only the entry of the last episode) or "none" (empty the library
    after each episode). Both other values are ablations."""

    def __init__(self, prior: Prior, clip: bool = False, memory: str = "library", constants: Constants = Constants()):
        if memory not in ("library", "one", "none"):
            raise ValueError(f"unknown memory {memory!r}")
        self.prior, self.clip, self.memory, self.c = prior, bool(clip), memory, constants
        self.models = list(MODELS)
        self.di = [DELAYS.index(d) for _, d in self.models]
        self.lp0 = maps.log_prior(self.models, constants.prior_identity)
        self.no_reflection = np.array([c != "reflection" for c, _ in self.models])
        self._empty_fits = [maps.fit(c, np.zeros((0, 2)), np.zeros((0, 2)), prior) for c, _ in self.models]
        self.entries: list[Entry] = []
        self.next_id = 0
        self.last = None                 # the sticky source: the winner of the last episode
        self.cut_sources: dict = {}      # cut -> the source that won the window at that cut (this episode)
        self.switches: list[int] = []    # 1 when the first segment of an episode did not go to the last winner
        self.novel: list[int] = []       # for each switch: 1 when it went to a new hand
        self.h = self.q = 0.5
        self.ref, self.ref_pool = 1.0, []
        self._lp_new = None

    def __len__(self) -> int:
        return len(self.entries)

    def entry(self, eid) -> Entry | None:
        return next((e for e in self.entries if _same(e.id, eid)), None)

    # ------------------------------------------------------------------------------------------------- the fits
    def _fit(self, i: int, data: dict, s=None, w=None, start=None) -> dict:
        """The fit of model i, with the noise shape of each reading relative to the scale of the sensor."""
        c, _ = self.models[i]
        s = maps.delayed_sums(data["cmd"], data["prev"]) if s is None else s
        R = np.asarray(data["cov"], np.float64) / self.ref if len(data["eff"]) else None
        return maps.fit(c, s[self.di[i]], data["eff"], self.prior, R, w, start)

    def _fit_all(self, data: dict, lp, w=None):
        """(fits [30], lp + log evidence [30]) of all models. With the clip model: the fixed point of the fits on
        the effective commands of the most probable map."""
        lp = np.asarray(lp, np.float64)

        def fit_all(s):
            fits = [self._fit(i, data, s, w) for i in range(len(self.models))]
            return fits, lp + np.array([f["logz"] for f in fits])

        fits, lz = fit_all(maps.delayed_sums(data["cmd"], data["prev"]))
        if not self.clip:
            return fits, lz
        j = int(np.argmax(lz))
        det = abs(float(np.linalg.det(fits[j]["M"])))
        if det < maps.MIN_DET:
            return fits, lz
        T, b = maps.transform_map(fits[j]["M"] / math.sqrt(det)), np.asarray(fits[j]["b"], np.float64)
        last = None
        for _ in range(maps.FIX_ITERS):
            fits, lz = fit_all(maps.effective_sums(data["cmd"], data["prev"], T, b))
            j = int(np.argmax(lz))
            T, b = maps.transform_map(fits[j]["M"]), np.asarray(fits[j]["b"], np.float64)
            cur = np.concatenate([T.ravel(), b.ravel()])
            if last is not None and np.abs(cur - last).max() < maps.FIX_TOL:
                break
            last = cur
        return fits, lz

    def _fits(self, e: Entry):
        """The cached fits of an entry on its own readings: (fits, log posterior over the models, log evidence)."""
        if e.cache is None:
            fits, lz = self._fit_all(e.data(), self.lp0, e.w)
            tot = _lse(lz)
            e.cache = (fits, lz - tot, tot)
        return e.cache

    def _changed(self):
        self._lp_new = None

    def lp_new(self) -> np.ndarray:
        """The model prior of a new hand: half the base prior, half the mean model posterior of the entries."""
        if self._lp_new is None:
            full = [e for e in self.entries if len(e)]
            if not full or self.c.model_prior_mix <= 0.0:
                self._lp_new = self.lp0
            else:
                mean = np.mean([np.exp(self._fits(e)[1]) for e in full], 0)
                p = (1.0 - self.c.model_prior_mix) * np.exp(self.lp0) + self.c.model_prior_mix * mean
                self._lp_new = np.log(np.maximum(p / p.sum(), 1e-12))
        return self._lp_new

    # ------------------------------------------------------------------------------------------------- scoring
    def log_pi(self, sticky=LAST) -> tuple[list, np.ndarray]:
        """The sources [new, entry ids...] and their normalised log prior."""
        sources = [NEW] + [e.id for e in self.entries]
        episode_prior = isinstance(sticky, str) and sticky == LAST
        if episode_prior and self.entry(self.last) is not None:          # between episodes: the learned rates
            others = [e for e in self.entries if not _same(e.id, self.last)]
            tot = float(sum(e.n for e in others))
            p = np.zeros(len(sources))
            p[0] = self.h * (self.q if tot > 0 else 1.0)
            for j, e in enumerate(self.entries, start=1):
                if _same(e.id, self.last):
                    p[j] = 1.0 - self.h
                elif tot > 0:
                    p[j] = self.h * (1.0 - self.q) * e.n / tot
            lp = np.log(np.maximum(p, 1e-12))
        else:                                                            # inside an episode: sticky CRP
            if episode_prior:
                sticky = self.last
            lp = np.log(np.maximum(np.array([self.c.alpha] + [e.n for e in self.entries], np.float64), 1e-300))
            for j, s in enumerate(sources):
                if _same(s, sticky):
                    lp[j] += math.log(self.c.kappa)
        return sources, lp - _lse(lp)

    def _score_raw(self, data: dict, sticky) -> dict:
        """The posterior over (source, model) on the readings data, without the floor."""
        n = len(data["eff"])
        sources, log_pi = self.log_pi(sticky)
        lp_new = self.lp_new()
        f_new = self._fit_all(data, lp_new)[0] if n else self._empty_fits
        rows, logw, fits = [], [], []
        for i, (c, d) in enumerate(self.models):
            rows.append((NEW, c, d))
            fits.append(f_new[i])
            logw.append(log_pi[0] + lp_new[i] + f_new[i]["logz"])
        for k, e in enumerate(self.entries):
            base, lpost, _ = self._fits(e)
            s = None
            if n and self.clip:                       # the effective commands of the entry's own map
                j = int(np.argmax(lpost))
                s = maps.effective_sums(data["cmd"], data["prev"], maps.transform_map(base[j]["M"]), base[j]["b"])
            for i, (c, d) in enumerate(self.models):
                if n:
                    f = self._fit(i, data, s, start=base[i])
                    gain = f["logz"]
                else:
                    f, gain = base[i], 0.0
                rows.append((e.id, c, d))
                fits.append(f)
                logw.append(log_pi[k + 1] + lpost[i] + gain)
        logw = np.asarray(logw, np.float64)
        logw = logw - _lse(logw)
        return self._choose(dict(rows=rows, fits=fits, sources=sources, n=n), logw)

    def _choose(self, res: dict, logw: np.ndarray) -> dict:
        """The best model of the source with the most mass. A new source without readings does not use the reflection
        class (its prior mean is the zero map)."""
        nm = len(self.models)
        w = np.exp(logw).reshape(len(res["sources"]), nm)
        mass = w.sum(1)
        top = int(np.argmax(mass))
        lw = logw[top * nm:(top + 1) * nm]
        if top == 0 and res["n"] == 0:
            no_ref = np.where(self.no_reflection, lw, -np.inf)
            if np.isfinite(no_ref).any():
                lw = no_ref
        row = top * nm + int(np.argmax(lw))
        f = res["fits"][row]
        res.update(logw=logw, row=row, map_row=int(np.argmax(logw)), best=res["rows"][row], M=f["M"], b=f["b"],
                   d=int(res["rows"][row][2]), post=dict(zip(res["sources"], mass.tolist())))
        return res

    def _floor(self, res: dict) -> dict:
        """The score without the maps below the floor (unchanged when no map, or every map, is above it)."""
        ok = np.array([maps.smin(f["M"]) >= self.c.floor for f in res["fits"]])
        if ok.all() or not ok.any():
            return res
        logw = np.where(ok, res["logw"], -np.inf)
        return self._choose(res, logw - _lse(logw[ok]))

    def score(self, data: dict, sticky=LAST) -> dict:
        """The posterior over (source, model) on the readings data, with the floor."""
        return self._floor(self._score_raw(data, sticky))

    def _segment_sticky(self, start: int):
        return LAST if start == 0 else self.cut_sources.get(start)

    def _change_point(self, data: dict, lo: int, hi: int, seg: dict, win: dict) -> int:
        """The first reading in lo..hi - 1 from which the window map explains every reading better than the segment
        map (lo when there is none)."""
        part = take(data, lo, hi)
        res = []
        for r in (seg, win):
            f = r["fits"][r["row"]]
            if self.clip:
                pred = maps.clipped_pred(part["cmd"], part["prev"], int(r["d"]), f["M"], f["b"])
            else:
                s = maps.delayed_sums(part["cmd"], part["prev"])
                pred = s[DELAYS.index(r["d"])] @ f["M"].T + f["b"]
            res.append(((part["eff"] - pred) ** 2).sum(1))
        better = res[1] < res[0]
        j = len(better)
        while j > 0 and better[j - 1]:
            j -= 1
        return lo + j if j < len(better) else lo

    def decide(self, readings, start: int = 0) -> dict:
        """The map to plan with. readings: all readings of this episode; start: the first reading of the current
        segment. The result has the map (M, b, d), the source (best[0]), the source posterior (post), and change and
        cut when a switch was found now (the caller then starts the segment at cut)."""
        data = as_data(readings)
        n = len(data["eff"])
        start = int(min(max(start, 0), n))
        res = self.score(take(data, start, n), self._segment_sticky(start))
        res.update(change=False, cut=None, start=start)
        if n - start > self.c.window:
            src = res["best"][0]
            win = self.score(take(data, n - self.c.window, n), sticky=src)
            wsrc = win["best"][0]
            if not _same(wsrc, src) and win["post"][wsrc] > self.c.p_switch:
                cut = self._change_point(data, n - self.c.window, n, res, win)
                self.cut_sources[cut] = wsrc
                res = self.score(take(data, cut, n), sticky=wsrc)
                res.update(change=True, cut=cut, start=cut)
        return res

    # ------------------------------------------------------------------------------------------------- episodes
    def start_episode(self):
        """Set the switch rates from the recent episodes."""
        s, v = self.switches[-self.c.rate_window:], self.novel[-self.c.rate_window:]
        self.h = (sum(s) + 1.0) / (len(s) + 2.0)
        self.q = (sum(v) + 1.0) / (len(v) + 2.0)
        self.cut_sources = {}

    def _learn(self, seg: dict, ep: int, sticky, changed: set) -> dict:
        """Responsibilities on one segment, then a new entry or the readings to the entries that explain them."""
        c = self.c
        n = len(seg["eff"])
        res = self._score_raw(seg, sticky)
        if maps.smin(res["fits"][res["map_row"]]["M"]) < c.floor:      # the floor: not a hand
            return dict(n=n, winner=self.last if self.entry(self.last) is not None else None, created=False,
                        floor_skip=True)
        r = self._floor(res)["post"]
        created = r[NEW] > c.p_create and n >= c.min_create
        winner = None
        if created:
            e = Entry(self.next_id, ep)
            self.next_id += 1
            e.add(seg, 1.0, ep)
            e.trim(c.capacity, ep, c.keep_decay)
            e.n = 1.0
            self.entries.append(e)
            winner = e.id
            changed.add(e.id)
        else:
            for e in self.entries:
                rk = r.get(e.id, 0.0)
                e.n += rk
                if rk >= c.min_resp:
                    e.add(seg, rk, ep)
                    e.trim(c.capacity, ep, c.keep_decay)
                    changed.add(e.id)
            top = max(self.entries, key=lambda x: r.get(x.id, 0.0), default=None)
            if top is not None and r.get(top.id, 0.0) >= r[NEW]:
                winner = top.id
        if winner is not None:
            self.entry(winner).last_win = ep
        self._changed()
        return dict(n=n, winner=winner, created=bool(created), floor_skip=False)

    def end_episode(self, readings, episode: int, cuts=()) -> dict:
        """Learn from the readings of an episode (split at the cuts from decide), then merge, forget and prune."""
        c = self.c
        data = as_data(readings)
        self._update_ref(data)
        ep = max(int(episode), 0)
        n = len(data["eff"])
        last_before = self.last
        edges = [0] + sorted({int(x) for x in cuts if 0 < int(x) < n}) + [n]
        changed: set = set()
        segments = []
        for lo, hi in zip(edges[:-1], edges[1:]):
            if hi > lo:
                segments.append(self._learn(take(data, lo, hi), ep, self._segment_sticky(lo), changed))
                self.last = segments[-1]["winner"]
        for e in self.entries:                                   # old readings lose weight slowly
            old = (ep - e.ep) > c.old_age
            if old.any():
                e.w = np.where(old, e.w * c.old_decay, e.w)
                e.cache = None
                changed.add(e.id)
        self._changed()
        merged = self.merge(changed, ep)
        for e in self.entries:
            e.n *= c.gamma
        for e in list(self.entries):
            if e.n < c.prune_n and ep - e.last_win >= c.prune_age:
                self._remove(e)
        while len(self.entries) > c.max_entries:
            pool = [e for e in self.entries if e.last_win != ep] or self.entries
            self._remove(min(pool, key=lambda x: (x.n, x.last_win)))
        self.cut_sources = {}
        if segments and last_before is not None and not segments[0]["floor_skip"]:      # the switch-rate events
            first = segments[0]
            novel = first["created"] or first["winner"] is None
            switched = novel or not _same(first["winner"], last_before)
            self.switches.append(int(switched))
            if switched:
                self.novel.append(int(novel))
        for e in list(self.entries):                             # a hand must come back to keep its place
            if e.last_win <= e.created and ep - e.created >= c.confirm_age:
                self._remove(e)
        if self.memory == "none":
            for e in list(self.entries):
                self._remove(e)
        elif self.memory == "one" and self.entry(self.last) is not None:
            for e in [e for e in self.entries if not _same(e.id, self.last)]:
                self._remove(e)
        return dict(segments=segments, merged=merged, entries=len(self.entries))

    def _update_ref(self, data: dict):
        """The scale of the noise shapes: the median of tr(cov) / 2 over the last readings."""
        if not len(data["eff"]):
            return
        tr = 0.5 * np.trace(np.asarray(data["cov"], np.float64), axis1=1, axis2=2)
        self.ref_pool = (self.ref_pool + [float(x) for x in tr if np.isfinite(x) and x > 0])[-self.c.ref_window:]
        if self.ref_pool:
            self.ref = float(np.median(self.ref_pool))
        for e in self.entries:
            e.cache = None
        self._changed()

    def _remove(self, e: Entry):
        self.entries.remove(e)
        if _same(self.last, e.id):
            self.last = None
        self._changed()

    def merge(self, changed: set, episode: int) -> list:
        """Merge the pairs of entries (one of them changed) with a log Bayes factor above the threshold, the largest
        first. Returns [[kept, removed, log BF]]."""
        cache: dict = {}
        merged = []
        while True:
            best = None
            for i, a in enumerate(self.entries):
                for b in self.entries[i + 1:]:
                    if a.id not in changed and b.id not in changed:
                        continue
                    if (a.id, b.id) not in cache:
                        cache[(a.id, b.id)] = self._log_bf(a, b)
                    lbf = cache[(a.id, b.id)]
                    if lbf > self.c.merge_logbf and (best is None or lbf > best[0]):
                        best = (lbf, a, b)
            if best is None:
                return merged
            lbf, a, b = best
            if b.n > a.n:
                a, b = b, a                       # keep the entry with the larger use count
            a.add(b.data(), b.w, b.ep)
            a.trim(self.c.capacity, episode, self.c.keep_decay)
            a.n += b.n
            a.last_win, a.created = max(a.last_win, b.last_win), min(a.created, b.created)
            was_last = _same(self.last, b.id)
            self._remove(b)
            if was_last:
                self.last = a.id
            cache = {k: v for k, v in cache.items() if a.id not in k and b.id not in k}
            changed.add(a.id)
            merged.append([a.id, b.id, round(float(lbf), 2)])

    def _log_bf(self, a: Entry, b: Entry) -> float:
        """The log Bayes factor of one hand against two hands on the readings of two entries."""
        u = {k: np.concatenate([a.data()[k], b.data()[k]], 0) for k in ("cmd", "prev", "eff", "cov")}
        evidence = _lse(self._fit_all(u, self.lp0, np.concatenate([a.w, b.w]))[1])
        return evidence - self._fits(a)[2] - self._fits(b)[2]

    # ------------------------------------------------------------------------------------------------- summary
    def snapshot(self) -> list[dict]:
        """One row for each entry: its most probable model and map, use count and size."""
        out = []
        for e in self.entries:
            fits, lpost, _ = self._fits(e)
            i = int(np.argmax(lpost))
            cls, d = self.models[i]
            angle, gain, mirrored = maps.angle_gain(fits[i]["M"])
            out.append(dict(id=e.id, cls=cls, delay=int(d), p=round(math.exp(lpost[i]), 3), angle=round(angle, 1),
                            gain=round(gain, 3), mirrored=mirrored, n=round(e.n, 3), size=len(e),
                            created=e.created, last_win=e.last_win))
        return out
