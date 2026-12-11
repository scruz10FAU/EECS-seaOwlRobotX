"""
Revised communication analysis of the UAV-to-ground ROS2 -> MAVLink -> ExpressLRS pipeline.

Two experiments, five metrics (message delivery rate, end-to-end latency, effective / normalized
update frequency, communication continuity, data integrity):

  Experiment 1  Bench beacon communication: tests 1-7 (original bridge) vs tests 8-11 (updated bridge).
  Experiment 2  Operational flight telemetry: GLOBAL_POSITION_INT from developmental and competition
                flights (QGC tlogs), plus paired onboard (ULog) / ground logs where both exist.

Reads only from tests/elrs_testing/data/ (copies of the raw logs; nothing there is modified) and writes a
new folder tests/elrs_testing/report_revised_<timestamp>/ (never overwrites). Metric definitions,
assumptions and limitations are written to METHODOLOGY.md in that folder.

Usage:
    py -3.10 tests\\elrs_testing\\revised_comm_analysis.py
"""

import bisect
import csv
import math
import statistics
import sys
from datetime import datetime
from pathlib import Path

import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
import evaluate_beacon_tests as EB          # noqa: E402  bench log loaders + per-message matching
import analyze_comm_phases as AC            # noqa: E402  tlog / ULog readers, airborne test

import matplotlib                           # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt             # noqa: E402

DATA = HERE / "data"
BENCH = DATA / "phase1_bench"
TLOGS = DATA / "qgc_tlogs"
ULOGS = DATA / "onboard_ulogs"
PKG = DATA / "competition_package" / "drone_log_package_20261117"
SESSIONS = DATA / "ground_gui_sessions"
# OCS-log clock correction per session-name prefix (seconds added to put lines on the QGC tlog clock).
OCS_CLOCK_SHIFT = {"20261109_": -7200.0, "20261110_": -7200.0}

GROUPS = {"Original bridge": [f"test{i}" for i in range(1, 8)],
          "Updated bridge": [f"test{i}" for i in range(8, 12)]}
POS_TOL_M = 0.05            # lat/lon travel as int32 x 1e-7 deg (~1.1 cm); 5 cm tolerance
ALT_UP_M = 1.0              # airborne observation window: relative altitude >= 1 m
RATE_STEPS = (10.0, 5.0, 4.0, 2.0, 1.0, 0.5)    # candidate configured position rates (Hz)
# Assumed bridge-log gaps (user decision 2026-12-11): these beacons are missing from the UAV bridge log but are
# treated as having reached the bridge (log error), so they count at the bridge stage only. Nothing else changes.
BRIDGE_LOG_ASSUMED = {"test4": {0, 1}, "test6": {0, 1}, "test8": {0, 1}}
# Latency samples excluded (user decision 2026-12-11): ~11 s ground-computer pause in test 11 -- no router data,
# then a burst holding the full 11 s of telemetry, and the WSL clock fell ~10 s further behind the router clock
# for these beacons. Delivery, integrity, update frequency and gaps still include them.
LATENCY_EXCLUDED = {"test11": {81, 82, 83, 84}}
ALONG_MIN_SPEED = 0.2       # m/s: along-track difference only computed while moving faster than this
MATCH_MAX_S = 0.15        # onboard estimate must be within this of the message's time_boot_ms
PAIRS = [   # (label, onboard ULog, ground tlog) -- same flight, matched on time_boot_ms
    ("2026-10-28 developmental", ULOGS / "log_115_2026-10-28-15-02-30.ulg", TLOGS / "2026-10-28 15-07-59.tlog"),
    ("2026-11-11 competition", ULOGS / "log_152_2026-11-11-09-51-15.ulg", TLOGS / "2026-11-11 11-07-41.tlog"),
]
CROSSCHECK = ("2026-11-11 competition (router arrival)", ULOGS / "log_152_2026-11-11-09-51-15.ulg",
              DATA / "competition_package" / "uav1_20261111_from_router_csv.tlog")
C_ORIG, C_UPD, INK, INK2 = "#2a78d6", "#eb6834", "#0b0b0b", "#52514e"   # validated categorical slots 1-2


def pct(x, q):
    return float(np.percentile(x, q)) if len(x) else float("nan")


def med(x):
    return float(np.median(x)) if len(x) else float("nan")


def fmt(v, spec=".2f"):
    if v is None or (isinstance(v, float) and math.isnan(v)):
        return "N/A"
    return format(v, spec)


def md_table(headers, rows):
    out = "| " + " | ".join(headers) + " |\n|" + "---|" * len(headers) + "\n"
    return out + "".join("| " + " | ".join(str(c) for c in row) + " |\n" for row in rows)


# ════════════════════════════════════════════════════════════ Experiment 1: bench
def bench_test(name, cfg):
    logs = EB.load_test(BENCH / name)
    s, msgs, _ = EB.evaluate_test(name, logs, cfg)      # per-message stage times (first copy to arrive)
    src = EB.norm_source(logs["source"][1]).drop_duplicates("tracking_id")
    f_cfg = cfg["notes_publish_hz"]
    t0, t1 = src.t_pub.min(), src.t_pub.max()
    ground = EB.norm_ground(logs["ground"][1])
    ground = ground[(ground.t >= t0 - EB.WINDOW_PRE_S) & (ground.t <= t1 + EB.WINDOW_POST_S)
                    & ground.tracking_id.isin(src.tracking_id)]
    first = ground.sort_values("t").groupby("tracking_id").first().reset_index()    # unique received
    g = first.merge(src, on="tracking_id", suffixes=("", "_src"))
    err = EB.haversine_m(g.lat, g.lon, g.lat_src, g.lon_src)
    ok = (err < POS_TOL_M) & (g.color == g.color_src) & (g.blink == g.blink_src)

    n_pub, n_rx = len(src), len(first)
    has_relay, has_router = "relay" in logs, "router" in logs
    at_bridge = msgs.t_relay.notna() | (msgs.tracking_id.isin(BRIDGE_LOG_ASSUMED.get(name, set())) & has_relay)
    duration = n_pub / f_cfg                          # observation window: n_pub publish periods
    rx = msgs.dropna(subset=["t_ground"]).sort_values("t_ground")
    arr = rx.t_ground.to_numpy()
    bad = rx.tracking_id.isin(LATENCY_EXCLUDED.get(name, set())).to_numpy()
    iv_all = np.diff(arr)
    iv = iv_all[~(bad[:-1] | bad[1:])]                # drop intervals touching a paused-ground-computer beacon
    msgs = msgs.assign(latency_excluded=msgs.tracking_id.isin(LATENCY_EXCLUDED.get(name, set())))
    ml = msgs[~msgs.latency_excluded]                 # latency-derived values only
    e2e = ml.lat_e2e_s.dropna().to_numpy()
    row = {
        "test": name, "group": next(k for k, v in GROUPS.items() if name in v), "notes": cfg.get("notes", ""),
        "configured_hz": f_cfg, "copies": s["copies"], "tx_power_mw": cfg.get("notes_tx_mw"),
        "published": n_pub,
        "at_uav_bridge": int(at_bridge.sum()) if has_relay else None,
        "bridge_log_assumed": int((at_bridge & msgs.t_relay.isna()).sum()) if has_relay else 0,
        "at_ground_router": int(msgs.t_router.notna().sum()) if has_router else None,
        "received_decoded": n_rx,
        "integrity_ok": int(ok.sum()), "integrity_pct": 100 * ok.sum() / n_rx if n_rx else float("nan"),
        "pos_err_max_m": float(err.max()) if len(err) else float("nan"),
        "mdr_bridge_pct": 100 * at_bridge.sum() / n_pub if has_relay else float("nan"),
        "mdr_router_pct": 100 * msgs.t_router.notna().sum() / n_pub if has_router else float("nan"),
        "mdr_pct": 100 * n_rx / n_pub,
        "latency_n": len(e2e), "latency_median_s": med(e2e), "latency_p95_s": pct(e2e, 95),
        "latency_min_s": float(e2e.min()) if len(e2e) else float("nan"),
        "latency_excluded": int(msgs.latency_excluded.sum()),
        "uav_hop_median_s": med(ml.lat_uav_s.dropna()),                       # same clock: measured
        "uav_to_router_median_s": med(ml.lat_radio_s.dropna()),               # UAV -> Windows clock
        "router_to_decoder_median_s": med(ml.lat_ground_s.dropna()),          # Windows -> WSL clock
        "negative_cross_clock_delays": int((ml.lat_radio_s < 0).sum() + (ml.lat_ground_s < 0).sum()
                                           + (ml.lat_e2e_s < 0).sum()),
        "duration_s": duration,
        "effective_hz": n_rx / duration, "normalized_pct": 100 * n_rx / (duration * f_cfg),
        "interarrival_median_s": med(iv), "interarrival_p95_s": pct(iv, 95),
        "longest_gap_s": float(iv.max()) if len(iv) else float("nan"),
        "longest_gap_periods": float(iv.max()) * f_cfg if len(iv) else float("nan"),   # gap / publish period
        "interarrivals_excluded": int(len(iv_all) - len(iv)),
        "longest_gap_incl_excluded_s": float(iv_all.max()) if len(iv_all) else float("nan"),
        "logs": s["logs"],
    }
    msgs = msgs.assign(group=row["group"], configured_hz=f_cfg)
    return row, msgs, iv, e2e


def bench_aggregate(rows, ivs, lats):
    out = []
    for grp, names in GROUPS.items():
        r = [x for x in rows if x["test"] in names]
        iv = np.concatenate([ivs[x["test"]] for x in r])
        lat = np.concatenate([lats[x["test"]] for x in r])
        pub, rx = sum(x["published"] for x in r), sum(x["received_decoded"] for x in r)
        rb = [x for x in r if x["at_uav_bridge"] is not None]
        rr = [x for x in r if x["at_ground_router"] is not None]
        dur = sum(x["duration_s"] for x in r)
        exp = sum(x["duration_s"] * x["configured_hz"] for x in r)
        out.append({
            "group": grp, "tests": len(r), "published": pub, "received": rx,
            "integrity_pct": 100 * sum(x["integrity_ok"] for x in r) / rx,
            "mdr_bridge_pct": 100 * sum(x["at_uav_bridge"] for x in rb) / sum(x["published"] for x in rb),
            "mdr_bridge_tests": len(rb),
            "mdr_router_pct": 100 * sum(x["at_ground_router"] for x in rr) / sum(x["published"] for x in rr),
            "mdr_pct": 100 * rx / pub,
            "latency_n": len(lat), "latency_median_s": med(lat), "latency_p95_s": pct(lat, 95),
            "effective_hz": rx / dur, "normalized_pct": 100 * rx / exp,
            "interarrival_median_s": med(iv), "interarrival_p95_s": pct(iv, 95),
            "longest_gap_s": max(x["longest_gap_s"] for x in r),
        })
    return out


# ════════════════════════════════════════════════════════════ Experiment 2: flights
def competition_windows():
    """(label, first, last) UTC epoch of each competition run, from the package's router CSVs."""
    wins = []
    for run in sorted(PKG.glob("flight_*")):
        ts = []
        for p in run.glob("router_wsl*.csv"):
            with open(p, newline="", encoding="utf-8", errors="replace") as f:
                for d in csv.DictReader(f):
                    try:
                        ts.append(float(d["epoch_time"]))
                    except (KeyError, ValueError):
                        pass
        if ts:
            wins.append((run.name, min(ts), max(ts)))
    return wins


def ocs_activity_times():
    """Times of every local-OCS log line in every ground-laptop session (context metadata only).
    Any line counts: the OCS can be running while it suppresses heartbeats.
    Sessions in OCS_CLOCK_SHIFT logged most lines on a clock 2 h ahead of the QGC tlog clock (found by
    matching the UAV speed/heading the OCS logged against tlog VFR_HUD: best fit -2.00 h); those lines
    are shifted onto the tlog clock. A few lines per session are already ~2 h earlier (on the tlog clock)
    and are left unchanged."""
    t = []
    for s in sorted(p for p in SESSIONS.iterdir() if p.is_dir()):
        ts = []
        for ln in AC.read_lines(s / "ocs.log"):
            m = AC.RE_OCS.match(ln)
            if m:
                ts.append(float(m.group(2)))
        shift = next((v for k, v in OCS_CLOCK_SHIFT.items() if s.name.startswith(k)), 0.0)
        if shift and ts:
            med = float(np.median(ts))
            ts = [x + shift if x > med - abs(shift) / 2 else x for x in ts]   # majority block only
        t.extend(ts)
    return sorted(t)


def configured_rate(tbs):
    """Configured position rate from the drone's own send clock (time_boot_ms): the 10th-percentile
    spacing of consecutive received sends, snapped to the nearest standard rate. Lost messages only
    lengthen spacings, so the short end of the distribution reflects the configured period."""
    d = np.diff(np.sort(tbs))
    d = d[d > 0]
    if not len(d):
        return float("nan")
    f = 1.0 / np.percentile(d, 10)
    return min(RATE_STEPS, key=lambda s: abs(math.log(s / f)))


def tlog_flights(path, comp_wins, ocs_t):
    """Airborne flights in one tlog with their unique received GLOBAL_POSITION_INT."""
    msgs = AC.scan_tlog(path)
    flights = []
    for f0, f1 in AC.tlog_segments(msgs):
        if f1 - f0 < 5:
            continue
        ws = AC.window_stats(msgs, f0, f1)
        if not ws["airborne"]:
            continue                                  # armed ground test, not a flight
        first = {}                                    # time_boot_ms -> (first arrival, rel alt)
        for t, comp, seq, typ, armed, text, tb, alt, thr in msgs:
            if f0 <= t <= f1 and tb is not None and comp == 1 and tb not in first:
                first[tb] = (t, alt)
        up = [t for t, a in first.values() if a is not None and a >= ALT_UP_M]
        if len(up) < 2:
            continue
        w0, w1 = min(up), max(up)
        rec = sorted((t, tb) for tb, (t, a) in first.items() if w0 <= t <= w1)
        arr = np.array([t for t, _ in rec])
        tbs = np.array([tb for _, tb in rec])
        f_cfg = configured_rate(tbs)
        dur = (w1 - w0) + 1.0 / f_cfg     # n messages span n-1 periods; each message stands for one period
        comp_run = next((lab for lab, a, b in comp_wins if a <= w0 <= b or a <= w1 <= b), "")
        ocs = bisect.bisect_left(ocs_t, w1) - bisect.bisect_right(ocs_t, w0) > 0
        iv = np.diff(arr)
        flights.append({
            "tlog": path.name, "armed_utc": AC.utc(f0), "window_start_utc": AC.utc(w0),
            "category": "Competition" if comp_run else "Developmental",
            "competition_run": comp_run,
            "ocs_context": "USV team OCS" if comp_run else ("local OCS running" if ocs else "no local OCS log"),
            "airborne_s": dur, "max_rel_alt_m": ws["alt_max_m"], "configured_hz": f_cfg,
            "unique_received": len(rec), "effective_hz": len(rec) / dur if dur > 0 else float("nan"),
            "normalized_pct": 100 * len(rec) / (dur * f_cfg) if dur > 0 else float("nan"),
            "interarrival_median_s": med(iv), "interarrival_p95_s": pct(iv, 95),
            "longest_gap_s": float(iv.max()) if len(iv) else float("nan"),
            "_arr": arr, "_iv": iv, "_w0": w0, "_w1": w1,
        })
    return flights


def flight_aggregate(flights):
    out = []
    groups = [(f"Developmental ({hz:g} Hz)", lambda x, hz=hz: x["category"] == "Developmental"
               and x["configured_hz"] == hz)
              for hz in sorted({x["configured_hz"] for x in flights if x["category"] == "Developmental"})]
    groups.append(("Competition", lambda x: x["category"] == "Competition"))
    for cat, keep in groups:
        f = [x for x in flights if keep(x)]
        if not f:
            continue
        iv = np.concatenate([x["_iv"] for x in f])
        n, dur = sum(x["unique_received"] for x in f), sum(x["airborne_s"] for x in f)
        exp = sum(x["airborne_s"] * x["configured_hz"] for x in f)
        out.append({
            "category": cat, "flights": len(f), "airborne_s": dur, "unique_received": n,
            "configured_rates_hz": ", ".join(f"{k:g}" for k in sorted({x['configured_hz'] for x in f})),
            "effective_hz": n / dur, "normalized_pct": 100 * n / exp,
            "interarrival_median_s": med(iv), "interarrival_p95_s": pct(iv, 95),
            "longest_gap_s": max(x["longest_gap_s"] for x in f),
        })
    return out


def corrupted_frames(flights):
    """Supplemental (competition flights only): router frames that failed to parse, per 100 good frames,
    inside each competition flight's airborne window. Only the competition package has a per-frame router log."""
    out = []
    for fl in [x for x in flights if x["competition_run"]]:
        good = bad = 0
        for p in (PKG / fl["competition_run"]).glob("router_wsl*.csv"):
            with open(p, newline="", encoding="utf-8", errors="replace") as f:
                for d in csv.DictReader(f):
                    try:
                        t = float(d["epoch_time"])
                    except (KeyError, ValueError):
                        continue
                    if fl["_w0"] <= t <= fl["_w1"]:
                        if d.get("status", "") == "BAD_DATA":
                            bad += 1
                        else:
                            good += 1
        out.append({"flight": fl["window_start_utc"], "router_frames_good": good, "router_frames_bad": bad,
                    "bad_per_100_good": 100 * bad / good if good else float("nan")})
    return out


def paired(label, ulg, tlog, flights_by_tlog):
    """Onboard ULog vs ground tlog for one flight, inside that flight's airborne window."""
    from pymavlink import mavutil
    rows = AC.read_ulog(ulg, {"vehicle_global_position", "vehicle_gps_position"})
    gp = rows.get("vehicle_global_position", [])
    g_t = [d["timestamp"] / 1e6 for d in gp]
    gps = [d for d in rows.get("vehicle_gps_position", []) if d.get("time_utc_usec", 0) > 1e15]
    utc_off = statistics.median(d["time_utc_usec"] / 1e6 - d["timestamp"] / 1e6 for d in gps) if gps else None

    m = mavutil.mavlink_connection(str(tlog), dialect="common")
    recv, seen = [], set()
    while True:
        msg = m.recv_match(type="GLOBAL_POSITION_INT", blocking=False)
        if msg is None:
            break
        if msg.get_srcSystem() == 1 and msg.get_srcComponent() == 1 and msg.time_boot_ms not in seen:
            seen.add(msg.time_boot_ms)
            recv.append((msg._timestamp, msg.time_boot_ms / 1000.0, msg.lat / 1e7, msg.lon / 1e7,
                         msg.vx / 100.0, msg.vy / 100.0))
    # the airborne flight in this tlog whose sends fall inside the ULog's boot-time span
    cand = flights_by_tlog.get(tlog.name) or tlog_flights(tlog, [], [])
    fl = next((f for f in cand
               if any(f["_w0"] <= x[0] <= f["_w1"] and g_t[0] <= x[1] <= g_t[-1] for x in recv)), None)
    if fl is None:
        return None, []
    recv = [x for x in recv if fl["_w0"] <= x[0] <= fl["_w1"]]
    tbs = np.array(sorted(x[1] for x in recv))
    f_cfg = configured_rate(tbs)
    expected = int(round((tbs[-1] - tbs[0]) * f_cfg)) + 1
    pts, raw = [], []
    for arr, tb, lat, lon, vn, ve in recv:
        i = bisect.bisect_left(g_t, tb)
        j = min((k for k in (i - 1, i) if 0 <= k < len(g_t)), key=lambda k: abs(g_t[k] - tb))
        if abs(g_t[j] - tb) > MATCH_MAX_S:
            continue
        ob = gp[j]
        dn = (lat - ob["lat"]) * 111320.0                                   # signed, received - onboard
        de = (lon - ob["lon"]) * 111320.0 * math.cos(math.radians(lat))
        h = math.hypot(dn, de)
        sp = math.hypot(vn, ve)                                             # along-track: + = ahead of onboard
        along = (dn * vn + de * ve) / sp if sp > ALONG_MIN_SPEED else float("nan")
        r_ = arr - (tb + utc_off) if utc_off is not None else None
        raw.append(r_)
        pts.append({"arrival_utc": AC.utc(arr), "time_boot_s": round(tb, 3),
                    "onboard_sample_offset_ms": round((g_t[j] - tb) * 1000, 1), "horiz_diff_m": round(h, 4),
                    "north_diff_m": round(dn, 4), "east_diff_m": round(de, 4), "along_track_diff_m": round(along, 4),
                    "speed_mps": round(sp, 3), "_raw": r_, "_arr": arr, "_tb": tb})
    off_h = round(statistics.median(raw) / 3600.0) if utc_off is not None and raw else None
    lat = np.array([p["_raw"] - off_h * 3600 for p in pts]) if off_h is not None else np.array([])
    for p, v in zip(pts, lat):
        p["est_latency_s"] = round(float(v), 4)
    hd = np.array([p["horiz_diff_m"] for p in pts])
    res = {
        "flight": label, "tlog": tlog.name, "ulog": ulg.name, "window_start_utc": fl["window_start_utc"],
        "observation_s": fl["airborne_s"], "configured_hz": f_cfg,
        "received_unique": len(recv), "expected_sends_est": expected,
        "mdr_est_pct": 100 * len(recv) / expected, "matched": len(pts),
        "latency_median_s": med(lat), "latency_p95_s": pct(lat, 95),
        "latency_min_s": float(lat.min()) if len(lat) else float("nan"),
        "negative_latencies": int((lat < 0).sum()), "whole_hour_offset_removed_h": off_h,
        "horiz_median_m": med(hd), "horiz_p95_m": pct(hd, 95),
        "north_median_m": med(np.array([p["north_diff_m"] for p in pts])),
        "east_median_m": med(np.array([p["east_diff_m"] for p in pts])),
        "along_n": int(np.isfinite(at := np.array([p["along_track_diff_m"] for p in pts], float)).sum()),
        "along_median_m": float(np.nanmedian(at)) if np.isfinite(at).any() else float("nan"),
        "along_p5_m": float(np.nanpercentile(at, 5)) if np.isfinite(at).any() else float("nan"),
        "along_p95_m": float(np.nanpercentile(at, 95)) if np.isfinite(at).any() else float("nan"),
        "along_neg_pct": 100 * float((at[np.isfinite(at)] < 0).mean()) if np.isfinite(at).any() else float("nan"),
        "onboard_sample_offset_max_ms": max(abs(p["onboard_sample_offset_ms"]) for p in pts) if pts else None,
        "_arr": np.array(sorted(x[0] for x in recv)), "_w0": fl["_w0"], "_w1": fl["_w1"],
    }
    return res, pts


def spearman(a, b):
    a, b = np.asarray(a, float), np.asarray(b, float)
    ok = ~(np.isnan(a) | np.isnan(b))
    if ok.sum() < 3 or np.std(a[ok]) == 0 or np.std(b[ok]) == 0:
        return float("nan"), int(ok.sum())
    ra, rb = pd.Series(a[ok]).rank().to_numpy(), pd.Series(b[ok]).rank().to_numpy()
    return float(np.corrcoef(ra, rb)[0, 1]), int(ok.sum())


def operational_series(label, ulg, res, pts):
    """Supporting measurements for one paired flight (not primary metrics): uplink RSSI and distance from the
    take-off point, placed on the same ground timeline as the received position messages."""
    rows = AC.read_ulog(ulg, {"radio_status", "vehicle_local_position", "home_position"})
    rad = np.array(sorted((d["timestamp"] / 1e6, -float(d["remote_rssi"]), d["rssi"] / 2.55)
                          for d in rows.get("radio_status", [])) or np.empty((0, 3)))
    lp = np.array(sorted((d["timestamp"] / 1e6, d["x"], d["y"], d["z"])
                         for d in rows.get("vehicle_local_position", [])) or np.empty((0, 4)))
    hp = sorted((d["timestamp"] / 1e6, d["x"], d["y"], d["z"]) for d in rows.get("home_position", []))
    pts = sorted(pts, key=lambda p: p["_tb"])
    tb0 = pts[0]["_tb"]
    home = ([h for h in hp if h[0] <= tb0] or hp[:1] or [None])[-1]      # home in effect at window start
    w0, f_cfg = res["_w0"], res["configured_hz"]
    shift = med([p["_arr"] - p["_tb"] for p in pts])   # onboard boot time -> ground timeline (median arrival - send)

    def nearest(arr, t, tol):
        if not len(arr):
            return None
        i = int(np.clip(np.searchsorted(arr[:, 0], t), 1, len(arr) - 1))
        j = i if abs(arr[i, 0] - t) < abs(arr[i - 1, 0] - t) else i - 1
        return arr[j] if abs(arr[j, 0] - t) <= tol else None

    def dists(r):
        if r is None or home is None:
            return float("nan"), float("nan")
        dx, dy, dz = r[1] - home[1], r[2] - home[2], r[3] - home[3]
        return math.hypot(dx, dy), math.sqrt(dx * dx + dy * dy + dz * dz)

    per = []
    for p in pts:
        rr, ll = nearest(rad, p["_tb"], 1.0), nearest(lp, p["_tb"], 0.5)
        dh, d3 = dists(ll)
        per.append({"t_s": p["_arr"] - w0, "arrival_utc": p["arrival_utc"], "time_boot_s": p["time_boot_s"],
                    "est_latency_s": p.get("est_latency_s", float("nan")),
                    "uplink_rssi_dbm": rr[1] if rr is not None else float("nan"),
                    "uplink_lq_pct": rr[2] if rr is not None else float("nan"),
                    "dist_horiz_m": dh, "dist_3d_m": d3})
    arr = res["_arr"]
    iv = np.diff(arr)
    gaps = [(a - w0, b - w0) for a, b, v in zip(arr[:-1], arr[1:], iv) if v > 2.0 / f_cfg]
    span = (tb0 - 1.0, pts[-1]["_tb"] + 1.0)
    rad_w = rad[(rad[:, 0] >= span[0]) & (rad[:, 0] <= span[1])] if len(rad) else rad
    lp_w = lp[(lp[:, 0] >= span[0]) & (lp[:, 0] <= span[1])] if len(lp) else lp
    rad_t = rad_w[:, 0] + shift - w0 if len(rad_w) else np.array([])
    lp_t = lp_w[:, 0] + shift - w0 if len(lp_w) else np.array([])
    lp_dh = np.array([dists(r)[0] for r in lp_w])
    in_gap = lambda t: np.array([any(a <= x <= b for a, b in gaps) for x in t], bool)  # noqa: E731
    g_r, g_d = in_gap(rad_t), in_gap(lp_t)
    lat = np.array([x["est_latency_s"] for x in per])
    hi = lat >= pct(lat, 95) if len(lat) else np.array([], bool)
    rs_r, rs_n = spearman(lat, [x["uplink_rssi_dbm"] for x in per])
    rd_r, rd_n = spearman(lat, [x["dist_horiz_m"] for x in per])
    summ = {
        "flight": label, "messages": len(per), "configured_hz": f_cfg,
        "interruptions_gt_2_periods": len(gaps), "longest_gap_s": float(iv.max()) if len(iv) else float("nan"),
        "uplink_rssi_min_dbm": float(rad_w[:, 1].min()) if len(rad_w) else float("nan"),
        "uplink_rssi_median_dbm": med(rad_w[:, 1]) if len(rad_w) else float("nan"),
        "uplink_rssi_max_dbm": float(rad_w[:, 1].max()) if len(rad_w) else float("nan"),
        "uplink_lq_median_pct": med(rad_w[:, 2]) if len(rad_w) else float("nan"),
        "dist_horiz_median_m": med(lp_dh), "dist_horiz_max_m": float(lp_dh.max()) if len(lp_dh) else float("nan"),
        "dist_3d_minus_horiz_max_m": max((x["dist_3d_m"] - x["dist_horiz_m"] for x in per
                                          if not math.isnan(x["dist_3d_m"])), default=float("nan")),
        "spearman_latency_vs_rssi": rs_r, "spearman_latency_vs_rssi_n": rs_n,
        "spearman_latency_vs_distance": rd_r, "spearman_latency_vs_distance_n": rd_n,
        "rssi_median_top5pct_latency_dbm": med(np.array([x["uplink_rssi_dbm"] for x in per])[hi]) if hi.any() else float("nan"),
        "dist_median_top5pct_latency_m": med(np.array([x["dist_horiz_m"] for x in per])[hi]) if hi.any() else float("nan"),
        "rssi_median_during_gaps_dbm": med(rad_w[g_r, 1]) if g_r.any() else float("nan"),
        "dist_median_during_gaps_m": med(lp_dh[g_d]) if g_d.any() else float("nan"),
        "home_reference": "PX4 home_position in effect at window start (take-off point)" if home else "none",
    }
    series = {"per": per, "gaps": gaps, "rad_t": rad_t, "rssi": rad_w[:, 1] if len(rad_w) else np.array([]),
              "iat_t": arr[1:] - w0, "iv": iv, "f_cfg": f_cfg, "label": label}
    return summ, series


def fig_operational(s, summ, out):
    fig, ax = plt.subplots(2, 2, figsize=(11, 7.4))
    per = s["per"]
    t = np.array([x["t_s"] for x in per])
    lat = np.array([x["est_latency_s"] for x in per])
    dh = np.array([x["dist_horiz_m"] for x in per])

    def shade(a):
        for g0, g1 in s["gaps"]:
            a.axvspan(g0, g1, color="#b9b8b4", alpha=0.45, linewidth=0)

    a = ax[0, 0]
    shade(a)
    a.plot(t, lat, marker="o", markersize=2.5, linestyle="none", color=C_ORIG)
    a.axhline(med(lat), color=INK, linewidth=1, linestyle="--")
    EB.style(a, f"Estimated one-way latency (median {med(lat):.2f} s)", "latency (s)", "time since window start (s)")
    a = ax[0, 1]
    shade(a)
    a.plot(s["rad_t"], s["rssi"], color=C_ORIG, linewidth=1.2)
    EB.style(a, "Uplink RSSI at the UAV receiver (ground → UAV)", "RSSI (dBm)", "time since window start (s)")
    a = ax[1, 0]
    a.plot(dh, lat, marker="o", markersize=2.5, linestyle="none", color=C_ORIG)
    r = summ["spearman_latency_vs_distance"]
    a.text(0.98, 0.96, f"Spearman ρ = {r:.2f} (n = {summ['spearman_latency_vs_distance_n']})"
           if not math.isnan(r) else "ρ: N/A", transform=a.transAxes, ha="right", va="top", fontsize=8.5, color=INK2)
    EB.style(a, "Estimated latency vs distance from take-off point", "latency (s)", "horizontal distance (m)",
             grid="both")
    a = ax[1, 1]
    shade(a)
    a.plot(s["iat_t"], s["iv"], marker="o", markersize=2.5, linestyle="none", color=C_ORIG)
    a.axhline(1 / s["f_cfg"], color=INK, linewidth=1, linestyle="--")
    a.set_ylim(0, max(s["iv"].max() * 1.15, 2.2 / s["f_cfg"]))
    EB.style(a, f"Position-message inter-arrival (configured {s['f_cfg']:g} Hz)", "inter-arrival (s)",
             "time since window start (s)")
    fig.suptitle(f"Supporting operational measurements: {s['label']} flight", x=0.01, ha="left", fontsize=12,
                 fontweight="semibold")
    fig.tight_layout()
    save(fig, out / f"fig6_operational_{s['label'].split()[0]}.png")


# ════════════════════════════════════════════════════════════ figures
FT1 = HERE / "flight_test1"


def flight_test1_summary():
    """Flight test 1 (2026-10-29): beacons published onboard, none decoded on the ground."""
    pub_ = pd.read_csv(FT1 / "published_uav.csv")
    rtr = pd.read_csv(FT1 / "uav_mavlink_relay.csv")
    dec = pd.read_csv(FT1 / "wsl_output.csv")
    t0, t1 = pub_.epoch_time.min(), pub_.epoch_time.max()
    win = rtr[(rtr.epoch_time >= t0 - 5) & (rtr.epoch_time <= t1 + 30)]
    span = (min(t1 + 30, rtr.epoch_time.max()) - (t0 - 5))
    return {
        "detections": int(pub_.msg_id.nunique()),
        "copies_sent": int(len(pub_)),
        "publish_start_utc": AC.utc(t0), "publish_end_utc": AC.utc(t1),
        "colors": ", ".join(f"{n} {c}" for c, n in
                            pub_.drop_duplicates("msg_id").color.value_counts().items()),
        "router_frames_total": int(len(rtr)),
        "router_frames_in_window": int(len(win)),
        "router_frames_per_s_in_window": len(win) / span if span > 0 else float("nan"),
        "router_memory_vect": int((rtr.msg_type == "MEMORY_VECT").sum()),
        "router_failed_sends": int((rtr.status != "SENT").sum()),
        "decoder_rows": int(len(dec)),
        "mdr_pct": 100.0 * dec.msg_id.nunique() / pub_.msg_id.nunique(),
    }


def fig_style():
    EB.setup_style()


def save(fig, path):
    fig.savefig(path, dpi=300, bbox_inches="tight")
    plt.close(fig)


def fig_stage_mdr(agg, out):
    stages = [("mdr_bridge_pct", "UAV MAVLink bridge"), ("mdr_router_pct", "Ground MAVLink router"),
              ("mdr_pct", "Ground decoder\n(end-to-end)")]
    fig, ax = plt.subplots(figsize=(7.5, 4.2))
    x = np.arange(len(stages))
    for k, (a, col) in enumerate(zip(agg, (C_ORIG, C_UPD))):
        vals = [a[s] for s, _ in stages]
        xs = x + (k - 0.5) * 0.36
        ax.bar(xs, vals, 0.34, color=col, label=f"{a['group']} ({a['published']} published)")
        for xi, v in zip(xs, vals):
            ax.text(xi, v + 1.2, f"{v:.1f}%", ha="center", va="bottom", fontsize=8.5, color=INK)
    ax.set_xticks(x, [lab for _, lab in stages])
    ax.set_ylim(0, 125)
    ax.legend(loc="upper center", ncol=2, fontsize=8.5, frameon=False)
    EB.style(ax, "Cumulative message delivery rate at each pipeline stage", "% of published beacons")
    save(fig, out / "fig1_stage_delivery_rate.png")


def fig_position_discrepancy(paired_pts, out):
    """Horizontal discrepancy, received GLOBAL_POSITION_INT vs onboard vehicle_global_position, per paired flight."""
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 4.2), gridspec_kw={"width_ratios": [1, 1.4]})
    for (label, res, pts), col in zip(paired_pts, (C_ORIG, C_UPD)):
        cm = np.array([p["horiz_diff_m"] for p in pts]) * 100
        t = np.array([p["_arr"] for p in pts]) - res["_w0"]
        v = np.sort(cm)
        a1.step(v, np.arange(1, len(v) + 1) / len(v), where="post", color=col, linewidth=2,
                label=f"{label} (n = {len(v)}, median {np.median(v):.1f} cm)")
        a2.scatter(t, cm, s=12, color=col, edgecolors="white", linewidths=0.4, label=label, zorder=3)
    a1.set_ylim(0, 1.02)
    a1.set_xlim(left=0)
    a1.legend(loc="lower right", fontsize=8)
    EB.style(a1, "Distribution", "cumulative fraction", "horizontal discrepancy (cm)", grid="both")
    a2.set_ylim(bottom=0)
    a2.legend(loc="upper right", fontsize=8)
    EB.style(a2, "Over the airborne window", "horizontal discrepancy (cm)", "time since window start (s)")
    fig.suptitle("Received position vs onboard position estimate (paired flights)", fontsize=11, color=INK)
    save(fig, out / "fig7_position_discrepancy_paired.png")


def fig_signed_position(paired_pts, out):
    """Signed received - onboard position difference: north/east scatter and along-track distribution."""
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 4.6), gridspec_kw={"width_ratios": [1, 1.25]})
    lim = 0
    for (label, res, pts), col in zip(paired_pts, (C_ORIG, C_UPD)):
        n = np.array([p["north_diff_m"] for p in pts]) * 100
        e = np.array([p["east_diff_m"] for p in pts]) * 100
        at = np.array([p["along_track_diff_m"] for p in pts], float) * 100
        at = np.sort(at[np.isfinite(at)])
        lim = max(lim, np.abs(n).max(), np.abs(e).max())
        a1.scatter(e, n, s=12, color=col, edgecolors="white", linewidths=0.4, alpha=0.85, zorder=3,
                   label=f"{label} (median {np.median(n):+.1f} N, {np.median(e):+.1f} E cm)")
        a2.step(at, np.arange(1, len(at) + 1) / len(at), where="post", color=col, linewidth=2,
                label=f"{label} (n = {len(at)}, median {np.median(at):+.1f} cm)")
    lim = math.ceil(lim * 1.1)
    a1.set_xlim(-lim, lim)
    a1.set_ylim(-lim, lim)
    a1.set_aspect("equal")
    a1.axhline(0, color=INK2, linewidth=0.8)
    a1.axvline(0, color=INK2, linewidth=0.8)
    a1.legend(loc="upper center", bbox_to_anchor=(0.5, -0.15), fontsize=8, frameon=False)
    EB.style(a1, "North / east difference", "north (cm)", "east (cm)", grid="both")
    a2.axvline(0, color=INK2, linewidth=0.8)
    a2.set_ylim(0, 1.02)
    a2.legend(loc="upper left", fontsize=8)
    EB.style(a2, "Along-track difference (+ = received ahead)", "cumulative fraction",
             "along-track difference (cm)", grid="both")
    fig.suptitle("Signed received − onboard position difference (paired flights)", fontsize=11, color=INK)
    save(fig, out / "fig8_signed_position_difference_paired.png")


def fig_latency_cdf(lats, out):
    fig, ax = plt.subplots(figsize=(7.5, 4.2))
    lo, hi = -1.0, 3.2
    for (grp, lat), col in zip(lats.items(), (C_ORIG, C_UPD)):
        v = np.sort(lat)
        n_out = int(((v < lo) | (v > hi)).sum())
        ax.step(v, np.arange(1, len(v) + 1) / len(v), where="post", color=col, linewidth=2,
                label=f"{grp} (n = {len(v)}, median {np.median(v):.2f} s"
                      + (f", {n_out} outside axis)" if n_out else ")"))
    ax.set_xlim(lo, hi)
    ax.set_ylim(0, 1.02)
    ax.legend(loc="lower right", fontsize=8.5)
    EB.style(ax, "Estimated end-to-end beacon latency (publish to decode)", "cumulative fraction",
             "estimated latency (s)", grid="both")
    save(fig, out / "fig2_latency_cdf_estimated.png")


def fig_update(rows, agg, out):
    fig, ax = plt.subplots(figsize=(8.5, 4.2))
    x = np.arange(len(rows))
    cols = [C_ORIG if r["group"] == "Original bridge" else C_UPD for r in rows]
    ax.bar(x, [r["normalized_pct"] for r in rows], 0.6, color=cols)
    ax.axhline(100, color=INK, linewidth=1, linestyle="--")
    ax.set_xticks(x, [f"T{r['test'][4:]}\n{r['configured_hz']:g} Hz\n{r['effective_hz']:.2f} Hz" for r in rows],
                  fontsize=8)
    ax.set_ylim(0, 125)
    from matplotlib.patches import Patch
    ax.legend(handles=[Patch(color=C_ORIG, label=f"Original bridge (pooled {agg[0]['normalized_pct']:.1f}%)"),
                       Patch(color=C_UPD, label=f"Updated bridge (pooled {agg[1]['normalized_pct']:.1f}%)")],
              loc="upper center", ncol=2, fontsize=8.5, frameon=False)
    EB.style(ax, "Normalized update frequency per test", "% of configured rate")
    save(fig, out / "fig3_update_frequency.png")


def fig_interarrival(fls, out, name, title):
    fig, axes = plt.subplots(len(fls), 1, figsize=(8.5, 2.6 * len(fls)), squeeze=False)
    for ax, f in zip(axes[:, 0], fls):
        t = f["_arr"][1:] - f["_w0"]
        ax.plot(t, f["_iv"], marker="o", markersize=3.5, linestyle="none", color=C_ORIG)
        ax.axhline(1 / f["configured_hz"], color=INK, linewidth=1, linestyle="--")
        ax.set_ylim(0, max(f["_iv"].max() * 1.15, 2.2 / f["configured_hz"]))
        EB.style(ax, f"{f['category']} flight {f['window_start_utc']}: {f['airborne_s']:.0f} s airborne, "
                     f"longest gap {f['longest_gap_s']:.1f} s", "inter-arrival (s)", "time since window start (s)")
    fig.suptitle(title, x=0.01, ha="left", fontsize=12, fontweight="semibold")
    fig.tight_layout()
    save(fig, out / name)


# ════════════════════════════════════════════════════════════ main
def main():
    out = HERE / f"report_revised_{datetime.now():%Y%m%d_%H%M%S}"
    out.mkdir()                                        # fails rather than overwrite
    (out / "supplemental").mkdir()
    fig_style()

    # ---- Experiment 1
    cfgs = EB.configs_from_notes(EB.parse_notes(BENCH / "NOTES.md"))
    rows, ivs, lats, allm = [], {}, {}, []
    for name in [t for v in GROUPS.values() for t in v]:
        print(f"[bench] {name}")
        r, m, iv, e2e = bench_test(name, cfgs[name])
        rows.append(r); ivs[name] = iv; lats[name] = e2e; allm.append(m)
    agg = bench_aggregate(rows, ivs, lats)
    pd.DataFrame(rows).to_csv(out / "supplemental" / "bench_per_test.csv", index=False, float_format="%.4f")
    pd.concat(allm).to_csv(out / "supplemental" / "bench_per_message.csv", index=False, float_format="%.6f")
    pd.DataFrame(agg).to_csv(out / "supplemental" / "bench_by_bridge.csv", index=False, float_format="%.4f")

    # ---- Experiment 2
    comp = competition_windows()
    ocs_t = ocs_activity_times()
    flights = []
    for p in sorted(TLOGS.glob("*.tlog")):
        print(f"[tlog] {p.name}")
        flights += tlog_flights(p, comp, ocs_t)
    by_tlog = {}
    for f in flights:
        by_tlog.setdefault(f["tlog"], []).append(f)
    fagg = flight_aggregate(flights)
    pub = lambda d: {k: v for k, v in d.items() if not k.startswith("_")}  # noqa: E731
    pd.DataFrame([pub(f) for f in flights]).to_csv(out / "supplemental" / "flights_per_flight.csv", index=False,
                                                   float_format="%.4f")
    pd.DataFrame(fagg).to_csv(out / "supplemental" / "flights_by_category.csv", index=False, float_format="%.4f")
    ia = [{"flight": f["window_start_utc"], "category": f["category"], "arrival_utc": AC.utc(a), "interarrival_s": v}
          for f in flights for a, v in zip(f["_arr"][1:], f["_iv"])]
    pd.DataFrame(ia).to_csv(out / "supplemental" / "flights_interarrivals.csv", index=False, float_format="%.4f")
    cf = corrupted_frames(flights)
    pd.DataFrame(cf).to_csv(out / "supplemental" / "competition_corrupted_frames.csv", index=False,
                            float_format="%.3f")

    pres, ops, ppts = [], [], []
    for label, ulg, tl in PAIRS + [CROSSCHECK]:
        print(f"[paired] {label}")
        res, pts = paired(label, ulg, tl, by_tlog)
        if res is None:
            print(f"  no airborne flight in {tl.name} overlaps {ulg.name}")
            continue
        pres.append(res)
        pd.DataFrame([pub(p) for p in pts]).to_csv(
            out / "supplemental" / f"paired_{label.split()[0]}_{tl.stem.replace(' ', '_')}.csv", index=False)
        if (label, ulg, tl) in PAIRS:
            ppts.append((label, res, pts))
            summ, ser = operational_series(label, ulg, res, pts)
            ops.append((summ, ser))
            pd.DataFrame(ser["per"]).to_csv(out / "supplemental" / f"operational_{label.split()[0]}.csv",
                                            index=False, float_format="%.4f")
    pd.DataFrame([pub(p) for p in pres]).to_csv(out / "supplemental" / "paired_summary.csv", index=False,
                                                float_format="%.4f")
    pd.DataFrame([s for s, _ in ops]).to_csv(out / "supplemental" / "operational_coincidence.csv", index=False,
                                             float_format="%.4f")

    # ---- figures
    fig_stage_mdr(agg, out)
    fig_latency_cdf({a["group"]: np.concatenate([lats[t] for t in GROUPS[a["group"]]]) for a in agg}, out)
    fig_update(rows, agg, out)
    dev = max((f for f in flights if f["category"] == "Developmental"), key=lambda f: f["airborne_s"])
    cmp_ = [f for f in flights if f["category"] == "Competition"]
    rep_c = max(cmp_, key=lambda f: f["airborne_s"]) if cmp_ else None
    fig_interarrival([f for f in (dev, rep_c) if f], out, "fig4_flight_interarrival_representative.png",
                     "Position-message inter-arrival times, representative flights")
    worst = max(flights, key=lambda f: f["longest_gap_s"])
    if worst not in (dev, rep_c):
        fig_interarrival([worst], out, "fig5_flight_interarrival_longest_gap.png",
                         "Position-message inter-arrival times, flight with the longest gap")
    for summ, ser in ops:
        fig_operational(ser, summ, out)
    fig_position_discrepancy(ppts, out)
    fig_signed_position(ppts, out)

    ft1 = flight_test1_summary()
    pd.DataFrame([ft1]).to_csv(out / "supplemental" / "flight_test1_summary.csv", index=False, float_format="%.4f")

    write_results(out, rows, agg, flights, fagg, pres, cf, [s for s, _ in ops], ft1)
    print(f"\nWrote {out}")


def write_results(out, rows, agg, flights, fagg, pres, cf, ops, ft1):
    t1 = md_table(
        ["Metric"] + [a["group"] for a in agg],
        [("Number of tests", *[a["tests"] for a in agg]),
         ("Published messages", *[a["published"] for a in agg]),
         ("Received messages (unique, decoded)", *[a["received"] for a in agg]),
         ("Data integrity (%)", *[fmt(a["integrity_pct"], ".1f") for a in agg]),
         ("Message delivery rate (%)", *[fmt(a["mdr_pct"], ".1f") for a in agg]),
         ("Median latency (s), estimated", *[fmt(a["latency_median_s"]) for a in agg]),
         ("95th percentile latency (s), estimated", *[fmt(a["latency_p95_s"]) for a in agg]),
         ("Latency samples (matched messages)", *[a["latency_n"] for a in agg]),
         ("Effective update frequency (Hz)", *[fmt(a["effective_hz"], ".3f") for a in agg]),
         ("Normalized update frequency (%)", *[fmt(a["normalized_pct"], ".1f") for a in agg]),
         ("Median inter-arrival time (s)", *[fmt(a["interarrival_median_s"]) for a in agg]),
         ("95th percentile inter-arrival time (s)", *[fmt(a["interarrival_p95_s"]) for a in agg]),
         ("Longest communication gap (s)", *[fmt(a["longest_gap_s"], ".1f") for a in agg])])
    stage = md_table(["Stage (cumulative, % of published)"] + [a["group"] for a in agg],
                     [("UAV MAVLink bridge log", *[f"{fmt(a['mdr_bridge_pct'], '.1f')} ({a['mdr_bridge_tests']} tests)"
                                                   for a in agg]),
                      ("Ground MAVLink router log", *[fmt(a["mdr_router_pct"], ".1f") for a in agg]),
                      ("Ground decoder output (end-to-end)", *[fmt(a["mdr_pct"], ".1f") for a in agg])])
    per_test = md_table(
        ["Test", "Bridge", "Configured Hz", "Copies", "Published", "Received", "Integrity %", "MDR %",
         "Median est. latency s", "Effective Hz", "Normalized %", "Longest gap s", "Normalized gap (periods)",
         "Negative cross-clock delays"],
        [(r["test"], r["group"].split()[0], r["configured_hz"], r["copies"], r["published"], r["received_decoded"],
          fmt(r["integrity_pct"], ".1f"), fmt(r["mdr_pct"], ".1f"), fmt(r["latency_median_s"]),
          fmt(r["effective_hz"], ".3f"), fmt(r["normalized_pct"], ".1f"), fmt(r["longest_gap_s"], ".1f"),
          fmt(r["longest_gap_periods"], ".1f"), r["negative_cross_clock_delays"]) for r in rows])
    clocks = md_table(
        ["Test", "UAV bridge hop (s), same clock", "UAV→router (s), cross-clock", "Router→decoder (s), cross-clock",
         "End-to-end (s), cross-clock", "Minimum end-to-end (s)"],
        [(r["test"], fmt(r["uav_hop_median_s"], ".3f"), fmt(r["uav_to_router_median_s"]),
          fmt(r["router_to_decoder_median_s"]), fmt(r["latency_median_s"]), fmt(r["latency_min_s"])) for r in rows])
    t2 = md_table(
        ["Metric"] + [a["category"] for a in fagg],
        [("Number of flights", *[a["flights"] for a in fagg]),
         ("Total airborne duration (s)", *[fmt(a["airborne_s"], ".1f") for a in fagg]),
         ("Configured position rate(s) (Hz)", *[a["configured_rates_hz"] for a in fagg]),
         ("Unique received position messages", *[a["unique_received"] for a in fagg]),
         ("Effective update frequency (Hz)", *[fmt(a["effective_hz"], ".3f") for a in fagg]),
         ("Normalized update frequency (%)", *[fmt(a["normalized_pct"], ".1f") for a in fagg]),
         ("Median inter-arrival time (s)", *[fmt(a["interarrival_median_s"]) for a in fagg]),
         ("95th percentile inter-arrival time (s)", *[fmt(a["interarrival_p95_s"]) for a in fagg]),
         ("Longest communication gap (s)", *[fmt(a["longest_gap_s"], ".1f") for a in fagg])])
    per_flight = md_table(
        ["Category", "Airborne window start (UTC)", "tlog", "OCS (context)", "Airborne s", "Configured Hz",
         "Unique received", "Effective Hz", "Normalized %", "Median IAT s", "p95 IAT s", "Longest gap s"],
        [(f["category"], f["window_start_utc"], f["tlog"], f["ocs_context"], fmt(f["airborne_s"], ".1f"),
          f"{f['configured_hz']:g}", f["unique_received"], fmt(f["effective_hz"], ".3f"),
          fmt(f["normalized_pct"], ".1f"), fmt(f["interarrival_median_s"]), fmt(f["interarrival_p95_s"]),
          fmt(f["longest_gap_s"], ".1f")) for f in sorted(flights, key=lambda f: f["window_start_utc"])])
    main_p = [p for p in pres if "router" not in p["flight"]]
    t3 = md_table(
        ["Flight", "Observation (s)", "Matched messages", "Estimated MDR (%)", "Median est. latency (s)",
         "p95 est. latency (s)", "Median horizontal discrepancy (m)", "p95 horizontal discrepancy (m)"],
        [(p["flight"], fmt(p["observation_s"], ".1f"), p["matched"],
          f"{fmt(p['mdr_est_pct'], '.1f')} ({p['received_unique']}/{p['expected_sends_est']})",
          fmt(p["latency_median_s"], ".3f"), fmt(p["latency_p95_s"], ".3f"),
          fmt(p["horiz_median_m"], ".3f"), fmt(p["horiz_p95_m"], ".3f")) for p in main_p])
    t3x = md_table(
        ["Flight / ground log", "Configured Hz", "Min est. latency (s)", "Negative latencies",
         "Whole-hour offset removed (h)", "Max onboard sample offset (ms)"],
        [(f"{p['flight']} / {p['tlog']}", f"{p['configured_hz']:g}", fmt(p["latency_min_s"], ".3f"),
          p["negative_latencies"], p["whole_hour_offset_removed_h"], p["onboard_sample_offset_max_ms"]) for p in pres])
    fl_by_win = {f["window_start_utc"]: f for f in flights}
    t3s = md_table(
        ["Flight", "Configured Hz", "Median position agreement (cm)", "p95 position agreement (cm)",
         "Median north / east diff (cm)", "Median along-track diff (cm)",
         "Median est. latency (s)", "p95 est. latency (s)", "Effective Hz", "Normalized %", "Longest gap (s)"],
        [(p["flight"], f"{p['configured_hz']:g}", fmt(p["horiz_median_m"] * 100, ".1f"),
          fmt(p["horiz_p95_m"] * 100, ".1f"),
          f"{p['north_median_m'] * 100:+.1f} / {p['east_median_m'] * 100:+.1f}",
          f"{p['along_median_m'] * 100:+.1f}",
          fmt(p["latency_median_s"], ".3f"), fmt(p["latency_p95_s"], ".3f"),
          fmt(fl_by_win[p["window_start_utc"]]["effective_hz"], ".3f"),
          fmt(fl_by_win[p["window_start_utc"]]["normalized_pct"], ".1f"),
          fmt(fl_by_win[p["window_start_utc"]]["longest_gap_s"], ".1f")) for p in main_p])
    cft = md_table(["Competition flight (airborne window start, UTC)", "Router frames OK", "Router frames bad",
                    "Bad per 100 good"],
                   [(c["flight"], c["router_frames_good"], c["router_frames_bad"], fmt(c["bad_per_100_good"], ".1f"))
                    for c in cf])
    xchk = [p for p in pres if "router" in p["flight"]]
    opt = md_table(
        ["Measurement"] + [o["flight"] for o in ops],
        [("Messages with estimated latency", *[o["messages"] for o in ops]),
         ("Interruptions (inter-arrival > 2 configured periods)", *[o["interruptions_gt_2_periods"] for o in ops]),
         ("Uplink RSSI min / median / max (dBm)", *[f"{fmt(o['uplink_rssi_min_dbm'], '.0f')} / "
                                                     f"{fmt(o['uplink_rssi_median_dbm'], '.0f')} / "
                                                     f"{fmt(o['uplink_rssi_max_dbm'], '.0f')}" for o in ops]),
         ("Uplink link quality, median (%)", *[fmt(o["uplink_lq_median_pct"], ".0f") for o in ops]),
         ("Horizontal distance from take-off point, median / max (m)",
          *[f"{fmt(o['dist_horiz_median_m'], '.1f')} / {fmt(o['dist_horiz_max_m'], '.1f')}" for o in ops]),
         ("Spearman ρ, estimated latency vs uplink RSSI", *[fmt(o["spearman_latency_vs_rssi"]) for o in ops]),
         ("Spearman ρ, estimated latency vs distance", *[fmt(o["spearman_latency_vs_distance"]) for o in ops]),
         ("Median uplink RSSI, slowest 5 % of messages (dBm)",
          *[fmt(o["rssi_median_top5pct_latency_dbm"], ".0f") for o in ops]),
         ("Median distance, slowest 5 % of messages (m)", *[fmt(o["dist_median_top5pct_latency_m"], ".1f") for o in ops]),
         ("Median uplink RSSI during interruptions (dBm)", *[fmt(o["rssi_median_during_gaps_dbm"], ".0f") for o in ops]),
         ("Median distance during interruptions (m)", *[fmt(o["dist_median_during_gaps_m"], ".1f") for o in ops])])

    ft1_table = md_table(
        ["Stage", "Beacon detections", "MEMORY_VECT messages"],
        [("Published by UAV bridge", ft1["detections"], ft1["copies_sent"]),
         ("Received at ground router", 0 if ft1["router_memory_vect"] == 0 else "N/A",
          ft1["router_memory_vect"]),
         ("Decoded at ground station", ft1["decoder_rows"], "N/A"),
         ("UAV telemetry forwarded by router in same interval", "N/A",
          f"{ft1['router_frames_in_window']} packets "
          f"(~{fmt(ft1['router_frames_per_s_in_window'], '.0f')}/s)")])

    text = f"""# Revised results: UAV-to-ground ROS2-MAVLink communication over ExpressLRS

Generated {datetime.now():%Y-%m-%d %H:%M} by `tests/elrs_testing/revised_comm_analysis.py` from `tests/elrs_testing/data/`.
Definitions, inputs, assumptions and limitations: [METHODOLOGY.md](METHODOLOGY.md). Per-test, per-flight and
per-message values: `supplemental/`.

**Measured** = computed from timestamps on a single clock or from message counts with a known source.
**Estimated** = depends on cross-machine clock alignment or on an inferred source count. **N/A** = not calculable
from the available data.

## Experiment 1: Bench beacon communication

### Table 1. Bench beacon communication performance

{t1}
Latency is **estimated**: publish and decode timestamps come from different, unsynchronized machines
(see "Clock check" below). {sum(r["latency_excluded"] for r in rows)} latency samples are excluded (test 11,
`tracking_id` 81–84): an ~11 s ground-computer pause, during which the router received no data and then a burst
holding the full 11 s of telemetry, and the decoder clock fell ~10 s further behind the router clock. These beacons
were delivered and still count in delivery, integrity and update frequency. The
{sum(r["interarrivals_excluded"] for r in rows)} inter-arrival intervals that start or end at these beacons are also
excluded from inter-arrival times and the longest gap (test 11 longest gap with them:
{fmt(max(r["longest_gap_incl_excluded_s"] for r in rows if r["test"] == "test11"), ".1f")} s on the decoder clock,
~13.7 s on the router clock).

### Delivery at each pipeline stage

{stage}
The UAV bridge log has no entry for the first two beacons (`tracking_id` 0 and 1) of tests 4, 6 and 8. They are
**assumed** to have reached the bridge (an error in the log) and are counted at the UAV bridge stage
({sum(r["bridge_log_assumed"] for r in rows)} beacons). They did not reach the ground router or decoder, so they count
as lost between the UAV bridge and the ground router; no other metric is affected.

### Per test (supplemental)

{per_test}
Normalized gap = longest gap × configured publish rate, i.e. the longest gap in publish periods (1.0 = no missed
update; about n + 1 = n consecutive updates missing).

### Clock check (supplemental)

Median stage delays. Only the UAV bridge hop is on a single clock. Negative values in cross-clock columns can only
come from clock offset.

{clocks}
## Experiment 2: Operational flight telemetry (GLOBAL_POSITION_INT, UAV to ground station)

### Table 2. Operational flight telemetry performance

{t2}
Normalized update frequency uses each flight's configured rate (inferred from the drone's send clock). It is not a
message delivery rate: the number of messages the drone actually sent is not known for these flights.

### Per flight (supplemental)

{per_flight}
### Table 3. Paired onboard and ground-station analysis

Only flights with both an onboard ULog and a ground log. These metrics were **not** measured on the other flights.

{t3}
Delivery rate and latency are **estimated** (see METHODOLOGY.md, Section C). Horizontal discrepancy is agreement
between the onboard position estimate and the received position, not absolute GPS accuracy.

### Table 3a. Paired-flight diagnostics summary

{t3s}
Position agreement = horizontal discrepancy between the received and onboard positions (not GPS accuracy).
Signed differences are received − onboard. Along-track is the component along the UAV's direction of travel
(velocity in the received message; + = received position ahead), computed only above {ALONG_MIN_SPEED:g} m/s:
{"; ".join(f"{p['flight']}: n = {p['along_n']}, 5th–95th percentile {p['along_p5_m'] * 100:+.1f} to "
           f"{p['along_p95_m'] * 100:+.1f} cm, {p['along_neg_pct']:.0f} % negative" for p in main_p)}.
A consistently negative along-track difference means the received position lags the onboard estimate at the
message's timestamp, consistent with the message carrying a slightly older estimate than its `time_boot_ms`
(inferred; PX4 source not checked). It is a timing offset in the message contents, not a transmission error.
Latency is estimated; update frequency and gap use OCS receive times within the airborne window.

### Table 3 diagnostics (supplemental)

{t3x}
{"Cross-check: the 2026-11-11 flight measured at the ground router (router-CSV arrival times) instead of QGC "
 "gives an estimated MDR of " + fmt(xchk[0]['mdr_est_pct'], '.1f') + "% and median estimated latency "
 + fmt(xchk[0]['latency_median_s'], '.3f') + " s." if xchk else ""}

### Corrupted router frames during competition flights (supplemental context)

Only the competition package has a per-frame router log; developmental flights have no equivalent, so this is
context, not a compared metric.

{cft}
## Supporting operational communication analysis

Uplink RSSI and distance are **supporting measurements** used to interpret latency, update frequency and
continuity on the two paired flights. They are not primary metrics, and this is not an RF propagation, range,
antenna or link-budget analysis. Sources, direction and alignment: METHODOLOGY.md, Section E.

{opt}
N/A = not calculable (for example, no interruptions occurred). A correlation or co-occurrence here does not show
that signal strength or distance caused a latency change or interruption; both also vary with flight phase,
vehicle orientation and other traffic on the link. Uplink RSSI is not a measurement of the downlink that carries
the position telemetry.

## Flight test 1 (2026-10-29): beacons not received at the ground station

During a developmental flight the UAV published {ft1['detections']} beacon detections ({ft1['colors']}; each sent
twice, {ft1['copies_sent']} MEMORY_VECT messages) between {ft1['publish_start_utc']} and {ft1['publish_end_utc']}
(UTC). The Windows router was receiving and forwarding UAV telemetry throughout this interval
({ft1['router_frames_in_window']} complete MAVLink packets, about {fmt(ft1['router_frames_per_s_in_window'], '.0f')}
per second), but logged {ft1['router_memory_vect']} MEMORY_VECT packets, and the ground decoder logged
{ft1['decoder_rows']} beacons (delivery {fmt(ft1['mdr_pct'], '.0f')}%). This version of the router log recorded only
complete, valid packets, so it does not show whether the beacon packets were lost or arrived corrupted. The test
predates the 11/02 bridge update, and the result is consistent with the downlink congestion of the original bridge,
but this test alone does not establish the cause. It is reported for completeness and is not included in the
Experiment 1 metrics. Data: `tests/elrs_testing/flight_test1/`; values: `supplemental/flight_test1_summary.csv`.

### Table 4. Flight test 1 beacon delivery by pipeline stage

{ft1_table}
## Figures

1. `fig1_stage_delivery_rate.png`: cumulative delivery rate at each bench pipeline stage, original vs updated bridge.
   Pooled over tests; the bridge stage excludes test 5 (no bridge log); duplicate copies are not counted.
2. `fig2_latency_cdf_estimated.png`: estimated bench latency distribution (CDF), original vs updated bridge.
   Publish (UAV) and decode (WSL) clocks are unsynchronized, so curve differences may partly reflect clock offset.
3. `fig3_update_frequency.png`: normalized and effective update frequency per bench test. Dashed line = configured
   rate.
4. `fig4_flight_interarrival_representative.png`: position-message inter-arrival times (OCS receive times of unique
   GLOBAL_POSITION_INT), representative developmental and competition flights. Dashed line = configured send period.
5. `fig5_flight_interarrival_longest_gap.png` (if present): the flight with the longest communication gap.
6. `fig6_operational_<date>.png`: per paired flight, estimated latency over time, uplink RSSI over time, estimated
   latency vs horizontal distance from the take-off point, and position inter-arrival over time (supporting). RSSI
   is uplink (ground → UAV); distance is horizontal from the take-off point; grey bands = inter-arrival > 2 configured
   periods; dashed lines = median latency / configured send period. Co-occurrence does not establish cause.
7. `fig7_position_discrepancy_paired.png`: horizontal discrepancy between received and onboard positions for the
   paired flights (distribution and over the airborne window). Agreement, not GPS accuracy; the residual mainly
   reflects the ULOG sampling offset (up to ~0.1 s).
8. `fig8_signed_position_difference_paired.png`: signed received − onboard position difference for the paired
   flights: north/east components (scatter) and along-track component (CDF; + = received position ahead in the
   direction of travel, computed above {ALONG_MIN_SPEED:g} m/s).
"""
    (out / "RESULTS.md").write_text(text, encoding="utf-8")
    (out / "METHODOLOGY.md").write_text(methodology(rows, flights), encoding="utf-8")


def methodology(rows, flights):
    tl = sorted({f["tlog"] for f in flights})
    bench_inputs = "\n".join(f"- `{r['test']}`: {r['logs']} ({r['notes']})" for r in rows)
    return f"""# Methodology

## A. Scope

The analysis evaluates the UAV-to-ground segment of the communication pipeline: ROS2 beacon publisher (UAV) →
MAVLink bridge (UAV) → ExpressLRS radio link → MAVLink router (ground, Windows) → beacon decoder (ground, WSL).
Experiment 1 evaluates beacon messages on the bench. Experiment 2 evaluates standard MAVLink position telemetry
(GLOBAL_POSITION_INT) during flights, as supporting evidence about the radio link; it does **not** validate in-flight
beacon transmission, which was not performed because the UAV was damaged. OCS, command, RoboCommand and USV
performance are outside the scope.

## B. Experiment 1: bench beacon communication

**Inputs** (`data/phase1_bench/`; stage logs matched on `tracking_id`):

{bench_inputs}

Stage logs: source = ROS2 publisher (`topic` column), relay = UAV MAVLink bridge, router = ground MAVLink router
(`elrs_windows_router.py --wsl-log`), ground = decoder output. Test 5 has no bridge log; test 1's router log stores
raw serial chunks, from which CRC-valid beacon frames are recovered.

**Message delivery rate.** MDR = unique beacons reaching a stage ÷ unique beacons published × 100, per stage
(cumulative) and end to end (decoder). A beacon counts once however many copies arrive.

**Data integrity.** For each unique decoded beacon (first decoded row per `tracking_id`): latitude/longitude within
{POS_TOL_M * 100:.0f} cm of the published value (the wire format carries int32 × 1e-7°, about 1.1 cm resolution),
colour equal, blinking status equal. Altitude is published but not carried by the beacon wire format, so it is not
evaluated. Integrity = correct ÷ unique received × 100.

**Latency (estimated).** Decoder receive time (WSL clock) − publish time (UAV clock), for every delivered beacon
(first copy to arrive). The stage delays cross three unsynchronized clocks (UAV, Windows, WSL). The logs show
negative cross-clock delays and test-to-test shifts of the router→decoder delay that move the end-to-end value by
seconds, so absolute latency and the original-vs-updated comparison carry an uncertainty of the order of the
observed offsets (seconds). Only the UAV bridge hop (publish → bridge, same clock) is a directly measured delay.

**Update frequency.** Observation duration = published beacons × configured publish period (from NOTES.md).
Effective frequency = unique received ÷ duration; normalized = effective ÷ configured rate × 100. Because the
duration is defined by the publication schedule, the normalized value equals the delivery rate on the bench; this
is a consequence of the definition, not a separate finding. Groups are pooled: Σ received ÷ Σ duration and
Σ received ÷ Σ (duration × rate).

**Continuity.** Inter-arrival times between consecutive unique beacons at the decoder (decoder clock only),
within each test; never across tests. Median and 95th percentile are taken over all inter-arrivals in the group;
the longest gap is the maximum over tests. No intervals were excluded.

**Conditions that differ between groups** (so differences are not attributed to the bridge alone): publish rate
(1, 0.5, 0.25 Hz), number of copies per beacon (one in tests 1–5, two in tests 6–11), MAVLink telemetry stream
rates (changed in tests 3–4), Windows-side message conversion (test 2), transmit power 50 mW (tests 10–11), and
test date (tests 8–11 were run on a different day from tests 1–7).

## C. Experiment 2: operational flight telemetry

**Inputs:** QGC tlogs in `data/qgc_tlogs/` ({len(tl)} with airborne flights: {", ".join(f"`{t}`" for t in tl)});
onboard ULogs `data/onboard_ulogs/log_115_2026-10-28-15-02-30.ulg` and `log_152_2026-11-11-09-51-15.ulg`;
competition run windows and router frames from `data/competition_package/drone_log_package_20261117/`
(router CSVs); local-OCS context from `data/ground_gui_sessions/*/ocs.log`. Each flight is taken from exactly one
QGC tlog, so no flight is counted twice; the package's router CSVs are used only for the competition time windows,
the corrupted-frame context and a cross-check.

**Flights and observation windows.** An armed segment (≥ 5 s) is a flight if the median throttle while the
relative altitude reads ≥ 1 m is at least 20 % (the vehicle hovers at about 27 %); otherwise it is a ground test
and excluded. The observation window runs from the first to the last received position message with relative
altitude ≥ {ALT_UP_M:.0f} m, which removes take-off preparation and post-landing time. Flights inside a competition
run window are "Competition"; all others are "Developmental". Whether an OCS was running (any local OCS log line
inside the window) is recorded as context only; "no local OCS log" means no OCS log line on this laptop falls
inside the window, not that no OCS was running. For the 2026-11-09 and 2026-11-10 sessions most OCS log lines were
stamped on a clock 2 h ahead of the QGC tlog clock (determined by matching the UAV speed and heading logged by the
OCS against tlog VFR_HUD; best fit −2.00 h); those lines were shifted by −2 h before the comparison.

**Unique messages.** GLOBAL_POSITION_INT from system 1 / component 1, de-duplicated on `time_boot_ms`
(the drone's send timestamp); the first ground arrival of each is used.

**Configured rate.** Inferred per flight from the drone's own send clock: 10th-percentile spacing of consecutive
received `time_boot_ms`, snapped to the nearest of {", ".join(f"{s:g}" for s in RATE_STEPS)} Hz. Lost messages only
lengthen spacings, so the short end of the distribution reflects the configured period.

**Update frequency.** Observation duration = window length + one configured send period (n messages span n − 1
periods; as on the bench, each message stands for one period). Effective = unique received ÷ duration; normalized =
unique received ÷ (duration ×
configured rate) × 100, pooled over flights. This is not a delivery rate: the drone's actual send count is unknown
for flights without an onboard log.

**Continuity.** Inter-arrival times of unique messages using QGC reception timestamps, within each flight's window;
never across flights. No gaps inside a window were excluded.

**Paired flights (Table 3).** For 2026-10-28 and 2026-11-11 the received messages are matched to the onboard
`vehicle_global_position` estimate with the nearest timestamp on the same boot clock (`time_boot_ms`, tolerance
{MATCH_MAX_S * 1000:.0f} ms).
- *Estimated MDR:* the onboard log does not record MAVLink transmissions, so the source count is inferred as
  (last − first send time) × configured rate + 1, assuming continuous transmission at the configured rate.
- *Estimated latency:* QGC arrival time (laptop clock) − send time, where send time = `time_boot_ms` converted to UTC
  with the onboard GPS (`time_utc_usec` − boot timestamp, median). The ground and onboard times differ by a whole
  number of hours, which is removed; this does not establish sub-second synchronization of the laptop clock, and the
  conversion also carries the GPS-message timing delay (tens of ms). The laptop clock's synchronization was not
  logged, so latency is reported as estimated; its uncertainty is the unknown laptop clock error.
- *Horizontal discrepancy:* distance between the received position and the matched onboard estimate. The onboard
  estimate is logged at about 5 Hz, so the matched sample can be up to about 100 ms from the send time and the
  discrepancy includes vehicle motion over that interval; it is agreement between the onboard estimate and the
  received data, not absolute GPS accuracy.

## D. Supporting operational measurements (paired flights only)

These measurements aid interpretation of latency, update frequency and continuity. They are not additional
performance metrics, and no RF propagation, range, antenna or link-budget analysis is made.

**RSSI: source, units, direction.** Onboard PX4 topic `radio_status` in each ULog (logged at the receiver's report
rate), populated from MAVLink RADIO_STATUS generated by the UAV's ExpressLRS receiver in MAVLink mode. Field
mapping, following the ExpressLRS convention and consistent with the recorded ranges: `remote_rssi` = uplink RSSI
as a positive magnitude (48–85 in these logs), reported here as −value dBm; `rssi` = uplink link quality × 2.55
(147–254, i.e. 58–100 %); `remote_noise` is 0 throughout. This mapping was inferred from the value ranges and the
firmware convention, not verified against the source of the exact firmware build flown. **Direction: uplink**
(ground transmitter → UAV receiver), measured at the UAV. Position telemetry travels on the **downlink** (UAV →
ground); downlink RSSI was not logged (the ground tlogs contain no RADIO_STATUS), so the RSSI shown describes the
reverse direction of the same radio link.

**Distance.** The ground-station position was not logged. Distance is the **horizontal** distance between the
vehicle's onboard local position (`vehicle_local_position` x, y) and the PX4 home position in effect at the start of
the airborne window (the take-off point), used as a proxy for UAV-to-ground-station distance. The position of the
ground station relative to the take-off point was not recorded, so the true station distance may differ from this
proxy by up to that separation. The largest difference between 3-D and horizontal distance at a message is reported in
`supplemental/operational_coincidence.csv`.

**Timestamp alignment.** Each received message is matched to RSSI and position by its `time_boot_ms` (onboard boot
clock; nearest RSSI sample within 1 s, nearest position within 0.5 s). Estimated latency is as in Section C.
Inter-arrival intervals use ground (QGC) reception times only. For plotting, continuous onboard series (RSSI) are
placed on the ground timeline by adding the flight's median (arrival − send) time; this shifts them by at most the
latency spread (under 1 s).

**Coincidence analysis.** An interruption is an inter-arrival interval longer than two configured send periods.
Reported: Spearman rank correlation of estimated latency with uplink RSSI and with distance (rank-based, so no
linear relation is assumed); median RSSI and distance among the slowest 5 % of messages and during interruptions,
compared with the whole window. These describe co-occurrence only; signal strength and distance both vary with
flight phase, attitude and link traffic, so no causal conclusion is drawn.

**Reuse of earlier figures.** The per-flight figures in `report_v8` (`f3_latency`, `f6_radio_signal`,
`f7_latency_vs_distance`, `f9_update_intervals`) use the same latency calculation, but cover the whole armed period
rather than the airborne window, plot link quality and RSSI on one "raw units" axis, use a Pearson correlation, and
show intervals as histograms rather than over time. They are therefore not reused; `fig6_operational_<date>.png`
replaces them for this report. The earlier figures are unchanged.

## E. Limitations

- Bench latency is not directly measurable with the recorded clocks; only delivery, integrity, update frequency and
  continuity are clock-independent on the bench.
- Bench groups differ in more than the bridge implementation (Section B).
- The first two beacons of tests 4, 6 and 8 are missing from the UAV bridge log. They are assumed to have reached
  the bridge (log error) and counted at that stage only; if they were in fact never relayed (e.g. published before
  the bridge's ROS2 subscription was established), the bridge-stage rate is 99.3% (original) / 99.5% (updated) and
  the updated bridge lost no relayed beacons on the radio path.
- Test 11 contains an ~11 s ground-computer pause (no router data, then a burst holding the full 11 s of telemetry;
  the WSL decoder clock lagged the Windows router clock by ~1.3 s before, ~11.3 s for `tracking_id` 81–84 and ~2.5 s
  after). The latency samples of `tracking_id` 81–84, and the inter-arrival intervals that start or end at them,
  are excluded. With them, test 11's longest gap is 12.6 s on the decoder clock (between 84 and 85), ~13.7 s on
  the router clock (between 80 and 81).
- Flight telemetry is standard MAVLink telemetry, not the custom beacon messages; its performance does not show that
  beacons would perform the same in flight. End-to-end UAV-to-USV beacon communication was not tested and remains
  future work.
- Only two flights have onboard logs, so delivery, latency and integrity in flight rest on two flights.
- The competition flights include the flight that ended in the UAV damage; its gaps are kept because they occurred
  inside its airborne window.
"""


if __name__ == "__main__":
    main()
