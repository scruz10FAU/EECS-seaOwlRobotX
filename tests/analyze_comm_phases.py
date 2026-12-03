#!/usr/bin/env python3
"""
analyze_comm_phases.py -- communication metrics for proposal phases 2, 3 and 4,
computed from ground-side logs only (no drone-side data needed).

  Phase 2  flight:  UAV -> ELRS/WiFi -> router -> ground bridge
  Phase 3  bench :  UAV -> ground -> OCS -> RoboCommand MQTT / USV guidance
  Phase 4a flight:  UAV -> ground -> local OCS (laptop) -> RoboCommand MQTT
  Phase 4b flight:  UAV -> ground -> USV team OCS -> RoboCommand (competition package runs)

Inputs (read-only):
  logs/ground_gui/<session>/{router,ground,ocs,broker}.log
  QGroundControl .tlog files (default: %USERPROFILE%/OneDrive/Documents/QGroundControl/Telemetry)

Outputs (always a NEW folder, nothing is overwritten):
  tests/elrs_testing/analysis/comm_phases_<YYYYmmdd_HHMMSS>/
      sessions.csv    one row per ground-GUI session
      flights.csv     one row per armed segment found in the tlogs
      roundtrip.csv   RoboCommand RunStart -> drone ACK, restart request -> drone ACK
      summary.md      per-phase tables + limitations
      onboard_vs_ground_<ulg>.csv/.png   with --onboard: each received position vs the onboard estimate

Usage (Windows; pymavlink is installed for 3.10):
  py -3.10 tests/analyze_comm_phases.py
  py -3.10 tests/analyze_comm_phases.py --tlog-dir "D:/other/tlogs" --max-tlog-mb 1000
  py -3.10 tests/analyze_comm_phases.py --onboard "<flight>.ulg" "<same flight>.tlog"
  py -3.10 tests/analyze_comm_phases.py --package "<pkg>" --ocs-log "<other folder>/ocs.log"
"""

import argparse
import bisect
import csv
import datetime as dt
import os
import re
import statistics
import sys
from collections import defaultdict
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
DEFAULT_LOGS = REPO / "logs" / "ground_gui"
DEFAULT_TLOG_DIR = Path(os.environ.get("USERPROFILE", str(Path.home()))) / "OneDrive" / "Documents" / "QGroundControl" / "Telemetry"
ROUTER_PERIOD_S = 5.0          # elrs_windows_router.py --stats-period default
SEABIRD_COMPS = (191, 192)     # mission gate / restart helper components on the UAV
RTT_MAX_S = 300.0              # an ACK more than this after the request is not matched


# ── small helpers ─────────────────────────────────────────────────────────────

def pct(sorted_vals, p):
    if not sorted_vals:
        return None
    k = max(0, min(len(sorted_vals) - 1, int(round(p / 100.0 * len(sorted_vals) + 0.5)) - 1))
    return sorted_vals[k]


def gaps(ts):
    ts = sorted(ts)
    return [b - a for a, b in zip(ts, ts[1:])]


RUN_SPLIT_S = 300.0   # a gap longer than this = the process was not running (separate runs in one log)


def gap_stats(ts, prefix):
    allg = gaps(ts)
    g = sorted(x for x in allg if x <= RUN_SPLIT_S)
    out = {f"{prefix}_count": len(ts), f"{prefix}_runs": 1 + sum(1 for x in allg if x > RUN_SPLIT_S) if ts else 0}
    if g:
        span = sum(g)
        out[f"{prefix}_rate_hz"] = round(len(g) / span, 3) if span > 0 else None
        out[f"{prefix}_gap_median_s"] = round(statistics.median(g), 3)
        out[f"{prefix}_gap_p95_s"] = round(pct(g, 95), 3)
        out[f"{prefix}_gap_max_s"] = round(g[-1], 3)
        out[f"{prefix}_gaps_over_2s"] = sum(1 for x in g if x > 2.0)
    return out


def r(x, n=3):
    return None if x is None else round(x, n)


def read_lines(p):
    try:
        with open(p, "r", encoding="utf-8", errors="replace") as f:
            return f.read().splitlines()
    except FileNotFoundError:
        return []


def local_epoch(d, hh, mm, ss):
    return dt.datetime(d.year, d.month, d.day, hh, mm, ss).timestamp()


# ── router.log ────────────────────────────────────────────────────────────────

RE_KV = re.compile(r"(\w+)=(\S+)")


def parse_router(lines):
    iv = []
    switches = 0
    for ln in lines:
        if ln.startswith("Last interval:"):
            d = {}
            for k, v in RE_KV.findall(ln):
                try:
                    d[k] = int(v)
                except ValueError:
                    d[k] = v
            iv.append(d)
        elif ln.startswith("Uplink now over"):
            switches += 1
    out = {"router_intervals": len(iv)}
    if not iv:
        return out
    S = lambda k: sum(d.get(k, 0) for d in iv if isinstance(d.get(k, 0), int))
    valid, lost = S("valid_frames"), S("lost_frames_estimate")
    dur = len(iv) * ROUTER_PERIOD_S
    rx_intervals = [d for d in iv if d.get("serial_bytes", 0) or d.get("wifi_frames", 0)]
    out.update({
        "router_duration_s": dur,
        "router_valid_frames": valid,
        "router_lost_frames": lost,
        "router_frames_per_s": r(valid / dur, 2),
        "router_seq_loss_pct": r(100.0 * lost / (valid + lost), 1) if valid + lost else None,
        "router_duplicates": S("duplicate_frames"),
        "router_out_of_order": S("out_of_order_frames"),
        "router_bad_bytes": S("bad_data"),
        "router_parser_errors": S("parser_errors"),
        "router_beacons": S("beacons"),
        "router_elrs_frames": S("elrs_frames"),
        "router_wifi_frames": S("wifi_frames"),
        "router_wifi_dup_dropped": S("dup_dropped"),
        "router_uplink_wifi_intervals": sum(1 for d in iv if d.get("uplink") == "wifi"),
        "router_uplink_switches": switches,
        "router_zero_frame_intervals": sum(1 for d in iv if d.get("valid_frames", 0) == 0),
        "router_zero_frame_intervals_while_link_seen": sum(
            1 for d in iv[iv.index(rx_intervals[0]):] if d.get("valid_frames", 0) == 0) if rx_intervals else 0,
        "router_wsl_send_failed": S("wsl_failed"),
        "router_uplink_dropped": S("uplink_dropped"),
    })
    return out


# ── ground.log (beacon_mavlink_ground.py) ─────────────────────────────────────

G = {
    "armed": re.compile(r"\[mode\] UAV\d \S+ -> STATE_\w+ \(armed\)"),
    "rs_relay": re.compile(r"\[runstart\] RunStart run_id=(\d+) verified"),
    "rs_ack": re.compile(r"UAV acknowledged RunStart run_id=(\d+)"),
    "rs_noack": re.compile(r"still no acknowledgement from the UAV for run_id=(\d+) \((\d+) sends\)"),
    "rst_req": re.compile(r"\[restart\] request (\d{6}) sent"),
    "rst_ack": re.compile(r"\[restart\] drone: OK .*request (\d{6})"),
    "f_up": re.compile(r"\[fence\] UPLOADING course"),
    "f_acc": re.compile(r"\[fence\] .*Fence accepted by PX4"),
    "f_valid": re.compile(r"\[fence\] VALID course"),
    "f_fail": re.compile(r"\[fence\] FAILED course"),
    "f_wait": re.compile(r"\[fence\] WAITING course"),
    "hold": re.compile(r"\[link\] no UAV heartbeat for (\d+(?:\.\d+)?) s"),
    "back": re.compile(r"\[link\] UAV heartbeat back after (\d+(?:\.\d+)?) s"),
    "beacons": re.compile(r"(\d+) unique beacon messages, (\d+) duplicates"),
    "sp": re.compile(r"SafePassage published: (\d+) buoys"),
    "killed": re.compile(r"-> STATE_KILLED"),
}


def parse_ground(lines):
    relayed, acked, noack_sends = set(), set(), defaultdict(int)
    rst_req, rst_ack = [], set()
    c = defaultdict(int)
    backs, holds = [], []
    uniq = dup = 0
    for ln in lines:
        if G["armed"].search(ln):
            c["armed_lines"] += 1
        if G["killed"].search(ln):
            c["killed"] += 1
        m = G["rs_relay"].search(ln)
        if m:
            relayed.add(int(m.group(1)))
        m = G["rs_ack"].search(ln)
        if m:
            acked.add(int(m.group(1)))
        m = G["rs_noack"].search(ln)
        if m:
            noack_sends[int(m.group(1))] = max(noack_sends[int(m.group(1))], int(m.group(2)))
        m = G["rst_req"].search(ln)
        if m:
            rst_req.append(m.group(1))
        m = G["rst_ack"].search(ln)
        if m:
            rst_ack.add(m.group(1))
        for k in ("f_up", "f_acc", "f_valid", "f_fail", "f_wait"):
            if G[k].search(ln):
                c[k] += 1
        m = G["hold"].search(ln)
        if m:
            holds.append(float(m.group(1)))
        m = G["back"].search(ln)
        if m:
            backs.append(float(m.group(1)))
        m = G["beacons"].search(ln)
        if m:
            uniq += int(m.group(1)); dup += int(m.group(2))
        m = G["sp"].search(ln)
        if m:
            c["safepassage_published"] += 1
    return {
        "g_armed": c["armed_lines"] > 0,
        "g_killed_events": c["killed"],
        "g_runstart_relayed": len(relayed),
        "g_runstart_acked": len(relayed & acked),
        "g_runstart_never_acked": ",".join(str(x) for x in sorted(relayed - acked)),
        "g_runstart_max_sends_without_ack": max(noack_sends.values()) if noack_sends else 0,
        "g_restart_requests": len(rst_req),
        "g_restart_acked": sum(1 for x in rst_req if x in rst_ack),
        "g_fence_uploads": c["f_up"],
        "g_fence_accepted": c["f_acc"],
        "g_fence_valid": c["f_valid"],
        "g_fence_failed": c["f_fail"],
        "g_fence_waiting": c["f_wait"],
        "g_link_gaps_recovered": len(backs),
        "g_link_gap_max_s": max(backs + holds) if (backs or holds) else 0,
        "g_link_gap_total_s": r(sum(backs), 1),
        "g_beacons_unique": uniq,
        "g_beacons_duplicate": dup,
        "g_safepassage_published": c["safepassage_published"],
        "_restart_ids": rst_req,
    }


# ── ocs.log (seaowls_ocs) ─────────────────────────────────────────────────────

RE_OCS = re.compile(r"^\[(INFO|WARN|ERROR)\] \[(\d+\.\d+)\] \[seaowls_ocs\]: (.*)")
RE_HB_SEQ = re.compile(r"heartbeat seq=(\d+)")
AIRBORNE_ALT_M = 1.0       # relative altitude counted as "up"
AIRBORNE_THR_PCT = 20      # median throttle while up; this drone hovers at ~27 %
O = {
    "hb": re.compile(r"\[SEAOWLS OCS\] UAV\d heartbeat seq=\d+ speed=(\S+) heading=(\S+) altitude=(\S+)"),
    "ros": re.compile(r"\[SEAOWLS ROS2\] UAV\d speed="),
    "stale": re.compile(r"STALE telemetry UAV"),
    "mqtt": re.compile(r"MQTT connected"),
    "rs": re.compile(r"RunStart declaration_seq=\d+ run_id=(\d+)"),
    "decl": re.compile(r"\[SEAOWLS OCS\] RunDeclaration seq="),
    "decl_not": re.compile(r"RunDeclaration NOT sent"),
    "fence_pub": re.compile(r"Published UAV geofence"),
    "fence_rb": re.compile(r"UAV\d onboard geofence course="),
    "sp": re.compile(r"SafePassage UAV\d -> RoboCommand"),
    "usv_cmd": re.compile(r"\[task\d\] \w+ .*-> USV"),
}


NO_INPUT_HZ = 0.1     # OCS UAV-status input below this during a heartbeat gap = no UAV data to report (normal ~2.3 Hz)


def live_gap_stats(hb_t, hb_seq, stale_t, ros_t):
    """OCS heartbeat gaps that count against the OCS. Skipped: gaps containing a "STALE telemetry ...
    heartbeat suppressed" line (no UAV data to report), gaps across an OCS restart (seq goes back down),
    and gaps > 2 s in which the OCS itself received almost no UAV status input (UAV silent upstream;
    the OCS does not always log STALE for this)."""
    hs, ss, rs = sorted(zip(hb_t, hb_seq)), sorted(stale_t), sorted(ros_t)

    def no_input(a, b):
        n = bisect.bisect_left(rs, b) - bisect.bisect_right(rs, a)
        return b - a > 2 and n / (b - a) < NO_INPUT_HZ
    live = sorted(b - a for (a, sa), (b, sb) in zip(hs, hs[1:])
                  if b - a <= RUN_SPLIT_S and sb > sa and bisect.bisect_right(ss, a) == bisect.bisect_left(ss, b)
                  and not no_input(a, b))
    if not live:
        return {"o_hb_live_gap_p95_s": None, "o_hb_live_gap_max_s": None, "o_hb_live_gaps_over_2s": None}
    return {"o_hb_live_gap_p95_s": round(pct(live, 95), 3), "o_hb_live_gap_max_s": round(live[-1], 3),
            "o_hb_live_gaps_over_2s": sum(1 for x in live if x > 2.0)}


def parse_ocs(lines):
    hb_t, ros_t, runstarts, stale_t, hb_seq = [], [], [], [], []
    c = defaultdict(int)
    for ln in lines:
        if ln.startswith("Traceback"):
            c["tracebacks"] += 1
        if "disconnected() takes" in ln:
            c["shutdown_tracebacks"] += 1
        m = RE_OCS.match(ln)
        if not m:
            continue
        t, body = float(m.group(2)), m.group(3)
        if m.group(1) == "ERROR":
            c["errors"] += 1
        mm = O["hb"].search(body)
        if mm:
            hb_t.append(t)
            hb_seq.append(int(RE_HB_SEQ.search(body).group(1)))
            if "nan" in mm.groups():
                c["hb_nan"] += 1
            continue
        if O["ros"].search(body):
            ros_t.append(t)
            continue
        for k in ("stale", "mqtt", "decl", "decl_not", "fence_pub", "fence_rb", "sp", "usv_cmd"):
            if O[k].search(body):
                c[k] += 1
        if O["stale"].search(body):
            stale_t.append(t)
        mm = O["rs"].search(body)
        if mm:
            runstarts.append((int(mm.group(1)), t))
    out = {
        "o_mqtt_connects": c["mqtt"],
        "o_heartbeats_nan": c["hb_nan"],
        "o_stale_suppressed": c["stale"],
        "o_runstarts_received": len(runstarts),
        "o_rundeclarations_sent": c["decl"],
        "o_rundeclarations_not_sent": c["decl_not"],
        "o_geofence_published_to_uav": c["fence_pub"],
        "o_geofence_readback": c["fence_rb"],
        "o_safepassage_forwarded": c["sp"],
        "o_usv_commands_forwarded": c["usv_cmd"],
        "o_errors": c["errors"],
        "o_tracebacks": c["tracebacks"],
        "o_tracebacks_at_shutdown": c["shutdown_tracebacks"],
        "o_first_t": min(hb_t + ros_t) if (hb_t or ros_t) else None,
        "o_last_t": max(hb_t + ros_t) if (hb_t or ros_t) else None,
    }
    out.update(gap_stats(hb_t, "o_hb"))
    out.update(live_gap_stats(hb_t, hb_seq, stale_t, ros_t))
    out.update(gap_stats(ros_t, "o_status_in"))
    out["_hb_t"] = hb_t
    out["_runstarts"] = runstarts
    return out


# ── broker.log (mosquitto) ────────────────────────────────────────────────────

def parse_broker(lines):
    first = next((float(m.group(1)) for m in (re.match(r"^(\d{9,11}):", l) for l in lines) if m), None)
    conn = sum(1 for l in lines if "New client connected" in l)
    disc = sum(1 for l in lines if re.search(r"Client \S+ (closed its connection|disconnected)", l))
    tout = sum(1 for l in lines if "has exceeded timeout" in l)
    return {"b_client_connects": conn, "b_client_disconnects": disc, "b_client_timeouts": tout, "b_first_t": first}


# ── tlogs ─────────────────────────────────────────────────────────────────────

RE_TLOG_NAME = re.compile(r"(\d{4})-(\d{2})-(\d{2}) \d{2}-\d{2}-\d{2}\.tlog$")


class SeqTracker:
    def __init__(self):
        self.last, self.recv, self.lost, self.ooo = None, 0, 0, 0

    def add(self, seq):
        self.recv += 1
        if self.last is not None:
            g = (seq - self.last - 1) % 256
            if g > 128:            # went backwards: duplicate / out of order, not loss
                self.ooo += 1
                return
            self.lost += g
        self.last = seq

    def loss_pct(self):
        n = self.recv + self.lost
        return r(100.0 * self.lost / n, 2) if n else None


def scan_tlog(path):
    from pymavlink import mavutil
    m = mavutil.mavlink_connection(str(path), dialect="common", robust_parsing=True)
    msgs = []        # (t, comp, seq, type, armed_flag_or_None, text, gpi_send_s_or_None, rel_alt_m_or_None, throttle_pct_or_None)
    while True:
        try:
            x = m.recv_msg()
        except Exception:
            continue
        if x is None:
            break
        if x.get_type() == "BAD_DATA" or x.get_srcSystem() != 1:
            continue          # only what the UAV sent (QGC's own TX is also in the tlog)
        typ = x.get_type()
        armed = None
        if typ == "HEARTBEAT" and x.get_srcComponent() == 1:
            armed = bool(x.base_mode & 128)
        text = x.text if typ == "STATUSTEXT" else None
        tb = x.time_boot_ms / 1000.0 if typ == "GLOBAL_POSITION_INT" and x.get_srcComponent() == 1 else None
        alt = x.relative_alt / 1000.0 if tb is not None else None
        thr = x.throttle if typ == "VFR_HUD" and x.get_srcComponent() == 1 else None
        msgs.append((x._timestamp, x.get_srcComponent(), x.get_seq(), typ, armed, text, tb, alt, thr))
    return msgs


def tlog_segments(msgs):
    segs, cur = [], None
    for t, comp, seq, typ, armed, text, *_ in msgs:
        if armed is None:
            continue
        if armed and cur is None:
            cur = [t, None]
        elif not armed and cur is not None:
            cur[1] = t
            segs.append(tuple(cur)); cur = None
    if cur is not None:
        cur[1] = msgs[-1][0]
        segs.append((cur[0], cur[1]))
    return segs


def window_stats(msgs, t0, t1):
    w = [x for x in msgs if t0 <= x[0] <= t1]
    trk = defaultdict(SeqTracker)
    hb, task, allt, gpi = [], [], [], set()
    for t, comp, seq, typ, armed, text, *rest in w:
        if rest and rest[0] is not None:
            gpi.add(rest[0])               # unique sends (a copy over WiFi + ELRS counts once)
        trk[comp].add(seq)
        allt.append(t)
        if typ == "HEARTBEAT" and comp == 1:
            hb.append(t)
        if text and text.startswith("SEABIRD_TASK"):
            task.append(t)
    px4 = trk.get(1, SeqTracker())
    sb = SeqTracker()
    for c in SEABIRD_COMPS:
        if c in trk:
            sb.recv += trk[c].recv; sb.lost += trk[c].lost; sb.ooo += trk[c].ooo
    dur = t1 - t0
    out = {
        "duration_s": r(dur, 1),
        "uav_msgs": len(w),
        "uav_msgs_per_s": r(len(w) / dur, 2) if dur > 0 else None,
        "px4_seq_loss_pct": px4.loss_pct(),
        "seabird_msgs": sb.recv,
        "seabird_seq_loss_pct": sb.loss_pct(),
        "out_of_order": sum(t.ooo for t in trk.values()),
        "any_msg_gap_max_s": r(max(gaps(allt)), 2) if len(allt) > 1 else None,
    }
    out.update(gap_stats(hb, "px4_hb"))
    out.update(gap_stats(task, "seabird_task"))
    # update frequency: position updates received, intervals on the drone's own send clock
    sent = sorted(gpi)
    iv = [b - a for a, b in zip(sent, sent[1:])]
    out["pos_updates"] = len(sent)
    out["pos_update_hz"] = r(len(sent) / dur, 3) if dur > 0 else None
    out["pos_interval_median_s"] = r(statistics.median(iv), 3) if iv else None
    out["pos_interval_p95_s"] = r(pct(sorted(iv), 95), 3) if iv else None
    out["pos_interval_max_s"] = r(max(iv), 3) if iv else None
    # airborne or armed on the ground: hover throttle (~27 %) while the altitude reads >= 1 m.
    # Altitude alone is not enough: the estimate drifts several metres on the ground (throttle ~4 %).
    alts = [(x[0], x[7]) for x in w if len(x) > 8 and x[7] is not None]
    thrs = [(x[0], x[8]) for x in w if len(x) > 8 and x[8] is not None]
    up = sorted(t for t, a in alts if a >= AIRBORNE_ALT_M)

    def near_up(t):            # an "up" altitude sample within 0.6 s of this throttle sample
        i = bisect.bisect_left(up, t)
        return any(0 <= j < len(up) and abs(up[j] - t) < 0.6 for j in (i - 1, i))
    aloft = sorted(v for t, v in thrs if near_up(t))
    out["alt_max_m"] = r(max(a for _, a in alts), 1) if alts else None
    out["thr_median_aloft_pct"] = statistics.median(aloft) if aloft else None
    out["airborne"] = bool(aloft) and statistics.median(aloft) >= AIRBORNE_THR_PCT
    return out


def first_acks(msgs):
    rs, rst = defaultdict(list), defaultdict(list)
    for t, comp, seq, typ, armed, text, *_ in msgs:
        if not text:
            continue
        mm = re.match(r"SEABIRD_RUNSTART_ACK (\d+)", text)
        if mm:
            rs[int(mm.group(1))].append(t)
        mm = re.match(r"SEABIRD_RESTART_ACK (\d{6})", text)
        if mm:
            rst[mm.group(1)].append(t)
    return rs, rst


# ── competition log package (router_wsl*.csv, ocs_*.log, ground.log, qgc_tlogs) ─

AIRBORNE_REL_ALT_M = 1.0    # same definition as the package README
AIRBORNE_MERGE_S = 30.0     # airborne samples closer than this belong to one window (GPI is ~1 Hz or less over ELRS)
AIRBORNE_PAD_S = 1.0        # widen each window by this on both sides (one GPI period)
DECODE_TYPES = {"GLOBAL_POSITION_INT", "HEARTBEAT", "STATUSTEXT"}


def utc(t):
    return dt.datetime.fromtimestamp(t, tz=dt.timezone.utc).strftime("%Y-%m-%d %H:%M:%SZ")


def read_router_csv(path):
    """Rows of the router per-message CSV, with GPI/HEARTBEAT/STATUSTEXT decoded."""
    from pymavlink.dialects.v20 import common as mavlink2
    parser = mavlink2.MAVLink(None)
    parser.robust_parsing = True
    rows = []
    with open(path, newline="", encoding="utf-8", errors="replace") as f:
        for d in csv.DictReader(f):
            try:
                t = float(d["epoch_time"])
            except (TypeError, ValueError):
                continue
            row = {"t": t, "status": d.get("status", ""), "type": d.get("msg_type", ""),
                   "bytes": int(d.get("bytes") or 0), "sys": d.get("src_system", ""),
                   "comp": d.get("src_component", ""), "seq": d.get("mav_seq", "")}
            if row["status"] == "SENT" and row["type"] in DECODE_TYPES and d.get("hex_payload"):
                try:
                    msgs = parser.parse_buffer(bytes.fromhex(d["hex_payload"])) or []
                except Exception:
                    msgs = []
                for m in msgs:
                    if m.get_type() == "GLOBAL_POSITION_INT":
                        row["rel_alt_m"] = m.relative_alt / 1000.0
                    elif m.get_type() == "HEARTBEAT" and m.get_srcComponent() == 1:
                        row["armed"] = bool(m.base_mode & 128)
                    elif m.get_type() == "STATUSTEXT":
                        row["text"] = m.text
            rows.append(row)
    rows.sort(key=lambda x: x["t"])
    return rows


def airborne_windows(rows):
    ts = [x["t"] for x in rows if x.get("rel_alt_m") is not None and x["rel_alt_m"] > AIRBORNE_REL_ALT_M]
    wins = []
    for t in ts:
        if wins and t - wins[-1][1] <= AIRBORNE_MERGE_S:
            wins[-1][1] = t
            wins[-1][2] += 1
        else:
            wins.append([t, t, 1])
    return [(a - AIRBORNE_PAD_S, b + AIRBORNE_PAD_S, n) for a, b, n in wins]


def csv_window_stats(rows, t0, t1):
    w = [x for x in rows if t0 <= x["t"] <= t1]
    good = [x for x in w if x["status"] == "SENT"]
    bad = [x for x in w if x["status"] != "SENT"]
    trk = defaultdict(SeqTracker)
    for x in good:
        if x["sys"] == "1" and x["seq"] not in ("", None):
            try:
                trk[int(x["comp"])].add(int(x["seq"]))
            except ValueError:
                pass
    sb = SeqTracker()
    for c in SEABIRD_COMPS:
        if c in trk:
            sb.recv += trk[c].recv; sb.lost += trk[c].lost; sb.ooo += trk[c].ooo
    dur = max(t1 - t0, 1e-9)
    gt = [x["t"] for x in good]
    out = {
        "duration_s": r(t1 - t0, 1),
        "msgs": len(good),
        "msgs_per_s": r(len(good) / dur, 2),
        "bytes_per_s": r(sum(x["bytes"] for x in good) / dur, 1),
        "bad_frames": len(bad),
        "bad_crc": sum(1 for x in bad if x["type"] == "crc"),
        "bad_prefix": sum(1 for x in bad if x["type"] == "bad_prefix"),
        "bad_per_100_good": r(100.0 * len(bad) / len(good), 2) if good else None,
        "px4_seq_loss_pct": trk[1].loss_pct() if 1 in trk else None,
        "seabird_msgs": sb.recv,
        "seabird_seq_loss_pct": sb.loss_pct(),
        "out_of_order": sum(t.ooo for t in trk.values()),
        "silence_max_s": r(max(gaps(gt)), 3) if len(gt) > 1 else None,
        "silence_p95_s": r(pct(sorted(gaps(gt)), 95), 3) if len(gt) > 1 else None,
    }
    for typ, key in (("HEARTBEAT", "hb"), ("GLOBAL_POSITION_INT", "gpi"), ("VFR_HUD", "vfr")):
        ts = [x["t"] for x in good if x["type"] == typ and x["comp"] == "1"]
        st = gap_stats(ts, key)
        out[f"{key}_rate_hz"] = st.get(f"{key}_rate_hz")
        out[f"{key}_gap_max_s"] = st.get(f"{key}_gap_max_s")
    return out


RE_OCS_VEH_HB = re.compile(r"\[SEAOWLS OCS\] (UAV\d|USV\d) heartbeat seq=\d+ speed=(\S+) heading=(\S+) altitude=(\S+)")
RE_OCS_STALE = re.compile(r"STALE telemetry (UAV\d|USV\d)")
RE_OCS_RX_RUNSTART = re.compile(r"RxCommand seq=(\d+) body=run_start")
RE_OCS_FWD = re.compile(r"run_start seq=(\d+) forwarded as JSON -> \[(.*)\]")
RE_OCS_TEENSY = re.compile(r"(USV\d) TeensyStatus auto=(True|False) kill=(True|False)")


def parse_package_ocs(lines):
    hb, stale = defaultdict(list), defaultdict(int)
    nan = defaultdict(int)
    rx, fwd, runstarts = {}, {}, []
    teensy = defaultdict(int)
    for ln in lines:
        m = RE_OCS.match(ln)
        if not m:
            continue
        t, body = float(m.group(2)), m.group(3)
        mm = RE_OCS_VEH_HB.search(body)
        if mm:
            hb[mm.group(1)].append(t)
            if "nan" in mm.groups()[1:]:
                nan[mm.group(1)] += 1
            continue
        mm = RE_OCS_STALE.search(body)
        if mm:
            stale[mm.group(1)] += 1
        mm = RE_OCS_RX_RUNSTART.search(body)
        if mm:
            rx[mm.group(1)] = t
        mm = RE_OCS_FWD.search(body)
        if mm:
            fwd[mm.group(1)] = (t, mm.group(2).replace("'", "").replace(" ", ""))
        mm = O["rs"].search(body)
        if mm:
            runstarts.append((int(mm.group(1)), t))
        mm = RE_OCS_TEENSY.search(body)
        if mm:
            teensy[(mm.group(1), "auto" if mm.group(2) == "True" else "manual",
                    "kill" if mm.group(3) == "True" else "")] += 1
    return hb, stale, nan, rx, fwd, runstarts, teensy


PKG_DATA = []    # raw arrays kept for the charts, one dict per --package


def analyze_package(pkg, out_dir, write_csv, extra_ocs=()):
    pkg = Path(pkg)
    keep = {"name": pkg.name, "runs": {}, "ocs": {}}
    PKG_DATA.append(keep)
    md = [f"\n### Phase 4b competition runs alongside the USV (log package `{pkg.name}`)\n",
          "Source: per-message router CSVs (UTC epoch arrival times), OCS log, ground.log, QGC tlogs. "
          f"Airborne = GLOBAL_POSITION_INT relative altitude > {AIRBORNE_REL_ALT_M} m.\n"]
    link_rows, ocs_rows, rtt_rows = [], [], []
    acks = defaultdict(list)          # run_id -> arrival times of SEABIRD_RUNSTART_ACK
    airborne_all = []

    for csvp in sorted(pkg.rglob("router_wsl*.csv")):
        label = str(csvp.parent.relative_to(pkg)).replace("\\", "/")
        print(f"[package] {label}/{csvp.name} ...", flush=True)
        rows = read_router_csv(csvp)
        if not rows:
            continue
        for x in rows:
            mm = re.match(r"SEABIRD_RUNSTART_ACK (\d+)", x.get("text") or "")
            if mm:
                acks[int(mm.group(1))].append(x["t"])
        t0, t1 = rows[0]["t"], rows[-1]["t"]
        wins3 = airborne_windows(rows)
        wins = [(a, b) for a, b, n in wins3]
        airborne_all += [(label, a, b) for a, b in wins]
        keep["runs"][label] = {"rows": rows, "wins": wins3}
        segs = [("whole log", t0, t1)]
        if wins:
            segs.append(("on ground (outside airborne)", None, None))
        segs += [(f"airborne {i} ({n} alt samples)", a, b) for i, (a, b, n) in enumerate(wins3, 1)]
        for name, a, b in segs:
            if a is None:     # everything outside the airborne windows
                ground = [x for x in rows if not any(wa <= x["t"] <= wb for wa, wb in wins)]
                st = csv_window_stats(ground, t0, t1)
                st["duration_s"] = r((t1 - t0) - sum(wb - wa for wa, wb in wins), 1)
                st["msgs_per_s"] = r(st["msgs"] / st["duration_s"], 2) if st["duration_s"] else None
                st["silence_max_s"] = st["silence_p95_s"] = None   # gaps would span the flights
                a, b = t0, t1
            else:
                st = csv_window_stats(rows, a, b)
            link_rows.append({"run": label, "segment": name, "from_utc": utc(a), "to_utc": utc(b), **st})
        g = parse_ground(read_lines(csvp.parent / "ground.log"))
        for row in link_rows:
            if row["run"] == label and row["segment"] == "whole log":
                row.update({k: v for k, v in g.items() if k.startswith(("g_runstart", "g_link", "g_beacons", "g_fence"))})

    # tlogs: extra ACK arrival times (QGC's own capture)
    for tp in sorted((pkg / "qgc_tlogs").glob("*.tlog")) if (pkg / "qgc_tlogs").exists() else []:
        print(f"[package] qgc_tlogs/{tp.name} ...", flush=True)
        ra, _ = first_acks(scan_tlog(tp))
        for k, v in ra.items():
            acks[k].extend(v)

    # OCS logs (UAV + USV under one OCS): the package's own ocs_*.log files are keyed by folder;
    # --ocs-log files are attached to the router run they overlap in time. Several logs for one run
    # are read in time order as one log.
    ocs_src = defaultdict(list)
    for op in sorted(pkg.rglob("ocs_*.log")):
        ocs_src[str(op.parent.relative_to(pkg)).replace("\\", "/")].append(Path(op))
    for op in extra_ocs:
        op = Path(op)
        ts = [float(m.group(2)) for m in (RE_OCS.match(l) for l in read_lines(op)) if m]
        hit = [lab for lab, run in keep["runs"].items()
               if ts and run["rows"] and min(ts) <= run["rows"][-1]["t"] and run["rows"][0]["t"] <= max(ts)]
        if hit:
            print(f"[package] --ocs-log {op} -> {hit[0]}", flush=True)
            ocs_src[hit[0]].append(op)
            md.append(f"\nExtra OCS log `{op.parent.name}/{op.name}` ({utc(min(ts))} to {utc(max(ts))[11:]}) "
                      f"attached to run `{hit[0]}` by time overlap.\n")
    for label in sorted(ocs_src):
        files = sorted(ocs_src[label], key=lambda q: next((float(m.group(2)) for m in (RE_OCS.match(l) for l in read_lines(q)) if m), 0))
        lines = [l for q in files for l in read_lines(q)]
        hb, stale, nan, rx, fwd, runstarts, teensy = parse_package_ocs(lines)
        keep["ocs"][label] = {"hb": hb, "runstarts": runstarts}
        for veh in sorted(hb):
            st = gap_stats(hb[veh], "hb")
            row = {"run": label, "vehicle": veh, "scope": "whole log", **st,
                   "stale_suppressed": stale.get(veh, 0), "nan_heartbeats": nan.get(veh, 0)}
            ocs_rows.append(row)
            for i, (rl, a, b) in enumerate([w for w in airborne_all if w[0] == label], 1):
                ins = [t for t in hb[veh] if a <= t <= b]
                st2 = gap_stats(ins, "hb")
                if len(ins) < 2:     # include the edges so a short window still shows its gap
                    st2["hb_count"] = len(ins)
                ocs_rows.append({"run": label, "vehicle": veh, "scope": f"UAV airborne {i}", **st2})
        for seq, t in rx.items():
            if seq in fwd:
                rtt_rows.append({"run": label, "kind": "RoboCommand run_start -> forwarded to vehicles",
                                 "id": seq, "sent_utc": utc(t), "targets": fwd[seq][1],
                                 "latency_s": r(fwd[seq][0] - t, 4)})
        for run_id, t in runstarts:
            cand = [x for x in acks.get(run_id, []) if 0 <= x - t <= RTT_MAX_S]
            rtt_rows.append({"run": label, "kind": "RunStart OCS -> UAV -> ACK at ground", "id": run_id,
                             "sent_utc": utc(t), "targets": "UAV1", "latency_s": r(min(cand) - t, 3) if cand else None})
        if teensy:
            md.append(f"\nUSV status in `{label}` OCS log (TeensyStatus samples): " +
                      ", ".join(f"{k[0]} {k[1]}{' +kill' if k[2] else ''}={v}" for k, v in sorted(teensy.items())) + "\n")

    keep.update({"link_rows": link_rows, "ocs_rows": ocs_rows, "rtt_rows": rtt_rows, "acks": acks})
    write_csv("package_link.csv", link_rows)
    write_csv("package_ocs.csv", ocs_rows)
    write_csv("package_roundtrip.csv", rtt_rows)

    md.append("\n#### UAV -> ground link (per-message router CSV)\n\n" + md_table(
        ["run", "segment", "from (UTC)", "dur s", "msgs/s", "bad /100 good", "PX4 seq loss %", "Seabird loss %",
         "HB Hz", "HB gap max s", "longest silence s"],
        [(x["run"], x["segment"], x["from_utc"][11:], x["duration_s"], x["msgs_per_s"], x["bad_per_100_good"],
          x["px4_seq_loss_pct"], x["seabird_seq_loss_pct"], x["hb_rate_hz"], x["hb_gap_max_s"], x["silence_max_s"])
         for x in link_rows]))
    cmd = [x for x in link_rows if x["segment"] == "whole log" and "g_runstart_relayed" in x]
    if cmd:
        md.append("\nCommand path from ground.log (counts only, no timestamps):\n\n" + md_table(
            ["run", "RunStart relayed", "acked", "never acked", "max sends w/o ack", "link gaps recovered", "longest gap s", "beacons"],
            [(x["run"], x["g_runstart_relayed"], x["g_runstart_acked"], x["g_runstart_never_acked"],
              x["g_runstart_max_sends_without_ack"], x["g_link_gaps_recovered"], x["g_link_gap_max_s"],
              x["g_beacons_unique"]) for x in cmd]))
    if ocs_rows:
        md.append("\n#### OCS to RoboCommand, UAV and USV together\n\n" + md_table(
            ["run", "vehicle", "scope", "heartbeats", "Hz", "gap p95 s", "gap max s", "gaps > 2 s", "stale suppressed"],
            [(x["run"], x["vehicle"], x["scope"], x.get("hb_count"), x.get("hb_rate_hz"), x.get("hb_gap_p95_s"),
              x.get("hb_gap_max_s"), x.get("hb_gaps_over_2s"), x.get("stale_suppressed", "")) for x in ocs_rows]))
    if rtt_rows:
        md.append("\nCommand latency:\n\n" + md_table(
            ["run", "path", "id", "sent (UTC)", "targets", "latency s"],
            [(x["run"], x["kind"], x["id"], x["sent_utc"], x["targets"], x["latency_s"]) for x in rtt_rows]))
    md.append("""
Package caveats: no beacon messages were sent in these flights (ground counted 0); the SafePassage reports in the
OCS log came from the USV. No onboard .ulg, so latency is measured at the ground (round trip / forwarding only).
The 11-13 runs include the crash flight. Router CSV and OCS ran on the same laptop clock.
""")
    return md


# ── charts (style copied from tests/elrs_testing/evaluate_beacon_tests.py) ───

SURFACE, INK, INK2, MUTED, GRID, AXIS = "#fcfcfb", "#0b0b0b", "#52514e", "#898781", "#e1e0d9", "#c3c2b7"
SERIES = ["#2a78d6", "#eb6834", "#1baf7a", "#eda100", "#e87ba4", "#008300", "#6250d6", "#e34948"]
STATUS = {"good": "#0ca30c", "warning": "#fab219", "serious": "#ec835a", "critical": "#d03b3b"}


def _plt():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    installed = {f.name for f in font_manager.fontManager.ttflist}
    family = next((f for f in ("Segoe UI", "Helvetica", "Arial") if f in installed), "DejaVu Sans")
    plt.rcParams.update({
        "font.family": [family, "DejaVu Sans"],
        "figure.facecolor": SURFACE, "axes.facecolor": SURFACE, "savefig.facecolor": SURFACE,
        "axes.edgecolor": AXIS, "axes.labelcolor": INK2, "xtick.color": MUTED, "ytick.color": MUTED,
        "xtick.labelcolor": INK2, "ytick.labelcolor": INK2, "text.color": INK,
        "axes.titlesize": 11, "axes.labelsize": 9, "xtick.labelsize": 8.5, "ytick.labelsize": 8.5,
        "legend.fontsize": 8.5, "legend.frameon": False, "savefig.dpi": 150,
    })
    return plt


def _style(ax, title=None, ylabel=None, xlabel=None, grid="y"):
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    if grid:
        ax.grid(axis=grid, color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    if title:
        ax.set_title(title, loc="left", color=INK, fontweight="semibold", pad=8)
    if ylabel:
        ax.set_ylabel(ylabel)
    if xlabel:
        ax.set_xlabel(xlabel)


def _num(v):
    try:
        return float(v) if v is not None and v != "" else float("nan")
    except (TypeError, ValueError):
        return float("nan")


def _labels(ax, x, vals, fmt, pad_frac=0.02, color=INK2):
    import math
    top = max([v for v in vals if not math.isnan(v)] or [1])
    dense = len(vals) > 15
    fs, rot = (6.5, 90) if dense else (8, 0)
    for xi, v in zip(x, vals):
        if math.isnan(v):
            ax.text(xi, top * 0.03, "n/a", ha="center", va="bottom", fontsize=fs, color=MUTED, rotation=rot)
        else:
            ax.text(xi, v + top * pad_frac, fmt.format(v), ha="center", va="bottom", fontsize=fs, color=color,
                    rotation=rot)


def _ref(ax, x, y, label):
    ax.plot(x, [y] * len(x), linestyle="none", marker="_", markersize=30, markeredgewidth=2, color=INK, label=label)


def _save_panels(fig, items, out_dir):
    """Crop each panel of a grid figure into <out_dir>/report_figures/<name> at 300 dpi.
    Call AFTER the grid image is saved: panels given extra legend handles (keys that the grid shows
    once for the whole figure) get them added in place, with headroom so the legend clears the data.
    items: [(ax, file name, extra legend handles or None), ...]"""
    folder = out_dir / "report_figures"
    folder.mkdir(exist_ok=True)
    for ax, _, extra in items:
        if extra:
            h, _l = ax.get_legend_handles_labels()
            if ax.get_yscale() == "linear":
                lo, hi = ax.get_ylim()
                ax.set_ylim(lo, hi * 1.3)
            ax.legend(handles=h + list(extra), loc="upper left", fontsize=7.5)
    fig.canvas.draw()
    renderer = fig.canvas.get_renderer()
    for ax, name, _ in items:
        bb = ax.get_tightbbox(renderer).transformed(fig.dpi_scale_trans.inverted()).padded(0.06)
        fig.savefig(folder / name, bbox_inches=bb, dpi=300)


def _day(t):
    return dt.datetime.fromtimestamp(t, tz=dt.timezone.utc).strftime("%m-%d")


def chart_competition(out_dir, keep):
    import math
    import numpy as np
    from matplotlib.patches import Patch
    plt = _plt()
    days = sorted({_day(w[0]) for run in keep["runs"].values() for w in run["wins"]})
    day_color = {d: SERIES[i % len(SERIES)] for i, d in enumerate(days)}

    # segments: every airborne window >= 5 s, plus "on ground" for runs that flew
    seg, nth = [], defaultdict(int)
    for x in keep["link_rows"]:
        if x["segment"].startswith("airborne") and (x["duration_s"] or 0) >= 5:
            nth[x["from_utc"][5:10]] += 1
            seg.append((x, f"{x['from_utc'][5:10]}\nflight {nth[x['from_utc'][5:10]]}\n{x['from_utc'][11:16]}Z", True))
    flown = {x["run"] for x, _, _ in seg}
    for x in keep["link_rows"]:
        if x["segment"].startswith("on ground") and x["run"] in flown:
            seg.append((x, f"{x['from_utc'][5:10]}\nground\n{x['from_utc'][11:16]}Z log", False))
    if not seg:
        return []
    xs = np.arange(len(seg))
    cols = [day_color.get(s[0]["from_utc"][5:10], SERIES[2]) for s in seg]
    alph = [1.0 if s[2] else 0.45 for s in seg]
    names = [s[1] for s in seg]
    V = lambda k: [_num(s[0].get(k)) for s in seg]

    fig, axes = plt.subplots(2, 3, figsize=(16, 9.5))

    def bars(ax, vals, title, ylabel, fmt, ref=None, ref_label=None, flights_only=False):
        idx = [i for i in range(len(seg)) if seg[i][2] or not flights_only]
        px = np.arange(len(idx))
        v2 = [vals[i] for i in idx]
        for xi, i, v in zip(px, idx, v2):
            ax.bar(xi, 0 if math.isnan(v) else v, 0.6, color=cols[i], alpha=alph[i])
        _labels(ax, px, v2, fmt)
        if ref is not None:
            _ref(ax, px, ref, ref_label)
            ax.legend(loc="upper right")
        ax.set_xticks(px, [names[i] for i in idx])
        _style(ax, title, ylabel)

    bars(axes[0, 0], V("msgs_per_s"), "Messages received from the UAV", "messages per second", "{:.1f}")
    bars(axes[0, 1], V("bad_per_100_good"), "Corrupted frames", "per 100 good frames", "{:.1f}")

    ax = axes[0, 2]
    w = 0.38
    sb, px = V("seabird_seq_loss_pct"), V("px4_seq_loss_pct")
    ax.bar(xs - w / 2, [0 if math.isnan(v) else v for v in sb], w, color=SERIES[0], label="Seabird status msgs lost (radio)")
    ax.bar(xs + w / 2, [0 if math.isnan(v) else v for v in px], w, color=SERIES[1],
           label="PX4 telemetry gaps (incl. onboard rate limit)")
    _labels(ax, xs - w / 2, sb, "{:.0f}%")
    ax.set_xticks(xs, names)
    ax.set_ylim(0, 115)
    ax.legend(loc="upper left")
    _style(ax, "Message loss (sequence gaps)", "% of messages")

    bars(axes[1, 0], V("hb_gap_max_s"), "Worst outage in flight (longest UAV heartbeat gap)", "seconds", "{:.1f}s",
         ref=1.0, ref_label="Heartbeat period (1 s)", flights_only=True)

    ax = axes[1, 1]
    orows = keep["ocs_rows"]
    vehs = sorted({x["vehicle"] for x in orows})
    groups = []                              # (run, scope, label): whole log + flights >= 5 s, per run
    for run in dict.fromkeys(x["run"] for x in orows):
        wins = keep["runs"].get(run, {}).get("wins", [])
        day = next((x["from_utc"][5:10] for x in keep["link_rows"] if x["run"] == run), run)
        groups.append((run, "whole log", f"{day}\nwhole log"))
        k = 0
        for i, (a, b, n) in enumerate(wins, 1):
            if b - a >= 5:
                k += 1
                groups.append((run, f"UAV airborne {i}", f"{day}\nflight {k}\n{utc(a)[11:16]}Z"))
    if groups:
        sx = np.arange(len(groups))
        w = 0.8 / max(1, len(vehs))
        for i, v in enumerate(vehs):
            row = lambda g: next((x for x in orows if x["vehicle"] == v and x["run"] == g[0] and x["scope"] == g[1]), {})
            vals = [_num(row(g).get("hb_rate_hz")) for g in groups]
            gmax = [_num(row(g).get("hb_gap_max_s")) for g in groups]
            pos = sx - 0.4 + w * (i + 0.5)
            ax.bar(pos, [0 if math.isnan(q) else q for q in vals], w * 0.9, color=SERIES[i], label=v)
            for p, q, g in zip(pos, vals, gmax):
                if not math.isnan(g):
                    ax.text(p, max(2.0, 0 if math.isnan(q) else q) + 0.06, f"{g:.1f}s", ha="center", va="bottom", fontsize=7.5,
                            color=INK2, rotation=90)
        _ref(ax, sx, 2.0, "Target 2 Hz")
        ax.set_xticks(sx, [g[2] for g in groups])
        ax.set_ylim(0, 3.0)
        ax.legend(loc="upper right", ncol=3)
    _style(ax, "OCS heartbeats to RoboCommand", "heartbeats per second (Hz)")
    if groups:
        ax.set_xlabel("number above bar = longest heartbeat gap", fontsize=8, color=MUTED)

    ax = axes[1, 2]
    rr = [x for x in keep["rtt_rows"] if x.get("latency_s") is not None]
    if rr:
        ys = np.arange(len(rr))
        vals = [x["latency_s"] for x in rr]
        ax.barh(ys, vals, 0.5, color=[SERIES[2] if "forwarded" in x["kind"] else SERIES[0] for x in rr])
        for y, v in zip(ys, vals):
            ax.text(v + max(vals) * 0.02, y, f"{v * 1000:.0f} ms" if v < 1 else f"{v:.2f} s", va="center", fontsize=9, color=INK2)
        ax.set_yticks(ys, [(f"{x['sent_utc'][5:10]} run_start\n-> USV + UAV (OCS)" if "forwarded" in x["kind"]
                            else f"{x['sent_utc'][5:10]} RunStart {x['id']}\n-> UAV -> ACK at ground") for x in rr])
        ax.set_xlim(0, max(vals) * 1.3)
        ax.invert_yaxis()
    _style(ax, "Command latency (competition runs)", xlabel="seconds", grid="x")

    handles = [Patch(color=c, label=f"{d} (UTC)") for d, c in day_color.items()]
    handles.append(Patch(color=MUTED, alpha=0.45, label="faded = drone on the ground"))
    fig.legend(handles=handles, loc="upper right", ncol=len(handles), bbox_to_anchor=(0.99, 0.985))
    fig.suptitle("UAV -> ground -> RoboCommand/USV: competition runs", x=0.01, y=0.985, ha="left",
                 fontsize=15, fontweight="semibold", color=INK)
    fig.text(0.01, 0.005,
             "Flight = GLOBAL_POSITION_INT relative altitude > 1 m (windows padded 1 s). "
             "Seabird status = drone mission/gate messages (comp 191/192), not rate-limited: best radio-loss measure.\n"
             "No beacon messages were sent in these flights. 11-13 includes the crash flight. "
             "Source: router per-message CSV, OCS log, QGC tlogs from the log package.",
             fontsize=8, color=INK2, va="bottom", ha="left")
    fig.tight_layout(rect=(0, 0.04, 1, 0.95))
    fig.savefig(out_dir / "competition_overview.png")
    _save_panels(fig, [(axes[0, 0], "p4b_comp_1_messages_per_s.png", handles),
                       (axes[0, 1], "p4b_comp_2_corrupted_frames.png", handles),
                       (axes[0, 2], "p4b_comp_3_message_loss.png", None),
                       (axes[1, 0], "p4b_comp_4_worst_outage.png", handles),
                       (axes[1, 1], "p4b_comp_5_ocs_heartbeats.png", None),
                       (axes[1, 2], "p4b_comp_6_command_latency.png", None)], out_dir)
    plt.close(fig)
    return ["competition_overview.png"]


def chart_timeline(out_dir, keep):
    import numpy as np
    import matplotlib.dates as mdates
    plt = _plt()
    runs = [(k, v) for k, v in keep["runs"].items() if any(b - a >= 5 for a, b, n in v["wins"])]
    if not runs:
        return []
    fig, axes = plt.subplots(len(runs), 2, figsize=(16, 3.6 * len(runs)), squeeze=False,
                             gridspec_kw={"width_ratios": [1.6, 1]})
    tz = dt.timezone.utc
    D = lambda t: dt.datetime.fromtimestamp(t, tz=tz)
    for row, (label, run) in enumerate(runs):
        rows = run["rows"]
        good = np.array([x["t"] for x in rows if x["status"] == "SENT"])
        bad = np.array([x["t"] for x in rows if x["status"] != "SENT"])
        acks = [x["t"] for x in rows if (x.get("text") or "").startswith("SEABIRD_RUNSTART_ACK")]
        sent = [t for (_, t) in keep["ocs"].get(label, {}).get("runstarts", [])]
        fl = [(a, b) for a, b, n in run["wins"] if b - a >= 5]
        zoom = (min(a for a, b in fl) - 60, max(b for a, b in fl) + 60)
        for col, (t0, t1, bin_s) in enumerate([(rows[0]["t"], rows[-1]["t"], 10.0), (zoom[0], zoom[1], 1.0)]):
            ax = axes[row, col]
            edges = np.arange(t0, t1 + bin_s, bin_s)
            if len(edges) < 2:
                continue
            g, _ = np.histogram(good, edges)
            b, _ = np.histogram(bad, edges)
            mids = [D(t) for t in (edges[:-1] + bin_s / 2)]
            ax.plot(mids, g / bin_s, color=SERIES[0], linewidth=1.1, label="Good messages / s")
            ax.plot(mids, b / bin_s, color=STATUS["critical"], linewidth=1.1, label="Corrupted frames / s")
            for a, bb, n in run["wins"]:
                if bb >= t0 and a <= t1:
                    ax.axvspan(D(max(a, t0)), D(min(bb, t1)), color=STATUS["good"], alpha=0.15, linewidth=0)
            for t in sent:
                if t0 <= t <= t1:
                    ax.axvline(D(t), color=INK, linestyle="--", linewidth=1)
            ymax = max(1.0, (g / bin_s).max() if len(g) else 1)
            ack_in = [D(t) for t in acks if t0 <= t <= t1]
            if ack_in:
                ax.plot(ack_in, [ymax * 1.05] * len(ack_in), linestyle="none", marker="v", markersize=7,
                        color=SERIES[2], label="RunStart ACK from UAV")
            ax.set_xlim(D(t0), D(t1))
            ax.set_ylim(0, ymax * 1.15)
            ax.xaxis.set_major_formatter(mdates.DateFormatter("%H:%M" if col == 0 else "%H:%M:%S", tz=tz))
            title = (f"{label.split('/')[-1]}  —  whole log ({bin_s:.0f} s bins)" if col == 0
                     else f"zoom on flight ({bin_s:.0f} s bins)")
            _style(ax, title, "per second" if col == 0 else None, "UTC" if row == len(runs) - 1 else None)
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    fig.legend(handles=[Line2D([], [], color=SERIES[0], label="Good messages / s"),
                        Line2D([], [], color=STATUS["critical"], label="Corrupted frames / s"),
                        Patch(color=STATUS["good"], alpha=0.15, label="UAV airborne"),
                        Line2D([], [], color=INK, linestyle="--", label="RunStart from RoboCommand (OCS)"),
                        Line2D([], [], marker="v", linestyle="none", color=SERIES[2], label="RunStart ACK from UAV")],
               loc="upper right", ncol=5, bbox_to_anchor=(0.99, 0.995))
    fig.suptitle("UAV -> ground link over time", x=0.01, y=0.995, ha="left", fontsize=15,
                 fontweight="semibold", color=INK)
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    fig.savefig(out_dir / "competition_timeline.png")
    plt.close(fig)
    return ["competition_timeline.png"]


def chart_intervals(out_dir, keep, sessions, flights):
    import numpy as np
    plt = _plt()
    panels = []    # (title, intervals, nominal period)
    for label, run in keep["runs"].items():
        fl = [(a, b) for a, b, n in run["wins"] if b - a >= 5]
        if not fl:
            continue
        hb = [x["t"] for x in run["rows"] if x["status"] == "SENT" and x["type"] == "HEARTBEAT" and x["comp"] == "1"
              and any(a <= x["t"] <= b for a, b in fl)]
        iv = []                       # per flight, so the gap between two flights is not counted
        for a, b in fl:
            iv += gaps([t for t in hb if a <= t <= b])
        panels.append((f"UAV heartbeat at ground, in flight ({_day(fl[0][0])})", iv, 1.0))
    for label, o in keep["ocs"].items():
        fl = [(a, b) for r in keep["runs"].values() for a, b, n in r["wins"] if b - a >= 5]
        for veh, ts in sorted(o["hb"].items()):
            iv = [g for g in gaps(ts) if g <= RUN_SPLIT_S]
            panels.append((f"OCS {veh} heartbeat to RoboCommand, whole run ({_day(ts[0])})", iv, 0.5))
    lap, n_used = [], 0
    for f in flights:
        s = next((s for s in sessions if s["session"] == f.get("session")), None)
        if s:
            g = gaps([t for t in s.get("_hb_t", []) if f["_t0"] <= t <= f["_t1"]])
            n_used += 1 if g else 0
            lap += g
    if lap:
        panels.append((f"OCS UAV1 heartbeat during laptop-log flights (Nov 9-13, {n_used} flights with OCS running)",
                       lap, 0.5))
    panels = [p for p in panels if len(p[1]) >= 2]
    if not panels:
        return []
    cols = 2
    rows_n = (len(panels) + 1 + cols - 1) // cols      # +1 slot for the explanation note
    fig, axes = plt.subplots(rows_n, cols, figsize=(15, 2.9 * rows_n), squeeze=False)
    for ax in axes.flat:
        ax.set_visible(False)
    for ax, (title, iv, nominal) in zip(axes.flat, panels):
        ax.set_visible(True)
        iv = np.array(iv)
        xmax = max(3 * nominal, min(float(np.percentile(iv, 99.5)) * 1.2, 10.0))
        over = int((iv > xmax).sum())
        ax.hist(np.clip(iv, 0, xmax), bins=np.linspace(0, xmax, 60), color=SERIES[0], rwidth=0.85)
        ax.axvline(nominal, color=INK, linewidth=2)
        ax.text(nominal, ax.get_ylim()[1] * 0.92, f" expected period {nominal:g}s", fontsize=8, color=INK)
        hz = len(iv) / iv.sum() if iv.sum() > 0 else float("nan")
        _style(ax, f"{title}\n{hz:.2f} Hz achieved, max gap {iv.max():.2f}s"
                   + (f", {over} gap(s) > {xmax:.1f}s shown at the edge" if over else ""), "count")
    axes.flat[len(panels) - 1].set_xlabel("seconds between consecutive messages")
    note = axes.flat[len(panels)] if len(panels) < rows_n * cols else None
    if note is not None:
        note.set_visible(True)
        note.axis("off")
        note.text(0.5, 0.5, "Bars: time between consecutive messages at the ground.\n"
                            "Mass to the right of the expected-period line = missed / late updates.",
                  ha="center", va="center", fontsize=10, color=INK2, transform=note.transAxes)
    fig.suptitle("Update intervals", x=0.01, y=0.995, ha="left", fontsize=15, fontweight="semibold", color=INK)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    fig.savefig(out_dir / "update_intervals.png")
    plt.close(fig)
    return ["update_intervals.png"]


def chart_flights_phase(out_dir, flights, sessions, rtt, phase):
    """One bar per flight of the given phase ('2' = no OCS, '4a' = local OCS, '4b' = USV team OCS)."""
    import math
    import numpy as np
    from matplotlib.patches import Patch
    plt = _plt()
    fl = sorted((f for f in flights if f.get("phase") == phase), key=lambda f: f["_t0"])
    if not fl:
        return []
    sess = {s["session"]: s for s in sessions}

    def link(f):
        if f.get("competition_run"):
            return "competition (OCS on team machine)"
        s = sess.get(f.get("session"))
        if not s:
            return "no ground session (QGC only)"
        return "WiFi + ELRS" if (s.get("router_wifi_frames") or 0) > 0 else "ELRS only"

    kc = {"ELRS only": SERIES[0], "WiFi + ELRS": SERIES[1], "competition (OCS on team machine)": SERIES[2],
          "no ground session (QGC only)": AXIS}
    kinds = [k for k in kc if any(link(f) == k for f in fl)]
    cols = [kc[link(f)] for f in fl]
    xs = np.arange(len(fl))
    names = [utc(f["_t0"])[5:16] for f in fl]     # "MM-DD HH:MM" UTC
    V = lambda k: [_num(f.get(k)) for f in fl]

    if phase == "2":
        fig, axes = plt.subplots(1, 4, figsize=(21, 5.6))
        axes = np.array([axes])
    elif phase == "4b":
        fig, axes = plt.subplots(1, 5, figsize=(24, 5.6))
        axes = np.array([axes])
    else:
        fig, axes = plt.subplots(2, 4, figsize=(21, 9.5))
        axes[1, 3].set_visible(False)

    def bars(ax, vals, title, ylabel, fmt, ref=None, ref_label=None):
        ax.bar(xs, [0 if math.isnan(v) else v for v in vals], 0.7, color=cols)
        _labels(ax, xs, vals, fmt)
        top = max([v for v in vals if not math.isnan(v)] + [0])
        ax.set_ylim(0, top * 1.15 if top > 0 else 1)     # no negative axis when a panel has no data
        if ref is not None:
            ax.axhline(ref, color=INK, linewidth=1.5, label=ref_label)
            ax.legend(loc="upper right")
        ax.set_xticks(xs, names, fontsize=6.5, rotation=90)
        _style(ax, title, ylabel)

    bars(axes[0, 0], V("uav_msgs_per_s"), "Messages received from the UAV", "messages per second", "{:.0f}")
    bars(axes[0, 1], V("seabird_seq_loss_pct"), "Seabird status messages lost (radio loss)", "% of messages", "{:.0f}")
    bars(axes[0, 2], V("px4_hb_gap_max_s"), "Worst outage (longest UAV heartbeat gap)", "seconds", "{:.1f}",
         ref=1.0, ref_label="Heartbeat period (1 s)")
    key = [Patch(color=kc[k], label=k) for k in kinds]
    p = f"p{phase}_flights"
    items = [(axes[0, 0], f"{p}_1_messages_per_s.png", key),
             (axes[0, 1], f"{p}_2_seabird_loss.png", key),
             (axes[0, 2], f"{p}_3_worst_outage.png", key)]
    ax_upd = axes[0, 4] if phase == "4b" else axes[0, 3]
    bars(ax_upd, V("pos_update_hz"), "Position updates received (GLOBAL_POSITION_INT)", "updates per second",
         "{:.2f}", ref=1.0, ref_label="1 Hz (rate-limited ELRS bridge)")
    items.append((ax_upd, f"{p}_7_position_update_rate.png", key))

    if phase == "4b":
        bars(axes[0, 3], V("ocs_hb_inflight_gap_max_s"), "Team OCS: longest heartbeat gap in flight",
             "seconds", "{:.2f}", ref=0.5, ref_label="Heartbeat period (0.5 s)")
        items.append((axes[0, 3], f"{p}_4_ocs_gap_in_flight.png", key))
    if phase == "4a":
        bars(axes[1, 0], V("ocs_hb_inflight_gap_max_s"), "OCS -> RoboCommand: longest heartbeat gap in flight",
             "seconds", "{:.2f}", ref=0.5, ref_label="Heartbeat period (0.5 s)")
        for ax, kind, title in ((axes[1, 1], "RunStart", "RunStart: RoboCommand -> OCS -> UAV -> ACK"),
                                (axes[1, 2], "Restart", "Restart: ground -> UAV -> ACK (1 s resolution)")):
            v = np.array([x["rtt_s"] for x in rtt if x["kind"].startswith(kind) and x["phase"] == phase and x["rtt_s"] is not None])
            n = sum(1 for x in rtt if x["kind"].startswith(kind) and x["phase"] == phase)
            if len(v):
                jitter = (np.random.default_rng(0).random(len(v)) - 0.5) * 0.25
                ax.scatter(jitter, v, s=22, color=SERIES[0], edgecolors=SURFACE, linewidths=0.6, zorder=3)
                med = float(np.median(v))
                ax.plot([-0.25, 0.25], [med, med], color=INK, linewidth=2)
                ax.text(0.28, med, f"median {med:.2f}s", va="center", fontsize=8, color=INK2)
            ax.text(0, 0.02, f"{len(v)} of {n} matched", transform=ax.get_xaxis_transform(), ha="center",
                    fontsize=8, color=MUTED)
            ax.set_yscale("log")
            ax.set_xticks([0], ["Phase 4a flight sessions"])
            ax.set_xlim(-0.8, 1.2)
            _style(ax, title, "seconds (log scale)")
        items += [(axes[1, 0], f"{p}_4_ocs_gap_in_flight.png", key),
                  (axes[1, 1], f"{p}_5_runstart_rtt.png", None),
                  (axes[1, 2], f"{p}_6_restart_rtt.png", None)]

    fig.legend(handles=key, loc="upper right", ncol=len(key), bbox_to_anchor=(0.99, 0.985))
    title = {"2": "Phase 2: flights, UAV -> ground only (no OCS running)",
             "4a": "Phase 4a: flights with the full pipeline, local OCS on the ground laptop",
             "4b": "Phase 4b: competition flights, OCS on the USV team's machine"}[phase]
    fig.suptitle(title, x=0.01, y=0.985, ha="left", fontsize=15, fontweight="semibold", color=INK)
    fig.text(0.01, 0.005,
             "One bar per armed segment in the QGC tlogs (armed time, UTC). "
             + ("Competition flights: OCS ran on the USV team's machine.\n" if phase == "4b" else
                "Colour = link used in that ground session (router saw WiFi frames or not).\n")
             +
             "n/a = no Seabird status messages / no OCS data for that flight."
             + (" Long round trips include waiting for the drone's mission script to start." if phase == "4a" else "")
             + (" n/a OCS = no team OCS log in the package for that night." if phase == "4b" else ""),
             fontsize=8, color=INK2, va="bottom", ha="left")
    one_row = phase in ("2", "4b")
    fig.tight_layout(rect=(0, 0.06 if one_row else 0.04, 1, 0.93 if one_row else 0.95))
    name = f"phase{phase}_flights_overview.png"
    fig.savefig(out_dir / name)
    _save_panels(fig, items, out_dir)
    plt.close(fig)
    return [name]


def chart_phase3(out_dir, sessions, rtt):
    """Phase 3 (bench, UAV -> ground -> OCS/RoboCommand): one bar per bench session with the OCS running."""
    import math
    import numpy as np
    plt = _plt()
    P3 = sorted((s for s in sessions if "3" in s.get("phase", "")), key=lambda s: s.get("start_epoch") or 0)
    if not P3:
        return []
    xs = np.arange(len(P3))
    names = [utc(s["start_epoch"])[5:16] for s in P3]       # "MM-DD HH:MM" UTC
    V = lambda k: [_num(s.get(k)) for s in P3]
    fig, axes = plt.subplots(2, 3, figsize=(17, 9.5))

    def session_axis(ax):
        ax.set_xticks(xs, names, fontsize=6.5, rotation=90)

    # 1. heartbeat rate per session
    ax = axes[0, 0]
    v = V("o_hb_rate_hz")
    ax.bar(xs, [0 if math.isnan(x) else x for x in v], 0.7, color=SERIES[0])
    _labels(ax, xs, v, "{:.2f}")
    ax.axhline(2.0, color=INK, linewidth=1.5, label="Target 2 Hz")
    ax.set_ylim(0, 2.6)
    ax.legend(loc="upper right")
    session_axis(ax)
    _style(ax, "OCS -> RoboCommand heartbeat rate", "heartbeats per second")

    # 2. longest heartbeat gap per session (log)
    ax = axes[0, 1]
    v = V("o_hb_live_gap_max_s")       # gaps that count against the OCS (see live_gap_stats)
    p95 = V("o_hb_live_gap_p95_s")
    ax.bar(xs, [0 if math.isnan(x) else x for x in v], 0.7, color=SERIES[1], label="Longest gap")
    ax.scatter(xs, p95, s=14, color=INK, zorder=3, label="95th percentile gap")
    ax.axhline(0.5, color=INK, linewidth=1, linestyle="--", label="Heartbeat period 0.5 s")
    ax.set_yscale("log")
    vmax = max([x for x in v if not math.isnan(x)] or [1.0])
    ax.set_ylim(top=vmax * 30)                     # headroom on the log axis for the legend
    ax.legend(loc="upper right", ncol=3, fontsize=7.5)
    session_axis(ax)
    _style(ax, "Heartbeat gaps (stale, OCS restarts and no UAV input excluded)", "seconds (log scale)")

    # 3. pooled interval histogram
    ax = axes[0, 2]
    g = []
    for s in P3:
        t = s.get("_hb_t", [])
        g += [b - a for a, b in zip(t, t[1:]) if b - a <= RUN_SPLIT_S]
    if g:
        clip = 3.0
        ax.hist(np.minimum(g, clip), bins=np.arange(0, clip + 0.05, 0.05), color=SERIES[0], edgecolor=SURFACE)
        ax.set_yscale("log")
        med = float(np.median(g))
        ax.axvline(med, color=INK, linewidth=1, linestyle="--")
        ax.text(med, 0.97, f" median {med:.2f} s", transform=ax.get_xaxis_transform(), va="top", fontsize=8.5, color=INK2)
        over = sum(1 for x in g if x > 2)
        ax.text(0.98, 0.80, f"{len(g)} intervals\n{over} longer than 2 s\n(last bar = {clip:.0f} s or more)",
                transform=ax.transAxes, ha="right", va="top", fontsize=8.5, color=INK2)
    _style(ax, "Heartbeat intervals, all bench sessions", "intervals (log scale)", "seconds")

    # 4. commands acknowledged by the UAV
    ax = axes[1, 0]
    groups = [("RunStart\n(RoboCommand -> UAV)", "g_runstart_relayed", "g_runstart_acked"),
              ("Restart\n(ground -> UAV)", "g_restart_requests", "g_restart_acked")]
    w = 0.38
    for gi, (gname, k_sent, k_ack) in enumerate(groups):
        sent = sum(int(s.get(k_sent) or 0) for s in P3)
        ack = sum(int(s.get(k_ack) or 0) for s in P3)
        ax.bar(gi - w / 2, sent, w, color=SERIES[0], label="Sent" if gi == 0 else None)
        ax.bar(gi + w / 2, ack, w, color=SERIES[2], label="Acknowledged" if gi == 0 else None)
        ax.text(gi - w / 2, sent, f"{sent}", ha="center", va="bottom", fontsize=8.5, color=INK2)
        ax.text(gi + w / 2, ack, f"{ack}" + (f"\n({100 * ack / sent:.0f}%)" if sent else ""), ha="center",
                va="bottom", fontsize=8.5, color=INK2)
    ax.set_xticks(range(len(groups)), [gn for gn, _, _ in groups])
    ax.set_ylim(0, ax.get_ylim()[1] * 1.25)
    ax.legend(loc="upper right")
    _style(ax, "Commands acknowledged by the UAV", "commands")

    # 5. round trips (phase 3 only)
    ax = axes[1, 1]
    kinds = [("RunStart", "RunStart\nRoboCommand -> OCS\n-> UAV -> ACK"), ("Restart", "Restart\nground -> UAV -> ACK\n(1 s resolution)")]
    for gi, (kind, gname) in enumerate(kinds):
        v = np.array([x["rtt_s"] for x in rtt if x["kind"].startswith(kind) and "3" in x["phase"] and x["rtt_s"] is not None])
        n = sum(1 for x in rtt if x["kind"].startswith(kind) and "3" in x["phase"])
        if len(v):
            jitter = (np.random.default_rng(0).random(len(v)) - 0.5) * 0.25
            ax.scatter(gi + jitter, v, s=24, color=SERIES[gi], edgecolors=SURFACE, linewidths=0.6, zorder=3)
            med = float(np.median(v))
            ax.plot([gi - 0.25, gi + 0.25], [med, med], color=INK, linewidth=2)
            ax.text(gi + 0.28, med, f"median {med:.2f}s", va="center", fontsize=8, color=INK2)
        ax.text(gi, 0.02, f"{len(v)} of {n} matched", transform=ax.get_xaxis_transform(), ha="center",
                fontsize=8, color=MUTED)
    ax.set_yscale("log")
    ax.set_xticks(range(len(kinds)), [k[1] for k in kinds], fontsize=8)
    ax.set_xlim(-0.6, 1.9)
    _style(ax, "Command round-trip time", "seconds (log scale)")

    # 6. telemetry quality per session
    ax = axes[1, 2]
    hb = [max(1.0, _num(s.get("o_hb_count")) if not math.isnan(_num(s.get("o_hb_count"))) else 1.0) for s in P3]
    stale = [100 * (s.get("o_stale_suppressed") or 0) / (h + (s.get("o_stale_suppressed") or 0)) for s, h in zip(P3, hb)]
    nan_ = [100 * (s.get("o_heartbeats_nan") or 0) / h for s, h in zip(P3, hb)]
    ax.bar(xs - w / 2, stale, w, color=SERIES[3], label="Suppressed as stale (no fresh UAV data)")
    ax.bar(xs + w / 2, nan_, w, color=SERIES[7], label="Sent with NaN fields")
    ax.set_ylim(0, max(stale + nan_ + [1]) * 1.3)
    ax.legend(loc="upper right")
    session_axis(ax)
    _style(ax, "Heartbeat data quality", "% of heartbeats")

    fig.suptitle(f"Phase 3: bench, UAV -> ground -> OCS -> RoboCommand ({len(P3)} sessions)", x=0.01, y=0.985,
                 ha="left", fontsize=15, fontweight="semibold", color=INK)
    fig.text(0.01, 0.005,
             "One bar per ground-GUI session with the OCS running and the drone not flying (session start, UTC). "
             "Heartbeat gaps exclude stale-suppressed periods, OCS restarts and periods with no UAV input.\n"
             "Round trips compare OCS timestamps with QGC tlog arrival times; long ones include waiting for the "
             "drone's mission script to start, not only transit time.",
             fontsize=8, color=INK2, va="bottom", ha="left")
    fig.tight_layout(rect=(0, 0.04, 1, 0.95))
    fig.savefig(out_dir / "phase3_bench_overview.png")
    _save_panels(fig, [(axes[0, 0], "p3_1_hb_rate.png", None),
                       (axes[0, 1], "p3_2_hb_gaps.png", None),
                       (axes[0, 2], "p3_3_hb_intervals.png", None),
                       (axes[1, 0], "p3_4_commands_acked.png", None),
                       (axes[1, 1], "p3_5_round_trips.png", None),
                       (axes[1, 2], "p3_6_data_quality.png", None)], out_dir)
    plt.close(fig)
    return ["phase3_bench_overview.png"]


# ── onboard PX4 log (.ulg) vs ground tlog ────────────────────────────────────

ULOG_BASIC = {"int8_t": "b", "uint8_t": "B", "int16_t": "h", "uint16_t": "H", "int32_t": "i",
              "uint32_t": "I", "int64_t": "q", "uint64_t": "Q", "float": "f", "double": "d",
              "bool": "?", "char": "c"}
ONBOARD_DATA = []   # raw arrays kept for the charts, one dict per --onboard pair


def read_ulog(path, want):
    """Minimal ULog reader (no pyulog needed): returns {topic: [dict, ...]} for instance 0 of each wanted topic."""
    import struct
    data = Path(path).read_bytes()
    if data[:7] != b"ULog\x01\x12\x35":
        raise ValueError(f"{path} is not a ULog file")
    pos, formats, subs, rows = 16, {}, {}, defaultdict(list)

    def decode(name, buf, off):
        d = {}
        for f in formats[name]:
            typ, fname = f.rsplit(" ", 1)
            n = 1
            if "[" in typ:
                typ, n = typ[:-1].split("[")
                n = int(n)
            if typ in ULOG_BASIC:
                vals = struct.unpack_from("<%d%s" % (n, ULOG_BASIC[typ]), buf, off)
                off += struct.calcsize("<" + ULOG_BASIC[typ]) * n
                d[fname] = vals[0] if n == 1 else vals
            else:                      # nested type: skip over it
                for _ in range(n):
                    _, off = decode(typ, buf, off)
        return d, off

    while pos + 3 <= len(data):
        size, mt = struct.unpack_from("<HB", data, pos)
        body = data[pos + 3: pos + 3 + size]
        pos += 3 + size
        if len(body) < size:
            break
        c = chr(mt)
        if c == "F":
            name, flds = body.decode("ascii", "replace").split(":", 1)
            fl = [x for x in flds.split(";") if x]
            while fl and " _padding" in fl[-1]:        # trailing padding is not stored in data messages
                fl.pop()
            formats[name] = fl
        elif c == "A":
            multi, mid = struct.unpack_from("<BH", body)
            subs[mid] = (body[3:].decode("ascii", "replace"), multi)
        elif c == "D":
            mid = struct.unpack_from("<H", body)[0]
            name, multi = subs.get(mid, (None, None))
            if name in want and multi == 0:
                try:
                    rows[name].append(decode(name, body, 2)[0])
                except struct.error:
                    pass
        elif c == "L":                 # logged text messages: (timestamp us, level, text)
            lvl, ts = struct.unpack_from("<BQ", body)
            rows["_log"].append((ts, lvl, body[9:].decode("ascii", "replace").strip()))
    return rows


ONBOARD_TITLE = {"2": "Phase 2 flight", "4a": "Phase 4a flight", "4b": "Phase 4b competition flight"}


def analyze_onboard(ulg, tlog, write_csv, phase_of=None):
    """Match every GLOBAL_POSITION_INT the ground received (tlog) to the drone's own position estimate
    in the onboard log, using time_boot_ms (same clock as ULog timestamps)."""
    import bisect
    import math
    from pymavlink import mavutil
    md = [f"\n### Onboard log vs ground tlog (`{ulg.name}` vs `{tlog.name}`)\n"]   # retitled with the phase below
    rows = read_ulog(ulg, {"vehicle_global_position", "vehicle_gps_position", "vehicle_status",
                           "vehicle_local_position", "radio_status"})
    gp, vs = rows.get("vehicle_global_position", []), rows.get("vehicle_status", [])
    armed = [d["timestamp"] / 1e6 for d in vs if d.get("arming_state") == 2]
    if not gp or not armed:
        md.append("Onboard log has no position estimate or never armed; skipped.\n")
        return md
    arm = armed[0]
    disarm = next((d["timestamp"] / 1e6 for d in vs if d["timestamp"] / 1e6 > arm and d.get("arming_state") != 2),
                  vs[-1]["timestamp"] / 1e6)
    g_t = [d["timestamp"] / 1e6 for d in gp]
    gps = [d for d in rows.get("vehicle_gps_position", []) if d.get("time_utc_usec", 0) > 1e15]
    utc_off = statistics.median(d["time_utc_usec"] / 1e6 - d["timestamp"] / 1e6 for d in gps) if gps else None

    m = mavutil.mavlink_connection(str(tlog), dialect="common")
    recv, seen = [], set()
    while True:
        msg = m.recv_match(type="GLOBAL_POSITION_INT", blocking=False)
        if msg is None:
            break
        if msg.get_srcSystem() != 1 or msg.get_srcComponent() != 1:
            continue
        tb = msg.time_boot_ms / 1000.0
        if arm <= tb <= disarm and msg.time_boot_ms not in seen:     # drop duplicates of the same send
            seen.add(msg.time_boot_ms)
            recv.append((msg._timestamp, tb, msg))
    if not recv:
        md.append("No GLOBAL_POSITION_INT from the drone inside the onboard armed window; "
                  "check that the tlog and .ulg are from the same flight.\n")
        return md

    pts = []
    for arr, tb, msg in recv:
        i = bisect.bisect_left(g_t, tb)
        j = min((k for k in (i - 1, i) if 0 <= k < len(g_t)), key=lambda k: abs(g_t[k] - tb))
        ob, lat, lon = gp[j], msg.lat / 1e7, msg.lon / 1e7
        h = math.hypot((lat - ob["lat"]) * 111320.0, (lon - ob["lon"]) * 111320.0 * math.cos(math.radians(lat)))
        pts.append({"arrival_utc": utc(arr), "flight_time_s": r(tb - arm), "onboard_sample_offset_ms": r((g_t[j] - tb) * 1000, 1),
                    "horiz_diff_m": r(h, 4), "alt_diff_m": r(msg.alt / 1000.0 - ob["alt"], 4),
                    "send_gap_s": None, "latency_s": None, "_arr": arr, "_tb": tb, "_lat": lat, "_lon": lon})
    for a_, b_ in zip(pts, pts[1:]):
        b_["send_gap_s"] = r(b_["_tb"] - a_["_tb"])
    off_h = None
    if utc_off is not None:
        raw = [p["_arr"] - (p["_tb"] + utc_off) for p in pts]
        off_h = round(statistics.median(raw) / 3600.0)          # onboard GPS UTC was off by whole hours
        for p, x in zip(pts, raw):
            p["latency_s"] = r(x - off_h * 3600)
    write_csv(f"onboard_vs_ground_{ulg.stem}.csv", pts)

    dur = disarm - arm
    sgap = sorted(p["send_gap_s"] for p in pts if p["send_gap_s"] is not None)
    med_gap = statistics.median(sgap) if sgap else None
    missing = sum(max(0, round(g / med_gap) - 1) for g in sgap) if med_gap else None
    hd = sorted(p["horiz_diff_m"] for p in pts)
    ad = sorted(abs(p["alt_diff_m"]) for p in pts)
    lat_v = sorted(p["latency_s"] for p in pts if p["latency_s"] is not None)
    so = [abs(p["onboard_sample_offset_ms"]) for p in pts]
    metrics = [
        ("Armed time (onboard) s", r(dur, 1)),
        ("Onboard position estimates logged in that time", sum(1 for t in g_t if arm <= t <= disarm)),
        ("Positions received at ground", len(pts)),
        ("Received rate Hz", r(len(pts) / dur, 2)),
        ("Send interval median / p95 / max s (onboard clock)",
         f"{r(med_gap, 2)} / {r(pct(sgap, 95), 2)} / {r(sgap[-1], 2)}" if sgap else None),
        ("Updates missing (gaps longer than the median interval)", missing),
        ("Delivery % of updates sent", r(100.0 * len(pts) / (len(pts) + missing), 1) if missing is not None else None),
        ("Horizontal diff median / p95 / max m", f"{r(statistics.median(hd), 3)} / {r(pct(hd, 95), 3)} / {r(hd[-1], 3)}"),
        ("Altitude diff median / max m", f"{r(statistics.median(ad), 3)} / {r(ad[-1], 3)}"),
        ("Nearest onboard sample within (median / max ms)", f"{r(statistics.median(so), 0)} / {r(max(so), 0)}"),
        ("Latency min / median / p95 / max s",
         f"{r(lat_v[0])} / {r(statistics.median(lat_v))} / {r(pct(lat_v, 95))} / {r(lat_v[-1])}" if lat_v else None),
        ("Whole-hour offset removed from onboard GPS time", f"{off_h} h" if off_h is not None else "no GPS time"),
    ]
    md.append(md_table(["Metric", "Value"], metrics))
    md.append("\nNotes: positions are matched on `time_boot_ms`, the same clock as the onboard log, so each received "
              "message is compared with the drone's own estimate at that moment. The onboard log stores the estimate only "
              "at about 5 Hz, so the nearest sample can be up to ~100 ms away and the differences above are an upper bound. "
              "Latency is ground arrival time minus onboard GPS time after removing a whole-hour clock offset; it assumes "
              "the ground clock was accurate. Delivery counts missing updates against the drone's own median send interval "
              "(about 1 s over the rate-limited ELRS bridge, 0.2 s at full rate), not against the 5 Hz onboard log.\n")
    # arming moment on the ground clock (UTC epoch), to line up router / OCS logs with flight time
    if utc_off is not None:
        t_arm_ground = arm + utc_off + (off_h or 0) * 3600
    else:                                   # no GPS time: align on arrivals (ignores latency)
        t_arm_ground = statistics.median(p["_arr"] - p["_tb"] for p in pts) + arm
    phase = phase_of(t_arm_ground, t_arm_ground + dur) if phase_of else ""
    if phase in ONBOARD_TITLE:
        md[0] = (f"\n### {ONBOARD_TITLE[phase]}: onboard log vs ground tlog (`{ulg.name}` vs `{tlog.name}`, "
                 f"armed {utc(t_arm_ground)})\n")
    ONBOARD_DATA.append({
        "name": ulg.stem, "tlog": tlog.name, "phase": phase, "pts": pts, "dur": dur, "med_gap": med_gap, "missing": missing,
        "arm": arm, "t_arm_ground": t_arm_ground,
        "gp": [(d["timestamp"] / 1e6 - arm, d["lat"], d["lon"], d["alt"]) for d in gp],
        "lp": [(d["timestamp"] / 1e6 - arm, d["x"], d["y"], d["z"]) for d in rows.get("vehicle_local_position", [])],
        "status": [(d["timestamp"] / 1e6 - arm, d.get("nav_state")) for d in vs],
        "radio": [(d["timestamp"] / 1e6 - arm, d.get("rssi"), d.get("remote_rssi")) for d in rows.get("radio_status", [])],
        "logs": [(ts / 1e6 - arm, txt) for ts, _lvl, txt in rows.get("_log", [])],
    })
    return md


def chart_onboard(out_dir, k):
    import numpy as np
    plt = _plt()
    pts = k["pts"]
    t = [p["flight_time_s"] for p in pts]
    fig, axs = plt.subplots(2, 2, figsize=(12, 7.5))

    a = axs[0, 0]
    lat = [(x, p["latency_s"]) for x, p in zip(t, pts) if p["latency_s"] is not None]
    if lat:
        xs, vs_ = zip(*lat)
        a.plot(xs, vs_, marker="o", markersize=3, linewidth=0.8, color=SERIES[0])
        med = statistics.median(vs_)
        a.axhline(med, color=INK, linewidth=1, linestyle="--")
        a.text(max(xs), med, f" median {med:.2f} s", va="bottom", ha="right", fontsize=8.5, color=INK2)
        a.set_ylim(bottom=0)
    else:
        a.text(0.5, 0.5, "no GPS time in onboard log", transform=a.transAxes, ha="center", color=MUTED)
    _style(a, "Latency, drone → ground", "seconds", "time since arming (s)")

    b = axs[0, 1]
    b.plot(t, [p["horiz_diff_m"] for p in pts], marker="o", markersize=3, linewidth=0.8, color=SERIES[0], label="horizontal")
    b.plot(t, [abs(p["alt_diff_m"]) for p in pts], marker="o", markersize=3, linewidth=0.8, color=SERIES[1], label="altitude")
    b.set_ylim(bottom=0)
    b.legend(loc="upper left")
    _style(b, "Received position vs onboard estimate", "difference (m)", "time since arming (s)")

    c = axs[1, 0]
    if lat:
        c.hist(vs_, bins=np.arange(0, max(vs_) + 0.05, 0.05), color=SERIES[0], edgecolor=SURFACE)
    _style(c, "Latency distribution", "messages", "seconds")

    d = axs[1, 1]
    g = [p["send_gap_s"] for p in pts if p["send_gap_s"] is not None]
    if g:
        d.hist(g, bins=np.arange(0, max(g) + 0.1, 0.1), color=SERIES[2], edgecolor=SURFACE)
        if k["med_gap"]:
            d.axvline(k["med_gap"], color=INK, linewidth=1, linestyle="--")
            d.text(k["med_gap"], d.get_ylim()[1] * 0.95, f" median {k['med_gap']:.2f} s", fontsize=8.5, color=INK2, va="top")
    _style(d, "Time between position updates (onboard send time)", "messages", "seconds")

    fig.suptitle(f"Onboard log vs ground: {k['name']} vs {k['tlog']}", x=0.01, ha="left",
                 fontweight="semibold", color=INK)
    fig.text(0.01, 0.935, f"{len(pts)} positions received in {k['dur']:.0f} s armed; "
             f"{k['missing']} updates missing", fontsize=9, color=INK2)
    fig.tight_layout(rect=(0, 0, 1, 0.92))
    name = f"onboard_vs_ground_{k['name']}.png"
    fig.savefig(out_dir / name)
    plt.close(fig)
    return [name]


NAV_STATE = {0: "Manual", 1: "Altitude", 2: "Position (pilot)", 3: "Mission", 4: "Hold", 5: "Return (RTL)",
             10: "Acro", 12: "Descend", 13: "Termination", 14: "Offboard", 15: "Stabilized", 17: "Takeoff",
             18: "Land", 20: "Precision land", 21: "Orbit"}
FLIGHT_EVENTS = (("Takeoff detected", "takeoff"), ("Pilot took over", "pilot took over"),
                 ("Kill-switch engaged", "kill switch"))


def chart_flight(out_dir, k):
    """Separate report figures for one flight with an onboard log: <out_dir>/flight_<log>/f*.png + flight_summary.csv."""
    import bisect
    import math
    import numpy as np
    from matplotlib.patches import Patch
    plt = _plt()
    folder = out_dir / f"flight_{k['name']}"
    folder.mkdir(exist_ok=False)
    dur, T = k["dur"], k["t_arm_ground"]
    pts = [p for p in k["pts"]]
    made = []

    def save(fig, name):
        fig.savefig(folder / name, dpi=300, bbox_inches="tight", pad_inches=0.08)
        plt.close(fig)
        made.append(f"flight_{k['name']}/{name}")

    # ── flight-mode spans (armed time only) ──
    spans = []
    st = sorted(k["status"])
    for i, (t, nav) in enumerate(st):
        t_end = st[i + 1][0] if i + 1 < len(st) else dur
        a, b = max(t, 0.0), min(t_end, dur)
        if b <= a:
            continue
        if spans and spans[-1][2] == nav:
            spans[-1][1] = b
        else:
            spans.append([a, b, nav])
    modes = list(dict.fromkeys(n for _, _, n in spans))
    mode_col = {n: SERIES[(i + 2) % len(SERIES)] for i, n in enumerate(modes)}

    def shade(ax, legend=True):
        for a, b, n in spans:
            ax.axvspan(a, b, color=mode_col[n], alpha=0.13, linewidth=0)
        if legend and modes:
            h, _l = ax.get_legend_handles_labels()
            h += [Patch(color=mode_col[n], alpha=0.35, label=NAV_STATE.get(n, f"mode {n}")) for n in modes]
            ax.legend(handles=h, loc="upper center", bbox_to_anchor=(0.5, -0.17), ncol=min(4, len(h)))

    events = []
    for t, txt in k["logs"]:
        for key, lab in FLIGHT_EVENTS:
            if key in txt and not any(e[1] == lab for e in events):
                events.append((t, lab))

    # ── onboard position: altitude above the arming point, distance from home ──
    lp = sorted(k["lp"])
    lp_t = [x[0] for x in lp]
    def lp_at(t):
        if not lp:
            return None
        i = bisect.bisect_left(lp_t, t)
        j = min((q for q in (i - 1, i) if 0 <= q < len(lp)), key=lambda q: abs(lp_t[q] - t))
        return lp[j]
    home = lp_at(0.0)
    alt_at = lambda t: -(lp_at(t)[3] - home[3]) if home else float("nan")
    dist_at = lambda t: math.hypot(lp_at(t)[1] - home[1], lp_at(t)[2] - home[2]) if home else float("nan")

    # ── router per-message log covering this flight (from --package), 1 s bins ──
    rows, ocs, acks = None, None, {}
    for pk in PKG_DATA:
        for label, run in pk["runs"].items():
            rr = run["rows"]
            if rr and rr[0]["t"] <= T <= rr[-1]["t"]:
                rows, ocs, acks = rr, pk["ocs"].get(label), pk.get("acks", {})
    pre, post = 60, 20
    bins = np.arange(-pre, math.ceil(dur) + post + 1)
    good = bad = None
    if rows:
        rel = np.array([x["t"] - T for x in rows])
        ok = np.array([x["status"] == "SENT" for x in rows])
        good = np.histogram(rel[ok], bins)[0]
        bad = np.histogram(rel[~ok], bins)[0]

    # 1. flight profile
    fig, ax = plt.subplots(figsize=(6.5, 4.5))
    if lp:
        ts = [x[0] for x in lp if -2 <= x[0] <= dur + 2]
        ax.plot(ts, [alt_at(t) for t in ts], color=SERIES[0], linewidth=1.6, label="Altitude above take-off point")
    for t, lab in events:
        ax.axvline(t, color=INK, linewidth=0.8, linestyle=":")
        ax.text(t, 0.98, f" {lab}", transform=ax.get_xaxis_transform(), rotation=90, va="top", ha="right",
                fontsize=7.5, color=INK2)
    shade(ax)
    _style(ax, "Flight profile and flight mode", "metres", "seconds since arming")
    save(fig, "f1_flight_profile.png")

    # 2. ground track: onboard path vs positions received at the ground
    gp = sorted(k["gp"])
    if gp:
        h0 = min(gp, key=lambda g: abs(g[0]))
        kx = 111320.0 * math.cos(math.radians(h0[1]))
        en = lambda lat, lon: ((lon - h0[2]) * kx, (lat - h0[1]) * 111320.0)
        fig, ax = plt.subplots(figsize=(6.5, 5.5))
        path = [en(g[1], g[2]) for g in gp if 0 <= g[0] <= dur]
        ax.plot([p[0] for p in path], [p[1] for p in path], color=INK2, linewidth=1.0, label="Onboard estimate (5 Hz log)")
        rx = [(en(p["_lat"], p["_lon"]), p["latency_s"]) for p in pts]
        lat_vals = [v for _, v in rx if v is not None]
        sc = ax.scatter([q[0][0] for q in rx], [q[0][1] for q in rx], s=22, zorder=3,
                        c=[v if v is not None else np.nan for _, v in rx], cmap="viridis",
                        vmin=0, vmax=max(lat_vals or [1]), edgecolors=SURFACE, linewidths=0.4,
                        label="Received at ground")
        ax.scatter([0], [0], marker="x", s=60, color=INK, zorder=4, label="Take-off point")
        cb = fig.colorbar(sc, ax=ax, fraction=0.04, pad=0.02)
        cb.set_label("latency (s)")
        cb.outline.set_visible(False)
        ax.set_aspect("equal", adjustable="datalim")
        leg = ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.12), ncol=3)
        for hnd in leg.legend_handles if hasattr(leg, "legend_handles") else leg.legendHandles:
            if hnd.get_label() == "Received at ground":      # neutral key: colour encodes latency
                hnd.set_facecolor(MUTED)
        _style(ax, "Ground track: onboard vs received positions", "north (m)", "east (m)", grid="both")
        save(fig, "f2_ground_track.png")

    # 3. latency over the flight
    lat = [(p["flight_time_s"], p["latency_s"]) for p in pts if p["latency_s"] is not None]
    if lat:
        fig, ax = plt.subplots(figsize=(6.5, 4.5))
        xs_, ys_ = zip(*lat)
        ax.plot(xs_, ys_, marker="o", markersize=3, linewidth=0.8, color=SERIES[0], label="Position message latency")
        med = statistics.median(ys_)
        ax.axhline(med, color=INK, linewidth=1, linestyle="--", label=f"Median {med:.2f} s")
        ax.set_ylim(0, max(ys_) * 1.15)
        shade(ax)
        _style(ax, "Latency, drone -> ground", "seconds", "seconds since arming")
        save(fig, "f3_latency.png")

    # 4. received position vs onboard estimate
    fig, ax = plt.subplots(figsize=(6.5, 4.5))
    ax.plot([p["flight_time_s"] for p in pts], [p["horiz_diff_m"] for p in pts], marker="o", markersize=3,
            linewidth=0.8, color=SERIES[0], label="Horizontal")
    ax.plot([p["flight_time_s"] for p in pts], [abs(p["alt_diff_m"]) for p in pts], marker="o", markersize=3,
            linewidth=0.8, color=SERIES[1], label="Altitude")
    ax.set_ylim(bottom=0)
    shade(ax)
    _style(ax, "Received position vs onboard estimate", "difference (m)", "seconds since arming")
    save(fig, "f4_position_difference.png")

    # 5. link rate at the ground router
    if rows:
        fig, ax = plt.subplots(figsize=(6.5, 4.5))
        mid = bins[:-1] + 0.5
        ax.step(mid, good, where="mid", color=SERIES[0], linewidth=1, label="Good messages")
        ax.step(mid, bad, where="mid", color=SERIES[7], linewidth=1, label="Corrupted frames")
        ax.axvline(0, color=INK, linewidth=0.8, linestyle=":")
        ax.axvline(dur, color=INK, linewidth=0.8, linestyle=":")
        ax.text(0, 0.98, " armed", transform=ax.get_xaxis_transform(), va="top", fontsize=7.5, color=INK2)
        ax.text(dur, 0.98, " disarmed", transform=ax.get_xaxis_transform(), va="top", fontsize=7.5, color=INK2)
        ax.set_ylim(bottom=0)
        shade(ax)
        _style(ax, "Messages per second at the ground router", "per second", "seconds since arming")
        save(fig, "f5_link_rate.png")

    # 6. radio signal (onboard RADIO_STATUS)
    rad = [x for x in sorted(k["radio"]) if -pre <= x[0] <= dur + post]
    if rad:
        fig, ax = plt.subplots(figsize=(6.5, 4.5))
        ax.plot([x[0] for x in rad], [x[1] for x in rad], color=SERIES[0], linewidth=0.8, label="RSSI")
        ax.plot([x[0] for x in rad], [x[2] for x in rad], color=SERIES[1], linewidth=0.8, label="Remote RSSI")
        shade(ax)
        _style(ax, "Radio signal reported onboard (RADIO_STATUS)", "radio units (raw, not dBm)", "seconds since arming")
        save(fig, "f6_radio_signal.png")

    # 7. latency vs distance from home
    if lat and home:
        fig, ax = plt.subplots(figsize=(6.5, 4.5))
        dd = [dist_at(t) for t, _ in lat]
        ax.scatter(dd, [v for _, v in lat], s=18, color=SERIES[0], edgecolors=SURFACE, linewidths=0.4)
        if len(dd) > 2 and np.std(dd) > 0:
            rho = float(np.corrcoef(dd, [v for _, v in lat])[0, 1])
            ax.text(0.98, 0.96, f"correlation r = {rho:.2f}", transform=ax.transAxes, ha="right", va="top",
                    fontsize=8.5, color=INK2)
        ax.set_ylim(bottom=0)
        _style(ax, "Latency vs distance from take-off point", "latency (s)", "horizontal distance (m)", grid="both")
        save(fig, "f7_latency_vs_distance.png")

    # 8. corrupted frames vs distance (armed seconds only)
    if rows and home:
        sel = [(dist_at(b + 0.5), g, c) for b, g, c in zip(bins[:-1], good, bad) if 0 <= b < dur]
        sel = [(d, 100.0 * c / (g + c)) for d, g, c in sel if g + c > 0]
        if sel:
            fig, ax = plt.subplots(figsize=(6.5, 4.5))
            ax.scatter([s[0] for s in sel], [s[1] for s in sel], s=18, color=SERIES[7], edgecolors=SURFACE, linewidths=0.4)
            ax.set_ylim(bottom=0)
            _style(ax, "Corrupted frames vs distance (1 s bins, armed)", "% of frames corrupted",
                   "horizontal distance (m)", grid="both")
            save(fig, "f8_corruption_vs_distance.png")

    # 9. update intervals: when the drone sent vs when the ground received
    sg = [p["send_gap_s"] for p in pts if p["send_gap_s"] is not None]
    ag = [b["_arr"] - a["_arr"] for a, b in zip(pts, pts[1:])]
    if sg:
        fig, ax = plt.subplots(figsize=(6.5, 4.5))
        hi = max(sg + ag) + 0.1
        b_ = np.arange(0, hi, 0.1)
        ax.hist(sg, bins=b_, color=SERIES[2], alpha=0.85, label="Sent (onboard clock)")
        ax.hist(ag, bins=b_, color=SERIES[0], alpha=0.55, label="Received (ground clock)")
        ax.legend(loc="upper right")
        _style(ax, "Time between position updates", "updates", "seconds")
        save(fig, "f9_update_intervals.png")

    # 10. OCS heartbeats around the flight, with RunStart / ACK
    if ocs and ocs.get("hb"):
        fig, ax = plt.subplots(figsize=(6.5, 4.5))
        lo, hi_t = -pre, dur + post
        rs = [(rid, t - T) for rid, t in ocs.get("runstarts", []) if lo - 300 <= t - T <= hi_t]
        if rs:
            lo = min(lo, min(t for _, t in rs) - 10)
        for i, veh in enumerate(sorted(ocs["hb"])):
            tt = [t - T for t in ocs["hb"][veh] if lo <= t - T <= hi_t]
            ax.scatter(tt[1:], np.diff(tt), s=8, color=SERIES[i], label=f"{veh} heartbeat interval")
        ax.axhline(0.5, color=INK, linewidth=1, linestyle="--", label="Target 0.5 s")
        for rid, t in rs:
            ax.axvline(t, color=SERIES[3], linewidth=1, linestyle="--")
            ax.text(t, 0.98, f"RunStart {rid} ", transform=ax.get_xaxis_transform(), rotation=90, va="top",
                    ha="right", fontsize=7.5, color=INK2)          # left of its line
            ack = [a - T for a in acks.get(rid, []) if 0 <= a - T - t <= 300]
            if ack:
                ax.axvline(min(ack), color=SERIES[2], linewidth=1)
                ax.text(min(ack), 0.98, f" ACK +{min(ack) - t:.2f} s", transform=ax.get_xaxis_transform(),
                        rotation=90, va="top", ha="left", fontsize=7.5, color=INK2)   # right of its line
        ax.set_ylim(0, 1.2)
        shade(ax)
        _style(ax, "OCS -> RoboCommand heartbeats around the flight", "seconds between heartbeats",
               "seconds since arming")
        save(fig, "f10_ocs_heartbeats.png")

    # per-second values behind the charts
    with open(folder / "flight_summary.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["t_since_arming_s", "armed", "flight_mode", "alt_above_takeoff_m", "dist_from_takeoff_m",
                    "router_good_msgs", "router_corrupted_frames", "rssi_mean", "remote_rssi_mean",
                    "positions_received", "latency_mean_s"])
        for i, b in enumerate(bins[:-1]):
            armed = 0 <= b < dur
            mode = next((NAV_STATE.get(n, n) for a, e, n in spans if a <= b + 0.5 < e), "") if armed else ""
            rr = [x for x in k["radio"] if b <= x[0] < b + 1]
            pp = [p for p in pts if b <= p["flight_time_s"] < b + 1]
            lv = [p["latency_s"] for p in pp if p["latency_s"] is not None]
            w.writerow([int(b), int(armed), mode,
                        r(alt_at(b + 0.5), 2) if (armed and home) else "", r(dist_at(b + 0.5), 2) if (armed and home) else "",
                        int(good[i]) if rows else "", int(bad[i]) if rows else "",
                        r(statistics.mean(x[1] for x in rr), 1) if rr else "",
                        r(statistics.mean(x[2] for x in rr), 1) if rr else "",
                        len(pp), r(statistics.mean(lv), 3) if lv else ""])
    return made


def make_charts(out_dir, sessions, flights, rtt):
    made = []
    for name, fn in [("phase 2 flights", lambda: chart_flights_phase(out_dir, flights, sessions, rtt, "2")),
                     ("phase 4a flights", lambda: chart_flights_phase(out_dir, flights, sessions, rtt, "4a")),
                     ("phase 4b flights", lambda: chart_flights_phase(out_dir, flights, sessions, rtt, "4b")),
                     ("phase 3 bench", lambda: chart_phase3(out_dir, sessions, rtt))] + \
            [(f"onboard {k['name']}", (lambda k=k: chart_onboard(out_dir, k))) for k in ONBOARD_DATA] + \
            [(f"flight {k['name']}", (lambda k=k: chart_flight(out_dir, k))) for k in ONBOARD_DATA] + \
            [(f"competition {k['name']}", (lambda k=k: chart_competition(out_dir, k) + chart_timeline(out_dir, k)
                                            + chart_intervals(out_dir, k, sessions, flights))) for k in PKG_DATA]:
        try:
            made += fn()
        except Exception as e:      # a chart problem must not lose the tables/CSVs
            import traceback
            print(f"[charts] {name} failed: {e}")
            traceback.print_exc()
    return made


# ── main ──────────────────────────────────────────────────────────────────────

SITE_UTC_OFFSETS_H = (8, -5, -4)   # Singapore (SGT), Florida (EST / EDT): where the GUI ran


def session_window(sdir, first_epoch=None, last_epoch=None):
    """Session folder names are the GUI laptop's LOCAL time, and the laptop changed time zone
    between Florida and Singapore. Pick the site offset that puts the folder time just before the
    first timestamped event (OCS / broker), else just before the newest log file's mtime."""
    d = dt.datetime.strptime(sdir.name, "%Y%m%d_%H%M%S")
    mt = [p.stat().st_mtime for p in sdir.glob("*.log")]
    ref = first_epoch if first_epoch is not None else (max(mt) if mt else None)
    naive_utc = d.replace(tzinfo=dt.timezone.utc).timestamp()
    if ref is None:
        off = SITE_UTC_OFFSETS_H[0]
    else:
        # implied offset; an OCS log can start before the folder (OCS already running), so take the
        # nearest site offset rather than requiring the log to start after the folder time
        implied_h = (naive_utc - ref) / 3600.0
        off = min(SITE_UTC_OFFSETS_H, key=lambda o: abs(o - implied_h))
    start = naive_utc - off * 3600
    if first_epoch is not None:
        start = min(start, first_epoch)
    end = last_epoch if last_epoch is not None else (max(mt) if mt else start)
    return d, start, max(end, start), off


def agg(rows, key, fn=sum):
    v = [x[key] for x in rows if x.get(key) is not None and x.get(key) != ""]
    return fn(v) if v else None


def md_table(headers, rows):
    s = "| " + " | ".join(headers) + " |\n|" + "---|" * len(headers) + "\n"
    for row in rows:
        s += "| " + " | ".join("" if c is None else str(c) for c in row) + " |\n"
    return s


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--logs", type=Path, default=DEFAULT_LOGS)
    ap.add_argument("--tlog-dir", type=Path, action="append",
                    help=f"tlog folder (repeatable; default {DEFAULT_TLOG_DIR})")
    ap.add_argument("--max-tlog-mb", type=float, default=200.0, help="skip tlogs larger than this")
    ap.add_argument("--out", type=Path, default=REPO / "tests" / "elrs_testing" / "analysis")
    ap.add_argument("--package", type=Path, action="append",
                    help="competition log package folder (router_wsl*.csv, ocs_*.log, ground.log, qgc_tlogs/); repeatable")
    ap.add_argument("--ocs-log", type=Path, action="append",
                    help="extra OCS log for a package run (attached by time overlap); repeatable")
    ap.add_argument("--onboard", type=Path, nargs=2, action="append", metavar=("ULG", "TLOG"),
                    help="onboard PX4 log and the ground tlog of the same flight; compares positions, gaps, latency; repeatable")
    a = ap.parse_args()

    out_dir = a.out / ("comm_phases_" + dt.datetime.now().strftime("%Y%m%d_%H%M%S"))
    out_dir.mkdir(parents=True, exist_ok=False)          # never reuse / overwrite

    # ── sessions ──
    sessions = []
    for sdir in sorted(p for p in a.logs.iterdir() if p.is_dir()):
        if not re.fullmatch(r"\d{8}_\d{6}", sdir.name):
            continue
        row = {"session": sdir.name}
        row.update(parse_router(read_lines(sdir / "router.log")))
        row.update(parse_ground(read_lines(sdir / "ground.log")))
        row.update(parse_ocs(read_lines(sdir / "ocs.log")))
        row.update(parse_broker(read_lines(sdir / "broker.log")))
        firsts = [x for x in (row.get("o_first_t"), row.get("b_first_t")) if x]
        day, t0, t1, off = session_window(sdir, min(firsts) if firsts else None, row.get("o_last_t"))
        row.update({"start_epoch": t0, "end_epoch": t1, "utc_offset_h": off, "_day": day,
                    "start_utc": utc(t0)})
        sessions.append(row)
    if not sessions:
        sys.exit(f"no sessions under {a.logs}")
    days = {s["_day"].date() for s in sessions}

    # ── tlogs ──
    tdirs = a.tlog_dir or [DEFAULT_TLOG_DIR]
    flights, rs_acks, rst_acks, skipped = [], defaultdict(list), defaultdict(list), []
    for tdir in tdirs:
        for p in sorted(Path(tdir).glob("*.tlog")):
            mm = RE_TLOG_NAME.search(p.name)
            if not mm:
                continue
            d = dt.date(int(mm.group(1)), int(mm.group(2)), int(mm.group(3)))
            if not any(abs((d - sd).days) <= 1 for sd in days):
                continue
            if p.stat().st_size > a.max_tlog_mb * 1e6:
                skipped.append(p.name); continue
            print(f"[tlog] {p.name} ...", flush=True)
            msgs = scan_tlog(p)
            if not msgs:
                continue
            ra, rsa = first_acks(msgs)
            for k, v in ra.items():
                rs_acks[k].extend(v)
            for k, v in rsa.items():
                rst_acks[k].extend(v)
            for i, (f0, f1) in enumerate(tlog_segments(msgs), 1):
                if f1 - f0 < 5:
                    continue          # arm/disarm blips
                row = {"tlog": p.name, "flight": i,
                       "armed_at_utc": utc(f0),
                       "_t0": f0, "_t1": f1}
                row.update(window_stats(msgs, f0, f1))
                sess = next((s for s in sessions if s["start_epoch"] - 60 <= f0 <= s["end_epoch"]), None)
                row["session"] = sess["session"] if sess else ""
                if sess:
                    sess["_flight"] = sess.get("_flight", False) or row["airborne"]
                    hb_in = [t for t in sess.get("_hb_t", []) if f0 <= t <= f1]
                    st = gap_stats(hb_in, "ocs_hb_inflight")
                    row.update(st)
                flights.append(row)

    def write_csv(name, rows):
        keys = []
        for row in rows:
            for k in row:
                if not k.startswith("_") and k not in keys:
                    keys.append(k)
        with open(out_dir / name, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=keys, extrasaction="ignore")
            w.writeheader()
            for row in rows:
                w.writerow({k: row.get(k) for k in keys})

    # competition packages first: their run windows decide which flights are competition (phase 4)
    pkg_md = []
    for pkg in a.package or []:
        pkg_md.extend(analyze_package(pkg, out_dir, write_csv, a.ocs_log or []))
    comp_runs = [(label, run["rows"][0]["t"], run["rows"][-1]["t"], pk)
                 for pk in PKG_DATA for label, run in pk["runs"].items() if run["rows"]]

    # ── phase membership: every session / flight belongs to exactly one phase ──
    #   2 = flight, UAV -> ground only (no OCS running)
    #   3 = bench (not flying), OCS running
    #   4a = flight with the local OCS running on the ground laptop
    #   4b = competition-package flight (OCS on the USV team's machine)
    for s in sessions:
        s["is_flight"] = bool(s.get("_flight"))     # needs an airborne tlog segment; arming alone is a ground test
        s["has_ocs"] = s.get("o_hb_count", 0) > 0
        if s["is_flight"]:
            s["phase"] = "4a" if s["has_ocs"] else ("2" if s.get("router_intervals", 0) > 0 else "")
        else:
            s["phase"] = "3" if s["has_ocs"] else ""
    sess_by = {s["session"]: s for s in sessions}
    for f in flights:
        comp = next(((lab, pk) for lab, t0, t1, pk in comp_runs if t0 <= f["_t0"] <= t1), None)
        s = sess_by.get(f.get("session"))
        f["competition_run"] = comp[0] if comp else ""
        if comp and not f.get("ocs_hb_inflight_count"):
            # OCS ran on the team machine: take UAV1 heartbeats from the package's OCS log
            hb = ((comp[1]["ocs"].get(comp[0]) or {}).get("hb") or {}).get("UAV1", [])
            f.update(gap_stats([t for t in hb if f["_t0"] <= t <= f["_t1"]], "ocs_hb_inflight"))
        if comp:
            f["phase"] = "4b"
        elif not f["airborne"]:
            f["phase"] = "ground"      # armed but not flown: listed separately, not in phase 2 / 4a
        else:
            f["phase"] = "4a" if (s and s["has_ocs"]) else "2"

    # ── round trips ──
    rtt = []
    for s in sessions:
        for run_id, t in s.get("_runstarts", []):
            cand = [x for x in rs_acks.get(run_id, []) if 0 <= x - t <= RTT_MAX_S]
            rtt.append({"session": s["session"], "phase": s["phase"], "kind": "RunStart (RoboCommand->OCS->UAV->ACK at QGC)",
                        "id": run_id, "sent": dt.datetime.fromtimestamp(t).isoformat(timespec="milliseconds"),
                        "rtt_s": r(min(cand) - t) if cand else None})
        for rid in s.get("_restart_ids", []):
            # request id is HHMMSS in the GUI laptop's local time on the session date
            off = s.get("utc_offset_h") or 0
            loc = dt.datetime(s["_day"].year, s["_day"].month, s["_day"].day, int(rid[:2]), int(rid[2:4]), int(rid[4:]))
            if loc < s["_day"] - dt.timedelta(hours=1):
                loc += dt.timedelta(days=1)            # session ran past midnight
            t = (loc - dt.timedelta(hours=off)).replace(tzinfo=dt.timezone.utc).timestamp()
            cand = [x for x in rst_acks.get(rid, []) if -1 <= x - t <= RTT_MAX_S]
            rtt.append({"session": s["session"], "phase": s["phase"], "kind": "Restart (ground->UAV->ACK at QGC, 1 s resolution)",
                        "id": rid, "sent": dt.datetime.fromtimestamp(t).isoformat(timespec="seconds"),
                        "rtt_s": r(min(cand) - t, 1) if cand else None})

    # ── write CSVs ──
    write_csv("sessions.csv", sessions)
    write_csv("flights.csv", flights)
    write_csv("roundtrip.csv", rtt)

    # ── summary.md ──
    P2 = [s for s in sessions if s["phase"] == "2"]
    P3 = [s for s in sessions if s["phase"] == "3"]
    P4 = [s for s in sessions if s["phase"] == "4a"]
    md = [f"# Communication metrics, phases 2-4\n\nGenerated {dt.datetime.now():%Y-%m-%d %H:%M} from "
          f"{len(sessions)} ground-GUI sessions and {len({f['tlog'] for f in flights})} tlogs with flights.\n"]

    def router_block(rows):
        valid = agg(rows, "router_valid_frames") or 0
        lost = agg(rows, "router_lost_frames") or 0
        dur = agg(rows, "router_duration_s") or 0
        return [
            ("Router time logged (s)", dur),
            ("Frames received / s", r(valid / dur, 2) if dur else None),
            ("Seq-gap loss % (all PX4 traffic, includes onboard rate limiting)",
             r(100.0 * lost / (valid + lost), 1) if valid + lost else None),
            ("Corrupted bytes", agg(rows, "router_bad_bytes")),
            ("5 s intervals with no frames after first contact (includes drone powered off)",
             agg(rows, "router_zero_frame_intervals_while_link_seen")),
            ("Frames via ELRS / WiFi", f"{agg(rows, 'router_elrs_frames')} / {agg(rows, 'router_wifi_frames')}"),
            ("Cross-link duplicates removed", agg(rows, "router_wifi_dup_dropped")),
            ("Uplink switches ELRS<->WiFi", agg(rows, "router_uplink_switches")),
        ]

    def flight_md(fl):
        if not fl:
            return "No flights.\n"
        ft = sum(f["duration_s"] or 0 for f in fl)
        sb = [f["seabird_seq_loss_pct"] for f in fl if f["seabird_seq_loss_pct"] is not None]
        return md_table(["Metric", "Value"], [
            ("Flights (airborne armed segments >= 5 s)", len(fl)),
            ("Total armed time (s)", r(ft, 1)),
            ("UAV messages / s (mean of flights)", r(statistics.mean([f["uav_msgs_per_s"] for f in fl if f["uav_msgs_per_s"]]), 2)),
            ("PX4 seq-gap loss %, median of flights (includes rate limiting)", r(statistics.median([f["px4_seq_loss_pct"] for f in fl if f["px4_seq_loss_pct"] is not None]), 2)),
            ("Seabird status msgs received", sum(f["seabird_msgs"] for f in fl)),
            ("Seabird seq-gap loss % (median of flights)", r(statistics.median(sb), 2) if sb else None),
            ("Position updates / s (median of flights)", r(statistics.median([f["pos_update_hz"] for f in fl if f.get("pos_update_hz") is not None]), 3) if any(f.get("pos_update_hz") is not None for f in fl) else None),
            ("Position update interval, median / max of flights (s)",
             f"{r(statistics.median([f['pos_interval_median_s'] for f in fl if f.get('pos_interval_median_s') is not None]), 3) if any(f.get('pos_interval_median_s') is not None for f in fl) else '-'} / "
             f"{max((f.get('pos_interval_max_s') or 0) for f in fl)}"),
            ("PX4 heartbeat gap max (s)", max((f.get("px4_hb_gap_max_s") or 0) for f in fl)),
            ("Longest silence, any UAV message (s)", max((f.get("any_msg_gap_max_s") or 0) for f in fl)),
        ]) + "\nPer flight:\n\n" + md_table(
            ["tlog", "armed at (UTC)", "dur s", "msgs/s", "pos upd Hz", "pos gap max s", "PX4 loss %", "Seabird loss %", "HB gap max s",
             "OCS HB in flight", "OCS HB gap max s", "competition run"],
            [(f["tlog"], f["armed_at_utc"], f["duration_s"], f["uav_msgs_per_s"], f.get("pos_update_hz"),
              f.get("pos_interval_max_s"), f["px4_seq_loss_pct"],
              f["seabird_seq_loss_pct"], f.get("px4_hb_gap_max_s"), f.get("ocs_hb_inflight_count"),
              f.get("ocs_hb_inflight_gap_max_s"), f.get("competition_run")) for f in fl])

    F2 = [f for f in flights if f["phase"] == "2"]
    F4a = [f for f in flights if f["phase"] == "4a"]
    F4b = [f for f in flights if f["phase"] == "4b"]
    # onboard logs: each pair belongs to the phase of its flight
    def onboard_phase(t0, t1):
        if any(a_ <= t0 <= b_ or a_ <= t1 <= b_ for _l, a_, b_, _p in comp_runs):
            return "4b"
        f = next((f for f in flights if f["_t0"] - 60 <= t0 <= f["_t1"]), None)
        if f:
            return f["phase"]
        s = next((s for s in sessions if s.get("start_epoch") and s["start_epoch"] - 60 <= t0 <= s["end_epoch"]), None)
        return "4a" if (s and s["has_ocs"]) else "2"      # no ground session / no OCS -> UAV -> ground only
    onboard_md = defaultdict(list)
    for ulg, tl in a.onboard or []:
        try:
            part = analyze_onboard(ulg, tl, write_csv, onboard_phase)
            onboard_md[ONBOARD_DATA[-1]["phase"] if ONBOARD_DATA and ONBOARD_DATA[-1]["name"] == ulg.stem else "4b"].extend(part)
        except Exception as e:      # must not lose the tables/CSVs already computed
            import traceback
            traceback.print_exc()
            onboard_md["4b"].append(f"\n### Onboard log vs ground tlog: `{ulg.name}`\n\nFailed: {e}\n")

    md.append("Phase rule: each session and flight counts in exactly one phase. Phase 2 = flight with no OCS running; "
              "phase 3 = bench with the OCS running; phase 4a = flight with the local OCS on the ground laptop; phase 4b = competition flight with the USV team's OCS.\n"
              f"Airborne rule (phases 2 and 4a): median throttle >= {AIRBORNE_THR_PCT} % while relative altitude >= {AIRBORNE_ALT_M} m. "
              "Armed segments that fail it are ground tests, listed in their own section; a ground-GUI session counts as a "
              "flight session only if it contains an airborne segment.\n")

    # Phase 2
    md.append(f"## Phase 2 - flight, UAV -> ground\n\nSessions: {len(P2)}. Flights: {len(F2)}.\n\n" + flight_md(F2))
    md.append("\nRouter, phase 2 flight sessions:\n\n" + md_table(["Metric", "Value"], router_block(P2)))
    md.append("\nGround bridge heartbeat gaps (flight sessions, whole session incl. drone powered off/rebooting): "
              f"{agg(P2, 'g_link_gaps_recovered') or 0} recovered, longest {agg(P2, 'g_link_gap_max_s', max)} s. "
              "In-flight gaps are the 'HB gap max' column above.\n")
    md.extend(onboard_md["2"])

    def ocs_block(rows):
        rs_rel, rs_ack = agg(rows, "g_runstart_relayed") or 0, agg(rows, "g_runstart_acked") or 0
        rq, rqa = agg(rows, "g_restart_requests") or 0, agg(rows, "g_restart_acked") or 0
        hb = [s for s in rows if s.get("o_hb_rate_hz")]
        return [
            ("Status heartbeats to RoboCommand", agg(rows, "o_hb_count")),
            ("Heartbeat rate Hz (median of sessions)", r(statistics.median([s["o_hb_rate_hz"] for s in hb]), 3) if hb else None),
            ("Heartbeat gap p95 / max (s)", f"{agg(rows, 'o_hb_gap_p95_s', max)} / {agg(rows, 'o_hb_gap_max_s', max)}"),
            ("Heartbeat gaps > 2 s", agg(rows, "o_hb_gaps_over_2s")),
            ("Heartbeat gap p95 / max, excluding stale-suppressed periods, OCS restarts and no UAV input (s)",
             f"{agg(rows, 'o_hb_live_gap_p95_s', max)} / {agg(rows, 'o_hb_live_gap_max_s', max)}"),
            ("Heartbeat gaps > 2 s, excluding stale-suppressed periods, OCS restarts and no UAV input",
             agg(rows, "o_hb_live_gaps_over_2s")),
            ("Heartbeats suppressed as stale", agg(rows, "o_stale_suppressed")),
            ("Heartbeats with NaN fields", agg(rows, "o_heartbeats_nan")),
            ("MQTT (re)connects", agg(rows, "o_mqtt_connects")),
            ("RunStart received from RoboCommand", agg(rows, "o_runstarts_received")),
            ("RunStart relayed to UAV / acknowledged", f"{rs_rel} / {rs_ack} ({r(100 * rs_ack / rs_rel, 1) if rs_rel else '-'} %)"),
            ("Restart requests / acknowledged", f"{rq} / {rqa}"),
            ("Geofence uploads / accepted / VALID / FAILED",
             f"{agg(rows, 'g_fence_uploads')} / {agg(rows, 'g_fence_accepted')} / {agg(rows, 'g_fence_valid')} / {agg(rows, 'g_fence_failed')}"),
            ("RunDeclarations sent / blocked", f"{agg(rows, 'o_rundeclarations_sent')} / {agg(rows, 'o_rundeclarations_not_sent')}"),
            ("SafePassage reports forwarded to RoboCommand + USV", agg(rows, "o_safepassage_forwarded")),
            ("Task commands forwarded to USV", agg(rows, "o_usv_commands_forwarded")),
            ("OCS runs (restarts split at > 300 s silence)", agg(rows, "o_hb_runs")),
            ("OCS ERROR lines", agg(rows, "o_errors")),
            ("OCS tracebacks: total / at shutdown (MQTT on_disconnect signature bug)",
             f"{agg(rows, 'o_tracebacks')} / {agg(rows, 'o_tracebacks_at_shutdown')}"),
            ("Broker client connects / disconnects / timeouts",
             f"{agg(rows, 'b_client_connects')} / {agg(rows, 'b_client_disconnects')} / {agg(rows, 'b_client_timeouts')}"),
        ]

    def rtt_block(phase):
        rows = []
        for kind in sorted({x["kind"] for x in rtt}):
            v = sorted(x["rtt_s"] for x in rtt if x["kind"] == kind and x["phase"] == phase and x["rtt_s"] is not None)
            n = sum(1 for x in rtt if x["kind"] == kind and x["phase"] == phase)
            if n:
                rows.append((kind, n, len(v), r(v[0]) if v else None, r(statistics.median(v)) if v else None,
                             r(pct(v, 95)) if v else None, r(v[-1]) if v else None))
        return md_table(["Round trip", "requests", "matched", "min s", "median s", "p95 s", "max s"], rows) if rows else "No matched round trips.\n"

    md.append(f"\n## Phase 3 - bench, UAV -> ground -> OCS/USV\n\nSessions: {len(P3)}.\n\n"
              + md_table(["Metric", "Value"], ocs_block(P3)) + "\n" + rtt_block("3"))
    md.append(f"\n## Phase 4a - flight, UAV -> ground -> local OCS (laptop)\n\nLaptop sessions with the OCS running: {len(P4)}. "
              f"Flights: {len(F4a)}.\n\n"
              + "### Flights\n\n" + flight_md(F4a)
              + "\n### OCS, laptop sessions\n\n" + md_table(["Metric", "Value"], ocs_block(P4)) + "\n" + rtt_block("4a"))
    md.extend(onboard_md["4a"])
    md.append(f"\n## Phase 4b - flight, UAV -> ground -> USV team OCS (competition)\n\nFlights: {len(F4b)}. "
              "OCS columns are n/a where the package has no OCS log for that night.\n\n"
              + "### Flights\n\n" + flight_md(F4b))
    md.extend(pkg_md)                  # competition runs alongside the USV (phase 4b)
    md.extend(onboard_md["4b"])

    FG = [f for f in flights if f["phase"] == "ground"]
    md.append("\n## Armed ground tests (not flown, not in any phase)\n\n"
              f"Segments: {len(FG)}, total armed time {r(sum(f['duration_s'] or 0 for f in FG), 1)} s.\n\n"
              + md_table(["tlog", "armed at (UTC)", "dur s", "max rel alt m", "median throttle while >= 1 m %",
                          "msgs/s", "pos upd Hz", "session"],
                         [(f["tlog"], f["armed_at_utc"], f["duration_s"], f.get("alt_max_m"), f.get("thr_median_aloft_pct"),
                           f["uav_msgs_per_s"], f.get("pos_update_hz"), f.get("session")) for f in FG]))

    md.append("""
## Limitations

- No beacon messages were sent in flight; phases 2, 4a and 4b measure the link and status/command traffic, not beacon delivery.
- The USV's own receipt is not logged here; measurements stop at the OCS output to RoboCommand MQTT / USV guidance topics.
- Over ELRS the UAV rate-limits PX4 telemetry on purpose, so PX4 sequence-gap "loss" mixes intentional drops with radio loss.
  Seabird component messages (191/192) are the better radio-loss indicator.
- Round-trip times compare OCS timestamps (WSL clock) with QGC tlog arrival times (Windows clock); they assume the clocks agree.
  Restart round trips have 1 s resolution (the request id is HHMMSS).
- tlogs exist only while QGC was running; tlogs larger than --max-tlog-mb were skipped: """ + (", ".join(skipped) or "none") + "\n")
    charts = make_charts(out_dir, sessions, flights, rtt)
    if charts:
        md.insert(1, "Charts: " + ", ".join(f"[{c}]({c})" for c in charts) + "\n")
    (out_dir / "summary.md").write_text("\n".join(md), encoding="utf-8")
    print(f"\nWrote {out_dir}")


if __name__ == "__main__":
    main()
