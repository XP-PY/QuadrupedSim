"""Build reproducible tabular summaries and a self-contained HTML dashboard."""

from collections import Counter, defaultdict
import csv
from html import escape
from itertools import combinations
import json
from statistics import median

from ..configuration import DIRECT_STRATEGIES, MPC_STRATEGIES, canonical_strategy
from .metrics import wilson
from .scoring import aggregate


def write_json(path, data):
    """Publish a complete JSON document atomically."""
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    tmp.replace(path)


def write_rows(path, rows):
    """Preserve heterogeneous stage fields when writing a set of results."""
    keys = list(dict.fromkeys(key for row in rows for key in row))
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=keys)
        writer.writeheader()
        writer.writerows(rows)


def group(rows, key):
    """Group without changing the requested order."""
    groups = defaultdict(list)
    for row in rows:
        groups[row[key]].append(row)
    return groups


def measurements(rows, key):
    """Summarize observed samples only, keeping the denominator next to the median."""
    values = [row[key] for row in rows if row.get(key) is not None]
    return {"n": len(values), "median": median(values) if values else None}


def summarize_job(rows):
    """Separate visibility, planning, release, task completion and physical success."""
    result = aggregate(rows)
    valid = [r for r in rows if r["status"] == "scored"]
    result["wilson_95"] = wilson(result["successes"], len(valid))
    result["coverage"] = len(valid) / len(rows)
    result["physical_failures"] = dict(Counter(r["outcome"] for r in valid if not r["success"]))
    result["unavailable_reasons"] = dict(Counter(r["outcome"] for r in rows if r["status"] != "scored"))
    for key in ("mask_pass", "planned", "motion_completed", "in_bin"):
        observed = [r[key] for r in valid if r.get(key) is not None]
        result[key] = {"hits": sum(observed), "n": len(observed)}
    result["generated"] = sum((r.get("candidates") or 0) > 0 for r in valid)
    result["before_moveit"] = sum(r["outcome"] == "pick_planning" and r.get("planning_attempts") == 0
                                  for r in valid)
    result["review_errors"] = sum("review_error" in r for r in valid)
    result["video_errors"] = sum("video_error" in r for r in valid)
    for key in ("frames", "tracking_valid", "tracking_scored", "stale", "lost", "recovered", "replans",
                "mpc_commands", "direct_actions", "reselection_count"):
        result[key] = sum(r.get(key) or 0 for r in valid)
    keys = ("seconds", "selection_seconds", "seconds_registration", "seconds_generation",
            "seconds_pick_planning", "seconds_approach", "seconds_servo", "seconds_grip", "seconds_lift",
            "seconds_transfer", "seconds_place", "mask_iou", "candidates", "planning_attempts",
            "foreground_rejections", "registration_mm", "registration_deg", "tracking_mm",
            "tracking_deg", "tracking_latency_ms", "joint_path_rad", "closure_tcp_mm", "closure_tcp_deg",
            "replans", "reselection_count", "motion_duration_s")
    result["measurements"] = {key: measurements(valid, key) for key in keys}
    result["success_placement_mm"] = measurements([r for r in valid if r["success"]], "placement_mm")
    result["targets"] = {target: aggregate(items) for target, items in group(rows, "target").items()}
    return result


def paired(rows):
    """Pair unique case IDs within a strategy and scene, excluding missing attempts."""
    groups = defaultdict(dict)
    for row in rows:
        key = (row["scene"], row["strategy"], row["case_id"], row.get("condition", "static"))
        if row["route"] in groups[key]:
            raise ValueError(f"Duplicate case for route {row['route']}.")
        groups[key][row["route"]] = row
    pairs = []
    for (_, _, _, condition), routes in groups.items():
        sample = next(iter(routes.values()))
        pair = {k: sample[k] for k in ("scene", "strategy", "case_id", "target", "layout", "repeat")}
        pair["condition"] = condition
        for route in ("preset", "point2pose"):
            row = routes.get(route, {})
            pair[route] = row["success"] if row.get("status") == "scored" else None
        a, b = pair["preset"], pair["point2pose"]
        if a is None or b is None:
            pair["outcome"] = "unpaired"
        else:
            pair["outcome"] = ("both" if b else "preset_only") if a else ("point2pose_only" if b else "neither")
        pairs.append(pair)
    return pairs


def strategy_pairs(rows):
    """Compare lift and strict outcomes within each route on identical fixtures.

    Single-strategy runs have no comparison. In a paired plan, missing scores
    stay visible as unpaired trials and never become losses for a controller.
    """
    strategies = ("staged_closed_loop", "hybrid_servoing", "full_servoing", "visual_servoing",
                  *MPC_STRATEGIES, *DIRECT_STRATEGIES)
    present = defaultdict(set)
    groups = defaultdict(dict)
    for row in rows:
        strategy = canonical_strategy(row["strategy"])
        if strategy not in strategies:
            continue
        key = (row["scene"], row["route"], row.get("condition", "static"), row["case_id"])
        present[key[:3]].add(strategy)
        if strategy in groups[key]:
            raise ValueError(f"Duplicate case for strategy {strategy}.")
        groups[key][strategy] = row

    pairs = []
    for (scene, route, condition, _), trials in groups.items():
        names = [s for s in strategies if s in present[scene, route, condition]]
        for first, second in combinations(names, 2):
            sample = next(iter(trials.values()))
            pair = {k: sample[k] for k in ("scene", "route", "case_id", "target", "layout", "repeat")}
            pair.update(condition=condition, first_strategy=first, second_strategy=second)
            for side, name in (("first", first), ("second", second)):
                row = trials.get(name, {})
                pair[side + "_outcome"] = row.get("outcome", "missing_result")
                for metric in ("lifted", "success"):
                    pair[side + "_" + metric] = row[metric] if row.get("status") == "scored" else None
            for metric in ("lifted", "success"):
                a, b = pair["first_" + metric], pair["second_" + metric]
                if a is None or b is None:
                    pair[metric] = "unpaired"
                elif a == b:
                    pair[metric] = "both" if a else "neither"
                else:
                    pair[metric] = "first_only" if a else "second_only"
            pairs.append(pair)
    return pairs


def interval_text(summary):
    """Format a descriptive interval for a finite sample."""
    interval = summary["wilson_95"]
    return "—" if interval is None else f"{interval[0]:.1%} – {interval[1]:.1%}"


def ratio(hits, total):
    """Show raw counts, leaving undefined proportions blank."""
    return f"{hits}/{total}" if total else "—"


def table(headers, rows):
    """Format escaped headers and preformatted trusted table cells."""
    thead = "".join(f"<th>{escape(str(h))}</th>" for h in headers)
    body = "".join("<tr>" + "".join(f"<td>{cell}</td>" for cell in row) + "</tr>" for row in rows)
    return f"<div class='scroll'><table><thead><tr>{thead}</tr></thead><tbody>{body}</tbody></table></div>"


def bar(n, total):
    """Render a count bar without a remote charting dependency."""
    width = n * 100 / total if total else 0
    return f"<span class='bar' style='--p:{width:.1f}%'>{ratio(n, total)}</span>"


def page(title):
    """Start an offline report with shared styles for both evaluation modes."""
    return ["""<!doctype html><html lang="en"><meta charset="utf-8">
    <meta name="viewport" content="width=device-width,initial-scale=1">
    <title>Visual grasping | """ + escape(title) + """</title><style>
    body{font:15px/1.55 system-ui;color:#1b303e;background:#f5f7f9;max-width:1400px;margin:3% auto;padding:0 3%}
    h1{letter-spacing:-.03em;margin:0}h2{margin:30px 0 8px}p{color:#506573}
    .scroll{overflow:auto;background:white;border:1px solid #dde6ec;border-radius:9px}
    table{border-collapse:collapse;width:100%;font-variant-numeric:tabular-nums;font-size:14px}
    th,td{text-align:left;padding:9px 10px;border-bottom:1px solid #e4e8ec;white-space:nowrap}
    td span.label{display:block;white-space:normal;min-width:190px;max-width:270px;overflow-wrap:anywhere}
    td span.error{display:block;white-space:normal;min-width:250px;overflow-wrap:anywhere}
    th{background:#203949;color:#fff}tr:hover{background:#f0f6fa}a{color:#146080}
    .bar{display:inline-block;background:linear-gradient(90deg,#96dfc9 var(--p),#edf1f4 var(--p));
    width:84px;border-radius:4px;padding:2px 7px}small{color:#608197}
    .heat{display:block;text-align:center;border-radius:4px;padding:3px}
    input{padding:9px 14px;margin-bottom:12px;width:min(350px,90%);border:1px solid #9cb3c0;border-radius:6px}
    </style><h1>Visual grasping · """ + escape(title) + "</h1>"]


def finish(output, parts, columns, details):
    """Append a searchable, per-case evidence table and write the HTML page."""
    parts += ["<input type='search' id='filter' placeholder='Filter rows by keyword…'>",
              table(columns, details),
              """<script>const input=document.querySelector('#filter');
              const rows=input.nextElementSibling.querySelector('tbody').rows;
              input.oninput=()=>{for(const row of rows)row.hidden=!row.textContent.toLowerCase().includes(
              input.value.toLowerCase())}</script></html>"""]
    (output / "index.html").write_text("\n".join(parts), encoding="utf-8")


def module_dashboard(output, summary, rows):
    """Link segmentation and geometry diagnostics to the corresponding rendered observations."""
    parts = page("Independent module tests")
    generators = [key for key in ("preset", "graspgenx") if any(key in s for s in summary.values())]
    labels = {"preset": "Preset", "graspgenx": "GraspGen-X"}
    names = [labels[g] for g in generators]
    counts = []
    for scene, s in summary.items():
        available = s["selection_available"]
        data = [escape(scene), ratio(available, s["requested"]), bar(s["selection_pass"], available),
                s["outcomes"].get("miss", 0), s["outcomes"].get("highest_score", 0)]
        for key in generators:
            metrics = s.get(key, {})
            data.append(bar(metrics.get("has_feasible_grasp", 0), metrics.get("available", 0)))
        counts.append(data)
    parts += ["<p><a href='modules.csv'>Attempts</a> / <a href='modules.json'>Summary</a></p>",
              table(["Scene", "SAM 3 available", "IoU ≥ 0.5", "Miss", "Multiple (top score)", *names], counts)]
    if generators:
        parts.append("<p>Geometry tests use reference masks and, for presets, known poses. "
                     "Counts above show cases with at least one surviving grasp. Rows below show "
                     "surviving / generated grasps. No planning or physical execution.</p>")
    parts.append("<h2>Observations</h2><p>Green: overlap. Red: excess. Blue: missing pixels.</p>")
    details = []
    for row in rows:
        image = f"{row['scene']}/{row['layout']}/{row['target']}_{row['repeat']:03d}.png"
        link = f"<a href='{escape(image)}'>RGB-D / mask</a>" if (output / image).is_file() else "—"
        values = [escape(row["layout"]), escape(row["target"]), row["repeat"], escape(row["text"]),
                  escape(row.get("selection", "unavailable")),
                  f"{row['mask_iou']:.3f}" if row.get("mask_iou") is not None else "—"]
        for key in generators:
            values.append(f"{row[key + '_feasible']}/{row[key + '_candidates']}"
                          if key + "_feasible" in row else "—")
        errors = " · ".join(escape(str(v)) for k, v in row.items() if k.endswith(("_error", "_reason")))
        details.append([*values, link, errors])
    finish(output, parts, ["Layout", "Target", "Trial", "Prompt", "Selection", "IoU", *names,
                           "Evidence", "Details"], details)


def planning_rows(output, rows):
    """Flatten recorded motion requests without counting them as physical trials.

    Old suites and trials that stopped before planning contribute no segments.
    Keep structured adjustments and state probes as JSON inside their CSV fields.
    """
    segments = []
    for row in rows:
        if row["status"] != "scored":
            continue
        path = output / row["directory"] / "evaluation.json"
        if not path.is_file():
            continue
        task = json.loads(path.read_text(encoding="utf-8")).get("task") or {}
        case = {k: row[k] for k in ("job", "case_id", "layout", "target", "repeat", "directory")}
        for order, request in enumerate(task.get("planning", []), 1):
            values = {k: json.dumps(v) if isinstance(v, (dict, list)) else v for k, v in request.items()}
            segments.append(dict(case, order=order, path_mode=task.get("path_mode"), **values))
    return segments


def motion_pairs(rows):
    """Match static to each moving condition without pooling controllers or scene layouts."""
    groups = defaultdict(dict)
    for row in rows:
        key = (row["scene"], row["route"], row["strategy"], row["case_id"])
        condition = row.get("condition", "static")
        if condition in groups[key]:
            raise ValueError(f"Duplicate motion condition {condition} for {key}.")
        groups[key][condition] = row

    pairs = []
    for trials in groups.values():
        if "static" not in trials:
            continue
        baseline = trials["static"]
        for condition, motion in trials.items():
            if condition == "static":
                continue
            valid = baseline["status"] == motion["status"] == "scored"
            pair = {k: motion[k] for k in ("scene", "layout", "target", "repeat", "case_id", "route", "strategy")}
            pair.update(condition=condition, paired=valid, motion_triggered=motion.get("motion_triggered"),
                        motion_confirmed=motion.get("motion_confirmed"),
                        motion_through_closure=motion.get("motion_through_closure"))
            for label, row in (("static", baseline), ("motion", motion)):
                for field in ("directory", "status", "outcome", "tracking_mm", "tracking_deg", "closure_tcp_mm",
                              "closure_tcp_deg", "replans", "reselection_count", "seconds"):
                    pair[f"{label}_{field}"] = row.get(field)
                for field in ("lifted", "success"):
                    pair[f"{label}_{field}"] = row[field] if row["status"] == "scored" else None
            for metric, field in (("lift", "lifted"), ("strict", "success")):
                pair[metric + "_regression"] = (baseline[field] and not motion[field]) if valid else None
            pairs.append(pair)
    return pairs


def motion_summary(pairs):
    """Compute absolute rate drops in percentage points using only matched, scored pairs."""
    groups = defaultdict(list)
    for pair in pairs:
        groups[f"{pair['route']} / {pair['strategy']} / {pair['condition']}"].append(pair)
    summary = {}
    for label, trials in groups.items():
        valid = [p for p in trials if p["paired"]]
        n = len(valid)
        scores = dict(paired=n, unpaired=len(trials) - n,
                      not_triggered=sum(p["motion_triggered"] is False for p in valid),
                      through_closure=sum(p["motion_through_closure"] is True for p in valid))
        for metric, field in (("lift", "lifted"), ("strict", "success")):
            static = sum(p["static_" + field] for p in valid)
            moving = sum(p["motion_" + field] for p in valid)
            regressions = [p for p in valid if p[metric + "_regression"]]
            scores[metric] = dict(static=static, moving=moving, static_rate=static / n if n else None,
                                  moving_rate=moving / n if n else None,
                                  drop_pp=100 * (static - moving) / n if n else None,
                                  regressions=len(regressions), gains=moving - static + len(regressions),
                                  failures=dict(Counter(p["motion_outcome"] for p in regressions)))
        summary[label] = scores
    return summary


def motion_dashboard(summary):
    """Show paired denominators, net changes, and individual losses independently."""
    cells = []
    for name, scores in summary.items():
        n = scores["paired"]
        for metric in ("lift", "strict"):
            stats = scores[metric]
            drop = f"{stats['drop_pp']:+.1f}" if n else "—"
            cells.append([escape(name), metric, ratio(stats["static"], n), ratio(stats["moving"], n),
                          drop, stats["regressions"], stats["gains"], scores["unpaired"],
                          scores["not_triggered"], scores["through_closure"]])
    return ["<h2>Base motion</h2><p><a href='motion_pairs.csv'>Per-case results and regressions</a>. "
            "Drop = static minus moving in percentage points. Both rates use the same scored pairs. "
            "Pre-motion failures count toward task outcomes but cannot be attributed to sway.</p>",
            table(["Route / controller / motion", "Metric", "Static", "Moving", "Drop (pp)", "Lost", "Gained",
                   "Unpaired", "Never started", "Verified through closure"], [list(map(str, row)) for row in cells])]


def dashboard(output, report, rows):
    """Render heatmaps, stage counts, timing profiles and links to individual trials."""
    names = list(report["jobs"])
    parts = page("Paired trials")
    planning = "<a href='planning.csv'>Motion plans</a> / " if report.get("planning_requests") else ""
    parts.append(f"<p>{escape(report['suite'])} · {len(rows)} scheduled trials · "
                 "<a href='attempts.csv'>Attempts</a> / <a href='pairs.csv'>Pairs</a> / "
                 f"{planning}<a href='report.json'>Full metrics</a></p>")
    top, failures, times, modules = [], [], [], []
    short = {key: f"J{i}" for i, key in enumerate(names, 1)}
    for job, data in report["jobs"].items():
        n = data["attempted"]
        label = short[job]
        bins = data["in_bin"]
        title = f"<span class='label'>{escape(job).replace('_', '_<wbr>')}</span>"
        top.append([label, title, ratio(n, data["requested"]), bar(data["lifted"], n),
                    bar(data["placed"], n), ratio(bins["hits"], bins["n"]), bar(data["successes"], n),
                    interval_text(data), str(data["wrong_picks"]), str(data["disturbances"])])
        for reason, count in data["physical_failures"].items():
            failures.append([label, escape(reason), bar(count, n)])
        m = data["measurements"]
        timing = [label]
        for key in ("selection_seconds", "seconds_registration", "seconds_generation",
                    "seconds_pick_planning", "seconds_approach", "seconds_servo", "seconds_grip", "seconds",):
            item = m[key]
            timing.append(f"{item['median']:.3f} <small>({item['n']})</small>" if item["n"] else "—")
        times.append(timing)
        mask = data["mask_pass"]
        module = [label, bar(mask["hits"], mask["n"]), bar(data["generated"], n),
                  bar(data["planned"]["hits"], data["planned"]["n"])]
        for key in ("registration_mm", "registration_deg", "tracking_mm", "tracking_deg", "tracking_latency_ms"):
            item = m[key]
            module.append(f"{item['median']:.2f} <small>({item['n']})</small>" if item["n"] else "—")
        modules.append(module)
    parts += ["<h2>Physical outcomes</h2>", table(["ID", "Job", "Available", "Lift", "Placed", "In bin",
              "Strict", "95% Wilson", "Wrong lifts", "Other objects moved"], top),
              "<p>Counts use available attempts. Wilson intervals are descriptive only. "
              "Objects in the same scene share a layout. A dash indicates no observations.</p>"]
    if report.get("motion_pairs"):
        parts += motion_dashboard(report["motion_pairs"])
    if report.get("strategy_pairs"):
        decisions = ("both", "first_only", "second_only", "neither", "unpaired")
        comparisons = [
            [escape(key), metric, *(counts.get(k, 0) for k in decisions)]
            for key, scores in report["strategy_pairs"].items()
            for metric, counts in scores.items()
        ]
        parts += ["<h2>Closed-loop strategies</h2><p><a href='strategy_pairs.csv'>Per-case comparison</a></p>",
                  table(["Scene / route / first vs second", "Metric", "Both", "First only", "Second only", "Neither", "Unpaired"],
                        comparisons)]
    parts += ["<h2>Paired routes</h2>", table(["Scene / strategy", "Both", "Preset only", "Online only",
              "Neither", "Unpaired"], [[escape(k), *(v.get(t, 0) for t in ("both", "preset_only",
              "point2pose_only", "neither", "unpaired"))] for k, v in report["pairs"].items()]),
              "<h2>Module diagnostics</h2>", table(["Job", "IoU ≥ 0.5", "Candidates", "Plan", "Reg. mm",
              "Reg. °", "Track mm", "Track °", "Frame age ms"], modules),
              "<p>Pose and timing cells give the median and sample count. Tracking uses relative motion. "
              "Registration measures the absolute object pose.</p>",
              "<h2>Stage time · seconds</h2>", table(["Job", "Selection", "Registration", "Generation",
              "Planning", "Approach", "Servo", "Grip", "Total"], times),
              "<h2>Failure stages</h2>", table(["Job", "Last stage", "Count / available"], failures)]
    for scene, trials in group(rows, "scene").items():
        jobs = list(group(trials, "job"))
        heat = []
        for target, items in group(trials, "target").items():
            cells = [escape(target)]
            for job in jobs:
                valid = [r for r in items if r["job"] == job and r["status"] == "scored"]
                hits = sum(r["success"] for r in valid)
                color = ("#f8d9cb" if not hits else "#f8ecac" if hits < len(valid) else "#a5e4cc") if valid else "#eee"
                cells.append(f"<span class='heat' style='background:{color}'>{ratio(hits, len(valid))}</span>")
            heat.append(cells)
        parts += [f"<h2>{escape(scene)} · strict success</h2>", table(["Target", *[short[j] for j in jobs]], heat)]
    details = []
    for row in rows:
        folder = row["directory"]
        links = []
        for label, path in (("RGB-D / mask", "selection.png"), ("Replay", "replay.mp4"), ("Record", "evaluation.json")):
            if (output / folder / path).exists():
                links.append(f"<a href='{escape(folder)}/{path}'>{label}</a>")
        error = " · ".join(escape(row[k]) for k in ("error", "review_error", "video_error") if row.get(k))
        details.append([short[row["job"]], escape(row["target"]), row["repeat"], escape(row["outcome"]),
                        f"{row['mask_iou']:.3f}" if row.get("mask_iou") is not None else "—",
                        " · ".join(links), f"<span class='error'>{error}</span>"])
    parts += ["<h2>Trial review</h2><p>Mask overlay shows matches in green, false positives in red "
              "and omissions in blue. Replays reconstruct measured poses at up to 120 frames.</p>"]
    finish(output, parts, ["Job", "Target", "Trial", "Outcome", "IoU", "Evidence", "Details"], details)


def publish(output, name, rows):
    """Write paired outcomes, machine-readable measures and the offline report."""
    pairs = paired(rows)
    counts = defaultdict(Counter)
    moving = any(pair["condition"] != "static" for pair in pairs)
    for pair in pairs:
        key = f"{pair['scene']} / {pair['strategy']}"
        if moving:
            key += " / " + pair["condition"]
        counts[key][pair["outcome"]] += 1
    report = {"suite": name, "jobs": {k: summarize_job(v) for k, v in group(rows, "job").items()},
              "pairs": counts}
    write_rows(output / "attempts.csv", rows)
    write_rows(output / "pairs.csv", pairs)
    motions = motion_pairs(rows)
    if motions:
        write_rows(output / "motion_pairs.csv", motions)
        report["motion_pairs"] = motion_summary(motions)
    comparisons = strategy_pairs(rows)
    if comparisons:
        write_rows(output / "strategy_pairs.csv", comparisons)
        summary = {}
        for pair in comparisons:
            key = f"{pair['scene']} / {pair['route']} / {pair['first_strategy']} vs {pair['second_strategy']}"
            if moving:
                key += " / " + pair["condition"]
            scores = summary.setdefault(key, {"lifted": Counter(), "success": Counter()})
            for metric in scores:
                scores[metric][pair[metric]] += 1
        report["strategy_pairs"] = summary
    requests = planning_rows(output, rows)
    report["planning_requests"] = len(requests)
    if requests:
        write_rows(output / "planning.csv", requests)
    write_json(output / "report.json", report)
    dashboard(output, report, rows)
    return report
