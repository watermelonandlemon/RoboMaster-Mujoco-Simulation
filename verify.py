"""Validate the v5.0 public tables offline. Requires Python 3.9+ and no packages."""
import csv
import hashlib
import json
import math
import sys
from collections import Counter, defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parent
FILES = {"schema.json", "data/train.csv", "data/validation.csv",
         "data/scenarios.csv", "data/ticks.csv"}
# families, scenarios, ticks, valid samples, continuous segments, zero labels
EXPECTED = {"train": (64, 1024, 15375, 8376, 2661, 699),
            "validation": (8, 128, 1927, 1095, 330, 98)}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def check_hashes():
    seen = set()
    for line in (ROOT / "SHA256SUMS").read_text(encoding="utf-8").splitlines():
        digest, name = line.split("  ", 1)
        require(name in FILES and name not in seen, f"unexpected entry: {name}")
        seen.add(name)
        actual = hashlib.sha256((ROOT / name).read_bytes()).hexdigest()
        require(actual == digest, f"SHA-256 mismatch: {name}")
    require(seen == FILES, "incomplete checksum list")


def rows(name, columns):
    with (ROOT / "data" / name).open(encoding="utf-8", newline="") as stream:
        reader = csv.DictReader(stream, strict=True)
        require(reader.fieldnames == columns, f"unexpected header: {name}")
        for n, row in enumerate(reader, 2):
            require(None not in row and None not in row.values(), f"{name}:{n} row width")
            yield row


def main():
    check_hashes()
    schema = json.loads((ROOT / "schema.json").read_text(encoding="utf-8"))
    features, labels = schema["features"], schema["labels"]
    header = schema["metadata"] + features + labels
    require(len(features) == 24 and len(labels) == 6 and len(header) == len(set(header)),
            "invalid sample schema")

    scenarios, family_split = {}, {}
    family_size = Counter()
    for s in rows("scenarios.csv", schema["scenario_columns"]):
        key, family, split = s["scenario_id"], s["family_id"], s["split"]
        require(key not in scenarios and split in EXPECTED, f"{key}: duplicate or split")
        require(key.rsplit("-", 1)[0] == family, f"{key}: family name")
        require(family_split.setdefault(family, split) == split, f"{family}: split overlap")
        family_size[family] += 1
        scenarios[key] = s
    require(set(family_size.values()) == {16}, "unexpected family sizes")

    timeline = defaultdict(list)
    for t in rows("ticks.csv", schema["tick_columns"]):
        key = t["scenario_id"]
        ticks = timeline[key]
        n = len(ticks)
        require(scenarios[key]["split"] == t["split"], f"{key}: split mismatch")
        require(int(t["control_tick"]) == n and int(t["episode_frame"]) == 3 * n,
                f"{key}: tick or frame gap at {n}")
        time = float(t["sim_time_s"])
        require(math.isfinite(time) and (not ticks or time > float(ticks[-1]["sim_time_s"])),
                f"{key}: invalid time at {n}")
        require(all(t[c] in ("0", "1") for c in ("tracking", "label_valid", "prev_valid",
                                                  "reset_executed")), f"{key}: flags")
        require(t["tracking"] == t["label_valid"], f"{key}: tracking mismatch")
        ticks.append(t)
    require(set(timeline) == set(scenarios), "missing scenarios")

    for split, expected in EXPECTED.items():
        samples = {}
        zero = 0
        for row in rows(split + ".csv", header):
            pair = row["scenario_id"], int(row["control_tick"])
            require(pair not in samples and scenarios[pair[0]]["split"] == split,
                    f"{pair}: duplicate or wrong split")
            require(all(math.isfinite(float(row[c])) for c in features + labels),
                    f"{pair}: invalid value")
            require(all(float(row[c]) == 0 for c in labels[3:]), f"{pair}: nonzero torque")
            zero += all(float(row[c]) == 0 for c in labels)
            samples[pair] = row

        tick_count = valid_count = segments = 0
        group = [k for k, s in scenarios.items() if s["split"] == split]
        for key in group:
            n_valid = segment = 0
            prev_tracked = False
            for n, t in enumerate(timeline[key]):
                tracked = t["tracking"] == "1"
                if tracked and not prev_tracked:
                    segment += 1
                prev_tracked = tracked
                require(t["segment_id"] == (str(segment) if tracked else ""),
                        f"{key}: segment at {n}")
                row = samples.get((key, n))
                require((row is not None) == tracked, f"{key}: label coverage at {n}")
                if tracked:
                    n_valid += 1
                    require(all(row[c] == t[c] for c in schema["metadata"]),
                            f"{key}: sample metadata at {n}")
            s = scenarios[key]
            observed = len(timeline[key]), n_valid, segment
            require(n_valid > 0 and observed == (int(s["control_ticks"]), int(s["valid_rows"]),
                                                int(s["segments"])), f"{key}: index counts")
            tick_count += observed[0]
            valid_count += n_valid
            segments += segment
        require(valid_count == len(samples), f"{split}: extra samples")
        families = sum(v == split for v in family_split.values())
        stats = families, len(group), tick_count, valid_count, segments, zero
        require(stats == expected, f"{split}: unexpected counts {stats}")
        print(f"{split}: {families} families, {len(group)} scenarios, {tick_count} ticks, "
              f"{valid_count} samples, {segments} segments, {zero} zero labels")
    print("PASS: checksums, splits, scenario index, timeline and sample integrity")


if __name__ == "__main__":
    try:
        main()
    except (OSError, KeyError, ValueError, csv.Error) as error:
        sys.exit(f"FAIL: {error}")
