"""Shared readers for Bucheon data exports. Times are naive KST."""
import csv
import json
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]


def read(*paths):
    rows = []
    for path in paths:
        with path.open(encoding="utf-8-sig", newline="") as f:
            if path.suffix.lower() == ".json":
                obj = json.load(f)
                if obj.get("success") is not True or not isinstance(obj.get("data"), list):
                    raise ValueError(f"Expected successful BCITS response: {path}")
                values = obj["data"]
                if int(obj.get("totalCount", len(values))) != len(values):
                    raise ValueError(f"Incomplete response: {path}")
                rows.extend(values)
            else:
                rows.extend(csv.DictReader(f))
    return rows


JUNCTIONS = read(ROOT / "map/junctions.csv")
SITES = {r["id"]: r["node_id"] for r in JUNCTIONS}
IDS = {r[k]: r["id"] for r in JUNCTIONS for k in ("node_id", "standard_node")}


def site_of(row):
    return IDS[str(row["nodeId"])]


def arm_of(row):
    match = re.search(r"([북동남서])\s*\(", row["acsrNm"])
    if not match:
        raise ValueError(f"Unknown approach: {row['acsrNm']}")
    return "NESW"["북동남서".index(match[1])]
