"""Collect the selected BCITS window. Default to the original public form.

Set BCITS_API_KEY and use --api for the separate official API over verified HTTPS.
Raw data are cached per site. Keys and unsuccessful response bodies are never saved.
"""
import argparse
from datetime import datetime, timedelta
import hashlib
import json
import os
from pathlib import Path
import time
from urllib.error import HTTPError
from urllib.parse import urlencode
from urllib.request import Request, HTTPRedirectHandler, build_opener

from .observations import JUNCTIONS, site_of
from .signals import HOLIDAY, save

END = HOLIDAY + timedelta(minutes=90) - timedelta(seconds=1)
KINDS = {1: "intersection", 3: "queue/prst", 4: "queue/cycl"}


class NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        return None


def request_for(category, site, api, key=None):
    if api:
        payload = dict(lang="ko", nodeIdList=[site], startDtm=str(HOLIDAY), endDtm=str(END))
        if category == 1:
            payload["sttcTypCd"] = "030"
        url = "https://api.bcits.go.kr/api/v1/traffic/" + KINDS[category]
        return Request(url, data=json.dumps(payload).encode(),
                       headers={"X-API-KEY": key, "Content-Type": "application/json"})
    payload = dict(spotId=site, sttcStrtDtm=str(HOLIDAY), sttcEndDtm=str(END))
    if category == 1:
        payload["sttcTypCd"] = "030"
    url = f"http://data.bcits.go.kr/category/readCategory{category}DataList"
    return Request(url, data=urlencode(payload).encode(), headers={"User-Agent": "UrbanGridResearch/1.0"})


def validate(raw, category, site):
    obj = json.loads(raw)
    rows = obj.get("data")
    field = {1: "straightTrfQnty", 3: "prstNo", 4: "cyclNo"}[category]
    if obj.get("success") is not True or not isinstance(rows, list) or not rows:
        raise ValueError("no successful data")
    if int(obj.get("totalCount", len(rows))) != len(rows):
        raise ValueError("truncated response")
    for r in rows:
        if (site_of(r) != site or not HOLIDAY <= datetime.fromisoformat(r["totDtm"]) <= END
                or field not in r or category == 4 and "prstNo" in r):
            raise ValueError("unexpected date, site or data type")
    return len(rows)


def collect(out, api=False, standard=False):
    out.mkdir(exist_ok=True, parents=True)
    log = []
    client = build_opener(NoRedirect)
    for category, kind in KINDS.items():
        key = None
        if api:
            key = os.getenv("BCITS_API_KEY_" + str(category)) or os.getenv("BCITS_API_KEY")
            if not key:
                raise ValueError(f"Missing BCITS_API_KEY for category {category}")
        for junction in JUNCTIONS:
            site = junction["id"]
            node = junction["standard_node" if standard else "node_id"]
            request = request_for(category, node, api, key)
            path = out / f"{site}_{category}.json"
            item = dict(site=site, node=node, category=category, url=request.full_url,
                        start=str(HOLIDAY), end=str(END), status="", rows="", sha256="")
            log.append(item)
            try:
                if path.exists():
                    raw = path.read_bytes()
                    item["status"] = "cached"
                else:
                    with client.open(request, timeout=30) as response:
                        raw = response.read()
                    item["status"] = "ok"
                    time.sleep(0.3)
                item["rows"] = validate(raw, category, site)
                item["sha256"] = hashlib.sha256(raw).hexdigest()
                if not path.exists():
                    path.write_bytes(raw)
            except HTTPError as exc:
                item["status"] = f"HTTP {exc.code}"
            except (OSError, ValueError, KeyError, TypeError) as exc:
                item["status"] = type(exc).__name__
            print(site, kind, item["status"], item["rows"], flush=True)
            if item["status"] in ("HTTP 401", "HTTP 403", "HTTP 404", "HTTP 429", "URLError"):
                break
    save(out / "requests.csv", log)
    return sum(r["status"] in ("ok", "cached") for r in log)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--api", action="store_true")
    parser.add_argument("--standard-ids", action="store_true", help="use national standard node IDs for the API")
    args = parser.parse_args()
    if args.standard_ids and not args.api:
        parser.error("--standard-ids requires --api")
    if collect(args.out, args.api, args.standard_ids) != 18:
        raise SystemExit("Incomplete data. See requests.csv. Missing observations must not be filled with zeros.")
