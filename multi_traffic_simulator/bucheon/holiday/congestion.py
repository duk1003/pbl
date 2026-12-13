"""Summarize simultaneous ITS speed measurements on the 14 study links."""
import csv
import hashlib
from io import StringIO
from pathlib import Path
from statistics import mean
from zipfile import ZipFile

from .observations import ROOT, read
from .signals import save

HERE = Path(__file__).resolve().parent
LINKS = {r["standard_link_ids"]: r for r in read(ROOT / "map/links.csv")}
KM = sum(float(r["length_m"]) for r in LINKS.values()) / 1000
TARGET = "20260923"
CONTROL = "20261130"
DAYS = {
    "20260213": "설 연휴 직전 금요일", "20260216": "설 전날", "20260217": "설날",
    "20260218": "설 다음 날", "20260923": "추석 연휴 직전 수요일",
    "20260924": "추석 전날", "20260925": "추석", "20260926": "추석 다음 날",
    "20260909": "2주 전 수요일", "20260916": "1주 전 수요일", CONTROL: "기존 월요일",
}


def observations():
    metadata = {r["date"]: r for r in read(HERE / "its_sources.csv")}
    with ZipFile(HERE / "its_links.zip") as archive:
        for day in DAYS:
            raw = archive.read(day + ".csv")
            if hashlib.sha256(raw).hexdigest() != metadata[day]["subset_sha256"]:
                raise ValueError(f"File checksum mismatch: {day}")
            data = {}
            for row in csv.DictReader(StringIO(raw.decode("utf-8-sig"))):
                hm, link = row["CREATHM"], row["LINKID"]
                minute = int(hm[:2]) * 60 + int(hm[2:])
                record = data.setdefault(minute, {})
                if (row["CREATDE"] != day or link not in LINKS or link in record
                        or not 0 <= minute < 1440 or minute % 5):
                    raise ValueError(f"Unexpected ITS measurement: {row}")
                speed = float(row["PASNGSPED"] or 0)
                record[link] = 3.6 * float(LINKS[link]["length_m"]) / speed if speed > 0 else None
            yield day, {t: r for t, r in data.items() if r.keys() == LINKS.keys() and all(r.values())}


def window(data, start):
    blocks = [[r for t, r in data.items() if i <= t < i + 30] for i in range(start, start+90, 30)]
    n = [len(b) for b in blocks]
    if min(n) < 1 or sum(n) < 5:
        return None
    seconds = {k: mean(mean(r[k] for r in b) for b in blocks) for k in LINKS}
    return sum(seconds.values()) / KM, seconds, "/".join(map(str, n))


def hm(t):
    return f"{t//60:02d}:{t%60:02d}"


def summarize(out=HERE):
    days = dict(observations())
    baseline = window(days[CONTROL], 450)[0]
    target = window(days[TARGET], 1020)[0]
    summary, windows, detail = [], [], []
    for day, data in days.items():
        periods = {}
        for start in range(360, 22*60 - 89, 30):
            values = window(data, start)
            if values is None:
                continue
            pace, seconds, counts = values
            periods[start] = pace
            windows.append(dict(date=day, start=hm(start), end=hm(start+90), samples=counts,
                                sec_per_km=round(pace, 3), kmh=round(3600 / pace, 3),
                                vs_mon_am_pct=round(100*(pace/baseline-1), 3)))
            if start == 1020:
                for k, v in seconds.items():
                    info = LINKS[k]
                    label = info["from_junction"] + info["to_junction"]
                    ref = window(days[CONTROL], start)[1][k]
                    detail.append(dict(date=day, link=label, road=info["road"], link_id=k,
                                       seconds=round(v, 3), kmh=round(3.6*float(info["length_m"])/v, 3),
                                       change_vs_mon_s=round(v-ref, 3)))
        best = max(periods, key=periods.get)
        common = set(data) & set(days[TARGET])
        paired = [window({t: rows[t] for t in common}, 1020) for rows in (data, days[TARGET])]
        matched = (round(100*(paired[1][0]/paired[0][0]-1), 3) if all(paired) else None)
        summary.append(dict(date=day, label=DAYS[day], valid_windows=len(periods),
                            peak_start=hm(best), peak_end=hm(best+90), peak_s_km=round(periods[best], 3),
                            peak_vs_mon_am_pct=round(100*(periods[best]/baseline-1), 3),
                            at_1700_s_km=round(periods[1020], 3) if 1020 in periods else None,
                            sep23_vs_day_1700_pct=round(100*(target/periods[1020]-1), 3) if 1020 in periods else None,
                            paired_times_1700=sum(1020 <= t < 1110 for t in common), paired_change_pct=matched))
    save(out / "peaks.csv", summary)
    save(out / "windows.csv", windows)
    save(out / "links_1700.csv", detail)


if __name__ == "__main__":
    summarize()
