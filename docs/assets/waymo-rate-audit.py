"""Audit published aggregate rates; does not reconstruct crashes or benchmarks.

Usage: python3 waymo-rate-audit.py CSV1.csv CSV3.csv
Inputs: Waymo Safety Impact Data Hub, through March 2026, 2022 benchmark.
"""
import csv
import json
import math
import sys


def read_csv(path):
    with open(path, encoding="utf-8-sig", newline="") as source:
        return list(csv.DictReader(source))


miles, counts = map(read_csv, sys.argv[1:3])
location = "All Locations (mileage blended)"
total_rows = [r for r in miles if r["County Name"] == location]
assert len(total_rows) == 1
total = float(total_rows[0]["Waymo RO Miles (Millions)"])
assert total > 0
county_names = {"San Francisco", "San Mateo", "Santa Clara", "DeKalb",
                "Fulton", "Travis", "Los Angeles", "Maricopa"}
county_rows = [r for r in miles if r["County Name"] in county_names]
assert len(county_rows) == len(county_names)
county_sum = sum(float(r["Waymo RO Miles (Millions)"]) for r in county_rows)
assert math.isclose(county_sum, total, abs_tol=0.001)
selected = {"Any-injury-reported", "Any-injury-reported (non-Dynamic)",
            "Any-injury-reported (Observed, Dynamic)", "Any Airbag Deployment",
            "Suspected Serious Injury+"}
rows = [r for r in counts if r["County Name"] == location
        and r["Grouping Type"] == "All Crashes"
        and r["Conflict Partner Type Group"] == "All Crashes"
        and r["Benchmark Comparison"] in selected]
assert len(rows) == len(selected)
assert {r["Benchmark Comparison"] for r in rows} == selected
result = []
for row in rows:
    count = int(row["Waymo Count"])
    rate_from_rounded_miles = count / total
    rate = float(row["Waymo IPMM"])
    benchmark = float(row["Benchmark IPMM"])
    reduction = 1 - rate / benchmark
    # CSV1 reports millions to three decimals: the rounding interval is 500 miles.
    assert count / (total + 0.0005) <= rate <= count / (total - 0.0005)
    # The CSV stores a negative percentage change, not a positive reduction.
    assert math.isclose(reduction, -float(row["Waymo Percent Reduction"]), rel_tol=1e-10)
    result.append({"comparison": row["Benchmark Comparison"],
                   "count": count, "rate_per_million": rate,
                   "rate_from_rounded_miles": rate_from_rounded_miles,
                   "benchmark_rate": benchmark, "reduction_percent": reduction * 100,
                   "published_rate_ratio_ci_95": [float(row["Waymo Rate Ratio CI Lower"]),
                                                  float(row["Waymo Rate Ratio CI Upper"])]})
print(json.dumps({"scope": "aggregate arithmetic only; mileage checked within rounding interval; CI copied, not recomputed",
                  "data_end": "2026-03", "benchmark_year": 2022,
                  "miles_millions": total, "county_sum_millions": county_sum,
                  "results": result}, ensure_ascii=False, indent=2))
