#!/usr/bin/env python3
"""One job's test results in words: how many passed, which failed, which were skipped (by name).

usage: ci_report.py <results folder> [--without datasets,ros2,rosbags] [--must-pass <test>]... [--expected <file>]

Reads tests.xml and timing.xml of scripts/ci_tests.sh. Exit status 1 when a file is missing or empty, a test failed
or did not run, a test was skipped that tests/expected_skips.txt does not allow here, or a --must-pass test did not pass,
or a test named in the --expected file (one a line) was not reported.
"""

import argparse
import os
import sys
import xml.etree.ElementTree as ET


def results(path):
    """{test: (status, seconds)}; status passed, failed or skipped."""
    out = {}
    for case in ET.parse(path).getroot().iter("testcase"):
        if case.find("failure") is not None or case.find("error") is not None or case.get("status") == "fail":
            status = "failed"
        elif case.find("skipped") is not None or case.get("status") in ("notrun", "disabled"):
            status = "skipped"
        elif case.get("status") == "run":
            status = "passed"
        else:
            status = "failed"  # not known: never counted as passed
        out[case.get("name")] = (status, float(case.get("time") or 0))
    return out


def allowed(without):
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tests", "expected_skips.txt")
    when = {"always"} | {f"no-{w}" for w in without}
    with open(path) as f:
        rows = [line.split() for line in f if line.strip() and not line.startswith("#")]
    return {name for w, name in rows if w in when}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("folder")
    ap.add_argument("--without", default="")
    ap.add_argument("--must-pass", action="append", default=[])
    ap.add_argument("--expected")
    a = ap.parse_args()
    all_results, problems = {}, []
    for name in ("tests.xml", "timing.xml"):
        try:
            got = results(os.path.join(a.folder, name))
        except (OSError, ET.ParseError) as e:
            problems.append(f"no results in {name}: {e}")
            continue
        if not got:
            problems.append(f"no test in {name}")
        all_results.update(got)
    by = {s: sorted(n for n, (t, _) in all_results.items() if t == s) for s in ("passed", "failed", "skipped")}
    problems += [f"FAILED: {n}" for n in by["failed"]]
    ok = allowed([w for w in a.without.split(",") if w])
    problems += [f"skipped, not expected here: {n}" for n in by["skipped"] if n not in ok]
    problems += [f"must pass here, did not: {n}" for n in a.must_pass if n not in by["passed"]]
    if a.expected:
        with open(a.expected) as f:
            problems += [f"not reported: {n}" for n in sorted(set(f.read().split("\n")) - {""} - set(all_results))]
    print(f"{len(all_results)} tests: {len(by['passed'])} passed, {len(by['failed'])} failed, {len(by['skipped'])} skipped")
    for p in problems:
        print(f"  {p}")
    expected = [n for n in by["skipped"] if n in ok]
    if expected:
        print(f"  skipped as expected: {', '.join(expected)}")
    longest = sorted(all_results.items(), key=lambda x: -x[1][1])[:3]
    print("  longest: " + ", ".join(f"{n} {t:.0f} s" for n, (_, t) in longest))
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
