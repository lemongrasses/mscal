"""Sealed records that were changed after sealing must not be presented as valid (synthetic evidence).

A record carries the hash of its own content. The question this test asks is not whether a command
survives damaged data, but whether damaged data is ever presented as valid: the finding would be a
changed record that still reads as Adopted or passed, or an export that vouches for it. Reading and
listing stay possible throughout -- a damaged record must not disappear either.

usage: test_tampered_records.py <path to mscal>
"""

import json
import os
import sys

from mscal_e2e import SKIP, Cli, check, slot_of

try:
    import cv2  # noqa: F401  (used by the renderer imported below)
    import numpy as np  # noqa: F401
except ImportError:
    print("python3 OpenCV not available; skipping")
    sys.exit(SKIP)

from test_cli_synthetic import COLS, ROWS, SQ, render


def rewrite(path, change):
    """Change one value of a JSON record, leaving the content hash it carries as it was."""
    with open(path) as f:
        doc = json.load(f)
    before = json.dumps(doc, indent=1)
    change(doc)
    with open(path, "w") as f:
        json.dump(doc, f, indent=1)
    return before


def restore(path, text):
    with open(path, "w") as f:
        f.write(text)


def adopted(cli):
    """(state line of the Active slot, whole status text)."""
    out = cli("status")
    for line in out.splitlines():
        if line.strip().startswith("state "):
            return line.strip()[len("state "):], out
    raise AssertionError(f"no state line in status:\n{out}")


def main():
    cli = Cli(sys.argv[1], "tampered")
    try:
        images = os.path.join(cli.root, "images")
        os.makedirs(images)
        render(images)
        cli("init", cli.ws, "--name", "tampered")
        cli("sensor", "add", "cam0", "--role", "camera")
        cli("dataset", "import", images, "--reader", "image_folder", "--bind", "images=cam0")
        target = json.dumps({"type": "checkerboard", "rows": ROWS, "cols": COLS, "square_size_m": SQ})
        cli("task", "create", "--sensor", "cam0", "--dataset", "latest", "--set", f"target={target}",
            "--set", "max_detect_frames=0")
        cli("run", "latest")
        run = cli.latest_run()
        check(run["status"] == "succeeded", run.get("message", ""))
        cli("validate", "latest")
        cli("adopt", "latest", "--yes")
        slot = slot_of(cli)
        run_json = os.path.join(cli.run_dir(run["id"]), "run.json")

        # Baseline: untouched, this is a formal export.
        state, _ = adopted(cli)
        check(state == "Adopted", f"baseline state {state!r}")
        base_dir = os.path.join(cli.root, "export_base")
        check(cli("export", "--slot", slot, "--out", base_dir).startswith("formal export"), "baseline export")

        # 1. A result value changed inside the sealed run.
        before = rewrite(run_json, lambda d: d["result"]["intrinsics"].update(fx=9999.0, cx=1.0))
        state, status = adopted(cli)
        check(state == "Not valid — a sealed record has been changed", f"state after tampering: {state!r}")
        check("changed since it was sealed" in status, status)
        check(run["id"] in cli("history"), "a damaged run must stay listed by history")
        check(run["id"] in cli("status"), "a damaged run must stay named by status")

        p = cli.raw("export", "--slot", slot, "--out", os.path.join(cli.root, "export_tampered"), expect=0)
        check(p.stdout.startswith("DIAGNOSTIC"), p.stdout)
        check("changed since it was sealed" in p.stdout, p.stdout)
        exported = os.path.join(cli.root, "export_tampered", "calibration.json")
        with open(exported) as f:
            doc = json.load(f)
        check(doc["status"] != "formal", f"a changed run must not export as formal: {doc['status']}")

        # Adoption vouches for the records, so it refuses them by name.
        p = cli.raw("adopt", adopted(cli)[1].split("(validation ", 1)[1].split(",", 1)[0], "--yes", expect=1)
        check("changed since it was sealed" in (p.stdout + p.stderr), p.stdout + p.stderr)

        p = cli.raw("validate", "latest", expect=1)
        check("store.seal" in p.stderr and "changed since it was sealed" in p.stderr, p.stderr)
        check("sealed record is never repaired" in p.stderr, p.stderr)
        # An exploratory validation is a look, not a statement, so it is still allowed on a damaged
        # run: here it reports the changed value as a failure (exit 3 = outcome not passed), and it
        # is refused by the seal check nowhere.
        p = cli.raw("validate", "latest", "--exploratory", expect=3)
        check(": failed" in p.stdout.splitlines()[0], p.stdout.splitlines()[0])
        check("store.seal" not in p.stderr, p.stderr)

        restore(run_json, before)
        state, _ = adopted(cli)
        check(state == "Adopted", f"state after restoring the file {state!r}")  # content, not mtime

        # 2. An artifact of the run changed; run.json itself untouched.
        art = run["artifacts"][0]["path"]
        art_path = os.path.join(cli.run_dir(run["id"]), art)
        with open(art_path, "rb") as f:
            art_before = f.read()
        with open(art_path, "ab") as f:
            f.write(b" ")
        state, status = adopted(cli)
        check(state == "Not valid — a sealed record has been changed", f"artifact state {state!r}")
        check(art in status, status)
        out = cli("export", "--slot", slot, "--out", os.path.join(cli.root, "export_art"))
        check(out.startswith("DIAGNOSTIC"), out)
        with open(art_path, "wb") as f:
            f.write(art_before)
        state, _ = adopted(cli)
        check(state == "Adopted", f"state after restoring the artifact {state!r}")

        # 3. The validation that vouches for the run says passed when its file was changed.
        val_id = adopted(cli)[1].split("(validation ", 1)[1].split(",", 1)[0]
        val_json = os.path.join(cli.ws, "validations", val_id + ".json")
        check(os.path.exists(val_json), val_json)
        before = rewrite(val_json, lambda d: d.update(outcome="passed", notes="forced"))
        state, status = adopted(cli)
        check(state == "Not valid — a sealed record has been changed", f"validation state {state!r}")
        out = cli("export", "--slot", slot, "--out", os.path.join(cli.root, "export_val"))
        check(out.startswith("DIAGNOSTIC"), out)
        restore(val_json, before)
        state, _ = adopted(cli)
        check(state == "Adopted", f"state after restoring the validation {state!r}")

        # 3b. The hash blanked and a value changed: the one edit the hash itself cannot catch, so a
        # sealed record that carries no hash at all must be a problem in its own right.
        before = rewrite(run_json, lambda d: (d.update(content_sha256=""),
                                              d["result"]["intrinsics"].update(fx=9999.0)))
        state, status = adopted(cli)
        check(state.startswith("Not valid"), f"state with the hash blanked: {state!r}")
        check("carries no content hash" in status, status)
        out = cli("export", "--slot", slot, "--out", os.path.join(cli.root, "export_nohash"))
        check(out.startswith("DIAGNOSTIC"), out)
        restore(run_json, before)
        check(adopted(cli)[0] == "Adopted", "state after restoring the hash")

        # 4. A record this build cannot read at all must not simply be absent from the lists.
        with open(run_json) as f:
            good = f.read()
        with open(run_json, "w") as f:
            f.write(good[: len(good) // 2])  # truncated, as an interrupted copy would leave it
        p = cli.raw("history")  # a read command still works
        check(run["id"] not in p.stdout, "a record that cannot be read cannot be listed")
        check("could not be read" in p.stderr and "run.json" in p.stderr, p.stderr)
        p = cli.raw("workflow")
        check("could not be read" in p.stdout, p.stdout)
        p = cli.raw("status")
        check("unreadable" in p.stdout, p.stdout)          # the Active slot says its records are gone
        check("could not be read" in p.stderr, p.stderr)   # and the file is named

        # A run nothing points at: status reads the Active records by id and would never look at this
        # one, so the note has to come from reading the record directories, not from what was listed.
        restore(run_json, good)
        cli("run", "latest")
        other = cli.latest_run()
        check(other["id"] != run["id"], "a second run")
        other_json = os.path.join(cli.run_dir(other["id"]), "run.json")
        with open(other_json) as f:
            other_good = f.read()
        with open(other_json, "w") as f:
            f.write(other_good[: len(other_good) // 2])
        p = cli.raw("status")
        check(adopted(cli)[0] == "Adopted", "the Active result is untouched by a damaged other run")
        check("could not be read" in p.stderr and other["id"] in p.stderr, p.stderr)
        restore(other_json, other_good)
        check(cli.raw("status").stderr.find("could not be read") == -1, "no note once it is readable again")

        with open(run_json, "w") as f:
            f.write(good[: len(good) // 2])

        # The same file written by a newer mscal: the note must say so, not call it corrupt.
        with open(run_json, "w") as f:
            f.write(good.replace('"schema": "mscal.run.v2"', '"schema": "mscal.run.v99"', 1))
        p = cli.raw("history")
        check("newer mscal" in p.stderr, p.stderr)
        check("mscal.run.v99" in p.stderr, p.stderr)

        restore(run_json, good)
        state, _ = adopted(cli)
        check(state == "Adopted", f"state after restoring the run {state!r}")

        print("e2e_tampered_records: OK")
        return 0
    finally:
        cli.cleanup()


if __name__ == "__main__":
    sys.exit(main())
