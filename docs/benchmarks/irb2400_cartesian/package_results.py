"""Export directly readable TCP series, lossless data archives and a figure PDF."""
import csv
import gzip
import hashlib
import json
from pathlib import Path

import numpy as np
from pypdf import PdfReader, PdfWriter

BASE = Path(__file__).resolve().parent


def plain_or_gzip(path):
    return path if path.exists() else Path(str(path)+".gz")


def main():
    manifest = json.loads((BASE/"manifest.json").read_text(encoding="utf-8"))
    tcp_limits = manifest["limits"]["cartesian"]
    for case in manifest["cases"]:
        for solver in ("project", "toppra"):
            folder = BASE/case["output_dir"]
            raw = np.genfromtxt(plain_or_gzip(folder/(solver+"_trajectory.csv")),
                                delimiter=",", names=True, encoding="utf-8")
            arrays = {stem: np.column_stack([raw[stem+str(i)] for i in range(3)])
                      for stem in ("p", "pu", "puu", "puuu")}
            v, a, j = raw["scalar_v"][:, None], raw["scalar_a"][:, None], raw["scalar_j"][:, None]
            velocity = arrays["pu"]*v
            acceleration = arrays["puu"]*v*v+arrays["pu"]*a
            jerk = arrays["puuu"]*v*v*v+3*arrays["puu"]*v*a+arrays["pu"]*j
            norms = [np.linalg.norm(x, axis=1) for x in (velocity, acceleration, jerk)]
            columns = (["time"]+[s+str(i) for s in ("p", "velocity", "acceleration", "jerk_regular")
                                 for i in range(3)]
                       +["speed_norm", "acceleration_norm", "jerk_regular_norm",
                         "speed_utilization", "acceleration_utilization", "jerk_reference_utilization"])
            values = np.column_stack([raw["time"], arrays["p"], velocity, acceleration, jerk,
                                      *norms, norms[0]/tcp_limits["max_trans_vel"],
                                      norms[1]/tcp_limits["max_trans_acc"],
                                      norms[2]/tcp_limits["jerk_reference"]])
            with gzip.open(folder/(solver+"_tcp_timeseries.csv.gz"), "wt", encoding="utf-8", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(columns)
                writer.writerows(values)
    # Save exact original bytes; verify the archive before removing the plain file.
    index_file = BASE/"archive_checksums.json"
    archives = json.loads(index_file.read_text(encoding="utf-8")) if index_file.exists() else []
    for case in manifest["cases"]:
        folder = BASE/case["output_dir"]
        for path in sorted(folder.glob("*.csv")):
            if path.name in ("timings.csv", "probe_timings.csv"):
                continue
            original = path.read_bytes()
            target = Path(str(path)+".gz")
            target.write_bytes(gzip.compress(original, compresslevel=6, mtime=0))
            if gzip.decompress(target.read_bytes()) != original:
                raise RuntimeError("Lossless compression verification failed: "+str(path))
            archives = [r for r in archives if r["file"] != target.relative_to(BASE).as_posix()]
            archives.append({"file": target.relative_to(BASE).as_posix(),
                             "uncompressed_sha256": hashlib.sha256(original).hexdigest(),
                             "uncompressed_bytes": len(original), "compressed_bytes": target.stat().st_size})
            path.unlink()
    # A single scientific-figure appendix is the PDF deliverable.
    names = ["paths_3d", "joint_utilization", "computation_times"]
    for case in manifest["cases"]:
        names += [case["id"]+"_project_joint_vaj", case["id"]+"_toppra_joint_vaj",
                  case["id"]+"_tcp_vaj"]
    writer = PdfWriter()
    page_index = []
    for name in names:
        path = BASE/"analysis"/(name+".pdf")
        if not path.exists():
            continue
        reader = PdfReader(str(path))
        assert len(reader.pages) == 1, path
        writer.append(reader)
        page_index.append({"page": len(page_index)+1, "figure": name,
                           "png": "analysis/"+name+".png"})
    appendix = BASE/"analysis/IRB2400_figures.pdf"
    if page_index:
        with appendix.open("wb") as stream:
            writer.write(stream)
        assert len(PdfReader(str(appendix)).pages) == len(page_index)
        for name in names:
            (BASE/"analysis"/(name+".pdf")).unlink(missing_ok=True)
        (BASE/"analysis/figure_index.json").write_text(
            json.dumps(page_index, indent=2)+"\n", encoding="utf-8")
    (BASE/"archive_checksums.json").write_text(
        json.dumps(archives, indent=2)+"\n", encoding="utf-8")
    print("Packaged {} raw CSV archives and {} figure pages".format(len(archives), len(page_index)))


if __name__ == "__main__":
    main()
