"""End-to-end pipeline: optimisation -> master model -> CAD -> plots -> dossier.
Usage:  python run_pipeline.py [optimize|outputs|all]"""
import pickle, sys, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent / "src"))
from common import OUT

RES = OUT / "_results.pkl"


def stage_optimize():
    import optimize
    out = optimize.run()
    with open(RES, "wb") as f:
        pickle.dump(out, f)
    (OUT / "optimization_log.txt").write_text("\n".join(out["log"]), encoding="utf-8")
    return out


def stage_outputs():
    import report
    with open(RES, "rb") as f:
        out = pickle.load(f)
    report.generate(out)


if __name__ == "__main__":
    stage = sys.argv[1] if len(sys.argv) > 1 else "all"
    if stage in ("optimize", "all"):
        stage_optimize()
    if stage in ("outputs", "all"):
        stage_outputs()
