"""Compile the actual Subcode.java against deterministic FTC boundary fixtures."""
from pathlib import Path
import json
import subprocess
import sys
import tempfile

from pedro_host_support import configure

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
SOURCE = ROOT / "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/Subcode.java"
SCRATCH = Path("C:/Users/lenovo/AppData/Local/hermes/cache/scratch")
JDK = Path("E:/Androidstuidio/jbr/bin")


def fixture_self_check():
    SCRATCH.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="ftc-fixtures-", dir=SCRATCH) as temp:
        sources = sorted((HERE / "fixtures").rglob("*.java"))
        built = subprocess.run([str(JDK / "javac.exe"), "-encoding", "UTF-8", "-d", temp,
                                *map(str, sources), str(HERE / "FixtureSelfTest.java")],
                               capture_output=True, text=True, encoding="utf-8", errors="replace")
        if built.returncode:
            return {"name": "fixture-self-check", "ok": False, "error": built.stdout + built.stderr}
        ran = subprocess.run([str(JDK / "java.exe"), "-ea", "-cp", temp, "FixtureSelfTest"],
                             capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=10)
        return {"name": "fixture-self-check", "ok": ran.returncode == 0,
                **({"error": ran.stdout + ran.stderr} if ran.returncode else {})}


def pedro_contract_check():
    SCRATCH.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="ftc-pedro-contract-", dir=SCRATCH) as temp:
        classes = Path(temp) / "classes"
        classes.mkdir()
        sources = sorted((HERE / "fixtures").rglob("*.java"))
        built = subprocess.run([str(JDK / "javac.exe"), "-encoding", "UTF-8", "-d", str(classes),
                                *map(str, sources), str(SOURCE), str(SOURCE.with_name("Shooter.java")),
                                str(HERE / "PedroIntegrationContractTest.java")],
                               capture_output=True, text=True, encoding="utf-8", errors="replace")
        if built.returncode:
            return {"name": "pedro-follower-contract", "ok": False, "error": built.stdout + built.stderr}
        ran = subprocess.run([str(JDK / "java.exe"), "-ea", "-cp", str(classes), "PedroIntegrationContractTest"],
                             capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=60)
        ok = ran.returncode == 0 and "PASS\tactual-Pedro-Follower-executes-MOVE" in ran.stdout
        return {"name": "pedro-follower-contract", "ok": ok,
                **({"error": ran.stdout + ran.stderr} if not ok else {})}


def main():
    configure()
    results = [fixture_self_check(), pedro_contract_check()]
    if not SOURCE.is_file():
        results.append({"name": "production_source_exists", "ok": False,
                        "error": f"Missing production class: {SOURCE}"})
    else:
        source = SOURCE.read_text(encoding="utf-8-sig")
        fixture_sources = sorted((HERE / "fixtures").rglob("*.java"))
        variants = [("unconfigured", float("nan"), float("nan"), float("nan")), ("origin", 0.0, 0.0, 0.0)]
        variants += [(f"heading-{h}", 37.0, -29.0, float(h))
                     for h in (0, 45, 90, 180, 270, 350, 10)]
        variants += [("nan-y", 0.0, float("nan"), 0.0),
                     ("nan-heading", 0.0, 0.0, float("nan")),
                     ("infinite-x", float("inf"), 0.0, 0.0)]
        SCRATCH.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(prefix="ftc-motion-", dir=SCRATCH) as temp:
            temp = Path(temp)
            classes = temp / "classes"
            classes.mkdir()
            copied = temp / "Subcode.java"
            for label, x, y, h in variants:
                copied.write_text(source, encoding="utf-8")
                args = [str(JDK / "javac.exe"), "-encoding", "UTF-8", "-d", str(classes),
                        *map(str, fixture_sources), str(copied), str(SOURCE.with_name("Shooter.java")), str(HERE / "MotionBehaviorTest.java")]
                built = subprocess.run(args, capture_output=True, text=True, encoding="utf-8", errors="replace")
                if built.returncode:
                    results.append({"name": f"{label}/compile", "ok": False,
                                    "error": built.stdout + built.stderr})
                    break
                mode = "invalid" if label in ("unconfigured", "nan-y", "nan-heading", "infinite-x") else "valid"
                ran = subprocess.run([str(JDK / "java.exe"), "-ea", "-cp", str(classes),
                                      "MotionBehaviorTest", mode,
                                      *(str(v).replace('nan', 'NaN').replace('inf', 'Infinity') for v in (x, y, h))],
                                     capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=45)
                parsed = 0
                for line in ran.stdout.splitlines():
                    if line.startswith(("PASS\t", "FAIL\t")):
                        status, name, *error = line.split("\t", 2)
                        results.append({"name": f"{label}/{name}", "ok": status == "PASS",
                                        **({"error": error[0]} if error else {})})
                        parsed += 1
                declared = [int(line.split("\t")[1]) for line in ran.stdout.splitlines() if line.startswith("CASES\t")]
                names = [r["name"] for r in results if r["name"].startswith(label + "/")]
                if declared != [parsed] or len(names) != len(set(names)):
                    results.append({"name": f"{label}/case-count", "ok": False,
                                    "error": f"Declared {declared}; parsed {parsed}; unique {len(set(names))}"})
                if not parsed or ran.returncode:
                    results.append({"name": f"{label}/java-process", "ok": False,
                                    "error": ran.stdout + ran.stderr})
    report = {"total": len(results), "passed": sum(r["ok"] for r in results),
              "failed": sum(not r["ok"] for r in results), "results": results}
    (HERE / "last_results.json").write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    for result in results:
        print(("PASS " if result["ok"] else "FAIL ") + result["name"]
              + (": " + result["error"] if "error" in result else ""))
    print(f"TOTAL {report['total']} | PASS {report['passed']} | FAIL {report['failed']}")
    return bool(report["failed"])


if __name__ == "__main__":
    sys.exit(main())
