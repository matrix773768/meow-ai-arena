"""Build and run the frozen R7-P0 matrix. Requires Python 3.10+ and GCC."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import os
from pathlib import Path
import subprocess

HERE = Path(__file__).resolve().parent
ENGINE = HERE / "../../workspace/soccer.hpp"
ASTRA = HERE / "../../bots/gpt-6.2-astra/player.cpp"
SUFFIX = ".exe" if os.name == "nt" else ""
EXPERIMENT = HERE / f"r7{SUFFIX}"
PROTOCOL = HERE / f"astra_protocol{SUFFIX}"
ORIGINAL_HASHES = {
    ENGINE: "06350f319523a9fcfbbfbe5aab47f9d03f66c1228feeeb374edb2a873ebf76b1",
    ASTRA: "5f9a980291aea46ab31c6ee48f5f811944b01bb6622eb53afde1ed977b786664",
}


def invoke(args, **kwargs):
    return subprocess.run(args, cwd=HERE, check=True, **kwargs)


def build(compiler):
    flags = [compiler, "-std=c++17", "-O3", "-I", "../../workspace"]
    if os.name == "nt":
        flags += ["-static"]
    invoke([*flags, "-DTRAINING", "experiment.cpp", str(ASTRA), "-o", EXPERIMENT])
    invoke([*flags, str(ASTRA), "-o", PROTOCOL])


def protocol_check(out):
    rows = invoke([EXPERIMENT, "protocol"], capture_output=True, text=True).stdout.splitlines()
    assert len(rows) == 28
    fixtures = []
    independent = []
    for i in range(2):
        fixture = rows[i*14:(i+1)*14]
        assert fixture[6].split()[0] == str(i)
        assert fixture[7].split() == ["77", "1123", "2", "1", str(14+i)]
        assert fixture[8].split() == ["7000", "5150", "471", "123"]
        assert fixture[9].split()[:2] == (["6525", "5150"] if i == 0 else ["9500", "4000"])
        assert fixture[11].split() == ["7000", "4475", "0", "0", "0"]
        answer = invoke([PROTOCOL], input="\n".join(fixture[:13])+"\n", text=True,
                        capture_output=True).stdout.strip()
        assert answer == fixture[13]
        independent.append(answer)
        fixtures.append(fixture)
    # Compare two repeated calls in a persistent independent process.
    for fixture, answer in zip(fixtures, independent):
        request = fixture[:7] + fixture[7:13]*2
        replies = invoke([PROTOCOL], input="\n".join(request)+"\n", text=True,
                         capture_output=True).stdout.splitlines()
        assert replies == [answer, answer]
    (out/"protocol.json").write_text(json.dumps({"fixtures": fixtures, "standalone": independent,
        "repeated_standalone": True}, indent=2)+"\n", encoding="utf-8")


def protocol_replay(out):
    raw = out/"raw"
    rows = [json.loads(line) for line in (raw/"a1_return.jsonl").read_text().splitlines()]
    note = json.loads((out/"protocol.json").read_text())
    checked = 0
    for p, fixture in zip((2,3), note["fixtures"]):
        request = fixture[:7]
        expected = []
        state = rows[0]["initial"]
        msgs = [0]*4
        for row in rows[1:]:
            if "t" not in row:
                continue
            t, ours, theirs, bx, by, vx, vy = state[:7]
            request.append(f"{t} {1200-t} {theirs} {ours} {msgs[p^1]}")
            request.append(f"{12000-bx} {by} {-vx} {vy}")
            for q in (p,p^1,0,1):
                x,y,vx,vy,cd = state[7+q*5:12+q*5]
                request.append(f"{12000-x} {y} {-vx} {vy} {cd}")
            expected.append(" ".join(map(str,row["actions"][p])))
            state = row["next"]
            msgs = [a[-1] for a in row["actions"]]
        actual = invoke([PROTOCOL],input="\n".join(request)+"\n",text=True,
                        capture_output=True).stdout.splitlines()
        assert actual == expected
        checked += len(actual)
    note["independent_sequential_replay_actions_checked"] = checked
    (out/"protocol.json").write_text(json.dumps(note, indent=2)+"\n",encoding="utf-8")


def trace(out, label, *args):
    dest = out / (label + ".jsonl")
    staged = dest.with_suffix(".partial")
    with staged.open("wb") as stream:
        invoke([EXPERIMENT, *map(str,args)], stdout=stream)
    staged.replace(dest)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compiler", default="g++")
    parser.add_argument("--skip-build", action="store_true")
    parser.add_argument("--a-only", action="store_true")
    parser.add_argument("--matrix-only", action="store_true")
    parser.add_argument("--jobs", type=int, default=6)
    parser.add_argument("--out", type=Path, default=HERE/"data")
    args = parser.parse_args()
    if args.a_only and args.matrix_only:
        parser.error("choose at most one stage filter")
    for path, expected in ORIGINAL_HASHES.items():
        assert hashlib.sha256(path.read_bytes()).hexdigest() == expected, path
    if not args.skip_build:
        build(args.compiler)
    out = args.out.resolve()
    raw = out/"raw"
    raw.mkdir(parents=True, exist_ok=True)
    manifest = {
        "engine_and_astra_sha256": {str(p.relative_to(HERE)): h for p,h in ORIGINAL_HASHES.items()},
        "experiment_sha256": {name: hashlib.sha256((HERE/name).read_bytes()).hexdigest()
                              for name in ("experiment.cpp", "relay.hpp", "run.py")},
        "git_head": invoke(["git","rev-parse","HEAD"], capture_output=True, text=True).stdout.strip(),
        "compiler": invoke([args.compiler,"--version"], capture_output=True, text=True).stdout.splitlines()[0],
        "jobs": args.jobs,
        "limits": {"official_match_steps": 1200, "primary_trial_steps": 300,
                   "supplementary_match_steps_remaining": 160, "step_ms_limit": None},
    }
    (out/"manifest.json").write_text(json.dumps(manifest, indent=2)+"\n", encoding="utf-8")
    if not args.matrix_only:
        protocol_check(out)
        trace(raw,"a1_return","Astra4",-1,14)
        trace(raw,"a1_horizontal","AstraShot",-1,14)
        trace(raw,"a1_bank","AstraBank",-1,24)
        protocol_replay(out)
        for x,y in [(-40,0),(-32,-24),(-24,32),(-8,-39),(-8,0),(-8,39),
                    (-7,39),(0,0),(0,-40),(20,30),(40,0)]:
            for d in ("idle","astra"):
                for response in ("press","brake","astra"):
                    trace(raw,f"a2_{x:+03}_{y:+03}_{d}_{response}", "Script4",-1,14,x,y,d,response)
        result=invoke([EXPERIMENT,"certificate"], capture_output=True,text=True)
        (out/"a2_certificate.json").write_text(result.stdout, encoding="utf-8")
        print("P0-A complete", result.stdout.strip(), flush=True)
    if args.a_only:
        return
    def trial(task):
        mode, scene, lead = task
        if lead is None:
            trace(raw,f"{mode}_{scene:03}",mode,scene,300)
        else:
            trace(raw,f"late_{mode}_{lead}",mode,scene,160,lead)
    tasks = [(mode,scene,None) for scene in range(-1,36) for mode in "DBG"]
    tasks += [(mode,-1,lead) for lead in (0,1) for mode in "BG"]
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        for count,_ in enumerate(pool.map(trial,tasks),1):
            if count%12==0 or count==len(tasks):
                print(f"P0-B {count}/{len(tasks)}", flush=True)


if __name__ == "__main__":
    main()
