"""Build, reproduce the P0 controls, and run the frozen P1 experiment matrix."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import gzip
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess

from prepare import BASE, GENERATED, HERE, P0, generate

REPRESENTATIVES = (-1,9,11,14,20,27)
SCORES = {"tie":(0,0), "lead":(1,0), "trail":(0,1)}
EXE = GENERATED / ("r7p1.exe" if os.name=="nt" else "r7p1")


def command(args, **kwargs):
    return subprocess.run(args,cwd=HERE,check=True,**kwargs)


def read_records(path):
    opener = gzip.open if path.suffix==".gz" else open
    with opener(path,"rt",encoding="utf-8") as stream:
        return [json.loads(line) for line in stream]


def compare_p0(actual, mode, scene):
    observed=read_records(actual)
    archived=read_records(P0/"data/raw"/f"{mode}_{scene:03}.jsonl")
    fields=("t","ready","actions","plan","events","next")
    steps=lambda rs: [tuple(r[k] for k in fields) for r in rs if "t" in r]
    assert observed[0]["initial"]==archived[0]["initial"]
    assert steps(observed)==steps(archived), actual


def trial(out, task):
    label,mode,scene,remaining,limit,ours,theirs,variant=task
    raw=out/"raw"
    audit=out/"audit_raw"
    path=raw/f"{label}.jsonl.gz"
    result=command([EXE,mode,str(scene),str(remaining),str(limit),str(ours),str(theirs),variant,
                    str(audit/label)],capture_output=True)
    content=result.stdout.replace(b"\r\n",b"\n")
    temp=path.with_suffix(".partial")
    temp.write_bytes(gzip.compress(content,compresslevel=6,mtime=0))
    temp.replace(path)
    for branch in audit.glob(f"{label}_t*.jsonl"):
        with branch.open("rb") as source, branch.with_suffix(".jsonl.gz").open("wb") as dest:
            with gzip.GzipFile(filename="",fileobj=dest,mode="wb",mtime=0) as compressed:
                shutil.copyfileobj(source,compressed)
        branch.unlink()
    # Every cohort uses the actual P0 frozen starting state, with time and score overwritten.
    with (P0/"data/raw"/f"B_{scene:03}.jsonl").open(encoding="utf-8") as base:
        initial=json.loads(base.readline())
    actual=json.loads(content.split(b"\n",1)[0])
    assert actual["initial"][:3]==[1200-remaining,ours,theirs], label
    assert actual["seed"]==initial["seed"] and actual["initial"][3:]==initial["initial"][3:], label
    return path


def run_phase(out, name, tasks, jobs):
    print(f"{name} 0/{len(tasks)}",flush=True)
    with ThreadPoolExecutor(max_workers=jobs) as pool:
        paths=[]
        for i,path in enumerate(pool.map(lambda task:trial(out,task),tasks),1):
            paths.append(path)
            if i==len(tasks) or i%30==0:
                print(f"{name} {i}/{len(tasks)}",flush=True)
    return paths


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compiler",default="g++")
    parser.add_argument("--jobs",type=int,default=6)
    parser.add_argument("--out",type=Path,default=HERE/"data")
    parser.add_argument("--skip-build",action="store_true")
    parser.add_argument("--stage",choices=("all","diagnostic","matrix"),default="all")
    args=parser.parse_args()
    generate()
    if not args.skip_build:
        flags=["-std=c++17","-O3","-I","../../workspace","-I","build","-DTRAINING"]
        if os.name=="nt":
            flags.append("-static")
        command([args.compiler,*flags,"experiment.cpp","../../bots/gpt-6.2-astra/player.cpp","-o",EXE])
    out=args.out.resolve()
    for directory in ("raw","audit_raw"):
        (out/directory).mkdir(parents=True,exist_ok=True)
    frozen={os.path.relpath(p,HERE).replace(os.sep,"/"): h for p,h in BASE.items()}
    files=("experiment.cpp","prepare.py","run.py","build/relay_p1.hpp","build/support.hpp")
    manifest={"git_head":command(["git","rev-parse","HEAD"],capture_output=True,text=True).stdout.strip(),
              "frozen":frozen,
              "p1_sha256":{name:hashlib.sha256((HERE/name).read_bytes()).hexdigest() for name in files},
              "compiler":command([args.compiler,"--version"],capture_output=True,text=True).stdout.splitlines()[0],
              "jobs":args.jobs,"credible_unknown_margin":65,"threat_weight":470,
              "short_match_remaining":160,"official_match_steps":1200,
              "representatives":REPRESENTATIVES,"score_order":SCORES}
    (out/"manifest.json").write_text(json.dumps(manifest,indent=2)+"\n",encoding="utf-8",newline="\n")

    if args.stage!="matrix":
        cases=[(f"diag_{m}_{v}",m,11,1200,300,0,0,v)
               for m,v in [("G","original"),("D","original"),("B","original"),
                           ("G","coast"),("G","brake"),("G","up"),("G","away"),
                           ("B","b_take_direct"),("B","b_then_d"),("B","b74_fixed")]]
        paths=run_phase(out,"A",cases,args.jobs)
        for mode,path in zip("GDB",paths[:3]):
            compare_p0(path,mode,11)
        print("A | D/B/G-011 match P0 on every action, event, state and plan",flush=True)
    if args.stage=="diagnostic":
        return

    def short(scenes):
        return [(f"short_{score}_{m}_{i:03}",m,i,160,160,*points,"matrix")
                for i in scenes for score,points in SCORES.items() for m in "BTK"]
    run_phase(out,"C1",short(REPRESENTATIVES),args.jobs)
    run_phase(out,"C2",short(i for i in range(-1,36) if i not in REPRESENTATIVES),args.jobs)
    neutral=[(f"neutral_{m}_{i:03}",m,i,1200,300,0,0,"matrix") for i in range(-1,36) for m in "TK"]
    run_phase(out,"C2 neutral",neutral,args.jobs)
    controls=[(f"neutral_B_{i:03}","B",i,1200,300,0,0,"matrix") for i in REPRESENTATIVES]
    for scene,path in zip(REPRESENTATIVES,run_phase(out,"C2 P0 controls",controls,args.jobs)):
        compare_p0(path,"B",scene)
    long=[(f"long_lead_{m}_{i:03}",m,i,1200,1200,1,0,"matrix") for i in REPRESENTATIVES for m in "BTK"]
    run_phase(out,"C3",long,args.jobs)


if __name__=="__main__":
    main()
