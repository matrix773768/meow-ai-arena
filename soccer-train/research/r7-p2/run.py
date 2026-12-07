"""Run R7-P2 using only the frozen P0/P1 inputs and the current P2 source."""
import argparse
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor
import csv
import gzip
import hashlib
import json
import os
from pathlib import Path
import subprocess

from prepare import BUILD, HERE, P1, generate

P0=P1.parent/"r7-p0"
EXE=BUILD/("r7p2.exe" if os.name=="nt" else "r7p2")
SIX=(-1,9,11,14,20,27)


def command(args, **kwargs):
    return subprocess.run(args,cwd=HERE,check=True,**kwargs)


def records(path):
    opener=gzip.open if path.suffix==".gz" else open
    with opener(path,"rt",encoding="utf-8") as stream:
        return [json.loads(line) for line in stream]


def compare(observed,expected,through=None):
    keys=("t","ready","actions","plan","events","next")
    steps=lambda rows: [tuple(r[k] for k in keys) for r in rows if "t" in r and
                        (through is None or r["t"]<=through)]
    assert observed[0]["initial"]==expected[0]["initial"]
    assert steps(observed)==steps(expected)


def case(phase,foe,mode,id,left,limit,lead,variant="matrix",roots="-",suffix=None):
    name=suffix or f"{phase}_{foe}_{mode}_{id:03}"
    return name,mode,foe,id,left,limit,lead,variant,roots


def run_cases(out,name,tasks,jobs):
    print(name,len(tasks),flush=True)
    def one(task):
        label,mode,foe,id,left,limit,lead,variant,roots=task
        result=command([EXE,*map(str,task[1:])],stdout=subprocess.PIPE)
        blob=result.stdout.replace(b"\r\n",b"\n")
        dst=out/"raw"/(label+".jsonl.gz")
        tmp=dst.with_suffix(".partial")
        tmp.write_bytes(gzip.compress(blob,compresslevel=6,mtime=0))
        tmp.replace(dst)
        if id<36:
            with (P0/"data/raw"/f"B_{id:03}.jsonl").open(encoding="utf-8") as stream:
                baseline=json.loads(stream.readline())
            first=json.loads(blob.split(b"\n",1)[0])
            assert first["seed"]==baseline["seed"] and first["initial"][3:]==baseline["initial"][3:] and (
                first["initial"][:3]==[1200-left,max(0,lead),max(0,-lead)]), label
        return dst
    result=[]
    with ThreadPoolExecutor(max_workers=jobs) as pool:
        for i,path in enumerate(pool.map(one,tasks),1):
            result.append(path)
            if i%24==0 or i==len(tasks):
                print(name,f"{i}/{len(tasks)}",flush=True)
    return result


def run_a(out,jobs):
    original,retained=run_cases(out,"A1",[
        case("A1","A","K",11,1200,300,0,"a1_base",suffix="a1_original"),
        case("A1","A","L",11,1200,300,0,"a1",suffix="a1_retained"),
    ],jobs)
    raw=P1/"data/raw"
    compare(records(original),records(raw/"diag_B_original.jsonl.gz"))
    compare(records(retained),records(raw/"diag_B_b74_fixed.jsonl.gz"),74)
    fixed=[r for r in records(retained) if r.get("t") in (75,76)]
    historical=[r for r in records(raw/"diag_B_b74_fixed.jsonl.gz") if r.get("t") in (75,76)]
    assert all(a["actions"]==b["actions"] and a["next"]==b["next"] and a["events"]==b["events"]
               for a,b in zip(fixed,historical))
    assert all(not any(e[0]=="touch" for e in r["events"]) for r in fixed)
    roots=defaultdict(list)
    with (P1/"data/exit_searches.csv").open(encoding="utf-8",newline="") as stream:
        for row in csv.DictReader(stream):
            roots[row["trace"]].append(int(row["t"]))
    tasks=[]
    for trace,times in roots.items():
        base=records(raw/(trace+".jsonl.gz"))[0]
        tasks.append(case("root","A","K",base["id"],1200-base["initial"][0],base["limit"],
                          base["lead"],"roots",",".join(map(str,times)),"root_"+trace))
    recovered=run_cases(out,"A3",tasks,jobs)
    n=0
    for path in recovered:
        data=records(path)
        trace=path.name.removeprefix("root_")
        compare(data,records(raw/trace))
        n+=sum("root_t" in r for r in data)
    assert n==32,n
    run_cases(out,"L before lookahead",[
        case("neutral","A","L",i,1200,300,0) for i in range(-1,36)
    ],jobs)


def run_matrix(out,jobs):
    tasks=[]
    for id in range(-1,36):
        for m in "KR":
            tasks.append(case("neutral","A",m,id,1200,300,0))
        for m in "KLR":
            tasks.append(case("shortlead","A",m,id,160,160,1))
    tasks.extend(case("longlead","A",m,i,1200,1200,1) for i in SIX for m in "KLR")
    run_cases(out,"Astra matrix",tasks,jobs)
    for m in "K":
        for cohort,prefix,ids in [("neutral","neutral",range(-1,36)),
                                  ("shortlead","short_lead",range(-1,36)),("longlead","long_lead",SIX)]:
            for i in ids:
                compare(records(out/"raw"/f"{cohort}_A_{m}_{i:03}.jsonl.gz"),
                        records(P1/"data/raw"/f"{prefix}_{m}_{i:03}.jsonl.gz"))
    run_cases(out,"Challenger pilot",[
        case("challenge",f,m,i,1200,300,0) for i in SIX for f in "PH" for m in "KLR"
    ],jobs)
    # Prespecified trigger: any safety/goal difference across controls or opponent types in the six scenes.
    def signature(path):
        rows=records(path)
        break_at=None
        goal=None
        for r in rows:
            if "t" not in r:
                continue
            if break_at is None and (r["ready"]&12 or any(e[0] in ("touch","kick") and e[2]>=2
                                                        for e in r["events"])):
                break_at=r["t"]
            for e in r["events"]:
                if e[0]=="goal":
                    goal=e[2]
        return break_at,goal
    if any(len({signature(out/"raw"/f"{name}_{f}_{m}_{i:03}.jsonl.gz")
                for name,f in (("neutral","A"),("challenge","P"),("challenge","H")) for m in "KLR"})>1
           for i in SIX):
        run_cases(out,"Challenger expansion",[
            case("challenge",f,m,i,1200,300,0) for i in range(-1,36) if i not in SIX
            for f in "PH" for m in "KLR"
        ],jobs)
    run_cases(out,"Independent confirmation",[
        case("confirm",f,m,i,1200,300,0) for i in range(36,60) for f in "APH" for m in "KLR"
    ],jobs)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compiler",default="g++")
    parser.add_argument("--jobs",type=int,default=6)
    parser.add_argument("--out",type=Path,default=HERE/"data")
    parser.add_argument("--skip-build",action="store_true")
    parser.add_argument("--stage",choices=("a","matrix","all"),default="all")
    args=parser.parse_args()
    generate()
    if not args.skip_build:
        flags=["-std=c++17","-O3","-I","../../workspace","-I","build","-DTRAINING"]
        if os.name=="nt": flags.append("-static")
        command([args.compiler,*flags,"experiment.cpp","../../bots/gpt-6.2-astra/player.cpp","-o",EXE])
    out=args.out.resolve()
    (out/"raw").mkdir(parents=True,exist_ok=True)
    names=[path for mask in ("*.cpp","*.hpp","*.py","build/*.hpp") for path in sorted(HERE.glob(mask))]
    manifest=dict(head=command(["git","rev-parse","HEAD"],capture_output=True,text=True).stdout.strip(),
                  frozen_P1=json.loads((P1/"data/manifest.json").read_text("utf-8")),
                  sha256={str(p.relative_to(HERE)):hashlib.sha256(p.read_bytes()).hexdigest() for p in names},
                  compiler=command([args.compiler,"--version"],capture_output=True,text=True).stdout.splitlines()[0],
                  jobs=args.jobs,representatives=SIX,confirmation_seeds=[261207900+128*i for i in range(24)])
    (out/"manifest.json").write_text(json.dumps(manifest,indent=2)+"\n",encoding="utf-8",newline="\n")
    if args.stage!="matrix": run_a(out,args.jobs)
    if args.stage!="a": run_matrix(out,args.jobs)


if __name__=="__main__":
    main()
