"""Analyze frozen P1 traces by initial-scene pair and verify the exit audits."""
import argparse
import csv
import importlib.util
import math
from pathlib import Path
from statistics import mean, median

from run import HERE, P0, REPRESENTATIVES, read_records

spec=importlib.util.spec_from_file_location("p0_analyze",P0/"analyze.py")
p0=importlib.util.module_from_spec(spec)
spec.loader.exec_module(p0)
HORIZONS=(30,100,160,300,1200)
WINDOWS=((0,30),(30,100),(100,160),(160,300),(300,600),(600,1200))


def save_table(path, rows, fields=None):
    if fields is None:
        fields=list(rows[0])
    with path.open("w",encoding="utf-8",newline="") as stream:
        writer=csv.DictWriter(stream,fieldnames=fields,lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def event_trace(path):
    records=read_records(path)
    return records[0],[r for r in records[1:] if "t" in r],[r for r in records[1:] if "t" not in r]


def moment(state, row):
    flags=p0.role_flags(state,row["actions"])
    sole=[i for i,f in enumerate(flags) if f["press"]]
    return dict(nearest=min(p0.distance(state,p) for p in (2,3)),
                dual=int(len(sole)==2), cover=int(any(f["cover"] for f in flags)),
                brake=int(any(f["brake"] for f in flags)), retreat=int(any(f["retreat"] for f in flags)),
                sole=sole[0] if len(sole)==1 else None)


def behavior(trace):
    hdr,rows,_=trace
    state=hdr["initial"]
    samples=[]
    for row in rows:
        samples.append(moment(state,row))
        state=row["next"]
    return samples


def active_releases(rows):
    return [r for r in rows if r["plan"][5] and any(e[0]=="kick" and e[2]<2 for e in r["events"])]


def summarize(name, trace, phase, condition):
    hdr,rows,_=trace
    metrics,legs=p0.summarize(name,hdr,rows)
    metrics.update(phase=phase,condition=condition,limit=hdr["limit"])
    for h in HORIZONS:
        if h>hdr["limit"]:
            metrics[f"safe_{h}"]=None
            metrics[f"combined_{h}"]=None
        else:
            safe=metrics["pure_safe"]>=h
            goal=metrics["safe_goal"]
            metrics[f"safe_{h}"]=int(safe)
            metrics[f"combined_{h}"]=int(safe or (goal is not None and goal<=h))
    shots=active_releases(rows)
    start=hdr["initial"][0]
    metrics["shot_steps"]=";".join(str(row["t"]-start) for row in shots)
    metrics["certified_shots"]=sum(r["plan"][11] for r in shots)
    metrics["safe_active_goal"]=int(metrics["safe_goal"] is not None and any(
        leg["kind"]=="shot" and leg["outcome"]=="goal" and leg["stop"]==metrics["safe_goal"] for leg in legs))
    metrics["exit_searches"]=sum(r["search_us"][1]>0 for r in rows)
    metrics["gate_checks"]=sum(r["gate"][0] for r in rows)
    metrics["gate_certified_passes"]=sum(r["gate"][1] for r in rows)
    metrics["gate_credible_unknown"]=sum(r["gate"][2] for r in rows)
    metrics["controller_fallbacks"]=sum(r["gate"][3] for r in rows)
    if hdr["mode"]=="K":
        assert all(r["plan"][11] and r["gate"][:3]==[1,0,0] for r in shots)
    if hdr["mode"]=="T":
        assert not shots
    return metrics,legs


def average_moments(samples):
    return {field:round(mean(r[field] for r in samples),4) if samples else None
            for field in ("nearest","dual","cover","brake","retreat")}


def paired_matrix(trials,moments):
    keys={(r["phase"],r["condition"],r["id"],r["mode"]):r for r in trials}
    pairs=[]
    def add_pair(label,a,b):
        common=min(a["pure_safe"],b["pure_safe"])
        left=average_moments(moments[a["trace"]][:common])
        right=average_moments(moments[b["trace"]][:common])
        row=dict(comparison=label,id=a["id"],left_trace=a["trace"],right_trace=b["trace"],
                 left_safety=a["pure_safe"],right_safety=b["pure_safe"],
                 delta_safe=b["pure_safe"]-a["pure_safe"],common_safe_steps=common,
                 left_safe_goal=a["safe_goal"],right_safe_goal=b["safe_goal"])
        for h in HORIZONS:
            row[f"safe_{h}_left"]=a[f"safe_{h}"]
            row[f"safe_{h}_right"]=b[f"safe_{h}"]
            row[f"combined_{h}_left"]=a[f"combined_{h}"]
            row[f"combined_{h}_right"]=b[f"combined_{h}"]
        for field in left:
            row[field+"_left"]=left[field]
            row[field+"_right"]=right[field]
            row[field+"_delta"]=None if common==0 else round(right[field]-left[field],4)
        pairs.append(row)

    for (phase,condition,scene,mode),a in keys.items():
        if phase not in ("short","neutral","long"):
            continue
        for left,right in (("B","T"),("T","K"),("B","K"),("G","K")):
            if mode==left and (phase,condition,scene,right) in keys:
                add_pair(f"{phase}:{condition}:{left}>{right}",a,keys[phase,condition,scene,right])
        if phase=="short" and condition in ("tie","trail"):
            add_pair(f"short:{mode}:{condition}>lead",a,keys[phase,"lead",scene,mode])
    return pairs


def aggregate(trials):
    groups=[]
    for phase,condition in (("short","tie"),("short","lead"),("short","trail"),
                            ("neutral","tie"),("long","lead")):
        for mode in "BGTK":
            rows=[r for r in trials if (r["phase"],r["condition"],r["mode"])==(phase,condition,mode)]
            if not rows:
                continue
            group=dict(phase=phase,condition=condition,mode=mode,n=len(rows),limit=rows[0]["limit"],
                       median_safe=median(r["pure_safe"] for r in rows),
                       mean_safe=round(mean(r["pure_safe"] for r in rows),2))
            for h in HORIZONS:
                for metric in ("safe","combined"):
                    key=f"{metric}_{h}"
                    group[key]=sum(r[key] for r in rows) if h<=group["limit"] else None
            for key in ("safe_teammate","shots","certified_shots","safe_active_goal",
                        "dual_press_steps","lead_press_switches","cover_steps","braking_steps","retreat_steps",
                        "exit_searches","gate_checks","gate_certified_passes","gate_credible_unknown"):
                group[key]=sum(r[key] for r in rows)
            for key in ("first_loss","safe_goal","opp_goal_step","reset_step"):
                group[key+"_n"]=sum(r[key] is not None for r in rows)
            groups.append(group)
    return groups


def pair_rollup(pairs):
    result=[]
    for comparison in sorted({r["comparison"] for r in pairs}):
        rows=[r for r in pairs if r["comparison"]==comparison]
        changes=[r["delta_safe"] for r in rows]
        summary=dict(comparison=comparison,n=len(rows),right_longer=sum(d>0 for d in changes),
                     left_longer=sum(d<0 for d in changes),equal=sum(d==0 for d in changes),
                     mean_delta_safe=round(mean(changes),3))
        for key in ("nearest","dual","cover","brake","retreat"):
            values=[r[key+"_delta"] for r in rows if r[key+"_delta"] is not None]
            summary[f"mean_delta_{key}"]=round(mean(values),5) if values else None
        for h in HORIZONS:
            any_h=rows[0][f"safe_{h}_left"] is not None
            summary[f"left_only_{h}"]=sum(r[f"safe_{h}_left"] and not r[f"safe_{h}_right"]
                                           for r in rows) if any_h else None
            summary[f"right_only_{h}"]=sum(r[f"safe_{h}_right"] and not r[f"safe_{h}_left"]
                                            for r in rows) if any_h else None
        result.append(summary)
    return result


def exit_searches(traces):
    result=[]
    for name,(head,rows,_) in traces.items():
        if head["mode"]!="K":
            continue
        state=head["initial"]
        for r in rows:
            if r["search_us"][1]>0:
                assert r["gate"][:3]==[1,0,0]
                result.append(dict(trace=name,t=r["t"],remaining=1200-r["t"],
                                   released_certified_shot=r["plan"][5] and r["plan"][11],
                                   selected_receiver=r["plan"][0],selected_eta=r["plan"][1],
                                   selected_margin=r["plan"][6],emergency_self=r["gate"][3],
                                   nearest_opponent=round(min(p0.distance(state,p) for p in (2,3)),2),
                                   search_us=r["search_us"][1],shot_motion_verify_us=r["search_us"][2]))
            state=r["next"]
    return result


def audit_exits(path, traces, table):
    expected={(r["trace"],row["t"]) for r in table if r["mode"]=="K"
              for row in active_releases(traces[r["trace"]][1])}
    results=[]
    for file in sorted(path.glob("*.jsonl.gz")):
        name,t=file.name.removesuffix(".jsonl.gz").rsplit("_t",1)
        t=int(t)
        assert (name,t) in expected
        expected.remove((name,t))
        trace=event_trace(file)
        hdr,rows,meta=trace
        a=meta[0]
        main=traces[name][1]
        ix=next(i for i,r in enumerate(main) if r["t"]==t)
        state=traces[name][0]["initial"] if ix==0 else main[ix-1]["next"]
        assert hdr["initial"]==state and main[ix]["actions"][2:]==rows[0]["actions"][2:]
        assert a["shot_check"]["passed"] and a["gate"]==[1,0,0]
        assert a["release"]==[action[:4] for action in main[ix]["actions"][:2]]
        assert a["pre_controller"]["mode"]=="K" and a["exit_controller"]["lease_until"]==t+a["eta"]
        shadow,_=summarize(name,trace,"audit","same_root")
        main_goal=any(e[0]=="goal" and e[2]==0 for row in main[ix:ix+a["eta"]] for e in row["events"])
        if len(main)-ix>=a["eta"]:
            assert main_goal, (name,t)
        results.append(dict(trace=name,t=t,remaining=1200-t,eta=a["eta"],margin=a["margin"],
                            main_goal=int(main_goal),shadow_steps=len(rows),shadow_safe=shadow["pure_safe"],
                            shadow_goal=shadow["safe_goal"],shadow_loss=shadow["first_loss"],
                            shadow_loss_reason=shadow["first_loss_reason"],
                            possible_premature=int(shadow["pure_safe"]>=30)))
    assert not expected, expected
    return results


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data",type=Path,default=HERE/"data")
    args=parser.parse_args()
    out=args.data
    traces={}
    table=[]
    transfers=[]
    moments={}
    for path in sorted((out/"raw").glob("*.jsonl.gz")):
        name=path.name.removesuffix(".jsonl.gz")
        trace=event_trace(path)
        phase=name.split("_")[0]
        condition=name.split("_")[1] if phase in ("short","long") else "tie"
        row,legs=summarize(name,trace,phase,condition)
        traces[name]=trace
        moments[name]=behavior(trace)
        table.append(row)
        transfers.extend(legs)
    assert sum(r["phase"]=="short" for r in table)==333
    assert sum(r["phase"]=="long" for r in table)==18
    assert sum(r["phase"]=="diag" for r in table)==10
    assert sum(r["phase"]=="neutral" for r in table)==80
    table=[r for r in table if not(r["phase"]=="neutral" and r["mode"]=="B")]
    for i in range(-1,36):
        for m in "BG":
            name=f"p0_{m}_{i:03}"
            hdr,rows,meta=event_trace(P0/"data/raw"/f"{m}_{i:03}.jsonl")
            hdr["limit"]=300
            for r in rows:
                r["gate"]=[0]*4
                r["search_us"]=[0]*3
            trace=hdr,rows,meta
            row,_=summarize(name,trace,"neutral","tie")
            traces[name]=trace
            moments[name]=behavior(trace)
            table.append(row)
    save_table(out/"trials.csv",table)
    save_table(out/"transfers.csv",transfers)
    groups=aggregate(table)
    save_table(out/"groups.csv",groups)
    representative=[r for r in table if r["phase"]=="short" and r["id"] in REPRESENTATIVES]
    save_table(out/"representatives.csv",representative)
    save_table(out/"representative_groups.csv",aggregate(representative))
    pairs=paired_matrix(table,moments)
    save_table(out/"paired.csv",pairs)
    save_table(out/"paired_summary.csv",pair_rollup(pairs))
    behavior_rows=[]
    for r in table:
        for lo,hi in WINDOWS:
            if lo<r["limit"]:
                samples=moments[r["trace"]][lo:min(r["pure_safe"],hi)]
                behavior_rows.append(dict(trace=r["trace"],lo=lo,hi=hi,samples=len(samples),
                                          **average_moments(samples)))
    save_table(out/"behavior_windows.csv",behavior_rows)
    timing=[]
    for g in groups:
        keep=[r for r in table if (r["phase"],r["condition"],r["mode"])==
              (g["phase"],g["condition"],g["mode"]) and not r["trace"].startswith("p0_")]
        samples=[step for row in keep for step in traces[row["trace"]][1]]
        if not samples:
            continue
        common=dict(phase=g["phase"],condition=g["condition"],mode=g["mode"])
        timing.extend({**common,**x} for x in p0.timing(samples))
        for i,stage in enumerate(("continuation_search","shot_search","shot_motion_verification")):
            values=sorted(r["search_us"][i] for r in samples if r["search_us"][i]>0)
            timing.append(dict(**common,stage=stage,n=len(values),mean_us=round(mean(values),3) if values else None,
                               median_us=median(values) if values else None,
                               p95_us=values[math.ceil(len(values)*.95)-1] if values else None,
                               max_us=values[-1] if values else None))
    save_table(out/"timing.csv",timing)
    audits=audit_exits(out/"audit_raw",traces,table)
    searches=exit_searches(traces)
    assert sum(r["released_certified_shot"] for r in searches)==len(audits)
    save_table(out/"exit_searches.csv",searches,["trace","t","remaining","released_certified_shot",
                                               "selected_receiver","selected_eta","selected_margin",
                                               "emergency_self","nearest_opponent","search_us",
                                               "shot_motion_verify_us"])
    save_table(out/"exit_audit.csv",audits,["trace","t","remaining","eta","margin","main_goal","shadow_steps",
                                          "shadow_safe","shadow_goal","shadow_loss","shadow_loss_reason",
                                          "possible_premature"])
    names=[r["trace"] for r in table if r["phase"]=="diag"]
    names.extend(["neutral_T_011","neutral_K_011","short_lead_B_014","short_lead_T_014","short_lead_K_014",
                  "short_lead_B_020","short_tie_B_020","short_trail_B_020",
                  "neutral_T_025","neutral_K_025","long_lead_T_027","long_lead_K_027"])
    long=[r for r in table if r["phase"]=="long"]
    for mode in "BTK":
        cohort=[r for r in long if r["mode"]==mode]
        names.extend(select(cohort,key=lambda r:r["pure_safe"])["trace"] for select in (min,max))
    names.extend(r["trace"] for r in audits[:3])
    replays=out/"replays"
    replays.mkdir(exist_ok=True)
    for name in dict.fromkeys(names):
        hdr,rows,_=traces[name]
        # The browser expects contiguous 0-based frames; put the real clock offset in the header.
        offset=hdr["initial"][0]
        head={**hdr,"initial":[0,*hdr["initial"][1:]],"mode":f'{hdr["mode"]}_S{offset}'}
        frames=[{**r,"t":r["t"]-offset,"next":[r["next"][0]-offset,*r["next"][1:]],
                 "events":[[e[0],e[1]-offset,*e[2:]] for e in r["events"]]} for r in rows]
        file=replays/f"{name}.txt"
        p0.write_replay(file,head,frames)
        if offset:
            contents=file.read_text(encoding="utf-8")
            contents=contents.replace("STEPS=1200",f"STEPS={1200-offset}",1)
            contents=contents.replace("\nSTEPS 1200\n",f"\nSTEPS {1200-offset}\n",1)
            file.write_text(contents,encoding="utf-8",newline="\n")
    print(f"Analyzed {len(table)} trials including archived controls, {len(pairs)} pairs, "
          f"{len(audits)} exit audits and {len(list(replays.glob('*.txt')))} browser replays.")


if __name__=="__main__":
    main()
