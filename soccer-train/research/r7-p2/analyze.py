"""Pair P2 trials by scene, classify replayed roots, and export browser replays."""
import argparse
from collections import Counter, defaultdict
import csv
import hashlib
import importlib.util
import json
import math
from pathlib import Path
from statistics import mean, median

from run import HERE, P0, P1, records

spec=importlib.util.spec_from_file_location("p0_analyze",P0/"analyze.py")
p0=importlib.util.module_from_spec(spec)
spec.loader.exec_module(p0)
H=(30,100,160,300,1200)


def table(out,name,rows):
    if not rows:
        return
    with (out/f"{name}.csv").open("w",encoding="utf-8",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def nearest(s):
    return min(p0.distance(s,i) for i in (2,3))


def split(rows):
    first=rows[0]
    trace=[r for r in rows[1:] if "t" in r]
    notes={r["note_t"]:r for r in rows[1:] if "note_t" in r}
    return first,trace,notes


def endpoint_status(p,cert,count):
    return "Certified" if cert or p[11] else "Unknown65" if count or (p[0]>=0 and p[6]>=65) else "Emergency"


def summary(name,head,steps,notes):
    metrics,legs=p0.summarize(name,head,steps)
    fields=name.split("_")
    cohort=fields[0]
    foe=fields[1] if cohort in ("neutral","shortlead","longlead","confirm","challenge") else "A"
    limit=head["limit"]
    start=head["initial"][0]
    metrics.update(cohort=cohort,foe=foe,limit=limit)
    for h in H:
        safe=metrics["pure_safe"]>=h
        goal=metrics["safe_goal"]
        metrics[f"safe_{h}"]=int(safe) if h<=limit else None
        metrics[f"combined_{h}"]=int(safe or goal is not None and goal<=h) if h<=limit else None
    counters=Counter(x["retention"] for x in notes.values())
    metrics.update(retained=counters["retained"],stored=counters["stored"],
                   certified_lease=counters["certified_lease"],
                   invalidated=sum(counters[x] for x in ("opponent_ready","ball_path","teammate_bump",
                       "friendly_touch","cross_risk","cooldown","missed_endpoint","opponent_risk",
                       "certificate_observation_changed","expired")),
                   replaced_after_invalidation=sum(1 for r in steps if r["plan"][0]>=0 and
                       notes[r["t"]]["retention"] in ("opponent_ready","ball_path","teammate_bump",
                       "friendly_touch","cross_risk","cooldown","missed_endpoint","opponent_risk",
                       "certificate_observation_changed","expired")),
                   altered_friendly_touch=0,all_friendly_touch=0,
                   planned_receive_failures=sum(l["kind"] in ("direct","bank","self_pass") and
                                                l["outcome"] in ("refuted","route_changed","replaced") for l in legs),
                   exit_scans=sum(r["search_us"][1]>0 for r in steps),
                   exits_positive=sum(n["exit"][-1]>=65 for n in notes.values()),
                   first_shot_step=next((r["t"]-start for r in steps if r["plan"][5]),None))
    active=None
    look_rows=[]
    nearest_points=[]
    s=head["initial"]
    for r in steps:
        n=r["t"]-start
        if n<metrics["pure_safe"]:
            nearest_points.append(nearest(s))
        k=[e[2] for e in r["events"] if e[0]=="kick" and e[2]<2]
        plan=r["plan"]
        if k and plan[0]>=0 and not plan[5] and not plan[11]:
            active=(r["t"]+plan[1],[a[:2] for a in r["actions"][:2]])
        elif k:
            active=None
        friendly=sum(e[0]=="touch" and e[2]<2 for e in r["events"])
        if n<metrics["pure_safe"]:
            metrics["all_friendly_touch"]+=friendly
            if friendly and active and r["t"]<active[0] and [a[:2] for a in r["actions"][:2]]!=active[1]:
                metrics["altered_friendly_touch"]+=friendly
        look=notes[r["t"]].get("look",[])
        if look and look[0]>0 and n<metrics["pure_safe"]:
            row=dict(trace=name,cohort=cohort,foe=foe,id=head["id"],t=r["t"],
                     candidates=look[0],changed=look[1],us=look[2],base_value=look[3],chosen_value=look[4],
                     teammate_clusters=look[5],other_clusters=look[6],next_margin=look[7],
                     next_eta=look[8],shot_outlet=look[9],own_gap=look[10],mate_cd=look[11],
                     mate_speed=look[12])
            for h in (30,100):
                remaining=metrics["pure_safe"]-n
                row[f"safe_{h}"]=None if remaining<h and metrics["pure_safe"]==limit else int(remaining>=h)
            look_rows.append(row)
        s=r["next"]
    metrics["lookups"]=len(look_rows)
    metrics["look_changes"]=sum(r["changed"] for r in look_rows)
    metrics["nearest_mean"]=round(mean(nearest_points),2) if nearest_points else None
    metrics["nearest_early"]=round(mean(nearest_points[:30]),2) if nearest_points else None
    metrics["nearest_late"]=round(mean(nearest_points[-30:]),2) if nearest_points else None
    return metrics,look_rows


def aggregate(rows):
    groups=defaultdict(list)
    for r in rows:
        if r["cohort"] not in ("a1","root"):
            groups[r["cohort"],r["foe"],r["mode"]].append(r)
    results=[]
    for (cohort,foe,mode),group in sorted(groups.items()):
        item=dict(cohort=cohort,foe=foe,mode=mode,n=len(group),limit=group[0]["limit"],
                  mean_safe=round(mean(r["pure_safe"] for r in group),2),
                  median_safe=median(r["pure_safe"] for r in group))
        for h in H:
            for key in (f"safe_{h}",f"combined_{h}"):
                item[key]=sum(r[key] for r in group) if h<=item["limit"] else None
        for key in ("safe_teammate","shots","shot_goals","exit_scans","exits_positive","retained",
                    "invalidated","replaced_after_invalidation","planned_receive_failures",
                    "all_friendly_touch","altered_friendly_touch","lookups","look_changes"):
            item[key]=sum(r[key] for r in group)
        for key in ("first_loss","first_ready","first_kick","first_touch","own_goal_step","opp_goal_step",
                    "reset_step","safe_goal"):
            item[key]=sum(r[key] is not None for r in group)
        for key in ("nearest_mean","nearest_early","nearest_late"):
            vals=[r[key] for r in group if r[key] is not None]
            item[key]=round(mean(vals),2) if vals else None
        item["coverage_mean"]=round(mean(r["cover_steps"]/max(1,r["pure_safe"]+(r["first_loss"] is not None or
                                          r["own_goal_step"] is not None)) for r in group),4)
        item["dual_press_mean"]=round(mean(r["dual_press_steps"]/max(1,r["pure_safe"]+(r["first_loss"] is not None or
                                            r["own_goal_step"] is not None)) for r in group),4)
        item["rotation_mean"]=round(mean(r["lead_press_switches"] for r in group),2)
        results.append(item)
    return results


def pair(rows):
    index={(r["cohort"],r["foe"],r["mode"],r["id"]):r for r in rows}
    output=[]
    for (cohort,foe,mode,id),a in sorted(index.items()):
        if cohort in ("a1","root"):
            continue
        for m in ("L","R") if mode=="K" else ("R",) if mode=="L" else ():
            if (cohort,foe,m,id) not in index:
                continue
            b=index[cohort,foe,m,id]
            output.append(dict(cohort=cohort,foe=foe,id=id,from_mode=mode,to_mode=m,
                               left_safe=a["pure_safe"],right_safe=b["pure_safe"],
                               difference=b["pure_safe"]-a["pure_safe"],left_goal=a["safe_goal"],
                               right_goal=b["safe_goal"],left_reaches=a[f'safe_{a["limit"]}'],
                               right_reaches=b[f'safe_{b["limit"]}']))
    return output


def rollup(pairs):
    groups=defaultdict(list)
    for row in pairs:
        groups[row["cohort"],row["foe"],row["from_mode"],row["to_mode"]].append(row)
    output=[]
    for (cohort,foe,left,right),rows in sorted(groups.items()):
        output.append(dict(cohort=cohort,foe=foe,from_mode=left,to_mode=right,n=len(rows),
                           mean_delta=round(mean(r["difference"] for r in rows),2),
                           right_longer=sum(r["difference"]>0 for r in rows),
                           left_longer=sum(r["difference"]<0 for r in rows),
                           right_only=sum(r["right_reaches"] and not r["left_reaches"] for r in rows),
                           left_only=sum(r["left_reaches"] and not r["right_reaches"] for r in rows)))
    return output


def pressure_pairs(trials,traces):
    index={(r["cohort"],r["foe"],r["mode"],r["id"]):r for r in trials}
    output=[]
    for (cohort,foe,mode,i),goal in index.items():
        if foe not in "PH" or cohort not in ("challenge","confirm"):
            continue
        astra=index["neutral" if cohort=="challenge" else "confirm","A",mode,i]
        n=min(goal["pure_safe"],astra["pure_safe"],30)
        row=dict(cohort=cohort,foe=foe,mode=mode,id=i,common_prefix=n,
                 astra_safe=astra["pure_safe"],challenger_safe=goal["pure_safe"])
        for label,trial in (("astra",astra),("opponent",goal)):
            head,steps=traces[trial["trace"]]
            state=head["initial"]
            positions=[]
            dual=[]
            cover=[]
            for s in steps[:n]:
                flags=p0.role_flags(state,s["actions"])
                positions.append(nearest(state))
                dual.append(all(f["press"] for f in flags))
                cover.append(any(f["cover"] for f in flags))
                state=s["next"]
            for key,x in (("nearest",positions),("dual",dual),("cover",cover)):
                row[f"{label}_{key}"]=round(mean(x),4) if x else None
        output.append(row)
    return output


def association(look):
    output=[]
    for cohort,foe in sorted({(r["cohort"],r["foe"]) for r in look}):
        sample=[r for r in look if (r["cohort"],r["foe"])==(cohort,foe)]
        scenes=sorted({r["id"] for r in sample})
        for h in (30,100):
            for key in ("teammate_clusters","changed"):
                both=[]
                rates=[[],[]]
                for scene in scenes:
                    g=[r for r in sample if r["id"]==scene and r[f"safe_{h}"] is not None]
                    y=[[r[f"safe_{h}"] for r in g if bool(r[key])==flag] for flag in (False,True)]
                    for i in (0,1):
                        if y[i]: rates[i].append(mean(y[i]))
                    if all(y): both.append(mean(y[1])-mean(y[0]))
                output.append(dict(cohort=cohort,foe=foe,feature=key,horizon=h,
                                   n_without=len(rates[0]),n_with=len(rates[1]),
                                   safe_without=mean(rates[0]) if rates[0] else None,
                                   safe_with=mean(rates[1]) if rates[1] else None,n_paired=len(both),
                                   paired_delta=mean(both) if both else None))
    return output


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data",type=Path,default=HERE/"data")
    args=parser.parse_args()
    out=args.data
    trials,look,roots,offline,forks,latency=[],[],[],[],[],[]
    traces={}
    for path in sorted((out/"raw").glob("*.jsonl.gz")):
        name=path.name.removesuffix(".jsonl.gz")
        records_=records(path)
        head,steps,notes=split(records_)
        traces[name]=(head,steps)
        metrics,releases=summary(name,head,steps,notes)
        trials.append(metrics)
        look.extend(releases)
        latency.append(dict(trace=name,cohort=metrics["cohort"],foe=metrics["foe"],mode=head["mode"],
            **{label:round(median(times),3) if times else None
               for label,times in (("act_us",[r["us"][0] for r in steps]),
                  ("pass_search_us",[r["search_us"][0] for r in steps if r["search_us"][0]>0]),
                  ("verify_us",[r["phase_us"][2] for r in steps if r["phase_us"][2]>0]),
                  ("shot_search_us",[r["search_us"][1] for r in steps if r["search_us"][1]>0]),
                  ("retention_us",[n["retention_us"] for n in notes.values() if n["retention_us"]>0]),
                  ("lookahead_us",[n["look"][2] for n in notes.values() if n.get("look",[0])[0]>0]),
                  ("release_us",[r["us"][0] for r in steps if r["plan"][2] or r["plan"][3]]))}))
        for item in records_[1:]:
            if "offline_shot_at" in item:
                strict=item["strict_check"]["first_nonpositive"]
                offline.append(dict(trace=name,t=item["offline_shot_at"],safe=item["safely"],goal=item["goal"],
                                    root_on_initial_safe_prefix=int(item["offline_shot_at"]-head["initial"][0]
                                                                    <=metrics["pure_safe"]),
                                    kx=item["shot"][2],ky=item["shot"][3],margin=item["shot"][6],
                                    wall_at=strict[0],mutual_at=strict[1],body_at=strict[2],
                                    foot_at=strict[3],cross_at=strict[4],own_at=strict[5]))
            if "fork_t" in item:
                forks.append(dict(trace=name,t=item["fork_t"],base_safe=item["base"][0],
                                  r_safe=item["r"][0],base_goal=item["base"][1],r_goal=item["r"][1]))
            if "root_t" not in item:
                continue
            b,w=item["budget"],item["expanded"]
            state=item["initial"]
            root=dict(trace=name.removeprefix("root_"),t=item["root_t"],near_opponent=round(nearest(state),2),
                       k_status=endpoint_status(item["k"],False,0),
                       same_root_l_status=endpoint_status(item["l_fresh"],False,0),
                       diagnostic_baseline=endpoint_status(b["best"],b["certified"],b["at_least_65"]),
                       diagnostic_expanded=endpoint_status(w["best"],w["certified"],w["at_least_65"]),
                       expanded_safely=item["expanded_actual"][0],expanded_received=item["expanded_actual"][2])
            for prefix,v in (("base",b),("wide",w)):
                root[f"{prefix}_certified"]=v["certified"]
                root[f"{prefix}_unknown65"]=v["at_least_65"]
                for k,count in zip(("near","cooldown","wall","endpoint","body","team","feasible","risk"),v["gates"]):
                    root[f"{prefix}_{k}"]=count
            roots.append(root)
    for row in roots:
        original=row["trace"]
        id=int(original.rsplit("_",1)[1])
        phase="shortlead" if original.startswith("short_lead") else "longlead" if original.startswith("long") else "neutral"
        l=traces.get(f"{phase}_A_L_{id:03}") if not original.startswith(("short_tie","short_trail")) else None
        k=traces["root_"+original]
        t=row["t"]
        def state_at(trial):
            if t==trial[0]["initial"][0]: return trial[0]["initial"]
            return next((r["next"] for r in trial[1] if r["t"]==t-1),None)
        row["l_reached_identical_public_state"]=int(state_at(l)==state_at(k)) if l else None
    assert len(roots)==32
    table(out,"trials",trials)
    groups=aggregate(trials)
    table(out,"groups",groups)
    pairs=pair(trials)
    table(out,"paired",pairs)
    table(out,"paired_summary",rollup(pairs))
    table(out,"pressure_pairs",pressure_pairs(trials,traces))
    table(out,"difficult_roots",roots)
    table(out,"lookahead_releases",look)
    table(out,"lookahead_association",association(look))
    table(out,"lookahead_forks",forks)
    table(out,"offline_shots",offline)
    table(out,"timing",latency)
    names=["a1_original","a1_retained","longlead_A_K_027","longlead_A_L_027","longlead_A_R_027",
           "longlead_A_L_009","longlead_A_R_011","challenge_P_K_011","challenge_P_L_020"]
    for group in groups:
        candidates=[r for r in trials if (r["cohort"],r["foe"],r["mode"])==
                    (group["cohort"],group["foe"],group["mode"])]
        if group["cohort"] in ("neutral","challenge","confirm"):
            names.append(min(candidates,key=lambda r:r["pure_safe"])["trace"])
        if group["cohort"]=="challenge":
            names.append(max(candidates,key=lambda r:(r["safe_goal"] is not None,r["pure_safe"]))["trace"])
    dest=out/"replays"
    dest.mkdir(exist_ok=True)
    for name in dict.fromkeys(names):
        if name not in traces:
            continue
        head,steps=traces[name]
        t=head["initial"][0]
        head={**head,"initial":[0,*head["initial"][1:]],"mode":head["mode"]+f"_S{t}"}
        rows=[{**r,"t":r["t"]-t,"next":[r["next"][0]-t,*r["next"][1:]],
               "events":[[e[0],e[1]-t,*e[2:]] for e in r["events"]]} for r in steps]
        path=dest/f"{name}.txt"
        p0.write_replay(path,head,rows)
        content=path.read_text("utf-8")
        if name.startswith(("challenge_P","confirm_P")):
            content=content.replace(" Astra\n"," DualPress\n")
        if name.startswith(("challenge_H","confirm_H")):
            content=content.replace(" Astra\n"," CoverPress\n")
        content=content.replace("STEPS=1200",f"STEPS={1200-t}",1).replace("\nSTEPS 1200\n",f"\nSTEPS {1200-t}\n",1)
        path.write_text(content,encoding="utf-8",newline="\n")
    manifest=out/"manifest.json"
    metadata=json.loads(manifest.read_text(encoding="utf-8"))
    metadata["sha256"]["analyze.py"]=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    manifest.write_text(json.dumps(metadata,indent=2)+"\n",encoding="utf-8",newline="\n")
    print(f"{len(trials)} traces, {len(roots)} difficult roots, {len(look)} lookahead releases, {len(offline)} shot forks")


if __name__=="__main__":
    main()
