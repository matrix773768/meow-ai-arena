"""Summarize R7-P0 traces and export selected official-viewer replays."""
import argparse
from collections import Counter
import csv
import hashlib
import json
import math
from pathlib import Path
import statistics

ROOT = Path(__file__).resolve().parent
HORIZONS = (30, 100, 300)
CFG = ("W=12000 H=8000 GOAL=2000 CHAMFER=1000 RP=300 RB=150 ACC_MAX=40 "
       "PF_N=9 PF_D=10 BF_N=97 BF_D=100 KICK_MAX=800 KICK_REACH=500 STALL=300 "
       "KICK_COOLDOWN=5 E_WALL_N=4 E_WALL_D=5 E_BALL_N=1 E_BALL_D=2 E_PP_N=1 E_PP_D=2 "
       "STEPS=1200 KICKOFF=conceder JITTER=600 KO_FRONT=1500 KO_BACK=2000 MSG_MAX=255")


def load(path):
    rows = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]
    return rows[0], [r for r in rows[1:] if "t" in r], [r for r in rows[1:] if "probe" in r]


def player(state, p):
    return state[7+5*p:12+5*p]


def distance(state, p):
    x,y,*_ = player(state,p)
    return math.hypot(x-state[3],y-state[4])


def ready(state):
    return sum(1<<p for p in range(4) if not player(state,p)[4] and distance(state,p)<=500)


def role_flags(state, actions):
    result = []
    for p in (2,3):
        x,y,vx,vy,_ = player(state,p)
        dx,dy = state[3]-x,state[4]-y
        d = max(1, math.hypot(dx,dy))
        ax,ay,*_ = actions[p]
        towards = (vx*dx+vy*dy)/d
        accelerating = (-ax*dx+ay*dy)/d
        result.append({
            "press": d<=3600 and (towards>=100 or accelerating>=24) and accelerating>=-25,
            "cover": x>=8850 and 1900<=y<=6100,
            "brake": towards>=100 and accelerating<=-24,
            "retreat": vx>=100 or -ax>=24,
        })
    return result


def summarize(name, header, rows):
    state = header["initial"]
    start = state[0]
    result = dict(trace=name, mode=header["mode"], id=header["id"], family=header["family"],
                  seed=header["seed"], lead=header["lead"], steps=len(rows), first_ready=None,
                  first_kick=None, first_touch=None, first_cross_bump=None, first_loss=None,
                  first_loss_reason="", own_goal_step=None, opp_goal_step=None, reset_step=None,
                  direct=0, direct_ok=0, bank=0, bank_ok=0, actual_banks=0, self_pass=0,
                  self_ok=0, shots=0, shot_goals=0, safe_teammate=0, certified=0,
                  unknown=0, refuted=0, certified_refuted=0, pure_safe=0, safe_goal=None,
                  first_both_press=None, first_cover=None, lead_press_switches=0,
                  dual_press_steps=0, cover_steps=0, braking_steps=0, retreat_steps=0)
    legs = []
    active = None
    last_presser = None
    for row in rows:
        t = row["t"]-start
        after = row["next"]
        masks = row["ready"], ready(after)
        assert state[0]+1 == after[0] and masks[0] == ready(state)
        by_type = {name: [e for e in row["events"] if e[0]==name]
                   for name in ("kick","touch","bump","wall","goal","stall")}
        opposing_kick = any(e[2]>=2 for e in by_type["kick"])
        opposing_touch = any(e[2]>=2 for e in by_type["touch"])
        cross = [e for e in by_type["bump"] if e[2]//2!=e[3]//2]
        goal = by_type["goal"][0][2] if by_type["goal"] else None
        reset = bool(by_type["stall"])
        if (masks[0]&12 or (masks[1]&12 and goal is None and not reset)) and result["first_ready"] is None:
            result["first_ready"] = t if masks[0]&12 else t+1
        for key,hit in (("first_kick",opposing_kick),("first_touch",opposing_touch),
                        ("first_cross_bump",bool(cross))):
            if hit and result[key] is None:
                result[key] = t+1
        if result["first_loss"] is None and result["own_goal_step"] is None:
            flags = role_flags(state,row["actions"])
            pressers = [i for i,f in enumerate(flags) if f["press"]]
            if len(pressers)==2:
                result["dual_press_steps"] += 1
                if result["first_both_press"] is None:
                    result["first_both_press"]=t
            if len(pressers)==1:
                if last_presser is not None and last_presser!=pressers[0]:
                    result["lead_press_switches"] += 1
                last_presser=pressers[0]
            if any(f["cover"] for f in flags):
                result["cover_steps"] += 1
                if result["first_cover"] is None:
                    result["first_cover"]=t
            result["braking_steps"] += any(f["brake"] for f in flags)
            result["retreat_steps"] += any(f["retreat"] for f in flags)
        local_loss = ("eligible" if masks[0]&12 else "body_touch" if opposing_touch else
                      "kick" if opposing_kick else "opp_goal" if goal==1 else "stall" if reset else
                      "eligible" if goal is None and masks[1]&12 else "")
        if local_loss and result["first_loss"] is None and result["own_goal_step"] is None:
            result["first_loss"] = t if masks[0]&12 else t+1
            result["first_loss_reason"] = local_loss
        if goal==0:
            result["own_goal_step"] = t+1
            if result["first_loss"] is None:
                result["safe_goal"] = t+1
        if goal==1:
            result["opp_goal_step"] = t+1
        if reset:
            result["reset_step"] = t+1

        own_kicks=[e for e in by_type["kick"] if e[2]<2]
        receiver,eta,kx,ky,bank,shot,margin,tx,ty,ex,ey,cert,threat=row["plan"]
        if own_kicks:
            if active:
                active["outcome"]="replaced"
                active["stop"]=t
            p=own_kicks[0][2]
            kind=("shot" if shot else "unplanned" if receiver<0 else
                  "self_pass" if p==receiver else "bank" if bank else "direct")
            if kind=="shot":
                result["shots"]+=1
            elif kind!="unplanned":
                result[kind]+=1
            active=dict(trace=name, release=t, passer=p, receiver=receiver, kind=kind, kx=kx, ky=ky,
                        eta=eta, status="Certified" if cert else "Unknown", margin=margin,
                        threat=threat, balls_at_receive_x=ex, balls_at_receive_y=ey, wall=0,
                        cross=0, friendly_touch=0, outcome="censored", stop=None,
                        receiver_distance=None, receiver_cd=None, suspected="")
            legs.append(active)
            if kind!="unplanned":
                result["certified" if cert else "unknown"]+=1
        if active:
            p=active["receiver"]
            kind=active["kind"]
            active["wall"]+=len(by_type["wall"])
            active["cross"]+=sum(p in e[2:4] for e in cross)
            active["friendly_touch"]+=sum(e[2]<2 for e in by_type["touch"])
            if p>=0 and goal is None:
                active["receiver_distance"]=round(distance(after,p),2)
                active["receiver_cd"]=player(after,p)[4]
            received = p>=0 and masks[1]&(1<<p) and goal is None and not local_loss
            if local_loss:
                active["outcome"]="refuted"
                active["suspected"]=("collision" if active["cross"] else
                                     "cooldown" if p>=0 and distance(after,p)<=500 and player(after,p)[4] else
                                     "ball_contact" if opposing_touch or active["friendly_touch"] else
                                     "opponent_early" if t+1 < active["release"]+active["eta"] else
                                     "missed_reception" if p>=0 else "unplanned")
                if kind!="unplanned":
                    result["refuted"]+=1
            elif kind=="shot" and goal==0:
                active["outcome"]="goal"
                result["shot_goals"]+=1
            elif kind in ("self_pass","bank","direct") and received:
                if (kind=="bank" and not active["wall"]) or (kind=="direct" and active["wall"]):
                    active["outcome"]="route_changed"
                else:
                    active["outcome"]="received"
                    result[kind.replace("self_pass","self")+"_ok"]+=1
                    if kind in ("bank","direct") and result["first_loss"] is None:
                        result["safe_teammate"]+=1
            if active["outcome"]!="censored":
                if active["status"]=="Certified" and active["outcome"]=="refuted":
                    result["certified_refuted"]+=1
                active["stop"]=t+1
                active=None
        result["actual_banks"]+=len(by_type["wall"])
        state=after

    first=result["first_loss"]
    goal=result["own_goal_step"]
    result["pure_safe"]=min(len(rows),len(rows) if first is None else max(0,first-1),
                            len(rows) if goal is None else goal-1)
    for h in HORIZONS:
        result[f"safe_{h}"]=int(result["pure_safe"]>=h)
        result[f"combined_{h}"]=int(result[f"safe_{h}"] or
                                    (result["safe_goal"] is not None and result["safe_goal"]<=h))
    return result, legs


def write_csv(path, rows):
    if not rows:
        return
    with path.open("w",encoding="utf-8",newline="") as stream:
        writer=csv.DictWriter(stream,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def timing(rows):
    quantiles=[]
    for idx, field in enumerate(("controller","Astra_C","Astra_D","physics","generate",
                                  "predict","integer_verify","evaluate","movement")):
        values = sorted(r["us"][idx] if idx<4 else r["phase_us"][idx-4] for r in rows)
        quantiles.append({"stage":field,"n":len(values),"mean_us":round(statistics.mean(values),3),
                          "median_us":round(statistics.median(values),3),
                          "p95_us":values[math.ceil(.95*len(values))-1],"max_us":values[-1]})
    return quantiles


def write_replay(path, header, rows):
    def ints(values):
        return " ".join(map(str,values))
    def state_line(state):
        return "S "+ints(state)
    side=header["mode"]
    start=header["initial"]
    steps=[state_line(start)]
    for r in rows:
        steps.append(str(r["t"])+" | "+" | ".join(ints(a) for a in r["actions"]))
        for name,t,*payload in r["events"]:
            fields={"kickoff":3,"kick":6,"nokick":3,"touch":2,"bump":2,"wall":1,"goal":5,"stall":1}[name]
            steps.append(f"EV {t} {name} "+ints(payload[:fields]))
        steps.append(state_line(r["next"]))
    final=rows[-1]["next"]
    pp=list(zip(*(player(final,p) for p in range(4))))
    state_repr=str((final[0],tuple(final[1:3]),*final[3:7],*map(tuple,pp),
                    tuple(a[-1] for a in rows[-1]["actions"])))
    end=hashlib.sha1(state_repr.encode()).hexdigest()[:16]
    foes=("ScriptC",header["script_d"]) if side=="Script4" else ("Astra","Astra")
    lead=["SOCCER2V2-REPLAY 2",f"CFG {CFG}",f"SEED {header['seed']}","FIRST_KICK 0",
          f"PLAYER 0 A 1 {side}",f"PLAYER 1 A 2 {side}",f"PLAYER 2 B 1 {foes[0]}",
          f"PLAYER 3 B 2 {foes[1]}","LIMITS 0.000 0.000","STEPS 1200"]
    path.write_text("\n".join(lead+steps+[f"END {final[1]} {final[2]} {end}"])+"\n",encoding="utf-8")


def paired_comparison(primary, traces):
    index={(r["mode"],r["id"]):r for r in primary}
    report=[]
    for scene in range(-1,36):
        for left,right in (("D","B"),("B","G")):
            a,b=index[left,scene],index[right,scene]
            _,ar=traces[a["trace"]]
            _,br=traces[b["trace"]]
            split=next((i for i,(x,y) in enumerate(zip(ar,br)) if x["actions"][:2]!=y["actions"][:2]),None)
            side_stats=[]
            for rows in (ar,br):
                stats=Counter()
                if split is not None:
                    for t in range(split+1,min(len(ar),len(br),split+7)):
                        flags=role_flags(rows[t-1]["next"],rows[t]["actions"])
                        stats["observed"]+=1
                        stats["brake"]+=any(f["brake"] for f in flags)
                        stats["retreat"]+=any(f["retreat"] for f in flags)
                side_stats.append(stats)
            if split is not None:
                # Both policies face identical public inputs at their first action divergence.
                assert ar[split]["actions"][2:]==br[split]["actions"][2:]
            row={"scene":scene,"family":a["family"],"left":left,"right":right,"first_split":split,
                 "left_safe300":a["safe_300"],"right_safe300":b["safe_300"],
                 "left_loss":a["first_loss"],"right_loss":b["first_loss"],
                 "right_safe_goal":b["safe_goal"],"right_self":b["self_pass"]}
            for side,rows,stats in zip(("left","right"),(ar,br),side_stats):
                plan=rows[split]["plan"] if split is not None else [None]*13
                for key,idx in (("bank",4),("shot",5),("margin",6),("certified",11),("threat",12)):
                    row[f"{side}_{key}"]=plan[idx]
                for key in ("observed","brake","retreat"):
                    row[f"{side}_{key}_after_split"]=stats[key]
            report.append(row)
    return report


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data",type=Path,default=ROOT/"data")
    args=parser.parse_args()
    data=args.data
    summary=[]
    legs=[]
    states=[]
    traces={}
    for path in sorted((data/"raw").glob("*.jsonl")):
        header, rows, _ = load(path)
        result, passes=summarize(path.stem,header,rows)
        summary.append(result)
        legs.extend(passes)
        traces[path.stem]=(header,rows)
        states.append({"trace":path.stem,**header})
    primary=[r for r in summary if r["mode"] in "DBG" and r["lead"]==-1]
    assert len(primary)==111 and all(len(traces[r["trace"]][1])<=300 for r in primary)
    for scene in range(-1,36):
        cases=[traces[r["trace"]][0] for r in primary if r["id"]==scene]
        assert len(cases)==3 and all(c["initial"]==cases[0]["initial"] and
                                     c["seed"]==cases[0]["seed"] for c in cases)
    write_csv(data/"trials.csv",summary)
    write_csv(data/"transfers.csv",legs)
    comparisons=paired_comparison(primary,traces)
    write_csv(data/"paired.csv",comparisons)
    (data/"initial_states.json").write_text(json.dumps(states,indent=2)+"\n",encoding="utf-8")
    aggregated=[]
    timings=[]
    examples=["a1_return","a1_horizontal","a1_bank","a2_-08_+39_idle_astra",
              "a2_+40_+00_idle_brake","a2_+40_+00_idle_press"]
    for mode in "DBG":
        cohort=[r for r in primary if r["mode"]==mode]
        aggregate=dict(group=mode,n=len(cohort),median_safe=statistics.median(r["pure_safe"] for r in cohort),
                       max_safe=max(r["pure_safe"] for r in cohort))
        for field in ("safe_30","safe_100","safe_300","combined_30","combined_100","combined_300",
                      "pure_safe","safe_teammate","direct","direct_ok","bank","bank_ok","self_pass",
                      "self_ok","shots","shot_goals","certified","unknown","refuted","certified_refuted",
                      "dual_press_steps","cover_steps","lead_press_switches"):
            aggregate[field]=sum(r[field] for r in cohort)
        for field in ("first_ready","first_kick","first_touch","first_cross_bump","first_loss",
                      "own_goal_step","opp_goal_step","reset_step","safe_goal","first_both_press","first_cover"):
            aggregate[field+"_n"]=sum(r[field] is not None for r in cohort)
        aggregated.append(aggregate)
        for record in timing([row for r in cohort for row in traces[r["trace"]][1]]):
            timings.append({"group":mode,**record})
        examples.append(max(cohort,key=lambda r:(r["pure_safe"],r["safe_teammate"]))["trace"])
        examples.append(min(cohort,key=lambda r:(r["pure_safe"],r["id"]))["trace"])
    banked=[r for r in legs if r["kind"]=="bank" and r["outcome"]=="received" and
            r["trace"] in {s["trace"] for s in primary}]
    if banked:
        examples.extend([banked[0]["trace"],max(banked,key=lambda r:r["margin"])["trace"]])
    safe_goals=[r for r in primary if r["safe_goal"] is not None]
    if safe_goals:
        examples.append(min(safe_goals,key=lambda r:r["safe_goal"])["trace"])
    examples.extend(["D_020","B_020","D_023","B_023","B_009","G_009","G_011"])
    primary_names={s["trace"] for s in primary}
    for cause in ("collision","cooldown","ball_contact","opponent_early","missed_reception"):
        example=next((r["trace"] for r in legs if r["suspected"]==cause and
                      r["trace"] in primary_names and r["stop"]<=30),None)
        if example:
            examples.append(example)
    selected=list(dict.fromkeys(examples))
    replay_dir=data/"replays"
    replay_dir.mkdir(exist_ok=True)
    for name in selected:
        if name in traces:
            write_replay(replay_dir/f"{name}.txt",*traces[name])
    write_csv(data/"groups.csv",aggregated)
    write_csv(data/"timing.csv",timings)
    print(json.dumps(aggregated,indent=2))
    print("First safety loss:",dict(Counter((r["mode"],r["first_loss_reason"]) for r in primary)))
    print("Refuted release diagnosis:",dict(Counter((r["kind"],r["suspected"]) for r in legs if r["suspected"])))
    print("Viewer replays:",", ".join(selected))


if __name__=="__main__":
    main()
