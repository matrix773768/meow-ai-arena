#pragma once
#include "pressure.hpp"
#include <set>
#include <tuple>

namespace p2 {

using Cluster=std::tuple<int,bool,int,int>;

inline Cluster cluster(const Plan& p,int holder) {
    const int bearing=static_cast<int>(std::floor(std::atan2(double(p.ky),double(p.kx))*4/pi+4.5))%8;
    return {p.receiver==holder,p.bank,bearing,p.end.y<8000./3?0:p.end.y>16000./3?2:1};
}

struct Future {
    int team=0,other=0,eta=0,mate_cd=0;
    double margin=-1e6, quality=-360., own_gap=0,mate_speed=0;
    bool outlet=false;
};

struct LookResult {
    int count=0;
    bool changed=false;
    double us=0, base_value=0;
    Plan baseline;
    Future picked;
    void print(std::ostream& out) const {
        out << '[' << count << ',' << changed << ',' << us << ',' << base_value << ',' << picked.quality
            << ',' << picked.team << ',' << picked.other << ',' << picked.margin << ',' << picked.eta
            << ',' << picked.outlet << ',' << picked.own_gap << ',' << picked.mate_cd
            << ',' << picked.mate_speed << ']';
    }
};

inline Future next_options(const Game& g,int holder) {
    Future f;
    const Motion m(g);
    std::set<Cluster> team,other;
    Plan next;
    for (int speed : {400,800}) for (int d=0;d<18;++d) {
        Vec aim;
        if (d<16) aim=direction(d*2*pi/16);
        else aim=unit(pos(g,holder^1)+vel(g,holder^1)*m.coast[d==16?3:8]-ball(g));
        i64 kx=std::lround(aim.x*speed),ky=std::lround(aim.y*speed);
        if (!(kx||ky)) continue;
        soccer::clamp_len(kx,ky,g.cfg.kick_max);
        const Path path(g,kx,ky);
        for (int p : {holder^1,holder}) {
            Plan found;
            consider(g,m,path,p,holder,kx,ky,true,-1,found,false,nullptr,65,14);
            if (found.receiver<0) continue;
            if (found.certified && p!=holder) team.insert(cluster(found,holder));
            else other.insert(cluster(found,holder));
            const int rank=found.certified ? (p!=holder?3:2) : 1;
            const int former=next.receiver<0?0:next.certified?(next.receiver!=holder?3:2):1;
            if (rank>former || (rank==former && found.score>next.score)) next=found;
        }
    }
    f.team=int(team.size()); f.other=int(other.size());
    f.margin=next.margin; f.eta=next.eta;
    f.own_gap=(pos(g,holder)-pos(g,holder^1)).norm();
    f.mate_cd=g.cd[holder^1];
    f.mate_speed=vel(g,holder^1).norm();
    if (!f.team && g.bx>9800 && g.cfg.steps>g.t)
        f.outlet=shot(g,m,holder,nullptr,std::min<int>(8,g.cfg.steps-g.t)).certified;
    if (next.receiver>=0) {
        f.quality=(f.team?170.:50.)+32*std::min(4,f.team)+12*std::min(4,f.other)
                  +.058*std::clamp(f.margin,0.,1500.)-5*f.eta;
    } else {
        f.quality=-150;
    }
    f.quality+=f.outlet?55:0;
    // Keep the tactical calculation focused on options while accounting for isolated receivers.
    f.quality-=.012*std::max(0.,std::abs(f.own_gap-2400)-1400);
    return f;
}

inline Future follow(const Game& game,int holder,const Plan& p,char model) {
    Game g=game;
    g.events.clear();
    g.log=true;
    if (g.t+p.eta>g.cfg.steps) return {};
    const Motion m(g);
    Action moves[4];
    set_move(moves[p.receiver],arrival_accel(g,m,p.receiver,p.target,p.eta));
    set_move(moves[p.receiver^1],support(g,p.receiver^1,p.end));
    for (int i=0;i<p.eta;++i) {
        Action a[4]={moves[0],moves[1],{},{}};
        if (!i) { a[holder].kx=p.kx; a[holder].ky=p.ky; }
        if (model=='H') challenger(g,'H',a,false);
        const size_t before=g.events.size();
        if (g.step(a)>=0 || (eligible(g)&12)) return {};
        for (size_t j=before;j<g.events.size();++j)
            if ((g.events[j].type==soccer::EV_TOUCH && g.events[j].a>=2) ||
                 g.events[j].type==soccer::EV_STALL) return {};
    }
    if (!(eligible(g)&(1<<p.receiver))) return {};
    return next_options(g,p.receiver);
}

inline Plan lookahead(const Game& g,int holder,const Plan& baseline,LookResult& result) {
    const auto tick=Clock::now();
    const Motion m(g);
    const auto kicks=kick_samples(g,m,holder,true);
    std::vector<Plan> pool;
    const double margin_threshold=baseline.certified ? -1e9:65;
    for (size_t i=0;i<kicks.size();++i) {
        if (i%92<80 && i%4) continue;
        const auto [kx,ky]=kicks[i];
        const Path path(g,kx,ky);
        for (int receiver : {holder^1,holder}) {
            Plan p;
            consider(g,m,path,receiver,holder,kx,ky,true,-1,p,true,nullptr,margin_threshold);
            if (p.receiver>=0 && p.certified==baseline.certified && p.score>=baseline.score-360)
                pool.push_back(p);
        }
    }
    std::stable_sort(pool.begin(),pool.end(),[](const Plan& a,const Plan& b) { return a.score>b.score; });
    std::set<Cluster> seen={cluster(baseline,holder)};
    std::vector<Plan> shortlist={baseline};
    for (const auto& p:pool) {
        if (seen.insert(cluster(p,holder)).second) shortlist.push_back(p);
        if (shortlist.size()==5) break;
    }
    Plan best=baseline;
    double best_value=-1e9;
    result.baseline=baseline;
    for (const auto& p:shortlist) {
        const Future coast=follow(g,holder,p,'I'),press=follow(g,holder,p,'H');
        Future worse=coast.quality<press.quality?coast:press;
        const double value=p.score+worse.quality;
        if (!result.count) result.base_value=worse.quality;
        ++result.count;
        if (value>best_value) { best_value=value; best=p; result.picked=worse; }
    }
    result.changed=best.kx!=baseline.kx || best.ky!=baseline.ky ||
                   best.receiver!=baseline.receiver || best.eta!=baseline.eta;
    result.us=micros(tick);
    return best;
}
}  // namespace p2
