#pragma once
#include "relay_p1.hpp"
#include <string_view>

namespace p2 {
using namespace r7;

inline bool same_ball(const Game& g, const BallPt& b) {
    return g.bx==b.x && g.by==b.y && g.bvx==b.vx && g.bvy==b.vy;
}

inline soccer::PlayerView track(const Game& g,int p) {
    return {g.px[p],g.py[p],g.pvx[p],g.pvy[p],g.cd[p]};
}

inline bool same_player(const soccer::PlayerView& a,const soccer::PlayerView& b) {
    return a.x==b.x && a.y==b.y && a.vx==b.vx && a.vy==b.vy && a.cd==b.cd;
}

inline Vec player_step(const Game& g,soccer::PlayerView& s,const Action& a) {
    i64 ax=a.ax, ay=a.ay;
    soccer::clamp_len(ax,ay,g.cfg.acc_max);
    s.vx+=ax; s.vy+=ay; s.x+=s.vx; s.y+=s.vy;
    const Vec pre{double(s.x),double(s.y)};
    soccer::wall_collide(g.walls,g.nwalls,g.gy0,g.gy1,false,g.cfg.rp,0,1,s.x,s.y,s.vx,s.vy);
    s.vx=soccer::tdiv(s.vx*g.cfg.pf_n,g.cfg.pf_d);
    s.vy=soccer::tdiv(s.vy*g.cfg.pf_n,g.cfg.pf_d);
    if (s.cd) --s.cd;
    return pre;
}

struct PersistentPlan {
    Plan release;
    int until=-1, start=-1, progress=0;
    std::array<Action,2> moves{};
    std::vector<BallPt> ball;
    std::vector<std::array<soccer::PlayerView,2>> players;

    void set(const Game& g,const Plan& p,const Action (&a)[4]) {
        release=p;
        until=g.t+p.eta; start=g.t; progress=0;
        ball=Path(g,p.kx,p.ky).frames;
        players.clear();
        std::array<soccer::PlayerView,2> pair={track(g,0),track(g,1)};
        for (int i=0;i<2;++i) {
            moves[i]={a[i].ax,a[i].ay,0,0,0};
        }
        for (int n=1;n<=p.eta;++n) {
            for (int j=0;j<2;++j) {
                player_step(g,pair[j],moves[j]);
                if (n==1 && (a[j].kx||a[j].ky)) pair[j].cd=g.cfg.kick_cooldown;
            }
            players.push_back(pair);
        }
    }
};

struct Retention {
    const char* event="none";
    int planned_for=-1, receiver=-1;
    bool deviated=false;
    double margin=0, us=0;
};

class Control {
    char mode;
    Relay core;
    PersistentPlan saved;
    std::function<Plan(const Game&,int,const Plan&)> selector;

    const char* verify(const Game& g,int n,double& margin) const {
        if (eligible(g)&12) return "opponent_ready";
        const Path path(g,g.bvx,g.bvy);
        if (int(path.frames.size())<n || (path.goal && int(path.frames.size())==n)) return "ball_path";
        const Motion m(g);
        const double touch=g.cfg.rp+g.cfg.rb;
        margin=1e6;
        std::array<soccer::PlayerView,2> pair={track(g,0),track(g,1)};
        for (int i=1;i<=n;++i) {
            const Vec first=player_step(g,pair[0],saved.moves[0]);
            const Vec second=player_step(g,pair[1],saved.moves[1]);
            if ((first-second).norm()<2*g.cfg.rp) return "teammate_bump";
            for (const auto& p:pair)
                if ((Vec{double(p.x),double(p.y)}-path.raw[i]).norm()<touch+2) return "friendly_touch";
            margin=std::min({margin,enemy_gap(g,m,path.raw[i],i,touch,false),
                             enemy_gap(g,m,point(path.frames[i-1]),i,g.cfg.kick_reach,true)});
            for (int enemy=2;enemy<4 && i<=3;++enemy) {
                const Vec coast=pos(g,enemy)+vel(g,enemy)*m.coast[i];
                if (std::min((first-coast).norm(),(second-coast).norm()) < 2*g.cfg.rp+35)
                    return "cross_risk";
            }
        }
        const auto receiver=pair[saved.release.receiver];
        if (receiver.cd) return "cooldown";
        if ((Vec{double(receiver.x),double(receiver.y)}-point(path.frames[n-1])).norm()>g.cfg.kick_reach)
            return "missed_endpoint";
        return margin>=65 ? "retained" : "opponent_risk";
    }
public:
    explicit Control(char m,char base='K') : mode(m),core(base) {}
    Control(char m,Relay r) : mode(m),core(std::move(r)) {}
    RelaySnapshot snapshot() const { return core.snapshot(); }
    Relay frozen_core() const { return core; }
    void set_selector(std::function<Plan(const Game&,int,const Plan&)> s) { selector=std::move(s); }
    Plan act(const Game& g,Action (&a)[4],Phase& phase,Retention& log,bool enable=true) {
        if (enable && mode!='K' && saved.until>=0) {
            const auto tick=Clock::now();
            log.planned_for=saved.until;
            log.receiver=saved.release.receiver;
            saved.progress=g.t-saved.start;
            const int index=saved.progress-1;
            if (index>=0 && index<int(saved.players.size()))
                log.deviated=!same_ball(g,saved.ball[index]) ||
                    !same_player(track(g,0),saved.players[index][0]) ||
                    !same_player(track(g,1),saved.players[index][1]);
            const unsigned ready=eligible(g);
            if (ready&(1<<saved.release.receiver) && !(ready&12) &&
                (g.t>=saved.until || !saved.release.certified)) {
                log.event="received";
                saved.until=-1;
            } else if (g.t>=saved.until) {
                log.event="expired";
                saved.until=-1;
            } else if (!saved.release.certified) {
                log.event=verify(g,saved.until-g.t,log.margin);
                if (std::string_view(log.event)=="retained") {
                    a[0]=saved.moves[0]; a[1]=saved.moves[1];
                    log.us=micros(tick);
                    return {};
                }
                saved.until=-1;
            } else {
                log.event=log.deviated ? "certificate_observation_changed" : "certified_lease";
                if (log.deviated && !same_ball(g,saved.ball[index])) saved.until=-1;
            }
            log.us=micros(tick);
        }
        Plan p=core.act(g,a,phase,selector);
        if (enable && mode!='K' && p.receiver>=0 && !p.shot && !phase.fallback &&
            (p.kx||p.ky) && p.eta>0 && !(eligible(g)&12)) {
            saved.set(g,p,a);
            if (log.planned_for<0 || std::string_view(log.event)=="received") log.event="stored";
        }
        return p;
    }
};
}  // namespace p2
