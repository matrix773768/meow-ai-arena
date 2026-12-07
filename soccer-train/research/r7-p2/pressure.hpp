#pragma once
#include "persistence.hpp"

namespace p2 {

inline Vec nudge(const Game& g,int p,Vec target) {
    return bounded((target-pos(g,p))*.29-vel(g,p),g.cfg.acc_max);
}

// The two side assignments minimize projected travel cost and are recomputed from the public state.
inline void challenger(const Game& g,char kind,Action (&a)[4],bool kick=true) {
    const Motion m(g);
    const Path path(g,g.bvx,g.bvy);
    std::array<Vec,2> aim{};
    double eta[2], secondary[2]{};
    const int carrier=(pos(g,0)-ball(g)).norm()<(pos(g,1)-ball(g)).norm()?0:1;
    const Vec outlet=pos(g,1-carrier)+vel(g,1-carrier)*m.coast[4];
    Vec lane=ball(g)*.43+outlet*.57;
    if (kind=='H') {
        const Vec guard{10800,std::clamp(ball(g).y,2950.,5050.)};
        lane=lane*.56+guard*.44;
        lane.x=std::max(lane.x,std::min(11300.,ball(g).x+1000));
    }
    lane.x=std::clamp(lane.x,500.,11450.);
    lane.y=std::clamp(lane.y,500.,7450.);
    for (int p=2;p<4;++p) {
        double best=1e6;
        for (int n=1;n<=12;++n) {
            const Vec b=point(path.frames[std::min<size_t>(n-1,path.frames.size()-1)]);
            const double shortfall=(b-pos(g,p)-vel(g,p)*m.coast[n]).norm()-m.radius[n]-450;
            const double cost=double(n)*105+std::max(0.,shortfall);
            if (cost<best) { best=cost; aim[p-2]=b; }
        }
        eta[p-2]=best+85*g.cd[p];
        secondary[p-2]=(lane-pos(g,p)-vel(g,p)*m.coast[4]).norm()*.6;
    }
    const int hunter=eta[0]+secondary[1]<=eta[1]+secondary[0]?2:3;
    for (int p=2;p<4;++p) {
        const auto mv=nudge(g,p,p==hunter?aim[p-2]:lane);
        set_move(a[p],{-mv.x,mv.y});
    }
    const unsigned mask=eligible(g);
    const int p=mask&(1<<hunter)?hunter:(mask&(1<<(hunter^1))?hunter^1:-1);
    if (!kick || p<0) return;
    double best=-1e9;
    for (int y : {950,2700,3180,4000,4820,5300,7050}) {
        const Vec v=unit(Vec{-320,double(y)}-ball(g))*g.cfg.kick_max;
        i64 kx=std::lround(v.x),ky=std::lround(v.y);
        soccer::clamp_len(kx,ky,g.cfg.kick_max);
        const Path flight(g,kx,ky);
        double room=1500;
        for (int n=1;n<=std::min(6,int(flight.frames.size()));++n) {
            for (int enemy=0;enemy<2;++enemy) {
                const Vec coasting=pos(g,enemy)+vel(g,enemy)*m.coast[n];
                room=std::min(room,(coasting-flight.raw[n]).norm()-m.radius[n]-450);
            }
        }
        const double score=room+(flight.goal==-1 && room>80?1500:0)-.08*std::abs(y-4000);
        if (score>best) { best=score; a[p].kx=-kx; a[p].ky=ky; }
    }
}

}  // namespace p2
