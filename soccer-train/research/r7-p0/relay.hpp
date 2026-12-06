#pragma once

#include "soccer.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <vector>

namespace r7 {
using soccer::Action;
using soccer::BallPt;
using soccer::Game;
using soccer::i64;
constexpr int horizon = 30;
constexpr double pi = 3.141592653589793;
using Clock = std::chrono::steady_clock;
inline double micros(Clock::time_point start) {
    return std::chrono::duration<double,std::micro>(Clock::now()-start).count();
}
struct Phase {
    double generate=0, predict=0, verify=0, evaluate=0, control=0;
};

struct Vec {
    double x = 0, y = 0;
    Vec operator+(Vec b) const { return {x+b.x, y+b.y}; }
    Vec operator-(Vec b) const { return {x-b.x, y-b.y}; }
    Vec operator*(double k) const { return {x*k, y*k}; }
    double norm() const { return std::hypot(x,y); }
    double dot(Vec b) const { return x*b.x + y*b.y; }
};

inline Vec ball(const Game& g) { return {double(g.bx),double(g.by)}; }
inline Vec pos(const Game& g, int p) { return {double(g.px[p]),double(g.py[p])}; }
inline Vec vel(const Game& g, int p) { return {double(g.pvx[p]),double(g.pvy[p])}; }
inline Vec point(const BallPt& b) { return {double(b.x),double(b.y)}; }
inline Vec unit(Vec v) { return v * (1 / std::max(1., v.norm())); }
inline Vec bounded(Vec v, double max) { return v * std::min(1., max / std::max(1., v.norm())); }
inline Vec direction(double a) { return {std::cos(a), std::sin(a)}; }
inline unsigned eligible(const Game& g) {
    unsigned mask = 0;
    for (int p=0; p<4; ++p) {
        const i64 dx = g.px[p]-g.bx, dy = g.py[p]-g.by;
        if (!g.cd[p] && dx*dx+dy*dy <= g.cfg.kick_reach*g.cfg.kick_reach) mask |= 1u<<p;
    }
    return mask;
}

struct Motion {
    double coast[horizon+1] = {}, radius[horizon+1] = {}, outer[horizon+1] = {};
    bool free_enemies[horizon+1] = {};
    explicit Motion(const Game& g) {
        double friction = double(g.cfg.pf_n) / g.cfg.pf_d, weight = 1;
        for (int t=1; t<=horizon; ++t) {
            coast[t] = coast[t-1] + weight;
            radius[t] = radius[t-1] + g.cfg.acc_max * coast[t];
            outer[t] = outer[t-1] + 41*coast[t] + 1.5*coast[t-1];
            weight *= friction;
        }
        free_enemies[0]=true;
        for (int t=1; t<=horizon; ++t) {
            const Vec c=pos(g,2)+vel(g,2)*coast[t], d=pos(g,3)+vel(g,3)*coast[t];
            const i64 padded=g.cfg.rp+i64(std::ceil(outer[t]))+1;
            free_enemies[t]=free_enemies[t-1] && inside_at_radius(g,c,padded) &&
                inside_at_radius(g,d,padded) && (c-d).norm()>2*(outer[t]+g.cfg.rp);
        }
    }
private:
    static bool inside_at_radius(const Game& g, Vec p, i64 r) {
        for (int j=0;j<g.nwalls;++j) {
            const auto& w=g.walls[j];
            if (w.a*p.x+w.b*p.y-w.c <= r*std::hypot(double(w.a),double(w.b))) return false;
        }
        return true;
    }
};

inline bool inside(const Game& g, Vec p, i64 radius) {
    for (int j=0; j<g.nwalls; ++j) {
        const auto& w = g.walls[j];
        const i64 need = j<4 ? radius : soccer::isqrt(2*radius*radius);
        if (w.a*p.x+w.b*p.y-w.c < need) return false;
    }
    return true;
}

struct Path {
    std::vector<BallPt> frames;
    std::array<Vec, horizon+1> raw{};
    std::array<bool, horizon+1> bank{};
    int goal = 0;
    Path(const Game& g, i64 kx, i64 ky) {
        goal = soccer::predict_ball(g.cfg,g.bx,g.by,kx,ky,horizon,frames);
        i64 x=g.bx, y=g.by;
        for (int n=1; n<=int(frames.size()); ++n) {
            const auto& b=frames[n-1];
            raw[n] = {double(x+kx), double(y+ky)};
            const bool goal_frame = goal && n==int(frames.size());
            i64 rx=x+kx, ry=y+ky, vx=kx, vy=ky;
            bank[n] = bank[n-1] || (!goal_frame &&
                soccer::wall_collide(g.walls,g.nwalls,g.gy0,g.gy1,true,g.cfg.rb,
                                     g.cfg.e_wall_n,g.cfg.e_wall_d,rx,ry,vx,vy));
            x=b.x; y=b.y; kx=b.vx; ky=b.vy;
        }
    }
};

// Free-motion outer disk with padding for integer truncation. Wall and player
// collisions can invalidate this model. Raw endpoints test touch before wall handling.
inline double enemy_gap(const Game& g, const Motion& m, Vec b, int n, double reach,
                        bool require_cooldown, bool strict=false) {
    double gap=1e6;
    for (int p=2; p<4; ++p) {
        if (require_cooldown && g.cd[p]>n) continue;
        Vec center=pos(g,p)+vel(g,p)*m.coast[n];
        const double radius=strict ? m.outer[n] : m.radius[n]+8*n;
        gap=std::min(gap,(b-center).norm()-radius-reach);
    }
    return gap;
}

struct Plan {
    int receiver=-1, eta=0;
    Vec target, end;
    i64 kx=0, ky=0;
    bool bank=false, shot=false;
    double margin=-1e6, score=-1e9;
    bool certified=false;
    double threat=0;
};

inline void set_move(Action& a, Vec acc) {
    a.ax=std::lround(acc.x);
    a.ay=std::lround(acc.y);
}

inline Vec arrival_accel(const Game& g, const Motion& m, int p, Vec target, int n) {
    Vec coast=pos(g,p)+vel(g,p)*m.coast[n];
    return bounded((target-coast)*(g.cfg.acc_max/m.radius[n]),g.cfg.acc_max);
}

// Verify the reception schedule in individual integer motion, including wall clipping.
inline Vec advance_player(const Game& g, Vec start, Vec velocity, Vec accel,
                          int n, const Path& path, double& clearance,
                          std::array<Vec,horizon+1>* route=nullptr) {
    i64 x=start.x, y=start.y, vx=velocity.x, vy=velocity.y;
    i64 ax=std::lround(accel.x), ay=std::lround(accel.y);
    soccer::clamp_len(ax,ay,g.cfg.acc_max);
    clearance=1e6;
    for (int i=1; i<=n; ++i) {
        vx+=ax; vy+=ay; x+=vx; y+=vy;
        const Vec prewall{double(x),double(y)};
        soccer::wall_collide(g.walls,g.nwalls,g.gy0,g.gy1,false,g.cfg.rp,0,1,x,y,vx,vy);
        const Vec pp{double(x),double(y)};
        if (route) (*route)[i]=prewall;
        clearance=std::min(clearance,(pp-path.raw[i]).norm()-g.cfg.rp-g.cfg.rb);
        vx=soccer::tdiv(vx*g.cfg.pf_n,g.cfg.pf_d);
        vy=soccer::tdiv(vy*g.cfg.pf_n,g.cfg.pf_d);
    }
    return {double(x),double(y)};
}

inline Vec support(const Game& g, int p, Vec next) {
    // Offer a lateral outlet ahead or behind the reception, favoring separation
    // from both opponents and keeping the release path out of the player's body.
    Vec best=pos(g,p);
    double best_score=-1e9;
    for (int dx : {-1900,0,1900}) for (int dy : {-1650,1650}) {
        Vec q{std::clamp(next.x+dx,650.,g.cfg.w-650.),
              std::clamp(next.y+dy,650.,g.cfg.h-650.)};
        if (!inside(g,q,g.cfg.rp+100)) continue;
        const double space=std::min((q-pos(g,2)).norm(),(q-pos(g,3)).norm());
        const double score=std::min(3400.,space)-.62*(q-pos(g,p)).norm()+.09*q.x;
        if (score>best_score) { best_score=score; best=q; }
    }
    return bounded((best-pos(g,p))*(1./5)-vel(g,p),g.cfg.acc_max);
}

inline double future_threat(const Game& g, const Motion& m, Vec b, int n) {
    if (b.x<6000) return 0;
    double threat=0;
    for (int y : {3230,4000,4770}) {
        Vec aim{g.cfg.w+100.,double(y)};
        Vec v=unit(aim-b)*g.cfg.kick_max, q=b;
        double gap=2000;
        for (int j=1; j+n<=horizon; ++j) {
            q=q+v;
            gap=std::min(gap,enemy_gap(g,m,q,n+j,g.cfg.kick_reach,false));
            if (q.x>g.cfg.w) {
                if (q.y>=g.gy0 && q.y<=g.gy1)
                    threat=std::max(threat,std::clamp((gap+800)/1600,0.,1.));
                break;
            }
            v=v*.97;
        }
    }
    return threat;
}

inline void consider(const Game& g, const Motion& m, const Path& path, int receiver,
                     int holder, i64 kx, i64 ky, bool allow_bank, int preferred, Plan& best,
                     bool use_threat=false, Phase* phase=nullptr) {
    double margin=1e6;
    bool ball_safe=true;
    const int limit=std::min(21,int(path.frames.size()));
    for (int n=1; n<=limit; ++n) {
        if (!allow_bank && path.bank[n]) break;
        if (path.goal && n==int(path.frames.size())) break;
        const Vec b=point(path.frames[n-1]);
        margin=std::min({margin,enemy_gap(g,m,path.raw[n],n,g.cfg.rp+g.cfg.rb,false),
                         enemy_gap(g,m,b,n,g.cfg.kick_reach,true)});
        ball_safe=ball_safe && m.free_enemies[n] &&
            enemy_gap(g,m,path.raw[n],n,g.cfg.rp+g.cfg.rb,false,true)>0 &&
            enemy_gap(g,m,b,n,g.cfg.kick_reach,true,true)>0;
        const int cd = kx||ky ? (holder==receiver ? g.cfg.kick_cooldown+1 : int(g.cd[receiver]))
                             : int(g.cd[receiver]);
        if (n<cd) continue;
        const Vec coast=pos(g,receiver)+vel(g,receiver)*m.coast[n];
        if ((coast-b).norm()>m.radius[n]+g.cfg.kick_reach+15*n) continue;
        const double threat=use_threat ? future_threat(g,m,b,n) : 0;
        const double outlet=holder>=0 && holder!=receiver
            ? std::min(0.,1600.-std::abs((pos(g,holder)+vel(g,holder)*m.coast[n]-b).norm()-2200.)) : 0;
        const double score=std::clamp(margin,-2500.,1800.)*.65 - 32*n
             + .1*(b.x-g.bx) + (receiver==holder ? -470 : 0)
             + (receiver==preferred ? 95 : 0) - (path.bank[n] ? 45 : 0)
             + .15*outlet + 470*threat;
        const bool could_certify=holder>=0 && ball_safe && !(eligible(g)&12);
        if (best.receiver>=0 && ((!could_certify && best.certified) ||
            (best.certified==could_certify && score<=best.score))) continue;
        const Vec near=unit(coast-b);
        const double a=std::atan2(near.y,near.x);
        for (double bend : {0.,.55,-.55,1.15,-1.15,pi}) {
            const Vec target=b+direction(a+bend)*(g.cfg.kick_reach-16);
            if (!inside(g,target,g.cfg.rp)) continue;
            const auto start=Clock::now();
            double clearance;
            std::array<Vec,horizon+1> route{};
            const Vec arrived=advance_player(g,pos(g,receiver),vel(g,receiver),
                arrival_accel(g,m,receiver,target,n),n,path,clearance,&route);
            bool fits=(arrived-b).norm()<=g.cfg.kick_reach-2 && clearance>=2;
            bool certified=could_certify;
            // Verify both runners together in integer coordinates without opponents.
            if (fits && holder>=0) {
                std::array<Vec,horizon+1> outgoing{};
                const int other=receiver^1;
                advance_player(g,pos(g,other),vel(g,other),support(g,other,b),n,path,clearance,&outgoing);
                for (int i=1; i<=n; ++i) {
                    clearance=std::min(clearance,(outgoing[i]-route[i]).norm()-2*g.cfg.rp);
                    certified=certified &&
                        enemy_gap(g,m,route[i],i,2*g.cfg.rp,false,true)>0 &&
                        enemy_gap(g,m,outgoing[i],i,2*g.cfg.rp,false,true)>0;
                }
                fits=clearance>=2;
            }
            if (phase) phase->verify+=micros(start);
            if (!fits || (best.receiver>=0 && (best.certified>certified ||
                (best.certified==certified && best.score>=score)))) continue;
            best={receiver,n,target,b,kx,ky,path.bank[n],false,margin,score};
            best.certified=certified;
            best.threat=threat;
            break;
        }
    }
}

inline Plan shot(const Game& g, const Motion& m, int holder, Phase* phase=nullptr) {
    Plan best;
    for (int wall : {0,-1,1}) for (int y=3050; y<=4950; y+=50) {
        auto clock=Clock::now();
        double aim=y;
        // Mirrored aim, stretched to account for normal restitution on horizontal walls.
        if (wall<0) aim=g.cfg.rb-(y-g.cfg.rb)*1.25;
        if (wall>0) aim=(g.cfg.h-g.cfg.rb)+(g.cfg.h-g.cfg.rb-y)*1.25;
        Vec end{g.cfg.w+40.,aim};
        Vec v=unit(end-ball(g))*g.cfg.kick_max;
        i64 kx=std::lround(v.x), ky=std::lround(v.y);
        soccer::clamp_len(kx,ky,g.cfg.kick_max);
        if (phase) phase->generate+=micros(clock);
        clock=Clock::now();
        const Path path(g,kx,ky);
        if (phase) phase->predict+=micros(clock);
        const int n=int(path.frames.size());
        if (path.goal!=1 || path.bank[n]!=(wall!=0)) continue;
        end=point(path.frames.back());
        double gap=1e6;
        for (int i=1; i<=n; ++i) {
            gap=std::min(gap,enemy_gap(g,m,path.raw[i],i,g.cfg.rp+g.cfg.rb,false));
            if (i<n) gap=std::min(gap,enemy_gap(g,m,point(path.frames[i-1]),i,g.cfg.kick_reach,true));
        }
        bool certified=m.free_enemies[n] && !(eligible(g)&12);
        for (int i=1;i<=n && certified;++i)
            certified=enemy_gap(g,m,path.raw[i],i,g.cfg.rp+g.cfg.rb,false,true)>0 &&
                (i==n || enemy_gap(g,m,point(path.frames[i-1]),i,g.cfg.kick_reach,true,true)>0);
        clock=Clock::now();
        std::array<Vec,horizon+1> routes[2]{};
        for (int p=0; p<2; ++p) {
            double clearance;
            advance_player(g,pos(g,p),vel(g,p),support(g,p,end),n,path,clearance,&routes[p]);
            gap=std::min(gap,clearance);
        }
        for (int i=1;i<=n;++i) {
            gap=std::min(gap,(routes[0][i]-routes[1][i]).norm()-2*g.cfg.rp);
            for (int p=0;p<2 && certified;++p)
                certified=enemy_gap(g,m,routes[p][i],i,2*g.cfg.rp,false,true)>0;
        }
        if (phase) phase->verify+=micros(clock);
        certified=certified && gap>0;
        if (certified>best.certified || (certified==best.certified && gap>best.margin)) {
            best={holder,n,{},end,kx,ky,path.bank[n],true,gap,gap};
            best.certified=certified;
        }
    }
    return best;
}

class Relay {
    char mode;
    int preferred=-1;
    bool shooting=false;
    bool active=false;
    Vec shot_end;
    BallPt expected{};
    int lease_until=-1;
    std::array<Action,2> certified_moves{};
    std::vector<BallPt> certified_ball;
    int certified_start=-1;
public:
    explicit Relay(char mode_) : mode(mode_) {}

    Plan act(const Game& g, Action actions[4], Phase& phase) {
        const auto tick=Clock::now();
        const Motion m(g);
        const unsigned ready=eligible(g);
        if (g.t<lease_until && !(ready&12)) {
            const auto& predicted=certified_ball[g.t-certified_start-1];
            if (g.bx==predicted.x && g.by==predicted.y &&
                g.bvx==predicted.vx && g.bvy==predicted.vy) {
                const auto control=Clock::now();
                for (int p=0;p<2;++p) actions[p]=certified_moves[p];
                phase.control=micros(control);
                phase.evaluate=std::max(0.,micros(tick)-phase.control);
                return {};
            }
        }
        lease_until=-1;
        const int holder=(ready&1) && (!(ready&2) || preferred!=1) ? 0 : (ready&2) ? 1 : -1;
        Plan plan;
        if (holder>=0) {
            active=true;
            if (mode=='G' && !(ready&12)) plan=shot(g,m,holder,&phase);
            if (plan.shot && plan.margin>=65) {
                shooting=true;
                shot_end=plan.end;
                expected=Path(g,plan.kx,plan.ky).frames.front();
            } else {
                shooting=false;
                plan={};
                // Search both teammates with identical samples in D, B, and G.
                const auto gen=Clock::now();
                std::vector<std::pair<i64,i64>> kicks;
                for (int speed : {235,400,575,800}) {
                    auto add=[&](Vec aim) {
                        Vec v=unit(aim)*speed;
                        i64 kx=std::lround(v.x), ky=std::lround(v.y);
                        soccer::clamp_len(kx,ky,g.cfg.kick_max);
                        if (kx||ky) kicks.emplace_back(kx,ky);
                    };
                    for (int d=0;d<80;++d) add(direction(d*2*pi/80)*100);
                    for (int n : {3,6,10,15}) {
                        Vec q=pos(g,holder^1)+vel(g,holder^1)*m.coast[n];
                        add(q-ball(g));
                        if (mode!='D') {
                            add(Vec{q.x,g.cfg.rb-(q.y-g.cfg.rb)*1.25}-ball(g));
                            add(Vec{q.x,g.cfg.h-g.cfg.rb+(g.cfg.h-g.cfg.rb-q.y)*1.25}-ball(g));
                        }
                    }
                }
                phase.generate+=micros(gen);
                for (const auto& [kx,ky]:kicks) {
                    const auto predict=Clock::now();
                    const Path path(g,kx,ky);
                    phase.predict+=micros(predict);
                    consider(g,m,path,holder^1,holder,kx,ky,mode!='D',-1,plan,mode=='G',&phase);
                    if (mode!='D') consider(g,m,path,holder,holder,kx,ky,true,-1,plan,mode=='G',&phase);
                }
                if (plan.receiver<0 && mode!='D') {
                    // No verified receiver path. Try a short self pass toward open space.
                    Vec v=unit(unit(ball(g)-pos(g,2))+unit(ball(g)-pos(g,3))
                               +unit(Vec{6000,4000}-ball(g))*.85)*260;
                    if (v.norm()<1) v={250,0};
                    plan={holder,6,ball(g)+v*5,ball(g)+v*5,
                          std::lround(v.x),std::lround(v.y),false,false,-1e6,-1e9};
                    const Path path(g,plan.kx,plan.ky);
                    if (path.goal) plan.kx=plan.ky=0;
                }
                preferred=plan.receiver;
            }
            actions[holder].kx=plan.kx;
            actions[holder].ky=plan.ky;
        } else {
            shooting=shooting && g.bx==expected.x && g.by==expected.y &&
                g.bvx==expected.vx && g.bvy==expected.vy && !(ready&12);
            const auto predict=Clock::now();
            const Path path(g,g.bvx,g.bvy);
            phase.predict+=micros(predict);
            if (shooting) expected=path.frames.front();
            else for (int p=0; p<2; ++p)
                consider(g,m,path,p,-1,0,0,true,preferred,plan,mode=='G',&phase);
        }
        const auto control=Clock::now();
        if (shooting && !(ready&12)) {
            for (int p=0; p<2; ++p) set_move(actions[p],support(g,p,shot_end));
        } else if (plan.receiver>=0) {
            set_move(actions[plan.receiver],arrival_accel(g,m,plan.receiver,plan.target,plan.eta));
            set_move(actions[plan.receiver^1],support(g,plan.receiver^1,plan.end));
        } else {
            Vec next=ball(g);
            const Path path(g,g.bvx,g.bvy);
            next=point(path.frames[std::min<size_t>(5,path.frames.size()-1)]);
            int p=((pos(g,0)-next).norm()+g.cd[0]*95 <
                   (pos(g,1)-next).norm()+g.cd[1]*95) ? 0 : 1;
            if (active && preferred>=0 && !(ready&12)) p=preferred;
            set_move(actions[p],bounded((next-pos(g,p))*.25-vel(g,p),g.cfg.acc_max));
            set_move(actions[p^1],support(g,p^1,next));
        }
        // Execute the same integer accelerations the certificate checked.
        // Any mismatch in the observed ball state triggers a new feedback plan.
        if (plan.certified && (plan.kx||plan.ky)) {
            certified_start=g.t;
            lease_until=g.t+plan.eta;
            const auto& path=Path(g,plan.kx,plan.ky);
            certified_ball=path.frames;
            for (int p=0;p<2;++p) {
                certified_moves[p].ax=actions[p].ax;
                certified_moves[p].ay=actions[p].ay;
            }
        }
        phase.control=micros(control);
        phase.evaluate=std::max(0.,micros(tick)-phase.control-phase.generate-phase.predict-phase.verify);
        return plan;
    }
};
}  // namespace r7
