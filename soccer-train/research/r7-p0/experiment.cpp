#include "relay.hpp"
#include <chrono>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

namespace pitch {
void act(const int64_t*, int64_t*);
}

using namespace r7;

void raw_obs(const soccer::Obs& o, int64_t r[30]) {
    const i64 first[]={o.t,o.left,o.my_score,o.opp_score,o.mate_msg,o.bx,o.by,o.bvx,o.bvy};
    std::copy(std::begin(first),std::end(first),r);
    for (int p=0; p<4; ++p) {
        const auto& f=o.pl[p];
        const i64 row[]={f.x,f.y,f.vx,f.vy,f.cd};
        std::copy(std::begin(row),std::end(row),r+9+p*5);
    }
    r[29]=o.idx;
}

Action astra(const Game& g, int p) {
    int64_t r[30], a[5];
    raw_obs(g.observe(p),r);
    pitch::act(r,a);
    Action action{a[0],a[1],a[2],a[3],a[4]};
    if (!Game::action_in_range(action)) throw std::runtime_error("Astra output out of range");
    return action;
}

struct Initial {
    const char* family;
    Vec b;
    std::array<Vec,4> pp, vv;
};

Initial make_initial(int id, soccer::u64 seed) {
    const Initial original={"original",{5000,4000},
                            {{{5000,4475},{8000,2912},{10170,4000},{2500,4000}}},
                            {{{0,0},{0,350},{-350,0},{0,0}}}};
    if (id<0) return original;
    const Initial patterns[]={
        original, original,
        {"backfield",{2600,3400},{{{2600,3875},{5100,1420},{6250,3250},{3350,6610}}},
                                {{{0,0},{40,180},{-245,25},{-70,-180}}}},
        {"lateral",{6100,1470},{{{6100,1945},{7630,4200},{8510,2240},{4950,4730}}},
                               {{{25,-20},{-110,-235},{-240,-50},{105,-155}}}},
        {"pressure",{6500,5200},{{{6500,5675},{8700,4220},{5550,2750},{9930,6630}}},
                                {{{40,-30},{-65,100},{90,225},{-180,-115}}}},
        {"flank",{8610,1190},{{{8610,1665},{10250,3200},{7610,2100},{10750,5670}}},
                             {{{0,-40},{-85,-180},{180,-160},{-120,-105}}}},
    };
    soccer::SplitMix64 rng(seed);
    auto jitter=[&](int cells) { return int(rng.next()%soccer::u64(2*cells+1))-cells; };
    const int family=id/6;
    Initial s=patterns[family];
    if (family==0) s.family="position";
    if (family==1) s.family="velocity";
    if (family!=1) {
        const Vec shift{double(jitter(205)),double(jitter(225))};
        s.b=s.b+shift;
        s.pp[0]=s.pp[0]+shift+Vec{double(jitter(35)),double(jitter(12))};
        for (int p=1;p<4;++p) s.pp[p]=s.pp[p]+shift+Vec{double(jitter(250)),double(jitter(245))};
    }
    if (family!=0) {
        for (Vec& v:s.vv) v=v+Vec{double(jitter(125)),double(jitter(125))};
    }
    if (id%2 && family>=2) {
        s.b.y=8000-s.b.y;
        for (int p=0;p<4;++p) { s.pp[p].y=8000-s.pp[p].y; s.vv[p].y=-s.vv[p].y; }
    }
    return s;
}

Game match(const Initial& s, soccer::u64 seed) {
    Game g(soccer::Config{},seed,0,true);
    g.bx=s.b.x; g.by=s.b.y; g.bvx=g.bvy=0;
    g.events.clear();
    if (!inside(g,s.b,g.cfg.rb)) throw std::runtime_error("initial ball outside");
    for (int p=0;p<4;++p) {
        g.px[p]=s.pp[p].x; g.py[p]=s.pp[p].y;
        g.pvx[p]=s.vv[p].x; g.pvy[p]=s.vv[p].y;
        if (!inside(g,s.pp[p],g.cfg.rp) || (s.pp[p]-s.b).norm()<g.cfg.rp+g.cfg.rb)
            throw std::runtime_error("illegal initial player position");
        for (int q=0;q<p;++q)
            if ((s.pp[p]-s.pp[q]).norm()<2*g.cfg.rp) throw std::runtime_error("initial overlap");
    }
    if (eligible(g)!=1) throw std::runtime_error("A must start with exclusive eligibility");
    return g;
}

void print_state(const Game& g) {
    std::cout << '[' << g.t << ',' << g.score[0] << ',' << g.score[1] << ','
              << g.bx << ',' << g.by << ',' << g.bvx << ',' << g.bvy;
    for (int p=0;p<4;++p)
        std::cout << ',' << g.px[p] << ',' << g.py[p] << ',' << g.pvx[p]
                  << ',' << g.pvy[p] << ',' << g.cd[p];
    std::cout << ']';
}

void print_step(Game& g, const Action (&a)[4], const Plan& plan, const double (&us)[3],
                const Phase& phase) {
    const unsigned ready=eligible(g);
    const size_t start=g.events.size();
    const auto t=g.t;
    const auto tick=Clock::now();
    g.step(a);
    const double physics=micros(tick);
    std::cout << "{\"t\":" << t << ",\"ready\":" << ready << ",\"actions\":[";
    for (int p=0;p<4;++p) {
        if (p) std::cout << ',';
        std::cout << '[' << a[p].ax << ',' << a[p].ay << ',' << a[p].kx << ','
                  << a[p].ky << ',' << a[p].msg << ']';
    }
    std::cout << "],\"plan\":[" << plan.receiver << ',' << plan.eta << ',' << plan.kx << ',' << plan.ky
              << ',' << plan.bank << ',' << plan.shot << ',' << plan.margin << ',' << plan.target.x
              << ',' << plan.target.y << ',' << plan.end.x << ',' << plan.end.y
              << ',' << plan.certified << ',' << plan.threat
              << "],\"us\":[" << us[0] << ',' << us[1] << ',' << us[2] << ',' << physics
              << "],\"phase_us\":[" << phase.generate << ',' << phase.predict << ','
              << phase.verify << ',' << phase.evaluate << ',' << phase.control
              << "],\"events\":[";
    for (size_t i=start; i<g.events.size(); ++i) {
        const auto& e=g.events[i];
        if (i!=start) std::cout << ',';
        std::cout << "[\"" << soccer::EVENT_NAME[e.type] << "\"," << e.t << ',' << e.a
                  << ',' << e.b << ',' << e.c << ',' << e.d << ',' << e.e << ',' << e.f << ']';
    }
    std::cout << "],\"next\":";
    print_state(g);
    std::cout << "}\n";
}

Action press(const Game& g, int p) {
    Vec accel=unit(ball(g)-pos(g,p))*g.cfg.acc_max;
    Action a;
    set_move(a,accel);
    if (eligible(g)&(1<<p)) a.kx=-g.cfg.kick_max;
    a.ax=-a.ax; a.kx=-a.kx;
    return a;
}

void run(int id, const std::string& mode, int steps, int lead, int ax, int ay,
         const std::string& d_type, const std::string& defense) {
    const soccer::u64 seed=7157000+id+1;
    const Initial s=make_initial(id,seed);
    Game g=match(s,seed);
    const bool a1=mode=="Astra4" || mode=="AstraShot" || mode=="AstraBank";
    const bool script=mode=="Script4";
    if (lead>=0) {
        g.t=g.cfg.steps-160;
        g.last_kick_t=g.t;
        g.score[0]=lead;
    }
    std::cout << "{\"mode\":\"" << mode << "\",\"id\":" << id << ",\"family\":\"" << s.family
              << "\",\"seed\":" << seed << ",\"lead\":" << lead << ",\"script_ax\":" << ax
              << ",\"script_ay\":" << ay << ",\"script_d\":\"" << d_type
              << "\",\"defense\":\"" << defense << "\",\"initial\":";
    print_state(g);
    std::cout << "}\n";
    Relay relay(a1 ? 'G' : mode.front());
    for (int t=0;t<steps;++t) {
        Action a[4];
        Plan plan;
        Phase phase;
        double us[3]={};
        auto start=Clock::now();
        if ((a1 || script) && t<4) {
            if (t==0) a[0].kx=800;
            a[1].ay=40;
        } else if (a1 || script) {
            if (t==4 && (eligible(g)&2) && !(eligible(g)&12)) {
                const Motion motion(g);
                const Plan attempt=shot(g,motion,1);
                Plan back;
                for (int speed : {235,400,575,800}) for (int d=0; d<80; ++d) {
                    Vec v=direction(d*2*pi/80)*speed;
                    if (v.x>=0) continue;
                    i64 kx=std::lround(v.x),ky=std::lround(v.y);
                    soccer::clamp_len(kx,ky,g.cfg.kick_max);
                    const Path path(g,kx,ky);
                    consider(g,motion,path,0,1,kx,ky,false,-1,back);
                }
                std::cout << "{\"probe\":true,\"shot\":[" << attempt.kx << ',' << attempt.ky << ','
                          << attempt.eta << ',' << attempt.margin << "],\"back\":[" << back.kx
                          << ',' << back.ky << ',' << back.eta << ',' << back.margin << "]}\n";
                if (script || mode=="AstraShot") {
                    const Path path(g,800,0);
                    plan={1,int(path.frames.size()),{},point(path.frames.back()),800,0,false,true};
                    a[1]={0,40,800,0,0};
                } else if (mode=="AstraBank") {
                    plan=attempt;
                    for (int p=0;p<2;++p) set_move(a[p],support(g,p,plan.end));
                } else {
                    plan=back;
                }
                if (plan.kx || plan.ky) {
                    a[1].kx=plan.kx; a[1].ky=plan.ky;
                    if (!plan.shot) {
                        set_move(a[1],support(g,1,plan.end));
                        set_move(a[0],arrival_accel(g,motion,0,plan.target,plan.eta));
                    }
                }
            } else if (t>4 && mode=="Astra4") {
                plan=relay.act(g,a,phase);
            } else if (t>4 && mode=="AstraBank") {
                const Path path(g,g.bvx,g.bvy);
                const Vec end=point(path.frames.back());
                for (int p=0;p<2;++p) set_move(a[p],support(g,p,end));
            } else if (t>4) {
                a[1].ay=40;
            }
        } else {
            plan=relay.act(g,a,phase);
        }
        us[0]=micros(start);
        if (script) {
            if (t<3) a[2].ax=40;
            else if (t==3) { a[2].ax=-ax; a[2].ay=ay; }
            else if (defense=="brake") {
                a[2]={-40,0,0,0,0};
                a[3]={-40,0,0,0,0};
            } else if (defense=="press") {
                a[2]=press(g,2);
                a[3]=press(g,3);
            }
            if (d_type=="astra" || (defense=="astra" && t>=4)) {
                for (int p=(t>=4 && defense=="astra" ? 2 : 3);p<4;++p) {
                    start=Clock::now();
                    a[p]=astra(g,p);
                    us[p-1]=micros(start);
                }
            }
        } else {
            for (int p=2;p<4;++p) {
                start=Clock::now();
                a[p]=astra(g,p);
                us[p-1]=micros(start);
            }
        }
        print_step(g,a,plan,us,phase);
        if (g.over || (g.events.size() && g.events.back().type==soccer::EV_KICKOFF)) break;
    }
}

// Test all fixed points of the official acceleration clamp with executed C.ax<=-8.
// The no-collision envelope certifies the subsequent shot for arbitrary opponent actions.
void certificate() {
    const auto seed=7157000;
    Game prefix=match(make_initial(-1,seed),seed);
    for (int t=0;t<3;++t) {
        Action a[4]={{0,0,t==0?800:0,0,0},{0,40,0,0,0},{40,0,0,0,0},{}};
        prefix.step(a);
    }
    int tested=0, passed=0;
    double min_gap=1e9;
    for (int ax=-40;ax<=-8;++ax) for (int ay=-40;ay<=40;++ay) {
        i64 x=ax,y=ay;
        soccer::clamp_len(x,y,prefix.cfg.acc_max);
        if (x!=ax || y!=ay) continue;
        Game g=prefix;
        Action fourth[4]={{},{0,40,0,0,0},{-ax,ay,0,0,0},{}};
        g.step(fourth);
        ++tested;
        if (eligible(g)!=2 || g.bx!=8057 || g.by!=4000) continue;
        if (std::any_of(g.events.begin(),g.events.end(),[](const soccer::Event& e) {
            return e.type==soccer::EV_TOUCH || e.type==soccer::EV_BUMP ||
                   (e.type==soccer::EV_KICK && e.a>=2);
        })) continue;
        const Motion m(g);
        const Path path(g,800,0);
        const int n=int(path.frames.size());
        if (path.goal!=1 || !m.free_enemies[n]) continue;
        double clearance, gap=1e9;
        std::array<Vec,horizon+1> a{},b{};
        advance_player(g,pos(g,0),vel(g,0),{},n,path,clearance,&a);
        gap=std::min(gap,clearance);
        advance_player(g,pos(g,1),vel(g,1),{0,40},n,path,clearance,&b);
        gap=std::min(gap,clearance);
        for (int i=1;i<=n;++i) {
            gap=std::min({gap,(a[i]-b[i]).norm()-2*g.cfg.rp,
                          enemy_gap(g,m,a[i],i,2*g.cfg.rp,false,true),
                          enemy_gap(g,m,b[i],i,2*g.cfg.rp,false,true)});
            for (int p=2;p<4;++p) {
                const double max_dx=i==1 ? g.cfg.acc_max : m.outer[i];
                const double max_x=g.px[p]+g.pvx[p]*m.coast[i]+max_dx;
                gap=std::min(gap,path.raw[i].x-max_x-g.cfg.rp-g.cfg.rb);
                if (i<n) gap=std::min(gap,path.frames[i-1].x-max_x-g.cfg.kick_reach);
            }
        }
        if (gap>0) ++passed;
        else if (passed==tested-1) std::cerr << "first gap failure at " << ax << ',' << ay << ": " << gap << '\n';
        min_gap=std::min(min_gap,gap);
    }
    std::cout << "{\"tested\":" << tested << ",\"certified\":" << passed
              << ",\"min_gap\":" << min_gap << "}\n";
}

int main(int argc, char** argv) {
    try {
        std::cout << std::fixed << std::setprecision(3);
        if (argc==2 && std::string(argv[1])=="certificate") {
            certificate();
            return 0;
        }
        if (argc==2 && std::string(argv[1])=="protocol") {
            const auto s=make_initial(-1,7157000);
            for (int p=2;p<4;++p) {
                Game g=match(s,7157000);
                g.t=77; g.score[0]=1; g.score[1]=2;
                g.by+=1150; g.bvx=-471; g.bvy=123;
                g.msg[p^1]=12+p;
                if (p==2) { g.px[p]=g.bx+475; g.py[p]=g.by; }
                const auto obs=g.observe(p);
                const auto a=astra(g,p);
                std::cout << soccer::protocol_header(g.cfg,obs.idx,10,1000)
                          << soccer::protocol_step(obs)
                          << a.ax << ' ' << a.ay << ' ' << a.kx << ' ' << a.ky << ' ' << a.msg << '\n';
            }
            return 0;
        }
        if (argc!=4 && argc!=5 && argc!=8) throw std::runtime_error("usage: experiment MODE ID STEPS [LEAD | AX AY D RESPONSE]");
        const std::string mode=argv[1];
        const int id=std::stoi(argv[2]), steps=std::stoi(argv[3]);
        if ((mode!="D" && mode!="B" && mode!="G" && mode!="Astra4" && mode!="AstraShot" &&
             mode!="AstraBank" && mode!="Script4") ||
            id<-1 || id>=36 || steps<1 || steps>300) throw std::runtime_error("bad experiment options");
        run(id,mode,steps,argc==5?std::stoi(argv[4]):-1,argc==8?std::stoi(argv[4]):-40,
            argc==8?std::stoi(argv[5]):0,argc==8?argv[6]:"idle",argc==8?argv[7]:"press");
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
