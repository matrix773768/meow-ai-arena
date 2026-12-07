#define main r7p1_entry
#include "../r7-p1/experiment.cpp"
#undef main
#include "pressure.hpp"
#if __has_include("lookahead.hpp")
#include "lookahead.hpp"
#endif
#include <sstream>
#include <tuple>

namespace {
using namespace p2;

void opponents(const Game& g,char foe,Action (&a)[4],double (&us)[3]) {
    if (foe=='A') respond(g,a,us);
    else {
        const auto tick=Clock::now();
        challenger(g,foe,a);
        us[1]=micros(tick);
    }
}

struct Scan {
    Plan best, credible;
    ProbeCounts counts;
    int certified=0, known=0;
};

Scan scan(const Game& g,int holder,bool expanded) {
    Scan out;
    const Motion m(g);
    std::set<std::pair<i64,i64>> samples;
    for (const auto& k:kick_samples(g,m,holder,true)) samples.insert(k);
    if (expanded) {
        for (int speed : {170,285,490,680,800}) for (int i=0;i<144;++i) {
            const Vec v=direction(i*2*pi/144)*speed;
            i64 kx=std::lround(v.x),ky=std::lround(v.y);
            soccer::clamp_len(kx,ky,g.cfg.kick_max);
            samples.emplace(kx,ky);
        }
    }
    for (const auto& [kx,ky]:samples) {
        const Path path(g,kx,ky);
        for (int receiver=0;receiver<2;++receiver) {
            const int limit=expanded?27:21;
            Plan best, trusted;
            consider(g,m,path,receiver,holder,kx,ky,true,-1,best,true,nullptr,-1e9,limit,&out.counts);
            consider(g,m,path,receiver,holder,kx,ky,true,-1,trusted,true,nullptr,65,limit);
            if (best.receiver<0) continue;
            out.certified+=best.certified;
            out.known+=trusted.receiver>=0;
            auto update=[](Plan& a,const Plan& b) {
                if (b.receiver>=0 && (b.certified>a.certified ||
                    (b.certified==a.certified && b.score>a.score))) a=b;
            };
            update(out.best,best);
            update(out.credible,trusted);
        }
    }
    return out;
}

void write_plan(std::ostream& out,const Plan& p) {
    out << '[' << p.receiver << ',' << p.eta << ',' << p.kx << ',' << p.ky << ',' << p.bank
        << ',' << p.shot << ',' << p.margin << ',' << p.target.x << ',' << p.target.y
        << ',' << p.end.x << ',' << p.end.y << ',' << p.certified << ',' << p.threat << ']';
}

bool loses(const Game& g,size_t before,bool final_goal) {
    if (!final_goal && (eligible(g)&12)) return true;
    for (size_t i=before;i<g.events.size();++i) {
        const auto& e=g.events[i];
        if (e.type==soccer::EV_STALL || (e.type==soccer::EV_GOAL && e.a==1) ||
            ((e.type==soccer::EV_KICK || e.type==soccer::EV_TOUCH) && e.a>=2)) return true;
    }
    return false;
}

struct ReleaseResult { int safely=0,goal=0,received=0; };

// Offline branch with the chosen release, fixed verified movement through its ETA, then live L.
ReleaseResult fork_release(Game g,const Relay& planted,int holder,const Plan& p,char foe,int limit=30) {
    ReleaseResult result;
    if (p.receiver<0) return result;
    const Motion m(g);
    Action moves[4];
    if (p.shot) for (int j=0;j<2;++j) set_move(moves[j],support(g,j,p.end));
    else {
        set_move(moves[p.receiver],arrival_accel(g,m,p.receiver,p.target,p.eta));
        set_move(moves[p.receiver^1],support(g,p.receiver^1,p.end));
    }
    Control next('L',planted);
    for (int n=0;n<limit && !g.over;++n) {
        if (eligible(g)&12) break;
        Action a[4];
        if (n<p.eta) {
            a[0]=moves[0]; a[1]=moves[1];
            if (!n) { a[holder].kx=p.kx; a[holder].ky=p.ky; }
        } else {
            Phase phase; Retention log;
            next.act(g,a,phase,log);
        }
        double us[3]={};
        opponents(g,foe,a,us);
        const size_t before=g.events.size();
        const int goal=g.step(a);
        if (loses(g,before,goal>=0)) break;
        if (goal==0) { result.goal=n+1; break; }
        ++result.safely;
        if (n+1==p.eta && !p.shot && eligible(g)&(1<<p.receiver)) result.received=1;
        if (finished(g)) break;
    }
    return result;
}

void diagnostic(std::ostream& out,const Game& g,const Relay& frozen,const Plan& k,
                const Game& start,char foe) {
    const auto snap=frozen.snapshot();
    const unsigned mask=eligible(g);
    const int h=(mask&1) && (!(mask&2) || snap.preferred!=1) ? 0 : (mask&2) ? 1 : -1;
    if (h<0) throw std::logic_error("no holder on diagnostic root");
    const Scan base=scan(g,h,false), wide=scan(g,h,true);
    Control same('L',frozen);
    Action a[4]; Phase phase; Retention log;
    const Plan l=same.act(g,a,phase,log);
    out << "{\"root_t\":" << g.t << ",\"holder\":" << h << ",\"initial_t\":" << start.t
        << ",\"snapshot\":";
    snap.print(out);
    out << ",\"initial\":";
    print_state(g);
    out << ",\"state_extra\":";
    full_state(out,g);
    out << ",\"k\":";
    write_plan(out,k);
    out << ",\"l_fresh\":";
    write_plan(out,l);
    for (const auto& [label,s]:{std::make_pair("budget",base),std::make_pair("expanded",wide)}) {
        out << ",\"" << label << "\":{\"certified\":" << s.certified << ",\"at_least_65\":" << s.known
            << ",\"best\":";
        write_plan(out,s.best);
        out << ",\"credible\":";
        write_plan(out,s.credible);
        const auto& c=s.counts;
        out << ",\"gates\":[" << c.near << ',' << c.cooling << ',' << c.wall << ',' << c.endpoint
            << ',' << c.body << ',' << c.teammate << ',' << c.feasible << ',' << c.risky << "]}";
    }
    const Plan& candidate=wide.best.certified ? wide.best : wide.credible;
    const auto rollout=fork_release(g,frozen,h,candidate,foe);
    out << ",\"foe\":\"" << foe << "\",\"expanded_actual\":[" << rollout.safely << ','
        << rollout.goal << ',' << rollout.received << "]}\n";
}

Initial scene_from(int scene,soccer::u64 seed) {
    if (scene<36) return make_initial(scene,seed);
    Initial s=make_initial((scene-36)%6*6+(scene-36)/6,seed);
    s.family="confirmation";
    soccer::SplitMix64 rng(seed^0xbca81204u);
    const Vec shift{double(rng.jitter(200)),double(rng.jitter(180))};
    s.b=s.b+shift;
    for (int p=0;p<4;++p) {
        s.pp[p]=s.pp[p]+shift;
        s.vv[p]=s.vv[p]+Vec{double(rng.jitter(65)),double(rng.jitter(60))};
    }
    return s;
}

void trial(char mode,char foe,int scene,int remaining,int limit,int lead,
           const std::string& variant,const std::set<int>& roots) {
    const soccer::u64 seed=scene<36 ? 7157000+scene+1 : 261207900+128*(scene-36);
    const Initial initial=scene_from(scene,seed);
    Game g=match(initial,seed);
    g.t=g.cfg.steps-remaining; g.last_kick_t=g.t;
    g.score[0]=std::max(0,lead);
    g.score[1]=std::max(0,-lead);
    const Game start=g;
    header(g,mode,scene,initial.family,limit,variant);
    Control policy(mode,(variant=="a1" || variant=="a1_base")?'B':'K');
#if __has_include("lookahead.hpp")
    LookResult look;
    if (mode=='R') {
        policy.set_selector([&](const Game& root,int holder,const Plan& p) {
            return lookahead(root,holder,p,look);
        });
    }
#else
    if (mode=='R') throw std::logic_error("lookahead build missing");
#endif
    Game alt;
    Relay alt_relay('K');
    Plan alt_shot;
    int alt_holder=-1;
    Game fork_state;
    Relay fork_relay('K');
    Plan fork_base,fork_r;
    int fork_holder=-1;
    const bool fork_trial=mode=='R' && foe=='A' && lead==0 && limit==300 &&
        (scene==-1 || scene==9 || scene==11 || scene==14 || scene==20 || scene==27);
    std::vector<std::tuple<Game,Relay,Plan>> captured;
    for (int i=0;i<limit;++i) {
        const auto tick=Clock::now();
        Phase phase;
        Retention held;
        Action a[4];
        const bool is_root=roots.count(g.t)>0;
        const Relay before=(is_root || (fork_trial && fork_holder<0)) ? policy.frozen_core():Relay('K');
#if __has_include("lookahead.hpp")
        look={};
#endif
        const Plan selected=policy.act(g,a,phase,held,variant!="a1" || (i>=74 && i<=76));
        double us[3]={micros(tick)};
        if (is_root) {
            if (!phase.gate_checked || phase.shot_search<=0) throw std::logic_error("frozen gate missing");
            captured.emplace_back(g,before,selected);
        }
        std::cout << "{\"note_t\":" << g.t << ",\"retention\":\"" << held.event
                  << "\",\"for\":" << held.planned_for << ",\"receiver\":" << held.receiver
                  << ",\"changed\":" << held.deviated << ",\"margin\":" << held.margin
                  << ",\"retention_us\":" << held.us << ",\"exit\":[" << phase.exit_x << ','
                  << phase.exit_y << ',' << phase.exit_eta << ',' << phase.exit_margin << ']';
#if __has_include("lookahead.hpp")
        std::cout << ",\"look\":";
        look.print(std::cout);
        if (fork_trial && fork_holder<0 && look.changed) {
            fork_holder=(a[0].kx || a[0].ky)?0:1;
            fork_state=g; fork_relay=before; fork_base=look.baseline; fork_r=selected;
        }
#endif
        std::cout << "}\n";
        if (selected.shot && (!selected.certified || !phase.gate_checked ||
            phase.certified_pass || phase.credible_pass || !check_shot(g,selected,a).certified))
            throw std::logic_error("invalid exit shot");
        if (foe!='A' && alt_holder<0 && phase.shot_search>0 && phase.exit_eta>0 &&
            phase.exit_margin>=65 && !selected.shot) {
            const unsigned mask=eligible(g);
            if ((mask&3) && !(mask&12)) {
                alt_holder=selected.receiver>=0 && (mask&(1u<<selected.receiver)) ?
                    selected.receiver : (mask&1 ? 0:1);
                alt=g;
                const Path path(g,phase.exit_x,phase.exit_y);
                alt_shot={alt_holder,phase.exit_eta,{},point(path.frames.back()),phase.exit_x,
                          phase.exit_y,path.bank[phase.exit_eta],true,phase.exit_margin,phase.exit_margin};
            }
        }
        opponents(g,foe,a,us);
        print_step(g,a,selected,us,phase);
        if (finished(g)) break;
    }
    for (const auto& [root,frozen,release]:captured)
        diagnostic(std::cout,root,frozen,release,start,foe);
    if (fork_holder>=0) {
        const auto a=fork_release(fork_state,fork_relay,fork_holder,fork_base,foe,100);
        const auto b=fork_release(fork_state,fork_relay,fork_holder,fork_r,foe,100);
        std::cout << "{\"fork_t\":" << fork_state.t << ",\"base\":[" << a.safely << ',' << a.goal
                  << "],\"r\":[" << b.safely << ',' << b.goal << "],\"base_plan\":";
        write_plan(std::cout,fork_base);
        std::cout << ",\"r_plan\":";
        write_plan(std::cout,fork_r);
        std::cout << "}\n";
    }
    if (alt_holder>=0) {
        const auto b=fork_release(alt,alt_relay,alt_holder,alt_shot,foe);
        Action moves[4];
        for (int p=0;p<2;++p) set_move(moves[p],support(alt,p,alt_shot.end));
        std::cout << "{\"offline_shot_at\":" << alt.t << ",\"safely\":" << b.safely
                  << ",\"goal\":" << b.goal << ",\"shot\":";
        write_plan(std::cout,alt_shot);
        std::cout << ",\"strict_check\":";
        write_check(std::cout,check_shot(alt,alt_shot,moves));
        std::cout << "}\n";
    }
}
}  // namespace

int main(int argc,char** argv) {
    try {
        if (argc!=9) throw std::invalid_argument("mode foe scene remaining limit lead variant roots_csv");
        std::cout << std::fixed << std::setprecision(3);
        std::set<int> roots;
        std::stringstream list(argv[8]);
        for (std::string value; std::getline(list,value,',');) if (value!="-") roots.insert(std::stoi(value));
        trial(argv[1][0],argv[2][0],std::stoi(argv[3]),std::stoi(argv[4]),std::stoi(argv[5]),
              std::stoi(argv[6]),argv[7],roots);
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
