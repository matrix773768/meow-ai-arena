#include "support.hpp"
#include <fstream>
#include <set>

namespace {
struct GateResult {
    bool certified;
    std::array<double,6> margin;
    std::array<int,6> first;
};

GateResult check_shot(const Game& g, const Plan& p, const Action (&a)[4]) {
    const Path path(g,p.kx,p.ky);
    const Motion m(g);
    const int n=int(path.frames.size());
    GateResult check{path.goal==1 && n==p.eta && g.t+n<=g.cfg.steps && !(eligible(g)&12),{},{}};
    check.margin.fill(1e6);
    auto add=[&](int feature, int i, double gap) {
        check.margin[feature]=std::min(check.margin[feature],gap);
        if (gap<=0 && !check.first[feature]) check.first[feature]=i;
    };
    std::array<Vec,horizon+1> routes[2]{};
    for (int i=0;i<2;++i) {
        double clearance;
        advance_player(g,pos(g,i),vel(g,i),{double(a[i].ax),double(a[i].ay)},n,path,clearance,&routes[i]);
        add(5,0,clearance);
    }
    for (int i=1;i<=n;++i) {
        const Vec c=pos(g,2)+vel(g,2)*m.coast[i], d=pos(g,3)+vel(g,3)*m.coast[i];
        for (Vec center : {c,d}) for (int k=0;k<g.nwalls;++k) {
            const auto& w=g.walls[k];
            const double room=(w.a*center.x+w.b*center.y-w.c)/std::hypot(w.a,w.b);
            add(0,i,room-(g.cfg.rp+std::ceil(m.outer[i])+1));
        }
        add(1,i,(d-c).norm()-2*(m.outer[i]+g.cfg.rp));
        add(2,i,enemy_gap(g,m,path.raw[i],i,g.cfg.rp+g.cfg.rb,false,true));
        if (i<n) add(3,i,enemy_gap(g,m,point(path.frames[i-1]),i,g.cfg.kick_reach,true,true));
        for (int p=0;p<2;++p) add(4,i,enemy_gap(g,m,routes[p][i],i,2*g.cfg.rp,false,true));
        add(5,i,(routes[0][i]-routes[1][i]).norm()-2*g.cfg.rp);
    }
    for (double margin:check.margin) check.certified=check.certified && margin>0;
    return check;
}

void write_check(std::ostream& out, const GateResult& c) {
    out << "{\"passed\":" << c.certified << ",\"margin\":[";
    for (int i=0;i<6;++i) out << (i ? "," : "") << c.margin[i];
    out << "],\"first_nonpositive\":[";
    for (int i=0;i<6;++i) out << (i ? "," : "") << c.first[i];
    out << "]}";
}

void full_state(std::ostream& out, const Game& g) {
    out << "{\"messages\":[";
    for (int p=0;p<4;++p) out << (p ? "," : "") << g.msg[p];
    out << "],\"rng\":" << g.rng.s << ",\"last_kick\":" << g.last_kick_t
        << ",\"touch_mask\":" << g.touch_mask << ",\"kick_team\":" << g.kick_team
        << ",\"over\":" << g.over << ",\"match_steps\":" << g.cfg.steps << '}';
}

void header(const Game& g, char mode, int id, const char* family, int limit, const std::string& variant) {
    std::cout << "{\"mode\":\"" << mode << "\",\"id\":" << id << ",\"family\":\"" << family
              << "\",\"seed\":" << g.seed << ",\"lead\":" << g.score[0]-g.score[1]
              << ",\"limit\":" << limit << ",\"variant\":\"" << variant << "\",\"initial\":";
    print_state(g);
    std::cout << ",\"state_extra\":";
    full_state(std::cout,g);
    std::cout << "}\n";
}

bool finished(const Game& g) {
    return g.over || (!g.events.empty() && g.events.back().type==soccer::EV_KICKOFF);
}

struct AuditRoot {
    Game game;
    Relay before, chosen;
    Action release[4];
    Plan plan;
    Phase gate;
};

void respond(const Game& g, Action (&a)[4], double (&us)[3]) {
    for (int p=2;p<4;++p) {
        const auto tick=Clock::now();
        a[p]=astra(g,p);
        us[p-1]=micros(tick);
    }
}

void write_audit(const std::string& prefix, const Game& root, Relay alternate, const Relay& chosen,
                 const Action (&release)[4], const Plan& shot_plan, const Phase& phase, int id, const char* family) {
    const GateResult check=check_shot(root,shot_plan,release);
    if (!phase.gate_checked || phase.certified_pass || phase.credible_pass || !shot_plan.certified || !check.certified)
        throw std::logic_error("invalid possession-first exit");
    const std::string filename=prefix+"_t"+std::to_string(root.t)+".jsonl";
    std::ofstream file(filename);
    if (!file) throw std::runtime_error("cannot create shot audit: "+filename);
    auto* previous=std::cout.rdbuf(file.rdbuf());
    const int limit=std::min<int>(30,root.cfg.steps-root.t);
    header(root,'T',id,family,limit,"audit");
    std::cout << "{\"audit\":true,\"pre_controller\":";
    alternate.snapshot().print(std::cout);
    std::cout << ",\"exit_controller\":";
    chosen.snapshot().print(std::cout);
    std::cout << ",\"release\":[[" << release[0].ax << ',' << release[0].ay << ',' << release[0].kx
              << ',' << release[0].ky << "],[" << release[1].ax << ',' << release[1].ay
              << ',' << release[1].kx << ',' << release[1].ky << "]],\"gate\":["
              << phase.gate_checked << ',' << phase.certified_pass << ',' << phase.credible_pass
              << "],\"eta\":" << shot_plan.eta << ",\"margin\":" << shot_plan.margin << ",\"shot_check\":";
    write_check(std::cout,check);
    std::cout << "}\n";
    Game g=root;
    alternate.set_mode('T');
    for (int i=0;i<limit;++i) {
        Action a[4];
        Phase phase_t;
        const auto tick=Clock::now();
        const Plan p=alternate.act(g,a,phase_t);
        double us[3]={micros(tick)};
        respond(g,a,us);
        print_step(g,a,p,us,phase_t);
        if (finished(g)) break;
    }
    std::cout.rdbuf(previous);
}

// Count unique kick-vector/receiver pairs under identical B rules, from the observed reception state.
void options(const Game& g) {
    const unsigned ready=eligible(g);
    const int holder=ready&1 ? 0 : ready&2 ? 1 : -1;
    std::cout << "{\"options_at\":" << g.t << ",\"ready\":" << ready << ",\"counts\":[";
    const Motion m(g);
    std::set<std::pair<i64,i64>> visited;
    int counts[2][3]={};
    if (holder>=0) for (const auto& [kx,ky]:kick_samples(g,m,holder,true)) {
        if (!visited.emplace(kx,ky).second) continue;
        const Path path(g,kx,ky);
        for (int r=0;r<2;++r) {
            int* count=counts[r==holder];
            Plan p;
            consider(g,m,path,r,holder,kx,ky,true,-1,p);
            if (p.receiver>=0) ++count[0];
            if (p.certified) ++count[1];
            if (p.receiver>=0 && !p.certified) {
                if (p.margin<65) {
                    p={};
                    consider(g,m,path,r,holder,kx,ky,true,-1,p,false,nullptr,65);
                }
                if (p.receiver>=0 && p.margin>=65) ++count[2];
            }
        }
    }
    for (int r=0;r<2;++r) {
        if (r) std::cout << ',';
        std::cout << '[' << counts[r][0] << ',' << counts[r][1] << ',' << counts[r][2] << ']';
    }
    std::cout << "]}\n";
}

void execute(char mode, int id, int remaining, int limit, int ours, int theirs,
             const std::string& variant, const std::string& audit_prefix) {
    const soccer::u64 seed=7157000+id+1;
    const Initial scene=make_initial(id,seed);
    Game g=match(scene,seed);
    g.t=g.cfg.steps-remaining;
    g.last_kick_t=g.t;
    g.score[0]=ours;
    g.score[1]=theirs;
    header(g,mode,id,scene.family,limit,variant);
    Relay relay(mode);
    std::array<Action,2> fixed{};
    std::vector<AuditRoot> audits;
    const auto shot_variant=variant=="coast" || variant=="brake" || variant=="up" || variant=="away";
    for (int tick=0;tick<limit;++tick) {
        if (variant!="matrix" && !shot_variant && (tick==11 || tick==14 || tick==17 ||
                                                 tick==74 || tick==75 || tick==76 || tick==77)) options(g);
        if (tick==11 && variant=="b_take_direct") relay.set_mode('D');
        if (tick==12 && variant=="b_take_direct") relay.set_mode('B');
        if (tick==17 && variant=="b_then_d") relay.set_mode('D');
        const bool can_audit=mode=='K' && (eligible(g)&3)!=0;
        Relay before=can_audit ? relay : Relay('K');
        Action a[4];
        Phase phase;
        const auto start=Clock::now();
        Plan plan=relay.act(g,a,phase);
        if (shot_variant && tick<17) {
            Vec accel{};
            if (variant=="brake") accel=bounded(vel(g,1)*-1,40);
            if (variant=="up") accel={0,-40};
            if (variant=="away") accel={-24,32};
            set_move(a[1],accel);
        }
        if (variant=="b74_fixed" && tick==74) {
            for (int p=0;p<2;++p) fixed[p]={a[p].ax,a[p].ay,0,0,0};
        }
        if (variant=="b74_fixed" && (tick==75 || tick==76)) {
            for (int p=0;p<2;++p) a[p]=fixed[p];
        }
        double us[3]={micros(start)};
        if (mode=='G' && tick==0 && variant!="matrix") {
            std::cout << "{\"diagnostic_shot\":";
            write_check(std::cout,check_shot(g,plan,a));
            std::cout << "}\n";
        }
        // The real branch's complete action is chosen before either Astra call.
        respond(g,a,us);
        if (mode=='K' && plan.shot) {
            if (!can_audit || audit_prefix=="-") throw std::logic_error("K shot without audit");
            audits.push_back({g,before,relay,{a[0],a[1],a[2],a[3]},plan,phase});
        }
        print_step(g,a,plan,us,phase);
        if (finished(g)) break;
    }
    // Shadow inference runs only after the real trajectory ends.
    for (const auto& audit:audits)
        write_audit(audit_prefix,audit.game,audit.before,audit.chosen,audit.release,
                    audit.plan,audit.gate,id,scene.family);
}
}

int main(int argc, char** argv) {
    try {
        std::cout << std::fixed << std::setprecision(3);
        if (argc!=9) throw std::invalid_argument("mode scene remaining limit ours theirs variant audit_prefix");
        const char mode=argv[1][0];
        const int id=std::stoi(argv[2]), remaining=std::stoi(argv[3]), limit=std::stoi(argv[4]);
        const int ours=std::stoi(argv[5]), theirs=std::stoi(argv[6]);
        if (std::string("DBGTK").find(mode)==std::string::npos || id< -1 || id>35 ||
            remaining<=0 || remaining>1200 || limit<=0 || limit>remaining || ours<0 || theirs<0)
            throw std::invalid_argument("invalid match arguments");
        execute(mode,id,remaining,limit,ours,theirs,argv[7],argv[8]);
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
