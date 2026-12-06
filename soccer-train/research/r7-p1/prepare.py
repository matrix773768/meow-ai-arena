"""Derive the P1 build inputs from the hash-checked P0 source."""
import hashlib
from pathlib import Path
import textwrap

HERE = Path(__file__).resolve().parent
P0 = HERE.parent / "r7-p0"
GENERATED = HERE / "build"
BASE = {
    P0 / "relay.hpp": "b139d3d89114064b646bc52816f189b60bb227c74dac8e5226d9dc6e4d8dcaa2",
    P0 / "experiment.cpp": "e912d1ffcd940cfbe84baa09626fe06377a82c7be7e201d71eb5942806d3e2c8",
    HERE / "../../workspace/soccer.hpp": "06350f319523a9fcfbbfbe5aab47f9d03f66c1228feeeb374edb2a873ebf76b1",
    HERE / "../../bots/gpt-6.2-astra/player.cpp": "5f9a980291aea46ab31c6ee48f5f811944b01bb6622eb53afde1ed977b786664",
}


def replace(source, old, new):
    if source.count(old) != 1:
        raise ValueError(f"expected one frozen source anchor: {old!r}")
    return source.replace(old, new)


def generate():
    for path, expected in BASE.items():
        if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            raise ValueError(f"frozen input hash mismatch: {path}")
    GENERATED.mkdir(exist_ok=True)
    relay = (P0 / "relay.hpp").read_text(encoding="utf-8")
    relay = replace(relay, "#include <limits>", "#include <limits>\n#include <ostream>")
    relay = replace(relay, "double generate=0, predict=0, verify=0, evaluate=0, control=0;",
                    """double generate=0, predict=0, verify=0, evaluate=0, control=0;
    double pass_search=0, shot_search=0, shot_verify=0;
    bool gate_checked=false, certified_pass=false, credible_pass=false, fallback=false;""")
    relay = replace(relay, "bool use_threat=false, Phase* phase=nullptr)",
                    "bool use_threat=false, Phase* phase=nullptr, double min_margin=-1e9)")
    relay = replace(relay, "if (n<cd) continue;", "if (n<cd || margin<min_margin) continue;")
    relay = replace(relay, "if (phase) phase->verify+=micros(clock);",
                    """if (phase) {
            const double elapsed=micros(clock);
            phase->verify+=elapsed;
            phase->shot_verify+=elapsed;
        }""")
    relay = replace(relay, "int holder, Phase* phase=nullptr) {\n    Plan best;",
                    "int holder, Phase* phase=nullptr, int max_eta=horizon) {\n    Plan best;")
    relay = replace(relay, "if (path.goal!=1 || path.bank[n]!=(wall!=0)) continue;",
                    "if (path.goal!=1 || n>max_eta || path.bank[n]!=(wall!=0)) continue;")
    # Extract the P0 release search unchanged so K can run a threshold-filtered existence check.
    start = relay.index("                // Search both teammates")
    gen_end = relay.index("                phase.generate+=micros(gen);", start)
    end = relay.index("                if (plan.receiver<0 && mode!='D')", gen_end)
    sample = textwrap.dedent(relay[start:gen_end]).splitlines()
    sample = "\n".join(sample[1:]).replace("const auto gen=Clock::now();\n","").replace("mode!='D'","allow_bank")
    loop = textwrap.dedent(relay[gen_end:end]).replace("mode!='D'","allow_bank").replace(
        "mode=='G',&phase","threat,&phase,min_margin")
    helpers = """
inline std::vector<std::pair<i64,i64>> kick_samples(const Game& g, const Motion& m,
                                                    int holder, bool allow_bank) {
""" + textwrap.indent(sample,"    ") + """
    return kicks;
}

inline Plan search_passes(const Game& g, const Motion& m, int holder, bool allow_bank,
                          bool threat, Phase& phase, double min_margin=-1e9) {
    Plan plan;
    const auto gen=Clock::now();
    const auto kicks=kick_samples(g,m,holder,allow_bank);
""" + textwrap.indent(loop,"    ") + """
    phase.pass_search+=micros(gen);
    return plan;
}

struct RelaySnapshot {
    char mode;
    int preferred;
    bool shooting, active;
    Vec shot_end;
    BallPt expected;
    int lease_until;
    std::array<Action,2> certified_moves;
    std::vector<BallPt> certified_ball;
    int certified_start;
    void print(std::ostream& out) const {
        out << "{\\"mode\\":\\"" << mode << "\\",\\"preferred\\":" << preferred
            << ",\\"shooting\\":" << shooting << ",\\"active\\":" << active
            << ",\\"shot_end\\":[" << shot_end.x << ',' << shot_end.y << ']'
            << ",\\"expected\\":[" << expected.x << ',' << expected.y << ',' << expected.vx << ',' << expected.vy
            << "],\\"lease_until\\":" << lease_until << ",\\"certified_start\\":" << certified_start
            << ",\\"certified_moves\\":[[" << certified_moves[0].ax << ',' << certified_moves[0].ay
            << "],[" << certified_moves[1].ax << ',' << certified_moves[1].ay << "]],\\"certified_ball\\":[";
        for (size_t i=0;i<certified_ball.size();++i) {
            const auto b=certified_ball[i];
            if (i) out << ',';
            out << '[' << b.x << ',' << b.y << ',' << b.vx << ',' << b.vy << ']';
        }
        out << "]}";
    }
};

""".replace(r'\\"',r'\"')
    relay = relay[:start]+"""                plan=search_passes(g,m,holder,mode!='D',uses_threat(),phase);
                if (mode=='K') {
                    phase.gate_checked=true;
                    phase.certified_pass=plan.certified;
                    phase.credible_pass=plan.receiver>=0 && !plan.certified && plan.margin>=65;
                    if (!phase.certified_pass && !phase.credible_pass && plan.receiver>=0) {
                        const Plan alternate=search_passes(g,m,holder,true,true,phase,65);
                        if (alternate.receiver>=0) {
                            plan=alternate;
                            phase.certified_pass=plan.certified;
                            phase.credible_pass=!plan.certified;
                        }
                    }
                    if (!phase.certified_pass && !phase.credible_pass && !(ready&12)) {
                        const auto begin=Clock::now();
                        const Plan exit=shot(g,m,holder,&phase,int(g.cfg.steps-g.t));
                        phase.shot_search+=micros(begin);
                        if (exit.certified) {
                            plan=exit;
                            shooting=true;
                            shot_end=plan.end;
                            expected=Path(g,plan.kx,plan.ky).frames.front();
                        }
                    }
                }
"""+relay[end:]
    relay = replace(relay, "                    // No verified receiver path.",
                    "                    phase.fallback=true;\n                    // No verified receiver path.")
    relay = replace(relay, "                preferred=plan.receiver;",
                    "                if (!plan.shot) preferred=plan.receiver;")
    # Leave the P0 G release rule and its timing/output otherwise intact.
    relay = replace(relay, "            if (mode=='G' && !(ready&12)) plan=shot(g,m,holder,&phase);",
                    """            if (mode=='G' && !(ready&12)) {
                const auto begin=Clock::now();
                plan=shot(g,m,holder,&phase);
                phase.shot_search+=micros(begin);
            }""")
    relay = replace(relay, "consider(g,m,path,p,-1,0,0,true,preferred,plan,mode=='G',&phase);",
                    "consider(g,m,path,p,-1,0,0,true,preferred,plan,uses_threat(),&phase);")
    relay = replace(relay, "public:\n    explicit Relay(char mode_) : mode(mode_) {}",
                    """    bool uses_threat() const { return mode=='G' || mode=='T' || mode=='K'; }
public:
    explicit Relay(char mode_) : mode(mode_) {}
    void set_mode(char mode_) { mode=mode_; }
    RelaySnapshot snapshot() const {
        return {mode,preferred,shooting,active,shot_end,expected,lease_until,certified_moves,
                certified_ball,certified_start};
    }""")
    relay = replace(relay, "class Relay {", helpers+"class Relay {")
    (GENERATED / "relay_p1.hpp").write_text(relay, encoding="utf-8", newline="\n")

    support = (P0 / "experiment.cpp").read_text(encoding="utf-8").split("\nAction press(",1)[0]
    support = replace(support, '#include "relay.hpp"', '#include "relay_p1.hpp"')
    support = replace(support, '<< "],\\"events\\":[";',
        '''<< "],\\"search_us\\":[" << phase.pass_search << ',' << phase.shot_search << ',' << phase.shot_verify
              << "],\\"gate\\":[" << phase.gate_checked << ',' << phase.certified_pass
              << ',' << phase.credible_pass << ',' << phase.fallback
              << "],\\"events\\":[";''')
    (GENERATED / "support.hpp").write_text(support, encoding="utf-8", newline="\n")


if __name__ == "__main__":
    generate()
