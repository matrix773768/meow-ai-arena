"""Generate P2-only copies of the frozen P1 build inputs."""
import hashlib
import importlib.util
import json
from pathlib import Path

HERE=Path(__file__).resolve().parent
P1=HERE.parent/"r7-p1"
BUILD=HERE/"build"
spec=importlib.util.spec_from_file_location("p1_prepare",P1/"prepare.py")
base=importlib.util.module_from_spec(spec)
spec.loader.exec_module(base)


def generate():
    manifest=json.loads((P1/"data/manifest.json").read_text(encoding="utf-8"))
    for name,digest in manifest["p1_sha256"].items():
        if not name.startswith("build/"):
            assert hashlib.sha256((P1/name).read_bytes()).hexdigest()==digest, name
    base.GENERATED=BUILD
    base.generate()
    for name,digest in manifest["p1_sha256"].items():
        if name.startswith("build/"):
            assert hashlib.sha256((HERE/name).read_bytes()).hexdigest()==digest, name
    relay=BUILD/"relay_p1.hpp"
    text=relay.read_text(encoding="utf-8")
    def edit(old,new):
        nonlocal text
        text=base.replace(text,old,new)
    edit("#include <algorithm>","#include <algorithm>\n#include <functional>")
    edit("    double pass_search=0, shot_search=0, shot_verify=0;",
         """    double pass_search=0, shot_search=0, shot_verify=0, exit_margin=-1e6;
    int exit_eta=0;
    i64 exit_x=0, exit_y=0;""")
    edit("                        phase.shot_search+=micros(begin);",
         """                        phase.shot_search+=micros(begin);
                        phase.exit_margin=exit.margin;
                        phase.exit_eta=exit.eta;
                        phase.exit_x=exit.kx;
                        phase.exit_y=exit.ky;""")
    edit("inline void consider(", """struct ProbeCounts {
    int near=0, cooling=0, wall=0, endpoint=0, body=0, teammate=0, feasible=0, risky=0;
};
inline void consider(""")
    edit("double min_margin=-1e9) {\n    double margin=",
         "double min_margin=-1e9, int last=21, ProbeCounts* probe=nullptr) {\n    double margin=")
    edit("std::min(21,int(path.frames.size()))","std::min(last,int(path.frames.size()))")
    edit("        if (n<cd || margin<min_margin) continue;\n        const Vec coast=",
         "        if (margin<min_margin) continue;\n        const Vec coast=")
    edit("        const double threat=use_threat",
         "        if (probe) ++probe->near;\n        if (n<cd) { if (probe) ++probe->cooling; continue; }\n        const double threat=use_threat")
    edit("if (!inside(g,target,g.cfg.rp)) continue;",
         "if (!inside(g,target,g.cfg.rp)) { if (probe) ++probe->wall; continue; }")
    edit("            bool certified=could_certify;",
         """            if (probe && !fits) {
                if ((arrived-b).norm()>g.cfg.kick_reach-2) ++probe->endpoint;
                if (clearance<2) ++probe->body;
            }
            bool certified=could_certify;""")
    edit("                fits=clearance>=2;",
         "                fits=clearance>=2;\n                if (probe && !fits) ++probe->teammate;")
    edit("            best={receiver,n,target,b,kx,ky,path.bank[n],false,margin,score};",
         """            if (probe) {
                ++probe->feasible;
                if (margin<65) ++probe->risky;
            }
            best={receiver,n,target,b,kx,ky,path.bank[n],false,margin,score};""")
    edit("Plan act(const Game& g, Action actions[4], Phase& phase) {",
         """Plan act(const Game& g, Action actions[4], Phase& phase,
             const std::function<Plan(const Game&,int,const Plan&)>& choose={}) {""")
    edit("                if (plan.receiver<0 && mode!='D') {",
         """                if (choose && !plan.shot && plan.receiver>=0 &&
                    (phase.certified_pass || phase.credible_pass) && !(ready&12))
                    plan=choose(g,holder,plan);
                if (plan.receiver<0 && mode!='D') {""")
    relay.write_text(text,encoding="utf-8",newline="\n")


if __name__=="__main__":
    generate()
