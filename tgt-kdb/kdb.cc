/*
 * tgt-kdb: Icarus Verilog compiler target that emits a WHAT-compatible
 * KDB (hwda.kdb protobuf in the CWDK container) with driver info.
 *
 * Driver model (validated against the Surelog-built picorv32 KDB):
 * a DriverLocation on signal X names a signal READ by the statement or
 * device that drives X, with the statement's line, the assignment kind,
 * and whether the enclosing process is edge-triggered. Procedural and
 * continuous drivers live on the DEFINITION module's template signal
 * set; instance records carry only PORT drivers (per-instance facts).
 * Compiler-generated _ivl_* nets are excluded from the census and
 * driver edges are collapsed through them.
 */
# include "config.h"
# include "ivl_target.h"
# include <cstdio>
# include <cstdlib>
# include <cstring>
# include <string>
# include <vector>
# include <map>
# include <set>
# include <fstream>
# include <sstream>
# include <algorithm>
# include <zstd.h>

using std::string;
using std::vector;
using std::map;
using std::set;

/* ---------------- protobuf writer ---------------- */
struct PB {
    string buf;
    void varint(unsigned long long v) {
        while (v >= 0x80) { buf += (char)((v & 0x7f) | 0x80); v >>= 7; }
        buf += (char)v;
    }
    void tag(int field, int wt) { varint((field << 3) | wt); }
    void uvar(int field, unsigned long long v) { if (v) { tag(field, 0); varint(v); } }
    void boolean(int field, bool v) { if (v) { tag(field, 0); varint(1); } }
    void str(int field, const string& s) {
        if (!s.empty()) { tag(field, 2); varint(s.size()); buf += s; }
    }
    void bytes(int field, const string& s) {
        tag(field, 2); varint(s.size()); buf += s;
    }
    void msg(int field, const PB& sub) { tag(field, 2); varint(sub.buf.size()); buf += sub.buf; }
    void packedU32(int field, const vector<unsigned>& vals) {
        if (vals.empty()) return;
        PB tmp; for (unsigned v : vals) tmp.varint(v);
        msg(field, tmp);
    }
};

/* ---------------- file table ---------------- */
struct FileTab {
    map<string, int> ids;
    vector<string> paths;
    vector<string> contents;
    int add(const string& path) {
        auto it = ids.find(path);
        if (it != ids.end()) return it->second;
        int id = (int)paths.size() + 1;
        ids[path] = id;
        paths.push_back(path);
        std::ifstream in(path, std::ios::binary);
        std::stringstream ss; ss << in.rdbuf();
        contents.push_back(ss.str());
        return id;
    }
    PB infoMsg(int idx) const {
        PB m;
        m.str(1, paths[idx]);
        const string& c = contents[idx];
        unsigned lines = 0;
        vector<unsigned> index;
        index.push_back(0);
        for (size_t i = 0; i < c.size(); i++) {
            if (c[i] == '\n') {
                lines++;
                if (lines % 256 == 0) index.push_back((unsigned)(i + 1));
            }
        }
        if (!c.empty() && c.back() != '\n') lines++;
        m.uvar(2, lines);
        m.packedU32(3, index);
        return m;
    }
    PB contentMsg(int idx) const {
        PB m; m.bytes(1, contents[idx]); return m;
    }
};

/* ---------------- design model ---------------- */
struct Driver {
    int driverGid;
    unsigned line;
    int kind;           /* 1 BLOCKING 2 NONBLOCKING 3 CONT_ASSIGN 4 PORT */
    bool edge;
};

struct SigRec {
    ivl_signal_t sig = nullptr;
    ivl_parameter_t param = nullptr;   /* set for parameter entries */
    int gid;
    vector<Driver> drivers;
    set<unsigned long long> drvSeen;
};

struct ModRec {
    string name;
    bool isInstance = false;
    int parent = -1;
    int def = 0;
    ivl_scope_t scope = nullptr;   /* scope whose signals this record carries */
    vector<SigRec> sigs;           /* signals, then parameters */
    vector<int> children;
    int startGid = 0;
    string locFile;              /* derived definition file (def records) */
    unsigned locLo = 0, locHi = 0;
};

static FileTab files;
static vector<ModRec> mods;
static map<ivl_scope_t, int> scopeRec;      /* module scope -> its record */
static map<ivl_signal_t, int> sigDefGid;    /* signal -> gid in its def template set */
static map<ivl_signal_t, int> sigInstGid;   /* signal -> gid in its scope's record */
static map<ivl_parameter_t, int> paramDefGid;  /* parameter -> gid in its def template set */
static map<ivl_signal_t, ivl_scope_t> sigScope;
static vector<ivl_scope_t> modScopes;
static map<ivl_scope_t, ivl_scope_t> modParent;
static vector<ivl_scope_t> rootScopes;

static bool isTemp(ivl_signal_t s)
{
    const char* b = ivl_signal_basename(s);
    return b && strncmp(b, "_ivl_", 5) == 0;
}

static void collectScopes(ivl_scope_t scope, ivl_scope_t curMod)
{
    if (ivl_scope_type(scope) == IVL_SCT_MODULE) {
        modScopes.push_back(scope);
        if (curMod) modParent[scope] = curMod;
        curMod = scope;
    }
    unsigned n = ivl_scope_childs(scope);
    for (unsigned i = 0; i < n; i++) collectScopes(ivl_scope_child(scope, i), curMod);
}

static int sigTypeOf(ivl_signal_t s)
{
    if (ivl_signal_data_type(s) == IVL_VT_REAL) return 6;
    if (ivl_signal_type(s) == IVL_SIT_REG) return 2;
    return 1;
}

static int dirOf(ivl_signal_t s)
{
    switch (ivl_signal_port(s)) {
    case IVL_SIP_INPUT: return 1;
    case IVL_SIP_OUTPUT: return 2;
    case IVL_SIP_INOUT: return 3;
    default: return 0;
    }
}

/* filtered signal list of a scope (compiler temps excluded), sorted
   by declaration position so the census follows source order (in
   particular gid 0 is the first declared signal, as in Surelog KDBs) */
static vector<ivl_signal_t> scopeSigs(ivl_scope_t sc)
{
    vector<ivl_signal_t> out;
    unsigned n = ivl_scope_sigs(sc);
    for (unsigned i = 0; i < n; i++) {
        ivl_signal_t s = ivl_scope_sig(sc, i);
        if (!isTemp(s)) out.push_back(s);
    }
    std::sort(out.begin(), out.end(), [](ivl_signal_t a, ivl_signal_t b) {
        const char* fa = ivl_signal_file(a);
        const char* fb = ivl_signal_file(b);
        int c = strcmp(fa ? fa : "", fb ? fb : "");
        if (c) return c < 0;
        if (ivl_signal_lineno(a) != ivl_signal_lineno(b))
            return ivl_signal_lineno(a) < ivl_signal_lineno(b);
        return strcmp(ivl_signal_basename(a), ivl_signal_basename(b)) < 0;
    });
    return out;
}

static void buildModules()
{
    /* Definition records are ordered lexicographically by type name,
       matching the Surelog interpreter's emission order (this also
       makes gid 0 the same signal as in Surelog KDBs, which matters
       because gid 0 doubles as the constant-driver sentinel). */
    vector<string> tnames;
    {
        set<string> seen;
        for (ivl_scope_t sc : modScopes) {
            string tn = ivl_scope_tname(sc);
            if (seen.insert(tn).second) tnames.push_back(tn);
        }
        std::sort(tnames.begin(), tnames.end());
    }
    map<string, int> defByName;
    for (const string& tn : tnames) {
        ModRec r;
        r.name = "work@" + tn;
        r.isInstance = false;
        r.def = (int)mods.size();
        defByName[tn] = r.def;
        mods.push_back(r);
    }
    for (ivl_scope_t sc : rootScopes) {
        int d = defByName[ivl_scope_tname(sc)];
        if (!mods[d].scope) { mods[d].scope = sc; scopeRec[sc] = d; }
    }
    for (ivl_scope_t sc : modScopes) {
        if (scopeRec.count(sc)) continue;
        ModRec r;
        r.name = ivl_scope_basename(sc);
        r.isInstance = true;
        r.def = defByName[ivl_scope_tname(sc)];
        r.scope = sc;
        int idx = (int)mods.size();
        mods.push_back(r);
        scopeRec[sc] = idx;
    }
    for (auto& r : mods) {
        if (!r.isInstance && !r.scope) {
            for (ivl_scope_t sc : modScopes) {
                if (defByName[ivl_scope_tname(sc)] == r.def) { r.scope = sc; break; }
            }
        }
    }
    for (ivl_scope_t sc : modScopes) {
        auto pit = modParent.find(sc);
        if (pit == modParent.end()) continue;
        int child = scopeRec[sc];
        int parent = scopeRec[pit->second];
        mods[child].parent = parent;
        mods[parent].children.push_back(child);
    }
    int gid = 0;
    for (auto& r : mods) {
        r.startGid = gid;
        if (!r.scope) continue;
        for (ivl_signal_t s : scopeSigs(r.scope)) {
            SigRec sr; sr.sig = s; sr.gid = gid++;
            r.sigs.push_back(sr);
        }
        unsigned np = ivl_scope_params(r.scope);
        for (unsigned i = 0; i < np; i++) {
            SigRec sr; sr.param = ivl_scope_param(r.scope, i); sr.gid = gid++;
            r.sigs.push_back(sr);
        }
    }
    /* resolution maps: local indices are stable across a def's scopes */
    for (ivl_scope_t sc : modScopes) {
        int rec = scopeRec[sc];
        int defRec = mods[rec].def;
        vector<ivl_signal_t> sigs = scopeSigs(sc);
        for (size_t i = 0; i < sigs.size(); i++) {
            sigScope[sigs[i]] = sc;
            sigInstGid[sigs[i]] = mods[rec].startGid + (int)i;
            sigDefGid[sigs[i]] = mods[defRec].startGid + (int)i;
        }
        unsigned np = ivl_scope_params(sc);
        for (unsigned i = 0; i < np; i++)
            paramDefGid[ivl_scope_param(sc, i)] =
                mods[defRec].startGid + (int)sigs.size() + (int)i;
    }
}

/* ---------------- driver collection ---------------- */
struct RawDriver {
    ivl_signal_t driven;
    ivl_signal_t driver;        /* nullptr (with param null) = constant sentinel */
    ivl_parameter_t param;
    unsigned line;
    int kind;
    bool edge;
};
static vector<RawDriver> rawDrivers;   /* procedural + device edges */
static vector<RawDriver> rawPorts;     /* per-instance PORT edges */

static void addRaw(vector<RawDriver>& dst, ivl_signal_t driven,
                   ivl_signal_t driver, unsigned line, int kind, bool edge)
{
    if (!driven) return;
    dst.push_back({driven, driver, nullptr, line, kind, edge});
}

static void addRawParam(vector<RawDriver>& dst, ivl_signal_t driven,
                        ivl_parameter_t param, unsigned line, int kind, bool edge)
{
    if (!driven || !param) return;
    dst.push_back({driven, nullptr, param, line, kind, edge});
}

/* Signals and parameters read by an expression. */
struct Reads {
    set<ivl_signal_t> sigs;
    set<ivl_parameter_t> params;
};

static void exprReads(ivl_expr_t e, Reads& out)
{
    if (!e) return;
    ivl_parameter_t prm = ivl_expr_parameter(e);
    if (prm) out.params.insert(prm);
    /* Type-directed walk: the operN accessors assert on inapplicable
       expression types, so each type uses only its documented accessors. */
    ivl_expr_type_t t = ivl_expr_type(e);
    switch (t) {
    case IVL_EX_SIGNAL:
    case IVL_EX_ARRAY:
    case IVL_EX_PROPERTY: {
        ivl_signal_t s = ivl_expr_signal(e);
        if (s) out.sigs.insert(s);
        if (t == IVL_EX_SIGNAL && s && ivl_signal_array_count(s) > 0)
            exprReads(ivl_expr_oper1(e), out);
        return;
    }
    case IVL_EX_MEMORY: {
        ivl_signal_t s = ivl_expr_signal(e);
        if (s) out.sigs.insert(s);
        exprReads(ivl_expr_oper1(e), out);
        return;
    }
    case IVL_EX_BINARY:
        exprReads(ivl_expr_oper1(e), out);
        exprReads(ivl_expr_oper2(e), out);
        return;
    case IVL_EX_UNARY:
        exprReads(ivl_expr_oper1(e), out);
        return;
    case IVL_EX_TERNARY:
        exprReads(ivl_expr_oper1(e), out);
        exprReads(ivl_expr_oper2(e), out);
        exprReads(ivl_expr_oper3(e), out);
        return;
    case IVL_EX_SELECT:
        exprReads(ivl_expr_oper1(e), out);
        exprReads(ivl_expr_oper2(e), out);
        return;
    case IVL_EX_NEW:
        exprReads(ivl_expr_oper1(e), out);
        exprReads(ivl_expr_oper2(e), out);
        return;
    case IVL_EX_CONCAT:
    case IVL_EX_ARRAY_PATTERN:
    case IVL_EX_SFUNC:
    case IVL_EX_UFUNC: {
        unsigned np = ivl_expr_parms(e);
        for (unsigned i = 0; i < np; i++) exprReads(ivl_expr_parm(e, i), out);
        return;
    }
    default:
        return;
    }
}

static void nexusSignals(ivl_nexus_t nex, set<ivl_signal_t>& out)
{
    if (!nex) return;
    unsigned n = ivl_nexus_ptrs(nex);
    for (unsigned i = 0; i < n; i++) {
        ivl_signal_t s = ivl_nexus_ptr_sig(ivl_nexus_ptr(nex, i));
        if (s) out.insert(s);
    }
}

struct ProcCtx {
    bool edge = false;
};

static void stmtWalk(ivl_statement_t st, ProcCtx& ctx);

static void assignWalk(ivl_statement_t st, ProcCtx& ctx, int kind)
{
    unsigned line = ivl_stmt_lineno(st);
    Reads reads;
    ivl_expr_t rval = ivl_stmt_rval(st);
    exprReads(rval, reads);
    unsigned nl = ivl_stmt_lvals(st);
    for (unsigned i = 0; i < nl; i++) {
        /* part-select lvalues nest the base signal one level down */
        ivl_lval_t lv = ivl_stmt_lval(st, i);
        ivl_signal_t driven = ivl_lval_sig(lv);
        if (!driven && ivl_lval_nest(lv)) driven = ivl_lval_sig(ivl_lval_nest(lv));
        if (!driven) continue;
        /* A constant RHS records the sentinel driver (gid 0), matching
           the Surelog interpreter's constant-driver convention. */
        if (reads.sigs.empty() && reads.params.empty())
            addRaw(rawDrivers, driven, nullptr, line, kind, ctx.edge);
        for (ivl_signal_t r : reads.sigs) addRaw(rawDrivers, driven, r, line, kind, ctx.edge);
        for (ivl_parameter_t p : reads.params) addRawParam(rawDrivers, driven, p, line, kind, ctx.edge);
    }
}

static void stmtWalk(ivl_statement_t st, ProcCtx& ctx)
{
    if (!st) return;
    switch (ivl_statement_type(st)) {
    case IVL_ST_ASSIGN:    assignWalk(st, ctx, 1); return;
    case IVL_ST_ASSIGN_NB: assignWalk(st, ctx, 2); return;
    case IVL_ST_CASSIGN:   assignWalk(st, ctx, 0); return;  /* UNKNOWN (ruled) */
    case IVL_ST_FORCE:     assignWalk(st, ctx, 0); return;  /* UNKNOWN (ruled) */
    case IVL_ST_BLOCK:
    case IVL_ST_FORK:
    case IVL_ST_FORK_JOIN_ANY:
    case IVL_ST_FORK_JOIN_NONE: {
        unsigned n = ivl_stmt_block_count(st);
        for (unsigned i = 0; i < n; i++) stmtWalk(ivl_stmt_block_stmt(st, i), ctx);
        return;
    }
    case IVL_ST_CONDIT:
        stmtWalk(ivl_stmt_cond_true(st), ctx);
        stmtWalk(ivl_stmt_cond_false(st), ctx);
        return;
    case IVL_ST_CASE:
    case IVL_ST_CASEX:
    case IVL_ST_CASEZ:
    case IVL_ST_CASER: {
        /* branches are indexed 0..count-1 for both expr and stmt */
        unsigned n = ivl_stmt_case_count(st);
        for (unsigned i = 0; i < n; i++)
            stmtWalk(ivl_stmt_case_stmt(st, i), ctx);
        return;
    }
    case IVL_ST_WAIT: {
        /* events only set the edge-triggered flag; sensitivity signals
           are never recorded as drivers */
        unsigned ne = ivl_stmt_nevent(st);
        for (unsigned i = 0; i < ne; i++) {
            ivl_event_t ev = ivl_stmt_events(st, i);
            if (ivl_event_npos(ev) || ivl_event_nneg(ev)) ctx.edge = true;
        }
        stmtWalk(ivl_stmt_sub_stmt(st), ctx);
        return;
    }
    case IVL_ST_DELAY:
    case IVL_ST_DELAYX:
    case IVL_ST_FOREVER:
    case IVL_ST_REPEAT:
        stmtWalk(ivl_stmt_sub_stmt(st), ctx);
        return;
    case IVL_ST_WHILE:
    case IVL_ST_DO_WHILE:
        stmtWalk(ivl_stmt_sub_stmt(st), ctx);
        return;
    case IVL_ST_FORLOOP:
        stmtWalk(ivl_stmt_init_stmt(st), ctx);
        stmtWalk(ivl_stmt_sub_stmt(st), ctx);
        stmtWalk(ivl_stmt_step_stmt(st), ctx);
        return;
    default:
        return;
    }
}

static int procCb(ivl_process_t proc, void* /*data*/)
{
    ProcCtx ctx;
    stmtWalk(ivl_process_stmt(proc), ctx);
    return 0;
}

/* Continuous drivers, computed on the nexus graph. Intermediate
   nexuses between devices often carry no signal at all (or only a
   compiler temp), so edges are collected by walking device inputs
   transitively until real (non-temp, own-scope) signals are reached.
   Logic gates expose their pins directly (pin 0 is the output); LPMs
   expose only their Q nexus, so their input nexuses come from the
   nexus census. A real net whose walk collects nothing (its devices
   read only constants, e.g. parameter-folded expressions) records the
   sentinel driver. */
static void deviceDrivers()
{
    /* census: LPM -> nexuses it appears on */
    map<ivl_lpm_t, set<ivl_nexus_t>> lpmNex;
    for (ivl_scope_t sc : modScopes) {
        unsigned ns = ivl_scope_sigs(sc);
        for (unsigned i = 0; i < ns; i++) {
            ivl_signal_t s = ivl_scope_sig(sc, i);
            unsigned w = ivl_signal_array_count(s);
            if (w == 0) w = 1;
            for (unsigned b = 0; b < w; b++) {
                ivl_nexus_t nex = ivl_signal_nex(s, b);
                if (!nex) continue;
                unsigned np = ivl_nexus_ptrs(nex);
                for (unsigned j = 0; j < np; j++) {
                    ivl_lpm_t lpm = ivl_nexus_ptr_lpm(ivl_nexus_ptr(nex, j));
                    if (lpm) lpmNex[lpm].insert(nex);
                }
            }
        }
    }
    struct DevInfo { set<ivl_nexus_t> ins; unsigned line; ivl_scope_t scope; };
    map<ivl_nexus_t, DevInfo> byOut;   /* output nexus -> device */
    for (ivl_scope_t sc : modScopes) {
        unsigned nl = ivl_scope_logs(sc);
        for (unsigned i = 0; i < nl; i++) {
            ivl_net_logic_t log = ivl_scope_log(sc, i);
            unsigned np = ivl_logic_pins(log);
            DevInfo d; d.line = ivl_logic_lineno(log); d.scope = sc;
            for (unsigned p = 1; p < np; p++) d.ins.insert(ivl_logic_pin(log, p));
            byOut[ivl_logic_pin(log, 0)] = d;
        }
        unsigned nm = ivl_scope_lpms(sc);
        for (unsigned i = 0; i < nm; i++) {
            ivl_lpm_t lpm = ivl_scope_lpm(sc, i);
            ivl_nexus_t q = ivl_lpm_q(lpm);
            if (!q) continue;
            DevInfo d; d.line = ivl_lpm_lineno(lpm); d.scope = sc;
            d.ins = lpmNex[lpm];
            d.ins.erase(q);
            byOut[q] = d;
        }
    }
    auto localReal = [&](ivl_nexus_t nex, ivl_scope_t sc,
                         set<ivl_signal_t>& out) {
        set<ivl_signal_t> all;
        nexusSignals(nex, all);
        for (ivl_signal_t s : all) {
            auto it = sigScope.find(s);
            if (it != sigScope.end() && it->second == sc && !isTemp(s))
                out.insert(s);
        }
    };
    for (auto& kv : byOut) {
        ivl_nexus_t outNex = kv.first;
        DevInfo& d = kv.second;
        set<ivl_signal_t> driven;
        localReal(outNex, d.scope, driven);
        if (driven.empty()) continue;    /* temp nexus: reached via walks */
        set<ivl_signal_t> reads;
        vector<ivl_nexus_t> stack(d.ins.begin(), d.ins.end());
        set<ivl_nexus_t> visited;
        while (!stack.empty()) {
            ivl_nexus_t n = stack.back(); stack.pop_back();
            if (!visited.insert(n).second) continue;
            set<ivl_signal_t> rs;
            localReal(n, d.scope, rs);
            if (!rs.empty()) { reads.insert(rs.begin(), rs.end()); continue; }
            auto dit = byOut.find(n);
            if (dit != byOut.end())
                stack.insert(stack.end(), dit->second.ins.begin(),
                             dit->second.ins.end());
        }
        for (ivl_signal_t o : driven) {
            if (reads.empty())
                addRaw(rawDrivers, o, nullptr, d.line, 3, false);
            for (ivl_signal_t r : reads)
                addRaw(rawDrivers, o, r, d.line, 3, false);
        }
    }
}

/* Port connections: child instance port <-> parent-scope signal on the
   same nexus. Input ports record on the instance; output ports record
   on the parent scope's record. Line = instantiation line (the target
   API does not expose per-connection lines). */
static void portDrivers()
{
    for (ivl_scope_t sc : modScopes) {
        auto pit = modParent.find(sc);
        if (pit == modParent.end()) continue;   /* roots have no parent */
        ivl_scope_t parent = pit->second;
        unsigned line = ivl_scope_lineno(sc);
        unsigned n = ivl_scope_sigs(sc);
        for (unsigned i = 0; i < n; i++) {
            ivl_signal_t s = ivl_scope_sig(sc, i);
            int dir = dirOf(s);
            if (dir == 0 || isTemp(s)) continue;
            ivl_nexus_t nex = ivl_signal_nex(s, 0);
            if (!nex) continue;
            set<ivl_signal_t> all;
            nexusSignals(nex, all);
            for (ivl_signal_t o : all) {
                if (o == s || isTemp(o)) continue;
                auto it = sigScope.find(o);
                if (it == sigScope.end() || it->second != parent) continue;
                if (dir == 1 || dir == 3) addRaw(rawPorts, s, o, line, 4, false);
                if (dir == 2 || dir == 3) addRaw(rawPorts, o, s, line, 4, false);
            }
        }
    }
}

/* Drop edges whose driven signal is a compiler temp (the nexus walk
   already bypasses temp nexuses; procedural edges never target temps,
   but a temp can be read by a device-free path). Also: a real net tied
   straight to a constant (no device at all) with no other driver gets
   the sentinel, at its declaration line. */
static void collapseTemps()
{
    vector<RawDriver> out;
    for (auto& rd : rawDrivers) {
        if (rd.driven && isTemp(rd.driven)) continue;
        out.push_back(rd);
    }
    rawDrivers.swap(out);
}

static void constantNets()
{
    set<ivl_signal_t> hasDriver;
    for (auto& rd : rawDrivers) hasDriver.insert(rd.driven);
    for (auto& rd : rawPorts) hasDriver.insert(rd.driven);
    for (ivl_scope_t sc : modScopes) {
        unsigned ns = ivl_scope_sigs(sc);
        for (unsigned i = 0; i < ns; i++) {
            ivl_signal_t s = ivl_scope_sig(sc, i);
            if (isTemp(s) || hasDriver.count(s)) continue;
            ivl_nexus_t nex = ivl_signal_nex(s, 0);
            if (!nex) continue;
            unsigned np = ivl_nexus_ptrs(nex);
            for (unsigned j = 0; j < np; j++)
                if (ivl_nexus_ptr_con(ivl_nexus_ptr(nex, j))) {
                    addRaw(rawDrivers, s, nullptr, ivl_signal_lineno(s), 3, false);
                    break;
                }
        }
    }
}

/* ---------------- emission ---------------- */
static PB signalDefMsg(const SigRec& sr)
{
    PB m;
    if (sr.param) {
        ivl_parameter_t p = sr.param;
        m.str(2, ivl_parameter_basename(p));
        m.uvar(3, ivl_parameter_local(p) ? 8 : 7);
        const char* f = ivl_parameter_file(p);
        if (f) {
            PB loc; loc.uvar(1, files.add(f)); loc.uvar(2, ivl_parameter_lineno(p));
            m.msg(4, loc);
        }
        int msb = ivl_parameter_msb(p), lsb = ivl_parameter_lsb(p);
        m.uvar(10, msb > 0 ? msb : 0);
        m.uvar(11, lsb > 0 ? lsb : 0);
        return m;
    }
    ivl_signal_t s = sr.sig;
    m.str(2, ivl_signal_basename(s));
    m.uvar(3, sigTypeOf(s));
    const char* f = ivl_signal_file(s);
    if (f) {
        PB loc; loc.uvar(1, files.add(f)); loc.uvar(2, ivl_signal_lineno(s));
        m.msg(4, loc);
    }
    m.uvar(5, dirOf(s));
    unsigned w = ivl_signal_width(s);
    m.uvar(10, w ? w - 1 : 0);
    m.uvar(11, 0);
    return m;
}

static void attachDriver(SigRec& sr, int driverGid, unsigned line, int kind, bool edge)
{
    unsigned long long key = ((unsigned long long)driverGid << 42) ^
        ((unsigned long long)line << 4) ^ ((unsigned)kind << 1) ^ (edge ? 1 : 0);
    if (sr.drvSeen.count(key)) return;
    sr.drvSeen.insert(key);
    sr.drivers.push_back({driverGid, line, kind, edge});
}

/* Definition locations (Module.definition) for def records.
   ivl_scope_file/lineno of a module scope names the INSTANTIATION site
   for instantiated modules, not the module's own text — but the KDB
   contract (Surelog) carries the true definition site on def records:
   the module's own file, from its header line to its end line. Derive
   it from the def scope's own declarations: signal and parameter
   declaration points fix the file (majority wins) and, together with
   every process statement line, bracket the module text. Instance
   records keep the scope (instantiation) location. */
struct LocAcc {
    map<string, unsigned> fileCount;
    map<string, std::pair<unsigned, unsigned>> fileSpan;
    vector<unsigned> procLines;
};
static vector<LocAcc> locAcc;

static void locPoint(LocAcc& a, const char* f, unsigned line)
{
    if (!f || !line) return;
    a.fileCount[f]++;
    auto it = a.fileSpan.find(f);
    if (it == a.fileSpan.end())
        a.fileSpan[f] = std::make_pair(line, line);
    else {
        if (line < it->second.first) it->second.first = line;
        if (line > it->second.second) it->second.second = line;
    }
}

static void stmtLines(ivl_statement_t st, vector<unsigned>& out)
{
    if (!st) return;
    unsigned line = ivl_stmt_lineno(st);
    if (line) out.push_back(line);
    switch (ivl_statement_type(st)) {
    case IVL_ST_BLOCK:
    case IVL_ST_FORK:
    case IVL_ST_FORK_JOIN_ANY:
    case IVL_ST_FORK_JOIN_NONE: {
        unsigned n = ivl_stmt_block_count(st);
        for (unsigned i = 0; i < n; i++) stmtLines(ivl_stmt_block_stmt(st, i), out);
        return;
    }
    case IVL_ST_CONDIT:
        stmtLines(ivl_stmt_cond_true(st), out);
        stmtLines(ivl_stmt_cond_false(st), out);
        return;
    case IVL_ST_CASE:
    case IVL_ST_CASEX:
    case IVL_ST_CASEZ:
    case IVL_ST_CASER: {
        unsigned n = ivl_stmt_case_count(st);
        for (unsigned i = 0; i < n; i++) stmtLines(ivl_stmt_case_stmt(st, i), out);
        return;
    }
    case IVL_ST_WAIT:
    case IVL_ST_DELAY:
    case IVL_ST_DELAYX:
    case IVL_ST_FOREVER:
    case IVL_ST_REPEAT:
    case IVL_ST_WHILE:
    case IVL_ST_DO_WHILE:
        stmtLines(ivl_stmt_sub_stmt(st), out);
        return;
    case IVL_ST_FORLOOP:
        stmtLines(ivl_stmt_init_stmt(st), out);
        stmtLines(ivl_stmt_sub_stmt(st), out);
        stmtLines(ivl_stmt_step_stmt(st), out);
        return;
    default:
        return;
    }
}

static int procLocCb(ivl_process_t proc, void* /*data*/)
{
    ivl_scope_t sc = ivl_process_scope(proc);
    auto it = scopeRec.find(sc);
    if (it == scopeRec.end()) return 0;
    int ri = it->second;
    int di = mods[ri].isInstance ? mods[ri].def : ri;
    if (di < 0 || (size_t)di >= mods.size() || mods[di].isInstance) return 0;
    stmtLines(ivl_process_stmt(proc), locAcc[di].procLines);
    return 0;
}

static void collectDefLocations(ivl_design_t des)
{
    locAcc.assign(mods.size(), LocAcc());
    for (size_t i = 0; i < mods.size(); i++) {
        if (mods[i].isInstance || !mods[i].scope) continue;
        ivl_scope_t sc = mods[i].scope;
        unsigned ns = ivl_scope_sigs(sc);
        for (unsigned k = 0; k < ns; k++) {
            ivl_signal_t sg = ivl_scope_sig(sc, k);
            locPoint(locAcc[i], ivl_signal_file(sg), ivl_signal_lineno(sg));
        }
        unsigned np = ivl_scope_params(sc);
        for (unsigned k = 0; k < np; k++) {
            ivl_parameter_t pr = ivl_scope_param(sc, k);
            locPoint(locAcc[i], ivl_parameter_file(pr), ivl_parameter_lineno(pr));
        }
    }
    ivl_design_process(des, procLocCb, nullptr);
    for (size_t i = 0; i < mods.size(); i++) {
        if (mods[i].isInstance) continue;
        LocAcc& a = locAcc[i];
        const string* best = nullptr;
        unsigned bestN = 0;
        for (auto& kv : a.fileCount)
            if (kv.second > bestN) { bestN = kv.second; best = &kv.first; }
        if (!best) continue;
        std::pair<unsigned, unsigned> sp = a.fileSpan[*best];
        unsigned lo = sp.first, hi = sp.second;
        for (unsigned l : a.procLines) {
            if (l && l < lo) lo = l;
            if (l > hi) hi = l;
        }
        mods[i].locFile = *best;
        mods[i].locLo = lo;
        mods[i].locHi = hi;
    }
}

static string buildKb()
{
    vector<SigRec*> byInstGid, byDefGid;
    for (auto& r : mods) for (auto& sr : r.sigs) {
        if ((int)byInstGid.size() <= sr.gid) byInstGid.resize(sr.gid + 1, nullptr);
        byInstGid[sr.gid] = &sr;
    }
    /* def gid space coincides with inst gid space for the template
       record itself; build a direct map defGid -> the def record's SigRec */
    byDefGid = byInstGid;   /* def records' sigs are addressed by their own gids */
    (void)byDefGid;

    for (auto& rd : rawDrivers) {
        auto dit = sigDefGid.find(rd.driven);
        if (dit == sigDefGid.end()) continue;
        /* driven resolves into the def template set */
        int dgid = dit->second;
        if (dgid >= (int)byInstGid.size() || !byInstGid[dgid]) continue;
        int vgid;
        if (rd.param) {
            auto vg = paramDefGid.find(rd.param);
            if (vg == paramDefGid.end()) continue;
            vgid = vg->second;
        } else if (!rd.driver) {
            vgid = 0;   /* constant-driver sentinel */
        } else {
            auto vit = sigScope.find(rd.driver);
            auto ditScope = sigScope.find(rd.driven);
            if (vit != sigScope.end() && ditScope != sigScope.end() &&
                vit->second == ditScope->second) {
                auto vg = sigDefGid.find(rd.driver);
                if (vg == sigDefGid.end()) continue;
                vgid = vg->second;
            } else {
                auto vg = sigInstGid.find(rd.driver);
                if (vg == sigInstGid.end()) continue;
                vgid = vg->second;
            }
        }
        attachDriver(*byInstGid[dgid], vgid, rd.line, rd.kind, rd.edge);
    }
    for (auto& rd : rawPorts) {
        auto dit = sigInstGid.find(rd.driven);
        auto vit = sigInstGid.find(rd.driver);
        if (dit == sigInstGid.end() || vit == sigInstGid.end()) continue;
        if (dit->second >= (int)byInstGid.size() || !byInstGid[dit->second]) continue;
        attachDriver(*byInstGid[dit->second], vit->second, rd.line, 4, false);
    }

    PB kb;
    PB hdr; hdr.str(1, "tgt-kdb 0.2");
    if (!rootScopes.empty()) hdr.str(2, ivl_scope_tname(rootScopes[0]));
    kb.msg(1, hdr);

    vector<PB> modMsgs;
    for (size_t i = 0; i < mods.size(); i++) {
        ModRec& r = mods[i];
        PB m;
        m.str(1, r.name);
        if (r.parent >= 0 && (size_t)r.parent != i) m.uvar(2, r.parent + 1);
        if (r.scope) {
            PB loc;
            const char* f = ivl_scope_file(r.scope);
            unsigned lo = ivl_scope_lineno(r.scope), hi = lo;
            if (!r.isInstance && !r.locFile.empty()) {
                f = r.locFile.c_str();
                lo = r.locLo;
                hi = r.locHi;
            }
            if (f) loc.uvar(1, files.add(f));
            loc.uvar(2, lo);
            loc.uvar(3, hi);
            m.msg(3, loc);
        }
        if (!r.isInstance)
            for (auto& sr : r.sigs) m.msg(4, signalDefMsg(sr));
        m.boolean(6, r.isInstance);
        vector<unsigned> ch;
        for (int c : r.children) ch.push_back(c + 1);
        m.packedU32(7, ch);
        if (r.isInstance) m.uvar(8, r.def + 1);
        m.uvar(9, r.startGid);
        modMsgs.push_back(m);
    }

    for (size_t i = 0; i < files.paths.size(); i++) kb.msg(2, files.infoMsg((int)i));
    for (size_t i = 0; i < files.paths.size(); i++) kb.msg(3, files.contentMsg((int)i));
    for (auto& m : modMsgs) kb.msg(4, m);

    for (ivl_scope_t sc : rootScopes) {
        PB h;
        int top = scopeRec[sc];
        h.uvar(1, top + 1);
        vector<unsigned> all;
        vector<int> stack = {top};
        set<int> seen;
        while (!stack.empty()) {
            int cur = stack.back(); stack.pop_back();
            if (seen.count(cur)) continue;
            seen.insert(cur);
            all.push_back(cur + 1);
            for (int c : mods[cur].children) stack.push_back(c);
        }
        h.packedU32(2, all);
        kb.msg(5, h);
    }

    vector<PB> drvMsgs;
    for (size_t i = 0; i < mods.size(); i++) {
        ModRec& r = mods[i];
        for (auto& sr : r.sigs) {
            PB s;
            if (sr.param) {
                int msb = ivl_parameter_msb(sr.param);
                s.uvar(3, msb > 0 ? msb : 0);
                s.uvar(4, 0);
            } else {
                unsigned w = ivl_signal_width(sr.sig);
                s.uvar(3, w ? w - 1 : 0);
                s.uvar(4, 0);
            }
            s.uvar(5, (unsigned)(i + 1));
            s.uvar(6, (unsigned)drvMsgs.size());
            s.uvar(7, (unsigned)sr.drivers.size());
            kb.msg(6, s);
            for (auto& d : sr.drivers) {
                PB dm;
                dm.uvar(1, d.driverGid);
                dm.uvar(2, d.line);
                dm.uvar(3, d.kind);
                dm.boolean(4, d.edge);
                drvMsgs.push_back(dm);
            }
        }
    }
    for (auto& d : drvMsgs) kb.msg(7, d);
    return kb.buf;
}

extern "C" int target_design(ivl_design_t des)
{
    ivl_scope_t* roots = nullptr;
    unsigned nroots = 0;
    ivl_design_roots(des, &roots, &nroots);
    for (unsigned i = 0; i < nroots; i++) {
        rootScopes.push_back(roots[i]);
        collectScopes(roots[i], nullptr);
    }
    buildModules();
    collectDefLocations(des);
    ivl_design_process(des, procCb, nullptr);
    deviceDrivers();
    portDrivers();
    collapseTemps();
    constantNets();
    string payload = buildKb();

    size_t maxOut = ZSTD_compressBound(payload.size());
    string frame(maxOut, '\0');
    size_t outLen = ZSTD_compress(&frame[0], maxOut, payload.data(),
                                  payload.size(), 3);
    if (ZSTD_isError(outLen)) {
        fprintf(stderr, "tgt-kdb: zstd error: %s\n", ZSTD_getErrorName(outLen));
        return -1;
    }
    frame.resize(outLen);

    const char* path = ivl_design_flag(des, "-o");
    FILE* out = fopen(path ? path : "out.kdb", "wb");
    if (!out) { perror("tgt-kdb: fopen"); return -1; }
    fwrite("CWDK", 1, 4, out);
    unsigned sz = (unsigned)payload.size();
    fwrite(&sz, 4, 1, out);
    fwrite(frame.data(), 1, frame.size(), out);
    fclose(out);
    return 0;
}

extern "C" const char* target_query(const char* key)
{
    if (key && strcmp(key, "version") == 0)
        return "Icarus Verilog KDB Code Generator (tgt-kdb) 0.2\n";
    return nullptr;
}
