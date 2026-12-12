#include "evidence.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace bench {

namespace {
constexpr double LOCAL_PI = 3.14159265358979323846;
}

std::vector<std::vector<std::string>> readCsv(const std::string& path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("cannot open " + path);
    std::vector<std::vector<std::string>> rows;
    std::string line;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty()) continue;
        std::vector<std::string> row;
        std::string field;
        std::stringstream ss(line);
        while (std::getline(ss, field, ',')) row.push_back(field);
        rows.push_back(row);
    }
    return rows;
}

static std::map<std::string, int> headerMap(const std::vector<std::string>& h) {
    std::map<std::string, int> m;
    for (size_t i = 0; i < h.size(); ++i) m[h[i]] = static_cast<int>(i);
    return m;
}

std::map<std::string, std::vector<ClockCal>> loadClocks(const std::string& path) {
    auto rows = readCsv(path);
    auto idx = headerMap(rows[0]);
    std::map<std::string, std::vector<ClockCal>> out;
    for (size_t r = 1; r < rows.size(); ++r) {
        const auto& v = rows[r];
        ClockCal c;
        c.scenario = v[idx["scenario"]]; c.unit = v[idx["unit"]];
        c.trigger = v[idx["trigger"]];
        c.revision = std::stoi(v[idx["revision"]]);
        c.localTick = std::stol(v[idx["local_tick"]]);
        c.tLo = std::stod(v[idx["lower"]]); c.tHi = std::stod(v[idx["upper"]]);
        c.arrival = std::stod(v[idx["arrival"]]);
        out[c.scenario].push_back(c);
    }
    return out;
}

std::map<std::string, std::vector<Observation>> loadRecorders(const std::string& path) {
    auto rows = readCsv(path);
    auto idx = headerMap(rows[0]);
    std::map<std::string, std::vector<Observation>> out;
    for (size_t r = 1; r < rows.size(); ++r) {
        const auto& v = rows[r];
        Observation o;
        o.unit = v[idx["unit"]]; o.qualifier = v[idx["qualifier"]];
        o.localTick = std::stol(v[idx["local_tick"]]);
        o.sequence = std::stoi(v[idx["sequence"]]);
        o.reading = std::stod(v[idx["reading"]]);
        out[o.unit].push_back(o);
    }
    for (auto& kv : out)
        std::sort(kv.second.begin(), kv.second.end(),
                  [](const Observation& a, const Observation& b) {
                      return a.sequence < b.sequence;
                  });
    return out;
}

std::vector<Delivery> loadDeliveries(const std::string& path) {
    auto rows = readCsv(path);
    auto idx = headerMap(rows[0]);
    std::vector<Delivery> out;
    for (size_t r = 1; r < rows.size(); ++r) {
        const auto& v = rows[r];
        Delivery d;
        d.scenario = v[idx["scenario"]]; d.category = v[idx["category"]];
        d.unit = v[idx["unit"]];
        d.seqFirst = std::stoi(v[idx["sequence_first"]]);
        d.seqEnd = std::stoi(v[idx["sequence_end"]]);
        d.revision = std::stoi(v[idx["revision"]]);
        d.arrival = std::stod(v[idx["arrival"]]);
        out.push_back(d);
    }
    std::sort(out.begin(), out.end(), [](const Delivery& a, const Delivery& b) {
        return a.arrival < b.arrival;
    });
    return out;
}

std::vector<SummaryRecord> loadSummaries(const std::string& path,
                                         const std::vector<Delivery>& deliveries,
                                         const std::string& scenario) {
    auto rows = readCsv(path);
    auto idx = headerMap(rows[0]);
    std::vector<SummaryRecord> out;
    double summaryArrival = 1e300;
    for (const auto& d : deliveries)
        if (d.scenario == scenario && d.category == "summary")
            summaryArrival = std::min(summaryArrival, d.arrival);
    for (size_t r = 1; r < rows.size(); ++r) {
        const auto& v = rows[r];
        if (v[idx["kind"]] != "velocity") continue;
        SummaryRecord s;
        s.scenario = scenario;
        s.kind = v[idx["kind"]]; s.layout = v[idx["layout"]];
        s.qualifier = v[idx["qualifier"]];
        s.x = std::stod(v[idx["x"]]); s.tStart = std::stod(v[idx["t_start"]]);
        s.tEnd = std::stod(v[idx["t_end"]]); s.frequency = std::stod(v[idx["frequency"]]);
        s.lower = std::stod(v[idx["lower"]]); s.upper = std::stod(v[idx["upper"]]);
        s.arrival = summaryArrival; // 摘要只在对应 summary 来件到达后可纳入
        out.push_back(s);
    }
    return out;
}

std::vector<InputLimit> loadInputs(const std::string& path) {
    auto rows = readCsv(path);
    auto idx = headerMap(rows[0]);
    std::vector<InputLimit> out;
    for (size_t r = 1; r < rows.size(); ++r) {
        const auto& v = rows[r];
        InputLimit l;
        l.kind = v[idx["kind"]]; l.layout = v[idx["layout"]];
        l.qualifier = v[idx["qualifier"]];
        l.x = std::stod(v[idx["x"]]); l.tStart = std::stod(v[idx["t_start"]]);
        l.tEnd = std::stod(v[idx["t_end"]]); l.frequency = std::stod(v[idx["frequency"]]);
        l.lower = std::stod(v[idx["lower"]]); l.upper = std::stod(v[idx["upper"]]);
        out.push_back(l);
    }
    return out;
}

std::vector<BookingEvent> loadBookings(const std::string& path) {
    auto rows = readCsv(path);
    auto idx = headerMap(rows[0]);
    std::vector<BookingEvent> out;
    for (size_t r = 1; r < rows.size(); ++r) {
        const auto& v = rows[r];
        BookingEvent e;
        e.scenario = v[idx["scenario"]]; e.event = v[idx["event"]];
        e.reservation = v[idx["reservation"]]; e.device = v[idx["device"]];
        e.revision = std::stoi(v[idx["revision"]]);
        e.arrival = std::stod(v[idx["arrival"]]); e.x = std::stod(v[idx["x"]]);
        e.tStart = std::stod(v[idx["t_start"]]); e.tEnd = std::stod(v[idx["t_end"]]);
        out.push_back(e);
    }
    std::sort(out.begin(), out.end(), [](const BookingEvent& a, const BookingEvent& b) {
        return a.arrival < b.arrival;
    });
    return out;
}

std::vector<StandardCert> loadCerts(const std::string& path) {
    auto rows = readCsv(path);
    auto idx = headerMap(rows[0]);
    std::vector<StandardCert> out;
    for (size_t r = 1; r < rows.size(); ++r) {
        const auto& v = rows[r];
        StandardCert c;
        c.certificate = v[idx["certificate"]]; c.reservation = v[idx["reservation"]];
        c.device = v[idx["device"]]; c.status = v[idx["status"]];
        c.issuedAt = std::stod(v[idx["issued_at"]]);
        c.validStart = std::stod(v[idx["valid_start"]]);
        c.validEnd = std::stod(v[idx["valid_end"]]);
        out.push_back(c);
    }
    return out;
}

ClockModel buildClock(const std::vector<ClockCal>& cals, const std::string& unit,
                      int endRevision) {
    ClockModel clk; clk.unit = unit;
    const ClockCal *cs = nullptr, *ce = nullptr;
    for (const auto& c : cals) {
        if (c.unit != unit) continue;
        if (c.trigger == "start") {
            if (!cs || c.revision >= cs->revision) cs = &c;
        } else {
            if (c.revision <= endRevision && (!ce || c.revision >= ce->revision))
                ce = &c;
        }
    }
    if (!cs || !ce) return clk;
    clk.tickStart = static_cast<double>(cs->localTick);
    clk.tickEnd = static_cast<double>(ce->localTick);
    const double dtick = ce->localTick - cs->localTick;
    // t = α tick + β；在四角枚举上取并集界。
    double aLo = 1e300, aHi = -1e300, bLo = 1e300, bHi = -1e300;
    const double ts[2] = {cs->tLo, cs->tHi};
    const double te[2] = {ce->tLo, ce->tHi};
    for (double t0 : ts) for (double t1 : te) {
        const double alpha = (t1 - t0) / dtick;
        const double beta = t0 - alpha * cs->localTick;
        aLo = std::min(aLo, alpha); aHi = std::max(aHi, alpha);
        bLo = std::min(bLo, beta); bHi = std::max(bHi, beta);
    }
    clk.alphaLo = aLo; clk.alphaHi = aHi; clk.betaLo = bLo; clk.betaHi = bHi;
    clk.feasible = aLo > 0.0 && std::isfinite(aLo);
    return clk;
}

void ClockModel::mapTick(long tick, double& tlo, double& thi) const {
    const double z = static_cast<double>(tick);
    double l = 1e300, h = -1e300;
    for (double a : {alphaLo, alphaHi})
        for (double b : {betaLo, betaHi}) {
            const double t = a * z + b;
            l = std::min(l, t); h = std::max(h, t);
        }
    tlo = l; thi = h;
}

bool ClockModel::covers(long tick) const {
    double lo, hi; mapTick(tick, lo, hi);
    double sLo, sHi; mapTick(static_cast<long>(tickStart), sLo, sHi);
    double eLo, eHi; mapTick(static_cast<long>(tickEnd), eLo, eHi);
    return hi >= sLo && lo <= eHi;
}

std::vector<bool> coverageAt(const std::vector<Delivery>& deliv,
                             const std::string& scenario, const std::string& unit,
                             int nSeq, double now) {
    std::vector<bool> cov(nSeq, false);
    for (const auto& d : deliv) {
        if (d.scenario != scenario || d.category != "trace" || d.unit != unit) continue;
        if (d.arrival > now) continue;
        for (int s = d.seqFirst; s < d.seqEnd && s < nSeq; ++s) cov[s] = true;
    }
    return cov;
}

namespace {

// 单条观测对物理速度的约束区间（已含增益误差与削顶方向）。
Interval obsInterval(const Observation& o) {
    if (o.qualifier == "saturated_high")
        return {o.reading - GAIN_TOL, VEL_HI}; // 上侧只给界限
    if (o.qualifier == "saturated_low")
        return {VEL_LO, o.reading + GAIN_TOL};
    if (o.qualifier == "uncalibrated")
        return {VEL_LO, VEL_HI};
    return {o.reading - GAIN_TOL, o.reading + GAIN_TOL};
}

// 在固定 (alpha,beta) 下，时刻 t 的速度可行区间；返回 false 表示该时刻只能用全速度限。
bool boundAtFixedClock(const std::vector<Observation>& obs, double alpha, double beta,
                       const std::vector<bool>& available, double t, Interval& out) {
    // 找包围 t 的两条有效观测（按映射时刻）。
    int left = -1, right = -1;
    for (int k = 0; k < static_cast<int>(obs.size()); ++k) {
        if (!available[obs[k].sequence]) continue;
        const double tk = alpha * obs[k].localTick + beta;
        if (tk <= t + 1e-15) left = k;
        if (tk >= t - 1e-15 && right < 0) { right = k; break; }
    }
    if (left < 0 || right < 0) return false;
    const double tl = alpha * obs[left].localTick + beta;
    const double tr = alpha * obs[right].localTick + beta;
    if (tr - tl > MAX_REBUILD_GAP) return false; // 缺片：只能用全速度限
    const Interval il = obsInterval(obs[left]);
    const Interval ir = obsInterval(obs[right]);
    if (left == right) { out = il; return true; }
    const double w = (t - tl) / (tr - tl);
    out.lo = il.lo * (1.0 - w) + ir.lo * w;
    out.hi = il.hi * (1.0 - w) + ir.hi * w;
    out.lo = std::max(out.lo, VEL_LO); out.hi = std::min(out.hi, VEL_HI);
    return true;
}

} // namespace

Interval velocityBoundAt(const std::vector<Observation>& obs, const ClockModel& clk,
                         const std::vector<bool>& available, double t) {
    double lo = VEL_HI, hi = VEL_LO;
    bool any = false;
    constexpr int G = 41;
    for (int ia = 0; ia < G; ++ia) {
        const double alpha = clk.alphaLo +
            (clk.alphaHi - clk.alphaLo) * ia / (G - 1);
        for (int ib = 0; ib < G; ++ib) {
            const double beta = clk.betaLo +
                (clk.betaHi - clk.betaLo) * ib / (G - 1);
            Interval iv;
            if (boundAtFixedClock(obs, alpha, beta, available, t, iv)) {
                lo = std::min(lo, iv.lo); hi = std::max(hi, iv.hi); any = true;
            }
        }
    }
    if (!any) return {VEL_LO, VEL_HI};
    return {std::max(lo, VEL_LO), std::min(hi, VEL_HI)};
}

BandBounds bandBounds(const std::vector<Observation>& obs, const ClockModel& clk,
                      const std::vector<bool>& available, double t0, double span,
                      double freq) {
    constexpr int M = 128;
    constexpr int G = 21; // 时钟角点网格（共同钟差，不为各点挑钟）
    double ampLo = 1e300, ampHi = 0.0;
    int usable = 0; bool truncated = false;
    for (int ia = 0; ia < G; ++ia) {
        const double alpha = clk.alphaLo +
            (clk.alphaHi - clk.alphaLo) * ia / (G - 1);
        for (int ib = 0; ib < G; ++ib) {
            const double beta = clk.betaLo + (clk.betaHi - clk.betaLo) * ib / (G - 1);
            double mean = 0.0;
            std::array<Interval, M> iv{};
            std::array<double, M> tj{};
            bool allBounded = true;
            for (int j = 0; j < M; ++j) {
                tj[j] = t0 + span * j / M;
                if (!boundAtFixedClock(obs, alpha, beta, available, tj[j], iv[j]))
                    allBounded = false;
                mean += 0.5 * (iv[j].lo + iv[j].hi);
            }
            if (!allBounded) { truncated = true; continue; }
            mean /= M;
            // 投影区间：独立取界，再合成可证幅值界
            double psLo = 0, psHi = 0, pcLo = 0, pcHi = 0;
            for (int j = 0; j < M; ++j) {
                const double s = std::sin(2.0 * LOCAL_PI * freq * tj[j]);
                const double c = std::cos(2.0 * LOCAL_PI * freq * tj[j]);
                const double dl = iv[j].lo - mean, dh = iv[j].hi - mean;
                const double a = s * dl, b = s * dh;
                psLo += std::min(a, b); psHi += std::max(a, b);
                const double e = c * dl, g = c * dh;
                pcLo += std::min(e, g); pcHi += std::max(e, g);
            }
            const auto ampOf = [](double xlo, double xhi, double ylo, double yhi) {
                // sqrt 单调：最小在各分量最接近 0 的取值，最大在四角最远点
                const double nx = (xlo <= 0 && xhi >= 0) ? 0.0 :
                    std::min(std::abs(xlo), std::abs(xhi));
                const double ny = (ylo <= 0 && yhi >= 0) ? 0.0 :
                    std::min(std::abs(ylo), std::abs(yhi));
                const double lo2 = nx * nx + ny * ny;
                double hi2 = 0.0;
                for (double x : {xlo, xhi}) for (double y : {ylo, yhi})
                    hi2 = std::max(hi2, x * x + y * y);
                return Interval{std::sqrt(lo2), std::sqrt(hi2)};
            };
            const Interval a1 = ampOf(psLo, psHi, pcLo, pcHi);
            ampLo = std::min(ampLo, (2.0 / M) * a1.lo);
            ampHi = std::max(ampHi, (2.0 / M) * a1.hi);
            usable = M;
        }
    }
    // 截断点（缺片/削顶导致的全限回退）显式标注，不当作零响应。
    for (const auto& o : obs) {
        if (!available[o.sequence]) { truncated = true; continue; }
        if (o.qualifier != "clean") truncated = true;
    }
    BandBounds b;
    b.ampLo = usable ? ampLo : 0.0;
    b.ampHi = usable ? ampHi : VEL_HI;
    b.usableSamples = usable;
    b.truncated = truncated;
    return b;
}

} // namespace bench
