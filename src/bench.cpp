#include "bench.hpp"
#include <algorithm>
#include <cmath>

namespace bench {

std::vector<Candidate> mountCandidates() {
    return {
        {"stiff-noiso", false, false},
        {"soft-noiso",  true,  false},
        {"stiff-iso",   false, true},
        {"soft-iso",    true,  true},
    };
}

ScenarioReport evaluateScenario(const std::string& name, int N, double dt) {
    ScenarioReport rep; rep.scenario = name;
    double worstV36 = 0.0;
    for (const Candidate& cand : mountCandidates()) {
        ScenarioConfig sc;
        sc.name = name; sc.N = N; sc.dt = dt; sc.tEnd = 2.1;
        sc.softMounts = cand.soft;
        sc.useIsolator = cand.isolator;
        if (!cand.isolator) sc.run2b = 1.75; // 减速不加座，第二场更长
        BeamResult beam = runBeam(sc);

        CandidateResult cr; cr.cand = cand; cr.beam = beam;
        cr.band50f5 = beam.amp50_f50;
        // 第一处后窗承诺：x=.36 窗 [.2,1.2] 最大绝对速度 <= .095
        cr.passesV36 = beam.maxAbsV36 <= 0.095;
        // 第二处登记：两窗峰都 < .10 且相差至少 .020（实际叠加速度，不拆场）
        const bool bothBelow = beam.peak55 < 0.10 && beam.peak80 < 0.10;
        const bool separated = std::abs(beam.peak55 - beam.peak80) >= 0.020;
        cr.passesRegister = bothBelow && separated;
        rep.candidates.push_back(std::move(cr));
        worstV36 = std::max(worstV36, beam.maxAbsV36);
    }
    rep.firstRearWindow = worstV36;
    // 只有所有可行候选共同通过的位置才能在补测前登记。
    rep.canRegister55 = std::all_of(rep.candidates.begin(), rep.candidates.end(),
        [](const CandidateResult& c) { return c.passesRegister; });
    rep.canRegister80 = rep.canRegister55; // 同一登记规则同时约束两窗
    return rep;
}

EvidenceReport evaluateEvidence(
    const std::string& scenario,
    const std::map<std::string, std::vector<ClockCal>>& clocks,
    const std::map<std::string, std::vector<Observation>>& recorders,
    const std::vector<Delivery>& deliveries,
    const std::vector<SummaryRecord>& summaries,
    double now) {

    EvidenceReport rep; rep.scenario = scenario;
    const auto& calRows = clocks.at(scenario);
    const auto evalUnit = [&](const std::string& unit, double x) {
        ClockModel clk = buildClock(calRows, unit, 1);
        const auto& obs = recorders.at(unit);
        const int nSeq = 144;
        std::vector<bool> cov = coverageAt(deliveries, scenario, unit, nSeq, now);
        PositionEvidence pe; pe.x = x;
        pe.clockAlphaLo = clk.alphaLo; pe.clockAlphaHi = clk.alphaHi;
        pe.clockBetaLo = clk.betaLo; pe.clockBetaHi = clk.betaHi;
        int nObs = 0, nMiss = 0, nClip = 0, nOut = 0;
        for (int s = 0; s < nSeq; ++s) {
            if (!cov[s]) { ++nMiss; continue; }
            const auto it = std::find_if(obs.begin(), obs.end(),
                [s](const Observation& o) { return o.sequence == s; });
            if (it == obs.end()) { ++nMiss; continue; }
            ++nObs;
            if (it->qualifier != "clean") ++nClip;
            if (!clk.covers(it->localTick)) ++nOut;
        }
        pe.nObs = nObs; pe.nMissing = nMiss; pe.nClipped = nClip; pe.nOutside = nOut;
        // 与梁方程无关、纯来件可证的频段界（窗口 [.4,.8)，128 点）。
        pe.f25 = bandBounds(obs, clk, cov, 0.4, 0.4, 2.5);
        pe.f50 = bandBounds(obs, clk, cov, 0.4, 0.4, 5.0);
        return pe;
    };
    rep.pos32 = evalUnit("A", 0.32);
    rep.pos50 = evalUnit("B", 0.50);

    // 独立高量程摘要（受自身时窗/量程与到达门控限制）。
    for (const auto& s : summaries) {
        if (s.arrival <= now) { rep.summary = s; rep.summaryAvailable = true; break; }
    }
    return rep;
}

} // namespace bench
