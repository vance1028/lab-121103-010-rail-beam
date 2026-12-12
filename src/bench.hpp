// bench.hpp — 顶层场景编排：材料/托座候选、两场响应、登记窗判定、补测频段。
#pragma once
#include "engine.hpp"
#include "evidence.hpp"
#include <array>
#include <string>
#include <vector>

namespace bench {

// 托座四候选：stiff/soft × 是否加隔振托座。
struct Candidate {
    std::string label;
    bool soft = false;
    bool isolator = false;
};

struct CandidateResult {
    Candidate cand;
    BeamResult beam;
    bool passesV36 = false;        // 第一处后窗 |v|<=0.095
    bool passesRegister = false;   // 第二处两窗峰 <0.10 且相差 >=0.020
    double band50f5 = 0.0;
};

struct ScenarioReport {
    std::string scenario;
    std::vector<CandidateResult> candidates;
    // 所有可行候选共同通过的第二处位置
    bool canRegister55 = false, canRegister80 = false;
    double firstRearWindow = 0.0;  // 第一处后窗承诺值（max|v| at x=.36）
};

// 四个托座候选，按协议第二场时长配置（加座 1.55，减速不加座 1.75）。
std::vector<Candidate> mountCandidates();

// 运行一个场景的全部候选（同一运动载荷过程，两场不重置初值）。
ScenarioReport evaluateScenario(const std::string& name, int N, double dt);

// 记录器可证频段与候选匹配后的频段，结合来件门控。
struct EvidenceReport {
    std::string scenario;
    PositionEvidence pos32, pos50;
    SummaryRecord summary;
    bool summaryAvailable = false;
};

EvidenceReport evaluateEvidence(
    const std::string& scenario,
    const std::map<std::string, std::vector<ClockCal>>& clocks,
    const std::map<std::string, std::vector<Observation>>& recorders,
    const std::vector<Delivery>& deliveries,
    const std::vector<SummaryRecord>& summaries,
    double now);

} // namespace bench
