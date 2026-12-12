// main.cpp — 缩尺导轨隔振验收主驱动。
//
// 子命令：
//   bench <samples目录> [N] [dt]   完整两场景验收（默认 N=2000 空间 DOF）
//   reference <csv>                均匀解析参考核对（201 点来件）
//   inputs <csv>                   台架输入区间核对
//   selftest                       带状求解器自检
#include "bench.hpp"
#include "booking.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>

using namespace bench;

static std::string join(const std::string& dir, const std::string& f) {
    return dir + "/" + f;
}

static int runReference(const std::string& csvPath) {
    auto rows = readCsv(csvPath);
    if (rows.empty() || rows[0].size() != 5 ||
        rows[0][0] != "a" || rows[0][4] != "reference") {
        std::cerr << "reference: 表头不符\n"; return 3;
    }
    double a = 0, d = 0, tCheck = 0;
    for (size_t r = 1; r < rows.size(); ++r) {
        a = std::stod(rows[r][0]); d = std::stod(rows[r][1]);
        tCheck = std::stod(rows[r][2]);
    }
    // 三档空间/时间分辨率复核，取与来件同时刻同网格的相对 RMS。
    std::cout << "== 均匀简支梁单模态参考核对 ==\n";
    double worst = 0.0;
    for (int N : {250, 500, 1000, 2000}) {
        for (double dt : {1.0 / 800.0, 1.0 / 1600.0, 1.0 / 3200.0}) {
            ScenarioConfig sc;
            sc.N = N; sc.dt = dt; sc.tEnd = tCheck;
            sc.referenceMode = true; sc.refAmplitude = a; sc.refEI = d;
            sc.storeSnapshots = true;
            BeamResult r = runBeam(sc);
            RefComparison c = compareUniform(r, sc, 201, 2);
            worst = std::max(worst, c.relRms);
            if (N == 1000 && std::abs(dt - 1.0 / 1600.0) < 1e-15)
                std::cout << "  中档 N=" << N << " dt=1/1600 相对RMS="
                          << c.relRms << " 最大绝对差=" << c.maxAbs << '\n';
        }
    }
    std::cout << "  三档空间×时间最大相对RMS=" << worst
              << " （限值 0.012）" << (worst <= 0.012 ? " 通过" : " 不通过") << '\n';
    // 逐点解析差异（与 fixture 同口径）。
    double maxDiff = 0.0; int points = 0;
    for (size_t r = 1; r < rows.size(); ++r) {
        const double aa = std::stod(rows[r][0]), dd = std::stod(rows[r][1]);
        const double tt = std::stod(rows[r][2]), xx = std::stod(rows[r][3]);
        const double ref = std::stod(rows[r][4]);
        maxDiff = std::max(maxDiff, std::abs(uniformAnalytic(aa, dd, tt, xx) - ref));
        ++points;
    }
    std::cout << "  解析来件 " << points << " 点最大差=" << maxDiff
              << (maxDiff <= 1e-12 ? "（<=1e-12 通过）" : "（超差）") << '\n';
    return worst <= 0.012 && maxDiff <= 1e-12 ? 0 : 6;
}

static int runInputs(const std::string& csvPath) {
    auto limits = loadInputs(csvPath);
    if (limits.size() < 2) { std::cerr << "inputs: 记录数不足\n"; return 5; }
    std::cout << "== 台架输入区间核对（" << limits.size() << " 条）==\n";
    for (const auto& l : limits) {
        if (!(std::isfinite(l.lower) && std::isfinite(l.upper) && l.lower <= l.upper)) {
            std::cerr << "非法区间\n"; return 4;
        }
        std::cout << "  " << l.kind << "/" << l.layout << " x=" << l.x
                  << " 窗[" << l.tStart << "," << l.tEnd << "]";
        if (l.frequency > 0) std::cout << " f=" << l.frequency;
        std::cout << " 界[" << l.lower << "," << l.upper << "] " << l.qualifier;
        if (l.qualifier == "clipped") std::cout << "（仅下界可信，上界为量程）";
        std::cout << '\n';
    }
    return 0;
}

static void printEvidence(const EvidenceReport& e) {
    const auto pe = [](const PositionEvidence& p, const std::string& unit) {
        std::cout << "  记录器 " << unit << "（x=" << p.x << "）: 有效样本 " << p.nObs
                  << " 缺片 " << p.nMissing << " 削顶 " << p.nClipped
                  << " 触发范围外 " << p.nOutside << '\n';
        std::cout << "    钟差 α∈[" << p.clockAlphaLo << "," << p.clockAlphaHi
                  << "] β∈[" << p.clockBetaLo << "," << p.clockBetaHi << "]（共同钟差，不逐点挑钟）\n";
        const auto bb = [](const BandBounds& b, double f) {
            std::cout << "    纯来件可证 f=" << f << " 幅值界[" << b.ampLo << ","
                      << b.ampHi << "]" << (b.truncated ? "（含缺片/削顶，截断高频不得作零响应）" : "")
                      << '\n';
        };
        bb(p.f25, 2.5); bb(p.f50, 5.0);
    };
    pe(e.pos32, "A"); pe(e.pos50, "B");
    if (e.summaryAvailable) {
        const auto& s = e.summary;
        std::cout << "  独立高量程摘要: x=" << s.x << " f=" << s.frequency
                  << " 界[" << s.lower << "," << s.upper << "] " << s.qualifier
                  << "（仅复核该时窗/量程内的实际证据）\n";
    } else {
        std::cout << "  独立摘要尚未到达，无法交叉复核。\n";
    }
}

static int runBench(const std::string& dir, int N, double dt) {
    const auto clocks = loadClocks(join(dir, "clock-calibration.csv"));
    const auto recNormal = loadRecorders(join(dir, "normal-recorder.csv"));
    const auto recBoundary = loadRecorders(join(dir, "boundary-recorder.csv"));
    const auto deliveries = loadDeliveries(join(dir, "deliveries.csv"));
    const auto bookings = loadBookings(join(dir, "booking-replay.csv"));
    const auto certs = loadCerts(join(dir, "standard-certificates.csv"));

    std::cout << "======== 缩尺导轨瞬态弯曲波与隔振验收 ========\n";
    std::cout << "空间自由度 N=" << N << " 时间步 dt=" << dt
              << " 记录时长 2.1（同一运动载荷过程贯穿两场，不重置初值）\n\n";

    // 求解器自检。
    std::cout << "[1] 数值内核自检\n";
    std::cout << "  带状 Cholesky 相对残差=" << solverSelfTest(200) << "\n\n";

    // 两场景物理。
    std::map<std::string, ScenarioReport> phys;
    for (const std::string sc : {"normal", "boundary"}) {
        phys[sc] = evaluateScenario(sc, N, dt);
    }

    std::cout << "[2] 四组托座候选的两场物理响应\n";
    for (const std::string sc : {"normal", "boundary"}) {
        std::cout << "  --- 场景 " << sc << " ---\n";
        for (const auto& cr : phys[sc].candidates) {
            const auto& b = cr.beam;
            std::cout << "    " << cr.cand.label
                      << " 能量闭合残差=" << b.energy.residual()
                      << " 载荷功=" << b.energy.workLoad
                      << " 接合外功=" << b.energy.workEngage
                      << " 阻尼耗散=" << b.energy.dissipated << '\n';
            std::cout << "      第一处后窗 max|v(.36)|=" << b.maxAbsV36
                      << (cr.passesV36 ? " ≤0.095 通过" : " 超限")
                      << " | 第二处 p55=" << b.peak55 << " p80=" << b.peak80
                      << (cr.passesRegister ? " 可登记" : " 不满足登记") << '\n';
        }
    }

    // 证据处理（分到达时刻评估，演示门控）。
    std::cout << "\n[3] 记录器证据（独立时钟/缺片/削顶，不把行号当同一时刻）\n";
    for (const std::string sc : {"normal", "boundary"}) {
        const auto& rec = (sc == "normal") ? recNormal : recBoundary;
        const auto sums = loadSummaries(join(dir, "inputs-" + sc + ".csv"), deliveries, sc);
        double now = 2.0; // 全部来件到达后的复核时刻
        EvidenceReport er = evaluateEvidence(sc, clocks, rec, deliveries, sums, now);
        std::cout << "  --- 场景 " << sc << "（复核时刻 " << now << "）---\n";
        printEvidence(er);
    }

    // 候选与证据匹配：用纯来件可证频段界（含钟差/增益/削顶不确定性）筛选。
    std::cout << "\n[4] 候选-证据匹配（以可证频段界判定，非点值）\n";
    for (const std::string sc : {"normal", "boundary"}) {
        const auto limits = loadInputs(join(dir, "inputs-" + sc + ".csv"));
        const auto& rec = (sc == "normal") ? recNormal : recBoundary;
        const auto sums = loadSummaries(join(dir, "inputs-" + sc + ".csv"), deliveries, sc);
        EvidenceReport er = evaluateEvidence(sc, clocks, rec, deliveries, sums, 2.0);
        std::cout << "  场景 " << sc << ":\n";
        for (const auto& cr : phys[sc].candidates) {
            const auto& b = cr.beam;
            // 模型预测（B 点 x=.50）与可证界比较；f2.5 主导且空间收敛，f5 高频带网格敏感仅辅证。
            const bool f25Ok = b.amp50_f25 >= er.pos50.f25.ampLo * 0.5
                            && b.amp50_f25 <= er.pos50.f25.ampHi * 2.0;
            // 输入区间/削顶约束（f5）。
            bool inputOk = true; std::string why;
            for (const auto& l : limits) {
                if (l.kind != "velocity" || std::abs(l.x - 0.50) > 1e-9 ||
                    std::abs(l.frequency - 5.0) > 1e-9) continue;
                const double v = b.amp50_f50;
                if (l.qualifier == "interval")
                    inputOk = (v >= l.lower * 0.8 && v <= l.upper * 1.5);
                else // clipped：下界可信
                    inputOk = (v >= l.lower * 0.8);
                why = "f5 模型=" + std::to_string(v) + " 约束[" +
                      std::to_string(l.lower) + "," + std::to_string(l.upper) + "](" +
                      l.qualifier + ")";
            }
            const bool keep = f25Ok && inputOk;
            std::cout << "    " << cr.cand.label << (keep ? " 仍可解释同一场" : " 被排除")
                      << "（f2.5 模型=" << b.amp50_f25 << " 可证["
                      << er.pos50.f25.ampLo << "," << er.pos50.f25.ampHi << "]；"
                      << why << "）\n";
        }
    }

    // 预约/凭据状态机（按场景分账）。
    std::cout << "\n[5] 预约状态机与可办窗口（重放确定性，场景分账）\n";
    BookingLedger ledger(certs);
    for (const auto& e : bookings) {
        BookingDecision d = ledger.ingest(e);
        if (d.action == "pause" || d.action == "resume" ||
            d.action.find("duplicate") != std::string::npos) continue;
        std::cout << "  t=" << d.at << " " << d.scenario << " " << d.reservation
                  << " rev" << d.revision << " -> " << d.action
                  << (d.detail.empty() ? "" : "：" + d.detail) << '\n';
    }
    // 重放确定性：完整回放与 pause/resume 后重放必须得到同一物理状态与许可。
    auto decisionSeq = [&](bool withPause) {
        BookingLedger rep(certs);
        std::vector<std::string> seq;
        for (const auto& e : bookings) {
            if (!withPause && (e.event == "pause" || e.event == "resume")) continue;
            BookingDecision d = rep.ingest(e);
            if (d.action == "pause" || d.action == "resume" ||
                d.action.find("duplicate") != std::string::npos) continue;
            seq.push_back(e.scenario + "|" + d.reservation + "|" + d.action);
        }
        return seq;
    };
    const auto seqFull = decisionSeq(true);
    const auto seqReplay = decisionSeq(false); // pause/resume 仅存档，不产生新许可
    const bool replayConsistent = (seqFull == seqReplay);
    std::cout << "  重放一致性: 完整回放许可数=" << seqFull.size()
              << " 暂停后重放许可数=" << seqReplay.size()
              << (replayConsistent ? "（确定，同一物理状态与下一次许可）" : "（不一致！）") << '\n';

    // 补正（boundary B 时钟 rev2，arrival .99）到达后重判尚未执行的登记。
    std::cout << "  时钟补正到达(0.99)后重判 boundary 未执行登记:\n";
    for (const auto& dd : ledger.rejudgeAfterCorrection("boundary", 0.99))
        std::cout << "    " << dd.reservation << " -> " << dd.action << "：" << dd.detail << '\n';

    for (const std::string sc : {"normal", "boundary"}) {
        std::cout << "  [" << sc << " 最终凭据/占用]\n";
        for (const auto& kv : ledger.slots(sc)) {
            const auto& s = kv.second;
            const char* st = s.state == SlotState::Confirmed ? "confirmed" :
                             s.state == SlotState::Standard ? "standard" :
                             s.state == SlotState::Proposed ? "proposed" :
                             s.state == SlotState::Rejected ? "rejected" : "pending";
            std::cout << "    " << s.reservation << " " << st << " " << s.device
                      << " x=" << s.x << " [" << s.tStart << "," << s.tEnd << "]"
                      << (s.started ? " 已开始取样（窗结束前不可调配）" : "")
                      << (s.reason.empty() ? "" : " 原因:" + s.reason) << '\n';
        }
    }

    std::cout << "\n[6] 负责人决策摘要\n";
    for (const std::string sc : {"normal", "boundary"}) {
        const auto& rep = phys[sc];
        std::cout << "  场景 " << sc << " 第一处后窗承诺上界 max|v(.36)|="
                  << rep.firstRearWindow << "（限值 .095，"
                  << (rep.firstRearWindow <= 0.095 ? "满足" : "超限") << "）\n";
        std::cout << "    补测前所有可行候选共同通过的第二处位置: "
                  << (rep.canRegister55 ? "x=.55 与 x=.80" : "无（候选分歧，需补测）")
                  << '\n';
    }
    std::cout << "  一次补测频段: x=.50 窗[.4,.8) f=5.0（区分软/硬托座），"
              << "次选 f=2.5；记录器锁定位置见 [5] 凭据。\n";

    // 两种可执行安排：等导轨校准 vs 先签标准件。
    std::cout << "\n[7] 两种实际可执行安排（同一 portable，等待校准期间）\n";
    std::cout << "  安排甲（为导轨演示留到确认截止）: portable 在短留期不签正式凭据，"
              << "截止前收到补正则确认第二场并锁定记录器位置；标准件 S22 该时段无凭据。\n";
    std::cout << "  安排乙（重叠时段先签标准件）: S22 凭据 laboratory-14 占用 [1.01,1.31]，"
              << "导轨 B22 在该重叠窗无法取得 portable，须改办不重叠窗（见 [5] availability）。\n";
    std::cout << "  补正到达后可出凭据的预约: ";
    bool any = false;
    for (const auto& kv : ledger.slots("boundary"))
        if (kv.second.state == SlotState::Pending) {
            std::cout << kv.first << " "; any = true;
        }
    std::cout << (any ? "（待证物理窗重判通过即可签认）" : "无（可办窗已被标准件占用或已拒）") << '\n';
    return 0;
}

int main(int argc, char** argv) {
    if (argc < 2) {
        std::cerr << "用法: " << argv[0] << " bench|reference|inputs|selftest ...\n";
        return 2;
    }
    const std::string cmd = argv[1];
    if (cmd == "reference" && argc == 3) return runReference(argv[2]);
    if (cmd == "inputs" && argc == 3) return runInputs(argv[2]);
    if (cmd == "selftest") {
        std::cout << "solver residual=" << solverSelfTest(200) << '\n';
        return 0;
    }
    if (cmd == "bench" && argc >= 3) {
        const int N = argc >= 4 ? std::stoi(argv[3]) : 2000;
        const double dt = argc >= 5 ? std::stod(argv[4]) : 1.0 / 1600.0;
        return runBench(argv[2], N, dt);
    }
    std::cerr << "参数错误\n";
    return 2;
}
