// evidence.hpp — 来件证据处理：独立时钟、缺片/削顶、频段可证界、
// 来件到达门控与预约（凭据）状态机。
#pragma once
#include <map>
#include <string>
#include <vector>

namespace bench {

constexpr double VEL_LO = -0.20, VEL_HI = 0.20;   // 全速度限
constexpr double SAT_LEVEL = 0.036;               // 仪表削顶标称值
constexpr double GAIN_TOL = 0.00035;              // 幅值标称误差
constexpr double MAX_REBUILD_GAP = 0.004;         // 线性包络重建最大实际间隔
constexpr double TRIG_NOM_START = 0.35, TRIG_NOM_END = 0.85;

struct ClockCal {
    std::string scenario, unit, trigger; // trigger: start/end
    int revision = 0;
    long localTick = 0;
    double tLo = 0.0, tHi = 0.0;
    double arrival = 0.0;
};

struct Observation {
    std::string unit, qualifier; // clean / saturated_high / saturated_low / uncalibrated
    long localTick = 0;
    int sequence = 0;
    double reading = 0.0;
};

struct Delivery {
    std::string scenario, category, unit; // trace / summary
    int seqFirst = 0, seqEnd = 0, revision = 0;
    double arrival = 0.0;
};

struct SummaryRecord {
    std::string scenario, kind, layout, qualifier;
    double x = 0.0, tStart = 0.0, tEnd = 0.0, frequency = 0.0;
    double lower = 0.0, upper = 0.0;
    double arrival = 0.0;
};

struct InputLimit {
    std::string kind, layout, qualifier;
    double x = 0.0, tStart = 0.0, tEnd = 0.0, frequency = 0.0;
    double lower = 0.0, upper = 0.0;
};

struct BookingEvent {
    std::string scenario, event, reservation, device;
    int revision = 0;
    double arrival = 0.0, x = 0.0, tStart = 0.0, tEnd = 0.0;
};

struct StandardCert {
    std::string certificate, reservation, device, status;
    double issuedAt = 0.0, validStart = 0.0, validEnd = 0.0;
};

// 一台记录器的时钟可行集：t = α·tick + β，α>0。
struct ClockModel {
    std::string unit;
    bool feasible = false;
    double alphaLo = 0.0, alphaHi = 0.0, betaLo = 0.0, betaHi = 0.0;
    double tickStart = 0.0, tickEnd = 0.0;
    // 给定本机 tick，物理时间可行区间。
    void mapTick(long tick, double& tlo, double& thi) const;
    bool covers(long tick) const; // tick 是否落在两触发点对应范围之内
};

struct Interval { double lo = 0.0, hi = 0.0; };

struct BandBounds {
    double ampLo = 0.0, ampHi = 0.0;
    int usableSamples = 0;
    bool truncated = false; // 窗口内含缺片/削顶，高频记录被截断
};

struct PositionEvidence {
    double x = 0.0;
    double clockAlphaLo = 0, clockAlphaHi = 0, clockBetaLo = 0, clockBetaHi = 0;
    int nObs = 0, nMissing = 0, nClipped = 0, nOutside = 0;
    // 仅由来件能证实的频段界（与梁方程无关）
    BandBounds f25, f50;
    // 与候选梁曲线匹配后的频段界
    double matchedF25Lo = 0, matchedF25Hi = 0, matchedF50Lo = 0, matchedF50Hi = 0;
    bool matched = false;
};

// ---------- CSV 解析 ----------
std::vector<std::vector<std::string>> readCsv(const std::string& path);
std::map<std::string, std::vector<ClockCal>> loadClocks(const std::string& path);
std::map<std::string, std::vector<Observation>> loadRecorders(const std::string& path);
std::vector<Delivery> loadDeliveries(const std::string& path);
std::vector<SummaryRecord> loadSummaries(const std::string& path,
                                         const std::vector<Delivery>& deliveries,
                                         const std::string& scenario);
std::vector<InputLimit> loadInputs(const std::string& path);
std::vector<BookingEvent> loadBookings(const std::string& path);
std::vector<StandardCert> loadCerts(const std::string& path);

// 用当前修订（revision 过滤）构建单台时钟可行模型。
ClockModel buildClock(const std::vector<ClockCal>& cals, const std::string& unit,
                      int endRevision);

// 时刻 t 的速度可行区间（考虑增益误差、削顶、缺片包络与全速度限）。
// availableSeq：已到达来件覆盖的 sequence 集合；obs 按 sequence 升序。
Interval velocityBoundAt(const std::vector<Observation>& obs, const ClockModel& clk,
                         const std::vector<bool>& available, double t);

// 窗口 [t0,t0+span) 128 等间隔、候选频率下的幅值可证界。
BandBounds bandBounds(const std::vector<Observation>& obs, const ClockModel& clk,
                      const std::vector<bool>& available, double t0, double span,
                      double freq);

// 来件覆盖：返回每个 sequence 是否在 arrival<=now 的 trace 半开范围内。
std::vector<bool> coverageAt(const std::vector<Delivery>& deliv,
                             const std::string& scenario, const std::string& unit,
                             int nSeq, double now);

} // namespace bench
