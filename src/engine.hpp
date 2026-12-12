// engine.hpp — 变分有限差分（节点 DOF）Euler–Bernoulli 梁引擎
//
// 弯曲刚度来自离散弯曲能 U_b = 1/2 Σ EI_i κ_i²，简支端，质量归并到节点。
// 材料界面、托座区间以节点指示函数进入；同一运动载荷过程贯穿两场，
// 两场之间不重置初值。能量账按同一离散模型的储能/做功/耗散核对。
#pragma once
#include <array>
#include <string>
#include <vector>

namespace bench {

constexpr double PI = 3.14159265358979323846;

struct MountConfig {
    double k = 0.0, c = 0.0;
    double xa = 0.0, xb = 0.0;
    double engageAt = -1.0; // <0 表示从首场起就在
};

struct ScenarioConfig {
    std::string name;
    int N = 1000;              // 内部空间自由度数（空间中档）
    double dt = 1.0 / 1600.0;  // 时间中档
    double tEnd = 2.1;
    // 载荷
    double loadX0 = 0.05, loadX1 = 0.95;
    double halfWidth = 0.025;
    double peakLoad = 0.06;
    double run1a = 0.15, run1b = 0.75;
    double run2a = 0.95, run2b = 1.55;
    double rampFrac = 0.1;
    // 梁
    double xJoin = 0.52;
    double eiLeft = 0.018, eiRight = 0.024, rho = 1.0;
    // 托座
    MountConfig m1{5.0, 2.0, 0.22, 0.29, -1.0};
    MountConfig m2{5.0, 2.0, 0.65, 0.71, -1.0};
    MountConfig iso{0.8, 0.08, 0.40, 0.47, 0.82};
    bool useIsolator = false;
    bool softMounts = false;
    // 参考模式：均匀 EI、无托座、初始 a sin(πx)
    bool referenceMode = false;
    double refAmplitude = 0.0, refEI = 0.0;
    bool storeSnapshots = false; // 逐时保存含端点的位移场
};

struct EnergyLog {
    double workLoad = 0.0;
    double workEngage = 0.0;
    double dissipated = 0.0;
    double finalEnergy = 0.0;
    double engageEnergy = 0.0;
    double residual() const {
        double denom = std::abs(workLoad) + std::abs(workEngage);
        if (denom < 1e-10) denom = 1e-10;
        return std::abs(finalEnergy + dissipated - workLoad - workEngage) / denom;
    }
};

struct BeamResult {
    int N = 0;
    double h = 0.0, dt = 0.0;
    int steps = 0;
    // 测点速度轨迹；测点顺序 0.32, 0.36, 0.50, 0.55, 0.80
    std::array<std::vector<double>, 5> probes;
    std::array<double, 5> probeX{0.32, 0.36, 0.50, 0.55, 0.80};
    std::vector<double> snapshots; // storeSnapshots 时：(steps+1)×(N+1) 含端点位移
    // 承诺/登记量
    double maxAbsV36 = 0.0;
    double peak55 = 0.0, peak80 = 0.0;
    double amp32_f25 = 0.0, amp32_f50 = 0.0;
    double amp50_f25 = 0.0, amp50_f50 = 0.0;
    EnergyLog energy;
};

struct RefComparison {
    int points = 0;
    double relRms = 0.0; // 相对 RMS 误差
    double maxAbs = 0.0;
};

BeamResult runBeam(const ScenarioConfig& sc);

// 均匀参考 a sin(πx) 的解析解。
double uniformAnalytic(double a, double d, double t, double x);

// 与 201 点解析来件同网格的时空相对 RMS（等体积观测点）。
RefComparison compareUniform(const BeamResult& r, const ScenarioConfig& sc,
                             int nx = 201, int nt = 41);

// 求解器自校验：随机 SPD 五对角系统，带状解与稠密高斯消元最大残差。
double solverSelfTest(int n = 120);

} // namespace bench
