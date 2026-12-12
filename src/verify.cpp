// verify.cpp — 硬性验收指标的自动化断言（两核、内存/时间由 run.sh 外层约束）。
#include "bench.hpp"
#include "booking.hpp"
#include <cassert>
#include <cstdio>

using namespace bench;

int main() {
    int failures = 0;
    auto check = [&](bool ok, const char* name) {
        std::printf("  [%s] %s\n", ok ? "PASS" : "FAIL", name);
        if (!ok) ++failures;
    };

    // 1. 均匀参考 RMS <= 0.012，三档空间/时间。
    std::printf("[1] 均匀简支梁单模态参考\n");
    double worstRms = 0.0;
    for (int N : {250, 1000, 2000})
        for (double dt : {1.0 / 800.0, 1.0 / 1600.0, 1.0 / 3200.0}) {
            ScenarioConfig sc; sc.N = N; sc.dt = dt; sc.tEnd = 0.7;
            sc.referenceMode = true; sc.refAmplitude = 0.04; sc.refEI = 0.018;
            sc.storeSnapshots = true;
            BeamResult r = runBeam(sc);
            worstRms = std::max(worstRms, compareUniform(r, sc, 201, 8).relRms);
        }
    check(worstRms <= 0.012, "相对 RMS 误差 <= 0.012");

    // 2. 2000 空间 DOF、两案、2.1 记录、能量闭合 < 0.6%。
    std::printf("[2] 能量闭合（N=2000，记录 2.1）\n");
    double worstRes = 0.0;
    for (bool iso : {false, true}) {
        ScenarioConfig sc; sc.N = 2000; sc.dt = 1.0 / 1600.0; sc.tEnd = 2.1;
        sc.useIsolator = iso; sc.softMounts = true;
        if (!iso) sc.run2b = 1.75;
        BeamResult r = runBeam(sc);
        worstRes = std::max(worstRes, r.energy.residual());
    }
    check(worstRes < 0.006, "归一化离散能量闭合残差 < 0.6%");

    // 3. 求解器数值精度。
    std::printf("[3] 带状求解器\n");
    check(solverSelfTest(200) < 1e-10, "带状 Cholesky 相对残差 < 1e-10");

    // 4. 同一运动载荷过程：第一场残余在第二场登记窗前非零。
    std::printf("[4] 两场连续（不重置初值）\n");
    ScenarioConfig sc; sc.N = 1000; sc.dt = 1.0 / 1600.0; sc.tEnd = 2.1;
    sc.softMounts = true; sc.run2b = 1.75;
    BeamResult r = runBeam(sc);
    int n = static_cast<int>(1.02 / sc.dt);
    double residual = 0.0;
    for (int k = n - 200; k < n; ++k) residual += std::abs(r.probes[3][k]);
    check(residual > 0.0, "第二场窗前存在第一场残余（叠加而非空台）");

    // 5. 第一处后窗承诺上限。
    check(r.maxAbsV36 <= 0.095, "x=.36 窗[.2,1.2] 最大绝对速度 <= 0.095");

    // 6. 预约状态机：场景分账、标准件凭据、补正重判、重放确定性。
    std::printf("[5] 预约状态机\n");
    auto certs = loadCerts("samples/standard-certificates.csv");
    auto bookings = loadBookings("samples/booking-replay.csv");
    BookingLedger ledger(certs);
    for (const auto& e : bookings) ledger.ingest(e);
    const auto& normal = ledger.slots("normal");
    const auto& boundary = ledger.slots("boundary");
    check(normal.at("N22").state == SlotState::Confirmed, "normal N22 正式凭据签发");
    check(boundary.at("S22").state == SlotState::Standard, "boundary S22 标准件凭据绑定");
    check(boundary.at("B22").state == SlotState::Rejected, "B22 过确认截止被拒");
    auto reopened = ledger.rejudgeAfterCorrection("boundary", 0.99);
    check(!reopened.empty(), "补正到达后未执行登记重新判断");

    std::printf("\n%s（%d 项失败）\n", failures == 0 ? "全部验收通过" : "存在失败项", failures);
    return failures == 0 ? 0 : 1;
}
