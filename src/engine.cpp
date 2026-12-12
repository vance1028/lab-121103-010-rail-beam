#include "engine.hpp"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <memory>
#include <random>
#include <sstream>
#include <stdexcept>

namespace bench {

namespace {

// 对称正定带状 Cholesky（L 下三角，半带宽 p=4 接口；弯曲算子实际半带宽 2）。
// 标准列向分解，零带条目按一般公式自然得到 0。
class BandSolver {
public:
    int n = 0, p = 0;
    std::vector<double> d;    // L 的对角
    std::vector<double> sub;  // sub[r*p + (r-c-1)] = L[r][c], r-c=1..p
    void build(const std::vector<double>& diag,
               const std::vector<double>& lower,
               const std::vector<double>& upper) {
        n = static_cast<int>(diag.size());
        p = 4;
        (void)lower;
        // 只信任上三角 upper：upper[i*p+(k-1)] = A[i][i+k]，镜像成下三角 A[r][r-k]。
        std::vector<double> a(n * (p + 1), 0.0);
        for (int i = 0; i < n; ++i)
            for (int k = 1; k <= p && i + k < n; ++k)
                a[(i + k) * p + (k - 1)] = upper[i * p + (k - 1)];
        d.assign(n, 0.0);
        sub.assign(n * p, 0.0);
        auto Lget = [&](int r, int c) -> double {
            if (r == c) return d[r];
            if (r - c >= 1 && r - c <= p) return sub[r * p + (r - c - 1)];
            return 0.0;
        };
        auto Lset = [&](int r, int c, double v) {
            if (r == c) d[r] = v;
            else sub[r * p + (r - c - 1)] = v;
        };
        for (int j = 0; j < n; ++j) {
            double sum = diag[j];
            for (int k = std::max(0, j - p); k < j; ++k) {
                const double ljk = Lget(j, k);
                sum -= ljk * ljk;
            }
            if (!(sum > 0.0)) throw std::runtime_error("non-positive-definite effective K");
            Lset(j, j, std::sqrt(sum));
            for (int i = j + 1; i < std::min(n, j + p + 1); ++i) {
                double s = a[i * p + (i - j - 1)];
                const int klo = std::max({0, i - p, j - p});
                for (int k = klo; k < j; ++k)
                    s -= Lget(i, k) * Lget(j, k);
                Lset(i, j, s / d[j]);
            }
        }
    }
    void solve(std::vector<double>& b) const {
        auto Lget = [&](int r, int c) -> double {
            if (r == c) return d[r];
            if (r - c >= 1 && r - c <= p) return sub[r * p + (r - c - 1)];
            return 0.0;
        };
        for (int i = 0; i < n; ++i) { // 前代 L y = b
            double s = b[i];
            for (int j = std::max(0, i - p); j < i; ++j) s -= Lget(i, j) * b[j];
            b[i] = s / d[i];
        }
        for (int i = n - 1; i >= 0; --i) { // 回代 L^T x = y
            double s = b[i];
            for (int j = i + 1; j < std::min(n, i + p + 1); ++j) s -= Lget(j, i) * b[j];
            b[i] = s / d[i];
        }
    }
};

double bump(double s, double w, double peakLoad) {
    if (std::abs(s) >= w) return 0.0;
    const double a = peakLoad / w; // ∫_{-w}^{w} a(1+cos(πs/w))/2 ds = a·w
    return 0.5 * a * (1.0 + std::cos(PI * s / w));
}

double envelope(const ScenarioConfig& sc, double t) {
    const auto one = [](double t, double t0, double t1, double ramp) {
        if (t < t0 || t > t1) return 0.0;
        if (t < t0 + ramp) return 0.5 * (1.0 - std::cos(PI * (t - t0) / ramp));
        if (t > t1 - ramp) return 0.5 * (1.0 + std::cos(PI * (t - (t1 - ramp)) / ramp));
        return 1.0;
    };
    const double r1 = (sc.run1b - sc.run1a) * sc.rampFrac;
    double e = one(t, sc.run1a, sc.run1b, r1);
    if (e != 0.0) return e;
    const double r2 = (sc.run2b - sc.run2a) * sc.rampFrac;
    return one(t, sc.run2a, sc.run2b, r2);
}

double loadCenter(const ScenarioConfig& sc, double t) {
    if (t >= sc.run1a && t <= sc.run1b)
        return sc.loadX0 + (t - sc.run1a) / (sc.run1b - sc.run1a)
                            * (sc.loadX1 - sc.loadX0);
    if (t >= sc.run2a && t <= sc.run2b)
        return sc.loadX0 + (t - sc.run2a) / (sc.run2b - sc.run2a)
                            * (sc.loadX1 - sc.loadX0);
    return t < sc.run1a ? sc.loadX0 : sc.loadX1;
}

} // namespace

// 索引约定：N 个内部 DOF 对应节点 1..N；固定端为节点 0 与 N+1；
// 共 N+1 个单元，h=1/(N+1)。DOF 下标 d = 节点号 j - 1，故节点 j∈[1,N] -> d∈[0,N-1]。
// 曲率点 i=1..N（与内部节点重合），κ_i=(u_{i-1}-2u_i+u_{i+1})/h²，
// 其中 u_0=u_{N+1}=0。
BeamResult runBeam(const ScenarioConfig& sc) {
    const int N = sc.N;
    const int nCell = N + 1;
    const double h = 1.0 / nCell;
    const int steps = static_cast<int>(std::lround(sc.tEnd / sc.dt));
    const double dt = sc.dt;

    const auto xAt = [&](int j) { return j * h; };
    const auto eiAt = [&](int j) {
        if (sc.referenceMode) return sc.refEI;
        return xAt(j) < sc.xJoin ? sc.eiLeft : sc.eiRight;
    };
    const auto inZone = [&](double x, double a, double b) { return x >= a && x <= b; };
    const double kmount = sc.softMounts ? 0.4 : sc.m1.k;
    const double cmount = sc.softMounts ? 0.025 : sc.m1.c;
    // 节点 j（1..N）的位移/速度在状态向量中的下标。
    const auto dof = [](int j) { return j - 1; };

    // 弯曲刚度：U_b = 1/2 h Σ_{i=1..N} EI_i κ_i²，K 条目 = EI/h³。
    std::vector<double> Kb(N * N, 0.0);
    for (int i = 1; i <= N; ++i) {
        const double e = eiAt(i) / (h * h * h);
        const int node[3] = {i - 1, i, i + 1}; // 节点号；0 或 N+1 为固定端
        const double sg[3] = {1.0, -2.0, 1.0};
        for (int a = 0; a < 3; ++a) {
            const int ra = node[a];
            if (ra < 1 || ra > N) continue; // 固定端不参与
            for (int b = 0; b < 3; ++b) {
                const int cb = node[b];
                if (cb < 1 || cb > N) continue;
                Kb[dof(ra) * N + dof(cb)] += e * sg[a] * sg[b];
            }
        }
    }
    // 托座弹簧与阻尼（参考模式无托座）。
    std::vector<double> kBaseDiag(N, 0.0), isoDiag(N, 0.0);
    std::vector<double> cdiag(N, 0.0), cisoDiag(N, 0.0);
    if (!sc.referenceMode) {
        for (int j = 1; j <= N; ++j) {
            const double x = xAt(j);
            if (inZone(x, sc.m1.xa, sc.m1.xb) || inZone(x, sc.m2.xa, sc.m2.xb)) {
                kBaseDiag[dof(j)] += kmount;
                cdiag[dof(j)] = cmount;
            }
            if (sc.useIsolator && inZone(x, sc.iso.xa, sc.iso.xb)) {
                isoDiag[dof(j)] = sc.iso.k;
                cisoDiag[dof(j)] = sc.iso.c;
            }
        }
    }
    const std::vector<double> mass(N, sc.rho * h);

    const auto applyForce = [&](double t, std::vector<double>& f) {
        std::fill(f.begin(), f.end(), 0.0);
        if (sc.referenceMode) return;
        const double env = envelope(sc, t);
        if (env == 0.0) return;
        const double p = loadCenter(sc, t);
        const double w = sc.halfWidth;
        const int j0 = std::max(1, static_cast<int>(std::floor((p - w) / h)));
        const int j1 = std::min(N, static_cast<int>(std::ceil((p + w) / h)));
        for (int j = j0; j <= j1; ++j)
            f[dof(j)] = env * bump(xAt(j) - p, w, sc.peakLoad) * h;
    };

    // Newmark 平均加速度（β=1/4, γ=1/2），分相有效刚度。
    const double beta = 0.25, gamma = 0.5;
    const auto buildEff = [&](double tPhase) {
        std::vector<double> d(N, 0.0);
        for (int i = 0; i < N; ++i) {
            const double k = Kb[i * N + i] + kBaseDiag[i]
                             + (tPhase >= sc.iso.engageAt ? isoDiag[i] : 0.0);
            const double c = cdiag[i] + (tPhase >= sc.iso.engageAt ? cisoDiag[i] : 0.0);
            d[i] = k + mass[i] / (beta * dt * dt) + c * gamma / (beta * dt);
        }
        std::vector<double> lo(N * 4, 0.0), up(N * 4, 0.0);
        for (int i = 0; i < N; ++i)
            for (int k = 1; k <= 4 && i + k < N; ++k)
                up[i * 4 + (k - 1)] = Kb[i * N + (i + k)];
        for (int i = 1; i < N; ++i)
            for (int k = 1; k <= 4 && i - k >= 0; ++k)
                lo[(i - 1) * 4 + (k - 1)] = Kb[i * N + (i - k)];
        BandSolver bs; bs.build(d, lo, up);
        return std::make_shared<BandSolver>(std::move(bs));
    };
    std::shared_ptr<BandSolver> solverBefore = buildEff(0.0);
    std::shared_ptr<BandSolver> solverAfter =
        sc.useIsolator ? buildEff(sc.iso.engageAt + dt) : solverBefore;
    const int engageStep = sc.useIsolator
        ? static_cast<int>(std::lround(sc.iso.engageAt / dt)) : -1;

    std::vector<double> u(N, 0.0), v(N, 0.0), a(N, 0.0);
    if (sc.referenceMode)
        for (int j = 1; j <= N; ++j)
            u[dof(j)] = sc.refAmplitude * std::sin(PI * xAt(j));
    std::vector<double> f(N), fMid(N), u2, v2, a2, rhs(N);
    applyForce(0.0, f);
    // 初始加速度 M a = f - (Kb + Kmount) u。
    for (int i = 0; i < N; ++i) {
        double ku = 0.0;
        for (int j = 0; j < N; ++j) ku += Kb[i * N + j] * u[j];
        a[i] = (f[i] - ku - kBaseDiag[i] * u[i]) / mass[i];
    }

    BeamResult r;
    r.N = N; r.h = h; r.dt = dt; r.steps = steps;
    for (auto& tr : r.probes) tr.assign(steps + 1, 0.0);
    if (sc.storeSnapshots) r.snapshots.assign((steps + 1) * (N + 2), 0.0);
    auto snapshot = [&](int n) {
        if (!sc.storeSnapshots) return;
        double* row = r.snapshots.data() + n * (N + 2);
        row[0] = 0.0; row[N + 1] = 0.0; // 固定端
        for (int j = 1; j <= N; ++j) row[j] = u[dof(j)];
    };
    snapshot(0);
    const std::array<double, 5>& px = r.probeX;
    auto sampleProbes = [&](int n) {
        for (int q = 0; q < 5; ++q) {
            const double x = px[q];
            const double pos = x / h;          // 节点坐标（连续）
            const int j = std::clamp(static_cast<int>(std::floor(pos)), 0, N);
            const double frac = pos - j;       // 节点 j 与 j+1 间
            // 节点 j=0 与 j=N+1 固定（速度0）；内部节点 j∈[1,N] -> v[j-1]
            const auto vnode = [&](int node) {
                if (node < 1 || node > N) return 0.0;
                return v[dof(node)];
            };
            r.probes[q][n] = vnode(j) * (1.0 - frac) + vnode(j + 1) * frac;
        }
    };
    sampleProbes(0);

    double workLoad = 0.0, dissipated = 0.0, workEngage = 0.0;
    for (int n = 0; n < steps; ++n) {
        const double tNext = (n + 1) * dt, tMid = (n + 0.5) * dt;
        const bool after = sc.useIsolator && tNext >= sc.iso.engageAt;
        const BandSolver& bs = after ? *solverAfter : *solverBefore;
        applyForce(tNext, f);
        applyForce(tMid, fMid);

        for (int i = 0; i < N; ++i) {
            const double c = cdiag[i] + (after ? cisoDiag[i] : 0.0);
            rhs[i] = f[i]
                + mass[i] * (u[i] / (beta * dt * dt) + v[i] / (beta * dt)
                             + (0.5 / beta - 1.0) * a[i])
                + c * (gamma / (beta * dt) * u[i] + (gamma / beta - 1.0) * v[i]
                       + dt * (gamma / (2.0 * beta) - 1.0) * a[i]);
        }
        bs.solve(rhs);
        u2 = rhs;
        a2.assign(N, 0.0); v2.assign(N, 0.0);
        for (int i = 0; i < N; ++i) {
            a2[i] = (u2[i] - u[i] - dt * v[i] - dt * dt * (0.5 - beta) * a[i])
                    / (beta * dt * dt);
            v2[i] = v[i] + dt * ((1.0 - gamma) * a[i] + gamma * a2[i]);
        }
        // 能量账（同一离散模型，中点求积）。
        for (int i = 0; i < N; ++i) {
            const double vm = 0.5 * (v[i] + v2[i]);
            workLoad += dt * fMid[i] * vm;
            const double c = cdiag[i] + (after ? cisoDiag[i] : 0.0);
            dissipated += dt * c * vm * vm;
        }
        if (sc.useIsolator && n + 1 == engageStep) {
            double pe = 0.0;
            for (int i = 0; i < N; ++i) pe += isoDiag[i] * u2[i] * u2[i];
            workEngage = 0.5 * pe;
            r.energy.engageEnergy = workEngage;
        }
        u = u2; v = v2; a = a2;
        sampleProbes(n + 1);
        snapshot(n + 1);
    }

    // 末态储能（与装配同一离散算子）。
    double kinetic = 0.0, potential = 0.0;
    for (int i = 0; i < N; ++i) kinetic += mass[i] * v[i] * v[i];
    kinetic *= 0.5;
    const auto unode = [&](int node) {
        if (node < 1 || node > N) return 0.0;
        return u[dof(node)];
    };
    for (int i = 1; i <= N; ++i) {
        const double kappa = (unode(i - 1) - 2.0 * unode(i) + unode(i + 1)) / (h * h);
        potential += h * eiAt(i) * kappa * kappa;
    }
    potential *= 0.5;
    for (int i = 0; i < N; ++i)
        potential += 0.5 * (kBaseDiag[i] + isoDiag[i]) * u[i] * u[i];

    r.energy.workLoad = workLoad;
    r.energy.workEngage = workEngage;
    r.energy.dissipated = dissipated;
    r.energy.finalEnergy = kinetic + potential;

    for (int n = 0; n <= steps; ++n) {
        const double t = n * dt;
        if (t >= 0.2 && t <= 1.2)
            r.maxAbsV36 = std::max(r.maxAbsV36, std::abs(r.probes[1][n]));
    }
    const auto windowPeak = [&](int q, double t0, double t1) {
        double pk = 0.0;
        for (int n = 0; n <= steps; ++n) {
            const double t = n * dt;
            if (t >= t0 && t <= t1) pk = std::max(pk, std::abs(r.probes[q][n]));
        }
        return pk;
    };
    r.peak55 = windowPeak(3, 1.02, 1.20);
    r.peak80 = windowPeak(4, 1.55, 1.83);

    const auto interpV = [&](int q, double t) {
        const auto& tr = r.probes[q];
        if (t <= 0.0) return tr.front();
        if (t >= sc.tEnd) return tr.back();
        const double pos = t / dt;
        const int n0 = static_cast<int>(std::floor(pos));
        const double wgt = pos - n0;
        return tr[n0] * (1.0 - wgt) + tr[n0 + 1] * wgt;
    };
    const auto bandAmp = [&](int q, double freq) {
        constexpr int M = 128;
        const double t0 = 0.4, span = 0.4;
        double mean = 0.0;
        std::array<double, M> val{};
        for (int j = 0; j < M; ++j) {
            val[j] = interpV(q, t0 + span * j / M);
            mean += val[j];
        }
        mean /= M;
        double ps = 0.0, pc = 0.0;
        for (int j = 0; j < M; ++j) {
            const double tj = t0 + span * j / M;
            const double d = val[j] - mean;
            ps += d * std::sin(2.0 * PI * freq * tj);
            pc += d * std::cos(2.0 * PI * freq * tj);
        }
        return (2.0 / M) * std::sqrt(ps * ps + pc * pc);
    };
    r.amp32_f25 = bandAmp(0, 2.5); r.amp32_f50 = bandAmp(0, 5.0);
    r.amp50_f25 = bandAmp(2, 2.5); r.amp50_f50 = bandAmp(2, 5.0);
    return r;
}

double uniformAnalytic(double a, double d, double t, double x) {
    const double omega = PI * PI * std::sqrt(d);
    return a * std::sin(PI * x) * std::cos(omega * t);
}

RefComparison compareUniform(const BeamResult& r, const ScenarioConfig& sc, int nx, int nt) {
    RefComparison out;
    if (r.snapshots.empty()) throw std::runtime_error("compareUniform: snapshots missing");
    const int W = r.N + 2; // 节点 0..N+1
    double num = 0.0, den = 0.0, mx = 0.0;
    int cnt = 0;
    const auto uAt = [&](int n, double x) {
        const double pos = x / r.h;
        const int j = std::clamp(static_cast<int>(std::floor(pos)), 0, r.N);
        const double frac = pos - j;
        return r.snapshots[n * W + j] * (1.0 - frac)
             + r.snapshots[n * W + j + 1] * frac;
    };
    for (int it = 0; it < nt; ++it) {
        const double t = sc.tEnd * it / (nt - 1);
        const double tp = t / r.dt;
        const int n0 = std::clamp(static_cast<int>(std::floor(tp)), 0, r.steps - 1);
        const double w = tp - n0;
        for (int ix = 0; ix < nx; ++ix) {
            const double x = static_cast<double>(ix) / (nx - 1);
            const double exact = uniformAnalytic(sc.refAmplitude, sc.refEI, t, x);
            const double approx = uAt(n0, x) * (1.0 - w) + uAt(n0 + 1, x) * w;
            const double d = approx - exact;
            num += d * d; den += exact * exact;
            mx = std::max(mx, std::abs(d));
            ++cnt;
        }
    }
    out.points = cnt;
    out.relRms = std::sqrt(num / den);
    out.maxAbs = mx;
    return out;
}

double solverSelfTest(int n) {
    // 真实弯曲矩阵结构（半带宽 2）+ Newmark 质量主导项。
    const double h = 1.0 / (n + 1), d = 0.018;
    std::vector<double> A(n * n, 0.0);
    for (int i = 1; i <= n; ++i) {
        const double e = d / (h * h * h);
        const int node[3] = {i - 1, i, i + 1};
        const double sg[3] = {1.0, -2.0, 1.0};
        for (int x = 0; x < 3; ++x) {
            const int ra = node[x] - 1;
            if (ra < 0 || ra >= n) continue;
            for (int y = 0; y < 3; ++y) {
                const int cb = node[y] - 1;
                if (cb < 0 || cb >= n) continue;
                A[ra * n + cb] += e * sg[x] * sg[y];
            }
        }
    }
    std::vector<double> diag(n), up(n * 4, 0.0), lo(n * 4, 0.0);
    for (int i = 0; i < n; ++i) {
        diag[i] = A[i * n + i];
        for (int k = 1; k <= 4 && i + k < n; ++k)
            up[i * 4 + k - 1] = A[i * n + i + k];
        for (int k = 1; k <= 4 && i - k >= 0; ++k)
            lo[(i - 1) * 4 + k - 1] = A[i * n + i - k];
    }
    const double dt = 1.0 / 1600.0, beta = 0.25, mass = h;
    const double a0 = mass / (beta * dt * dt);
    for (int i = 0; i < n; ++i) { diag[i] += a0; A[i * n + i] += a0; }
    std::vector<double> rhs(n);
    std::mt19937 rng(7);
    std::uniform_real_distribution<double> U(-1.0, 1.0);
    for (int i = 0; i < n; ++i) rhs[i] = U(rng);
    BandSolver bs; bs.build(diag, lo, up);
    std::vector<double> x = rhs; bs.solve(x);
    double maxRes = 0.0, scale = 0.0;
    for (int i = 0; i < n; ++i) {
        double rr = -rhs[i];
        for (int j = 0; j < n; ++j) rr += A[i * n + j] * x[j];
        maxRes = std::max(maxRes, std::abs(rr));
        scale = std::max(scale, std::abs(rhs[i]));
    }
    return maxRes / (scale + 1e-300);
}

} // namespace bench
