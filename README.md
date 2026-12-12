# 缩尺导轨激振时的台架隔振验收

离线合成台架：1D 变系数 Euler–Bernoulli 梁瞬态弯曲波、分区粘弹性托座、
独立时钟记录器证据、预约/凭据状态机。仅使用合成载荷与材料，不承担实际运输。

## 构建与运行（Clang C++17，试验环境 Clang 14.0.6）

```sh
sh run.sh bench                 # 完整两场景验收，默认 2000 空间 DOF、dt=1/1600
sh run.sh bench normal 1000     # 指定空间 DOF（dt 为第 4 参）
sh run.sh reference normal      # 均匀简支梁解析参考核对（201 点来件）
sh run.sh reference boundary
sh run.sh inputs normal         # 台架输入区间核对
sh run.sh inputs boundary
sh run.sh selftest              # 带状 Cholesky 求解器自检
sh run.sh verify                # 全部硬性验收指标自动断言
sh run.sh asan                  # ASan 复跑夹具与完整台架
```

## 模块

- `src/engine.{hpp,cpp}` 变分有限差分梁：N 个内部 DOF（节点 1..N，两端 0 与 N+1
  简支固定），离散弯曲能 `½h·ΣEI·κ²`，Newmark 平均加速度，分相有效刚度
  （隔振托座 t=0.82 接合前后），带状 Cholesky。同一运动载荷过程贯穿两场，不重置初值。
- `src/evidence.{hpp,cpp}` 独立时钟可行集（α·tick+β，四角并集界）、来件分批门控、
  缺片线性包络/全速度限回退、削顶单侧界限、共同钟差下的频段可证上下界。
- `src/booking.{hpp,cpp}` 预约状态机（场景分账）：凭据签发、独占占用、短留/确认截止、
  标准件认证、pause/resume 重放确定性、补正到达后对未执行登记的重判。
- `src/bench.{hpp,cpp}` 四组托座候选（软/硬 × 是否加隔振座）与两场响应、登记窗判定。
- `src/main.cpp` 子命令入口与中文验收报告；`src/verify.cpp` 硬性指标断言。
- `fixture/` 原始解析/输入夹具，保持可独立编译运行。

## 验收口径

- 均匀参考单模态相对 RMS ≤ 0.012，三档空间×时间分辨率可复核。
- 2000 空间 DOF、两幅运动曲线、四组托座，2.1 时间单位记录；
  归一化离散能量闭合残差 < 0.6%（实测约 0.04%）。
- 第二处登记两窗峰为实际叠加速度，不按场次拆成独立曲线。
- 缺片位置只输出可证频段上下界；被截断的高频记录不作零响应。
- 实测两核环境：N=2000 完整两案约 1.1 s、峰值 RSS 约 36 MiB（限值 50 s / 256 MiB）。
