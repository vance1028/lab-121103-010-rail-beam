// booking.hpp — 主持端预约状态机：凭据签发、独占占用、短留、标准件认证、
// 重放确定性（pause/resume、补正重判、重复回执不产生第二个预约）。
// 不同场景（normal/boundary）分账：设备占用只在同一场景内核对。
#pragma once
#include "evidence.hpp"
#include <map>
#include <string>
#include <vector>

namespace bench {

enum class SlotState { Pending, Proposed, Confirmed, Rejected, Standard };

struct Slot {
    std::string scenario, reservation, device;
    int revision = 0;
    double x = 0.0, tStart = 0.0, tEnd = 0.0;
    SlotState state = SlotState::Pending;
    std::string reason;          // 未签认时的实际失败原因
    std::string certificate;     // 标准件认证绑定
    bool started = false;        // 已开始取样（start 生效）
};

struct BookingDecision {
    std::string scenario;
    double at = 0.0;
    std::string action;          // 给主持端的可执行动作
    std::string reservation;
    int revision = 0;
    std::string detail;
};

class BookingLedger {
public:
    explicit BookingLedger(std::vector<StandardCert> certs);

    // 按 arrival 顺序逐条处理；同一事件流重放必须得到同一结果。
    BookingDecision ingest(const BookingEvent& e);

    // 补正到达后，重新判断指定场景内尚未执行（未开始取样）的登记。
    std::vector<BookingDecision> rejudgeAfterCorrection(const std::string& scenario,
                                                        double arrival);

    // 某场景下全部预约（键 reservation）。
    const std::map<std::string, Slot>& slots(const std::string& scenario) const;
    // 某场景设备在 [t0,t1] 的正式占用（含标准件）。
    bool occupied(const std::string& scenario, const std::string& device,
                  double t0, double t1) const;

private:
    std::vector<StandardCert> certs_;
    // scenario -> (reservation -> Slot)
    std::map<std::string, std::map<std::string, Slot>> ledgers_;
    std::map<std::string, std::string> seenEvent_; // 去重回执键（含场景前缀）
    std::map<std::string, double> deadline_;       // 各场景当前短留确认截止

    const StandardCert* findCert(const std::string& reservation) const;
};

} // namespace bench
