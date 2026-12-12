#include "booking.hpp"
#include <algorithm>
#include <set>

namespace bench {

BookingLedger::BookingLedger(std::vector<StandardCert> certs) : certs_(std::move(certs)) {}

const StandardCert* BookingLedger::findCert(const std::string& reservation) const {
    for (const auto& c : certs_)
        if (c.reservation == reservation && c.status == "passed") return &c;
    return nullptr;
}

bool BookingLedger::occupied(const std::string& scenario, const std::string& device,
                             double t0, double t1) const {
    auto lit = ledgers_.find(scenario);
    if (lit == ledgers_.end()) return false;
    for (const auto& kv : lit->second) {
        const Slot& s = kv.second;
        if (s.device != device) continue;
        if (s.state != SlotState::Confirmed && s.state != SlotState::Standard) continue;
        if (t0 < s.tEnd && t1 > s.tStart) return true;
    }
    return false;
}

const std::map<std::string, Slot>&
BookingLedger::slots(const std::string& scenario) const {
    static const std::map<std::string, Slot> empty;
    auto it = ledgers_.find(scenario);
    return it == ledgers_.end() ? empty : it->second;
}

BookingDecision BookingLedger::ingest(const BookingEvent& e) {
    BookingDecision d; d.scenario = e.scenario; d.at = e.arrival;
    d.reservation = e.reservation; d.revision = e.revision;
    const std::string key = e.scenario + "|" + e.reservation + "|" +
                            std::to_string(e.revision) + "|" + e.event;
    auto& ledger = ledgers_[e.scenario];

    if (e.event == "pause" || e.event == "resume") {
        // 现场复核保存/恢复：不改变物理状态与许可，已接收来源不重复核销。
        d.action = e.event;
        d.detail = "replay checkpoint kept; received sources not re-consumed";
        return d;
    }
    if (seenEvent_.count(key)) { d.action = "duplicate-ignored"; return d; }
    seenEvent_[key] = e.event;

    if (e.event == "standard") {
        const StandardCert* cert = findCert(e.reservation);
        Slot s; s.scenario = e.scenario; s.reservation = e.reservation;
        s.device = e.device; s.revision = e.revision;
        s.x = e.x; s.tStart = e.tStart; s.tEnd = e.tEnd;
        auto fail = [&](const std::string& why) {
            s.state = SlotState::Rejected; s.reason = why;
            ledger[e.reservation] = s;
            d.action = "reject"; d.detail = why;
        };
        if (!cert) { fail("no passed standard certificate bound"); return d; }
        if (cert->device != e.device ||
            e.tStart < cert->validStart || e.tEnd > cert->validEnd) {
            fail("certificate device/window mismatch"); return d;
        }
        if (occupied(e.scenario, e.device, e.tStart, e.tEnd)) {
            fail("device already committed"); return d;
        }
        s.state = SlotState::Standard; s.certificate = cert->certificate;
        ledger[e.reservation] = s;
        d.action = "issue-standard-credential";
        d.detail = s.certificate + " bound to " + e.reservation +
                   " occupies whole window [" + std::to_string(e.tStart) + "," +
                   std::to_string(e.tEnd) + "]";
        return d;
    }

    auto it = ledger.find(e.reservation);

    if (e.event == "request") {
        Slot s; s.scenario = e.scenario; s.reservation = e.reservation;
        s.device = e.device; s.revision = e.revision;
        s.x = e.x; s.tStart = e.tStart; s.tEnd = e.tEnd;
        ledger[e.reservation] = s; // 仅登记，正式凭据留给 start/确认
        d.action = "request-registered";
        return d;
    }
    if (e.event == "revise") {
        if (it == ledger.end()) { d.action = "reject"; d.detail = "revision without prior request"; return d; }
        if (it->second.started) {
            d.action = "keep-original";
            d.detail = "sampling started; original evidence retained, recompute risk flagged";
            return d;
        }
        it->second.revision = e.revision;
        it->second.x = e.x; it->second.tStart = e.tStart; it->second.tEnd = e.tEnd;
        it->second.state = SlotState::Pending; it->second.reason.clear();
        d.action = "revision-accepted";
        return d;
    }
    if (e.event == "proposal") {
        if (it != ledger.end()) it->second.state = SlotState::Proposed;
        d.action = "proposal-held";
        d.detail = "no formal credential while held";
        return d;
    }
    if (e.event == "confirm_deadline") {
        deadline_[e.scenario] = e.arrival;
        d.action = "deadline-noted";
        d.detail = "hold convertible only before business inbox time " +
                   std::to_string(e.arrival);
        return d;
    }
    if (e.event == "start") {
        if (it == ledger.end()) { d.action = "reject"; d.detail = "start without request"; return d; }
        Slot& s = it->second;
        if (s.revision != e.revision) { d.action = "reject"; d.detail = "start revision mismatch"; return d; }
        auto dl = deadline_.find(e.scenario);
        if (s.state == SlotState::Proposed && dl != deadline_.end() &&
            e.arrival > dl->second) {
            s.state = SlotState::Rejected; s.reason = "confirm deadline passed";
            d.action = "reject"; d.detail = s.reason; return d;
        }
        if (occupied(e.scenario, e.device, e.tStart, e.tEnd)) {
            s.state = SlotState::Rejected; s.reason = "device occupied in window";
            d.action = "reject"; d.detail = s.reason; return d;
        }
        s.state = SlotState::Confirmed; s.started = true;
        s.tStart = e.tStart; s.tEnd = e.tEnd; s.x = e.x;
        d.action = "issue-credential";
        d.detail = "recorder locked at x=" + std::to_string(e.x) +
                   " until sampling window ends";
        return d;
    }
    if (e.event == "availability") {
        const bool busy = occupied(e.scenario, e.device, e.tStart, e.tEnd);
        d.action = busy ? "availability-busy" : "availability-free";
        d.detail = busy ? "window overlaps a committed slot"
                        : "window can be booked once evidence is confirmed";
        return d;
    }
    d.action = "ignored"; d.detail = "unknown event";
    return d;
}

std::vector<BookingDecision>
BookingLedger::rejudgeAfterCorrection(const std::string& scenario, double arrival) {
    std::vector<BookingDecision> out;
    auto lit = ledgers_.find(scenario);
    if (lit == ledgers_.end()) return out;
    for (auto& kv : lit->second) {
        Slot& s = kv.second;
        BookingDecision dd; dd.scenario = scenario; dd.at = arrival;
        dd.reservation = s.reservation; dd.revision = s.revision;
        if (s.started) {
            dd.action = "recompute-risk";
            dd.detail = "sampling window open; original calibration/evidence retained, risk flagged";
        } else if (s.state == SlotState::Rejected) {
            dd.action = "reopened";
            dd.detail = "affected physical window re-judged: " + s.reason;
            s.state = SlotState::Pending; s.reason.clear();
        } else continue;
        out.push_back(dd);
    }
    return out;
}

} // namespace bench
