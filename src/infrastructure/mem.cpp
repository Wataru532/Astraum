#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#define PSAPI_VERSION 2
#include <windows.h>
#include <psapi.h>
#include <malloc.h>
#include <algorithm>
#include "mem.hpp"

namespace mem {
namespace {
Status g_st;
double g_lastSample = -1e9;
int g_budgetMB = DEFAULT_BUDGET_MB;

Pressure computePressure(const Status& st) {
    Pressure p = Normal;
    if (st.process > softBudget() || (st.sysAvail && st.sysAvail < 1536 * MB)) p = Soft;
    if (st.process > hardBudget() || (st.sysAvail && st.sysAvail < 640 * MB)) p = Hard;
    return p;
}
} // namespace

void setBudgetMB(int mb) {
    g_budgetMB = std::clamp(mb, MIN_BUDGET_MB, MAX_BUDGET_MB);
    g_st.pressure = computePressure(g_st);
}
int budgetMB() { return g_budgetMB; }
size_t budget() { return (size_t)g_budgetMB * MB; }
size_t softBudget() { return budget() * 3 / 4; }
size_t hardBudget() {
    size_t b = budget();
    size_t margin = std::min<size_t>(256 * MB, b / 8);
    return b > margin ? b - margin : b;
}
size_t aeroCacheBudget() { return std::clamp<size_t>(budget() * 3 / 16, 256 * MB, 4096 * MB); }
size_t historyBudget() { return std::clamp<size_t>(budget() / 16, 64 * MB, 1024 * MB); }

Pressure update(double now) {
    if (now - g_lastSample < 0.5) return Normal;
    g_lastSample = now;
    PROCESS_MEMORY_COUNTERS_EX pmc{};
    if (GetProcessMemoryInfo(GetCurrentProcess(), (PROCESS_MEMORY_COUNTERS*)&pmc, sizeof pmc)) g_st.process = pmc.PrivateUsage;
    MEMORYSTATUSEX ms{};
    ms.dwLength = sizeof ms;
    if (GlobalMemoryStatusEx(&ms)) {
        g_st.sysAvail = (size_t)ms.ullAvailPhys;
        g_st.sysTotal = (size_t)ms.ullTotalPhys;
    }
    // the system running out of RAM causes paging just like exceeding our own budget
    Pressure p = computePressure(g_st);
    g_st.pressure = p;
    if (p == Normal) return Normal;
    if (now - g_st.lastTrim < (p == Hard ? 2.0 : 8.0)) return Normal;
    g_st.lastTrim = now;
    g_st.trims++;
    return p;
}

const Status& status() { return g_st; }

void compactHeap() {
    _heapmin();
    HeapCompact(GetProcessHeap(), 0);
}
} // namespace mem
