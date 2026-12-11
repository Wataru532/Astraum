// Memory budget: user-configurable process memory limit (default 4 GB, range 2..32 GB). Caches are
// trimmed before the budget is reached (or when the system itself runs short of RAM) so the game
// never starts paging.
#pragma once
#include <cstddef>

namespace mem {
constexpr size_t MB = 1024 * 1024;
constexpr int MIN_BUDGET_MB = 2048;
constexpr int MAX_BUDGET_MB = 32768;
constexpr int DEFAULT_BUDGET_MB = 4096;

void setBudgetMB(int mb);
int budgetMB();
size_t budget();          // total the user allowed [bytes]
size_t softBudget();      // start trimming caches here [bytes]
size_t hardBudget();      // aggressive trim threshold [bytes]
size_t aeroCacheBudget(); // aero-table cache cap [bytes]
size_t historyBudget();   // rewind-history buffer cap [bytes]

enum Pressure { Normal = 0, Soft = 1, Hard = 2 };
struct Status {
    size_t process = 0;      // private bytes of this process
    size_t sysAvail = 0, sysTotal = 0;
    Pressure pressure = Normal;
    int trims = 0;           // number of cache trims so far
    double lastTrim = -1e9;
};

// sample memory (cheap; call once per frame). Returns the pressure level that requires trimming
// now (Normal = nothing to do); rate limited so a trim happens at most every few seconds.
Pressure update(double now);
const Status& status();
// return freed heap pages to the OS after large frees
void compactHeap();
} // namespace mem
