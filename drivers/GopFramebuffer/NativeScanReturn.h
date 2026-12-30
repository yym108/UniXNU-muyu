// SPDX-License-Identifier: BSD-2-Clause-Patent
// Ported from ios-on-switch-lmao SwitchScanReturn.h: tracks Core Animation pages as direct scanout gives them back,
// verifying that the display never scans (or holds pending/staged) a page Core Animation has reclaimed.
// IOMFBDisplay::can_update_ gives page A back once the swap after the one that showed A completes, so a retiring swap
// showing page B gives back the page the previous retiring swap showed (A); A belongs to Core Animation until a later
// swap takes it again. A swap that leaves direct scanout alone (kUnchanged) gives nothing back, and one whose page is
// unknown (kUnknown) forgets the last page so the check may miss a hand-back but never invents one.
#pragma once
#include <stdint.h>

namespace native_display {

// A displaced swap can keep its scanout record until it regains the head.
static constexpr unsigned kValidationCapacity = 32;

class ScanReturn {
public:
    static constexpr unsigned kTaken = kValidationCapacity, kBack = 8;
    static inline const char unchanged = 0;
    static constexpr const void *kUnchanged = &unchanged;
    static constexpr const void *kUnknown = nullptr;

    void reset()
    {
        for (TakenPage &slot : takenPages)
            slot = {};
        for (const void *&p : backPages)
            p = nullptr;
        for (auto &item : planes) item = {};
        last = nullptr;
        nextBack = 0;
    }

    // Swap seq was taken showing `page` on direct scanout (kUnchanged: leaves direct scanout alone).
    void taken(uint64_t seq, const void *page)
    {
        // A displaced swap can outlive many younger swaps. Reuse a free
        // entry so its page remains available to peekRetired().
        for (TakenPage &slot : takenPages) {
            if (slot.seq) continue;
            slot = {seq, page};
            break;
        }
        if (page != kUnchanged)
            forget(page);
    }

    // Compute old minus new in hardware submission order. Family retirement
    // may be reordered by a priority prepend. A subsequent take supersedes
    // any outstanding return of the same backing (including layer moves).
    void takePlanes(uint64_t seq, const void *const (&old)[4], const void *const (&fresh)[4]) {
        if (!seq) return;
        PlaneReturn *free = nullptr;
        for (auto &item : planes) {
            if (!item.seq) { free = &item; continue; }
            for (auto &p : item.pages) for (auto q : fresh) if (p == q) p = nullptr;
        }
        if (!free) return;
        free->seq = seq;
        unsigned n = 0;
        for (auto p : old) {
            bool keep = !p;
            for (auto q : fresh) keep |= p == q;
            for (auto q : free->pages) keep |= p == q;
            if (!keep) free->pages[n++] = p;
        }
    }
    template<class Return> void retirePlanes(uint64_t seq, Return giveBack) {
        for (auto &item : planes) if (seq && item.seq == seq) {
            for (auto p : item.pages) if (p) giveBack(p);
            item = {};
        }
    }

    void cancel(uint64_t seq)
    {
        for (auto &item : planes) if (item.seq == seq) item = {};
        for (TakenPage &slot : takenPages)
            if (slot.seq == seq) slot = {};
    }

    // Swap seq retired: returns the page it hands back to Core Animation, or nullptr.
    const void *retired(uint64_t seq)
    {
        const void *page = kUnknown;
        for (TakenPage &slot : takenPages) {
            if (slot.seq == seq && seq) {
                page = slot.page;
                slot = {};
            }
        }
        if (page == kUnchanged)
            return nullptr;
        const void *back = last && page && last != page ? last : nullptr;
        last = page;
        if (back)
            backPages[nextBack++ % kBack] = back;
        return back;
    }

    // Non-mutating check of which page retiring `seq` would hand back to Core Animation, or nullptr.
    const void *peekRetired(uint64_t seq) const
    {
        const void *page = kUnknown;
        for (const TakenPage &slot : takenPages) {
            if (slot.seq == seq && seq)
                page = slot.page;
        }
        if (page == kUnchanged)
            return nullptr;
        return last && page && last != page ? last : nullptr;
    }

    // The page the last retiring swap showed (kUnknown when not known).
    const void *lastShown() const
    {
        return last;
    }

    bool back(const void *page) const
    {
        if (!page || page == kUnchanged)
            return false;
        for (const void *p : backPages)
            if (p == page)
                return true;
        return false;
    }

private:
    struct PlaneReturn { uint64_t seq; const void *pages[4]; } planes[kTaken]{};
    struct TakenPage {
        uint64_t seq = 0;
        const void *page = nullptr;
    };

    void forget(const void *page)
    {
        for (const void *&p : backPages)
            if (p == page)
                p = nullptr;
    }

    TakenPage takenPages[kTaken] = {};
    const void *backPages[kBack] = {};
    const void *last = nullptr;
    unsigned nextBack = 0;
};

}  // namespace native_display
