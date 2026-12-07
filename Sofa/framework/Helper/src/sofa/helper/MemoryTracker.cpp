/******************************************************************************
*                 SOFA, Simulation Open-Framework Architecture                *
*                    (c) 2006 INRIA, USTL, UJF, CNRS, MGH                     *
*                                                                             *
* This program is free software; you can redistribute it and/or modify it     *
* under the terms of the GNU Lesser General Public License as published by    *
* the Free Software Foundation; either version 2.1 of the License, or (at     *
* your option) any later version.                                             *
*                                                                             *
* This program is distributed in the hope that it will be useful, but WITHOUT *
* ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or       *
* FITNESS FOR A PARTICULAR PURPOSE. See the GNU Lesser General Public License *
* for more details.                                                           *
*                                                                             *
* You should have received a copy of the GNU Lesser General Public License    *
* along with this program. If not, see <http://www.gnu.org/licenses/>.        *
*******************************************************************************
* Authors: The SOFA Team and external contributors (see Authors.txt)          *
*                                                                             *
* Contact information: contact@sofa-framework.org                             *
******************************************************************************/
#include <sofa/helper/MemoryTracker.h>

#include <algorithm>
#include <atomic>
#include <cstdlib>
#include <cstring>
#include <map>
#include <mutex>
#include <new>
#include <ostream>
#include <sstream>
#include <unordered_map>
#include <vector>

#if defined(_WIN32)
#  ifndef NOMINMAX
#    define NOMINMAX
#  endif
#  include <windows.h>
#  include <dbghelp.h>
#  pragma comment(lib, "Dbghelp.lib")
#else
#  include <dlfcn.h>
#  if __has_include(<execinfo.h>)
#    include <execinfo.h>
#    define SOFA_MEMORYTRACKER_HAS_EXECINFO
#  endif
#  if defined(__GNUC__)
#    include <cxxabi.h>
#  endif
#endif

namespace sofa::helper
{

namespace
{

constexpr unsigned int kMaxCallStackDepth = 32;

/// Allocator that bypasses operator new, so that the bookkeeping of the
/// tracker never re-enters the hooks.
template<class T>
struct MallocAllocator
{
    using value_type = T;
    MallocAllocator() noexcept = default;
    template<class U> MallocAllocator(const MallocAllocator<U>&) noexcept {}

    T* allocate(std::size_t n)
    {
        if (void* p = std::malloc(n * sizeof(T)))
            return static_cast<T*>(p);
        throw std::bad_alloc();
    }
    void deallocate(T* p, std::size_t) noexcept { std::free(p); }

    template<class U> bool operator==(const MallocAllocator<U>&) const noexcept { return true; }
    template<class U> bool operator!=(const MallocAllocator<U>&) const noexcept { return false; }
};

struct Record
{
    std::size_t size;
    std::uint64_t sequence;
    unsigned int depth;
    void* frames[kMaxCallStackDepth];
};

using RecordMap = std::unordered_map<void*, Record, std::hash<void*>, std::equal_to<void*>,
                                     MallocAllocator<std::pair<void* const, Record>>>;

constexpr std::size_t kCacheLine = 64;
constexpr unsigned int kShardCount = 64;
/// The peak is updated each time a shard has accumulated this many bytes.
constexpr std::int64_t kPeakGranularity = 64 * 1024;

#if defined(_MSC_VER)
#  pragma warning(push)
#  pragma warning(disable: 4324) // padding is the purpose of the alignment
#endif

/// Counters are split in shards, one per thread slot and per cache line, so that
/// threads allocating concurrently do not fight over the same atomic.
struct alignas(kCacheLine) Shard
{
    std::atomic<std::int64_t> liveBytes { 0 };
    std::atomic<std::int64_t> liveAllocations { 0 };
    std::atomic<std::uint64_t> totalAllocations { 0 };
    std::atomic<std::uint64_t> totalDeallocations { 0 };
    std::atomic<std::uint64_t> totalAllocatedBytes { 0 };
    std::atomic<std::int64_t> pendingBytes { 0 }; ///< not yet added to State::approxLiveBytes
};

struct State
{
    Shard shards[kShardCount];

    /// Read-mostly flags, on their own cache line
    alignas(kCacheLine) std::atomic<bool> active { false };
    std::atomic<bool> leakTracking { false };
    std::atomic<unsigned int> callStackDepth { 16 };
    std::atomic<unsigned int> nextShard { 0 };

    /// Live bytes updated by batches of kPeakGranularity, to follow the peak
    alignas(kCacheLine) std::atomic<std::int64_t> approxLiveBytes { 0 };
    std::atomic<std::int64_t> peakLiveBytes { 0 };

    /// Numbering of the allocations recorded for leak tracking
    alignas(kCacheLine) std::atomic<std::uint64_t> sequence { 0 };

    /// Rule: nothing done while holding this mutex may call operator new,
    /// otherwise the hook would try to take it again.
    std::mutex mutex;
    RecordMap records;
};

#if defined(_MSC_VER)
#  pragma warning(pop)
#endif

/// The state is never destroyed: deallocations keep coming after the static
/// destructors have run.
State& state()
{
    alignas(State) static unsigned char storage[sizeof(State)];
    static State* s = new (storage) State();
    return *s;
}

/// Set while the hooks do their own work, to ignore nested allocations.
thread_local bool t_inHook = false;
/// Depth of IgnoreLeaksScope on this thread.
thread_local int t_ignoreLeaks = 0;
/// Shard of this thread, assigned at its first allocation.
thread_local int t_shard = -1;

Shard& shard(State& s) noexcept
{
    if (t_shard < 0)
        t_shard = static_cast<int>(s.nextShard.fetch_add(1, std::memory_order_relaxed) % kShardCount);
    return s.shards[t_shard];
}

/// Sum of the exact live bytes of all the shards.
std::int64_t exactLiveBytes(const State& s) noexcept
{
    std::int64_t live = 0;
    for (const Shard& sh : s.shards)
        live += sh.liveBytes.load(std::memory_order_relaxed);
    return live;
}

struct HookGuard
{
    HookGuard() noexcept { t_inHook = true; }
    ~HookGuard() { t_inHook = false; }
};

#if defined(_MSC_VER)
__declspec(noinline)
#elif defined(__GNUC__)
__attribute__((noinline))
#endif
unsigned int captureCallStack(void** frames, unsigned int depth) noexcept
{
    depth = std::min(depth, kMaxCallStackDepth);
    if (depth == 0)
        return 0;
#if defined(_WIN32)
    return RtlCaptureStackBackTrace(1, depth, frames, nullptr);
#elif defined(SOFA_MEMORYTRACKER_HAS_EXECINFO)
    void* buffer[kMaxCallStackDepth + 1];
    const int n = backtrace(buffer, static_cast<int>(depth + 1));
    if (n <= 1)
        return 0;
    std::memcpy(frames, buffer + 1, static_cast<std::size_t>(n - 1) * sizeof(void*));
    return static_cast<unsigned int>(n - 1);
#else
    (void)frames;
    return 0;
#endif
}

void updatePeak(State& s, std::int64_t live) noexcept
{
    std::int64_t peak = s.peakLiveBytes.load(std::memory_order_relaxed);
    while (live > peak
           && !s.peakLiveBytes.compare_exchange_weak(peak, live, std::memory_order_relaxed))
    {
    }
}

/// Forward the bytes accumulated by a shard to approxLiveBytes by batches,
/// so that the shared counter is touched rarely.
void addPending(State& s, Shard& sh, std::int64_t bytes) noexcept
{
    const std::int64_t pending = sh.pendingBytes.fetch_add(bytes, std::memory_order_relaxed) + bytes;
    if (pending >= kPeakGranularity || pending <= -kPeakGranularity)
    {
        const std::int64_t flushed = sh.pendingBytes.exchange(0, std::memory_order_relaxed);
        updatePeak(s, s.approxLiveBytes.fetch_add(flushed, std::memory_order_relaxed) + flushed);
    }
}

std::string symbolize(void* address)
{
    std::ostringstream out;
#if defined(_WIN32)
    static std::mutex dbghelpMutex; // DbgHelp is single-threaded
    std::lock_guard lock(dbghelpMutex);

    const HANDLE process = GetCurrentProcess();
    static const bool initialized = [process]
    {
        SymSetOptions(SymGetOptions() | SYMOPT_UNDNAME | SYMOPT_LOAD_LINES | SYMOPT_DEFERRED_LOADS);
        // FALSE when someone else (e.g. BackTrace) already initialized it: fine.
        SymInitialize(process, nullptr, TRUE);
        return true;
    }();
    (void)initialized;

    const auto addr = reinterpret_cast<DWORD64>(address);
    alignas(SYMBOL_INFO) char buffer[sizeof(SYMBOL_INFO) + MAX_SYM_NAME];
    auto* symbol = reinterpret_cast<SYMBOL_INFO*>(buffer);
    symbol->SizeOfStruct = sizeof(SYMBOL_INFO);
    symbol->MaxNameLen = MAX_SYM_NAME;
    DWORD64 displacement = 0;
    if (SymFromAddr(process, addr, &displacement, symbol))
        out << symbol->Name;
    else
        out << address;

    IMAGEHLP_LINE64 line {};
    line.SizeOfStruct = sizeof(line);
    DWORD lineDisplacement = 0;
    if (SymGetLineFromAddr64(process, addr, &lineDisplacement, &line))
        out << "  " << line.FileName << ':' << line.LineNumber;
#else
    Dl_info info {};
    if (dladdr(address, &info) && info.dli_sname)
    {
        const char* name = info.dli_sname;
#if defined(__GNUC__)
        int status = 0;
        char* demangled = abi::__cxa_demangle(name, nullptr, nullptr, &status);
        out << (status == 0 && demangled ? demangled : name);
        std::free(demangled);
#else
        out << name;
#endif
        out << "+0x" << std::hex
            << (static_cast<const char*>(address) - static_cast<const char*>(info.dli_saddr));
    }
    else if (info.dli_fname)
    {
        // Not exported: use addr2line with this offset
        out << info.dli_fname << "+0x" << std::hex
            << (static_cast<const char*>(address) - static_cast<const char*>(info.dli_fbase));
    }
    else
    {
        out << address;
    }
#endif
    return out.str();
}

/// Frames of the tracker and of operator new are noise in a report.
bool isAllocatorFrame(const std::string& frame)
{
    return frame.find("operator new") != std::string::npos
        || frame.find("sofa::helper::MemoryTracker::") != std::string::npos
        || frame.find("captureCallStack") != std::string::npos;
}

} // namespace

sofa::type::vector<std::string> MemoryTrackerAllocation::symbolizeCallStack() const
{
    sofa::type::vector<std::string> frames;
    frames.reserve(callStack.size());
    for (void* frameAddress : callStack)
    {
        std::string frame = symbolize(frameAddress);
        if (frames.empty() && isAllocatorFrame(frame))
            continue;
        frames.push_back(std::move(frame));
    }
    return frames;
}

void MemoryTracker::onAllocation(void* ptr, std::size_t size, std::size_t usableSize) noexcept
{
    if (!ptr || t_inHook)
        return;

    State& s = state();
    if (!s.active.load(std::memory_order_relaxed))
        s.active.store(true, std::memory_order_relaxed);

    const auto bytes = static_cast<std::int64_t>(usableSize);
    Shard& sh = shard(s);
    sh.totalAllocations.fetch_add(1, std::memory_order_relaxed);
    sh.totalAllocatedBytes.fetch_add(usableSize, std::memory_order_relaxed);
    sh.liveAllocations.fetch_add(1, std::memory_order_relaxed);
    sh.liveBytes.fetch_add(bytes, std::memory_order_relaxed);
    addPending(s, sh, bytes);

    if (s.leakTracking.load(std::memory_order_relaxed) && t_ignoreLeaks == 0)
    {
        HookGuard guard;
        Record record;
        record.size = size;
        record.sequence = s.sequence.fetch_add(1, std::memory_order_relaxed);
        record.depth = captureCallStack(record.frames, s.callStackDepth.load(std::memory_order_relaxed));

        try
        {
            std::lock_guard lock(s.mutex);
            if (s.leakTracking.load(std::memory_order_relaxed))
                s.records.insert_or_assign(ptr, record);
        }
        catch (...)
        {
            // out of memory in the bookkeeping: lose this record, not the allocation
        }
    }
}

void MemoryTracker::onDeallocation(void* ptr, std::size_t usableSize) noexcept
{
    if (!ptr || t_inHook)
        return;

    State& s = state();
    const auto bytes = static_cast<std::int64_t>(usableSize);
    Shard& sh = shard(s);
    sh.totalDeallocations.fetch_add(1, std::memory_order_relaxed);
    sh.liveAllocations.fetch_sub(1, std::memory_order_relaxed);
    sh.liveBytes.fetch_sub(bytes, std::memory_order_relaxed);
    addPending(s, sh, -bytes);

    if (s.leakTracking.load(std::memory_order_relaxed))
    {
        HookGuard guard;
        std::lock_guard lock(s.mutex);
        s.records.erase(ptr);
    }
}

bool MemoryTracker::isActive() noexcept
{
    return state().active.load(std::memory_order_relaxed);
}

MemoryTrackerStats MemoryTracker::getStats() noexcept
{
    const State& s = state();
    MemoryTrackerStats stats;
    for (const Shard& sh : s.shards)
    {
        stats.liveBytes += sh.liveBytes.load(std::memory_order_relaxed);
        stats.liveAllocations += sh.liveAllocations.load(std::memory_order_relaxed);
        stats.totalAllocations += sh.totalAllocations.load(std::memory_order_relaxed);
        stats.totalDeallocations += sh.totalDeallocations.load(std::memory_order_relaxed);
        stats.totalAllocatedBytes += sh.totalAllocatedBytes.load(std::memory_order_relaxed);
    }
    stats.peakLiveBytes = std::max(s.peakLiveBytes.load(std::memory_order_relaxed), stats.liveBytes);
    return stats;
}

void MemoryTracker::resetPeak() noexcept
{
    State& s = state();
    // Also resynchronize the batched counter with the exact one
    std::int64_t pending = 0;
    for (Shard& sh : s.shards)
        pending += sh.pendingBytes.load(std::memory_order_relaxed);
    const std::int64_t live = exactLiveBytes(s);
    s.approxLiveBytes.store(live - pending, std::memory_order_relaxed);
    s.peakLiveBytes.store(live, std::memory_order_relaxed);
}

void MemoryTracker::setLeakTrackingEnabled(bool enabled, unsigned int callStackDepth) noexcept
{
    State& s = state();
    s.callStackDepth.store(std::min(callStackDepth, kMaxCallStackDepth), std::memory_order_relaxed);

    std::lock_guard lock(s.mutex);
    s.leakTracking.store(enabled, std::memory_order_relaxed);
    if (!enabled)
    {
        // Deallocations are not followed anymore: the records would go stale.
        RecordMap().swap(s.records);
    }
}

bool MemoryTracker::isLeakTrackingEnabled() noexcept
{
    return state().leakTracking.load(std::memory_order_relaxed);
}

std::uint64_t MemoryTracker::checkpoint() noexcept
{
    return state().sequence.load(std::memory_order_relaxed);
}

sofa::type::vector<MemoryTrackerAllocation> MemoryTracker::getLiveAllocations(std::uint64_t since)
{
    using Entry = std::pair<void*, Record>;
    std::vector<Entry, MallocAllocator<Entry>> copy; // no operator new under the lock
    {
        State& s = state();
        std::lock_guard lock(s.mutex);
        copy.reserve(s.records.size());
        for (const auto& [ptr, record] : s.records)
        {
            if (record.sequence >= since)
                copy.emplace_back(ptr, record);
        }
    }

    std::sort(copy.begin(), copy.end(),
              [](const Entry& a, const Entry& b) { return a.second.sequence < b.second.sequence; });

    sofa::type::vector<MemoryTrackerAllocation> result;
    result.reserve(copy.size());
    for (const auto& [ptr, record] : copy)
    {
        MemoryTrackerAllocation allocation;
        allocation.address = ptr;
        allocation.size = record.size;
        allocation.sequence = record.sequence;
        allocation.callStack.assign(record.frames, record.frames + record.depth);
        result.push_back(std::move(allocation));
    }
    return result;
}

std::size_t MemoryTracker::reportLeaks(std::ostream& out, std::uint64_t since, std::size_t maxGroups)
{
    const auto allocations = getLiveAllocations(since);

    struct Group
    {
        std::size_t count { 0 };
        std::size_t bytes { 0 };
        const MemoryTrackerAllocation* first { nullptr };
    };
    std::map<sofa::type::vector<void*>, Group> groups;
    std::size_t totalBytes = 0;
    for (const auto& allocation : allocations)
    {
        Group& group = groups[allocation.callStack];
        ++group.count;
        group.bytes += allocation.size;
        if (!group.first)
            group.first = &allocation;
        totalBytes += allocation.size;
    }

    std::vector<const Group*> sorted;
    sorted.reserve(groups.size());
    for (const auto& [stack, group] : groups)
        sorted.push_back(&group);
    std::sort(sorted.begin(), sorted.end(),
              [](const Group* a, const Group* b) { return a->bytes > b->bytes; });

    out << "[MemoryTracker] " << allocations.size() << " block(s) still allocated ("
        << totalBytes << " bytes) since checkpoint " << since
        << ", from " << groups.size() << " call stack(s)\n";

    for (std::size_t i = 0; i < sorted.size() && i < maxGroups; ++i)
    {
        const Group& group = *sorted[i];
        out << "  " << group.bytes << " bytes in " << group.count
            << " block(s), first one is record #" << group.first->sequence << '\n';
        const auto frames = group.first->symbolizeCallStack();
        if (frames.empty())
            out << "      (no call stack: enable it with setLeakTrackingEnabled(true, depth))\n";
        for (const auto& frame : frames)
            out << "      " << frame << '\n';
    }
    if (sorted.size() > maxGroups)
        out << "  ... " << sorted.size() - maxGroups << " more call stack(s)\n";

    return allocations.size();
}

MemoryTracker::IgnoreLeaksScope::IgnoreLeaksScope() noexcept
{
    ++t_ignoreLeaks;
}

MemoryTracker::IgnoreLeaksScope::~IgnoreLeaksScope()
{
    --t_ignoreLeaks;
}

ScopedLeakCheck::ScopedLeakCheck(unsigned int callStackDepth)
    : m_start(MemoryTracker::checkpoint())
    , m_wasEnabled(MemoryTracker::isLeakTrackingEnabled())
{
    MemoryTracker::setLeakTrackingEnabled(true, callStackDepth);
    m_start = MemoryTracker::checkpoint();
}

ScopedLeakCheck::~ScopedLeakCheck()
{
    if (!m_wasEnabled)
        MemoryTracker::setLeakTrackingEnabled(false);
}

sofa::type::vector<MemoryTrackerAllocation> ScopedLeakCheck::leaks() const
{
    return MemoryTracker::getLiveAllocations(m_start);
}

std::size_t ScopedLeakCheck::report(std::ostream& out, std::size_t maxGroups) const
{
    return MemoryTracker::reportLeaks(out, m_start, maxGroups);
}

} // namespace sofa::helper
