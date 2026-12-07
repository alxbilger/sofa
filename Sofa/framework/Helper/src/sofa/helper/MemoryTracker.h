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
#pragma once

#include <sofa/helper/config.h>
#include <sofa/type/vector.h>

#include <cstddef>
#include <cstdint>
#include <iosfwd>
#include <string>

namespace sofa::helper
{

/// Snapshot of the counters maintained by MemoryTracker.
struct MemoryTrackerStats
{
    std::int64_t liveBytes { 0 };           ///< bytes allocated and not yet freed
    std::int64_t liveAllocations { 0 };     ///< number of blocks allocated and not yet freed
    std::int64_t peakLiveBytes { 0 };       ///< largest liveBytes since start or last resetPeak(),
                                            ///< within 64 KiB per thread slot
    std::uint64_t totalAllocations { 0 };   ///< number of allocations since start
    std::uint64_t totalDeallocations { 0 }; ///< number of deallocations since start
    std::uint64_t totalAllocatedBytes { 0 };///< cumulated allocated bytes since start
};

/// A block allocated while leak tracking was enabled, and not freed yet.
struct SOFA_HELPER_API MemoryTrackerAllocation
{
    const void* address { nullptr };
    std::size_t size { 0 };          ///< size requested by the caller
    std::uint64_t sequence { 0 };    ///< recording number, comparable to a checkpoint
    sofa::type::vector<void*> callStack; ///< raw return addresses, innermost first

    /// Symbolized call stack, one frame per entry (slow: resolves debug symbols).
    sofa::type::vector<std::string> symbolizeCallStack() const;
};

/**
 * Counts the memory allocated through operator new / delete and, on demand,
 * remembers every live block with its call stack to find memory leaks.
 *
 * The tracker is fed by the replacement operators defined in
 * <sofa/helper/MemoryTrackerHooks.h>. Include that header in exactly one source
 * file of the executable (or of each module to track on Windows, see the header).
 * Without the hooks, the counters stay at zero: use isActive() to know.
 * For figures that need no hooks at all, see sofa::helper::system::MemoryInfo.
 *
 * Usage:
 * @code
 * // real-time usage
 * const auto stats = MemoryTracker::getStats();
 * msg_info("Memory") << stats.liveBytes << " bytes in " << stats.liveAllocations << " blocks";
 *
 * // leaks of a piece of code
 * MemoryTracker::setLeakTrackingEnabled(true);
 * const auto start = MemoryTracker::checkpoint();
 * doSomething();
 * MemoryTracker::reportLeaks(std::cout, start);
 * @endcode
 *
 * All functions are thread-safe.
 */
class SOFA_HELPER_API MemoryTracker
{
public:
    /// true once the hooks have reported at least one allocation.
    static bool isActive() noexcept;

    static MemoryTrackerStats getStats() noexcept;

    /// Set peakLiveBytes to the current liveBytes, to measure the peak of a section.
    static void resetPeak() noexcept;

    /// When enabled, every new allocation is recorded until it is freed,
    /// with its call stack if callStackDepth > 0. This costs a lock and a
    /// hash map insertion per allocation, plus the stack walk: enable it only
    /// to hunt leaks. Allocations made before enabling are never reported.
    static void setLeakTrackingEnabled(bool enabled, unsigned int callStackDepth = 16) noexcept;
    static bool isLeakTrackingEnabled() noexcept;

    /// Sequence number of the next allocation recorded by the leak tracking.
    /// Pass it to getLiveAllocations() or reportLeaks() to only consider what
    /// was allocated after this point.
    static std::uint64_t checkpoint() noexcept;

    /// Recorded blocks still alive, allocated at or after the checkpoint
    /// 'since', sorted by sequence.
    static sofa::type::vector<MemoryTrackerAllocation> getLiveAllocations(std::uint64_t since = 0);

    /// Print the blocks still alive that were allocated after 'since',
    /// grouped by call stack, the largest first. Returns the number of blocks.
    static std::size_t reportLeaks(std::ostream& out, std::uint64_t since = 0, std::size_t maxGroups = 20);

    /// While an object of this class lives, the allocations of the current
    /// thread are counted but never reported as leaks.
    /// Use it around intentional, process-long allocations (caches, singletons).
    class SOFA_HELPER_API IgnoreLeaksScope
    {
    public:
        IgnoreLeaksScope() noexcept;
        ~IgnoreLeaksScope();
        IgnoreLeaksScope(const IgnoreLeaksScope&) = delete;
        IgnoreLeaksScope& operator=(const IgnoreLeaksScope&) = delete;
    };

    /// @name Entry points of the allocation hooks
    /// Called by the replacement operators of MemoryTrackerHooks.h. Call them
    /// yourself only to report memory of a custom allocator.
    /// 'size' is the requested size, 'usableSize' the size actually reserved
    /// by the allocator, which is what the counters use so that a deallocation
    /// subtracts exactly what its allocation added.
    /// @{
    static void onAllocation(void* ptr, std::size_t size, std::size_t usableSize) noexcept;
    static void onDeallocation(void* ptr, std::size_t usableSize) noexcept;
    /// @}
};

/// RAII helper: enables leak tracking and takes a checkpoint at construction;
/// tells what was allocated during its lifetime and is still alive.
class SOFA_HELPER_API ScopedLeakCheck
{
public:
    explicit ScopedLeakCheck(unsigned int callStackDepth = 16);
    ~ScopedLeakCheck();

    std::uint64_t start() const { return m_start; }
    sofa::type::vector<MemoryTrackerAllocation> leaks() const;
    std::size_t report(std::ostream& out, std::size_t maxGroups = 20) const;

private:
    std::uint64_t m_start;
    bool m_wasEnabled;
};

} // namespace sofa::helper
