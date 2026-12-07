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
#include <sofa/helper/StringUtils.h>
#include <sofa/helper/system/MemoryInfo.h>

// The test executable needs the hooks. With SOFA_ENABLE_MEMORY_TRACKER, CMake
// already compiles them into it.
#if !SOFA_ENABLE_MEMORY_TRACKER
#include <sofa/helper/MemoryTrackerHooks.h>
#endif

#include <gtest/gtest.h>

#include <algorithm>
#include <cstring>
#include <iostream>
#include <memory>
#include <sstream>
#include <thread>
#include <vector>

namespace
{

using sofa::helper::MemoryTracker;
using sofa::helper::ScopedLeakCheck;
using sofa::helper::system::MemoryInfo;

// Prevents the compiler from eliding a new/delete pair
void* volatile g_sink = nullptr;

template<class T>
T* keep(T* p)
{
    g_sink = p;
    return p;
}

bool contains(const sofa::type::vector<sofa::helper::MemoryTrackerAllocation>& allocations, const void* p)
{
    return std::any_of(allocations.begin(), allocations.end(),
                       [p](const auto& a) { return a.address == p; });
}

TEST(MemoryInfo, processFigures)
{
    const MemoryInfo info = MemoryInfo::query();

#if defined(_WIN32) || defined(__APPLE__) || defined(__linux__)
    ASSERT_TRUE(info.residentBytes.has_value());
    ASSERT_TRUE(info.peakResidentBytes.has_value());
    ASSERT_TRUE(info.privateBytes.has_value());
    EXPECT_GT(*info.residentBytes, 0u);
    EXPECT_GE(*info.peakResidentBytes, *info.residentBytes);
#endif
}

TEST(MemoryInfo, heapGrowsWithAllocations)
{
    const auto before = MemoryInfo::getHeapAllocatedBytes();
    if (!before)
        GTEST_SKIP() << "heap statistics not available on this platform";

    constexpr std::size_t size = 64 * 1024 * 1024;
    void* block = std::malloc(size);
    ASSERT_NE(block, nullptr);
    std::memset(block, 1, size);
    g_sink = block;

    const auto during = MemoryInfo::getHeapAllocatedBytes();
    std::free(block);
    const auto after = MemoryInfo::getHeapAllocatedBytes();

    ASSERT_TRUE(during && after);
    EXPECT_GE(*during, *before + size);
    EXPECT_LT(*after, *during);
}

TEST(MemoryTracker, isActiveWithHooks)
{
    delete keep(new int(0));
    EXPECT_TRUE(MemoryTracker::isActive());
}

TEST(MemoryTracker, countsLiveBytes)
{
    constexpr std::size_t size = 1 << 20;
    const auto before = MemoryTracker::getStats();

    char* block = keep(new char[size]);
    const auto during = MemoryTracker::getStats();
    delete[] block;
    const auto after = MemoryTracker::getStats();

    EXPECT_GE(during.liveBytes - before.liveBytes, static_cast<std::int64_t>(size));
    EXPECT_GE(during.totalAllocations, before.totalAllocations + 1);
    EXPECT_GE(after.totalDeallocations, during.totalDeallocations + 1);
    // gtest itself does not allocate in between on this thread
    EXPECT_EQ(after.liveBytes, before.liveBytes);
    EXPECT_EQ(after.liveAllocations, before.liveAllocations);
}

TEST(MemoryTracker, peak)
{
    constexpr std::size_t size = 4 << 20;
    MemoryTracker::resetPeak();
    const auto before = MemoryTracker::getStats();
    EXPECT_EQ(before.peakLiveBytes, before.liveBytes);

    delete[] keep(new char[size]);

    const auto after = MemoryTracker::getStats();
    EXPECT_GE(after.peakLiveBytes - before.liveBytes, static_cast<std::int64_t>(size));
}

TEST(MemoryTracker, alignedAllocations)
{
    struct alignas(256) Aligned { char data[256]; };
    const auto before = MemoryTracker::getStats();

    Aligned* a = keep(new Aligned);
    EXPECT_EQ(reinterpret_cast<std::uintptr_t>(a) % 256, 0u);
    const auto during = MemoryTracker::getStats();
    delete a;
    const auto after = MemoryTracker::getStats();

    EXPECT_GE(during.liveBytes - before.liveBytes, 256);
    EXPECT_EQ(after.liveBytes, before.liveBytes);
}

#if SOFA_ENABLE_MEMORY_TRACKER
// With the CMake option, the hooks are also in Sofa.Helper (and every module
// linking it): an allocation made inside the library is seen.
TEST(MemoryTracker, tracksOtherModules)
{
    ScopedLeakCheck check;
    char* copy = sofa::helper::getAStringCopy("allocated in Sofa.Helper");
    g_sink = copy;
    EXPECT_TRUE(contains(check.leaks(), copy));
    delete[] copy;
    EXPECT_FALSE(contains(check.leaks(), copy));
}
#endif

TEST(MemoryTracker, findsLeaks)
{
    int* leaked = nullptr;
    int* freed = nullptr;
    std::string report;
    sofa::type::vector<sofa::helper::MemoryTrackerAllocation> leaks;
    {
        ScopedLeakCheck check;
        leaked = keep(new int(1));
        freed = keep(new int(2));
        delete freed;

        leaks = check.leaks();
        std::ostringstream out;
        check.report(out);
        report = out.str();
    }

    ASSERT_TRUE(contains(leaks, leaked));
    EXPECT_FALSE(contains(leaks, freed));

    const auto it = std::find_if(leaks.begin(), leaks.end(),
                                 [leaked](const auto& a) { return a.address == leaked; });
    EXPECT_EQ(it->size, sizeof(int));
#if defined(_WIN32) || defined(__linux__) || defined(__APPLE__)
    EXPECT_FALSE(it->callStack.empty());
#endif
    EXPECT_NE(report.find("block(s) still allocated"), std::string::npos);
    std::cout << report;

    delete leaked;
}

TEST(MemoryTracker, leakTrackingStopsWithTheScope)
{
    const bool wasEnabled = MemoryTracker::isLeakTrackingEnabled();
    {
        ScopedLeakCheck check;
        EXPECT_TRUE(MemoryTracker::isLeakTrackingEnabled());
    }
    EXPECT_EQ(MemoryTracker::isLeakTrackingEnabled(), wasEnabled);
}

TEST(MemoryTracker, ignoreLeaksScope)
{
    ScopedLeakCheck check;
    int* ignored = nullptr;
    {
        MemoryTracker::IgnoreLeaksScope ignore;
        ignored = keep(new int(3));
    }
    int* tracked = keep(new int(4));

    const auto leaks = check.leaks();
    EXPECT_FALSE(contains(leaks, ignored));
    EXPECT_TRUE(contains(leaks, tracked));

    delete ignored;
    delete tracked;
}

TEST(MemoryTracker, checkpointExcludesOlderAllocations)
{
    ScopedLeakCheck check;
    int* older = keep(new int(5));
    const auto checkpoint = MemoryTracker::checkpoint();
    int* newer = keep(new int(6));

    const auto leaks = MemoryTracker::getLiveAllocations(checkpoint);
    EXPECT_FALSE(contains(leaks, older));
    EXPECT_TRUE(contains(leaks, newer));

    delete older;
    delete newer;
}

TEST(MemoryTracker, threadSafety)
{
    ScopedLeakCheck check(4);
    const auto before = MemoryTracker::getStats();

    std::vector<std::thread> threads;
    for (int t = 0; t < 8; ++t)
    {
        threads.emplace_back([]
        {
            for (int i = 0; i < 2000; ++i)
                delete[] keep(new char[16 + i % 512]);
        });
    }
    for (auto& thread : threads)
        thread.join();
    threads.clear();
    threads.shrink_to_fit();

    const auto after = MemoryTracker::getStats();
    EXPECT_GE(after.totalAllocations - before.totalAllocations, 8u * 2000u);
    EXPECT_EQ(after.liveBytes, before.liveBytes);
}

} // namespace
