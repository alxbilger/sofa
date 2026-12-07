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
#include <sofa/helper/system/MemoryInfo.h>

#if defined(_WIN32)
#  ifndef NOMINMAX
#    define NOMINMAX
#  endif
#  include <windows.h>
#  include <psapi.h>
#  include <malloc.h>
#elif defined(__APPLE__)
#  include <mach/mach.h>
#  include <malloc/malloc.h>
#  include <sys/resource.h>
#else
#  include <sys/resource.h>
#  include <unistd.h>
#  include <cstdio>
#  include <cstring>
#  if defined(__GLIBC__)
#    include <malloc.h>
#  endif
#endif

namespace sofa::helper::system
{

namespace
{

#if defined(_WIN32)

void queryOS(MemoryInfo& info)
{
    PROCESS_MEMORY_COUNTERS_EX counters {};
    counters.cb = sizeof(counters);
    if (GetProcessMemoryInfo(GetCurrentProcess(),
                             reinterpret_cast<PROCESS_MEMORY_COUNTERS*>(&counters),
                             sizeof(counters)))
    {
        info.residentBytes = counters.WorkingSetSize;
        info.peakResidentBytes = counters.PeakWorkingSetSize;
        info.privateBytes = counters.PrivateUsage;
    }
}

std::optional<std::size_t> queryHeap()
{
#if defined(_MSC_VER)
    // The CRT heap, used by malloc and operator new in every module linked
    // against the dynamic CRT (/MD, /MDd).
    const HANDLE heap = reinterpret_cast<HANDLE>(_get_heap_handle());
#else
    const HANDLE heap = GetProcessHeap();
#endif
    HEAP_SUMMARY summary {};
    summary.cb = sizeof(summary);
    if (heap && HeapSummary(heap, 0, &summary))
    {
        return summary.cbAllocated;
    }
    return std::nullopt;
}

#elif defined(__APPLE__)

void queryOS(MemoryInfo& info)
{
    mach_task_basic_info_data_t basic {};
    mach_msg_type_number_t count = MACH_TASK_BASIC_INFO_COUNT;
    if (task_info(mach_task_self(), MACH_TASK_BASIC_INFO,
                  reinterpret_cast<task_info_t>(&basic), &count) == KERN_SUCCESS)
    {
        info.residentBytes = basic.resident_size;
        info.peakResidentBytes = basic.resident_size_max;
    }

    task_vm_info_data_t vm {};
    count = TASK_VM_INFO_COUNT;
    if (task_info(mach_task_self(), TASK_VM_INFO,
                  reinterpret_cast<task_info_t>(&vm), &count) == KERN_SUCCESS)
    {
        // phys_footprint is what Activity Monitor reports as "Memory"
        info.privateBytes = vm.phys_footprint;
    }
}

std::optional<std::size_t> queryHeap()
{
    malloc_statistics_t stats {};
    malloc_zone_statistics(nullptr, &stats); // nullptr: all the zones
    return stats.size_in_use;
}

#else // Linux and other POSIX systems

void queryOS(MemoryInfo& info)
{
#if defined(__linux__)
    // Values in /proc/self/status are in kB
    if (FILE* status = std::fopen("/proc/self/status", "r"))
    {
        char line[256];
        std::optional<std::size_t> anon, swap;
        while (std::fgets(line, sizeof(line), status))
        {
            unsigned long long kB = 0;
            if (std::sscanf(line, "VmRSS: %llu kB", &kB) == 1)
                info.residentBytes = static_cast<std::size_t>(kB) * 1024;
            else if (std::sscanf(line, "VmHWM: %llu kB", &kB) == 1)
                info.peakResidentBytes = static_cast<std::size_t>(kB) * 1024;
            else if (std::sscanf(line, "RssAnon: %llu kB", &kB) == 1)
                anon = static_cast<std::size_t>(kB) * 1024;
            else if (std::sscanf(line, "VmSwap: %llu kB", &kB) == 1)
                swap = static_cast<std::size_t>(kB) * 1024;
        }
        std::fclose(status);
        if (anon)
            info.privateBytes = *anon + swap.value_or(0);
    }
#endif

    if (!info.peakResidentBytes)
    {
        rusage usage {};
        if (getrusage(RUSAGE_SELF, &usage) == 0)
        {
            // ru_maxrss is in kB on Linux and the BSDs
            info.peakResidentBytes = static_cast<std::size_t>(usage.ru_maxrss) * 1024;
        }
    }
}

std::optional<std::size_t> queryHeap()
{
#if defined(__GLIBC__) && (__GLIBC__ > 2 || (__GLIBC__ == 2 && __GLIBC_MINOR__ >= 33))
    const struct mallinfo2 mi = mallinfo2();
    // uordblks: in use in the arenas, hblkhd: in use in mmap'ed chunks
    return mi.uordblks + mi.hblkhd;
#else
    return std::nullopt;
#endif
}

#endif

} // namespace

MemoryInfo MemoryInfo::query(bool includeHeap)
{
    MemoryInfo info;
    queryOS(info);
    if (includeHeap)
        info.heapAllocatedBytes = queryHeap();
    return info;
}

std::optional<std::size_t> MemoryInfo::getResidentBytes()
{
    return query(false).residentBytes;
}

std::optional<std::size_t> MemoryInfo::getPeakResidentBytes()
{
    return query(false).peakResidentBytes;
}

std::optional<std::size_t> MemoryInfo::getHeapAllocatedBytes()
{
    return queryHeap();
}

} // namespace sofa::helper::system
