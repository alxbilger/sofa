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

#include <cstddef>
#include <optional>

namespace sofa::helper::system
{

/**
 * Process-wide memory figures, queried directly from the operating system and
 * the C runtime allocator.
 *
 * Nothing has to be installed for these figures: they cover every module
 * (executable, SOFA libraries, plugins, third-party libraries) and are cheap
 * enough to be polled every simulation step.
 *
 * A figure is empty when the platform cannot provide it.
 */
struct SOFA_HELPER_API MemoryInfo
{
    /// Physical memory currently mapped in RAM for the process
    /// (Windows: working set, Linux: VmRSS, macOS: resident size).
    std::optional<std::size_t> residentBytes;

    /// Largest value residentBytes has reached since the process started.
    std::optional<std::size_t> peakResidentBytes;

    /// Memory committed for the process and not shared with others
    /// (Windows: private bytes, Linux: RssAnon + VmSwap). Unlike residentBytes,
    /// it does not drop when the OS pages memory out, so it is a better
    /// indicator of a steady growth.
    std::optional<std::size_t> privateBytes;

    /// Bytes currently handed out by the C runtime heap (malloc / operator new),
    /// i.e. the memory allocated by the program and not yet freed
    /// (Windows: HeapSummary on the CRT heap, glibc: mallinfo2, macOS: malloc zones).
    /// More expensive than the other figures: it walks the heap structures
    /// (about 0.2 ms on Windows for a small process, growing with the heap).
    std::optional<std::size_t> heapAllocatedBytes;

    /// Query all the figures at once. The OS figures cost a few microseconds;
    /// pass includeHeap = false to skip heapAllocatedBytes when polling often.
    static MemoryInfo query(bool includeHeap = true);

    /// Shortcuts for a single figure.
    static std::optional<std::size_t> getResidentBytes();
    static std::optional<std::size_t> getPeakResidentBytes();
    static std::optional<std::size_t> getHeapAllocatedBytes();
};

} // namespace sofa::helper::system
