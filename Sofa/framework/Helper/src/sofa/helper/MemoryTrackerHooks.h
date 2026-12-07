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

/**
 * Replacement of the global operators new and delete, reporting every
 * allocation to sofa::helper::MemoryTracker.
 *
 * The simplest way to install them is the CMake option SOFA_ENABLE_MEMORY_TRACKER,
 * which compiles them into Sofa.Helper and into every module linking it.
 *
 * Without the option, include this header in EXACTLY ONE source file of a
 * module (a second copy in the same module is a duplicate symbol link error):
 * @code
 * // main.cpp of the application
 * #include <sofa/helper/MemoryTrackerHooks.h>
 * @endcode
 *
 * Scope of the hooks:
 * - Linux, macOS: the operators of the executable replace those of the C++
 *   runtime for the whole process, libraries and plugins included. Including
 *   this header in the executable is enough.
 * - Windows: each module (.exe, .dll) has its own copy of operator new. Only
 *   the modules that include this header are tracked; include it in a source
 *   file of each library to track. Memory allocated by an untracked module and
 *   freed by a tracked one makes the live counters drift (they can go below
 *   zero); the leak records are not affected.
 *
 * Memory allocated with malloc directly, or by allocators that do not use
 * operator new, is not seen. sofa::helper::system::MemoryInfo covers it.
 */

#include <sofa/helper/MemoryTracker.h>

#if SOFA_ENABLE_MEMORY_TRACKER && !defined(SOFA_HELPER_MEMORYTRACKERHOOKS_FROM_CMAKE)
#  error "SOFA_ENABLE_MEMORY_TRACKER is ON: the hooks are already compiled into this module, do not include MemoryTrackerHooks.h"
#endif

#include <cstddef>
#include <cstdlib>
#include <new>

#if defined(_WIN32)
#  include <malloc.h>
#elif defined(__APPLE__)
#  include <malloc/malloc.h>
#elif __has_include(<malloc.h>)
#  include <malloc.h>
#  define SOFA_MEMORYTRACKERHOOKS_HAS_USABLE_SIZE
#endif

namespace sofa::helper::memorytrackerhooks
{

inline std::size_t usableSize(void* ptr, std::size_t requested) noexcept
{
#if defined(_WIN32)
    (void)requested;
    return _msize(ptr);
#elif defined(__APPLE__)
    (void)requested;
    return malloc_size(ptr);
#elif defined(SOFA_MEMORYTRACKERHOOKS_HAS_USABLE_SIZE)
    (void)requested;
    return malloc_usable_size(ptr);
#else
    // Unknown size at deallocation: only count blocks, not bytes
    (void)ptr; (void)requested;
    return 0;
#endif
}

inline std::size_t alignedUsableSize(void* ptr, std::size_t alignment) noexcept
{
#if defined(_WIN32)
    return _aligned_msize(ptr, alignment, 0);
#else
    (void)alignment;
    return usableSize(ptr, 0);
#endif
}

inline void* allocate(std::size_t size) noexcept
{
    if (size == 0)
        size = 1;
    void* ptr = std::malloc(size);
    if (ptr)
        MemoryTracker::onAllocation(ptr, size, usableSize(ptr, size));
    return ptr;
}

inline void* allocateAligned(std::size_t size, std::size_t alignment) noexcept
{
    if (size == 0)
        size = 1;
    void* ptr = nullptr;
#if defined(_WIN32)
    ptr = _aligned_malloc(size, alignment);
#else
    if (alignment < sizeof(void*))
        alignment = sizeof(void*);
    if (posix_memalign(&ptr, alignment, size) != 0)
        ptr = nullptr;
#endif
    if (ptr)
        MemoryTracker::onAllocation(ptr, size, alignedUsableSize(ptr, alignment));
    return ptr;
}

inline void deallocate(void* ptr) noexcept
{
    if (!ptr)
        return;
    MemoryTracker::onDeallocation(ptr, usableSize(ptr, 0));
    std::free(ptr);
}

inline void deallocateAligned(void* ptr, std::size_t alignment) noexcept
{
    if (!ptr)
        return;
    MemoryTracker::onDeallocation(ptr, alignedUsableSize(ptr, alignment));
#if defined(_WIN32)
    _aligned_free(ptr);
#else
    std::free(ptr);
#endif
}

/// Standard behavior of operator new: call the new-handler until it succeeds.
template<class Allocate>
void* allocateOrThrow(Allocate&& tryAllocate)
{
    for (;;)
    {
        if (void* ptr = tryAllocate())
            return ptr;
        std::new_handler handler = std::get_new_handler();
        if (!handler)
            throw std::bad_alloc();
        handler();
    }
}

template<class Allocate>
void* allocateNoThrow(Allocate&& tryAllocate) noexcept
{
    try
    {
        return allocateOrThrow(tryAllocate);
    }
    catch (...)
    {
        return nullptr;
    }
}

} // namespace sofa::helper::memorytrackerhooks

namespace sofa_memorytracker_ns = sofa::helper::memorytrackerhooks;

// ---- allocation ----

void* operator new(std::size_t size)
{
    return sofa_memorytracker_ns::allocateOrThrow([size] { return sofa_memorytracker_ns::allocate(size); });
}

void* operator new[](std::size_t size)
{
    return sofa_memorytracker_ns::allocateOrThrow([size] { return sofa_memorytracker_ns::allocate(size); });
}

void* operator new(std::size_t size, const std::nothrow_t&) noexcept
{
    return sofa_memorytracker_ns::allocateNoThrow([size] { return sofa_memorytracker_ns::allocate(size); });
}

void* operator new[](std::size_t size, const std::nothrow_t&) noexcept
{
    return sofa_memorytracker_ns::allocateNoThrow([size] { return sofa_memorytracker_ns::allocate(size); });
}

void* operator new(std::size_t size, std::align_val_t alignment)
{
    return sofa_memorytracker_ns::allocateOrThrow([=] {
        return sofa_memorytracker_ns::allocateAligned(size, static_cast<std::size_t>(alignment)); });
}

void* operator new[](std::size_t size, std::align_val_t alignment)
{
    return sofa_memorytracker_ns::allocateOrThrow([=] {
        return sofa_memorytracker_ns::allocateAligned(size, static_cast<std::size_t>(alignment)); });
}

void* operator new(std::size_t size, std::align_val_t alignment, const std::nothrow_t&) noexcept
{
    return sofa_memorytracker_ns::allocateNoThrow([=] {
        return sofa_memorytracker_ns::allocateAligned(size, static_cast<std::size_t>(alignment)); });
}

void* operator new[](std::size_t size, std::align_val_t alignment, const std::nothrow_t&) noexcept
{
    return sofa_memorytracker_ns::allocateNoThrow([=] {
        return sofa_memorytracker_ns::allocateAligned(size, static_cast<std::size_t>(alignment)); });
}

// ---- deallocation ----

void operator delete(void* ptr) noexcept { sofa_memorytracker_ns::deallocate(ptr); }
void operator delete[](void* ptr) noexcept { sofa_memorytracker_ns::deallocate(ptr); }
void operator delete(void* ptr, const std::nothrow_t&) noexcept { sofa_memorytracker_ns::deallocate(ptr); }
void operator delete[](void* ptr, const std::nothrow_t&) noexcept { sofa_memorytracker_ns::deallocate(ptr); }
void operator delete(void* ptr, std::size_t) noexcept { sofa_memorytracker_ns::deallocate(ptr); }
void operator delete[](void* ptr, std::size_t) noexcept { sofa_memorytracker_ns::deallocate(ptr); }

void operator delete(void* ptr, std::align_val_t alignment) noexcept
{
    sofa_memorytracker_ns::deallocateAligned(ptr, static_cast<std::size_t>(alignment));
}
void operator delete[](void* ptr, std::align_val_t alignment) noexcept
{
    sofa_memorytracker_ns::deallocateAligned(ptr, static_cast<std::size_t>(alignment));
}
void operator delete(void* ptr, std::align_val_t alignment, const std::nothrow_t&) noexcept
{
    sofa_memorytracker_ns::deallocateAligned(ptr, static_cast<std::size_t>(alignment));
}
void operator delete[](void* ptr, std::align_val_t alignment, const std::nothrow_t&) noexcept
{
    sofa_memorytracker_ns::deallocateAligned(ptr, static_cast<std::size_t>(alignment));
}
void operator delete(void* ptr, std::size_t, std::align_val_t alignment) noexcept
{
    sofa_memorytracker_ns::deallocateAligned(ptr, static_cast<std::size_t>(alignment));
}
void operator delete[](void* ptr, std::size_t, std::align_val_t alignment) noexcept
{
    sofa_memorytracker_ns::deallocateAligned(ptr, static_cast<std::size_t>(alignment));
}
