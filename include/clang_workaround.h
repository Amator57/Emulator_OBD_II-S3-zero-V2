#ifndef CLANG_WORKAROUND_H
#define CLANG_WORKAROUND_H

#ifdef __clang__
// Workaround for ESP32/xtensa GCC toolchain macros that Clangd fails to parse
#define __malloc_like
#define __result_use_check
#define __alloc_size2(n,x)
#define __alloc_size(x)
#define __alloc_align(x)
#define _NOTHROW
#define _ATTRIBUTE(attrs)
#define __nonnull(x)
#define __nonnull_all
#define __fastcall
#define __returns_twice
#define __unused
#define __used
#define __packed
#define __aligned(x)
#define __section(x)
#endif

#endif // CLANG_WORKAROUND_H
