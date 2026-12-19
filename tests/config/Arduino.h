#pragma once
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cassert>
#include <algorithm>
#define log_d(...) ((void)0)
using StaticSemaphore_t = bool;
using SemaphoreHandle_t = bool *;
constexpr int portMAX_DELAY = 1, pdTRUE = 1;
inline bool *xSemaphoreCreateMutexStatic(bool *p) { return p; }
inline int xSemaphoreTake(bool *p, int) { assert(!*p); *p = true; return 1; }
inline void xSemaphoreGive(bool *p) { assert(*p); *p = false; }
#define strlcpy test_strlcpy
#define constrain(v, lo, hi) ((v) < (lo) ? (lo) : ((v) > (hi) ? (hi) : (v)))
inline size_t strlcpy(char *out, const char *src, size_t size)
{
    assert(src);
    return snprintf(out, size, "%s", src);
}
