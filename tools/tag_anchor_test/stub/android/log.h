#pragma once
#include <cstdarg>
#include <cstdio>
#define ANDROID_LOG_INFO 4
inline int __android_log_vprint(int, const char *tag, const char *fmt, va_list ap) {
    printf("[%s] ", tag); vprintf(fmt, ap); printf("\n"); return 0;
}
inline int __android_log_print(int, const char *tag, const char *fmt, ...) {
    va_list ap; va_start(ap, fmt); printf("[%s] ", tag); vprintf(fmt, ap); printf("\n"); va_end(ap); return 0;
}
