// logging.cpp - see logging.h
#include <string.h>
#include "logging.h"

#include <windows.h>
#include <stdarg.h>
#include <stdio.h>

namespace jtagbb {

namespace {

HANDLE           g_file = INVALID_HANDLE_VALUE;
CRITICAL_SECTION g_cs;
bool             g_cs_ok = false;
bool             g_enabled = false;
uint32_t         g_seq = 0;

void emit(const char* s, int len)
{
    DWORD written = 0;

    if (!g_enabled || len <= 0) return;
    OutputDebugStringA(s);
    if (g_file != INVALID_HANDLE_VALUE)
        WriteFile(g_file, s, (DWORD)len, &written, NULL);
}

int vformat(char* buf, size_t cap, const char* fmt, va_list ap)
{
    int n = _vsnprintf(buf, cap - 2, fmt, ap);
    if (n < 0 || (size_t)n > cap - 2) n = (int)cap - 2;   // truncated
    buf[n++] = '\n';
    buf[n] = '\0';
    return n;
}

}  // namespace

void log_open(const char* path, bool append, bool enabled)
{
    if (!g_cs_ok)
    {
        InitializeCriticalSection(&g_cs);
        g_cs_ok = true;
    }
    g_enabled = enabled;
    g_seq = 0;
    if (g_file != INVALID_HANDLE_VALUE)
    {
        CloseHandle(g_file);
        g_file = INVALID_HANDLE_VALUE;
    }
    if (path && path[0] && enabled)
        g_file = CreateFileA(path, append ? FILE_APPEND_DATA : GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE, NULL,
                             append ? OPEN_ALWAYS : CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, NULL);
}

void log_close()
{
    if (g_file != INVALID_HANDLE_VALUE)
    {
        CloseHandle(g_file);
        g_file = INVALID_HANDLE_VALUE;
    }
    if (g_cs_ok)
    {
        DeleteCriticalSection(&g_cs);
        g_cs_ok = false;
    }
}

void log_enable(bool on)
{
    g_enabled = on;
}

bool log_enabled()
{
    return g_enabled;
}

void log_line(const char* fmt, ...)
{
    char buf[1024];
    va_list ap;
    int n;

    if (!g_enabled) return;
    va_start(ap, fmt);
    n = vformat(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    emit(buf, n);
}

void log_call(const char* fmt, ...)
{
    char buf[1024];
    char head[16];
    va_list ap;
    int n;
    int h;

    ++g_seq;
    if (!g_enabled) return;
    h = _snprintf(head, sizeof(head), "###%06lu ", (unsigned long)g_seq);
    memcpy(buf, head, (size_t)h);
    va_start(ap, fmt);
    n = vformat(buf + h, sizeof(buf) - (size_t)h, fmt, ap);
    va_end(ap);
    emit(buf, h + n);
}

uint32_t log_call_count()
{
    return g_seq;
}

void format_bytes(char* dst, size_t cap, const uint8_t* b, uint32_t n, uint32_t max_shown)
{
    static const char hx[] = "0123456789ABCDEF";
    size_t o = 0;
    uint32_t i;

    if (cap < 8) { if (cap) dst[0] = '\0'; return; }
    if (!b)
    {
        _snprintf(dst, cap, "NULL");
        dst[cap - 1] = '\0';
        return;
    }
    dst[o++] = '[';
    for (i = 0; i < n && i < max_shown && o + 5 < cap; ++i)
    {
        if (i) dst[o++] = ' ';
        dst[o++] = hx[(b[i] >> 4) & 0xF];
        dst[o++] = hx[b[i] & 0xF];
    }
    if (n > max_shown && o + 16 < cap)
        o += (size_t)_snprintf(dst + o, cap - o, " ..(+%lu)", (unsigned long)(n - max_shown));
    if (o + 2 < cap) dst[o++] = ']';
    dst[o] = '\0';
}

}  // namespace jtagbb
