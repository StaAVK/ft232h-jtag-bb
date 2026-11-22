// logging.h - trace output of jtag_bb.dll (ft232h-jtag-bb)
//
// The line format follows the reference DLL ("trace format v2") so that a trace of ft232h-jtag-bb can be diffed
// against the golden trace: "###000012 name(args)" for every API call, indented lines for what happens below it.
#pragma once

#include <stdint.h>
#include <stddef.h>

namespace jtagbb {

// target of the trace: file (CreateFile) and OutputDebugString
void     log_open(const char* path, bool append, bool enabled);
void     log_close();
void     log_enable(bool on);
bool     log_enabled();

// one text line, the newline is added here
void     log_line(const char* fmt, ...);
// "###<seq> " + text: starts the record of one exported function (the sequence number is incremented)
void     log_call(const char* fmt, ...);
uint32_t log_call_count();

// "[AA BB CC ..(+n)]" into dst
void     format_bytes(char* dst, size_t cap, const uint8_t* b, uint32_t n, uint32_t max_shown);

// the same, appended to the current line buffer is not needed: callers format into a local buffer and pass it to log_line

}  // namespace jtagbb
