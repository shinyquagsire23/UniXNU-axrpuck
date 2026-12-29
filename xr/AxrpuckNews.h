// SPDX-License-Identifier: BSD-2-Clause-Patent
// What backboardd's half of the library has to say, for wakeboardd's half to put into the log's file: backboardd's sandbox refuses it that file, and
// its os_log only reaches the USB log while the full system log is on. The lines lie behind the poses in the page that backboardd writes.
#pragma once
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
enum { VP_NEWS_LINES = 7, VP_NEWS_TEXT = 126 };
typedef struct { _Atomic uint16_t number; char text[VP_NEWS_TEXT]; } vp_news_line_t;      // number: of the line in it, 0 while it is written
typedef struct { _Atomic uint32_t count, unused; vp_news_line_t line[VP_NEWS_LINES]; } vp_news_t;

static inline void vp_news_write(vp_news_t *news, const char *text) {
    const uint32_t at = atomic_fetch_add_explicit(&news->count, 1, memory_order_acq_rel);
    vp_news_line_t *const line = &news->line[at % VP_NEWS_LINES];
    atomic_store_explicit(&line->number, 0, memory_order_relaxed);
    atomic_thread_fence(memory_order_seq_cst);
    strlcpy(line->text, text, sizeof line->text);
    atomic_store_explicit(&line->number, (uint16_t)(at % 0xffff + 1), memory_order_release);
}
// The next line that was not read yet. Lines that were written over are skipped; false: nothing (more), or it is being written.
static inline bool vp_news_read(const vp_news_t *news, uint32_t *read, char out[VP_NEWS_TEXT]) {
    const uint32_t count = atomic_load_explicit(&news->count, memory_order_acquire);
    if (count - *read > VP_NEWS_LINES) *read = count - VP_NEWS_LINES;
    if (*read == count) return false;
    const vp_news_line_t *const line = &news->line[*read % VP_NEWS_LINES];
    const uint16_t number = (uint16_t)(*read % 0xffff + 1);
    if (atomic_load_explicit(&line->number, memory_order_acquire) != number) return false;
    memcpy(out, line->text, VP_NEWS_TEXT);
    atomic_thread_fence(memory_order_acquire);
    if (atomic_load_explicit(&line->number, memory_order_relaxed) != number) return false;
    out[VP_NEWS_TEXT - 1] = 0;
    ++*read;
    return true;
}
