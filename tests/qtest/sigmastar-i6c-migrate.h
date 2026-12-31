/*
 * Saving a SigmaStar Infinity6C machine under qtest and loading it again
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef SIGMASTAR_I6C_MIGRATE_H
#define SIGMASTAR_I6C_MIGRATE_H

#include "libqtest.h"
#include "qobject/qdict.h"
#include <glib/gstdio.h>

/* Wait until @cmd's status is @want; a migration's other end fails the test */
static inline void i6c_wait_status(QTestState *qts, const char *cmd,
                                   const char *want)
{
    for (int i = 0; i < 6000; i++) {
        QDict *rsp = qtest_qmp(qts, "{ 'execute': %s }", cmd);
        const char *st = qdict_get_try_str(qdict_get_qdict(rsp, "return"),
                                           "status");
        bool done = st && !strcmp(st, want);

        g_assert_false(st && !done && (!strcmp(st, "failed") ||
                                       !strcmp(st, "completed")));
        qobject_unref(rsp);
        if (done) {
            return;
        }
        g_usleep(10000);
    }
    g_assert_not_reached();
}

/* Save @src in a new file, and end it */
static inline char *i6c_save(QTestState *src)
{
    g_autofree char *uri = NULL;
    char *path;
    int fd = g_file_open_tmp("sigmastar-i6c-XXXXXX", &path, NULL);

    g_assert(fd >= 0);
    close(fd);
    uri = g_strdup_printf("file:%s", path);
    qtest_qmp_assert_success(src, "{ 'execute': 'stop' }");
    qtest_qmp_assert_success(src, "{ 'execute': 'migrate', 'arguments': "
                             "{ 'uri': %s } }", uri);
    i6c_wait_status(src, "query-migrate", "completed");
    qtest_quit(src);
    return path;
}

/*
 * The machine @args loaded from @path, running, and the file deleted. The
 * virtual clock is not in the stream and starts at 0: it is set to @now, or
 * at 0 a timer the saved machine had set at t comes when this one is
 * stepped to t.
 */
static inline QTestState *i6c_load(const char *path, const char *args,
                                   int64_t now)
{
    QTestState *qts = qtest_initf("%s -incoming file:%s", args, path);

    i6c_wait_status(qts, "query-status", "paused");
    qtest_qmp_assert_success(qts, "{ 'execute': 'cont' }");
    g_unlink(path);
    if (now) {
        qtest_clock_set(qts, now);
    }
    return qts;
}

/* Save @src, end it, and load what it saved in a machine with @args */
static inline QTestState *i6c_migrate(QTestState *src, const char *args)
{
    g_autofree char *path = i6c_save(src);

    return i6c_load(path, args, 0);
}

/* The one place in the @len bytes at @b that holds the @m bytes at @at */
static inline char *i6c_find(char *b, size_t len, const void *at, size_t m)
{
    char *p = NULL;

    for (size_t i = 0; i + m <= len; i++) {
        if (!memcmp(b + i, at, m)) {
            g_assert_null(p);
            p = b + i;
        }
    }
    g_assert_nonnull(p);
    return p;
}

/*
 * Put @n bytes at @to in the saved file, @off bytes after the start of the
 * one place that holds the @m bytes at @at
 */
static inline void i6c_patch(const char *path, const void *at, size_t m,
                             size_t off, const void *to, size_t n)
{
    g_autofree char *b = NULL;
    char *p;
    gsize len;

    g_assert_true(g_file_get_contents(path, &b, &len, NULL));
    p = i6c_find(b, len, at, m);
    g_assert_cmpuint(p - b + off + n, <=, len);
    memcpy(p + off, to, n);
    g_assert_true(g_file_set_contents(path, b, len, NULL));
}

/* Check that the file is refused, and QEMU is still there */
static inline void i6c_load_fails(const char *path, const char *args)
{
    QTestState *qts = qtest_initf("%s -incoming defer", args);
    g_autofree char *uri = g_strdup_printf("file:%s", path);

    qtest_qmp_assert_success(qts, "{ 'execute': 'migrate-incoming',"
                             " 'arguments': { 'uri': %s,"
                             " 'exit-on-error': false } }", uri);
    i6c_wait_status(qts, "query-migrate", "failed");
    qtest_quit(qts);
}

#endif /* SIGMASTAR_I6C_MIGRATE_H */
