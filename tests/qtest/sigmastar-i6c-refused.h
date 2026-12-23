/*
 * A SigmaStar Infinity6C command line that QEMU must refuse
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef SIGMASTAR_I6C_REFUSED_H
#define SIGMASTAR_I6C_REFUSED_H

#include "libqtest.h"

#ifndef _WIN32
#include <sys/wait.h>

/* QEMU started with @args must exit with an error that holds @text */
static inline void i6c_refused(const char *args, const char *text)
{
    g_autofree char *path = NULL, *err = NULL, *cmd = NULL;
    int fd = g_file_open_tmp("sigmastar-i6c-XXXXXX", &path, NULL);
    int status = 0;
    pid_t pid, got = 0;

    g_assert(fd >= 0);
    close(fd);
    cmd = g_strdup_printf("exec %s -accel qtest -display none -S %s "
                          ">/dev/null 2>%s", getenv("QTEST_QEMU_BINARY"),
                          args, path);
    pid = fork();
    g_assert(pid >= 0);
    if (!pid) {
        execl("/bin/sh", "sh", "-c", cmd, NULL);
        _exit(127);
    }
    for (int i = 0; i < 1000 && !got; i++) {
        got = waitpid(pid, &status, WNOHANG);
        if (!got) {
            g_usleep(10000);
        }
    }
    if (!got) {
        kill(pid, SIGKILL);
        waitpid(pid, &status, 0);
        g_test_message("not refused: %s", args);
    }
    g_assert_cmpint(got, ==, pid);
    g_assert_true(WIFEXITED(status));
    g_assert_cmpint(WEXITSTATUS(status), ==, 1);
    g_assert_true(g_file_get_contents(path, &err, NULL, NULL));
    unlink(path);
    if (!strstr(err, text)) {
        g_test_message("%s: %s", args, err);
    }
    g_assert_nonnull(strstr(err, text));
}
#else
static inline void i6c_refused(const char *args, const char *text)
{
    g_test_skip("a refused command line needs fork()");
}
#endif

#endif /* SIGMASTAR_I6C_REFUSED_H */
