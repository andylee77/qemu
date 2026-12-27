/*
 * QTest testcase for the Ingenic soc-variant names
 *
 * A name the SoC does not know is an error that lists the ones it does,
 * not a generic part; the empty name and any case of a known one are
 * accepted. The names are taken from that error, and each boots on the
 * machine of its family, so a row that is added to a table but cannot
 * start fails here.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "libqtest.h"

typedef struct {
    const char *soc;            /* the device with the soc-variant property */
    const char *machine;        /* any machine of it, to ask with */
} SocType;

static const SocType socs[] = {
    { "ingenic-t31", "ingenic-t31" },
    { "ingenic-t40", "ingenic-t40" },
    { "ingenic-a1", "ingenic-a1" },
};

typedef struct {
    const SocType *soc;
    char *name;
    const char *machine;
} VariantCase;

/* The machine of a variant's family */
static const char *family_machine(const SocType *s, const char *name)
{
    static const struct {
        const char *prefix, *machine;
    } t31[] = {
        { "t10", "ingenic-t10" }, { "t20", "ingenic-t20" },
        { "t21", "ingenic-t21" }, { "t23", "ingenic-t23" },
        { "t30", "ingenic-t30" }, { "t32", "ingenic-t32" },
        { "cw080", "ingenic-t32" }, { "qemu-t33", "ingenic-t33" },
        { "t33", "ingenic-t33" },
    };

    if (!strcmp(s->soc, "ingenic-t31")) {
        for (int i = 0; i < ARRAY_SIZE(t31); i++) {
            if (g_str_has_prefix(name, t31[i].prefix)) {
                return t31[i].machine;
            }
        }
    } else if (!strcmp(s->soc, "ingenic-t40")) {
        if (g_str_has_prefix(name, "t41") || !strcmp(name, "qemu-t41")) {
            return "ingenic-t41";
        }
    }
    return s->machine;
}

/* What QEMU says to a name it does not know: exit 1, and the list */
static char *ask(const SocType *s, const char *name, int *status)
{
    const char *bin = qtest_qemu_binary(NULL);
    g_autofree char *global = g_strdup_printf("%s.soc-variant=%s", s->soc,
                                              name);
    char *argv[] = { (char *)bin, (char *)"-machine", (char *)s->machine,
                     (char *)"-display", (char *)"none", (char *)"-S",
                     (char *)"-global", global, NULL };
    char *err = NULL;

    g_assert(g_spawn_sync(NULL, argv, NULL, G_SPAWN_STDOUT_TO_DEV_NULL,
                          NULL, NULL, NULL, &err, status, NULL));
    return err;
}

static void test_refused(const void *data)
{
    const SocType *s = data;
    g_autofree char *msg = g_strdup_printf("%s: unknown soc-variant "
                                           "'t99nosuch', the known ones are: ",
                                           s->soc);
    int status = 0;
    g_autofree char *err = ask(s, "t99nosuch", &status);

    g_assert(WIFEXITED(status));
    g_assert_cmpint(WEXITSTATUS(status), ==, 1);
    g_assert_nonnull(strstr(err, msg));
}

static void test_boots(const void *data)
{
    const VariantCase *c = data;
    QTestState *qts = qtest_initf("-machine %s -global %s.soc-variant=%s",
                                  c->machine, c->soc->soc, c->name);

    qtest_quit(qts);
}

/* The default is the empty name, and a name's case does not matter */
static void test_default_and_case(void)
{
    QTestState *qts = qtest_init("-machine ingenic-t20 "
                                 "-global ingenic-t31.soc-variant=");

    qtest_quit(qts);
    qts = qtest_init("-machine ingenic-t20 "
                     "-global ingenic-t31.soc-variant=T20Z");
    qtest_quit(qts);
}

/* The names a refusal lists, in the table's order */
static char **known_names(const SocType *s)
{
    int status = 0;
    g_autofree char *err = ask(s, "t99nosuch", &status);
    const char *key = "the known ones are: ";
    char *list = strstr(err, key);
    char *nl;

    g_assert_nonnull(list);
    list += strlen(key);
    nl = strchr(list, '\n');
    if (nl) {
        *nl = 0;
    }
    return g_strsplit(list, ", ", -1);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    for (int i = 0; i < ARRAY_SIZE(socs); i++) {
        g_auto(GStrv) names = known_names(&socs[i]);
        g_autofree char *path = g_strdup_printf("ingenic-variant/%s/refused",
                                                socs[i].soc);

        g_assert_cmpuint(g_strv_length(names), >, 4);
        qtest_add_data_func(path, &socs[i], test_refused);
        for (int j = 0; names[j]; j++) {
            VariantCase *c = g_new0(VariantCase, 1);

            c->soc = &socs[i];
            c->name = g_strdup(names[j]);
            c->machine = family_machine(&socs[i], c->name);
            g_autofree char *bpath =
                g_strdup_printf("ingenic-variant/%s/boots/%s", socs[i].soc,
                                c->name);

            qtest_add_data_func(bpath, c, test_boots);
        }
    }
    qtest_add_func("ingenic-variant/default-and-case", test_default_and_case);
    return g_test_run();
}
