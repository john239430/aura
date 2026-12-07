/* SPDX-License-Identifier: MIT */
/*
 * NO_KBOOT builds (Windows and the agx16 GPU harness) link no kboot tree, like SPTM_VIRT builds. iodev.c's
 * iodevs[] table still references iodev_log, whose only definition is in kboot.c; this is the
 * same no-op stand-in sptm_virt.c supplies: nothing in such a build reads the kboot log.
 */
#include "iodev.h"
#include "types.h"
#include "utils.h"

static const struct iodev_ops iodev_log_ops = {0};
struct iodev iodev_log = {
    .ops = &iodev_log_ops,
    .usage = USAGE_CONSOLE,
    .lock = SPINLOCK_INIT,
};
