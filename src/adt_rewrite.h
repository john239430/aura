/* SPDX-License-Identifier: MIT */
/*
 * Rebuild an Apple device tree (ADT) into a new buffer with edits: delete nodes, set (replace or add)
 * or delete properties, and transform properties through a callback. The source is not modified.
 * Used by the standalone Windows launch (BOOT-WITHOUT-MAC.md) to make the guest's copy of the ADT the
 * way the host launcher (proxyclient HV.setup_adt / load_raw) makes it.
 */
#ifndef ADT_REWRITE_H
#define ADT_REWRITE_H

#include "types.h"

struct adt_edit {
    const char *path;  /* node: "/" for the root, "/chosen", "/arm-io/usb-drd0", ... */
    const char *prop;  /* NULL: delete the node and its subtree */
    const void *value; /* with prop: the new value; NULL deletes the property */
    u32 len;
    bool done;         /* set when the edit was applied */
};

/* Called for every copied property no edit covers. Write a replacement into out (at most cap bytes) and
 * return its length, or return -1 to copy the property unchanged. */
typedef s32 (*adt_xform_fn)(void *ctx, const char *path, const char *name, const u8 *val, u32 len, u8 *out,
                            u32 cap);

/* Returns the new tree's size, or < 0 (malformed source, or dst too small). Edits whose property did not
 * exist are added to their node (when the node exists). */
s64 adt_rewrite(const void *src, u64 src_size, void *dst, u64 cap, struct adt_edit *edits, u32 nedits,
                adt_xform_fn xform, void *ctx);

#endif
