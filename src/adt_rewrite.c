/* SPDX-License-Identifier: MIT */
/* ADT rebuild with edits: see adt_rewrite.h. Format: node = {u32 property_count, u32 child_count},
 * then the properties ({char name[32], u32 size (bit 31: template), value padded to 4 bytes}), then the
 * children. A node's name is its "name" property. */

#include "adt_rewrite.h"
#include "string.h"

#define PATH_MAX_LEN 256
#define XFORM_MAX    4096

struct rw {
    const u8 *src;
    u64 src_size;
    u8 *dst;
    u64 cap, pos;
    struct adt_edit *edits;
    u32 nedits;
    adt_xform_fn xform;
    void *ctx;
    u8 tmp[XFORM_MAX];
};

static u32 rd32(const u8 *p)
{
    u32 v;
    memcpy(&v, p, 4);
    return v;
}

static void wr32(u8 *p, u32 v)
{
    memcpy(p, &v, 4);
}

static bool emit(struct rw *w, const void *data, u64 len)
{
    if (w->pos + len > w->cap || w->pos + len < w->pos)
        return false;
    if (data)
        memcpy(w->dst + w->pos, data, len);
    else
        memset(w->dst + w->pos, 0, len);
    w->pos += len;
    return true;
}

static bool emit_prop(struct rw *w, const char *name, u32 sizeflags, const void *val, u32 len)
{
    u8 hdr[36];
    memset(hdr, 0, 32);
    u32 n = (u32)strlen(name);
    memcpy(hdr, name, n < 31 ? n : 31);
    wr32(hdr + 32, (sizeflags & 0x80000000u) | len);
    u32 pad = ((len + 3) & ~3u) - len;
    return emit(w, hdr, 36) && emit(w, val, len) && emit(w, NULL, pad);
}

/* The node's name ("name" property) */
static const char *node_name(struct rw *w, u64 off, u32 nprops)
{
    u64 p = off + 8;
    for (u32 i = 0; i < nprops; i++) {
        if (p + 36 > w->src_size)
            return NULL;
        u32 len = rd32(w->src + p + 32) & 0x7fffffffu;
        if (!strncmp((const char *)w->src + p, "name", 32) && len && p + 36 + len <= w->src_size)
            return (const char *)w->src + p + 36;
        p += 36 + ((len + 3) & ~3u);
    }
    return NULL;
}

static bool is_deleted(struct rw *w, const char *path)
{
    for (u32 i = 0; i < w->nedits; i++)
        if (!w->edits[i].prop && !strcmp(w->edits[i].path, path)) {
            w->edits[i].done = true;
            return true;
        }
    return false;
}

/* Walk the source node at `off` without copying it; *end receives the offset after its subtree. */
static int skip_node(struct rw *w, u64 off, u64 *end, int depth)
{
    if (depth > 64 || off + 8 > w->src_size)
        return -1;
    u32 nprops = rd32(w->src + off), nchild = rd32(w->src + off + 4);
    u64 p = off + 8;
    for (u32 i = 0; i < nprops; i++) {
        if (p + 36 > w->src_size)
            return -1;
        u32 len = rd32(w->src + p + 32) & 0x7fffffffu;
        p += 36 + ((len + 3) & ~3u);
        if (p > w->src_size)
            return -1;
    }
    for (u32 c = 0; c < nchild; c++)
        if (skip_node(w, p, &p, depth + 1))
            return -1;
    *end = p;
    return 0;
}

/* Copy the node at `off` (whose path is `path`); *end receives the source offset after its subtree. */
static int rw_node(struct rw *w, u64 off, char *path, u32 plen, u64 *end, int depth)
{
    if (depth > 64 || off + 8 > w->src_size)
        return -1;
    u32 nprops = rd32(w->src + off), nchild = rd32(w->src + off + 4);
    u64 hdr_at = w->pos;
    if (!emit(w, NULL, 8))
        return -2;
    u32 out_props = 0, out_child = 0;

    /* properties */
    u64 p = off + 8;
    for (u32 i = 0; i < nprops; i++) {
        if (p + 36 > w->src_size)
            return -1;
        char name[33];
        memcpy(name, w->src + p, 32);
        name[32] = 0;
        u32 sz = rd32(w->src + p + 32), len = sz & 0x7fffffffu;
        const u8 *val = w->src + p + 36;
        if (p + 36 + len > w->src_size)
            return -1;
        p += 36 + ((len + 3) & ~3u);
        struct adt_edit *e = NULL;
        for (u32 k = 0; k < w->nedits; k++)
            if (w->edits[k].prop && !strcmp(w->edits[k].path, path) && !strcmp(w->edits[k].prop, name))
                e = &w->edits[k];
        if (e) {
            e->done = true;
            if (!e->value)
                continue; /* deleted */
            if (!emit_prop(w, name, sz, e->value, e->len))
                return -2;
            out_props++;
            continue;
        }
        s32 n = w->xform ? w->xform(w->ctx, path, name, val, len, w->tmp, sizeof(w->tmp)) : -1;
        if (!(n >= 0 ? emit_prop(w, name, sz, w->tmp, (u32)n) : emit_prop(w, name, sz, val, len)))
            return -2;
        out_props++;
    }
    /* properties added to this node */
    for (u32 k = 0; k < w->nedits; k++) {
        struct adt_edit *e = &w->edits[k];
        if (e->prop && e->value && !e->done && !strcmp(e->path, path)) {
            e->done = true;
            if (!emit_prop(w, e->prop, 0, e->value, e->len))
                return -2;
            out_props++;
        }
    }

    /* children */
    for (u32 c = 0; c < nchild; c++) {
        if (p + 8 > w->src_size)
            return -1;
        const char *cn = node_name(w, p, rd32(w->src + p));
        if (!cn)
            return -1;
        u32 cl = plen;
        u32 nl = (u32)strlen(cn);
        if (cl + 1 + nl + 1 > PATH_MAX_LEN)
            return -1;
        if (cl > 1 || path[0] != '/') /* the root is "/" */
            path[cl++] = '/';
        else
            cl = 1;
        memcpy(path + cl, cn, nl + 1);
        u64 cend;
        if (is_deleted(w, path)) {
            if (skip_node(w, p, &cend, depth + 1))
                return -1;
        } else {
            int r = rw_node(w, p, path, cl + nl, &cend, depth + 1);
            if (r)
                return r;
            out_child++;
        }
        path[plen] = 0;
        p = cend;
    }
    wr32(w->dst + hdr_at, out_props);
    wr32(w->dst + hdr_at + 4, out_child);
    *end = p;
    return 0;
}

s64 adt_rewrite(const void *src, u64 src_size, void *dst, u64 cap, struct adt_edit *edits, u32 nedits,
                adt_xform_fn xform, void *ctx)
{
    static struct rw w;
    memset(&w, 0, sizeof(w));
    w.src = src;
    w.src_size = src_size;
    w.dst = dst;
    w.cap = cap;
    w.edits = edits;
    w.nedits = nedits;
    w.xform = xform;
    w.ctx = ctx;
    for (u32 k = 0; k < nedits; k++)
        edits[k].done = false;
    char path[PATH_MAX_LEN] = "/";
    u64 end;
    int r = rw_node(&w, 0, path, 1, &end, 0);
    return r ? r : (s64)w.pos;
}
