# SPDX-License-Identifier: MIT
"""The native disk (windows-boot-air): Windows' whole boot disk on the Air's internal SSD, presented by aura's
synthetic NVMe controller (src/hv/windows/hv_vnvme.c) with 512-byte sectors -- no part of it on the Mac.

The disk keeps the geometry of the Mac image (disks/win11-air.img) it came from, so Windows and its boot
configuration see the disk they were installed on: the same disk GUID, partition GUIDs and partition
offsets. It only grows, so that C: can later be extended over the rest of the SSD partition.

Everything lives inside one SSD partition P (the Microsoft Basic Data partition aura's write fence names),
4 KiB blocks [lo, hi):

    SSD blocks                          native disk (512-byte LBAs)
    [lo, T)                             [c_first, c_first + 8 * (T - lo))    C: area: C: itself starts at lo
                                                                             (tools/ssd_copy_image.py)
    [T, T + c_first / 8)                [0, c_first)                         protective MBR, primary GPT, and
                                                                             the image's partitions before C:
                                                                             (WinPE, EFI system, MSR)
    [T + c_first / 8, +256)             [n - 2048, n)                        backup GPT
    T = hi - TAIL_BLOCKS (the partition's last GiB)

with n = c_first + 8 * (T - lo) + 2048. tools/natdisk_setup.py writes the tail (once); serve_native_disk()
reads its GPT back and gives aura the three regions.
"""
import struct
import uuid
import zlib

SECTOR = 512
BLOCK = 4096
TAIL_BLOCKS = 262144            # the last GiB of the partition
BACKUP_SECTORS = 2048           # 1 MiB at the end of the native disk for the backup GPT
BASIC_DATA = uuid.UUID("ebd0a0a2-b9e5-4433-87c0-68b6b72699c7")
ESP = uuid.UUID("c12a7328-f81f-11d2-ba4b-00a0c93ec93b")


class NatDiskError(RuntimeError):
    pass


def parse_gpt(head):
    """(header fields, entries bytes) from the first LBAs of a disk (bytes from LBA 0)."""
    h = head[SECTOR:2 * SECTOR]
    if h[:8] != b"EFI PART":
        raise NatDiskError("no GPT header at LBA 1")
    hsize = struct.unpack_from("<I", h, 12)[0]
    crc = struct.unpack_from("<I", h, 16)[0]
    z = bytearray(h[:hsize])
    z[16:20] = b"\0\0\0\0"
    if zlib.crc32(bytes(z)) & 0xffffffff != crc:
        raise NatDiskError("GPT header CRC mismatch")
    (my, alt, first_usable, last_usable) = struct.unpack_from("<QQQQ", h, 24)
    disk_guid = uuid.UUID(bytes_le=bytes(h[56:72]))
    ent_lba, n_ent, ent_size, ent_crc = struct.unpack_from("<QIII", h, 72)
    off = ent_lba * SECTOR
    ents = head[off:off + n_ent * ent_size]
    if len(ents) != n_ent * ent_size:
        raise NatDiskError("GPT entries not in the bytes read")
    if zlib.crc32(ents) & 0xffffffff != ent_crc:
        raise NatDiskError("GPT entries CRC mismatch")
    return dict(header=bytes(h[:hsize]), my=my, alt=alt, first_usable=first_usable, last_usable=last_usable,
                disk_guid=disk_guid, ent_lba=ent_lba, n_ent=n_ent, ent_size=ent_size), bytes(ents)


def partitions(gpt, ents):
    out = []
    for i in range(gpt["n_ent"]):
        e = ents[i * gpt["ent_size"]:(i + 1) * gpt["ent_size"]]
        t = uuid.UUID(bytes_le=e[:16])
        if t.int == 0:
            continue
        first, last = struct.unpack_from("<QQ", e, 32)
        out.append(dict(type=t, guid=uuid.UUID(bytes_le=e[16:32]), first=first, last=last,
                        name=e[56:128].decode("utf-16-le").rstrip("\0")))
    return out


def c_first_lba(gpt, ents):
    """First LBA of the Windows volume: the largest Microsoft Basic Data partition."""
    best = None
    for p in partitions(gpt, ents):
        if p["type"] == BASIC_DATA and (best is None or p["last"] - p["first"] > best["last"] - best["first"]):
            best = p
    if best is None:
        raise NatDiskError("no Microsoft Basic Data partition")
    if best["first"] % 8:
        raise NatDiskError(f"C: starts at LBA {best['first']}, not on a 4 KiB boundary")
    return best["first"]


def layout(lo, hi, c_first):
    """The regions (first LBA, count, SSD byte) and the native disk's size in sectors."""
    t = hi - TAIL_BLOCKS
    if t <= lo:
        raise NatDiskError("the SSD partition is too small for a native disk")
    c_sectors = (t - lo) * (BLOCK // SECTOR)
    n = c_first + c_sectors + BACKUP_SECTORS
    head_blocks = c_first * SECTOR // BLOCK
    if head_blocks + BACKUP_SECTORS * SECTOR // BLOCK > TAIL_BLOCKS:
        raise NatDiskError("the partitions before C: do not fit the tail")
    regions = [
        (0, c_first, t * BLOCK),                                          # MBR, GPT, WinPE, ESP, MSR
        (c_first, c_sectors, lo * BLOCK),                                 # C: area
        (n - BACKUP_SECTORS, BACKUP_SECTORS, (t + head_blocks) * BLOCK),  # backup GPT
    ]
    return dict(tail=t, sectors=n, regions=regions, head_blocks=head_blocks, c_sectors=c_sectors)


def _last_usable(gpt, n):
    """The LBA before the backup entry array (n - 34 for the usual 128 entries of 128 bytes)."""
    return n - 2 - (gpt["n_ent"] * gpt["ent_size"] + SECTOR - 1) // SECTOR


def _crc_header(h):
    h = bytearray(h)
    h[16:20] = b"\0\0\0\0"
    struct.pack_into("<I", h, 16, zlib.crc32(bytes(h)) & 0xffffffff)
    return bytes(h)


def native_head(image_head, n):
    """The image's first MiB (MBR + primary GPT) for a disk of n sectors: same partitions, the backup header
    at the new end, the usable range up to it."""
    head = bytearray(image_head)
    gpt, ents = parse_gpt(bytes(head))
    h = bytearray(gpt["header"])
    # header: 24 MyLBA, 32 AlternateLBA, 40 FirstUsableLBA, 48 LastUsableLBA
    struct.pack_into("<Q", h, 32, n - 1)
    struct.pack_into("<Q", h, 48, _last_usable(gpt, n))
    head[SECTOR:SECTOR + len(h)] = _crc_header(h)
    # protective MBR: the 0xEE partition covers the disk (or as much as 32 bits can say)
    if head[510:512] == b"\x55\xaa" and head[446 + 4] == 0xEE:
        struct.pack_into("<I", head, 446 + 12, min(n - 1, 0xffffffff))
    return bytes(head), gpt, ents


def native_backup(gpt, ents, n):
    """The last BACKUP_SECTORS of the disk: zeros, the entry array at n - 33, the backup header at n - 1."""
    out = bytearray(BACKUP_SECTORS * SECTOR)
    ent_sectors = (len(ents) + SECTOR - 1) // SECTOR
    ent_lba = n - 1 - ent_sectors
    base = n - BACKUP_SECTORS
    out[(ent_lba - base) * SECTOR:(ent_lba - base) * SECTOR + len(ents)] = ents
    h = bytearray(gpt["header"])
    struct.pack_into("<QQ", h, 24, n - 1, 1)              # MyLBA, AlternateLBA
    struct.pack_into("<Q", h, 48, _last_usable(gpt, n))
    struct.pack_into("<Q", h, 72, ent_lba)                # PartitionEntryLBA
    out[(n - 1 - base) * SECTOR:(n - 1 - base) * SECTOR + len(h)] = _crc_header(h)
    return bytes(out)


def read_ssd(proxy, iface, buf, lba, blocks):
    if not proxy.nvme_read_blocks(1, lba, buf, blocks):
        raise NatDiskError(f"SSD read failed at block {lba}")
    return iface.readmem(buf, blocks * BLOCK)


def setup_tail(proxy, iface, buf, image_path, lo, hi, say=print):
    """Write the tail of the SSD partition from the Mac image: the partitions before C: and both GPTs, the
    primary GPT last, so an interrupted run leaves no native GPT and the next one starts over. C: must already be
    on the SSD (tools/ssd_copy_image.py). buf: a 4 KiB-aligned 1 MiB proxy buffer."""
    import errno
    import os
    import time
    chunk = 256 * BLOCK
    fd = os.open(image_path, os.O_RDONLY)
    try:
        image_head = os.pread(fd, chunk, 0)
        igpt, ients = parse_gpt(image_head)
        c_first = c_first_lba(igpt, ients)
        lay = layout(lo, hi, c_first)
        t, n = lay["tail"], lay["sectors"]
        if read_ssd(proxy, iface, buf, lo, 1)[3:11] != b"NTFS    ":
            raise NatDiskError("no NTFS volume at the start of the SSD partition (tools/ssd_copy_image.py)")
        head, _, _ = native_head(image_head, n)
        backup = native_backup(igpt, ients, n)
        head_bytes = c_first * SECTOR
        data = set()
        off = 0
        while off < head_bytes:
            try:
                d = os.lseek(fd, off, os.SEEK_DATA)
            except OSError as e:
                if e.errno == errno.ENXIO:
                    break
                raise
            if d >= head_bytes:
                break
            h = min(os.lseek(fd, d, os.SEEK_HOLE), head_bytes)
            data.update(range(d - d % chunk, h, chunk))
            off = h
        say(f"native disk: writing the partitions before C: ({head_bytes / 2**20:.0f} MiB, "
            f"{len(data)} MiB of data) and the GPTs to the SSD partition's last GiB")
        t0 = time.time()

        def put(lba, payload):
            if payload.count(0) == len(payload):
                ok = proxy.nvme_zero_blocks(1, lba, len(payload) // BLOCK)
            else:
                iface.writemem(buf, payload)
                ok = proxy.nvme_write_blocks(1, lba, buf, len(payload) // BLOCK)
            if not ok:
                raise NatDiskError(f"SSD write failed at block {lba}")

        proxy.nvme_zero_blocks(1, t, chunk // BLOCK)   # no valid primary GPT until the very end
        for off in range(chunk, head_bytes, chunk):
            nb = min(chunk, head_bytes - off)
            put(t + off // BLOCK, os.pread(fd, nb, off) if off in data else bytes(nb))
        put(t + lay["head_blocks"], backup)
        if not proxy.nvme_flush(1):
            raise NatDiskError("flush failed")
        put(t, head)
        if not proxy.nvme_flush(1):
            raise NatDiskError("flush failed")
        if read_ssd(proxy, iface, buf, t, chunk // BLOCK) != head:
            raise NatDiskError("the primary GPT did not read back")
        if read_ssd(proxy, iface, buf, t + lay["head_blocks"], len(backup) // BLOCK) != backup:
            raise NatDiskError("the backup GPT did not read back")
        say(f"native disk: tail written and read back in {time.time() - t0:.0f} s")
    finally:
        os.close(fd)


def serve_test_disk(proxy, utils, mib, log=None):
    """A blank RAM disk of `mib` MiB behind aura's NVMe controller, as a SECOND disk: host disk 0 stays the
    boot disk. For testing Windows' NVMe stack from a working boot (no 0x7B when something is wrong)."""
    def say(line):
        print(line, flush=True)
        if log is not None and hasattr(log, "write"):
            log.write(line + "\n")
            log.flush()

    size = mib << 20
    raw = utils.malloc(size + 0x4000)
    ram = (raw + 0x3fff) & ~0x3fff
    proxy.memset32(ram, 0, size)
    proxy.natdisk_reset()
    ok = proxy.natdisk_add(0, size // SECTOR, 0, ram) and proxy.natdisk_enable(size // SECTOR, boot=False)
    say(f"NVMe test disk: {mib} MiB of RAM at {ram:#x} {'enabled' if ok else 'REFUSED'} (a second disk)")
    return ok


def serve_native_disk(proxy, utils, iface, guid_text, log=None, image_path=None):
    """Give aura the native disk on the SSD partition with this unique GUID (set up by tools/natdisk_setup.py).
    Returns True when aura took it: the NVMe controller then appears at hv start, and the loader's PV disk is
    the same disk. On any failure nothing is configured (and the caller falls back)."""
    def say(line):
        print(line, flush=True)
        if log is not None and hasattr(log, "write"):
            log.write(line + "\n")
            log.flush()

    try:
        if not proxy.nvme_init():
            raise NatDiskError("nvme_init failed")
        if not proxy.nvme_set_fence(uuid.UUID(guid_text).bytes_le):
            raise NatDiskError(f"no Microsoft Basic Data partition with GUID {guid_text}")
        lo, hi = proxy.nvme_fence()
        raw = utils.malloc(256 * BLOCK + BLOCK)
        buf = (raw + BLOCK - 1) & ~(BLOCK - 1)
        t = hi - TAIL_BLOCKS
        try:
            gpt, ents = parse_gpt(read_ssd(proxy, iface, buf, t, 8))   # LBAs 0..63: MBR, header, entries
        except NatDiskError as exc:
            if not image_path:
                raise
            say(f"native disk: not set up on the SSD yet ({exc}); setting it up from {image_path}")
            setup_tail(proxy, iface, buf, image_path, lo, hi, say)
            gpt, ents = parse_gpt(read_ssd(proxy, iface, buf, t, 8))
        c_first = c_first_lba(gpt, ents)
        lay = layout(lo, hi, c_first)
        if gpt["alt"] != lay["sectors"] - 1:
            raise NatDiskError(f"the GPT on the SSD is for {gpt['alt'] + 1} sectors, not {lay['sectors']}: "
                               "run tools/natdisk_setup.py again")
        proxy.natdisk_reset()
        for first, count, ssd_byte in lay["regions"]:
            if not proxy.natdisk_add(first, count, ssd_byte, 0):
                raise NatDiskError(f"aura refused region {first}+{count} at SSD byte {ssd_byte:#x}")
        if not proxy.natdisk_enable(lay["sectors"]):
            raise NatDiskError("aura refused to enable the native disk")
        parts = ", ".join(f"{p['name'] or p['type']} {(p['last'] - p['first'] + 1) * SECTOR / 2**30:.2f} GiB"
                          for p in partitions(gpt, ents))
        say(f"Windows native disk: {lay['sectors'] * SECTOR / 1e9:.1f} GB, disk {gpt['disk_guid']} "
            f"({parts}); all of it on internal-SSD partition {guid_text}; NVMe at hv start")
        return True
    except Exception as exc:  # noqa: BLE001
        try:
            proxy.natdisk_reset()
        except Exception:  # noqa: BLE001
            pass
        say(f"Windows native disk NOT used ({exc})")
        return False
