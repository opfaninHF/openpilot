#!/usr/bin/env python3
# Usage: python3 check_rwd.py <file.rwd> [file2.rwd ...]

import struct
import sys

DECRYPT_LOOKUP = {144: 72, 218: 55, 255: 255, 164: 1, 195: 26, 99: 2, 28: 178, 205: 158, 125: 138, 45: 118, 222: 98, 142: 78, 62: 58, 243: 38, 163: 18, 83: 254, 3: 234, 172: 214, 92: 194, 12: 174, 189: 154, 109: 134, 29: 114, 206: 94, 126: 74, 46: 54, 227: 34, 147: 14, 113: 0, 67: 250, 236: 230, 156: 210, 76: 190, 252: 170, 173: 150, 93: 130, 13: 110, 148: 253, 120: 159, 199: 148, 198: 137, 77: 126, 23: 104, 73: 83, 203: 73, 78: 62, 123: 53, 254: 42, 43: 33, 90: 23, 161: 12, 10: 3, 132: 249, 191: 239, 226: 220, 197: 201, 248: 191, 117: 181, 34: 172, 37: 161, 88: 151, 141: 142, 8: 131, 134: 121, 185: 111, 54: 101, 190: 90, 57: 79, 128: 68, 139: 57, 14: 46, 138: 35, 131: 10, 100: 241, 1: 228, 146: 200, 133: 185, 168: 171, 104: 155, 40: 139, 251: 85, 94: 66, 91: 45, 103: 124, 55: 112, 231: 156, 80: 56, 224: 92, 102: 113, 96: 60, 98: 188, 97: 252, 140: 206, 122: 31, 232: 187, 16: 40, 202: 51, 26: 7, 239: 251, 5: 153, 219: 77, 119: 128, 21: 157, 238: 102, 180: 5, 217: 119, 30: 50, 7: 100, 32: 44, 183: 144, 50: 176, 110: 70, 157: 146, 2: 164, 44: 182, 145: 8, 58: 15, 27: 29, 64: 52, 9: 67, 31: 199, 179: 22, 42: 11, 193: 20, 211: 30, 129: 4, 241: 32, 74: 19, 178: 208, 247: 160, 112: 64, 242: 224, 114: 192, 165: 193, 0: 36, 59: 37, 196: 9, 154: 39, 75: 41, 72: 147, 249: 127, 162: 204, 130: 196, 229: 209, 182: 133, 48: 48, 86: 109, 240: 96, 137: 99, 151: 136, 209: 24, 108: 198, 181: 197, 212: 13, 244: 21, 11: 25, 118: 117, 228: 17, 214: 141, 52: 229, 160: 76, 115: 6, 106: 27, 56: 143, 25: 71, 36: 225, 194: 212, 208: 88, 187: 69, 171: 65, 153: 103, 38: 97, 207: 243, 82: 184, 184: 175, 188: 218, 213: 205, 121: 95, 15: 195, 81: 248, 24: 135, 70: 105, 150: 125, 174: 86, 158: 82, 220: 226, 201: 115, 71: 116, 51: 246, 177: 16, 176: 80, 22: 93, 39: 108, 159: 231, 223: 247, 186: 47, 169: 107, 245: 213, 235: 81, 192: 84, 124: 202, 175: 235, 84: 237, 79: 211, 234: 59, 143: 227, 237: 166, 33: 236, 253: 106, 65: 244, 111: 219, 200: 179, 101: 177, 17: 232, 20: 221, 166: 129, 60: 186, 61: 122, 167: 140, 204: 222, 87: 120, 41: 75, 135: 132, 136: 163, 49: 240, 250: 63, 107: 49, 170: 43, 18: 168, 221: 162, 35: 242, 225: 28, 149: 189, 85: 173, 152: 167, 95: 215, 53: 165, 89: 87, 66: 180, 6: 89, 47: 203, 210: 216, 215: 152, 233: 123, 116: 245, 127: 223, 19: 238, 69: 169, 105: 91, 4: 217, 216: 183, 68: 233, 63: 207, 155: 61, 246: 149, 230: 145}

# Every non-V850 image gets the same checks, whatever the vehicle: the firmware
# block ends with a 16-bit word sum at length - 0x80 and a negative word sum at
# length - 2 (each over all preceding words of the decrypted block).  The two
# locally-curated lengths (0x6c000 / 0x4c000) land on exactly these offsets, so
# this formula also validates images of any other length instead of passing
# them through unchecked.
SUM_TRAILER = 0x80
NEGATIVE_SUM_TRAILER = 2


def checksum_definitions(length):
    if length % 2 or length <= SUM_TRAILER:
        raise ValueError(f"firmware length 0x{length:x} is too short or odd for the checksum layout")
    return [(0, length - SUM_TRAILER, "sum"), (1, length - NEGATIVE_SUM_TRAILER, "negative-sum")]


# Odyssey THR-A020 and RDX TJB-A220 images also carry runtime ROM CRCs. While
# running, the EPS recomputes a CRC-32/BZIP2 over each region and compares it
# with the big-endian word at the slot; a stale word passes the two checksums
# above but faults the EPS a second or two after it starts steering. Both
# images put the app at flash 0xC000 with a 0x74000 block; regions and slots
# are (start, end, slot) flash addresses.
ROM_CRC_SOFTWARE_IDS = (b'39990-THR', b'39990-TJB')
ROM_CRC_START, ROM_CRC_LENGTH = 0xc000, 0x74000
ROM_CRC_REGIONS = ((0x40000, 0x4ff60, 0x4ff7c), (0x60000, 0x6ff60, 0x6ff7c))


def _crc32_bzip2_table():
    table = []
    for i in range(256):
        c = i << 24
        for _ in range(8):
            c = ((c << 1) ^ 0x04c11db7) & 0xffffffff if c & 0x80000000 else (c << 1) & 0xffffffff
        table.append(c)
    return table


CRC32_BZIP2_TABLE = _crc32_bzip2_table()


def crc32_bzip2(data):
    c = 0xffffffff
    for b in data:
        c = ((c << 8) & 0xffffffff) ^ CRC32_BZIP2_TABLE[((c >> 24) ^ b) & 0xff]
    return c ^ 0xffffffff


def rom_crc_regions(software_ids, block_start, block_length):
    """ROM CRC regions to check for this image, empty when it carries none.

    software_ids may be a sequence of HeaderValue objects or raw bytes.
    """
    ids = [v.value if hasattr(v, "value") else v for v in software_ids]
    if not any(i.startswith(prefix) for i in ids for prefix in ROM_CRC_SOFTWARE_IDS):
        return []
    if (block_start, block_length) != (ROM_CRC_START, ROM_CRC_LENGTH):
        raise ValueError(f"THR/TJB image must start at 0x{ROM_CRC_START:x} with length 0x{ROM_CRC_LENGTH:x}, "
                         f"got 0x{block_start:x}/0x{block_length:x}")
    return ROM_CRC_REGIONS


# Honda V850 (NEC) EPS images use a different decryption key and cumulative
# little-endian 32-bit checksums instead of the trailer word sums above.  The
# 39990-T6Z-A110 image is a catalog reference only: its checksum validation is
# offline-only and it is deliberately not flasher-supported.
PILOT_APP_ID = b'39990-TG7-A060\x00\x00'
T6Z_APP_IDS = (
    b'39990-T6Z-A110\x00\x00',
    b'39990-TG7-A040\x00\x00',
    b'39990-TG7-A030\x00\x00',
    b'39990-TG7-A020\x00\x00',
)
T6Z_SECRETS = (b'\x00\x11\x00\x12\x10\x20',) * 4
V850_APP_ID_GROUPS = ((PILOT_APP_ID,), T6Z_APP_IDS)
T6Z_REFERENCE_NOTICE = "".join((
    "T6Z checksum validation is offline/catalog-only; the current ",
    "eps-update.py and guided flash.py do not support flashing this image.",
))
PILOT_KEYS = b'\x01\x02\x03'
PILOT_FLASH_START = 0x10000
PILOT_CHECKSUM_ENDS = (0xa000, 0x1d000, 0x4ff00)
T6Z_HEADER_PROFILE = (
    (b'\x00',),
    (),
    (b'0',),  # tester address byte 0x30 -> UDS address 0x18DA30F1
    T6Z_APP_IDS,
    T6Z_SECRETS,
    (PILOT_KEYS,),
)
T6Z_IDENTITY_OFFSET = 0x3438


def validate_container(fw):
    """Check the headers the flasher reads; applies even with --skip-checksum."""
    headers = fw.file_headers
    if len(headers[2].values) != 1 or len(headers[2].values[0].value) != 1:
        raise ValueError("header 2 must hold exactly one 1-byte ECU address")
    ids, secrets = headers[3].values, headers[4].values
    if not ids or len(ids) != len(secrets):
        raise ValueError(f"header 3/4 mismatch: {len(ids)} software IDs, {len(secrets)} seed secrets")
    if any(len(s.value) != 6 for s in secrets):
        raise ValueError("seed secrets in header 4 must be 6 bytes")
    if len(fw.firmware_blocks) != 1:
        raise ValueError("exactly one firmware block is required")


def validate_firmware(fw):
    """Validate the container headers, firmware checksums and any THR/TJB ROM CRCs.

    The Honda V850 0x50000 layout accepts only the flasher-supported Pilot image;
    T6Z and other reference images are rejected here (catalog-only, offline).
    """
    validate_container(fw)
    block = fw.firmware_blocks[0]
    length = block["length"]
    encrypted = fw.firmware_encrypted[0]
    if len(encrypted) != length:
        raise ValueError("firmware length incorrect")

    if length == 0x50000:
        app_ids = [value.value for value in fw.file_headers[3].values]
        if app_ids != [PILOT_APP_ID] or bytes(fw.keys) != PILOT_KEYS or block["start"] != PILOT_FLASH_START:
            raise AssertionError("Unexpected 0x50000 firmware identity, layout, or encryption keys")
        k0, k1, k2 = PILOT_KEYS
        decrypted = bytes(((((b + k0) ^ k1) - k2) & 0xff) for b in encrypted)
        checksum = 0
        start = 0
        for off in PILOT_CHECKSUM_ENDS:
            checksum = (checksum + sum(struct.unpack('<I', decrypted[i:i+4])[0] for i in range(start, off, 4))) & 0xffffffff
            if checksum != 0:
                raise ValueError(f"firmware checksum failed: cumulative LE32 at 0x{off:x}")
            start = off
        print("  Firmware checksums: PASS")
        return

    definitions = checksum_definitions(length)
    decrypted = bytes(DECRYPT_LOOKUP[b] for b in encrypted)
    for func, offset, label in definitions:
        stored = struct.unpack('!H', decrypted[offset:offset + 2])[0]
        words = struct.unpack(f'!{offset // 2}H', decrypted[:offset])
        calculated = (sum(words) * (-1 if func else 1)) & 0xffff
        if stored != calculated:
            raise ValueError(f"firmware checksum failed: {label} at 0x{offset:x}")
        print(f"  Firmware {label} checksum: PASS")

    start = block["start"]
    for region_start, region_end, slot in rom_crc_regions(fw.file_headers[3].values, start, length):
        stored = struct.unpack('!I', decrypted[slot - start:slot - start + 4])[0]
        calculated = crc32_bzip2(decrypted[region_start - start:region_end - start])
        if stored != calculated:
            raise ValueError(f"ROM CRC failed: [0x{region_start:x},0x{region_end:x}) at 0x{slot:x} "
                             f"stores {stored:08x}, image gives {calculated:08x}")
        print(f"  ROM CRC at 0x{slot:x}: PASS")


def check(path):
    print(f"\n{'─'*60}")
    print(f"  {path}")
    print(f"{'─'*60}")

    try:
        with open(path, 'rb') as f:
            raw = f.read()
    except FileNotFoundError:
        print(f"  ERROR: file not found")
        return False

    print(f"  Size: {len(raw)} bytes (0x{len(raw):x})")

    # 1. File checksum (last 4 bytes, little-endian 32-bit)
    stored_fc  = struct.unpack('<L', raw[-4:])[0]
    calc_fc    = sum(raw[:-4]) & 0xFFFFFFFF
    file_ok    = stored_fc == calc_fc
    print(f"\n  [1] File checksum")
    print(f"      Stored:     0x{stored_fc:08x}")
    print(f"      Calculated: 0x{calc_fc:08x}  {'PASS ✓' if file_ok else 'FAIL ✗'}")

    # 2. Parse 0x5A header to locate firmware block
    if raw[0:1] != b'\x5a':
        print(f"\n  ERROR: not a 0x5A format RWD (got 0x{raw[0]:02x})")
        return False

    idx = 3
    headers = []
    for _ in range(6):
        cnt = raw[idx]; idx += 1
        values = []
        for _ in range(cnt):
            length = raw[idx]; idx += 1
            values.append(raw[idx:idx+length])
            idx += length
        headers.append(values)

    fw_start = struct.unpack('!I', raw[idx:idx+4])[0]; idx += 4
    fw_len   = struct.unpack('!I', raw[idx:idx+4])[0]; idx += 4
    print(f"\n  [2] Firmware block")
    print(f"      Flash address: 0x{fw_start:08x}   Length: 0x{fw_len:x} ({fw_len} bytes)")

    # 3. Decrypt
    enc = raw[idx:idx+fw_len]
    honda_v850 = fw_len == 0x50000
    t6z_reference = tuple(headers[3]) == T6Z_APP_IDS
    if honda_v850:
        if (tuple(headers[3]) not in V850_APP_ID_GROUPS or headers[5] != [PILOT_KEYS] or
                fw_start != PILOT_FLASH_START or idx + fw_len != len(raw) - 4):
            print("\n  ERROR: unexpected 0x50000 firmware identity, layout, or encryption keys")
            return False
        if t6z_reference and tuple(tuple(values) for values in headers) != T6Z_HEADER_PROFILE:
            print("\n  ERROR: unexpected T6Z header, CAN address, software secret, or encryption key")
            return False
        if t6z_reference:
            print(f"\n  NOTICE: {T6Z_REFERENCE_NOTICE}")
        k0, k1, k2 = PILOT_KEYS
        dec = bytes(((((b + k0) ^ k1) - k2) & 0xff) for b in enc)
        if t6z_reference:
            identity_end = T6Z_IDENTITY_OFFSET + len(T6Z_APP_IDS[0])
            if dec[T6Z_IDENTITY_OFFSET:identity_end] != T6Z_APP_IDS[0]:
                print("\n  ERROR: decrypted T6Z payload identity does not match 39990-T6Z-A110")
                return False
    else:
        try:
            dec = bytes(DECRYPT_LOOKUP[b] for b in enc)
        except KeyError as e:
            print(f"\n  ERROR: encrypted byte 0x{e.args[0]:02x} not in lookup table")
            return False

    # 4. Firmware checksums + any THR/TJB runtime ROM CRCs
    print(f"\n  [3] Firmware checksums")
    if honda_v850:
        all_fw_ok = True
        checksum = 0
        start = 0
        for off in PILOT_CHECKSUM_ENDS:
            words = (struct.unpack('<I', dec[i:i+4])[0] for i in range(start, off, 4))
            checksum = (checksum + sum(words)) & 0xffffffff
            ok = checksum == 0
            all_fw_ok = all_fw_ok and ok
            print(f"      0x{off:05x}  cumulative LE32  0x{checksum:08x}  {'PASS ✓' if ok else 'FAIL ✗'}")
            start = off
    else:
        try:
            cs_defs = checksum_definitions(fw_len)
        except ValueError as e:
            print(f"\n  ERROR: {e}")
            return False
        all_fw_ok = True
        for func_idx, off, label in cs_defs:
            stored = struct.unpack('!H', dec[off:off+2])[0]
            if func_idx == 0:
                calc = sum(struct.unpack('!H', dec[i:i+2])[0] for i in range(0, off, 2)) & 0xFFFF
            else:
                calc = sum(-struct.unpack('!H', dec[i:i+2])[0] for i in range(0, off, 2)) & 0xFFFF
            ok = stored == calc
            all_fw_ok = all_fw_ok and ok
            status = 'PASS ✓' if ok else f'FAIL ✗  (expected 0x{calc:04x})'
            print(f"      0x{off:05x}  {label:<14}  stored: 0x{stored:04x}  {status}")
        for region_start, region_end, slot in rom_crc_regions(headers[3], fw_start, fw_len):
            stored = struct.unpack('!I', dec[slot - fw_start:slot - fw_start + 4])[0]
            calculated = crc32_bzip2(dec[region_start - fw_start:region_end - fw_start])
            ok = stored == calculated
            all_fw_ok = all_fw_ok and ok
            status = 'PASS ✓' if ok else f'FAIL ✗  (expected 0x{calculated:08x})'
            print(f"      0x{slot:05x}  ROM CRC (CRC-32/BZIP2)  stored: 0x{stored:08x}  {status}")

    # 5. Summary
    overall = file_ok and all_fw_ok
    overall_label = 'ALL GOOD ✓' if overall else 'CHECKSUM FAILURE ✗'
    if overall and t6z_reference:
        overall_label += ' (OFFLINE ONLY; NOT FLASH APPROVAL)'
    print(f"\n  {'='*40}")
    print(f"  File checksum:     {'PASS ✓' if file_ok else 'FAIL ✗'}")
    print(f"  Firmware checksum: {'PASS ✓' if all_fw_ok else 'FAIL ✗'}")
    print(f"  Overall:           {overall_label}")

    return overall


if __name__ == '__main__':
    if len(sys.argv) < 2:
        print(f"Usage: python3 {sys.argv[0]} <file.rwd> [file2.rwd ...]")
        sys.exit(1)

    results = [(path, check(path)) for path in sys.argv[1:]]

    if len(results) > 1:
        print(f"\n{'─'*60}")
        print("  SUMMARY")
        print(f"{'─'*60}")
        for path, ok in results:
            print(f"  {'PASS ✓' if ok else 'FAIL ✗'}  {path}")

    sys.exit(0 if all(ok for _, ok in results) else 1)
