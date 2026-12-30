/**
 * Pico.Lab - SPI NOR Flash Programmer Web App
 * Inspired by pico-flash-programmer (single-channel hardware SPI over PicoLab HTTP).
 * Supports JEDEC ID + JESD216 SFDP decoding, Read/Write/Erase/Verify/Blank Check,
 * paginated Hex Viewer with inline sector patching, Status Registers (SR1-SR3),
 * Raw SPI command debugger, and a built-in Simulated W25Q128 Device mode.
 */
(function () {
    'use strict';

    const FLASH_CHUNK_SIZE = 4096;
    const HEX_PAGE_SIZE = 4096;
    const BLANK_CHUNK_SIZE = 65536;

    const MANUFACTURERS = {
        0x01: 'Infineon / Spansion',
        0x0B: 'XTX Technology',
        0x1C: 'EON Silicon',
        0x1F: 'Adesto / Renesas',
        0x20: 'Micron / ST / XMC',
        0x37: 'AMIC',
        0x5E: 'Zbit / XMC',
        0x68: 'Boya Micro',
        0x7F: 'ISSI / PMC',
        0x85: 'Puya Semiconductor',
        0x8C: 'ESMT',
        0x9D: 'ISSI',
        0xA1: 'Fudan Micro (FM)',
        0xBF: 'Microchip / SST',
        0xC2: 'Macronix (MXIC)',
        0xC8: 'GigaDevice',
        0xE0: 'Paragon / BergMicro',
        0xEF: 'Winbond',
        0xF8: 'Fidelix'
    };

    // Known JEDEC (mfr<<16 | type<<8 | cap) parts
    const KNOWN_CHIPS = {
        0xEF4014: { name: 'W25Q80DV / BL', size: 1 << 20 },
        0xEF4015: { name: 'W25Q16JV / DV', size: 2 << 20 },
        0xEF4016: { name: 'W25Q32JV / FV', size: 4 << 20 },
        0xEF4017: { name: 'W25Q64JV / FV', size: 8 << 20 },
        0xEF4018: { name: 'W25Q128JV / FV', size: 16 << 20 },
        0xEF4019: { name: 'W25Q256JV / FV', size: 32 << 20, addr4: true },
        0xEF4020: { name: 'W25Q512JV', size: 64 << 20, addr4: true },
        0xEF7015: { name: 'W25Q16JV-IM (DTR)', size: 2 << 20 },
        0xEF7016: { name: 'W25Q32JV-IM', size: 4 << 20 },
        0xEF7017: { name: 'W25Q64JV-IM', size: 8 << 20 },
        0xEF7018: { name: 'W25Q128JV-IM', size: 16 << 20 },
        0xEF7019: { name: 'W25Q256JV-IM', size: 32 << 20, addr4: true },
        0xEF6015: { name: 'W25Q16FW (1.8V)', size: 2 << 20 },
        0xEF6016: { name: 'W25Q32FW (1.8V)', size: 4 << 20 },
        0xEF6017: { name: 'W25Q64FW (1.8V)', size: 8 << 20 },
        0xEF6018: { name: 'W25Q128FW (1.8V)', size: 16 << 20 },
        0xC22014: { name: 'MX25L8006E', size: 1 << 20 },
        0xC22015: { name: 'MX25L1606E', size: 2 << 20 },
        0xC22016: { name: 'MX25L3233F', size: 4 << 20 },
        0xC22017: { name: 'MX25L6433F', size: 8 << 20 },
        0xC22018: { name: 'MX25L12835F', size: 16 << 20 },
        0xC22019: { name: 'MX25L25645G', size: 32 << 20, addr4: true },
        0xC22536: { name: 'MX25U3235F (1.8V)', size: 4 << 20 },
        0xC22537: { name: 'MX25U6435F (1.8V)', size: 8 << 20 },
        0xC22538: { name: 'MX25U12835F (1.8V)', size: 16 << 20 },
        0xC84014: { name: 'GD25Q80C', size: 1 << 20 },
        0xC84015: { name: 'GD25Q16C / E', size: 2 << 20 },
        0xC84016: { name: 'GD25Q32C / E', size: 4 << 20 },
        0xC84017: { name: 'GD25Q64C / E', size: 8 << 20 },
        0xC84018: { name: 'GD25Q128C / E', size: 16 << 20 },
        0xC84019: { name: 'GD25Q256D', size: 32 << 20, addr4: true },
        0xC86016: { name: 'GD25LQ32 (1.8V)', size: 4 << 20 },
        0xC86017: { name: 'GD25LQ64 (1.8V)', size: 8 << 20 },
        0xC86018: { name: 'GD25LQ128 (1.8V)', size: 16 << 20 },
        0x9D6016: { name: 'IS25LP032D', size: 4 << 20 },
        0x9D6017: { name: 'IS25LP064A', size: 8 << 20 },
        0x9D6018: { name: 'IS25LP128F', size: 16 << 20 },
        0x9D6019: { name: 'IS25LP256D', size: 32 << 20, addr4: true },
        0x20BA17: { name: 'MT25QL64A / N25Q064A', size: 8 << 20 },
        0x20BA18: { name: 'MT25QL128A / N25Q128A', size: 16 << 20 },
        0x20BA19: { name: 'MT25QL256A / N25Q256A', size: 32 << 20, addr4: true },
        0x20BB18: { name: 'MT25QU128A (1.8V)', size: 16 << 20 },
        0x207017: { name: 'XM25QH64A', size: 8 << 20 },
        0x207018: { name: 'XM25QH128A', size: 16 << 20 },
        0x010216: { name: 'S25FL064P', size: 8 << 20 },
        0x012018: { name: 'S25FL128S', size: 16 << 20 },
        0x010219: { name: 'S25FL256S', size: 32 << 20, addr4: true },
        0x016017: { name: 'S25FL064L', size: 8 << 20 },
        0x016018: { name: 'S25FL128L', size: 16 << 20 },
        0x016019: { name: 'S25FL256L', size: 32 << 20, addr4: true },
        0x856014: { name: 'P25Q80H', size: 1 << 20 },
        0x856015: { name: 'P25Q16H', size: 2 << 20 },
        0x856016: { name: 'P25Q32H', size: 4 << 20 },
        0x856017: { name: 'P25Q64H', size: 8 << 20 },
        0x1F8501: { name: 'AT25SF081', size: 1 << 20 },
        0x1F8601: { name: 'AT25SF161', size: 2 << 20 },
        0x1F8701: { name: 'AT25SF321', size: 4 << 20 },
        0xBF2641: { name: 'SST26VF016B', size: 2 << 20 },
        0xBF2642: { name: 'SST26VF032B', size: 4 << 20 },
        0xBF2643: { name: 'SST26VF064B', size: 8 << 20 },
        0x1C7016: { name: 'EN25QH32A', size: 4 << 20 },
        0x1C7017: { name: 'EN25QH64A', size: 8 << 20 },
        0x1C7018: { name: 'EN25QH128A', size: 16 << 20 }
    };

    const SR_BIT_DEFS = [
        { reg: 1, name: 'SR1 (0x05)', bits: ['SRP0', 'SEC', 'TB', 'BP2', 'BP1', 'BP0', 'WEL', 'BUSY'], roMask: 0x03 },
        { reg: 2, name: 'SR2 (0x35)', bits: ['SUS', 'CMP', 'LB3', 'LB2', 'LB1', 'R', 'QE', 'SRP1'], roMask: 0x80 },
        { reg: 3, name: 'SR3 (0x15)', bits: ['HOLD', 'DRV1', 'DRV0', 'R', 'R', 'WPS', 'ADP', 'ADS'], roMask: 0x01 }
    ];

    // Precompute CRC-32 table
    const CRC32_TABLE = new Uint32Array(256);
    for (let i = 0; i < 256; i++) {
        let c = i;
        for (let b = 0; b < 8; b++) c = (c & 1) ? (0xEDB88320 ^ (c >>> 1)) : (c >>> 1);
        CRC32_TABLE[i] = c >>> 0;
    }

    function computeCrc32(bytes) {
        let crc = 0xFFFFFFFF;
        for (let i = 0; i < bytes.length; i++) {
            crc = CRC32_TABLE[(crc ^ bytes[i]) & 0xFF] ^ (crc >>> 8);
        }
        return ((crc ^ 0xFFFFFFFF) >>> 0).toString(16).toUpperCase().padStart(8, '0');
    }

    function hexToBytes(str) {
        const clean = (str || '').replace(/[^0-9A-Fa-f]/g, '');
        if (clean.length % 2 !== 0) return null;
        const out = new Uint8Array(clean.length / 2);
        for (let i = 0; i < out.length; i++) {
            out[i] = parseInt(clean.slice(i * 2, i * 2 + 2), 16);
        }
        return out;
    }

    function bytesToHex(bytes, sep = '') {
        let s = '';
        for (let i = 0; i < bytes.length; i++) {
            if (i > 0 && sep) s += sep;
            s += bytes[i].toString(16).toUpperCase().padStart(2, '0');
        }
        return s;
    }

    function formatSize(bytes) {
        if (!Number.isFinite(bytes) || bytes <= 0) return 'Unknown';
        if (bytes >= 1048576) {
            const mib = bytes / 1048576;
            const mbit = (bytes * 8) / 1048576;
            return `${Number.isInteger(mib) ? mib : mib.toFixed(2)} MiB (${Number.isInteger(mbit) ? mbit : mbit.toFixed(0)} Mbit)`;
        }
        if (bytes >= 1024) return `${(bytes / 1024).toFixed(0)} KiB`;
        return `${bytes} B`;
    }

    function fmtHexAddr(addr, width = 6) {
        return '0x' + (addr >>> 0).toString(16).toUpperCase().padStart(width, '0');
    }

    function parseAddress(str, fallback = 0) {
        const t = (str || '').trim();
        if (!t) return fallback;
        const v = /^0x/i.test(t) ? parseInt(t, 16) : (/^[0-9a-fA-F]+$/.test(t) && /[a-fA-F]/.test(t) ? parseInt(t, 16) : parseInt(t, 10));
        return Number.isFinite(v) && v >= 0 ? (v >>> 0) : fallback;
    }

    function parseSfdp(rawBytes) {
        if (!rawBytes || rawBytes.length < 16) return null;
        if (rawBytes[0] !== 0x53 || rawBytes[1] !== 0x46 || rawBytes[2] !== 0x44 || rawBytes[3] !== 0x50) {
            return null;
        }
        const minor = rawBytes[4];
        const major = rawBytes[5];
        const nph = rawBytes[6] + 1;
        const accessProto = rawBytes[7];

        const headers = [];
        let bfpt = null;

        for (let i = 0; i < nph && (8 + i * 8 + 8) <= rawBytes.length; i++) {
            const off = 8 + i * 8;
            const idLsb = rawBytes[off];
            const hMinor = rawBytes[off + 1];
            const hMajor = rawBytes[off + 2];
            const lenDw = rawBytes[off + 3];
            const ptr = rawBytes[off + 4] | (rawBytes[off + 5] << 8) | (rawBytes[off + 6] << 16);
            const idMsb = rawBytes[off + 7];
            const paramId = (idMsb << 8) | idLsb;
            headers.push({
                index: i,
                id: paramId,
                idHex: '0x' + paramId.toString(16).toUpperCase().padStart(4, '0'),
                rev: `${hMajor}.${hMinor}`,
                lenDwords: lenDw,
                ptr
            });

            if (paramId === 0xFF00 && ptr + lenDw * 4 <= rawBytes.length) {
                const dw = [];
                for (let d = 0; d < lenDw; d++) {
                    const p = ptr + d * 4;
                    dw.push((rawBytes[p] | (rawBytes[p + 1] << 8) | (rawBytes[p + 2] << 16) | (rawBytes[p + 3] << 24)) >>> 0);
                }

                // DW1: erase granularity, write granularity, 4K opcode, addressing
                const dw1 = dw[0] || 0;
                const erase4kOpcode = (dw1 >>> 8) & 0xFF;
                const addrBitsCode = (dw1 >>> 17) & 0x03;
                const addrModes = ['3-Byte only', '3-Byte or 4-Byte', '4-Byte only', 'Reserved'];
                const fastRead112 = !!(dw1 & (1 << 16));
                const fastRead114 = !!(dw1 & (1 << 22));
                const fastRead144 = !!(dw1 & (1 << 21));
                const fastRead122 = !!(dw1 & (1 << 20));
                const dtrSupport = !!(dw1 & (1 << 19));

                // DW2: density
                const dw2 = dw[1] || 0;
                let densityBits;
                if (dw2 & 0x80000000) {
                    densityBits = Math.pow(2, dw2 & 0x7FFFFFFF);
                } else {
                    densityBits = dw2 + 1;
                }
                const densityBytes = Math.floor(densityBits / 8);

                // DW8 & DW9: Erase types 1..4
                const eraseTypes = [];
                const dw8 = dw[7] || 0;
                const dw9 = dw[8] || 0;
                const pairs = [
                    [dw8 & 0xFF, (dw8 >>> 8) & 0xFF],
                    [(dw8 >>> 16) & 0xFF, (dw8 >>> 24) & 0xFF],
                    [dw9 & 0xFF, (dw9 >>> 8) & 0xFF],
                    [(dw9 >>> 16) & 0xFF, (dw9 >>> 24) & 0xFF]
                ];
                pairs.forEach(([szExp, op], idx) => {
                    if (szExp > 0 && szExp < 31 && op !== 0 && op !== 0xFF) {
                        eraseTypes.push({
                            index: idx + 1,
                            size: 1 << szExp,
                            opcode: '0x' + op.toString(16).toUpperCase().padStart(2, '0')
                        });
                    }
                });

                // DW11 (JESD216A+): Page size
                let pageSize = 256;
                if (dw.length >= 11) {
                    const pExp = (dw[10] >>> 4) & 0x0F;
                    if (pExp >= 4 && pExp <= 12) pageSize = 1 << pExp;
                }

                bfpt = {
                    rev: `${hMajor}.${hMinor}`,
                    densityBytes,
                    pageSize,
                    addrMode: addrModes[addrBitsCode],
                    addr4Supported: addrBitsCode === 1 || addrBitsCode === 2,
                    erase4kOpcode: erase4kOpcode !== 0xFF ? ('0x' + erase4kOpcode.toString(16).toUpperCase().padStart(2, '0')) : 'None',
                    eraseTypes,
                    fastRead: [
                        fastRead112 ? '1-1-2' : null,
                        fastRead122 ? '1-2-2' : null,
                        fastRead114 ? '1-1-4' : null,
                        fastRead144 ? '1-4-4' : null,
                        dtrSupport ? 'DTR' : null
                    ].filter(Boolean).join(', ') || '1-1-1'
                };
            }
        }

        return {
            rev: `${major}.${minor}`,
            nph,
            accessProto: '0x' + accessProto.toString(16).toUpperCase().padStart(2, '0'),
            headers,
            bfpt
        };
    }

    function decodeChipIdentity(idRes, sfdpParsed) {
        const mfr = idRes.mfr & 0xFF;
        const type = idRes.type & 0xFF;
        const cap = idRes.cap & 0xFF;
        const key = (mfr << 16) | (type << 8) | cap;
        const known = KNOWN_CHIPS[key];
        const mfrName = MANUFACTURERS[mfr] || `Unknown (0x${mfr.toString(16).toUpperCase().padStart(2, '0')})`;

        let size = 0;
        let source = 'JEDEC';
        if (sfdpParsed && sfdpParsed.bfpt && sfdpParsed.bfpt.densityBytes >= 4096) {
            size = sfdpParsed.bfpt.densityBytes;
            source = 'SFDP';
        } else if (known && known.size) {
            size = known.size;
            source = 'Database';
        } else if (cap >= 0x10 && cap <= 0x22) {
            size = Math.pow(2, cap);
            source = 'JEDEC Cap';
        }

        const pageSize = (sfdpParsed && sfdpParsed.bfpt && sfdpParsed.bfpt.pageSize) ? sfdpParsed.bfpt.pageSize : 256;
        const addr4 = size > (16 << 20) || (known && !!known.addr4);
        const model = known ? known.name : `Generic ${formatSize(size).split(' ')[0]} NOR`;

        return {
            detected: !!idRes.detected,
            mfr,
            type,
            cap,
            mfrName,
            model,
            jedec: idRes.jedec || '000000',
            rems: idRes.rems || '0000',
            esig: idRes.esig || 0,
            uid: idRes.uid || '0000000000000000',
            size,
            sizeSource: source,
            pageSize,
            addr4,
            sr1: idRes.sr1 || 0,
            sr2: idRes.sr2 || 0,
            sr3: idRes.sr3 || 0
        };
    }

    // Built-in multi-channel virtual SPI flash simulator:
    // CH0 = Winbond W25Q128JV (16 MiB), CH1 = Macronix MX25L8006E (1 MiB), CH2/CH3 = empty
    function createSimChip(spec) {
        if (!spec) return null;
        const SIZE = spec.size;
        const pages = new Map();
        let sr1 = spec.sr1 || 0x00, sr2 = spec.sr2 || 0x00, sr3 = spec.sr3 || 0x00;

        const s0 = new Uint8Array(4096).fill(0xFF);
        const banner = new TextEncoder().encode(spec.banner);
        s0.set(spec.magic, 0);
        s0.set(banner, 0x20);
        for (let i = 0; i < 128; i++) s0[0x100 + i] = (i + spec.seed) & 0xFF;
        pages.set(0, s0);

        const sfdp = new Uint8Array(256).fill(0xFF);
        if (spec.sfdpDw) {
            sfdp.set([0x53, 0x46, 0x44, 0x50, 0x06, 0x01, 0x00, 0xFF], 0);
            sfdp.set([0x00, 0x06, 0x01, spec.sfdpDw.length, 0x80, 0x00, 0x00, 0xFF], 8);
            spec.sfdpDw.forEach((dw, idx) => {
                const p = 0x80 + idx * 4;
                sfdp[p] = dw & 0xFF;
                sfdp[p + 1] = (dw >>> 8) & 0xFF;
                sfdp[p + 2] = (dw >>> 16) & 0xFF;
                sfdp[p + 3] = (dw >>> 24) & 0xFF;
            });
        }

        function read(addr, len) {
            const out = new Uint8Array(len).fill(0xFF);
            for (let i = 0; i < len; i++) {
                const a = (addr + i) % SIZE;
                const sec = pages.get(a >>> 12);
                if (sec) out[i] = sec[a & 0xFFF];
            }
            return out;
        }

        function write(addr, data) {
            for (let i = 0; i < data.length; i++) {
                const a = (addr + i) % SIZE;
                const idx = a >>> 12;
                let sec = pages.get(idx);
                if (!sec) {
                    sec = new Uint8Array(4096).fill(0xFF);
                    pages.set(idx, sec);
                }
                sec[a & 0xFFF] &= data[i];
            }
        }

        function erase(type, addr) {
            if (type === 'chip') {
                pages.clear();
                return;
            }
            const span = type === 'block64' ? 65536 : (type === 'block32' ? 32768 : 4096);
            const base = addr & ~(span - 1);
            for (let a = base; a < base + span; a += 4096) pages.delete(a >>> 12);
        }

        return {
            spec,
            sfdp,
            get sr1() { return sr1; },
            set sr1(v) { sr1 = v; },
            get sr2() { return sr2; },
            set sr2(v) { sr2 = v; },
            get sr3() { return sr3; },
            set sr3(v) { sr3 = v; },
            read,
            write,
            erase
        };
    }

    function createSimulatedFlash(getCh) {
        const chCfgs = [
            { ch: 0, cs_idx: -1, cs_gpio: 1, baud: 4000000, mode: 0 },
            { ch: 1, cs_idx: 0, cs_gpio: 14, baud: 4000000, mode: 0 },
            { ch: 2, cs_idx: 1, cs_gpio: 11, baud: 4000000, mode: 0 },
            { ch: 3, cs_idx: 2, cs_gpio: 12, baud: 4000000, mode: 0 }
        ];
        const chips = [
            createSimChip({
                mfr: 0xEF, type: 0x40, cap: 0x18, jedec: 'EF4018000000', rems: 'EF17', esig: 0x17,
                uid: 'E6605838834B2E29', size: 16 * 1024 * 1024, sr1: 0x00, sr2: 0x02, sr3: 0x60,
                magic: [0x7F, 0x45, 0x4C, 0x46, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0xDE, 0xAD, 0xBE, 0xEF],
                banner: 'PICOLAB-SIM-CH0-W25Q128JV\x00Demo SPI NOR Flash 16MiB\x00',
                seed: 0,
                sfdpDw: [
                    0xFFF120E5, 0x07FFFFFF, 0x6B08EB44, 0xBB043B08,
                    0xFFFFFFFE, 0x0000FFFF, 0xEB40FFFF, 0x520F200C,
                    0x0000D810, 0x244A2400, 0xC9018281, 0x00000000,
                    0x00000000, 0x00000000, 0x00000000, 0x00000000
                ]
            }),
            createSimChip({
                mfr: 0xC2, type: 0x20, cap: 0x14, jedec: 'C22014000000', rems: 'C213', esig: 0x13,
                uid: '0011223344556677', size: 1 * 1024 * 1024, sr1: 0x00, sr2: 0x00, sr3: 0x00,
                magic: [0xAA, 0x55, 0x01, 0x00, 0x4D, 0x58, 0x32, 0x35, 0x4C, 0x38, 0x30, 0x30, 0x36, 0x45, 0x00, 0x00],
                banner: 'PICOLAB-SIM-CH1-MX25L8006E\x00Secondary 1MiB Flash\x00',
                seed: 0x40,
                sfdpDw: [
                    0xFFF120E5, 0x007FFFFF, 0x00000000, 0x00003B08,
                    0xFFFFFFFE, 0x0000FFFF, 0x0000FFFF, 0x520F200C,
                    0x0000D810, 0x00000000, 0x00000080, 0x00000000
                ]
            }),
            null,
            null
        ];

        const curCh = () => {
            const c = getCh ? getCh() : 0;
            return (c >= 0 && c < chips.length) ? c : 0;
        };
        const curChip = () => chips[curCh()];

        return {
            async info() {
                return { ok: true, sck: 2, mosi: 3, miso: 0, default_cs: 1, active_ch: curCh(), num_ch: 4, max_chunk: 4096, channels: chCfgs };
            },
            async setup(baud, mode, cs) {
                const ch = curCh();
                chCfgs[ch].baud = baud;
                chCfgs[ch].mode = mode;
                chCfgs[ch].cs_idx = cs;
                return { ok: true, ch, baud, actual_baud: baud, mode, cs_idx: cs, cs_gpio: chCfgs[ch].cs_gpio };
            },
            async id() {
                const ch = curCh();
                const dev = curChip();
                if (!dev) {
                    return {
                        ok: true, ch, detected: false, mfr: 0xFF, type: 0xFF, cap: 0xFF,
                        jedec: 'FFFFFFFFFFFF', rems: 'FFFF', esig: 0xFF, uid: 'FFFFFFFFFFFFFFFF',
                        sr1: 0xFF, sr2: 0xFF, sr3: 0xFF, baud: chCfgs[ch].baud, cs_gpio: chCfgs[ch].cs_gpio
                    };
                }
                const s = dev.spec;
                return {
                    ok: true, ch, detected: true, mfr: s.mfr, type: s.type, cap: s.cap,
                    jedec: s.jedec, rems: s.rems, esig: s.esig, uid: s.uid,
                    sr1: dev.sr1, sr2: dev.sr2, sr3: dev.sr3, baud: chCfgs[ch].baud, cs_gpio: chCfgs[ch].cs_gpio
                };
            },
            async sfdp() {
                const dev = curChip();
                if (!dev) return { ok: true, valid: false, addr: 0, len: 256, data: 'FF'.repeat(256) };
                return { ok: true, valid: true, addr: 0, len: dev.sfdp.length, data: bytesToHex(dev.sfdp) };
            },
            async sr() {
                const dev = curChip();
                if (!dev) return { ok: true, sr1: 0xFF, sr2: 0xFF, sr3: 0xFF, busy: false, wel: false };
                return { ok: true, sr1: dev.sr1, sr2: dev.sr2, sr3: dev.sr3, busy: false, wel: !!(dev.sr1 & 2) };
            },
            async srWrite(reg, val) {
                const dev = curChip();
                if (!dev) return { ok: false, err: 'no chip on channel' };
                if (reg === 1) dev.sr1 = val & 0xFC;
                if (reg === 2) dev.sr2 = val & 0x7F;
                if (reg === 3) dev.sr3 = val & 0xFE;
                return { ok: true, sr1: dev.sr1, sr2: dev.sr2, sr3: dev.sr3 };
            },
            async unlock() {
                const dev = curChip();
                if (!dev) return { ok: false, err: 'no chip on channel' };
                dev.sr1 &= ~0x7C;
                return { ok: true, sr1: dev.sr1, sr2: dev.sr2, sr3: dev.sr3 };
            },
            async reset() {
                return { ok: true, msg: `CH${curCh()} simulated reset ok` };
            },
            async read(addr, len) {
                const dev = curChip();
                return dev ? dev.read(addr, len) : new Uint8Array(len).fill(0xFF);
            },
            async write(addr, bytes, opts) {
                const dev = curChip();
                if (!dev) return { ok: false, err: 'no chip on channel' };
                if (opts && opts.erase) dev.erase('sector', addr);
                dev.write(addr, bytes);
                return { ok: true, addr, written: bytes.length, pages: Math.ceil(bytes.length / 256) };
            },
            async verify(addr, bytes) {
                const dev = curChip();
                const actual = dev ? dev.read(addr, bytes.length) : new Uint8Array(bytes.length).fill(0xFF);
                for (let i = 0; i < bytes.length; i++) {
                    if (actual[i] !== bytes[i]) {
                        return { ok: true, match: false, checked: bytes.length, diff_addr: addr + i, expected: bytes[i], actual: actual[i] };
                    }
                }
                return { ok: true, match: true, checked: bytes.length, diff_addr: 0, expected: 0, actual: 0 };
            },
            async erase(type, addr) {
                const dev = curChip();
                if (!dev) return { ok: false, err: 'no chip on channel' };
                dev.erase(type, addr);
                return { ok: true, started: true, type, addr, busy: false };
            },
            async blank(addr, len) {
                const dev = curChip();
                const chunk = dev ? dev.read(addr, len) : new Uint8Array(len).fill(0xFF);
                for (let i = 0; i < chunk.length; i++) {
                    if (chunk[i] !== 0xFF) {
                        return { ok: true, blank: false, scanned: i + 1, first_addr: addr + i, value: chunk[i] };
                    }
                }
                return { ok: true, blank: true, scanned: len, first_addr: 0, value: 0xFF };
            },
            async crc32(addr, len) {
                const dev = curChip();
                const chunk = dev ? dev.read(addr, len) : new Uint8Array(len).fill(0xFF);
                return { ok: true, addr, len, crc32: computeCrc32(chunk) };
            },
            async xfer(txHex, rlen) {
                const dev = curChip();
                const tx = hexToBytes(txHex) || new Uint8Array(0);
                const rx = new Uint8Array(rlen).fill(0xFF);
                if (dev && tx.length > 0) {
                    if (tx[0] === 0x9F) rx.set([dev.spec.mfr, dev.spec.type, dev.spec.cap].slice(0, rlen));
                    else if (tx[0] === 0x05 && rlen > 0) rx[0] = dev.sr1;
                    else if (tx[0] === 0x35 && rlen > 0) rx[0] = dev.sr2;
                    else if (tx[0] === 0x15 && rlen > 0) rx[0] = dev.sr3;
                    else if (tx.length >= 4 && tx[0] === 0x03) {
                        const a = (tx[1] << 16) | (tx[2] << 8) | tx[3];
                        rx.set(dev.read(a, rlen));
                    }
                }
                return { ok: true, tx_len: tx.length, rx_len: rlen, rx: bytesToHex(rx) };
            }
        };
    }

    function createHwTransport(getCh) {
        const chParam = () => `ch=${getCh ? getCh() : 0}`;
        async function getJson(url, signal) {
            const resp = await fetch(url, { cache: 'no-store', signal });
            if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
            return resp.json();
        }
        return {
            info: () => getJson('/flash?action=info'),
            setup: (baud, mode, cs) => getJson(`/flash?action=setup&${chParam()}&baud=${baud}&mode=${mode}&cs=${cs}`),
            id: () => getJson(`/flash?action=id&${chParam()}`),
            sfdp: () => getJson(`/flash?action=sfdp&${chParam()}&addr=0&len=256`),
            sr: (signal) => getJson(`/flash?action=sr&${chParam()}`, signal),
            srWrite: (reg, val, vol) => getJson(`/flash?action=sr_write&${chParam()}&reg=${reg}&val=${val}&volatile=${vol ? 1 : 0}`),
            unlock: () => getJson(`/flash?action=unlock&${chParam()}`),
            reset: () => getJson(`/flash?action=reset&${chParam()}`),
            async read(addr, len, addr4, signal) {
                const resp = await fetch(`/flash?action=read&${chParam()}&addr=${addr >>> 0}&len=${len}&addr4=${addr4 ? 1 : 0}`, { cache: 'no-store', signal });
                if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
                return new Uint8Array(await resp.arrayBuffer());
            },
            async write(addr, bytes, opts, signal) {
                const page = (opts && opts.page) || 256;
                const addr4 = (opts && opts.addr4) ? 1 : 0;
                const erase = (opts && opts.erase) ? 1 : 0;
                const resp = await fetch(`/flash_write?${chParam()}&addr=0x${(addr >>> 0).toString(16)}&page=${page}&addr4=${addr4}&erase=${erase}`, {
                    method: 'POST',
                    headers: { 'Content-Type': 'application/octet-stream' },
                    body: bytes,
                    signal
                });
                if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
                return resp.json();
            },
            async verify(addr, bytes, addr4, signal) {
                const resp = await fetch(`/flash_verify?${chParam()}&addr=0x${(addr >>> 0).toString(16)}&addr4=${addr4 ? 1 : 0}`, {
                    method: 'POST',
                    headers: { 'Content-Type': 'application/octet-stream' },
                    body: bytes,
                    signal
                });
                if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
                return resp.json();
            },
            erase: (type, addr, addr4, signal) =>
                getJson(`/flash?action=erase&${chParam()}&type=${encodeURIComponent(type)}&addr=${addr >>> 0}&addr4=${addr4 ? 1 : 0}`, signal),
            blank: (addr, len, addr4, signal) =>
                getJson(`/flash?action=blank&${chParam()}&addr=${addr >>> 0}&len=${len}&addr4=${addr4 ? 1 : 0}`, signal),
            crc32: (addr, len, addr4, signal) =>
                getJson(`/flash?action=crc32&${chParam()}&addr=${addr >>> 0}&len=${len}&addr4=${addr4 ? 1 : 0}`, signal),
            xfer: (txHex, rlen) =>
                getJson(`/flash?action=xfer&${chParam()}&tx=${encodeURIComponent(txHex)}&rlen=${rlen}`)
        };
    }

    function downloadBlob(blob, filename) {
        const url = URL.createObjectURL(blob);
        const a = document.createElement('a');
        a.href = url;
        a.download = filename;
        document.body.appendChild(a);
        a.click();
        document.body.removeChild(a);
        setTimeout(() => URL.revokeObjectURL(url), 1000);
    }

    function toIntelHex(bytes, baseAddr = 0) {
        const lines = [];
        let lastExt = -1;
        for (let off = 0; off < bytes.length; off += 16) {
            const addr = (baseAddr + off) >>> 0;
            const ext = (addr >>> 16) & 0xFFFF;
            if (ext !== lastExt) {
                lastExt = ext;
                const rec = [0x02, 0x00, 0x00, 0x04, (ext >>> 8) & 0xFF, ext & 0xFF];
                const csum = ((~rec.reduce((a, b) => a + b, 0) + 1) & 0xFF);
                lines.push(':' + rec.map(b => b.toString(16).toUpperCase().padStart(2, '0')).join('') + csum.toString(16).toUpperCase().padStart(2, '0'));
            }
            const len = Math.min(16, bytes.length - off);
            const lo = addr & 0xFFFF;
            const rec = [len, (lo >>> 8) & 0xFF, lo & 0xFF, 0x00];
            for (let j = 0; j < len; j++) rec.push(bytes[off + j]);
            const csum = ((~rec.reduce((a, b) => a + b, 0) + 1) & 0xFF);
            lines.push(':' + rec.map(b => b.toString(16).toUpperCase().padStart(2, '0')).join('') + csum.toString(16).toUpperCase().padStart(2, '0'));
        }
        lines.push(':00000001FF');
        return lines.join('\r\n') + '\r\n';
    }

    function sleep(ms) {
        return new Promise(resolve => setTimeout(resolve, ms));
    }

    // Main WinBox App Initializer
    function initFlashProgrammer(containerDOM) {
        let activeCh = 0;
        const hw = createHwTransport(() => activeCh);
        const sim = createSimulatedFlash(() => activeCh);
        let simMode = (window.location.protocol === 'file:' || window.location.hostname === 'localhost' || window.location.hostname === '127.0.0.1');
        let activeAbort = null;
        let isBusy = false;

        let hwPinInfo = { sck: 2, mosi: 3, miso: 0, default_cs: 1 };
        const defaultCsPerCh = [-1, 0, 1, 2];
        const chStates = [0, 1, 2, 3].map(i => ({
            baud: 4000000,
            mode: 0,
            cs: defaultCsPerCh[i],
            chip: null,
            sfdpRaw: null,
            sfdpParsed: null,
            srValues: [0, 0, 0],
            overrideSize: '0',
            overridePage: '0',
            addr4: false
        }));

        let chip = null;
        let sfdpRaw = null;
        let sfdpParsed = null;
        let srValues = [0, 0, 0];

        // Loaded or dumped binary buffer
        let localBuffer = null;
        let localBufferName = '';
        let localBufferBaseAddr = 0;

        // Hex Viewer state
        let hexSource = 'chip'; // 'chip' | 'buffer'
        let hexPageAddr = 0;
        let hexPageBytes = null;
        let hexEditedMap = new Map(); // offsetInPage -> newByte
        let hexDiffAddr = -1;
        let hexSelectedOffset = -1;

        const $ = (sel) => containerDOM.querySelector(sel);
        const $$ = (sel) => containerDOM.querySelectorAll(sel);

        const transport = () => (simMode ? sim : hw);

        // UI elements
        const chBtns = $$('.flash-ch-btn');
        const btnProbe = $('.flash-btn-probe');
        const selBaud = $('.flash-baud');
        const selMode = $('.flash-spi-mode');
        const selCs = $('.flash-cs-pin');
        const btnSim = $('.flash-btn-sim');
        const chipBadge = $('.flash-chip-badge');
        const pinHint = $('.flash-pin-hint');

        const tabBtns = $$('.flash-tab-btn');
        const tabPanels = $$('.flash-tab-panel');

        // Overview elements
        const elMfr = $('.fp-mfr');
        const elModel = $('.fp-model');
        const elJedec = $('.fp-jedec');
        const elCapacity = $('.fp-capacity');
        const elGeometry = $('.fp-geometry');
        const elUid = $('.fp-uid');
        const elSfdpBadge = $('.fp-sfdp-badge');
        const elProtBadge = $('.fp-prot-badge');

        const selOverrideSize = $('.fp-override-size');
        const selOverridePage = $('.fp-override-page');
        const chkAddr4 = $('.fp-addr4');

        const selRangeMode = $('.fp-range-mode');
        const inpStartAddr = $('.fp-start-addr');
        const inpLength = $('.fp-length');
        const fileInput = $('.fp-file-input');
        const dropZone = $('.fp-drop-zone');
        const fileInfoEl = $('.fp-file-info');

        const chkAutoErase = $('.fp-auto-erase');
        const chkVerifyAfter = $('.fp-verify-after');
        const btnRead = $('.fp-btn-read');
        const btnWrite = $('.fp-btn-write');
        const btnVerify = $('.fp-btn-verify');
        const btnBlank = $('.fp-btn-blank');
        const btnSaveBin = $('.fp-btn-save-bin');
        const btnSaveHex = $('.fp-btn-save-hex');
        const btnErase4k = $('.fp-btn-erase-4k');
        const btnErase64k = $('.fp-btn-erase-64k');
        const btnEraseRange = $('.fp-btn-erase-range');
        const btnEraseChip = $('.fp-btn-erase-chip');

        // Progress & Log
        const progBar = $('.fp-prog-fill');
        const progText = $('.fp-prog-text');
        const progSpeed = $('.fp-prog-speed');
        const btnCancel = $('.fp-btn-cancel');
        const logBox = $('.fp-log-box');

        // Hex Viewer elements
        const hexSrcBtns = $$('.fp-hex-src-btn');
        const hexAddrInp = $('.fp-hex-addr');
        const btnHexGo = $('.fp-hex-go');
        const btnHexFirst = $('.fp-hex-first');
        const btnHexPrev = $('.fp-hex-prev');
        const btnHexNext = $('.fp-hex-next');
        const btnHexLast = $('.fp-hex-last');
        const btnHexReload = $('.fp-hex-reload');
        const hexPageLbl = $('.fp-hex-page-lbl');
        const hexSearchInp = $('.fp-hex-search');
        const btnHexFind = $('.fp-hex-find');
        const btnHexPatch = $('.fp-hex-patch');
        const btnHexDiscard = $('.fp-hex-discard');
        const hexGrid = $('.fp-hex-grid');
        const hexInspector = $('.fp-hex-inspector');

        // SFDP elements
        const sfdpSummary = $('.fp-sfdp-summary');
        const sfdpDump = $('.fp-sfdp-dump');
        const btnSfdpReload = $('.fp-btn-sfdp-reload');

        // SR & Debug elements
        const srGrid = $('.fp-sr-grid');
        const chkSrVol = $('.fp-sr-volatile');
        const btnSrRead = $('.fp-btn-sr-read');
        const btnSrUnlock = $('.fp-btn-sr-unlock');
        const btnSoftReset = $('.fp-btn-soft-reset');
        const dbgTxInp = $('.fp-dbg-tx');
        const dbgRlenInp = $('.fp-dbg-rlen');
        const btnDbgSend = $('.fp-dbg-send');
        const dbgLog = $('.fp-dbg-log');

        function appendLog(msg, level = 'info') {
            const line = document.createElement('div');
            line.className = `fp-log-line fp-log-${level}`;
            const ts = new Date().toLocaleTimeString();
            line.textContent = `[${ts}] ${msg}`;
            logBox.appendChild(line);
            while (logBox.children.length > 150) logBox.removeChild(logBox.firstChild);
            logBox.scrollTop = logBox.scrollHeight;
        }

        function setProgress(pct, label, speedStr = '') {
            const clamped = Math.max(0, Math.min(100, pct));
            progBar.style.width = `${clamped.toFixed(1)}%`;
            progText.textContent = label;
            progSpeed.textContent = speedStr;
        }

        function setBusy(busy) {
            isBusy = busy;
            btnCancel.disabled = !busy;
            [btnProbe, btnRead, btnWrite, btnVerify, btnBlank, btnErase4k, btnErase64k, btnEraseRange, btnEraseChip,
             btnSrRead, btnSrUnlock, btnSoftReset, btnSfdpReload, btnHexPatch, btnDbgSend].forEach(b => {
                if (b) b.disabled = busy;
            });
            updateActionStates();
        }

        function getEffectiveSize() {
            const ov = parseInt(selOverrideSize.value, 10);
            if (ov > 0) return ov;
            return (chip && chip.size > 0) ? chip.size : 0;
        }

        function getEffectivePageSize() {
            const ov = parseInt(selOverridePage.value, 10);
            if (ov > 0) return ov;
            return (chip && chip.pageSize) ? chip.pageSize : 256;
        }

        function getEffectiveAddr4() {
            return chkAddr4.checked;
        }

        function getOperationRange(defaultToFile = false) {
            const chipSize = getEffectiveSize();
            if (selRangeMode.value === 'full') {
                if (defaultToFile && localBuffer) {
                    return { start: 0, length: localBuffer.length };
                }
                return { start: 0, length: chipSize || (localBuffer ? localBuffer.length : 4096) };
            }
            const start = parseAddress(inpStartAddr.value, 0);
            let length = parseAddress(inpLength.value, 0);
            if (length === 0) {
                length = defaultToFile && localBuffer ? localBuffer.length : Math.max(4096, chipSize - start);
            }
            if (chipSize > 0 && start + length > chipSize) {
                length = Math.max(0, chipSize - start);
            }
            return { start, length };
        }

        function updateActionStates() {
            if (isBusy) return;
            const hasChip = !!(chip && chip.detected) || getEffectiveSize() > 0;
            const hasBuf = !!(localBuffer && localBuffer.length > 0);
            btnRead.disabled = !hasChip;
            btnBlank.disabled = !hasChip;
            btnErase4k.disabled = !hasChip;
            btnErase64k.disabled = !hasChip;
            btnEraseRange.disabled = !hasChip;
            btnEraseChip.disabled = !hasChip;
            btnWrite.disabled = !(hasChip && hasBuf);
            btnVerify.disabled = !(hasChip && hasBuf);
            btnSaveBin.disabled = !hasBuf;
            btnSaveHex.disabled = !hasBuf;
            btnHexPatch.disabled = !(hasChip && hexSource === 'chip' && hexEditedMap.size > 0);
            btnHexDiscard.disabled = hexEditedMap.size === 0;
        }

        function saveCurrentChannelState() {
            const st = chStates[activeCh];
            st.baud = parseInt(selBaud.value, 10) || 4000000;
            st.mode = parseInt(selMode.value, 10) || 0;
            st.cs = parseInt(selCs.value, 10);
            st.chip = chip;
            st.sfdpRaw = sfdpRaw;
            st.sfdpParsed = sfdpParsed;
            st.srValues = srValues.slice();
            st.overrideSize = selOverrideSize.value;
            st.overridePage = selOverridePage.value;
            st.addr4 = chkAddr4.checked;
        }

        function updateChannelButtonsUi() {
            chBtns.forEach(btn => {
                const idx = parseInt(btn.getAttribute('data-ch'), 10);
                btn.classList.toggle('active', idx === activeCh);
                const detected = !!(chStates[idx] && chStates[idx].chip && chStates[idx].chip.detected);
                btn.classList.toggle('has-chip', detected);
            });
        }

        async function selectChannel(newCh, autoProbeIfSim = true) {
            if (isBusy || newCh === activeCh || newCh < 0 || newCh >= chStates.length) return;
            saveCurrentChannelState();
            activeCh = newCh;
            const st = chStates[activeCh];

            selBaud.value = String(st.baud);
            selMode.value = String(st.mode);
            selCs.value = String(st.cs);
            selOverrideSize.value = st.overrideSize;
            selOverridePage.value = st.overridePage;
            chkAddr4.checked = !!st.addr4;

            chip = st.chip;
            sfdpRaw = st.sfdpRaw;
            sfdpParsed = st.sfdpParsed;
            srValues = st.srValues.slice();
            hexPageBytes = null;
            hexPageAddr = 0;
            hexEditedMap.clear();
            hexDiffAddr = -1;

            updateChannelButtonsUi();
            updatePinHint();
            updateChipSummaryUi();
            renderSfdpView();
            renderSrView();

            if (simMode && autoProbeIfSim && !chip) {
                await probeChip();
            } else {
                if (chip && chip.detected) {
                    setProgress(100, `CH${activeCh}: ${chip.mfrName} ${chip.model} (${formatSize(getEffectiveSize())})`, '');
                } else {
                    setProgress(0, `CH${activeCh}: ${chip ? 'No SPI flash detected.' : 'Ready — click Probe Chip.'}`, '');
                }
                if (hexSource === 'chip' && chip && chip.detected) {
                    await loadHexPage(0);
                } else {
                    renderHexGrid();
                }
            }
        }

        function updatePinHint() {
            const csSel = parseInt(selCs.value, 10);
            const csLabel = csSel >= 0 ? `D${csSel + 1}` : `GP${hwPinInfo.default_cs}`;
            pinHint.textContent = simMode
                ? `CH${activeCh} · Simulated (${chip && chip.detected ? chip.model : 'Empty Socket'})`
                : `CH${activeCh} · SPI0 · SCK=GP${hwPinInfo.sck} MOSI=GP${hwPinInfo.mosi} MISO=GP${hwPinInfo.miso} CS=${csLabel}`;
        }

        function updateChipSummaryUi() {
            if (!chip || !chip.detected) {
                chipBadge.textContent = 'No Chip Detected';
                chipBadge.classList.remove('detected');
                elMfr.textContent = '--';
                elModel.textContent = '--';
                elJedec.textContent = chip ? `${chip.jedec.slice(0, 6)} (invalid)` : '--';
                elCapacity.textContent = '--';
                elGeometry.textContent = '--';
                elUid.textContent = '--';
                elSfdpBadge.textContent = 'N/A';
                elSfdpBadge.className = 'fp-pill';
                elProtBadge.textContent = 'Unknown';
                elProtBadge.className = 'fp-pill';
                updateActionStates();
                return;
            }

            const effSize = getEffectiveSize();
            const effPage = getEffectivePageSize();
            chipBadge.textContent = `${chip.mfrName.split(' ')[0]} ${chip.model} · ${formatSize(effSize).split(' (')[0]}`;
            chipBadge.classList.add('detected');

            elMfr.textContent = `${chip.mfrName} (0x${chip.mfr.toString(16).toUpperCase().padStart(2, '0')})`;
            elModel.textContent = chip.model;
            elJedec.textContent = `${chip.jedec.slice(0, 2)} ${chip.jedec.slice(2, 4)} ${chip.jedec.slice(4, 6)} (REMS ${chip.rems})`;
            elCapacity.textContent = `${formatSize(effSize)} [${chip.sizeSource}]`;
            elGeometry.textContent = `Page ${effPage} B · Sector 4 KiB · Block 64 KiB · ${getEffectiveAddr4() ? '4-Byte' : '3-Byte'} Addr`;
            elUid.textContent = chip.uid;

            if (sfdpParsed) {
                elSfdpBadge.textContent = `JESD216 v${sfdpParsed.rev}`;
                elSfdpBadge.className = 'fp-pill fp-pill-ok';
            } else {
                elSfdpBadge.textContent = 'Not Present';
                elSfdpBadge.className = 'fp-pill';
            }

            const bpBits = srValues[0] & 0x7C;
            if (bpBits !== 0) {
                elProtBadge.textContent = `Protected (SR1=0x${srValues[0].toString(16).toUpperCase().padStart(2, '0')})`;
                elProtBadge.className = 'fp-pill fp-pill-warn';
            } else {
                elProtBadge.textContent = 'Unlocked';
                elProtBadge.className = 'fp-pill fp-pill-ok';
            }
            updateActionStates();
        }

        function renderSfdpView() {
            if (!sfdpRaw) {
                sfdpSummary.innerHTML = '<div class="fp-muted">Probe a chip to inspect SFDP parameters.</div>';
                sfdpDump.textContent = '';
                return;
            }
            if (!sfdpParsed) {
                sfdpSummary.innerHTML = '<div class="fp-muted">No valid "SFDP" signature (0x53 0x46 0x44 0x50) found on this chip.</div>';
            } else {
                const b = sfdpParsed.bfpt;
                let html = `<div class="fp-kv-grid">
                    <div><span class="fp-k">SFDP Revision</span><span class="fp-v">${sfdpParsed.rev} (${sfdpParsed.nph} header${sfdpParsed.nph === 1 ? '' : 's'})</span></div>
                    <div><span class="fp-k">Access Protocol</span><span class="fp-v">${sfdpParsed.accessProto}</span></div>`;
                if (b) {
                    const erases = b.eraseTypes.map(e => `${formatSize(e.size)} (${e.opcode})`).join(' · ') || 'None';
                    html += `
                    <div><span class="fp-k">BFPT Density</span><span class="fp-v">${formatSize(b.densityBytes)} (${b.densityBytes.toLocaleString()} B)</span></div>
                    <div><span class="fp-k">Page Size</span><span class="fp-v">${b.pageSize} bytes</span></div>
                    <div><span class="fp-k">Addressing</span><span class="fp-v">${b.addrMode}</span></div>
                    <div><span class="fp-k">Fast Read Modes</span><span class="fp-v">${b.fastRead}</span></div>
                    <div><span class="fp-k">4K Sector Opcode</span><span class="fp-v">${b.erase4kOpcode}</span></div>
                    <div><span class="fp-k">Erase Types</span><span class="fp-v">${erases}</span></div>`;
                }
                html += '</div>';
                if (sfdpParsed.headers.length > 0) {
                    html += '<div class="fp-sfdp-hdrs">' + sfdpParsed.headers.map(h =>
                        `<span class="fp-pill">Hdr #${h.index}: ID ${h.idHex} v${h.rev} @ ${fmtHexAddr(h.ptr, 4)} (${h.lenDwords} DW)</span>`
                    ).join(' ') + '</div>';
                }
                sfdpSummary.innerHTML = html;
            }

            // Format raw SFDP 256-byte hex dump
            const lines = [];
            for (let off = 0; off < sfdpRaw.length; off += 16) {
                let hex = '', asc = '';
                for (let j = 0; j < 16 && off + j < sfdpRaw.length; j++) {
                    const v = sfdpRaw[off + j];
                    hex += v.toString(16).toUpperCase().padStart(2, '0') + (j === 7 ? '  ' : ' ');
                    asc += (v >= 0x20 && v <= 0x7E) ? String.fromCharCode(v) : '.';
                }
                lines.push(`${off.toString(16).toUpperCase().padStart(4, '0')}  ${hex.padEnd(49, ' ')} |${asc}|`);
            }
            sfdpDump.textContent = lines.join('\n');
        }

        function renderSrView() {
            srGrid.innerHTML = '';
            SR_BIT_DEFS.forEach((def, idx) => {
                const val = srValues[idx] & 0xFF;
                const card = document.createElement('div');
                card.className = 'fp-sr-card';

                const hdr = document.createElement('div');
                hdr.className = 'fp-sr-hdr';
                hdr.innerHTML = `
                    <span class="fp-sr-title">${def.name}</span>
                    <div class="fp-sr-val-wrap">
                        <span class="fp-sr-bin">0b${val.toString(2).padStart(8, '0')}</span>
                        <input type="text" class="cmd-input fp-sr-hex-inp" maxlength="2" value="${val.toString(16).toUpperCase().padStart(2, '0')}">
                        <button class="action-btn outline fp-sr-write-btn">Write</button>
                    </div>`;
                card.appendChild(hdr);

                const bitsRow = document.createElement('div');
                bitsRow.className = 'fp-sr-bits';
                def.bits.forEach((bName, bPos) => {
                    const bitIdx = 7 - bPos;
                    const isSet = !!((val >>> bitIdx) & 1);
                    const isRo = !!((def.roMask >>> bitIdx) & 1);
                    const pill = document.createElement('button');
                    pill.type = 'button';
                    pill.className = `fp-bit-pill ${isSet ? 'on' : ''} ${isRo ? 'ro' : ''}`;
                    pill.title = `Bit ${bitIdx}: ${bName}${isRo ? ' (Read-only)' : ' (Click to toggle)'}`;
                    pill.innerHTML = `<span class="fp-bit-idx">${bitIdx}</span><span class="fp-bit-name">${bName}</span><span class="fp-bit-val">${isSet ? '1' : '0'}</span>`;
                    if (!isRo) {
                        pill.addEventListener('click', () => {
                            const inp = card.querySelector('.fp-sr-hex-inp');
                            let cur = parseInt(inp.value, 16);
                            if (!Number.isFinite(cur)) cur = val;
                            cur ^= (1 << bitIdx);
                            inp.value = cur.toString(16).toUpperCase().padStart(2, '0');
                            srValues[idx] = cur;
                            renderSrView();
                        });
                    }
                    bitsRow.appendChild(pill);
                });
                card.appendChild(bitsRow);

                card.querySelector('.fp-sr-write-btn').addEventListener('click', async () => {
                    const inp = card.querySelector('.fp-sr-hex-inp');
                    const v = parseInt(inp.value, 16);
                    if (!Number.isFinite(v) || v < 0 || v > 255) {
                        appendLog(`Invalid hex value for SR${def.reg}`, 'err');
                        return;
                    }
                    try {
                        setBusy(true);
                        const res = await transport().srWrite(def.reg, v, chkSrVol.checked);
                        if (!res.ok) throw new Error(res.err || 'SR write failed');
                        srValues = [res.sr1, res.sr2, res.sr3];
                        appendLog(`Wrote SR${def.reg} = 0x${v.toString(16).toUpperCase().padStart(2, '0')} (readback 0x${srValues[idx].toString(16).toUpperCase().padStart(2, '0')})`, 'ok');
                        renderSrView();
                        updateChipSummaryUi();
                    } catch (e) {
                        appendLog(`SR${def.reg} write error: ${e.message}`, 'err');
                    } finally {
                        setBusy(false);
                    }
                });

                srGrid.appendChild(card);
            });
        }

        function updateFileInfoUi() {
            if (!localBuffer) {
                fileInfoEl.textContent = 'No .bin loaded — drop a file here or Read from chip';
                updateActionStates();
                return;
            }
            const crc = computeCrc32(localBuffer);
            fileInfoEl.textContent = `${localBufferName} · ${localBuffer.length.toLocaleString()} B (${formatSize(localBuffer.length)}) · CRC32 ${crc}`;
            updateActionStates();
        }

        function getHexTotalSize() {
            if (hexSource === 'buffer') return localBuffer ? localBuffer.length : 0;
            return getEffectiveSize();
        }

        function updateHexInspector() {
            if (!hexPageBytes || hexSelectedOffset < 0 || hexSelectedOffset >= hexPageBytes.length) {
                hexInspector.textContent = 'Click any byte to inspect or double-click to edit (Live Chip mode patches 4 KiB sector).';
                return;
            }
            const off = hexSelectedOffset;
            const absAddr = hexPageAddr + off;
            const b = hexEditedMap.has(off) ? hexEditedMap.get(off) : hexPageBytes[off];
            const b1 = (off + 1 < hexPageBytes.length) ? (hexEditedMap.has(off + 1) ? hexEditedMap.get(off + 1) : hexPageBytes[off + 1]) : 0;
            const b2 = (off + 2 < hexPageBytes.length) ? (hexEditedMap.has(off + 2) ? hexEditedMap.get(off + 2) : hexPageBytes[off + 2]) : 0;
            const b3 = (off + 3 < hexPageBytes.length) ? (hexEditedMap.has(off + 3) ? hexEditedMap.get(off + 3) : hexPageBytes[off + 3]) : 0;
            const u16le = b | (b1 << 8);
            const u32le = (b | (b1 << 8) | (b2 << 16) | (b3 << 24)) >>> 0;
            const ch = (b >= 0x20 && b <= 0x7E) ? `'${String.fromCharCode(b)}'` : '.';
            hexInspector.textContent =
                `Addr ${fmtHexAddr(absAddr, 8)} | Hex 0x${b.toString(16).toUpperCase().padStart(2, '0')} | Dec ${b} | Bin ${b.toString(2).padStart(8, '0')} | ASCII ${ch} | U16LE ${u16le} | U32LE 0x${u32le.toString(16).toUpperCase().padStart(8, '0')}`;
        }

        function renderHexGrid() {
            hexGrid.innerHTML = '';
            const total = getHexTotalSize();
            const totalPages = Math.max(1, Math.ceil(total / HEX_PAGE_SIZE));
            const curPage = Math.floor(hexPageAddr / HEX_PAGE_SIZE) + 1;
            hexPageLbl.textContent = total > 0 ? `Page ${curPage} / ${totalPages}` : 'Empty';
            hexAddrInp.value = fmtHexAddr(hexPageAddr, 6);

            if (!hexPageBytes || hexPageBytes.length === 0) {
                hexGrid.innerHTML = `<div class="fp-muted" style="padding:16px;">${hexSource === 'buffer' ? 'No local buffer loaded yet. Read chip or load a .bin file.' : 'Probe a chip and click Reload to view live flash memory.'}</div>`;
                updateHexInspector();
                updateActionStates();
                return;
            }

            const frag = document.createDocumentFragment();
            for (let row = 0; row < hexPageBytes.length; row += 16) {
                const tr = document.createElement('div');
                tr.className = 'fp-hex-row';

                const addrEl = document.createElement('span');
                addrEl.className = 'fp-hex-addr-col';
                addrEl.textContent = (hexPageAddr + row).toString(16).toUpperCase().padStart(8, '0');
                tr.appendChild(addrEl);

                const bytesWrap = document.createElement('span');
                bytesWrap.className = 'fp-hex-bytes-col';

                const asciiWrap = document.createElement('span');
                asciiWrap.className = 'fp-hex-ascii-col';

                for (let col = 0; col < 16; col++) {
                    const idx = row + col;
                    if (idx >= hexPageBytes.length) break;
                    const val = hexEditedMap.has(idx) ? hexEditedMap.get(idx) : hexPageBytes[idx];
                    const absAddr = hexPageAddr + idx;

                    const cell = document.createElement('span');
                    cell.className = 'fp-hex-byte';
                    if (col === 8) cell.classList.add('gap');
                    if (val === 0xFF) cell.classList.add('ff');
                    if (val === 0x00) cell.classList.add('zero');
                    if (hexEditedMap.has(idx)) cell.classList.add('edited');
                    if (absAddr === hexDiffAddr) cell.classList.add('diff');
                    if (idx === hexSelectedOffset) cell.classList.add('sel');
                    cell.textContent = val.toString(16).toUpperCase().padStart(2, '0');
                    cell.dataset.idx = String(idx);

                    cell.addEventListener('click', () => {
                        hexSelectedOffset = idx;
                        hexGrid.querySelectorAll('.fp-hex-byte.sel').forEach(el => el.classList.remove('sel'));
                        cell.classList.add('sel');
                        updateHexInspector();
                    });

                    cell.addEventListener('dblclick', () => {
                        const curHex = val.toString(16).toUpperCase().padStart(2, '0');
                        const next = prompt(`Edit byte at ${fmtHexAddr(absAddr, 8)} (hex 00..FF):`, curHex);
                        if (next === null) return;
                        const parsed = parseInt(next.trim(), 16);
                        if (!Number.isFinite(parsed) || parsed < 0 || parsed > 255) return;
                        if (hexSource === 'buffer' && localBuffer) {
                            const bufIdx = absAddr - localBufferBaseAddr;
                            if (bufIdx >= 0 && bufIdx < localBuffer.length) {
                                localBuffer[bufIdx] = parsed;
                                hexPageBytes[idx] = parsed;
                                updateFileInfoUi();
                            }
                        } else {
                            if (parsed === hexPageBytes[idx]) hexEditedMap.delete(idx);
                            else hexEditedMap.set(idx, parsed);
                        }
                        hexSelectedOffset = idx;
                        renderHexGrid();
                    });

                    bytesWrap.appendChild(cell);

                    const ch = (val >= 0x20 && val <= 0x7E) ? String.fromCharCode(val) : '.';
                    const ac = document.createElement('span');
                    ac.className = 'fp-hex-asc' + (val === 0xFF ? ' ff' : '') + (hexEditedMap.has(idx) ? ' edited' : '');
                    ac.textContent = ch;
                    asciiWrap.appendChild(ac);
                }

                tr.appendChild(bytesWrap);
                tr.appendChild(asciiWrap);
                frag.appendChild(tr);
            }

            hexGrid.appendChild(frag);
            updateHexInspector();
            updateActionStates();
        }

        async function loadHexPage(addr) {
            const total = getHexTotalSize();
            hexEditedMap.clear();
            hexSelectedOffset = -1;

            if (total === 0) {
                hexPageAddr = 0;
                hexPageBytes = null;
                renderHexGrid();
                return;
            }

            const maxPageStart = Math.max(0, Math.floor((total - 1) / HEX_PAGE_SIZE) * HEX_PAGE_SIZE);
            hexPageAddr = Math.max(0, Math.min(maxPageStart, Math.floor(addr / HEX_PAGE_SIZE) * HEX_PAGE_SIZE));
            const len = Math.min(HEX_PAGE_SIZE, total - hexPageAddr);

            if (hexSource === 'buffer') {
                const startOff = Math.max(0, hexPageAddr - localBufferBaseAddr);
                hexPageBytes = localBuffer.slice(startOff, startOff + len);
                renderHexGrid();
                return;
            }

            try {
                hexGrid.innerHTML = '<div class="fp-muted" style="padding:16px;">Reading 4 KiB page from SPI flash...</div>';
                hexPageBytes = await transport().read(hexPageAddr, len, getEffectiveAddr4());
                renderHexGrid();
            } catch (e) {
                hexPageBytes = null;
                hexGrid.innerHTML = `<div class="fp-muted" style="padding:16px;color:#ff6b6b;">Read failed: ${e.message}</div>`;
            }
        }

        async function waitFlashReady(signal, label, startMs) {
            while (true) {
                if (signal && signal.aborted) throw new DOMException('Cancelled', 'AbortError');
                const sr = await transport().sr(signal);
                srValues = [sr.sr1, sr.sr2, sr.sr3];
                if (!sr.busy) return;
                const elapsed = ((performance.now() - startMs) / 1000).toFixed(1);
                progSpeed.textContent = `${elapsed}s`;
                if (label) progText.textContent = `${label} (${elapsed}s)...`;
                await sleep(60);
            }
        }

        async function applySpiConfig() {
            const baud = parseInt(selBaud.value, 10) || 4000000;
            const mode = parseInt(selMode.value, 10) || 0;
            const cs = parseInt(selCs.value, 10);
            const res = await transport().setup(baud, mode, Number.isFinite(cs) ? cs : -1);
            updatePinHint();
            return res;
        }

        async function probeChip() {
            try {
                setBusy(true);
                setProgress(15, 'Configuring SPI & probing chip...');
                await applySpiConfig();

                const idRes = await transport().id();
                if (!idRes.ok) throw new Error(idRes.err || 'ID read failed');

                srValues = [idRes.sr1 || 0, idRes.sr2 || 0, idRes.sr3 || 0];
                sfdpRaw = null;
                sfdpParsed = null;

                if (idRes.detected) {
                    setProgress(60, 'Reading SFDP table...');
                    const sfdpRes = await transport().sfdp();
                    if (sfdpRes && sfdpRes.ok && sfdpRes.data) {
                        sfdpRaw = hexToBytes(sfdpRes.data);
                        sfdpParsed = parseSfdp(sfdpRaw);
                    }
                }

                chip = decodeChipIdentity(idRes, sfdpParsed);
                chkAddr4.checked = !!chip.addr4;
                saveCurrentChannelState();
                updateChannelButtonsUi();
                updatePinHint();

                updateChipSummaryUi();
                renderSfdpView();
                renderSrView();

                if (chip.detected) {
                    const effSize = getEffectiveSize();
                    setProgress(100, `CH${activeCh}: Detected ${chip.mfrName} ${chip.model} (${formatSize(effSize)})`, `${(idRes.baud / 1e6).toFixed(2)} MHz`);
                    appendLog(`CH${activeCh}: Detected ${chip.mfrName} ${chip.model} | JEDEC ${chip.jedec.slice(0, 6)} | ${formatSize(effSize)}${sfdpParsed ? ` | SFDP v${sfdpParsed.rev}` : ''}`, 'ok');
                    if (hexSource === 'chip') {
                        await loadHexPage(0);
                    }
                } else {
                    setProgress(0, `CH${activeCh}: No SPI flash detected (JEDEC 00/FF). Check wiring, VCC, and CS pin.`);
                    appendLog(`CH${activeCh}: No chip detected (raw JEDEC=${idRes.jedec.slice(0, 6)}).`, 'warn');
                    if (hexSource === 'chip') {
                        hexPageBytes = null;
                        renderHexGrid();
                    }
                }
            } catch (e) {
                setProgress(0, `Probe error: ${e.message}`);
                appendLog(`Probe failed: ${e.message}`, 'err');
            } finally {
                setBusy(false);
            }
        }

        async function runReadOperation() {
            const { start, length } = getOperationRange(false);
            if (length <= 0) {
                appendLog('Invalid read length (0 bytes).', 'err');
                return;
            }
            const addr4 = getEffectiveAddr4();
            activeAbort = new AbortController();
            const signal = activeAbort.signal;
            const out = new Uint8Array(length);
            const t0 = performance.now();

            try {
                setBusy(true);
                appendLog(`Reading ${length.toLocaleString()} B from ${fmtHexAddr(start)}...`);
                let done = 0;
                while (done < length) {
                    if (signal.aborted) throw new DOMException('Cancelled', 'AbortError');
                    const chunkLen = Math.min(FLASH_CHUNK_SIZE, length - done);
                    const chunk = await transport().read(start + done, chunkLen, addr4, signal);
                    out.set(chunk, done);
                    done += chunk.length;
                    const dt = Math.max(0.001, (performance.now() - t0) / 1000);
                    const kbps = (done / 1024) / dt;
                    setProgress((done / length) * 100, `Reading ${fmtHexAddr(start + done)} / ${fmtHexAddr(start + length)}`, `${kbps.toFixed(1)} KB/s`);
                }

                localBuffer = out;
                localBufferBaseAddr = start;
                localBufferName = `dump_${chip ? chip.model.replace(/[^A-Za-z0-9_-]/g, '_') : 'flash'}_${fmtHexAddr(start)}.bin`;
                updateFileInfoUi();

                const elapsed = ((performance.now() - t0) / 1000).toFixed(2);
                const crc = computeCrc32(out);
                setProgress(100, `Read complete (${elapsed}s) · CRC32 ${crc}`, `${((length / 1024) / Math.max(0.01, parseFloat(elapsed))).toFixed(1)} KB/s`);
                appendLog(`Read ${length.toLocaleString()} B in ${elapsed}s · CRC32 ${crc}`, 'ok');
            } catch (e) {
                if (e.name === 'AbortError') {
                    setProgress(0, 'Read cancelled.');
                    appendLog('Read cancelled by user.', 'warn');
                } else {
                    setProgress(0, `Read error: ${e.message}`);
                    appendLog(`Read error: ${e.message}`, 'err');
                }
            } finally {
                activeAbort = null;
                setBusy(false);
            }
        }

        async function eraseAddressRange(start, length, addr4, signal, progressBase = 0, progressSpan = 100) {
            const alignedStart = start & ~0xFFF;
            const alignedEnd = ((start + length + 0xFFF) & ~0xFFF) >>> 0;
            const totalSpan = Math.max(4096, alignedEnd - alignedStart);
            let cur = alignedStart;
            const t0 = performance.now();

            while (cur < alignedEnd) {
                if (signal.aborted) throw new DOMException('Cancelled', 'AbortError');
                const rem = alignedEnd - cur;
                const use64k = ((cur & 0xFFFF) === 0) && rem >= 65536;
                const type = use64k ? 'block64' : 'sector';
                const step = use64k ? 65536 : 4096;

                const res = await transport().erase(type, cur, addr4, signal);
                if (!res.ok) throw new Error(res.err || `Erase failed at ${fmtHexAddr(cur)}`);
                await waitFlashReady(signal, `Erasing ${type === 'block64' ? '64K' : '4K'} @ ${fmtHexAddr(cur)}`, t0);

                cur += step;
                const frac = Math.min(1, (cur - alignedStart) / totalSpan);
                setProgress(progressBase + frac * progressSpan, `Erased up to ${fmtHexAddr(Math.min(cur, alignedEnd))}`, `${((performance.now() - t0) / 1000).toFixed(1)}s`);
            }
        }

        async function runWriteOperation() {
            if (!localBuffer || localBuffer.length === 0) return;
            const { start, length } = getOperationRange(true);
            const writeLen = Math.min(length, localBuffer.length);
            if (writeLen <= 0) {
                appendLog('Nothing to write (length is 0).', 'err');
                return;
            }

            const addr4 = getEffectiveAddr4();
            const pageSize = getEffectivePageSize();
            const doErase = chkAutoErase.checked;
            const doVerify = chkVerifyAfter.checked;

            activeAbort = new AbortController();
            const signal = activeAbort.signal;
            const t0 = performance.now();

            try {
                setBusy(true);
                const eraseWeight = doErase ? 25 : 0;
                const verifyWeight = doVerify ? 25 : 0;
                const writeWeight = 100 - eraseWeight - verifyWeight;

                if (doErase) {
                    appendLog(`Erasing ${writeLen.toLocaleString()} B at ${fmtHexAddr(start)}...`);
                    await eraseAddressRange(start, writeLen, addr4, signal, 0, eraseWeight);
                }

                appendLog(`Programming ${writeLen.toLocaleString()} B at ${fmtHexAddr(start)} (page ${pageSize} B)...`);
                const tw0 = performance.now();
                let done = 0;
                while (done < writeLen) {
                    if (signal.aborted) throw new DOMException('Cancelled', 'AbortError');
                    const chunkLen = Math.min(FLASH_CHUNK_SIZE, writeLen - done);
                    const slice = localBuffer.subarray(done, done + chunkLen);

                    // Skip completely 0xFF 4KB chunks when auto-erased
                    let allFF = doErase;
                    if (allFF) {
                        for (let i = 0; i < slice.length; i++) {
                            if (slice[i] !== 0xFF) { allFF = false; break; }
                        }
                    }
                    if (!allFF) {
                        const res = await transport().write(start + done, slice, { page: pageSize, addr4, erase: false }, signal);
                        if (!res.ok) throw new Error(res.err || `Write error at ${fmtHexAddr(start + done)}`);
                    }

                    done += chunkLen;
                    const dt = Math.max(0.001, (performance.now() - tw0) / 1000);
                    setProgress(eraseWeight + (done / writeLen) * writeWeight,
                        `Writing ${fmtHexAddr(start + done)} / ${fmtHexAddr(start + writeLen)}`,
                        `${((done / 1024) / dt).toFixed(1)} KB/s`);
                }

                if (doVerify) {
                    appendLog('Verifying written data...');
                    const tv0 = performance.now();
                    let vDone = 0;
                    while (vDone < writeLen) {
                        if (signal.aborted) throw new DOMException('Cancelled', 'AbortError');
                        const chunkLen = Math.min(FLASH_CHUNK_SIZE, writeLen - vDone);
                        const slice = localBuffer.subarray(vDone, vDone + chunkLen);
                        const res = await transport().verify(start + vDone, slice, addr4, signal);
                        if (!res.ok) throw new Error(res.err || 'Verify error');
                        if (!res.match) {
                            hexDiffAddr = res.diff_addr;
                            throw new Error(`Verify mismatch at ${fmtHexAddr(res.diff_addr)}: expected 0x${res.expected.toString(16).toUpperCase().padStart(2, '0')}, got 0x${res.actual.toString(16).toUpperCase().padStart(2, '0')}`);
                        }
                        vDone += chunkLen;
                        const dt = Math.max(0.001, (performance.now() - tv0) / 1000);
                        setProgress(eraseWeight + writeWeight + (vDone / writeLen) * verifyWeight,
                            `Verifying ${fmtHexAddr(start + vDone)} / ${fmtHexAddr(start + writeLen)}`,
                            `${((vDone / 1024) / dt).toFixed(1)} KB/s`);
                    }
                    hexDiffAddr = -1;
                }

                const totalSec = ((performance.now() - t0) / 1000).toFixed(2);
                setProgress(100, `Program${doVerify ? ' & Verify' : ''} OK (${totalSec}s)`, `${((writeLen / 1024) / Math.max(0.01, parseFloat(totalSec))).toFixed(1)} KB/s`);
                appendLog(`Programmed ${writeLen.toLocaleString()} B${doVerify ? ' + Verified OK' : ''} in ${totalSec}s`, 'ok');
            } catch (e) {
                if (e.name === 'AbortError') {
                    setProgress(0, 'Write cancelled.');
                    appendLog('Write cancelled by user.', 'warn');
                } else {
                    setProgress(0, `Write failed: ${e.message}`);
                    appendLog(`Write failed: ${e.message}`, 'err');
                }
            } finally {
                activeAbort = null;
                setBusy(false);
            }
        }

        async function runVerifyOperation() {
            if (!localBuffer || localBuffer.length === 0) return;
            const { start, length } = getOperationRange(true);
            const vLen = Math.min(length, localBuffer.length);
            const addr4 = getEffectiveAddr4();
            activeAbort = new AbortController();
            const signal = activeAbort.signal;
            const t0 = performance.now();

            try {
                setBusy(true);
                appendLog(`Verifying ${vLen.toLocaleString()} B at ${fmtHexAddr(start)}...`);
                let done = 0;
                while (done < vLen) {
                    if (signal.aborted) throw new DOMException('Cancelled', 'AbortError');
                    const chunkLen = Math.min(FLASH_CHUNK_SIZE, vLen - done);
                    const slice = localBuffer.subarray(done, done + chunkLen);
                    const res = await transport().verify(start + done, slice, addr4, signal);
                    if (!res.ok) throw new Error(res.err || 'Verify failed');
                    if (!res.match) {
                        hexDiffAddr = res.diff_addr;
                        const msg = `Mismatch at ${fmtHexAddr(res.diff_addr)}: expected 0x${res.expected.toString(16).toUpperCase().padStart(2, '0')}, actual 0x${res.actual.toString(16).toUpperCase().padStart(2, '0')}`;
                        setProgress((done / vLen) * 100, msg);
                        appendLog(msg, 'err');
                        return;
                    }
                    done += chunkLen;
                    const dt = Math.max(0.001, (performance.now() - t0) / 1000);
                    setProgress((done / vLen) * 100, `Verifying ${fmtHexAddr(start + done)} / ${fmtHexAddr(start + vLen)}`, `${((done / 1024) / dt).toFixed(1)} KB/s`);
                }
                hexDiffAddr = -1;
                const elapsed = ((performance.now() - t0) / 1000).toFixed(2);
                setProgress(100, `Verify PASS (${vLen.toLocaleString()} B match in ${elapsed}s)`);
                appendLog(`Verify PASS: all ${vLen.toLocaleString()} B match!`, 'ok');
            } catch (e) {
                if (e.name === 'AbortError') {
                    setProgress(0, 'Verify cancelled.');
                    appendLog('Verify cancelled.', 'warn');
                } else {
                    setProgress(0, `Verify error: ${e.message}`);
                    appendLog(`Verify error: ${e.message}`, 'err');
                }
            } finally {
                activeAbort = null;
                setBusy(false);
            }
        }

        async function runBlankCheck() {
            const { start, length } = getOperationRange(false);
            if (length <= 0) return;
            const addr4 = getEffectiveAddr4();
            activeAbort = new AbortController();
            const signal = activeAbort.signal;
            const t0 = performance.now();

            try {
                setBusy(true);
                appendLog(`Blank check: ${length.toLocaleString()} B from ${fmtHexAddr(start)}...`);
                let done = 0;
                while (done < length) {
                    if (signal.aborted) throw new DOMException('Cancelled', 'AbortError');
                    const chunkLen = Math.min(BLANK_CHUNK_SIZE, length - done);
                    const res = await transport().blank(start + done, chunkLen, addr4, signal);
                    if (!res.ok) throw new Error(res.err || 'Blank check failed');
                    if (!res.blank) {
                        const msg = `NOT BLANK at ${fmtHexAddr(res.first_addr)} (value 0x${res.value.toString(16).toUpperCase().padStart(2, '0')})`;
                        setProgress(((done + res.scanned) / length) * 100, msg);
                        appendLog(msg, 'warn');
                        return;
                    }
                    done += chunkLen;
                    const dt = Math.max(0.001, (performance.now() - t0) / 1000);
                    setProgress((done / length) * 100, `Blank check ${fmtHexAddr(start + done)} / ${fmtHexAddr(start + length)}`, `${((done / 1024) / dt).toFixed(0)} KB/s`);
                }
                const elapsed = ((performance.now() - t0) / 1000).toFixed(2);
                setProgress(100, `Chip/Range is BLANK (all 0xFF, ${elapsed}s)`);
                appendLog(`Blank check PASS (${length.toLocaleString()} B all 0xFF in ${elapsed}s)`, 'ok');
            } catch (e) {
                if (e.name === 'AbortError') {
                    setProgress(0, 'Blank check cancelled.');
                    appendLog('Blank check cancelled.', 'warn');
                } else {
                    setProgress(0, `Blank check error: ${e.message}`);
                    appendLog(`Blank check error: ${e.message}`, 'err');
                }
            } finally {
                activeAbort = null;
                setBusy(false);
            }
        }

        async function runErase(mode) {
            const addr4 = getEffectiveAddr4();
            const start = parseAddress(inpStartAddr.value, 0);
            if (mode === 'chip') {
                if (!confirm('Erase the ENTIRE SPI flash chip? All data will be lost.')) return;
            }
            activeAbort = new AbortController();
            const signal = activeAbort.signal;
            const t0 = performance.now();

            try {
                setBusy(true);
                if (mode === 'range') {
                    const { start: rStart, length: rLen } = getOperationRange(false);
                    appendLog(`Erasing range ${fmtHexAddr(rStart)}..${fmtHexAddr(rStart + rLen)}...`);
                    await eraseAddressRange(rStart, rLen, addr4, signal, 0, 100);
                    const elapsed = ((performance.now() - t0) / 1000).toFixed(2);
                    setProgress(100, `Range erase complete (${elapsed}s)`);
                    appendLog(`Range erase complete in ${elapsed}s`, 'ok');
                } else {
                    const targetAddr = mode === 'chip' ? 0 : (mode === 'block64' ? (start & ~0xFFFF) : (start & ~0xFFF));
                    appendLog(`Starting ${mode} erase${mode === 'chip' ? '' : ` at ${fmtHexAddr(targetAddr)}`}...`);
                    setProgress(15, `Erasing (${mode})...`);
                    const res = await transport().erase(mode, targetAddr, addr4, signal);
                    if (!res.ok) throw new Error(res.err || 'Erase failed to start');
                    await waitFlashReady(signal, `Erasing ${mode}`, t0);
                    const elapsed = ((performance.now() - t0) / 1000).toFixed(2);
                    setProgress(100, `Erase (${mode}) complete (${elapsed}s)`);
                    appendLog(`Erase (${mode}) finished in ${elapsed}s`, 'ok');
                }
                renderSrView();
                updateChipSummaryUi();
            } catch (e) {
                if (e.name === 'AbortError') {
                    setProgress(0, 'Erase polling cancelled (chip may still be erasing internally).');
                    appendLog('Erase wait cancelled by user.', 'warn');
                } else {
                    setProgress(0, `Erase failed: ${e.message}`);
                    appendLog(`Erase failed: ${e.message}`, 'err');
                }
            } finally {
                activeAbort = null;
                setBusy(false);
            }
        }

        function handleLoadFile(file) {
            if (!file) return;
            const reader = new FileReader();
            reader.onload = () => {
                localBuffer = new Uint8Array(reader.result);
                localBufferBaseAddr = 0;
                localBufferName = file.name;
                updateFileInfoUi();
                appendLog(`Loaded file '${file.name}' (${localBuffer.length.toLocaleString()} B, CRC32 ${computeCrc32(localBuffer)})`, 'ok');
                if (hexSource === 'buffer') loadHexPage(0);
            };
            reader.readAsArrayBuffer(file);
        }

        // --- Event Wiring ---

        tabBtns.forEach(btn => {
            btn.addEventListener('click', () => {
                const target = btn.getAttribute('data-tab');
                tabBtns.forEach(b => b.classList.toggle('active', b === btn));
                tabPanels.forEach(p => p.classList.toggle('active', p.getAttribute('data-tab') === target));
                if (target === 'hex' && !hexPageBytes) loadHexPage(hexPageAddr);
                if (target === 'sr') renderSrView();
            });
        });

        chBtns.forEach(btn => {
            btn.addEventListener('click', () => {
                const idx = parseInt(btn.getAttribute('data-ch'), 10);
                selectChannel(idx, true);
            });
        });

        btnSim.classList.toggle('active', simMode);
        btnSim.addEventListener('click', () => {
            if (isBusy) return;
            simMode = !simMode;
            btnSim.classList.toggle('active', simMode);
            chStates.forEach(st => {
                st.chip = null;
                st.sfdpRaw = null;
                st.sfdpParsed = null;
                st.srValues = [0, 0, 0];
            });
            chip = null;
            sfdpRaw = null;
            sfdpParsed = null;
            hexPageBytes = null;
            updateChannelButtonsUi();
            updatePinHint();
            updateChipSummaryUi();
            appendLog(simMode ? 'Switched to Simulated Multi-Channel mode (CH0: W25Q128JV, CH1: MX25L8006E).' : 'Switched to Hardware SPI0 mode.');
            if (simMode) probeChip();
        });

        btnProbe.addEventListener('click', probeChip);
        [selBaud, selMode, selCs].forEach(el => {
            el.addEventListener('change', async () => {
                saveCurrentChannelState();
                try {
                    const r = await applySpiConfig();
                    appendLog(`CH${activeCh} SPI configured: ${(r.actual_baud / 1e6).toFixed(2)} MHz, Mode ${r.mode}, CS=GP${r.cs_gpio}`);
                } catch (e) {
                    appendLog(`SPI setup error: ${e.message}`, 'err');
                }
            });
        });

        [selOverrideSize, selOverridePage, chkAddr4].forEach(el => {
            el.addEventListener('change', () => updateChipSummaryUi());
        });

        selRangeMode.addEventListener('change', () => {
            const custom = selRangeMode.value === 'custom';
            inpStartAddr.disabled = !custom;
            inpLength.disabled = !custom;
        });

        dropZone.addEventListener('click', () => fileInput.click());
        dropZone.addEventListener('dragover', (e) => { e.preventDefault(); dropZone.classList.add('dragover'); });
        dropZone.addEventListener('dragleave', () => dropZone.classList.remove('dragover'));
        dropZone.addEventListener('drop', (e) => {
            e.preventDefault();
            dropZone.classList.remove('dragover');
            if (e.dataTransfer.files && e.dataTransfer.files[0]) handleLoadFile(e.dataTransfer.files[0]);
        });
        fileInput.addEventListener('change', () => {
            if (fileInput.files && fileInput.files[0]) handleLoadFile(fileInput.files[0]);
            fileInput.value = '';
        });

        btnRead.addEventListener('click', runReadOperation);
        btnWrite.addEventListener('click', runWriteOperation);
        btnVerify.addEventListener('click', runVerifyOperation);
        btnBlank.addEventListener('click', runBlankCheck);

        btnSaveBin.addEventListener('click', () => {
            if (!localBuffer) return;
            downloadBlob(new Blob([localBuffer], { type: 'application/octet-stream' }), localBufferName || 'flash_dump.bin');
        });
        btnSaveHex.addEventListener('click', () => {
            if (!localBuffer) return;
            const ihex = toIntelHex(localBuffer, localBufferBaseAddr);
            const name = (localBufferName || 'flash_dump').replace(/\.bin$/i, '') + '.hex';
            downloadBlob(new Blob([ihex], { type: 'text/plain' }), name);
        });

        btnErase4k.addEventListener('click', () => runErase('sector'));
        btnErase64k.addEventListener('click', () => runErase('block64'));
        btnEraseRange.addEventListener('click', () => runErase('range'));
        btnEraseChip.addEventListener('click', () => runErase('chip'));

        btnCancel.addEventListener('click', () => {
            if (activeAbort) activeAbort.abort();
        });

        // Hex Viewer controls
        hexSrcBtns.forEach(btn => {
            btn.addEventListener('click', () => {
                hexSource = btn.getAttribute('data-src');
                hexSrcBtns.forEach(b => b.classList.toggle('active', b === btn));
                loadHexPage(0);
            });
        });

        btnHexGo.addEventListener('click', () => {
            const target = parseAddress(hexAddrInp.value, 0);
            loadHexPage(target).then(() => {
                hexSelectedOffset = target - hexPageAddr;
                if (hexSelectedOffset >= 0 && hexPageBytes && hexSelectedOffset < hexPageBytes.length) {
                    renderHexGrid();
                }
            });
        });
        hexAddrInp.addEventListener('keydown', (e) => { if (e.key === 'Enter') btnHexGo.click(); });
        btnHexFirst.addEventListener('click', () => loadHexPage(0));
        btnHexPrev.addEventListener('click', () => loadHexPage(Math.max(0, hexPageAddr - HEX_PAGE_SIZE)));
        btnHexNext.addEventListener('click', () => loadHexPage(hexPageAddr + HEX_PAGE_SIZE));
        btnHexLast.addEventListener('click', () => loadHexPage(Math.max(0, getHexTotalSize() - 1)));
        btnHexReload.addEventListener('click', () => loadHexPage(hexPageAddr));

        btnHexFind.addEventListener('click', () => {
            const q = (hexSearchInp.value || '').trim();
            if (!q || !hexPageBytes) return;
            let needle = null;
            if (/^0x/i.test(q) || (/^[0-9a-fA-F\s]+$/.test(q) && q.replace(/\s+/g, '').length >= 2 && q.replace(/\s+/g, '').length % 2 === 0)) {
                needle = hexToBytes(q.replace(/^0x/i, ''));
            }
            if (!needle || needle.length === 0) {
                needle = new TextEncoder().encode(q);
            }
            const startIdx = hexSelectedOffset >= 0 ? hexSelectedOffset + 1 : 0;
            let found = -1;
            for (let pass = 0; pass < 2 && found < 0; pass++) {
                const from = pass === 0 ? startIdx : 0;
                const to = pass === 0 ? hexPageBytes.length - needle.length : Math.min(startIdx, hexPageBytes.length - needle.length);
                for (let i = from; i <= to; i++) {
                    let ok = true;
                    for (let j = 0; j < needle.length; j++) {
                        const b = hexEditedMap.has(i + j) ? hexEditedMap.get(i + j) : hexPageBytes[i + j];
                        if (b !== needle[j]) { ok = false; break; }
                    }
                    if (ok) { found = i; break; }
                }
            }
            if (found >= 0) {
                hexSelectedOffset = found;
                renderHexGrid();
                const selEl = hexGrid.querySelector('.fp-hex-byte.sel');
                if (selEl) selEl.scrollIntoView({ block: 'center' });
            } else {
                appendLog(`Pattern "${q}" not found in current 4 KiB page.`, 'warn');
            }
        });
        hexSearchInp.addEventListener('keydown', (e) => { if (e.key === 'Enter') btnHexFind.click(); });

        btnHexDiscard.addEventListener('click', () => {
            hexEditedMap.clear();
            renderHexGrid();
        });

        btnHexPatch.addEventListener('click', async () => {
            if (!hexPageBytes || hexEditedMap.size === 0 || hexSource !== 'chip') return;
            if (!confirm(`Patch ${hexEditedMap.size} byte(s) in 4 KiB sector ${fmtHexAddr(hexPageAddr)}? (Erases and rewrites this sector)`)) return;
            const patched = new Uint8Array(hexPageBytes);
            hexEditedMap.forEach((v, k) => { patched[k] = v; });
            try {
                setBusy(true);
                const res = await transport().write(hexPageAddr, patched, {
                    page: getEffectivePageSize(),
                    addr4: getEffectiveAddr4(),
                    erase: true
                });
                if (!res.ok) throw new Error(res.err || 'Patch failed');
                hexEditedMap.clear();
                appendLog(`Patched sector ${fmtHexAddr(hexPageAddr)} (${patched.length} B)`, 'ok');
                await loadHexPage(hexPageAddr);
            } catch (e) {
                appendLog(`Sector patch failed: ${e.message}`, 'err');
            } finally {
                setBusy(false);
            }
        });

        // SFDP reload
        btnSfdpReload.addEventListener('click', async () => {
            try {
                setBusy(true);
                const res = await transport().sfdp();
                if (!res.ok) throw new Error(res.err || 'SFDP read failed');
                sfdpRaw = hexToBytes(res.data);
                sfdpParsed = parseSfdp(sfdpRaw);
                renderSfdpView();
                updateChipSummaryUi();
                appendLog(sfdpParsed ? `SFDP v${sfdpParsed.rev} decoded.` : 'No SFDP header found.', sfdpParsed ? 'ok' : 'warn');
            } catch (e) {
                appendLog(`SFDP read error: ${e.message}`, 'err');
            } finally {
                setBusy(false);
            }
        });

        // SR & Debug controls
        btnSrRead.addEventListener('click', async () => {
            try {
                setBusy(true);
                const sr = await transport().sr();
                if (!sr.ok) throw new Error(sr.err || 'SR read failed');
                srValues = [sr.sr1, sr.sr2, sr.sr3];
                renderSrView();
                updateChipSummaryUi();
                appendLog(`Read SR1=0x${sr.sr1.toString(16).toUpperCase().padStart(2, '0')} SR2=0x${sr.sr2.toString(16).toUpperCase().padStart(2, '0')} SR3=0x${sr.sr3.toString(16).toUpperCase().padStart(2, '0')}`, 'ok');
            } catch (e) {
                appendLog(`SR read error: ${e.message}`, 'err');
            } finally {
                setBusy(false);
            }
        });

        btnSrUnlock.addEventListener('click', async () => {
            try {
                setBusy(true);
                const res = await transport().unlock();
                if (!res.ok) throw new Error(res.err || 'Unlock failed');
                srValues = [res.sr1, res.sr2, res.sr3];
                renderSrView();
                updateChipSummaryUi();
                appendLog(`Global unlock + clear SR1 done (SR1=0x${res.sr1.toString(16).toUpperCase().padStart(2, '0')})`, 'ok');
            } catch (e) {
                appendLog(`Unlock error: ${e.message}`, 'err');
            } finally {
                setBusy(false);
            }
        });

        btnSoftReset.addEventListener('click', async () => {
            try {
                setBusy(true);
                const res = await transport().reset();
                appendLog(res.msg || 'Soft reset sent (66h + 99h)', 'ok');
            } catch (e) {
                appendLog(`Soft reset error: ${e.message}`, 'err');
            } finally {
                setBusy(false);
            }
        });

        $$('.fp-dbg-preset').forEach(btn => {
            btn.addEventListener('click', () => {
                dbgTxInp.value = btn.getAttribute('data-tx') || '';
                dbgRlenInp.value = btn.getAttribute('data-rlen') || '0';
                btnDbgSend.click();
            });
        });

        btnDbgSend.addEventListener('click', async () => {
            const txHex = (dbgTxInp.value || '').replace(/[^0-9A-Fa-f]/g, '').toUpperCase();
            const rlen = Math.max(0, Math.min(256, parseInt(dbgRlenInp.value, 10) || 0));
            if (txHex.length % 2 !== 0) {
                appendLog('Debug TX must contain full hex byte pairs.', 'err');
                return;
            }
            try {
                setBusy(true);
                const res = await transport().xfer(txHex, rlen);
                if (!res.ok) throw new Error(res.err || 'SPI xfer failed');
                const row = document.createElement('div');
                row.className = 'fp-log-line fp-log-ok';
                const spacedRx = (res.rx || '').replace(/(..)/g, '$1 ').trim();
                const spacedTx = txHex.replace(/(..)/g, '$1 ').trim();
                row.textContent = `TX [${spacedTx || '-'}] -> RX (${res.rx_len}B): ${spacedRx || '(none)'}`;
                dbgLog.appendChild(row);
                dbgLog.scrollTop = dbgLog.scrollHeight;
            } catch (e) {
                appendLog(`SPI debug error: ${e.message}`, 'err');
            } finally {
                setBusy(false);
            }
        });

        // Initial info load
        transport().info().then(info => {
            if (info && info.ok) {
                hwPinInfo = info;
                const defaultOpt = selCs.querySelector('option[value="-1"]');
                if (defaultOpt) defaultOpt.textContent = `SPI CS (GP${info.default_cs})`;
                if (Array.isArray(info.channels)) {
                    info.channels.forEach((c, idx) => {
                        if (chStates[idx]) {
                            chStates[idx].cs = c.cs_idx;
                            chStates[idx].baud = c.baud;
                            chStates[idx].mode = c.mode;
                        }
                    });
                    selBaud.value = String(chStates[activeCh].baud);
                    selMode.value = String(chStates[activeCh].mode);
                    selCs.value = String(chStates[activeCh].cs);
                }
                updatePinHint();
            }
        }).catch(() => updatePinHint());

        updateChannelButtonsUi();
        updateChipSummaryUi();
        updateFileInfoUi();
        renderSrView();

        if (simMode) {
            appendLog('Local preview detected: Simulated W25Q128JV mode enabled.');
            probeChip();
        } else {
            appendLog('Ready. Wire SPI NOR flash to SPI0 and click "Probe Chip".');
        }

        return () => {
            if (activeAbort) activeAbort.abort();
        };
    }

    window.initFlashProgrammer = initFlashProgrammer;
})();
