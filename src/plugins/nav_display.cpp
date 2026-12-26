#include "config_manager.h"
#include "nav_display.h"
#include "taxi_nav.h"
#include "imgui_manager.h"
#include "logger.h"
#include "plane_assets.h"
#include "plane_icon2d.h"
#include "plane_render3d.h"
#include <XPLMNavigation.h>
#include <XPLMGraphics.h>
#include <XPLMDataAccess.h>
#include <XPLMUtilities.h>
#include <XPLMScenery.h>
#include "zlib/zlib.h"
#include <imgui.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <sstream>
#include <fstream>
#include <queue>
#include <algorithm>
#include <cctype>
#include <chrono>
#include <windows.h>

#undef min
#undef max

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace ISFP {

NavDisplayManager* g_navdisplay = nullptr;
std::atomic<bool> g_navdisplay_enabled{false};

// ==================== Geo.ISFP-cPak v3 container reader (merged from nav_geo_pak) ====================

// ==================== CRC32 (zlib polynomial, for entry integrity) ==========
static unsigned long s_crcTable[256];
static bool s_crcTableInit = false;

static void BuildCrcTable(void) {
    for (unsigned int i = 0; i < 256; i++) {
        unsigned long c = i;
        for (int k = 0; k < 8; k++)
            c = (c & 1) ? (0xEDB88320UL ^ (c >> 1)) : (c >> 1);
        s_crcTable[i] = c;
    }
    s_crcTableInit = true;
}

// zlib's crc32 symbol (inflate.c references it); the vendored zlib subset
// ships without crc32.c, so provide it exactly like ISFP-eLink does
extern "C" uLong ZEXPORT crc32(uLong crc, const Bytef* buf, uInt len) {
    if (!s_crcTableInit) BuildCrcTable();
    unsigned long c = (unsigned long)crc ^ 0xFFFFFFFFUL;
    for (uInt i = 0; i < len; i++)
        c = s_crcTable[(c ^ buf[i]) & 0xFF] ^ (c >> 8);
    return (uLong)(c ^ 0xFFFFFFFFUL);
}

// ==================== SHA-256 (FIPS 180-4) ==================================
class Sha256 {
public:
    Sha256() { reset(); }
    void reset() {
        h_[0] = 0x6a09e667u; h_[1] = 0xbb67ae85u;
        h_[2] = 0x3c6ef372u; h_[3] = 0xa54ff53au;
        h_[4] = 0x510e527fu; h_[5] = 0x9b05688cu;
        h_[6] = 0x1f83d9abu; h_[7] = 0x5be0cd19u;
        len_ = 0;
        buf_len_ = 0;
    }
    void update(const unsigned char* d, size_t n) {
        len_ += n;
        while (n > 0) {
            size_t take = (64 - buf_len_ < n) ? 64 - buf_len_ : n;
            memcpy(buf_ + buf_len_, d, take);
            buf_len_ += take;
            d += take;
            n -= take;
            if (buf_len_ == 64) { compress(buf_); buf_len_ = 0; }
        }
    }
    void final(unsigned char out[32]) {
        const unsigned long long bits = len_ * 8;
        unsigned char pad[72];
        size_t padlen = (buf_len_ < 56) ? 64 - buf_len_ : 128 - buf_len_;
        memset(pad, 0, sizeof(pad));
        pad[0] = 0x80;
        for (int i = 0; i < 8; ++i)
            pad[padlen - 8 + i] = (unsigned char)(bits >> (56 - 8 * i));
        const unsigned char* d = pad;
        size_t n = padlen;
        while (n > 0) {
            size_t take = (64 - buf_len_ < n) ? 64 - buf_len_ : n;
            memcpy(buf_ + buf_len_, d, take);
            buf_len_ += take;
            d += take;
            n -= take;
            if (buf_len_ == 64) { compress(buf_); buf_len_ = 0; }
        }
        for (int i = 0; i < 8; ++i) {
            out[i * 4] = (unsigned char)((h_[i] >> 24) & 0xff);
            out[i * 4 + 1] = (unsigned char)((h_[i] >> 16) & 0xff);
            out[i * 4 + 2] = (unsigned char)((h_[i] >> 8) & 0xff);
            out[i * 4 + 3] = (unsigned char)(h_[i] & 0xff);
        }
    }
    void digest(const void* a, size_t alen, const void* b, size_t blen,
                const void* c, size_t clen, unsigned char out[32]) {
        reset();
        if (a && alen) update((const unsigned char*)a, alen);
        if (b && blen) update((const unsigned char*)b, blen);
        if (c && clen) update((const unsigned char*)c, clen);
        final(out);
    }

private:
    static unsigned int rotr(unsigned int v, int n) {
        return (v >> n) | (v << (32 - n));
    }
    void compress(const unsigned char* p) {
        static const unsigned int K[64] = {
            0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u,
            0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
            0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u,
            0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
            0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu,
            0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
            0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u,
            0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
            0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u,
            0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
            0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u,
            0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
            0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u,
            0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
            0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u,
            0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u};
        unsigned int w[64];
        for (int i = 0; i < 16; ++i)
            w[i] = ((unsigned int)p[i * 4] << 24) |
                   ((unsigned int)p[i * 4 + 1] << 16) |
                   ((unsigned int)p[i * 4 + 2] << 8) |
                   ((unsigned int)p[i * 4 + 3]);
        for (int i = 16; i < 64; ++i) {
            unsigned int s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
            unsigned int s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16] + s0 + w[i - 7] + s1;
        }
        unsigned int a = h_[0], b = h_[1], c = h_[2], d = h_[3];
        unsigned int e = h_[4], f = h_[5], g = h_[6], h = h_[7];
        for (int i = 0; i < 64; ++i) {
            unsigned int S1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
            unsigned int ch = (e & f) ^ ((~e) & g);
            unsigned int t1 = h + S1 + ch + K[i] + w[i];
            unsigned int S0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
            unsigned int maj = (a & b) ^ (a & c) ^ (b & c);
            unsigned int t2 = S0 + maj;
            h = g; g = f; f = e; e = d + t1;
            d = c; c = b; b = a; a = t1 + t2;
        }
        h_[0] += a; h_[1] += b; h_[2] += c; h_[3] += d;
        h_[4] += e; h_[5] += f; h_[6] += g; h_[7] += h;
    }
    unsigned int h_[8];
    unsigned long long len_;
    unsigned char buf_[64];
    size_t buf_len_;
};

// ==================== HMAC-SHA256 (RFC 2104, incremental) ===================
class HmacSha256 {
public:
    HmacSha256(const unsigned char* key, size_t klen) {
        unsigned char k0[64];
        memset(k0, 0, sizeof(k0));
        if (klen > 64) {
            Sha256 h;
            h.update(key, klen);
            h.final(k0);
        } else {
            memcpy(k0, key, klen);
        }
        for (int i = 0; i < 64; ++i) {
            ipad_[i] = k0[i] ^ 0x36;
            opad_[i] = k0[i] ^ 0x5c;
        }
        inner_.update(ipad_, 64);
    }
    void update(const unsigned char* d, size_t n) { inner_.update(d, n); }
    void final(unsigned char out[32]) {
        unsigned char ih[32];
        inner_.final(ih);
        Sha256 outer;
        outer.update(opad_, 64);
        outer.update(ih, 32);
        outer.final(out);
    }

private:
    Sha256 inner_;
    unsigned char ipad_[64];
    unsigned char opad_[64];
};

// ==================== ChaCha20 (RFC 7539, counter from 1) ===================
static unsigned int ReadLe32(const unsigned char* p) {
    return (unsigned int)p[0] | ((unsigned int)p[1] << 8) |
           ((unsigned int)p[2] << 16) | ((unsigned int)p[3] << 24);
}

static void ChaCha20Block(const unsigned char key[32], const unsigned char nonce[12],
                          unsigned int counter, unsigned char out[64]) {
    static const char SIGMA[16] = {'e', 'x', 'p', 'a', 'n', 'd', ' ', '3',
                                   '2', '-', 'b', 'y', 't', 'e', ' ', 'k'};
    unsigned int st[16];
    st[0] = ReadLe32((const unsigned char*)SIGMA);
    st[1] = ReadLe32((const unsigned char*)SIGMA + 4);
    st[2] = ReadLe32((const unsigned char*)SIGMA + 8);
    st[3] = ReadLe32((const unsigned char*)SIGMA + 12);
    for (int i = 0; i < 8; i++)
        st[4 + i] = ReadLe32(key + i * 4);
    st[12] = counter;
    st[13] = ReadLe32(nonce);
    st[14] = ReadLe32(nonce + 4);
    st[15] = ReadLe32(nonce + 8);

    unsigned int x[16];
    memcpy(x, st, sizeof(x));
    // QR 与 ISFPCore ic_chacha20_block 逐行一致, 均为 RFC 8439 标准实现,
    // 两端必须保持同步
#define QR(a, b, c, d)                         \
    {                                          \
        a += b; d ^= a; d = (d << 16) | (d >> 16); \
        c += d; b ^= c; b = (b << 12) | (b >> 20); \
        a += b; d ^= a; d = (d << 8) | (d >> 24);  \
        c += d; b ^= c; b = (b << 7) | (b >> 25);  \
    }
    for (int i = 0; i < 10; i++) {
        QR(x[0], x[4], x[8], x[12]);
        QR(x[1], x[5], x[9], x[13]);
        QR(x[2], x[6], x[10], x[14]);
        QR(x[3], x[7], x[11], x[15]);
        QR(x[0], x[5], x[10], x[15]);
        QR(x[1], x[6], x[11], x[12]);
        QR(x[2], x[7], x[8], x[13]);
        QR(x[3], x[4], x[9], x[14]);
    }
#undef QR
    for (int i = 0; i < 16; i++) {
        unsigned int v = x[i] + st[i];
        out[i * 4] = (unsigned char)(v & 0xff);
        out[i * 4 + 1] = (unsigned char)((v >> 8) & 0xff);
        out[i * 4 + 2] = (unsigned char)((v >> 16) & 0xff);
        out[i * 4 + 3] = (unsigned char)((v >> 24) & 0xff);
    }
}

static void ChaCha20Crypt(unsigned char* data, size_t len,
                          const unsigned char key[32], const unsigned char nonce[12]) {
    unsigned char ks[64];
    unsigned int counter = 1;
    size_t off = 0;
    while (off < len) {
        ChaCha20Block(key, nonce, counter, ks);
        counter++;
        size_t n = len - off < 64 ? len - off : 64;
        for (size_t i = 0; i < n; i++)
            data[off + i] ^= ks[i];
        off += n;
    }
}

// salt -> nonce derivation (FNV-1a then 12 mixing rounds; matches GDE)
static void DeriveNonce(const unsigned char* salt, size_t saltLen, unsigned char nonce[12]) {
    unsigned int h = 2166136261u;
    for (size_t i = 0; i < saltLen; i++) {
        h ^= salt[i];
        h *= 16777619u;
    }
    for (int i = 0; i < 12; i++) {
        h = h * 16777619u + 0x9e3779b9u;
        nonce[i] = (unsigned char)((h >> 13) & 0xff);
    }
}

// ==================== v3 sharded release key ================================
// 分片不落 .data 段: 二进制只存 8 字节种子, 分片值 = SHA-256("ISFP-shard" ‖
// 种子 ‖ 域) 运行时展开 — 与 GDE (gde/cpak.cpp SEED_A/SEED_N + editor.cpp
// SEED_B) 逐字节一致。
static const unsigned char SEED_A[8] = {
    0xb6, 0x90, 0x25, 0xa3, 0x62, 0x3c, 0xec, 0x2b};
static const unsigned char SEED_B[8] = {
    0xda, 0xfa, 0xe5, 0xfc, 0x6e, 0x60, 0xc1, 0xb3};
static const unsigned char SEED_N[8] = {
    0xbb, 0xe7, 0x17, 0x85, 0x8a, 0x90, 0x33, 0xed};

static void ExpandShard(const unsigned char seed[8], const char* domain,
                        unsigned char out[32]) {
    Sha256 h;
    h.update((const unsigned char*)"ISFP-shard", 10);
    h.update(seed, 8);
    h.update((const unsigned char*)domain, strlen(domain));
    h.final(out);
}

// 发布密钥 RK: SHA-256("ISFP-GeoPak-3" ‖ SHARD_A ‖ NONCE_A(12) ‖ shardB)
static void ReleaseKey(unsigned char rk[32]) {
    unsigned char sa[32], sn[32], sb[32];
    ExpandShard(SEED_A, "shardA", sa);
    ExpandShard(SEED_N, "nonceA", sn);
    ExpandShard(SEED_B, "shardB", sb);
    Sha256 h;
    h.update((const unsigned char*)"ISFP-GeoPak-3", 13);
    h.update(sa, 32);
    h.update(sn, 12);
    h.update(sb, 32);
    h.final(rk);
}

// 包认证密钥 mk: SHA-256("ISFP-cPak-mac" ‖ RK)
static void MacKey(unsigned char mk[32]) {
    unsigned char rk[32];
    ReleaseKey(rk);
    Sha256 h;
    h.update((const unsigned char*)"ISFP-cPak-mac", 13);
    h.update(rk, 32);
    h.final(mk);
    memset(rk, 0, sizeof(rk));
}

// ==================== helpers ===============================================

static std::wstring Utf8ToWide(const std::string& s) {
    int n = MultiByteToWideChar(CP_UTF8, 0, s.c_str(), (int)s.size(), nullptr, 0);
    if (n <= 0) return std::wstring();
    std::wstring w((size_t)n, L'\0');
    MultiByteToWideChar(CP_UTF8, 0, s.c_str(), (int)s.size(), &w[0], n);
    return w;
}

// Inflate a qCompress payload: [4-byte BE raw size][zlib stream]
static bool InflateQCompress(const unsigned char* in, size_t inLen, std::string& out) {
    if (inLen <= 4) return false;
    z_stream zs;
    memset(&zs, 0, sizeof(zs));
    if (inflateInit(&zs) != Z_OK) return false;
    zs.next_in = (Bytef*)(in + 4);
    zs.avail_in = (uInt)(inLen - 4);

    bool ok = true;
    char buf[65536];
    for (;;) {
        zs.next_out = (Bytef*)buf;
        zs.avail_out = sizeof(buf);
        size_t inBefore = zs.avail_in;
        int r = inflate(&zs, Z_NO_FLUSH);
        size_t produced = sizeof(buf) - zs.avail_out;
        out.append(buf, produced);
        if (r == Z_STREAM_END) break;
        if (r != Z_OK && r != Z_BUF_ERROR) { ok = false; break; }
        // Z_BUF_ERROR with no progress: neither input nor output space left
        if (r == Z_BUF_ERROR && produced == 0 && inBefore == zs.avail_in) {
            ok = false;
            break;
        }
    }
    inflateEnd(&zs);
    return ok;
}

// ==================== NavGeoPak =============================================

bool NavGeoPak::Open(const std::string& pakPathUtf8) {
    Close();
    // 每个失败分支标注阶段, 便于日志定位
    auto fail = [](const char* stage) {
        Logger::Main((std::string)"ISFP-xLink:NavGeoPak:Open失败 stage=" + stage + " build=" + __TIME__ + "\n");
        return false;
    };

    HANDLE h = CreateFileW(Utf8ToWide(pakPathUtf8).c_str(), GENERIC_READ,
                           FILE_SHARE_READ, NULL, OPEN_EXISTING,
                           FILE_ATTRIBUTE_NORMAL, NULL);
    if (h == INVALID_HANDLE_VALUE) return fail("open");

    LARGE_INTEGER szli;
    if (!GetFileSizeEx(h, &szli) || szli.QuadPart < 60) {
        CloseHandle(h);
        return fail("size");
    }
    const long long fsize = szli.QuadPart;
    const long long macLen = 32;             // trailing HMAC-SHA256
    const long long bodyAndHead = fsize - macLen;

    // ---- one streaming pass: HMAC over [0, fsize-32), capture the header --
    // Constant memory: 1 MB I/O buffer, nothing but the hash state retained.
    // ISFPCore 的 ic_pack_mac 把 HMAC 参数写反 (key=包内容, msg=mk), 仅支持
    // 这一形态: key = SHA256(包内容), msg = mk
    unsigned char mk[32];
    MacKey(mk);
    Sha256 contentHash;
    unsigned char hdr[512] = {};
    size_t hdrGot = 0;
    std::vector<unsigned char> iobuf(1u << 20);
    LARGE_INTEGER pos;
    pos.QuadPart = 0;
    SetFilePointerEx(h, pos, NULL, FILE_BEGIN);
    long long remaining = bodyAndHead;
    long long done = 0;
    bool readOk = true;
    while (remaining > 0) {
        DWORD want = (DWORD)std::min<long long>(remaining, (long long)iobuf.size());
        DWORD rd = 0;
        if (!ReadFile(h, iobuf.data(), want, &rd, NULL) || rd == 0) {
            readOk = false;
            Logger::Main("ISFP-xLink:NavGeoPak:io\xe8\xaf\xbb\xe5\xa4\xb1\xe8\xb4\xa5 done=" +
                         std::to_string(done) + "/" + std::to_string(bodyAndHead) +
                         " want=" + std::to_string(want) + " err=" +
                         std::to_string((int)GetLastError()) + "\n");
            break;
        }
        contentHash.update(iobuf.data(), rd);
        if (done < (long long)sizeof(hdr)) {
            size_t take = (size_t)std::min<long long>((long long)rd,
                                                      (long long)sizeof(hdr) - done);
            memcpy(hdr + done, iobuf.data(), take);
            hdrGot = done + take;
        }
        done += rd;
        remaining -= rd;
    }
    unsigned char fileMac[32];
    DWORD rd = 0;
    if (readOk) {
        if (!ReadFile(h, fileMac, macLen, &rd, NULL) || rd != macLen) {
            readOk = false;
            Logger::Main("ISFP-xLink:NavGeoPak:io MAC\xe8\xaf\xbb\xe5\xa4\xb1\xe8\xb4\xa5 err=" +
                         std::to_string((int)GetLastError()) + "\n");
        }
    }
    CloseHandle(h);
    if (!readOk) return fail("io");

    unsigned char contentKey[32];
    contentHash.final(contentKey);
    HmacSha256 swapped(contentKey, 32);
    swapped.update(mk, 32);
    unsigned char mac[32];
    swapped.final(mac);
    unsigned char diff = 0; // constant-time compare
    for (int i = 0; i < 32; ++i)
        diff |= (unsigned char)(mac[i] ^ fileMac[i]);
    if (diff != 0) return fail("maccheck"); // pack tampered or from another key generation

    // ---- header: unwrap the per-pack content key CK ------------------------
    // 头部最小长度放宽到 60: klen/clen 的真实边界由下方动态校验保证
    // (13B 魔数包的最小合法头是 73 字节, 74 会误拒)
    if (hdrGot < 60) return fail("mac");
    // v3 魔数双形态:
    //   "ISFP-Geo-2026!" 14B — ISFPCore 导出器 / keys/geo_pak.py 现行
    //   "ISFP-GeoPak-3!"  14B — v3 旧魔数 (迁移读, 与 geo_pak.py 一致)
    //   "ISFP-Geo-2026"  13B — GDE --export-cpak 存量包 (无尾 '!')
    // 三者头部/条目/HMAC 结构相同, 仅魔数长度决定 klen 字段偏移
    int off = 0;
    if (memcmp(hdr, "ISFP-Geo-2026!", 14) == 0 ||
        memcmp(hdr, "ISFP-GeoPak-3!", 14) == 0) {
        off = 14;
    } else if (memcmp(hdr, "ISFP-Geo-2026", 13) == 0) {
        off = 13; // 14B 形态已在上方匹配, 走到这里说明 hdr[13] != '!'
    } else {
        char hx[3 * 32 + 1] = {0};
        static const char* HEXD = "0123456789ABCDEF";
        int dumpn = (hdrGot < 32) ? (int)hdrGot : 32;
        for (int i = 0; i < dumpn; ++i) {
            hx[i * 3] = HEXD[hdr[i] >> 4];
            hx[i * 3 + 1] = HEXD[hdr[i] & 15];
            hx[i * 3 + 2] = ' ';
        }
        Logger::Main((std::string)"ISFP-xLink:NavGeoPak:hdr mismatch dump=" + hx + "\n");
        return fail("hdr");
    }
    int klen = 0;
    memcpy(&klen, hdr + off, 4);
    off += 4;
    if (klen <= 0 || klen > 4096 || off + klen + 8 > (int)hdrGot) return fail("magic");
    unsigned char wrapNonce[12];
    DeriveNonce(hdr + off, (size_t)klen, wrapNonce); // deriveNonce(kdfSalt)
    off += klen;
    int clen = 0;
    memcpy(&clen, hdr + off, 4);
    off += 4;
    if (clen != 32 || off + clen + 4 > (int)hdrGot) return fail("klen");
    {
        unsigned char rk[32];
        ReleaseKey(rk);
        // ckEnc 位于 [off, off+32), 与 ISFPCore ic_v3_unwrap_ck 对齐 (无 +4 偏移)
        ChaCha20Crypt(hdr + off, 32, rk, wrapNonce); // unwrap CK in place
        memcpy(ck_, hdr + off, 32);
        memset(rk, 0, sizeof(rk));
    }
    ck_valid_ = true;
    off += clen;

    int cnt = 0;
    memcpy(&cnt, hdr + off, 4);
    off += 4;
    if (cnt <= 0 || cnt > 1000000) return fail("clen");
    const long long headEnd = off;

    // ---- index: one windowed read (entries are ~42 bytes each) -------------
    long long want = headEnd + (long long)cnt * 64 + 1024;
    if (want > fsize) want = fsize;
    if (want < headEnd) return fail("count");
    std::vector<unsigned char> idx((size_t)(want - headEnd));
    HANDLE h2 = CreateFileW(Utf8ToWide(pakPathUtf8).c_str(), GENERIC_READ,
                            FILE_SHARE_READ, NULL, OPEN_EXISTING,
                            FILE_ATTRIBUTE_NORMAL, NULL);
    if (h2 == INVALID_HANDLE_VALUE) return fail("idxwin");
    pos.QuadPart = headEnd;
    bool ok = SetFilePointerEx(h2, pos, NULL, FILE_BEGIN);
    rd = 0;
    if (ok && !idx.empty())
        ok = ReadFile(h2, idx.data(), (DWORD)idx.size(), &rd, NULL) && rd > 0;
    CloseHandle(h2);
    if (!ok) return fail("idx_open");

    int ioff = 0;
    std::vector<Entry> entries;
    entries.reserve((size_t)cnt);
    for (int i = 0; i < cnt; ++i) {
        if (ioff + 2 > (int)idx.size()) return fail("idx_read");
        short nl = 0;
        memcpy(&nl, idx.data() + ioff, 2);
        ioff += 2;
        if (nl < 0 || ioff + nl + 20 > (int)idx.size()) return fail("idx_entry");
        Entry e;
        e.name.assign((const char*)idx.data() + ioff, (size_t)nl);
        ioff += nl;
        memcpy(&e.offset, idx.data() + ioff, 8); ioff += 8;
        memcpy(&e.size, idx.data() + ioff, 8);   ioff += 8;
        memcpy(&e.crc, idx.data() + ioff, 4);    ioff += 4;
        if (e.size < 12 ||
            e.offset > (unsigned long long)bodyAndHead ||
            e.size > (unsigned long long)bodyAndHead ||
            e.offset + e.size > (unsigned long long)bodyAndHead)
            return fail("idx_entry");
        entries.push_back(std::move(e));
    }
    if (entries.empty()) return fail("bounds");

    // Collect "<ICAO>/<ICAO>.json" entries (3-4 letter upper alnum ICAO),
    // first entry wins per ICAO
    for (size_t i = 0; i < entries.size(); i++) {
        const std::string& name = entries[i].name;
        size_t slash = name.find('/');
        if (slash == std::string::npos || slash + 1 >= name.size()) continue;
        std::string icao = name.substr(0, slash);
        if (icao.size() < 3 || icao.size() > 4) continue;
        bool alnum = true;
        for (size_t k = 0; alnum && k < icao.size(); k++)
            alnum = isalnum((unsigned char)icao[k]) != 0;
        if (!alnum) continue;
        if (name.compare(slash + 1, icao.size(), icao) != 0) continue;
        if (name.compare(slash + 1 + icao.size(), 5, ".json") != 0) continue;
        for (auto& c : icao) c = (char)toupper((unsigned char)c);
        if (byIcao_.count(icao)) continue;
        byIcao_[icao] = index_.size();
        index_.push_back(entries[i]);
    }
    if (index_.empty()) return fail("entries");

    path_ = pakPathUtf8;
    return true;
}

void NavGeoPak::Close() {
    path_.clear();
    index_.clear();
    byIcao_.clear();
    memset(ck_, 0, sizeof(ck_));
    ck_valid_ = false;
}

const NavGeoPak::Entry* NavGeoPak::Find(const std::string& icao) const {
    auto it = byIcao_.find(icao);
    if (it == byIcao_.end()) return nullptr;
    return &index_[it->second];
}

bool NavGeoPak::ReadEntry(const Entry& e, std::string& out) const {
    out.clear();
    if (path_.empty() || !ck_valid_ || e.size < 12) return false;

    HANDLE h = CreateFileW(Utf8ToWide(path_).c_str(), GENERIC_READ, FILE_SHARE_READ,
                           NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
    if (h == INVALID_HANDLE_VALUE) return false;

    LARGE_INTEGER li;
    li.QuadPart = (long long)e.offset;
    std::vector<unsigned char> body((size_t)e.size);
    DWORD rd = 0;
    bool ok = SetFilePointerEx(h, li, NULL, FILE_BEGIN) &&
              ReadFile(h, body.data(), (DWORD)e.size, &rd, NULL) && rd == (DWORD)e.size;
    CloseHandle(h);
    if (!ok) return false;

    // body = nonce[12] || ChaCha20(qCompress(plain), CK, nonce)
    const unsigned char* nonce = body.data();
    ChaCha20Crypt(body.data() + 12, body.size() - 12, ck_, nonce);
    if (!InflateQCompress(body.data() + 12, body.size() - 12, out))
        return false;
    if (crc32(0, (const Bytef*)out.data(), (uInt)out.size()) != e.crc) {
        out.clear();
        return false;
    }
    return true;
}


static const double DEG2RAD = M_PI / 180.0;
static const double RAD2DEG = 180.0 / M_PI;
// Meters per degree (equirectangular approximation, fine for airport scale)
static double MetersPerDegLat() { return 111320.0; }
static double MetersPerDegLon(double lat) { return 111320.0 * std::cos(lat * DEG2RAD); }

NavDisplayManager::NavDisplayManager() = default;
NavDisplayManager::~NavDisplayManager() { Shutdown(); }

bool NavDisplayManager::Initialize() {
    if (initialized_) return true;
    initialized_ = true;

    // Airport data source: Geo.ISFP-cPak (GDE-packed GeoJSON, same
    // container as ISFP-eLink). Search order: Data folder at the plugin
    // root (the .xpl lives in win_x64, so strip one level), then
    // <XP root>/Data. No apt.dat / tgx fallback anymore.
    char xp_root[512] = { 0 };
    std::string pak_path;
    HMODULE self_mod = ::GetModuleHandleW(L"ISFP_xLink.xpl");
    if (self_mod) {
        wchar_t mod_path[MAX_PATH] = {};
        if (::GetModuleFileNameW(self_mod, mod_path, MAX_PATH)) {
            std::wstring dir(mod_path);
            size_t pos = dir.find_last_of(L'\\');
            if (pos != std::wstring::npos) {
                dir.resize(pos);                       // ...\ISFP_xLink\win_x64
                size_t pos2 = dir.find_last_of(L'\\');
                if (pos2 != std::wstring::npos) {
                    dir.resize(pos2);                  // ...\ISFP_xLink (plugin root)
                    std::wstring cand = dir + L"\\Data\\Geo.ISFP-cPak";
                    if (GetFileAttributesW(cand.c_str()) != INVALID_FILE_ATTRIBUTES) {
                        int nch = WideCharToMultiByte(CP_UTF8, 0, cand.c_str(),
                                                      (int)cand.size(), nullptr, 0,
                                                      nullptr, nullptr);
                        if (nch > 0) {
                            pak_path.resize(static_cast<size_t>(nch));
                            WideCharToMultiByte(CP_UTF8, 0, cand.c_str(), (int)cand.size(),
                                                &pak_path[0], nch, nullptr, nullptr);
                        }
                    }
                }
            }
        }
    }
    XPLMGetSystemPath(xp_root);
    if (pak_path.empty())
        pak_path = std::string(xp_root) + "Data\\Geo.ISFP-cPak";
    pak_path_ = pak_path; // 供 RequestAirport 按需重试打开
    if (pak_.Open(pak_path)) {
        Logger::Main("ISFP-xLink:NavDisplay:数据源已加载 " + pak_path +
                     " (" + std::to_string(pak_.Count()) + " 个机场)\n");
    } else {
        pak_.Close();
        // 区分两种失败: 文件真的不存在 vs 文件在但打开失败 (损坏/格式不符) —
        // 后者曾被打成 "未找到", 掩盖了部署包损坏的真相
        const bool file_exists = std::filesystem::exists(
            std::filesystem::u8path(pak_path));
        if (file_exists) {
            Logger::Main("ISFP-xLink:NavDisplay:数据源打开失败 (文件损坏或格式不符, 请重新打包/部署) " +
                         pak_path + "\n");
        } else {
            Logger::Main("ISFP-xLink:NavDisplay:未找到数据源 " + pak_path +
                         ", 机场平面地图将无数据\n");
        }
    }
    const PlaneAssetPaths& plane_paths = GetPlaneAssetPaths();
    plane_icon2d_ = std::make_unique<PlaneIcon2D>();
    plane_icon2d_->Initialize(plane_paths.icon_dir);
    plane_3d_ = std::make_unique<Plane3DRenderer>();
    plane_3d_->Initialize(plane_paths.model_dir);
    return true;
}

void NavDisplayManager::Shutdown() {
    if (!initialized_) return;
    parse_epoch_++;
    if (parse_thread_.joinable()) parse_thread_.join();
    if (plane_3d_) {
        plane_3d_->Shutdown();
        plane_3d_.reset();
    }
    if (plane_icon2d_) {
        plane_icon2d_->Shutdown();
        plane_icon2d_.reset();
    }
    initialized_ = false;
    Logger::Main("ISFP-xLink:NavDisplay:Manager shutdown\n");
}

// ==================== Airport Data Loading ====================

// Request async load of airport data for an ICAO
void NavDisplayManager::RequestAirport(const std::string& icao) {
    if (!initialized_ || loading_.load()) return;

    if (!pak_.IsOpen()) {
        // 数据源可能在启动后才导出/修复 — 按需重试打开 (MAC 校验兜底)
        if (pak_.Open(pak_path_)) {
            pak_warned_ = false;
            Logger::Main("ISFP-xLink:NavDisplay:数据源重试打开成功 (" +
                            std::to_string(pak_.Count()) + " 个机场)\n");
        } else {
            if (!pak_warned_) {
                pak_warned_ = true;
                Logger::Main("ISFP-xLink:NavDisplay:数据源未就绪, 无法加载 " + icao + "\n");
            }
            return;
        }
    }

    {
        std::lock_guard<std::mutex> lk(data_mutex_);
        if (icao == loaded_icao_ && airport_.valid) return; // already loaded
    }
    // Single-airport residency: destroy the current airport's Geo data
    // before extracting the next one from the pack.
    {
        std::lock_guard<std::mutex> lk(data_mutex_);
        airport_ = NavAirportData{};
        loaded_icao_.clear();
    }

    Logger::Main("ISFP-xLink:NavDisplay:开始加载机场数据 " + icao + "\n");
    loading_ = true;
    parse_epoch_++;
    unsigned int epoch = parse_epoch_;
    if (parse_thread_.joinable()) parse_thread_.join();
    parse_thread_ = std::thread(&NavDisplayManager::ParseWorker, this, icao, epoch);
}

// Reload the airport nearest to the aircraft (used on double-click reset so
// the view returns to the current airport)
void NavDisplayManager::ReloadCurrentAirport() {
    static XPLMDataRef dr_lat = XPLMFindDataRef("sim/flightmodel/position/latitude");
    static XPLMDataRef dr_lon = XPLMFindDataRef("sim/flightmodel/position/longitude");
    if (!dr_lat || !dr_lon) return;
    float lat = static_cast<float>(XPLMGetDatad(dr_lat));
    float lon = static_cast<float>(XPLMGetDatad(dr_lon));
    XPLMNavRef nav = XPLMFindNavAid(nullptr, nullptr, &lat, &lon, nullptr, xplm_Nav_Airport);
    if (nav == XPLM_NAV_NOT_FOUND) return;
    char icao_buf[32] = { 0 };
    XPLMGetNavAidInfo(nav, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr,
                      icao_buf, nullptr, nullptr);
    if (icao_buf[0])
        RequestAirport(icao_buf);
}

// ==================== Geo.ISFP-cPak data source ====================
// Airport geometry comes from the GDE-packed GeoJSON container at
// <XP root>/Data/Geo.ISFP-cPak (producer: ISFP-eLink tools/apt_to_geo.py).
// Feature mapping (same contract as ISFP-eLink TaxiGeoPak):
//   LineString kind=taxiway   -> taxi_segments + network_edges (routing)
//   Polygon   kind=runway     -> NavRunway centerline/width + ident
//   Polygon   kind=apron      -> pavement_segments (gray fill outlines)
//   Point     kind=stand      -> gates
//   Point     kind=taxi-label -> named_nodes

// Worker thread: read the ICAO entry from the pack and parse it
void NavDisplayManager::ParseWorker(NavDisplayManager* self, std::string icao, unsigned int epoch) {
    // 数据包读取/解析运行在工作线程: 任何异常飞出线程函数 =
    // std::terminate = 整个 X-Plane 崩溃 -> 顶层全捕获 (C2)
    try {
        if (!self->pak_.IsOpen()) {
            self->loading_ = false;
            return;
        }
        const NavGeoPak::Entry* e = self->pak_.Find(icao);
        if (!e) {
            Logger::Main("ISFP-xLink:NavDisplay:数据包中无机场 " + icao + "\n");
            self->loading_ = false;
            return;
        }
        if (epoch != self->parse_epoch_) { // stale worker
            self->loading_ = false;
            return;
        }

        std::string json_text;
        if (!self->pak_.ReadEntry(*e, json_text)) {
            Logger::Main("ISFP-xLink:NavDisplay:条目解包失败 " + icao + "\n");
            self->loading_ = false;
            return;
        }
        if (epoch != self->parse_epoch_) { // stale worker
            self->loading_ = false;
            return;
        }

        NavAirportData data;
        if (!ParseGeoJson(json_text, icao, data)) {
            Logger::Main("ISFP-xLink:NavDisplay:GeoJSON 解析失败 " + icao + "\n");
            self->loading_ = false;
            return;
        }

        {
            std::lock_guard<std::mutex> lk(self->data_mutex_);
            self->airport_ = data;
            self->loaded_icao_ = icao;
        }
        self->loading_ = false;
        Logger::Main("ISFP-xLink:NavDisplay:加载完成 " + icao +
                        " 跑道=" + std::to_string(data.runways.size()) +
                        " 网络段=" + std::to_string(data.taxi_segments.size()) +
                        " 机坪轮廓=" + std::to_string(data.pavement_segments.size()) +
                        " 机位=" + std::to_string(data.gates.size()) + " [Geo.ISFP-cPak]\n");

    } catch (const std::exception& e) {
        self->loading_ = false;
        Logger::Main((std::string)"ISFP-xLink:NavDisplay:解析线程异常 (已捕获): " + e.what() + "\n");
    } catch (...) {
        self->loading_ = false;
        Logger::Main("ISFP-xLink:NavDisplay:解析线程未知异常 (已捕获)\n");
    }
}

// Polygon rectangle -> runway centerline: direction and length from the
// longest ring edge, width from the shortest edge
static void RunwayFromRing(const json& ring, NavRunway& rw) {
    double clat = 0.0, clon = 0.0;
    int n = 0;
    double bestL = 0.0, dx = 0.0, dy = 0.0, minE = 1e18;
    for (size_t i = 0; i + 1 < ring.size(); ++i) {
        const json& p = ring[i];
        const json& q = ring[i + 1];
        if (!p.is_array() || p.size() < 2 || !q.is_array() || q.size() < 2) continue;
        double lo1 = p[0].get<double>(), la1 = p[1].get<double>();
        double lo2 = q[0].get<double>(), la2 = q[1].get<double>();
        double mlon = MetersPerDegLon(0.5 * (la1 + la2));
        double ex = (lo2 - lo1) * mlon, ny = (la2 - la1) * MetersPerDegLat();
        double len = std::sqrt(ex * ex + ny * ny);
        if (len > bestL) { bestL = len; dx = ex; dy = ny; }
        if (len > 0.5 && len < minE) minE = len;
        clat += la1;
        clon += lo1;
        ++n;
    }
    if (n < 3 || bestL < 1.0) return;
    clat /= n;
    clon /= n;
    double ux = dx / bestL, uy = dy / bestL; // unit (east, north)
    rw.width_m = (minE < 1e17) ? static_cast<float>(minE) : 45.0f;
    rw.lat1 = clat + 0.5 * uy * bestL / MetersPerDegLat();
    rw.lon1 = clon + 0.5 * ux * bestL / MetersPerDegLon(clat);
    rw.lat2 = clat - 0.5 * uy * bestL / MetersPerDegLat();
    rw.lon2 = clon - 0.5 * ux * bestL / MetersPerDegLon(clat);
}

// Parse one airport GeoJSON (a decrypted pack entry) into NavAirportData
bool NavDisplayManager::ParseGeoJson(const std::string& jsonText, const std::string& icao,
                                     NavAirportData& out) {
    out = NavAirportData();
    out.icao = icao;

    try {
        json root = json::parse(jsonText, nullptr, false);
        if (root.is_discarded() || !root.is_object() ||
            !root.contains("features") || !root["features"].is_array())
            return false;
        if (root.contains("name") && root["name"].is_string())
            out.name = root["name"].get<std::string>();

        for (const auto& feat : root["features"]) {
            if (!feat.is_object() || !feat.contains("geometry") ||
                !feat.contains("properties"))
                continue;
            const json& geom = feat["geometry"];
            const json& props = feat["properties"];
            if (!geom.contains("type") || !geom.contains("coordinates")) continue;
            std::string gtype = geom["type"].get<std::string>();
            std::string kind = (props.contains("kind") && props["kind"].is_string())
                                   ? props["kind"].get<std::string>() : "";
            const json& coords = geom["coordinates"];

            auto prop_str = [&props](const char* key) -> std::string {
                return (props.contains(key) && props[key].is_string())
                           ? props[key].get<std::string>() : "";
            };

            if (gtype == "LineString" && kind == "taxiway") {
                if (!coords.is_array() || coords.size() < 2) continue;
                std::string name = prop_str("name");
                for (size_t i = 0; i + 1 < coords.size(); ++i) {
                    const json& p = coords[i];
                    const json& q = coords[i + 1];
                    if (!p.is_array() || p.size() < 2 || !q.is_array() || q.size() < 2)
                        continue;
                    NavTaxiSegment seg;
                    seg.lon1 = p[0].get<double>(); seg.lat1 = p[1].get<double>();
                    seg.lon2 = q[0].get<double>(); seg.lat2 = q[1].get<double>();
                    seg.name = name;
                    out.taxi_segments.push_back(seg);
                    out.network_edges.push_back(seg);
                }
            } else if (gtype == "Polygon" && kind == "runway") {
                if (!coords.is_array() || coords.empty() || !coords[0].is_array()) continue;
                NavRunway rw;
                RunwayFromRing(coords[0], rw);
                if (rw.width_m <= 0.0f) continue; // ring did not form a rectangle
                rw.ident = prop_str("ids");
                out.runways.push_back(rw);
            } else if (gtype == "Polygon" && kind == "apron") {
                if (!coords.is_array() || coords.empty() || !coords[0].is_array()) continue;
                const json& ring = coords[0];
                // Full ring (lon/lat pairs) for Gaode-style polygon fills
                if (ring.size() >= 3) {
                    std::vector<std::pair<double, double>> r;
                    r.reserve(ring.size());
                    for (const auto& p : ring) {
                        if (!p.is_array() || p.size() < 2) continue;
                        r.emplace_back(p[0].get<double>(), p[1].get<double>());
                    }
                    if (r.size() >= 3)
                        out.pavement_rings.push_back(std::move(r));
                }
                for (size_t i = 0; i + 1 < ring.size(); ++i) {
                    const json& p = ring[i];
                    const json& q = ring[i + 1];
                    if (!p.is_array() || p.size() < 2 || !q.is_array() || q.size() < 2)
                        continue;
                    NavTaxiSegment seg;
                    seg.lon1 = p[0].get<double>(); seg.lat1 = p[1].get<double>();
                    seg.lon2 = q[0].get<double>(); seg.lat2 = q[1].get<double>();
                    seg.pavement = true;
                    out.pavement_segments.push_back(seg);
                }
            } else if (gtype == "Point") {
                if (!coords.is_array() || coords.size() < 2) continue;
                double lo = coords[0].get<double>(), la = coords[1].get<double>();
                if (kind == "stand") {
                    std::string name = prop_str("name");
                    if (!name.empty()) out.gates.push_back({ la, lo, name });
                } else if (kind == "taxi-label") {
                    std::string name = prop_str("name");
                    if (!name.empty()) out.named_nodes.push_back({ la, lo, name });
                }
            }
        }
    } catch (const std::exception& e) {
        Logger::Main((std::string)"ISFP-xLink:NavDisplay:GeoJSON 异常: " + e.what() + "\n");
        return false;
    }

    out.has_network = !out.taxi_segments.empty();
    if (!out.runways.empty()) {
        const NavRunway& rw = out.runways.front();
        out.ref_lat = 0.5 * (rw.lat1 + rw.lat2);
        out.ref_lon = 0.5 * (rw.lon1 + rw.lon2);
    } else if (!out.taxi_segments.empty()) {
        out.ref_lat = out.taxi_segments.front().lat1;
        out.ref_lon = out.taxi_segments.front().lon1;
    } else {
        return false; // no usable geometry
    }
    out.valid = true;
    return true;
}

// Convert lat/lon degrees to ENU meters relative to airport reference point
void NavDisplayManager::LatLonToENU(double lat, double lon, double& east, double& north) const {
    north = (lat - airport_.ref_lat) * MetersPerDegLat();
    east  = (lon - airport_.ref_lon) * MetersPerDegLon(airport_.ref_lat);
}

// Clip a screen-space segment to the window rect (expanded by margin px)
// using Liang-Barsky; returns false when the segment is fully outside.
// ImGui's draw list performs NO clipping: vertices far outside the window
// are still handed to the GPU, and the anti-alias fringe geometry of lines
// with extreme coordinates rasterizes as the full-screen smear wedges seen
// in tilted views — so every world line must be clipped before AddLine.
static bool ClipSegmentToRect(const ImVec2& origin, const ImVec2& size,
                              ImVec2& a, ImVec2& b, float margin = 32.0f) {
    const float x0 = origin.x - margin, y0 = origin.y - margin;
    const float x1 = origin.x + size.x + margin, y1 = origin.y + size.y + margin;
    double t0 = 0.0, t1 = 1.0;
    const double dx = (double)b.x - a.x, dy = (double)b.y - a.y;
    const double p[4] = { -dx, dx, -dy, dy };
    const double q[4] = { (double)a.x - x0, x1 - a.x, (double)a.y - y0, y1 - a.y };
    for (int i = 0; i < 4; i++) {
        if (std::fabs(p[i]) < 1e-12) {
            if (q[i] < 0) return false; // parallel to this edge and outside
        } else {
            const double t = q[i] / p[i];
            if (p[i] < 0) { if (t > t1) return false; if (t > t0) t0 = t; }
            else          { if (t < t0) return false; if (t < t1) t1 = t; }
        }
    }
    ImVec2 na = a, nb = b;
    if (t0 > 0.0) { na.x = (float)((double)a.x + dx * t0); na.y = (float)((double)a.y + dy * t0); }
    if (t1 < 1.0) { nb.x = (float)((double)a.x + dx * t1); nb.y = (float)((double)a.y + dy * t1); }
    a = na;
    b = nb;
    return true;
}

// Project ENU meters (relative to camera center) to window pixels.
// Fixed-slab look-at model: the camera looks at the target from a fixed
// slant distance L along a direction tilted by pitch from vertical
// (pitch = 40° * tilt). At tilt=0 (pitch=0) this degenerates exactly to
// top-down orthographic with scale cam_scale_, so the default view is 2D
// and the transition to third-person is continuous with no jumps.
bool NavDisplayManager::ENUToScreen(double east, double north,
                                    const ImVec2& origin, const ImVec2& size,
                                    ImVec2& out) const {
    // Rotate by camera heading offset
    double rx = east * cam_cos_ - north * cam_sin_;
    double ry = east * cam_sin_ + north * cam_cos_;

    // Camera slant distance from target (meters), scaled with zoom so the
    // scene stays framed at every zoom level
    double L = cam_eye_h_;
    // Pitch away from vertical: 0° at tilt=0 -> 40° at tilt=1
    float pitch_deg = 40.0f * camera_.tilt;
    float pitch = pitch_deg * DEG2RAD;
    float sin_p = std::sin(pitch), cos_p = std::cos(pitch);

    // Camera position: E = target - L*(forward), forward=(0,sin_p,-cos_p)
    // => E = (0, -L*sin_p, L*cos_p). Camera axes:
    //   forward = (0, sin_p, -cos_p)
    //   up      = (0, cos_p,  sin_p)
    // Camera-space coords of P=(rx, ry, 0):
    double z_cam = ry * sin_p + L * cos_p;    // depth into screen
    // Near-plane guard scales with the slant distance: a fixed 1 m cutoff
    // lets ground points just in front of the eye magnify to tens of
    // thousands of pixels (GPU smear in tilted views). Capping the
    // magnification at ~8x cam_scale_ keeps every projection bounded;
    // segments crossing the plane are handled by ClipSegmentToRect.
    const double z_near = (std::max)(1.0, 0.12 * L);
    if (z_cam < z_near) return false;         // behind near plane
    // Vertical offset without the camera-height term, so the ground target
    // (the aircraft) sits at the vertical centre of the view in perspective
    double y_cam = ry * cos_p;                // vertical offset

    // Focal length so that tilt=0 matches orthographic scale exactly:
    // tilt=0: z_cam=L, y_cam=ry -> screen_offset = ry/L*f == ry*cam_scale_
    double f = L * cam_scale_;

    out.x = origin.x + size.x * 0.5f + static_cast<float>(rx / z_cam * f);
    out.y = origin.y + size.y * 0.5f - static_cast<float>(y_cam / z_cam * f) + anchor_px_;
    return true;
}

// Project a world-space segment with proper near-plane clipping. Depth
// z_cam = north*sin_p + L*cos_p is LINEAR along the segment, so the crossing
// with the near plane is found by interpolating rotated coords — the same
// clip a real 3D pipeline performs. Without it, points behind the eye either
// vanish (taking half the airport with them during tilt transitions) or
// magnify into garbage.
bool NavDisplayManager::ProjectSegment(double e1, double n1, double e2, double n2,
                                       const ImVec2& origin, const ImVec2& size,
                                       ImVec2& out1, ImVec2& out2) const {
    const double L = cam_eye_h_;
    const float pitch = 40.0f * camera_.tilt * DEG2RAD;
    const float sin_p = std::sin(pitch), cos_p = std::cos(pitch);
    const double z_near = (std::max)(1.0, 0.12 * L);

    const double r1x = e1 * cam_cos_ - n1 * cam_sin_;
    double r1y = e1 * cam_sin_ + n1 * cam_cos_;
    const double r2x = e2 * cam_cos_ - n2 * cam_sin_;
    double r2y = e2 * cam_sin_ + n2 * cam_cos_;
    const double z1 = r1y * sin_p + L * cos_p;
    const double z2 = r2y * sin_p + L * cos_p;

    if (z1 < z_near && z2 < z_near) return false; // fully behind the eye
    double zc1 = z1, zc2 = z2;
    double rx1 = r1x, ry1 = r1y, rx2 = r2x, ry2 = r2y;
    if (z1 < z_near) {
        const double t = (z_near - z1) / (z2 - z1);
        rx1 += (rx2 - rx1) * t;
        ry1 += (ry2 - ry1) * t;
        zc1 = z_near;
    } else if (z2 < z_near) {
        const double t = (z_near - z2) / (z1 - z2);
        rx2 += (rx1 - rx2) * t;
        ry2 += (ry1 - ry2) * t;
        zc2 = z_near;
    }

    // Same projection as ENUToScreen: focal length matches ortho at tilt=0
    const double f = L * cam_scale_;
    out1.x = origin.x + size.x * 0.5f + static_cast<float>(rx1 / zc1 * f);
    out1.y = origin.y + size.y * 0.5f - static_cast<float>(ry1 * cos_p / zc1 * f) + anchor_px_;
    out2.x = origin.x + size.x * 0.5f + static_cast<float>(rx2 / zc2 * f);
    out2.y = origin.y + size.y * 0.5f - static_cast<float>(ry2 * cos_p / zc2 * f) + anchor_px_;
    return true;
}

// ==================== Taxi Route Planning (Geo taxi network) ====================

// Inverse of ENUToScreen for ground-plane points: intersect the view ray
// through the clicked pixel with the ENU z=0 plane. Analytic for the
// fixed-slab camera model (see ENUToScreen for the forward math).
bool NavDisplayManager::ScreenToENU(const ImVec2& px, const ImVec2& origin, const ImVec2& size,
                                    double& east, double& north) const {
    const double sx = px.x - (origin.x + size.x * 0.5);
    const double sy_up = (origin.y + size.y * 0.5 + anchor_px_) - px.y; // screen y is down
    const double f = cam_eye_h_ * cam_scale_;
    if (f <= 0.0) return false;
    const float pitch = 40.0f * camera_.tilt * DEG2RAD;
    const double sin_p = std::sin(pitch), cos_p = std::cos(pitch);
    // depth z of the ground hit: z = L*cos_p / (1 - sy*tan_p/f);
    // denom <= 0 means the ray points at/above the horizon
    const double denom = 1.0 - (sy_up * sin_p) / (cos_p * f);
    if (denom <= 0.05) return false;
    const double z = cam_eye_h_ * cos_p / denom;
    const double rx = sx * z / f;
    const double ry = (sy_up * z) / (f * cos_p);
    east  = rx * cam_cos_ + ry * cam_sin_ + cam_center_east_;
    north = -rx * cam_sin_ + ry * cam_cos_ + cam_center_north_;
    return true;
}

// Build the routing graph from the Geo taxi network. Nodes are
// deduped on the 1e-6 degree grid (~0.1 m); edges are bidirectional with
// Euclidean ENU weights.
void NavDisplayManager::BuildRouteGraph(std::vector<RouteNode>& nodes) const {
    nodes.clear();
    std::map<std::pair<long long, long long>, int> key2idx;
    auto node_for = [&](double lat, double lon) -> int {
        auto key = std::make_pair(std::llround(lat * 1e6), std::llround(lon * 1e6));
        auto it = key2idx.find(key);
        if (it != key2idx.end()) return it->second;
        RouteNode n;
        n.lat = lat;
        n.lon = lon;
        LatLonToENU(lat, lon, n.east, n.north);
        int idx = (int)nodes.size();
        nodes.push_back(n);
        key2idx.emplace(key, idx);
        return idx;
    };
    for (const auto& seg : airport_.network_edges) {
        int a = node_for(seg.lat1, seg.lon1);
        int b = node_for(seg.lat2, seg.lon2);
        if (a == b) continue;
        double de = nodes[a].east - nodes[b].east;
        double dn = nodes[a].north - nodes[b].north;
        double w = std::sqrt(de * de + dn * dn);
        if (w < 0.05) continue;
        nodes[a].adj.emplace_back(b, w);
        nodes[b].adj.emplace_back(a, w);
    }
}

// A* over the routing graph with an admissible Euclidean heuristic.
// Returns the node sequence start..goal (empty when unreachable); the
// weighted path cost is reported through out_cost when non-null.
static std::vector<int> RouteAStar(const std::vector<NavDisplayManager::RouteNode>& nodes,
                                   int start, int goal, double* out_cost = nullptr) {
    std::vector<int> path;
    const int n = (int)nodes.size();
    if (start < 0 || goal < 0 || start >= n || goal >= n) return path;
    const double gx = nodes[goal].east, gy = nodes[goal].north;
    auto heur = [&](int i) {
        double de = nodes[i].east - gx, dn = nodes[i].north - gy;
        return std::sqrt(de * de + dn * dn);
    };
    std::vector<double> g(n, 1e18);
    std::vector<int> prev(n, -1);
    using QI = std::pair<double, int>;
    std::priority_queue<QI, std::vector<QI>, std::greater<QI>> open;
    g[start] = 0.0;
    open.push({ heur(start), start });
    while (!open.empty()) {
        auto [f, u] = open.top();
        open.pop();
        if (u == goal) break;
        if (f > g[u] + heur(u) + 1e-6) continue; // stale queue entry
        for (const auto& edge : nodes[u].adj) {
            int v = edge.first;
            double ng = g[u] + edge.second;
            if (ng + 1e-9 < g[v]) {
                g[v] = ng;
                prev[v] = u;
                open.push({ ng + heur(v), v });
            }
        }
    }
    if (goal != start && prev[goal] < 0) return path; // unreachable
    if (out_cost) *out_cost = g[goal];
    for (int v = goal; v >= 0; v = prev[v]) {
        path.push_back(v);
        if (v == start) break;
    }
    std::reverse(path.begin(), path.end());
    return path;
}

// Up to k nearest graph nodes within max_m of an ENU point. Evaluating
// several candidate starts lets the route begin BEHIND the aircraft
// (pushback-style entry) when that yields the preferred taxi flow.
static std::vector<int> KNearestRouteNodes(const std::vector<NavDisplayManager::RouteNode>& nodes,
                                           double e, double n, double max_m, int k) {
    std::vector<std::pair<double, int>> cand; // d2, node index
    const double r2 = max_m * max_m;
    for (int i = 0; i < (int)nodes.size(); ++i) {
        double de = nodes[i].east - e, dn = nodes[i].north - n;
        double d2 = de * de + dn * dn;
        if (d2 <= r2) cand.emplace_back(d2, i);
    }
    std::vector<int> out;
    const size_t take = std::min((size_t)std::max(k, 0), cand.size());
    std::partial_sort(cand.begin(), cand.begin() + take, cand.end());
    for (size_t i = 0; i < take; ++i) out.push_back(cand[i].second);
    return out;
}

// Departure routing: weight multiplier for an edge vs the runway direction.
// Aligned edges stay at cost 1.0x, perpendicular (crossing) edges get up to
// (1 + penalty)x — so the route runs LONG in the runway direction and
// defers every turn to the last taxiways before the destination.
static constexpr double kDepartureAlignPenalty = 0.8;
static double DepartureEdgeFactor(double de, double dn, double rde, double rdn) {
    double len = std::sqrt(de * de + dn * dn);
    if (len < 1e-6) return 1.0;
    double c = std::fabs((de * rde + dn * rdn) / len); // |cos| (rde/rdn unit)
    return 1.0 + kDepartureAlignPenalty * (1.0 - c);
}

// Plan a taxi route from the aircraft to a clicked map point and hand the
// polyline to TaxiNav. The aircraft snaps to the nearest network node; the
// click snaps to the nearest point on any edge (planning to both endpoints
// of that edge and keeping the cheaper total, then appending the exact
// click point).
bool NavDisplayManager::PlanTaxiRoute(double click_e, double click_n, std::string& err) {
    err.clear();
    route_active_ = false;

    double ref_lat = 0.0, ref_lon = 0.0, ac_local_y = 0.0;
    double ac_e = 0.0, ac_n = 0.0, ac_psi = 0.0;
    bool have_acft = false, have_psi = false;
    {
        std::lock_guard<std::mutex> lk(data_mutex_);
        if (!airport_.valid) { err = "无机场数据"; return false; }
        if (airport_.network_edges.size() < 2) { err = "该机场无滑行网络"; return false; }
        ref_lat = airport_.ref_lat;
        ref_lon = airport_.ref_lon;
    }
    {
        static XPLMDataRef dr_x = XPLMFindDataRef("sim/flightmodel/position/local_x");
        static XPLMDataRef dr_y = XPLMFindDataRef("sim/flightmodel/position/local_y");
        static XPLMDataRef dr_z = XPLMFindDataRef("sim/flightmodel/position/local_z");
        static XPLMDataRef dr_psi = XPLMFindDataRef("sim/flightmodel/position/psi");
        if (dr_x && dr_y && dr_z) {
            double lat, lon, alt;
            ac_local_y = XPLMGetDatad(dr_y);
            XPLMLocalToWorld(XPLMGetDatad(dr_x), ac_local_y, XPLMGetDatad(dr_z), &lat, &lon, &alt);
            if (dr_psi) {
                ac_psi = XPLMGetDataf(dr_psi);
                have_psi = true;
            }
            std::lock_guard<std::mutex> lk(data_mutex_);
            if (airport_.valid) {
                LatLonToENU(lat, lon, ac_e, ac_n);
                have_acft = true;
            }
        }
    }
    if (!have_acft) { err = "机位不可用"; return false; }

    // ---- Build the routing graph (hundreds of edges, sub-ms) ----
    std::vector<RouteNode> nodes;
    {
        std::lock_guard<std::mutex> lk(data_mutex_);
        BuildRouteGraph(nodes);
    }
    if ((int)nodes.size() < 2) { err = "滑行网络节点不足"; return false; }

    // ---- Departure mode: clicking near a runway enables runway-direction
    //      preference — the route taxies long along the runway heading and
    //      only switches taxiways at the end (nearest-runway direction) ----
    bool departure = false;
    double rde = 0.0, rdn = 1.0;
    double rwy_e1 = 0.0, rwy_n1 = 0.0, rwy_e2 = 0.0, rwy_n2 = 0.0;
    {
        std::lock_guard<std::mutex> lk(data_mutex_);
        double best_d2 = 100.0 * 100.0; // within 100 m of a centerline
        for (const auto& rw : airport_.runways) {
            double e1, n1, e2, n2;
            LatLonToENU(rw.lat1, rw.lon1, e1, n1);
            LatLonToENU(rw.lat2, rw.lon2, e2, n2);
            double de = e2 - e1, dn = n2 - n1;
            double len2 = de * de + dn * dn;
            if (len2 < 1e-6) continue;
            double t = ((click_e - e1) * de + (click_n - n1) * dn) / len2;
            t = std::clamp(t, 0.0, 1.0);
            double pe = e1 + de * t - click_e, pn = n1 + dn * t - click_n;
            double d2 = pe * pe + pn * pn;
            if (d2 < best_d2) {
                best_d2 = d2;
                double rl = std::sqrt(len2);
                rde = de / rl;
                rdn = dn / rl;
                rwy_e1 = e1; rwy_n1 = n1;
                rwy_e2 = e2; rwy_n2 = n2;
                departure = true;
            }
        }
    }

    // Distance from an ENU point to the preferred runway centerline
    double ac_rwy_d = 0.0;
    double band_target = 0.0;
    if (departure) {
        auto rwy_dist = [&](double e, double n) {
            double de = rwy_e2 - rwy_e1, dn = rwy_n2 - rwy_n1;
            double len2 = de * de + dn * dn;
            double t = ((e - rwy_e1) * de + (n - rwy_n1) * dn) / len2;
            t = std::clamp(t, 0.0, 1.0);
            double pe = rwy_e1 + de * t - e, pn = rwy_n1 + dn * t - n;
            return std::sqrt(pe * pe + pn * pn);
        };
        ac_rwy_d = rwy_dist(ac_e, ac_n);

        // ---- Main-taxiway band estimation: cluster the runway distances of
        //      runway-aligned edges. d_par = the taxiway hugging the runway,
        //      d_second = the next band out (the "second-to-last" taxiway). ----
        std::vector<double> aligned_d;
        for (int i = 0; i < (int)nodes.size(); ++i) {
            for (const auto& ed : nodes[i].adj) {
                int v = ed.first;
                if (v <= i) continue; // each edge once (adjacency symmetric)
                double de = nodes[v].east - nodes[i].east;
                double dn = nodes[v].north - nodes[i].north;
                double len = std::sqrt(de * de + dn * dn);
                if (len < 1e-6) continue;
                double c = std::fabs((de * rde + dn * rdn) / len);
                if (c < 0.8) continue; // only runway-aligned edges form bands
                double d = rwy_dist(0.5 * (nodes[i].east + nodes[v].east),
                                    0.5 * (nodes[i].north + nodes[v].north));
                if (d >= 30.0) aligned_d.push_back(d);
            }
        }
        if (!aligned_d.empty()) {
            std::sort(aligned_d.begin(), aligned_d.end());
            const double d_par = aligned_d.front();
            double d_second = d_par;
            for (double d : aligned_d) {
                if (d > d_par + 60.0) { d_second = d; break; } // next distinct band
            }
            // Aircraft nearer the runway than the second taxiway -> the
            // runway-adjacent taxiway is the main one; otherwise the second
            band_target = (ac_rwy_d < 0.5 * (d_par + d_second)) ? d_par : d_second;
        }

        // Apply weights: direction factor for every edge, plus a distance-
        // band factor on runway-aligned edges so the long taxi happens on
        // the selected main taxiway and turns defer to the end
        for (auto& nd : nodes) {
            for (auto& ed : nd.adj) {
                double vde = nodes[ed.first].east - nd.east;
                double vdn = nodes[ed.first].north - nd.north;
                double f = DepartureEdgeFactor(vde, vdn, rde, rdn);
                double len = std::sqrt(vde * vde + vdn * vdn);
                if (band_target > 0.0 && len > 1e-6) {
                    double c = std::fabs((vde * rde + vdn * rdn) / len);
                    if (c >= 0.8) {
                        double d = rwy_dist(0.5 * (nd.east + nodes[ed.first].east),
                                            0.5 * (nd.north + nodes[ed.first].north));
                        double ratio = std::fabs(d - band_target) /
                                       std::max(band_target, 60.0);
                        f *= 1.0 + kDepartureAlignPenalty * std::min(ratio, 1.0);
                    }
                }
                ed.second *= f;
            }
        }
    }

    // ---- Candidate start nodes: the K nearest to the aircraft. Evaluating
    //      several lets the route begin BEHIND the aircraft (pushback-style
    //      entry, corridor generated rearward) when that flow is preferred. ----
    auto starts = KNearestRouteNodes(nodes, ac_e, ac_n, 500.0, 3);
    if (starts.empty()) { err = "飞机距滑行网络过远 (>500m)"; return false; }

    // ---- Snap the click to the nearest point on any network edge ----
    int best_a = -1, best_b = -1;
    double best_d2 = 60.0 * 60.0, best_t = 0.0;
    for (int u = 0; u < (int)nodes.size(); ++u) {
        for (const auto& edge : nodes[u].adj) {
            int v = edge.first;
            if (v < u) continue; // adjacency is symmetric: visit each edge once
            double de = nodes[v].east - nodes[u].east;
            double dn = nodes[v].north - nodes[u].north;
            double len2 = de * de + dn * dn;
            if (len2 < 1e-6) continue;
            double t = ((click_e - nodes[u].east) * de +
                        (click_n - nodes[u].north) * dn) / len2;
            t = std::clamp(t, 0.0, 1.0);
            double pe = nodes[u].east + de * t - click_e;
            double pn = nodes[u].north + dn * t - click_n;
            double d2 = pe * pe + pn * pn;
            if (d2 < best_d2) { best_d2 = d2; best_a = u; best_b = v; best_t = t; }
        }
    }
    if (best_a < 0) { err = "点击位置不在滑行道上"; return false; }

    double eb_de = nodes[best_b].east - nodes[best_a].east;
    double eb_dn = nodes[best_b].north - nodes[best_a].north;
    const double edge_len = std::sqrt(eb_de * eb_de + eb_dn * eb_dn);

    auto poly_len = [](const std::vector<std::pair<double, double>>& p) {
        double s = 0.0;
        for (size_t i = 1; i < p.size(); ++i) {
            double de = p[i].first - p[i - 1].first;
            double dn = p[i].second - p[i - 1].second;
            s += std::sqrt(de * de + dn * dn);
        }
        return s;
    };

    // ---- A* from every candidate start to both endpoints of the snapped
    //      edge; total = straight connector + weighted graph cost + partial
    //      edge tail. The cheapest combination wins, so a start node behind
    //      the aircraft can beat the nearest one under departure preference. ----
    std::vector<std::pair<double, double>> best_poly;
    bool tail_added = false;
    double best_cost = 1e18;
    const int goals[2] = { best_a, best_b };
    for (int start_idx : starts) {
        double sde = ac_e - nodes[start_idx].east;
        double sdn = ac_n - nodes[start_idx].north;
        double start_gap = std::sqrt(sde * sde + sdn * sdn);
        for (int k = 0; k < 2; ++k) {
            int goal = goals[k];
            double gcost = 0.0;
            auto node_path = RouteAStar(nodes, start_idx, goal, &gcost);
            if (node_path.empty()) continue;
            // partial edge from the chosen endpoint out to the exact click point
            double tail_e = (k == 0) ? (1.0 - best_t) * edge_len : best_t * edge_len;
            double tail_w = departure
                ? tail_e * DepartureEdgeFactor(eb_de, eb_dn, rde, rdn) : tail_e;
            double total = start_gap + gcost + tail_w;
            if (total < best_cost) {
                best_cost = total;
                std::vector<std::pair<double, double>> pts;
                if (start_gap > 2.0) pts.emplace_back(ac_e, ac_n); // straight connector
                for (int idx : node_path) pts.emplace_back(nodes[idx].east, nodes[idx].north);
                if (tail_e > 1.0) {
                    pts.emplace_back(click_e, click_n);
                    tail_added = true;
                }
                best_poly = std::move(pts);
            }
        }
    }
    if (best_poly.size() < 2) { err = "无可达滑行路径"; return false; }

    // Departure pushback start: when the chosen start node sits behind the
    // aircraft, the first segment must run straight back along the fuselage
    // axis. If the original route's first edge already follows that axis
    // (|cos| >= 0.9) the plain connector IS the expected path (the stand's
    // own lead-in curve). Only when the route diverges from the tail axis
    // does the tail straight override: extend along the axis until the tail
    // ray crosses the first network edge (with room for the blend arc), bake
    // the blend arc into the polyline and re-plan from that edge.
    if (departure && have_psi && best_poly.size() >= 3 &&
        std::fabs(best_poly[0].first - ac_e) < 0.01 &&
        std::fabs(best_poly[0].second - ac_n) < 0.01) {
        double tle = -std::sin(ac_psi * DEG2RAD), tln = -std::cos(ac_psi * DEG2RAD);
        const auto& J = best_poly[1];
        const auto& N1 = best_poly[2];
        double vex = J.first - ac_e, ven = J.second - ac_n;
        if (vex * tle + ven * tln > 10.0) { // start node behind the tail axis
            double fex = N1.first - J.first, fen = N1.second - J.second;
            double flen = std::hypot(fex, fen);
            double cos_align = (flen > 1e-6) ? (fex * tle + fen * tln) / flen : 1.0;
            if (cos_align < 0.9) { // the route diverges from the tail axis
                // first network edge the tail ray crosses, with enough room
                // for the blend arc
                double best_t = -1.0;
                int best_p = -1, best_q = -1;
                double best_u = 0.0;
                for (size_t i = 0; i < nodes.size(); ++i) {
                    for (const auto& ed : nodes[i].adj) {
                        int v = ed.first;
                        if (v <= (int)i) continue; // each edge once
                        double ax = nodes[i].east, an = nodes[i].north;
                        double bx = nodes[v].east, bn = nodes[v].north;
                        double ex = bx - ax, en = bn - an;
                        double cr_de = tle * en - tln * ex;
                        if (std::fabs(cr_de) < 1e-12) continue;
                        double rx = ax - ac_e, rn = an - ac_n;
                        double t = (rx * en - rn * ex) / cr_de;   // along tail ray
                        double u = (tle * rn - tln * rx) / cr_de; // along the edge
                        if (t < 25.0 || t > 600.0 || u < 0.0 || u > 1.0) continue;
                        double ct = std::fabs(std::atan2(tle * en - tln * ex,
                                                         tle * ex + tln * en));
                        double T_need = std::min(2.0 * TaxiNav::kRouteTurnRadius,
                                                 TaxiNav::kRouteTurnRadius * std::tan(ct * 0.5));
                        if (t < T_need + 10.0) continue; // no room for the arc
                        if (best_t < 0.0 || t < best_t) {
                            best_t = t;
                            best_p = (int)i;
                            best_q = v;
                            best_u = u;
                        }
                    }
                }
                if (best_p >= 0) {
                    double xx = ac_e + tle * best_t, xnn = ac_n + tln * best_t;
                    // Re-plan from the crossing edge: enter the network at X
                    // and continue along the edge toward whichever endpoint
                    // yields the cheapest route to the destination.
                    int ends[2] = { best_p, best_q };
                    const int goals[2] = { best_a, best_b };
                    double edge_len = std::hypot(nodes[best_p].east - nodes[best_q].east,
                                                 nodes[best_p].north - nodes[best_q].north);
                    std::vector<std::pair<double, double>> np;
                    double best_total = 1e18;
                    int best_E = -1;
                    std::vector<int> best_path;
                    for (int ei = 0; ei < 2; ++ei) {
                        int E = ends[ei];
                        double part = (ei == 0) ? best_u : (1.0 - best_u);
                        part *= edge_len; // partial crossing edge X -> E
                        for (int gi = 0; gi < 2; ++gi) {
                            int goal = goals[gi];
                            double gcost = 0.0;
                            auto node_path = RouteAStar(nodes, E, goal, &gcost);
                            if (node_path.empty()) continue;
                            double total = part + gcost;
                            if (total < best_total) {
                                best_total = total;
                                best_E = E;
                                best_path = std::move(node_path);
                            }
                        }
                    }
                    if (best_E >= 0 && !best_path.empty()) {
                        // Bake the blend arc (tail straight -> taxiway edge)
                        // INTO the polyline so nav_disp and the corridor show
                        // the identical curve. ENU-handed math: rotate the
                        // tail unit vector by ct to reach the exit direction.
                        double dirx = nodes[best_E].east - xx;
                        double dirn = nodes[best_E].north - xnn;
                        double dlen = std::hypot(dirx, dirn);
                        double ux = dirx / dlen, un = dirn / dlen;
                        double ct = std::atan2(tle * un - tln * ux,
                                               tle * ux + tln * un);
                        double T = std::min(TaxiNav::kRouteTurnRadius *
                                                std::tan(std::fabs(ct) * 0.5),
                                            2.0 * TaxiNav::kRouteTurnRadius);
                        T = std::min(T, 0.6 * dlen);
                        T = std::max(T, 0.5);
                        double r = T / std::tan(std::fabs(ct) * 0.5);
                        double sgn = (ct > 0.0) ? 1.0 : -1.0;
                        double mx = -tln * sgn, mn = tle * sgn; // inner normal
                        double sxv = xx - tle * T, szv = xnn - tln * T;
                        double ccx = sxv + mx * r, ccn = szv + mn * r;
                        np.emplace_back(ac_e, ac_n);
                        np.emplace_back(sxv, szv);
                        double a0 = std::atan2(szv - ccn, sxv - ccx);
                        int steps = std::max(2, (int)std::ceil(std::fabs(ct) * r / 1.0));
                        for (int q = 1; q < steps; ++q) {
                            double ang = a0 + ct * ((double)q / steps);
                            np.emplace_back(ccx + r * std::cos(ang),
                                            ccn + r * std::sin(ang));
                        }
                        np.emplace_back(xx + ux * T, xnn + un * T); // arc end
                        for (int idx : best_path)
                            np.emplace_back(nodes[idx].east, nodes[idx].north);
                        np.emplace_back(click_e, click_n);
                        best_poly.swap(np);
                        tail_added = true;
                    }
                }
            }
        }
    }

    // Drop near-duplicate consecutive points (<0.5 m)
    {
        std::vector<std::pair<double, double>> compact;
        for (const auto& pt : best_poly) {
            if (!compact.empty()) {
                double de = pt.first - compact.back().first;
                double dn = pt.second - compact.back().second;
                if (de * de + dn * dn < 0.25) continue;
            }
            compact.push_back(pt);
        }
        best_poly.swap(compact);
    }
    if (best_poly.size() < 2) { err = "无可达滑行路径"; return false; }

    // Drop the click tail when it doubles back against the arrival direction
    // (the route reached the endpoint node from the click side): keeping it
    // made the corridor hairpin past the destination.
    if (tail_added && best_poly.size() >= 3) {
        const auto& pe = best_poly[best_poly.size() - 2]; // endpoint node
        const auto& pp = best_poly[best_poly.size() - 3]; // arrival side
        const auto& pc = best_poly.back();                // exact click point
        double dot = (pe.first - pp.first) * (pc.first - pe.first) +
                     (pe.second - pp.second) * (pc.second - pe.second);
        if (dot < 0.0) best_poly.pop_back(); // reversal: end at the node
    }

    // ---- ENU -> lat/lon -> X-Plane local coords, hand to TaxiNav ----
    const double mlat = MetersPerDegLat();
    const double mlon = MetersPerDegLon(ref_lat);
    std::vector<TaxiNav::RoutePoint> local_pts;
    local_pts.reserve(best_poly.size());
    for (const auto& pt : best_poly) {
        double lat = ref_lat + pt.second / mlat;
        double lon = ref_lon + pt.first / mlon;
        double x, y, z;
        XPLMWorldToLocal(lat, lon, ac_local_y, &x, &y, &z);
        local_pts.push_back({ x, z });
    }
    if (!g_taxi_nav) { err = "走廊系统未初始化"; return false; }
    g_taxi_nav->LoadRoute(local_pts);

    route_len_m_ = poly_len(best_poly); // display length is geometric
    route_enu_ = std::move(best_poly);
    route_active_ = true;

    char buf[80];
    snprintf(buf, sizeof(buf), "路线 %.2f km%s",
             route_len_m_ / 1000.0, departure ? " (跑道方向优先)" : "");
    route_msg_ = buf;
    route_msg_until_ = std::chrono::steady_clock::now() + std::chrono::seconds(4);
    Logger::Main(("ISFP-xLink:NavDisplay:滑行路线规划成功 " + std::string(buf) + "\n").c_str());
    return true;
}

// Drop the planned route (map overlay + world corridor)
void NavDisplayManager::ClearTaxiRoute() {
    route_active_ = false;
    route_enu_.clear();
    if (g_taxi_nav) g_taxi_nav->ClearRoute();
}

// ==================== Map styles (Classic / GaodeDay / GaodeNight) ====================
// Colors are IM_COL32 RGBA. A value of 0 disables the element (no casing,
// no dashes, no shadow...), which is how Classic keeps its original look.

static const NavDisplayManager::NavStyle kNavStyles[3] = {
    {
        /* name_cn */ "经典", /* name_en */ "Classic",
        /* bg          */ IM_COL32(20, 24, 30, 255),
        /* status_bg   */ IM_COL32(24, 28, 36, 255),
        /* ui_text     */ IM_COL32(235, 238, 245, 255),
        /* debug_text  */ IM_COL32(150, 200, 255, 220),
        /* runway      */ IM_COL32(116, 128, 148, 255),
        /* runway_ctr  */ 0,
        /* runway_text */ IM_COL32(240, 240, 240, 220),
        /* taxi_casing */ 0,
        /* taxi_main   */ IM_COL32(255, 210, 60, 230),
        /* taxi_link   */ IM_COL32(255, 210, 60, 130),
        /* pav_primary */ IM_COL32(255, 210, 60, 170),
        /* pav_line    */ IM_COL32(120, 130, 148, 90),
        /* pav_fill    */ 0,
        /* route_case  */ 0,
        /* route_fill  */ IM_COL32(80, 255, 170, 230),
        /* route_pass  */ 0,
        /* route_text  */ IM_COL32(140, 255, 190, 255),
        /* acft_dot    */ IM_COL32(80, 200, 255, 255),
        /* acft_ring   */ 0,
        /* acft_cone   */ 0,
        /* acft_halo   */ 0,
        /* gate_dot    */ IM_COL32(90, 230, 140, 255),
        /* gate_text   */ IM_COL32(140, 240, 170, 230),
        /* label_text  */ IM_COL32(255, 225, 120, 255),
        /* label_shdw  */ 0,
        /* bubble_bg   */ IM_COL32(40, 44, 52, 230),
        /* bubble_text */ IM_COL32(235, 238, 245, 255),
        /* taxi_main_w */ 2.0f,
        /* route_w     */ 3.5f,
        /* anchor_y    */ 0.5f,
        /* lod_label   */ 0.08f,
        /* lod_stand   */ 0.15f,
        /* lod_std_txt */ 0.30f,
        /* rwy_dashed  */ false,
        /* dot_style   */ false,
    },
    {
        /* name_cn */ "高德日间", /* name_en */ "Gaode Day",
        /* bg          */ IM_COL32(242, 244, 246, 255),
        /* status_bg   */ IM_COL32(245, 247, 250, 255),
        /* ui_text     */ IM_COL32(60, 70, 82, 255),
        /* debug_text  */ IM_COL32(120, 132, 148, 220),
        /* runway      */ IM_COL32(212, 219, 228, 255),
        /* runway_ctr  */ IM_COL32(255, 255, 255, 190),
        /* runway_text */ IM_COL32(110, 120, 130, 235),
        /* taxi_casing */ IM_COL32(167, 178, 192, 220),
        /* taxi_main   */ IM_COL32(255, 255, 255, 240),
        /* taxi_link   */ IM_COL32(255, 255, 255, 200),
        /* pav_primary */ IM_COL32(200, 205, 212, 150),
        /* pav_line    */ IM_COL32(200, 205, 212, 150),
        /* pav_fill    */ IM_COL32(233, 236, 240, 150),
        /* route_case  */ IM_COL32(43, 108, 235, 255),
        /* route_fill  */ IM_COL32(64, 140, 255, 255),
        /* route_pass  */ IM_COL32(176, 184, 194, 230),
        /* route_text  */ IM_COL32(40, 90, 180, 255),
        /* acft_dot    */ IM_COL32(45, 140, 255, 255),
        /* acft_ring   */ IM_COL32(255, 255, 255, 255),
        /* acft_cone   */ IM_COL32(45, 140, 255, 70),
        /* acft_halo   */ IM_COL32(45, 140, 255, 60),
        /* gate_dot    */ IM_COL32(96, 170, 255, 230),
        /* gate_text   */ IM_COL32(90, 100, 112, 235),
        /* label_text  */ IM_COL32(90, 100, 112, 240),
        /* label_shdw  */ IM_COL32(255, 255, 255, 190),
        /* bubble_bg   */ IM_COL32(255, 255, 255, 240),
        /* bubble_text */ IM_COL32(43, 108, 235, 255),
        /* taxi_main_w */ 3.0f,
        /* route_w     */ 4.0f,
        /* anchor_y    */ 0.72f,
        /* lod_label   */ 0.08f,
        /* lod_stand   */ 0.15f,
        /* lod_std_txt */ 0.30f,
        /* rwy_dashed  */ true,
        /* dot_style   */ true,
    },
    {
        /* name_cn */ "高德夜间", /* name_en */ "Gaode Night",
        /* bg          */ IM_COL32(22, 28, 40, 255),
        /* status_bg   */ IM_COL32(18, 24, 36, 255),
        /* ui_text     */ IM_COL32(196, 208, 224, 255),
        /* debug_text  */ IM_COL32(110, 130, 160, 200),
        /* runway      */ IM_COL32(62, 74, 96, 255),
        /* runway_ctr  */ IM_COL32(210, 220, 235, 110),
        /* runway_text */ IM_COL32(200, 210, 225, 220),
        /* taxi_casing */ IM_COL32(10, 14, 22, 180),
        /* taxi_main   */ IM_COL32(96, 112, 140, 220),
        /* taxi_link   */ IM_COL32(96, 112, 140, 140),
        /* pav_primary */ IM_COL32(52, 62, 80, 150),
        /* pav_line    */ IM_COL32(52, 62, 80, 150),
        /* pav_fill    */ IM_COL32(34, 42, 58, 160),
        /* route_case  */ IM_COL32(10, 20, 40, 220),
        /* route_fill  */ IM_COL32(70, 150, 255, 240),
        /* route_pass  */ IM_COL32(70, 80, 95, 200),
        /* route_text  */ IM_COL32(120, 190, 255, 255),
        /* acft_dot    */ IM_COL32(90, 180, 255, 255),
        /* acft_ring   */ IM_COL32(235, 242, 250, 255),
        /* acft_cone   */ IM_COL32(90, 180, 255, 60),
        /* acft_halo   */ IM_COL32(90, 180, 255, 50),
        /* gate_dot    */ IM_COL32(110, 200, 150, 230),
        /* gate_text   */ IM_COL32(150, 220, 180, 220),
        /* label_text  */ IM_COL32(168, 190, 215, 240),
        /* label_shdw  */ IM_COL32(10, 14, 22, 200),
        /* bubble_bg   */ IM_COL32(10, 20, 40, 230),
        /* bubble_text */ IM_COL32(150, 200, 255, 255),
        /* taxi_main_w */ 3.0f,
        /* route_w     */ 4.0f,
        /* anchor_y    */ 0.72f,
        /* lod_label   */ 0.08f,
        /* lod_stand   */ 0.15f,
        /* lod_std_txt */ 0.30f,
        /* rwy_dashed  */ true,
        /* dot_style   */ true,
    },
};

const NavDisplayManager::NavStyle& NavDisplayManager::GetStyle() const {
    return kNavStyles[static_cast<int>(style_)];
}

void NavDisplayManager::CycleStyle() {
    style_ = static_cast<NavMapStyle>((static_cast<int>(style_) + 1) % 3);
    if (g_config) {
        g_config->SetInt("plugin.navdisplay.style", static_cast<int>(style_));
        g_config->Save();
    }
}

// ==================== Rendering ====================

// Render the nav display window
void NavDisplayManager::Render() {
    if (!visible_ || !initialized_) {
        // Window hidden: invalidate the reported rect so the XPLM wheel
        // handler stops intercepting wheel events at the stale position.
        if (g_imgui) g_imgui->SetNavWindowRect(0, 0, 0, 0);
        return;
    }

    static bool s_first_render_logged = false;
    if (!s_first_render_logged) {
        s_first_render_logged = true;
        Logger::Main("ISFP-xLink:NavDisplay:窗口首次渲染\n");
    }

    // Load the persisted window size once (g_config is ready by first render)
    if (!win_size_loaded_) {
        win_size_loaded_ = true;
        if (g_config) {
            saved_win_w_ = g_config->GetInt("plugin.navdisplay.window.width", 420);
            saved_win_h_ = g_config->GetInt("plugin.navdisplay.window.height", 420);
        }
    }

    // Load the persisted map style once (Classic / GaodeDay / GaodeNight)
    if (!style_loaded_) {
        style_loaded_ = true;
        if (g_config) {
            int s = g_config->GetInt("plugin.navdisplay.style", 0);
            if (s < 0 || s > 2) s = 0;
            style_ = static_cast<NavMapStyle>(s);
        }
    }
    if (!plane_cfg_loaded_) {
        plane_cfg_loaded_ = true;
        if (g_config) {
            std::string mode = g_config->GetString("plugin.navdisplay.plane.mode", "auto");
            plane_mode_cfg_ = (mode == "force2d") ? 1 : ((mode == "force3d") ? 2 : 0);
            std::string trigger = g_config->GetString("plugin.navdisplay.plane3d.trigger", "tilt");
            plane_trigger_cfg_ = (trigger == "nav") ? 1 : 0;
            plane_icon_size_cfg_ = (float)g_config->GetInt("plugin.navdisplay.plane.icon_size", 26);
            plane_model_size_cfg_ = (float)g_config->GetInt("plugin.navdisplay.plane.model_size", 72);
            plane_shadow_cfg_ = g_config->GetBool("plugin.navdisplay.plane.shadow", true);
        }
    }
    const NavStyle& st = GetStyle();

    // Restore the persisted size, or fall back to a default on first use
    if (saved_win_w_ > 0 && saved_win_h_ > 0)
        ImGui::SetNextWindowSize(ImVec2((float)saved_win_w_, (float)saved_win_h_), ImGuiCond_Once);
    else
        ImGui::SetNextWindowSize(ImVec2(420, 420), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowBgAlpha(1.0f);
    bool open = visible_;

    // Single source of truth for visibility: when the user clicks the window
    // X button, also clear the global enable flag (and persist it). Otherwise
    // the hotkey / capture-window logic would still consider the display
    // enabled and the first hotkey press would appear to do nothing.
    auto apply_open_state = [this](bool is_open) {
        visible_ = is_open;
        if (!is_open && g_navdisplay_enabled.load()) {
            g_navdisplay_enabled = false;
            if (g_config) {
                g_config->SetBool("plugin.navdisplay.enabled", false);
                g_config->Save();
            }
            Logger::Main("ISFP-xLink:NavDisplay:窗口已关闭, 状态同步为隐藏\n");
        }
    };

    // Window title follows the UI language
    const char* win_title =
        (g_language == Language::CN) ? "导航显示##isfp_nav" : "Nav Display##isfp_nav";
    if (!ImGui::Begin(win_title, &open,
                      ImGuiWindowFlags_NoScrollbar |
                      ImGuiWindowFlags_NoScrollWithMouse)) {
        ImGui::End();
        apply_open_state(open);
        return;
    }
    apply_open_state(open);

    ImVec2 avail = ImGui::GetContentRegionAvail();

    // Status bar + ICAO picker + mode button on one row. The status text
    // fills the left space; ICAO and mode buttons are right-aligned.
    {
        using FM = NavCamera::FollowMode;
        // Mode button labels follow the UI language
        const bool cn = (g_language == Language::CN);
        const char* label =
            camera_.mode == FM::Normal      ? (cn ? "标准"     : "Normal") :
            camera_.mode == FM::AlwaysNorth ? (cn ? "北朝上"   : "Always North") :
            camera_.mode == FM::Nav         ? (cn ? "导航"     : "Nav") :
                                              (cn ? "自定义"   : "Custom");

        ImVec2 row_pos = ImGui::GetCursorScreenPos();
        float row_h = ImGui::GetTextLineHeight() + ImGui::GetStyle().FramePadding.y * 2.0f;
        float win_w = ImGui::GetWindowSize().x;
        ImGui::GetWindowDrawList()->AddRectFilled(
            row_pos,
            ImVec2(row_pos.x + win_w, row_pos.y + row_h),
            st.status_bg); // fully opaque

        float btn_w = 110.0f;      // mode button
        float icao_w = 90.0f;      // ICAO button
        float style_btn_w = 84.0f; // style cycle button
        float spacing = ImGui::GetStyle().ItemSpacing.x;
        float controls_w = style_btn_w + spacing + icao_w + spacing + btn_w;
        float status_w = ImGui::GetContentRegionAvail().x - controls_w - spacing;
        if (status_w < 60.0f) status_w = 60.0f;

        // Light themes need dark text and themed buttons for the whole row
        ImGui::PushStyleColor(ImGuiCol_Text, st.ui_text);
        ImGui::PushStyleColor(ImGuiCol_Button, st.status_bg);
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, st.status_bg);
        ImGui::PushStyleColor(ImGuiCol_ButtonActive, st.status_bg);

        // Status text (left) rendered as a non-interactive button so long
        // airport names clip instead of overflowing into the controls
        {
            std::lock_guard<std::mutex> lk(data_mutex_);
            char buf[160];
            if (loading_.load())
                snprintf(buf, sizeof(buf), "Loading %s ...", current_icao_.c_str());
            else if (airport_.valid)
                snprintf(buf, sizeof(buf), "%s  %s", loaded_icao_.c_str(), airport_.name.c_str());
            else
                snprintf(buf, sizeof(buf), "No airport data");
            ImGui::PushStyleVar(ImGuiStyleVar_ButtonTextAlign, ImVec2(0.0f, 0.5f));
            ImGui::Button(buf, ImVec2(status_w, 0)); // left-aligned text
            ImGui::PopStyleVar();
        }

        // Style cycle button (Classic -> GaodeDay -> GaodeNight)
        {
            ImGui::SameLine(win_w - controls_w - ImGui::GetStyle().FramePadding.x);
            if (ImGui::Button(cn ? st.name_cn : st.name_en, ImVec2(style_btn_w, 0)))
                CycleStyle();
        }

        // ICAO picker (right-aligned, left of the mode button): shows the
        // current airport code; click it to type a new code and press Enter.
        {
            std::string cur_icao;
            {
                std::lock_guard<std::mutex> lk(data_mutex_);
                cur_icao = loaded_icao_.empty() ? current_icao_ : loaded_icao_;
            }
            ImGui::SameLine(win_w - controls_w - ImGui::GetStyle().FramePadding.x
                            + style_btn_w + spacing);
            if (!icao_editing_) {
                std::string icao_txt = cur_icao.empty() ? "----" : cur_icao;
                if (ImGui::Button(icao_txt.c_str(), ImVec2(icao_w, 0))) {
                    icao_editing_ = true;
                    icao_focus_requested_ = true;
                    snprintf(icao_input_, sizeof(icao_input_), "----");
                }
            } else {
                ImGui::SetNextItemWidth(icao_w);
                if (icao_focus_requested_) {
                    ImGui::SetKeyboardFocusHere();
                    icao_focus_requested_ = false;
                }
                if (ImGui::InputText("##nav_icao_input", icao_input_, sizeof(icao_input_),
                                     ImGuiInputTextFlags_CharsUppercase |
                                     ImGuiInputTextFlags_EnterReturnsTrue |
                                     ImGuiInputTextFlags_AutoSelectAll)) {
                    icao_editing_ = false;
                    std::string icao(icao_input_);
                    // Accept 2-4 letters; anything else (e.g. "----") unlocks
                    // auto-follow so the nearest airport is detected again
                    bool valid = !icao.empty() && icao.size() <= 4;
                    for (char c : icao)
                        if (!std::isalpha(static_cast<unsigned char>(c))) { valid = false; break; }
                    if (valid) {
                        manual_icao_lock_.store(true); // stop auto-switch
                        // Nav mode is disabled for a manually selected
                        // airport; drop back to Normal so only the two-mode
                        // cycle remains until returning to the current airport
                        if (camera_.mode == FM::Nav) {
                            camera_.mode = FM::Normal;
                            camera_.follow_aircraft = false;
                            // Restore the pre-Nav zoom so the view isn't
                            // stuck at the close-up Nav zoom after switching
                            if (camera_.has_pre_follow_zoom_) {
                                camera_.zoom_anim_target_ = camera_.pre_follow_zoom_;
                                camera_.has_pre_follow_zoom_ = false;
                            }
                        }
                        RequestAirport(icao);
                    } else {
                        // Invalid/empty input unlocks: resume auto-follow and
                        // re-track the aircraft position
                        manual_icao_lock_.store(false);
                        camera_.follow_paused_ = false;
                        camera_.pan_east = 0.0;
                        camera_.pan_north = 0.0;
                    }
                }
                if (!ImGui::IsItemActive() && ImGui::IsItemDeactivated())
                    icao_editing_ = false; // click elsewhere cancels
            }
        }

        // Mode button (right)
        ImGui::SameLine();
        if (ImGui::Button(label, ImVec2(btn_w, 0))) {
            FM prev = camera_.mode;
            if (prev == FM::Custom) {
                // Custom -> Normal
                camera_.mode = FM::Normal;
            } else if (manual_icao_lock_.load()) {
                // Manually selected airport: Nav is disabled, so cycle
                // only between Normal and Always North
                camera_.mode = (camera_.mode == FM::Normal) ? FM::AlwaysNorth : FM::Normal;
            } else {
                camera_.mode = static_cast<FM>((static_cast<int>(camera_.mode) + 1) % 3);
            }
            camera_.follow_aircraft = (camera_.mode != FM::Normal);
            // Keep follow_paused_ so a manually selected airport stays
            // centered when switching modes instead of jumping back to the
            // aircraft position
            // Normal -> Always North keeps the current panned view instead
            // of jumping to the aircraft position
            if (camera_.mode == FM::AlwaysNorth && prev == FM::Normal && !camera_.follow_paused_) {
                if (fabs(camera_.pan_east) > 0.01 || fabs(camera_.pan_north) > 0.01) {
                    camera_.follow_paused_ = true;
                }
            }
            // Entering Nav mode: ease from the current panned view to
            // following the aircraft (third-person) instead of snapping
            if (camera_.mode == FM::Nav && prev != FM::Nav) {
                camera_.follow_paused_ = true;
                camera_.nav_transition_panning_ = true;
                camera_.nav_zoom_locked_ = false; // ease to default on entry
            }

            if (camera_.mode != FM::Normal && prev == FM::Normal) {
                // Entering a follow mode: remember the current zoom to
                // restore when returning to Normal
                camera_.pre_follow_zoom_ = camera_.zoom;
                camera_.has_pre_follow_zoom_ = true;
            } else if (camera_.mode == FM::Normal && prev != FM::Normal) {
                // Leaving follow: animate back to the saved zoom
                if (camera_.has_pre_follow_zoom_) {
                    camera_.zoom_anim_target_ = camera_.pre_follow_zoom_;
                    camera_.has_pre_follow_zoom_ = false;
                }
            }
        }
        ImGui::PopStyleColor(4); // Text + 3x Button from the row theme
    }
    ImGui::Separator();

    // Map area: rest of the window
    ImVec2 map_origin = ImGui::GetCursorScreenPos();
    ImVec2 map_size = ImGui::GetContentRegionAvail();
    if (map_size.x < 50 || map_size.y < 50) { ImGui::End(); return; }

    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(map_origin, ImVec2(map_origin.x + map_size.x, map_origin.y + map_size.y),
                      st.bg); // opaque map background from the active style

    // Vertical screen anchor: in Nav mode the tracked point sits at
    // st.anchor_y of the window height (Gaode look); other modes center it.
    // Applied symmetrically in ENUToScreen / ProjectSegment / ScreenToENU.
    anchor_px_ = map_size.y * ((camera_.mode == NavCamera::FollowMode::Nav ? st.anchor_y : 0.5f) - 0.5f);

    // ---- Read aircraft position ----
    double acft_east = 0.0, acft_north = 0.0;
    bool have_acft = false;
    float acft_hdg = 0.0f;
    {
        static XPLMDataRef dr_x = XPLMFindDataRef("sim/flightmodel/position/local_x");
        static XPLMDataRef dr_y = XPLMFindDataRef("sim/flightmodel/position/local_y");
        static XPLMDataRef dr_z = XPLMFindDataRef("sim/flightmodel/position/local_z");
        static XPLMDataRef dr_hdg = XPLMFindDataRef("sim/flightmodel/position/psi");
        if (dr_x && dr_y && dr_z) {
            double lat, lon, alt;
            XPLMLocalToWorld(XPLMGetDatad(dr_x), XPLMGetDatad(dr_y), XPLMGetDatad(dr_z),
                             &lat, &lon, &alt);
            acft_hdg = dr_hdg ? XPLMGetDataf(dr_hdg) : 0.0f;
            std::lock_guard<std::mutex> lk(data_mutex_);
            if (airport_.valid) {
                LatLonToENU(lat, lon, acft_east, acft_north);
                have_acft = true;
            }
        }
    }

    // ---- Own-aircraft type (ICAO + engine count), polled every 2 s ----
    {
        auto now = std::chrono::steady_clock::now();
        if (!own_type_polled_ || now - own_type_poll_ > std::chrono::seconds(2)) {
            own_type_polled_ = true;
            own_type_poll_ = now;
            static XPLMDataRef dr_icao =
                XPLMFindDataRef("sim/aircraft/view/acf_ICAO");
            static XPLMDataRef dr_eng =
                XPLMFindDataRef("sim/aircraft/engine/acf_num_engines");
            char icao_buf[41] = {};
            if (dr_icao) XPLMGetDatab(dr_icao, icao_buf, 0, 40);
            std::string prev_icao = own_icao_;
            own_icao_ = NormalizeIcao(icao_buf);
            own_engine_count_ = dr_eng ? XPLMGetDatai(dr_eng) : 0;
            std::string model_file = GetPlane3DModelFile(own_icao_);
            if (plane_3d_) plane_3d_->SetModelFile(model_file);
            if (own_icao_ != prev_icao) {
                Logger::Main("ISFP-xLink:NavDisplay:own aircraft ICAO=" +
                             own_icao_ + " engines=" +
                             std::to_string(own_engine_count_) + " model=" +
                             (model_file.empty() ? std::string("none") : model_file) +
                             "\n");
            }
        }
    }

    // ---- Airport switch handling ----
    // When a new airport's data has just finished loading, re-center the
    // view on the new airport's reference point (ENU origin) by offsetting
    // the pan, and stop following the aircraft until the user re-engages.
    bool airport_just_switched = false;
    {
        std::lock_guard<std::mutex> lk(data_mutex_);
        if (airport_.valid && loaded_icao_ != rot_snap_icao_) {
            rot_snap_icao_ = loaded_icao_;
            airport_just_switched = true;
        }
    }
    // Re-center the view on the new airport only when the user manually
    // picked it. Automatic detection and double-click resets keep following
    // the aircraft so Nav mode can still center on the plane.
    if (airport_just_switched && have_acft && manual_icao_lock_.load()) {
        camera_.pan_east = -acft_east;
        camera_.pan_north = -acft_north;
        camera_.follow_paused_ = true;
    }
    // A planned route is relative to the old airport's reference point —
    // drop it when the airport changes
    if (airport_just_switched && route_active_) {
        ClearTaxiRoute();
    }

    // ---- Update camera transform state ----
    using FM = NavCamera::FollowMode;
    // In Nav mode after switching, ease the pan to zero so the view animates
    // from the current position to following the aircraft (third-person)
    if (camera_.mode == FM::Nav && camera_.nav_transition_panning_) {
        camera_.pan_east  += (0.0 - camera_.pan_east)  * 0.08;
        camera_.pan_north += (0.0 - camera_.pan_north) * 0.08;
        if (fabs(camera_.pan_east) < 1.0 && fabs(camera_.pan_north) < 1.0) {
            camera_.pan_east = 0.0;
            camera_.pan_north = 0.0;
            camera_.nav_transition_panning_ = false;
            camera_.follow_paused_ = false; // now fully following the aircraft
        }
    }
    bool following = (camera_.mode != FM::Normal);
    // A drag while following pauses the follow so the map pans freely
    // while keeping the mode's rotation
    bool use_pan = !following || camera_.follow_paused_;
    if (use_pan) {
        cam_center_east_ = acft_east + camera_.pan_east;
        cam_center_north_ = acft_north + camera_.pan_north;
    } else {
        cam_center_east_ = acft_east;
        cam_center_north_ = acft_north;
    }

    cam_scale_ = 1.0f / camera_.zoom;
    // Rotation target per mode. Projection: ry = sin(h)*sin(rot)+cos(h)*cos(rot)
    // = cos(h-rot), so rot == h aligns heading h with the screen Y axis.
    //   Normal: runway horizontal (heading + 90) -> rot = runway heading + 90
    //   Nav: aircraft nose up          -> rot = aircraft heading
    //   Custom: user-set heading_offset (right-drag rotation)
    //   AlwaysNorth: north up          -> rot = 0
    {
        float target_rot = 0.0f;
        if (camera_.mode == FM::Normal && !airport_.runways.empty()) {
            const auto& rw = airport_.runways.front();
            // Longitude degrees shrink by cos(lat); scale dlon before
            // computing the heading, otherwise the result tilts by
            // several degrees at mid-latitudes
            double de = (rw.lon2 - rw.lon1) * std::cos(rw.lat1 * DEG2RAD);
            double dn = rw.lat2 - rw.lat1;
            // Runway TRUE heading from lat/lon delta (deg, 0=north, cw).
            // The projection works in true-north ENU coords, so the true
            // heading must be used here; applying a magnetic correction
            // would tilt the runway by the local variation angle.
            float rwy_hdg = static_cast<float>(atan2(de, dn) / DEG2RAD);
            target_rot = rwy_hdg + 90.0f; // runway horizontal on screen
            if (target_rot >= 360.0f) target_rot -= 360.0f;
        } else if (camera_.mode == FM::Nav) {
            target_rot = acft_hdg; // aircraft nose points up
        } else if (camera_.mode == FM::Custom) {
            target_rot = camera_.heading_offset;
        }
        // shortest-path angle interpolation; Custom follows the mouse
        // immediately with no easing. On an airport switch the rotation
        // snaps straight to the target instead of easing from the old angle.
        float diff = target_rot - camera_.cur_rot_;
        while (diff > 180.0f) diff -= 360.0f;
        while (diff < -180.0f) diff += 360.0f;
        if (airport_just_switched || camera_.mode == FM::Custom)
            camera_.cur_rot_ = target_rot;
        else
            camera_.cur_rot_ += diff * 0.06f; // slow ease
        if (camera_.cur_rot_ < 0.0f) camera_.cur_rot_ += 360.0f;
        if (camera_.cur_rot_ >= 360.0f) camera_.cur_rot_ -= 360.0f;
    }
    float rot = camera_.cur_rot_ * DEG2RAD;
    cam_cos_ = std::cos(rot);
    cam_sin_ = std::sin(rot);
    cam_eye_h_ = 350.0f * camera_.zoom;               // lower eye = closer third-person view

    // ---- Draw airport geometry ----
    {
        std::lock_guard<std::mutex> lk(data_mutex_);
        if (airport_.valid) {
            // Per-frame projection stats (debug footer below)
            int dbg_vis = 0, dbg_clip = 0, dbg_near = 0;

            // LOD tiers: far = main lines only (no casing/labels), mid adds
            // casing + connectors + designer labels, near adds stand labels
            const bool lod_far = cam_scale_ < 0.10f;
            const bool lod_mid = cam_scale_ < 0.22f;
            const bool pavement_primary = !airport_.has_network;

            // ---- 0. Apron polygon fills (under everything, Gaode styles) ----
            if (st.pavement_fill != 0) {
                for (const auto& ring : airport_.pavement_rings) {
                    if (ring.size() < 3) continue;
                    std::vector<ImVec2> pts;
                    pts.reserve(ring.size());
                    bool ok = true;
                    double cx = 0.0, cy = 0.0;
                    for (const auto& pt : ring) { // (lon, lat)
                        double e, n;
                        LatLonToENU(pt.second, pt.first, e, n);
                        ImVec2 sp;
                        if (!ENUToScreen(e - cam_center_east_, n - cam_center_north_,
                                         map_origin, map_size, sp)) { ok = false; break; }
                        pts.push_back(sp);
                        cx += sp.x; cy += sp.y;
                    }
                    if (!ok || pts.size() < 3) continue;
                    cx /= pts.size(); cy /= pts.size();
                    ImVec2 c((float)cx, (float)cy);
                    // Centroid fan: exact for convex rings, overlap-tolerant
                    // for mildly concave ones at this alpha
                    for (size_t i = 0; i + 1 < pts.size(); ++i)
                        dl->AddTriangleFilled(c, pts[i], pts[i + 1], st.pavement_fill);
                }
            }

            // ---- 1. Pavement (apron) outlines ----
            {
                const ImU32 col_pav = pavement_primary ? st.pavement_line_primary
                                                       : st.pavement_line;
                const float pav_w = pavement_primary ? 1.5f : 1.0f;
                for (const auto& seg : airport_.pavement_segments) {
                    double e1, n1, e2, n2;
                    LatLonToENU(seg.lat1, seg.lon1, e1, n1);
                    LatLonToENU(seg.lat2, seg.lon2, e2, n2);
                    ImVec2 s1, s2;
                    if (!ProjectSegment(e1 - cam_center_east_, n1 - cam_center_north_,
                                        e2 - cam_center_east_, n2 - cam_center_north_,
                                        map_origin, map_size, s1, s2)) { ++dbg_near; continue; }
                    if (!ClipSegmentToRect(map_origin, map_size, s1, s2)) { ++dbg_clip; continue; }
                    dl->AddLine(s1, s2, col_pav, pav_w);
                    ++dbg_vis;
                }
            }

            // ---- 2. Runways: band + dashed centerline + ident label ----
            for (const auto& rw : airport_.runways) {
                double e1, n1, e2, n2;
                LatLonToENU(rw.lat1, rw.lon1, e1, n1);
                LatLonToENU(rw.lat2, rw.lon2, e2, n2);
                ImVec2 s1, s2;
                if (!ProjectSegment(e1 - cam_center_east_, n1 - cam_center_north_,
                                    e2 - cam_center_east_, n2 - cam_center_north_,
                                    map_origin, map_size, s1, s2)) { ++dbg_near; continue; }
                ImVec2 s1_text = s1; // label anchor before clipping moves the endpoint
                if (!ClipSegmentToRect(map_origin, map_size, s1, s2)) { ++dbg_clip; continue; }
                float px_w = (std::max)(2.0f, rw.width_m * cam_scale_);
                dl->AddLine(s1, s2, st.runway, px_w);
                ++dbg_vis;
                // White dashed centerline (Gaode styles, wide enough to fit)
                if (st.runway_dashed && st.runway_center != 0 && px_w >= 5.0f) {
                    float dxs = s2.x - s1.x, dys = s2.y - s1.y;
                    float len = sqrtf(dxs * dxs + dys * dys);
                    if (len > 4.0f) {
                        const float ux = dxs / len, uy = dys / len;
                        const float dash = 10.0f, gap = 8.0f;
                        for (float d = 0.0f; d + dash <= len; d += dash + gap) {
                            dl->AddLine(ImVec2(s1.x + ux * d, s1.y + uy * d),
                                        ImVec2(s1.x + ux * (d + dash), s1.y + uy * (d + dash)),
                                        st.runway_center, 1.6f);
                        }
                    }
                }
                if (cam_scale_ > 0.15f &&
                    s1_text.x >= map_origin.x && s1_text.x <= map_origin.x + map_size.x &&
                    s1_text.y >= map_origin.y && s1_text.y <= map_origin.y + map_size.y) {
                    dl->AddText(s1_text, st.runway_text, rw.ident.c_str());
                }
            }

            // ---- 3. Taxi network: casing underlay then bright fill ----
            // Casing pass (mid+ LOD, named segments): dark outline slightly
            // wider than the fill, with joint circles so polylines don't show
            // hard breaks at corners
            if (!lod_far && st.taxi_casing != 0) {
                const float cas_w = st.taxi_main_w + 2.0f;
                for (const auto& seg : airport_.taxi_segments) {
                    if (seg.name.empty()) continue;
                    double e1, n1, e2, n2;
                    LatLonToENU(seg.lat1, seg.lon1, e1, n1);
                    LatLonToENU(seg.lat2, seg.lon2, e2, n2);
                    ImVec2 s1, s2;
                    if (!ProjectSegment(e1 - cam_center_east_, n1 - cam_center_north_,
                                        e2 - cam_center_east_, n2 - cam_center_north_,
                                        map_origin, map_size, s1, s2)) continue;
                    if (!ClipSegmentToRect(map_origin, map_size, s1, s2)) continue;
                    dl->AddLine(s1, s2, st.taxi_casing, cas_w);
                    dl->AddCircleFilled(s1, cas_w * 0.5f, st.taxi_casing);
                    dl->AddCircleFilled(s2, cas_w * 0.5f, st.taxi_casing);
                }
            }
            // Fill pass: named segments bright, connectors thin (hidden far)
            for (const auto& seg : airport_.taxi_segments) {
                if (lod_far && seg.name.empty()) continue;
                double e1, n1, e2, n2;
                LatLonToENU(seg.lat1, seg.lon1, e1, n1);
                LatLonToENU(seg.lat2, seg.lon2, e2, n2);
                ImVec2 s1, s2;
                if (!ProjectSegment(e1 - cam_center_east_, n1 - cam_center_north_,
                                    e2 - cam_center_east_, n2 - cam_center_north_,
                                    map_origin, map_size, s1, s2)) { ++dbg_near; continue; }
                if (!ClipSegmentToRect(map_origin, map_size, s1, s2)) { ++dbg_clip; continue; }
                dl->AddLine(s1, s2, seg.name.empty() ? st.taxi_link : st.taxi_main,
                            seg.name.empty() ? 1.5f : st.taxi_main_w);
                ++dbg_vis;
            }

            // Debug footer: live projection state — remove once stable
            {
                char dbg[192];
                snprintf(dbg, sizeof(dbg),
                         "%s %s net=%d pav=%d | vis=%d clipR=%d nearR=%d | z=%.2f t=%.2f rot=%.0f",
                         airport_.icao.c_str(), "geo",
                         (int)airport_.taxi_segments.size(), (int)airport_.pavement_segments.size(),
                         dbg_vis, dbg_clip, dbg_near,
                         camera_.zoom, camera_.tilt, camera_.cur_rot_);
                dl->AddText(ImVec2(map_origin.x + 4.0f, map_origin.y + 4.0f),
                            st.debug_text, dbg);
            }

            // Taxiway designator labels: group all edges by name, place one
            // label at the centroid of each name's visible points. Grid-dedupe
            // prevents overlapping labels of the same name.
            if (cam_scale_ > st.lod_label && !lod_far) {
                std::map<std::string, std::pair<double, double>> label_pos; // name -> ENU sum
                std::map<std::string, int> label_cnt;
                for (const auto& seg : airport_.taxi_segments) {
                    if (seg.name.empty()) continue;
                    double e1, n1, e2, n2;
                    LatLonToENU(seg.lat1, seg.lon1, e1, n1);
                    LatLonToENU(seg.lat2, seg.lon2, e2, n2);
                    auto& p = label_pos[seg.name];
                    p.first += e1 + e2; p.second += n1 + n2;
                    label_cnt[seg.name] += 2;
                }
                const float cell = 60.0f; // min pixel distance between labels
                // Grid in world ENU meters (stable under pan/zoom), cell size
                // derived from zoom so it equals ~cell pixels on screen
                double wcell = cell * camera_.zoom;
                std::map<std::pair<long long,long long>, std::string> grid;
                for (auto& kv : label_pos) {
                    double ce = kv.second.first / label_cnt[kv.first];
                    double cn = kv.second.second / label_cnt[kv.first];
                    ImVec2 s;
                    if (!ENUToScreen(ce - cam_center_east_, cn - cam_center_north_,
                                     map_origin, map_size, s)) continue;
                    if (s.x < map_origin.x || s.x > map_origin.x + map_size.x ||
                        s.y < map_origin.y || s.y > map_origin.y + map_size.y) continue;
                    auto key = std::make_pair((long long)(ce / wcell), (long long)(cn / wcell));
                    if (grid.count(key)) continue; // another label occupies this cell
                    grid[key] = kv.first;
                    if (st.label_shadow != 0)
                        dl->AddText(ImVec2(s.x + 1.0f, s.y + 1.0f), st.label_shadow, kv.first.c_str());
                    dl->AddText(s, st.label_text, kv.first.c_str());
                }
            }

            // taxi-label points (taxiway designators), same grid dedupe as gates
            if (cam_scale_ > st.lod_label && !lod_far && !airport_.named_nodes.empty()) {
                const float lcell = 60.0f;
                double wlcell = lcell * camera_.zoom;
                std::map<std::pair<long long, long long>, bool> lgrid;
                for (const auto& nd : airport_.named_nodes) {
                    double e, n;
                    LatLonToENU(nd.lat, nd.lon, e, n);
                    auto key = std::make_pair((long long)(e / wlcell), (long long)(n / wlcell));
                    if (lgrid.count(key)) continue;
                    lgrid[key] = true;
                    ImVec2 s;
                    if (!ENUToScreen(e - cam_center_east_, n - cam_center_north_,
                                     map_origin, map_size, s)) continue;
                    if (s.x < map_origin.x || s.x > map_origin.x + map_size.x ||
                        s.y < map_origin.y || s.y > map_origin.y + map_size.y) continue;
                    if (st.label_shadow != 0)
                        dl->AddText(ImVec2(s.x + 1.0f, s.y + 1.0f), st.label_shadow, nd.name.c_str());
                    dl->AddText(s, st.label_text, nd.name.c_str());
                }
            }

            // Parking stand labels: dots + numbers, zoom-gated per the style
            // LOD thresholds. Grid dedupe uses world ENU coords so labels
            // don't flicker while panning.
            if (cam_scale_ > st.lod_stand) {
                const ImU32 col_gate     = st.gate_dot;
                const ImU32 col_gate_txt = st.gate_text;
                const float gcell = 40.0f;
                double wgcell = gcell * camera_.zoom;
                std::map<std::pair<long long,long long>, bool> ggrid;
                for (const auto& g : airport_.gates) {
                    double e, n;
                    LatLonToENU(g.lat, g.lon, e, n);
                    auto key = std::make_pair((long long)(e / wgcell), (long long)(n / wgcell));
                    if (ggrid.count(key)) continue; // another label occupies this cell
                    ggrid[key] = true;
                    ImVec2 s;
                    if (!ENUToScreen(e - cam_center_east_, n - cam_center_north_,
                                     map_origin, map_size, s)) continue;
                    if (s.x < map_origin.x || s.x > map_origin.x + map_size.x ||
                        s.y < map_origin.y || s.y > map_origin.y + map_size.y) continue;
                    dl->AddCircleFilled(s, 2.5f, col_gate);
                    if (cam_scale_ > st.lod_stand_txt) {
                        if (st.label_shadow != 0)
                            dl->AddText(ImVec2(s.x + 1.0f, s.y + 1.0f), st.label_shadow, g.name.c_str());
                        dl->AddText(s, col_gate_txt, g.name.c_str());
                    }
                }
            }
        }
    }

    // ---- Planned taxi route overlay (click-to-plan) ----
    // Gaode-style: dark casing + blue fill, passed sections greyed, target
    // pin with remaining distance, turn-by-turn bubble (Nav mode, close-up)
    if (route_active_ && !route_enu_.empty()) {
        // Progress: arc length of the closest route point to the aircraft
        double prog_s = -1.0;
        if (have_acft) {
            double best = 2500.0; // 50 m off-route tolerance (squared)
            double acc = 0.0;
            for (size_t i = 0; i + 1 < route_enu_.size(); ++i) {
                double ex = route_enu_[i].first - acft_east;
                double ny = route_enu_[i].second - acft_north;
                double dx = route_enu_[i + 1].first - route_enu_[i].first;
                double dy = route_enu_[i + 1].second - route_enu_[i].second;
                double len2 = dx * dx + dy * dy;
                double u = (len2 > 1e-9)
                    ? std::clamp(-(ex * dx + ny * dy) / len2, 0.0, 1.0) : 0.0;
                double px = ex + dx * u, py = ny + dy * u;
                double d2 = px * px + py * py;
                if (d2 < best) { best = d2; prog_s = acc + u * std::sqrt(len2); }
                acc += std::sqrt(len2);
            }
        }
        const double route_draw_len = route_len_m_;
        (void)route_draw_len;

        // Corner detection: interior vertices turning more than 30 deg
        struct RtCorner { double s; double e, n; double turn; };
        std::vector<RtCorner> corners;
        {
            double acc = 0.0;
            for (size_t i = 1; i + 1 < route_enu_.size(); ++i) {
                double d1x = route_enu_[i].first - route_enu_[i - 1].first;
                double d1y = route_enu_[i].second - route_enu_[i - 1].second;
                double d2x = route_enu_[i + 1].first - route_enu_[i].first;
                double d2y = route_enu_[i + 1].second - route_enu_[i].second;
                acc += std::sqrt(d1x * d1x + d1y * d1y);
                double a1 = std::atan2(d1y, d1x), a2 = std::atan2(d2y, d2x);
                double turn = (a2 - a1) * RAD2DEG;
                while (turn > 180.0) turn -= 360.0;
                while (turn < -180.0) turn += 360.0;
                if (std::fabs(turn) > 30.0)
                    corners.push_back({ acc, route_enu_[i].first, route_enu_[i].second, turn });
            }
        }

        auto seg_color = [&](bool passed) {
            return (passed && st.route_passed != 0) ? st.route_passed : st.route_fill;
        };

        // Casing pass (dark outline under the colored route)
        if (st.route_casing != 0) {
            for (size_t i = 0; i + 1 < route_enu_.size(); ++i) {
                ImVec2 s1, s2;
                if (!ProjectSegment(route_enu_[i].first - cam_center_east_,
                                    route_enu_[i].second - cam_center_north_,
                                    route_enu_[i + 1].first - cam_center_east_,
                                    route_enu_[i + 1].second - cam_center_north_,
                                    map_origin, map_size, s1, s2)) continue;
                if (!ClipSegmentToRect(map_origin, map_size, s1, s2)) continue;
                dl->AddLine(s1, s2, st.route_casing, st.route_w + 2.0f);
            }
        }

        // Fill pass with progress split at the aircraft's projected position
        ImVec2 target(0.0f, 0.0f);
        bool has_target = false;
        {
            double acc = 0.0;
            for (size_t i = 0; i + 1 < route_enu_.size(); ++i) {
                double e1 = route_enu_[i].first, n1 = route_enu_[i].second;
                double e2 = route_enu_[i + 1].first, n2 = route_enu_[i + 1].second;
                double dx = e2 - e1, dy = n2 - n1;
                double len = std::sqrt(dx * dx + dy * dy);
                double s0 = acc, s1s = acc + len;
                acc = s1s;
                ImVec2 pa, pb;
                if (!ProjectSegment(e1 - cam_center_east_, n1 - cam_center_north_,
                                    e2 - cam_center_east_, n2 - cam_center_north_,
                                    map_origin, map_size, pa, pb)) continue;
                target = pb;
                has_target = true;
                bool fully_passed = (prog_s >= 0.0 && prog_s >= s1s);
                bool partially = (prog_s >= 0.0 && prog_s > s0 && prog_s < s1s);
                if (partially) {
                    double u = (prog_s - s0) / len;
                    double mx = e1 + dx * u, my = n1 + dy * u;
                    ImVec2 pm;
                    if (!ProjectSegment(mx - cam_center_east_, my - cam_center_north_,
                                        e2 - cam_center_east_, n2 - cam_center_north_,
                                        map_origin, map_size, pm, pb)) continue;
                    ImVec2 pm2 = pm;
                    if (!ProjectSegment(e1 - cam_center_east_, n1 - cam_center_north_,
                                        mx - cam_center_east_, my - cam_center_north_,
                                        map_origin, map_size, pm, pm2)) continue;
                    if (!ClipSegmentToRect(map_origin, map_size, pm, pm2)) continue;
                    dl->AddLine(pm, pm2, seg_color(true), st.route_w);
                    if (!ClipSegmentToRect(map_origin, map_size, pm2, pb)) continue;
                    dl->AddLine(pm2, pb, seg_color(false), st.route_w);
                } else {
                    if (!ClipSegmentToRect(map_origin, map_size, pa, pb)) continue;
                    dl->AddLine(pa, pb, seg_color(fully_passed), st.route_w);
                }
            }
        }
        if (has_target) {
            // Destination pin: dot + ring + tail
            dl->AddCircleFilled(target, 5.0f, st.route_fill);
            if (st.route_casing != 0)
                dl->AddCircle(target, 6.2f, st.route_casing, 0, 1.5f);
            char len_buf[32];
            snprintf(len_buf, sizeof(len_buf), "%.2f km", route_len_m_ / 1000.0);
            if (st.label_shadow != 0)
                dl->AddText(ImVec2(target.x + 9.0f, target.y - 7.0f), st.label_shadow, len_buf);
            dl->AddText(ImVec2(target.x + 8.0f, target.y - 8.0f), st.route_text, len_buf);
        }

        // Turn-by-turn: next corner bubble above the aircraft (Nav, close-up)
        if (camera_.mode == FM::Nav && have_acft && prog_s >= 0.0 && cam_scale_ > 0.15f) {
            const RtCorner* next = nullptr;
            for (const auto& c : corners)
                if (c.s > prog_s + 1.0 && (!next || c.s < next->s)) next = &c;
            if (next) {
                double dist = next->s - prog_s;
                if (dist < 200.0) {
                    ImVec2 base;
                    if (ENUToScreen(acft_east - cam_center_east_,
                                    acft_north - cam_center_north_,
                                    map_origin, map_size, base)) {
                        char tb[48];
                        snprintf(tb, sizeof(tb), "%s %.0f m",
                                 next->turn > 0.0 ? "->" : "<-", dist);
                        ImVec2 tsz = ImGui::CalcTextSize(tb);
                        ImVec2 b0(base.x - tsz.x * 0.5f - 6.0f,
                                  base.y - 34.0f - tsz.y * 0.5f);
                        ImVec2 b1(b0.x + tsz.x + 12.0f, b0.y + tsz.y + 6.0f);
                        dl->AddRectFilled(b0, b1, st.bubble_bg, 4.0f);
                        dl->AddText(ImVec2(b0.x + 6.0f, b0.y + 3.0f), st.bubble_text, tb);
                        // Chevron at the corner position oriented along the exit
                        double cx = next->e, cy = next->n;
                        ImVec2 cs;
                        if (ENUToScreen(cx - cam_center_east_, cy - cam_center_north_,
                                        map_origin, map_size, cs)) {
                            float dir = (next->turn > 0.0f) ? 1.0f : -1.0f;
                            float sz = 7.0f;
                            dl->AddTriangleFilled(
                                ImVec2(cs.x + sz * dir, cs.y),
                                ImVec2(cs.x - sz * dir * 0.4f, cs.y - sz),
                                ImVec2(cs.x - sz * dir * 0.4f, cs.y + sz),
                                st.route_fill);
                        }
                    }
                }
            }
        }
    }

    // Aircraft icon: Gaode styles draw a blue dot + heading cone + breathing
    // halo; Classic keeps the heading triangle
    if (have_acft) {
        float rel = acft_hdg * DEG2RAD;
        double fx = std::sin(rel), fy = std::cos(rel); // heading vector in ENU
        double rfx = fx * cam_cos_ - fy * cam_sin_;
        double rfy = fx * cam_sin_ + fy * cam_cos_;
        ImVec2 base;
        if (ENUToScreen(acft_east - cam_center_east_, acft_north - cam_center_north_,
                        map_origin, map_size, base)) {
            const float screen_ang = atan2f(-(float)rfy, (float)rfx);
            const bool allow3d =
                (plane_trigger_cfg_ == 0) || (camera_.mode == FM::Nav);
            bool want3d = false;
            if (plane_mode_cfg_ == 2) {
                want3d = true;
            } else if (plane_mode_cfg_ == 0) {
                if (!plane_visual_3d_ && allow3d && camera_.tilt > 0.10f)
                    plane_visual_3d_ = true;
                else if (plane_visual_3d_ &&
                         (!allow3d || camera_.tilt < 0.04f))
                    plane_visual_3d_ = false;
                want3d = plane_visual_3d_;
            }

            float dpi = ImGui::GetFontSize() / 14.0f;
            if (dpi < 0.75f) dpi = 0.75f;
            bool drawn = false;

            if (want3d && plane_3d_) {
                int fw = 0, fh = 0;
                float model_px = plane_model_size_cfg_ * dpi;
                unsigned int tex =
                    plane_3d_->GetTexture(camera_.tilt, model_px, fw, fh);
                if (tex != 0) {
                    const float tilt01 = std::clamp(camera_.tilt, 0.0f, 1.0f);
                    const float lift = model_px * (0.05f + 0.20f * tilt01);
                    if (plane_shadow_cfg_) {
                        dl->AddEllipseFilled(
                            ImVec2(base.x, base.y + model_px * 0.08f),
                            ImVec2(model_px * 0.30f, model_px * 0.11f),
                            IM_COL32(0, 0, 0, 90));
                    }
                    DrawPlaneImageQuad(dl, tex,
                                       ImVec2(base.x, base.y - lift),
                                       model_px,
                                       screen_ang + 1.5707963267948966f,
                                       IM_COL32_WHITE, true);
                    drawn = true;
                }
            }
            if (!drawn && plane_icon2d_) {
                PlaneIconCategory cat =
                    GetPlaneIconCategory(own_icao_, own_engine_count_);
                drawn = plane_icon2d_->Draw(dl, base, screen_ang, cat,
                                            st.acft_dot,
                                            plane_icon_size_cfg_ * dpi,
                                            plane_shadow_cfg_);
            }
            if (!drawn) {
                if (st.acft_dot_style) {
                    // Breathing halo (2 s cycle)
                    if (st.acft_halo) {
                        float breath = 0.5f + 0.5f * sinf((float)ImGui::GetTime() * 3.14159f);
                        dl->AddCircleFilled(base, 10.0f + 6.0f * breath, st.acft_halo);
                    }
                    // Heading cone (+/-25 deg)
                    if (st.acft_cone) {
                        const float ang = atan2f(-(float)rfy, (float)rfx); // screen y-down
                        const float half = 25.0f * DEG2RAD;
                        dl->PathLineTo(base);
                        dl->PathArcTo(base, 18.0f, ang - half, ang + half, 14);
                        dl->PathFillConvex(st.acft_cone);
                    }
                    // Dot + ring
                    dl->AddCircleFilled(base, 5.5f, st.acft_dot);
                    if (st.acft_ring)
                        dl->AddCircle(base, 6.7f, st.acft_ring, 0, 2.0f);
                } else {
                    ImU32 col_acft = st.acft_dot;
                    float len = 10.0f;
                    ImVec2 tip(base.x + static_cast<float>(rfx) * len,
                               base.y - static_cast<float>(rfy) * len);
                    ImVec2 left(base.x + static_cast<float>(-rfx * 0.6 - rfy * 0.5) * len * 0.7f,
                                base.y - static_cast<float>(-rfy * 0.6 + rfx * 0.5) * len * 0.7f);
                    ImVec2 right(base.x + static_cast<float>(-rfx * 0.6 + rfy * 0.5) * len * 0.7f,
                                 base.y - static_cast<float>(-rfy * 0.6 - rfx * 0.5) * len * 0.7f);
                    dl->AddTriangleFilled(tip, left, right, col_acft);
                }
            }
        }
    }

    // ---- Interaction: wheel zoom + map-area drag pan ----
    // An invisible button fills the whole map area, making it an ImGui item:
    // dragging it pans the map; dragging the title bar moves the window.
    // The two gestures are now handled by separate widgets and cannot conflict.
    {
        ImGui::InvisibleButton("##nav_map_drag", map_size,
                               ImGuiButtonFlags_MouseButtonLeft |
                               ImGuiButtonFlags_MouseButtonRight);
        bool map_active = ImGui::IsItemActive();
        bool map_hovered = ImGui::IsItemHovered();
        // Distinguish which button is driving the current drag
        bool left_drag  = map_active && ImGui::IsMouseDragging(ImGuiMouseButton_Left);
        bool right_drag = map_active && ImGui::IsMouseDragging(ImGuiMouseButton_Right);

        // Wheel zoom: combine XPLM-callback wheel (main path) and io wheel.
        // Clamp the per-frame delta so the two paths can never double-zoom.
        int xplm_wheel = pending_wheel_.exchange(0);
        float wheel = std::clamp((float)xplm_wheel + ImGui::GetIO().MouseWheel,
                                 -4.0f, 4.0f);
        bool scrolling = (wheel != 0.0f && (map_hovered || map_active));
        if (scrolling) {
            camera_.zoom *= (wheel > 0) ? 0.82f : 1.22f;
            // Nav mode caps the max zoom closer (5); other modes allow 12
            const float max_z = (camera_.mode == FM::Nav) ? 5.0f : 12.0f;
            camera_.zoom = std::clamp(camera_.zoom, 0.5f, max_z);
            // A manual wheel zoom in Nav mode locks the zoom so it isn't
            // eased back to the default close-up value
            if (camera_.mode == FM::Nav)
                camera_.nav_zoom_locked_ = true;
        }

        // While a follow mode is active, the camera always eases toward that
        // mode's zoom (Nav: closest 3P view; AlwaysNorth: keep current zoom).
        // A manual wheel scroll temporarily suspends the animation.
        if (camera_.mode == FM::Nav && !scrolling && !camera_.nav_zoom_locked_) {
            const float kNavZoom = 0.5f; // matches the min-zoom guard
            if (fabsf(camera_.zoom - kNavZoom) > 0.005f) {
                camera_.zoom += (kNavZoom - camera_.zoom) * 0.06f; // slow ease
                if (fabsf(camera_.zoom - kNavZoom) < 0.005f)
                    camera_.zoom = kNavZoom;
            }
        } else if (camera_.zoom_anim_target_ > 0.0f && !scrolling) {
            // Zoom restore animation when returning to Normal
            camera_.zoom += (camera_.zoom_anim_target_ - camera_.zoom) * 0.06f;
            if (fabsf(camera_.zoom - camera_.zoom_anim_target_) < 0.01f) {
                camera_.zoom = camera_.zoom_anim_target_;
                camera_.zoom_anim_target_ = 0.0f;
            }
        }

        // Tilt follows zoom. While scrolling, the zoom changes per wheel
        // notch (x1.22/frame) — easing tilt at the old 0.08 rate left it
        // ~10x behind, holding the view in a mismatched high-zoom +
        // high-tilt state where the depth-axis foreshortening mangled the
        // airport layout. Track the target tightly while scrolling; keep
        // the gentle ease when idle so entry/exit still animates smoothly.
        {
            float target_tilt = std::clamp((1.8f - camera_.zoom) / 1.45f, 0.0f, 1.0f);
            const float k = scrolling ? 0.55f : 0.08f;
            camera_.tilt += (target_tilt - camera_.tilt) * k;
        }

        if (left_drag) {
            camera_.nav_transition_panning_ = false; // user takes over the pan
            // In a follow mode, dragging pans the map without leaving the
            // mode; the view stops following the aircraft until reset
            if (following && !camera_.follow_paused_) {
                camera_.follow_paused_ = true;
                camera_.pan_east = 0.0;
                camera_.pan_north = 0.0;
            }
            ImVec2 dv = ImGui::GetIO().MouseDelta;
            double dx = -(dv.x / cam_scale_);
            double dy = (dv.y / cam_scale_);
            camera_.pan_east  += dx * cam_cos_ + dy * cam_sin_;
            camera_.pan_north += -dx * cam_sin_ + dy * cam_cos_;
        }
        // Right-drag on map: rotate the view angle -> switches to Custom mode.
        // Rotation starts from the current view angle, not from the last
        // heading_offset, so the view doesn't jump to north-up on entry.
        if (right_drag) {
            ImVec2 dv = ImGui::GetIO().MouseDelta;
            if (camera_.mode != FM::Custom) {
                camera_.mode = FM::Custom;
                camera_.follow_aircraft = true; // Custom still follows position
                // Keep follow_paused_ so a manually selected airport stays
                // centered while rotating instead of jumping back to the
                // aircraft position
                camera_.heading_offset = camera_.cur_rot_; // continue from current angle
            }
            camera_.heading_offset += dv.x * 0.4f; // deg per pixel
            if (camera_.heading_offset < 0.0f) camera_.heading_offset += 360.0f;
            if (camera_.heading_offset >= 360.0f) camera_.heading_offset -= 360.0f;
        }
        // ---- Click-to-plan: a left press->release that barely moves plans
        // a taxi route to that point. Planning is deferred ~250ms so the
        // first click of a double-click (view reset) doesn't fire a stray
        // route.
        if (map_hovered && ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
            click_press_x_ = ImGui::GetIO().MousePos.x;
            click_press_y_ = ImGui::GetIO().MousePos.y;
            click_press_valid_ = true;
        }
        if (click_press_valid_ && ImGui::IsMouseReleased(ImGuiMouseButton_Left)) {
            click_press_valid_ = false;
            float mdx = ImGui::GetIO().MousePos.x - click_press_x_;
            float mdy = ImGui::GetIO().MousePos.y - click_press_y_;
            if (fabsf(mdx) + fabsf(mdy) < 6.0f) { // a click, not a drag
                double ce, cn;
                if (ScreenToENU(ImGui::GetIO().MousePos, map_origin, map_size, ce, cn)) {
                    click_pending_ = true;
                    click_e_ = ce;
                    click_n_ = cn;
                    click_pending_at_ = std::chrono::steady_clock::now();
                }
            }
        }
        if (click_pending_) {
            double waited = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - click_pending_at_).count();
            if (waited >= 0.25) {
                click_pending_ = false;
                if (!ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) {
                    std::string plan_err;
                    if (!PlanTaxiRoute(click_e_, click_n_, plan_err)) {
                        route_msg_ = plan_err;
                        route_msg_until_ = std::chrono::steady_clock::now() +
                                           std::chrono::seconds(4);
                        Logger::Main(("ISFP-xLink:NavDisplay:路线规划失败: " + plan_err + "\n").c_str());
                    }
                }
            }
        }
        // Double-click on map to re-follow, reset the view, and reload the
        // aircraft's current nearest airport
        if (map_hovered && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) {
            camera_.Reset();
            manual_icao_lock_.store(false); // stop holding a manual airport
            ReloadCurrentAirport();
            click_pending_ = false;
            ClearTaxiRoute();
        }
    }

    // Transient route status message (planned / failed reason)
    if (!route_msg_.empty() && std::chrono::steady_clock::now() < route_msg_until_) {
        if (st.label_shadow != 0)
            dl->AddText(ImVec2(map_origin.x + 5.0f, map_origin.y + 19.0f),
                        st.label_shadow, route_msg_.c_str());
        dl->AddText(ImVec2(map_origin.x + 4.0f, map_origin.y + 18.0f),
                    st.route_text, route_msg_.c_str());
    }

    // Record window rect in X-Plane screen coords (y-up, bottom-left origin)
    // for the mouse/wheel capture hit-test. ImGui uses y-down coords, so
    // the y axis must be flipped here.
    {
        ImVec2 wp = ImGui::GetWindowPos();
        ImVec2 ws = ImGui::GetWindowSize();
        int sw, sh;
        XPLMGetScreenSize(&sw, &sh);
        int left   = (int)wp.x;
        int right  = (int)(wp.x + ws.x);
        int top    = sh - (int)wp.y;          // ImGui top -> X-Plane top
        int bottom = sh - (int)(wp.y + ws.y); // ImGui bottom -> X-Plane bottom
        if (g_imgui) {
            g_imgui->SetNavWindowRect(left, bottom, right, top);
        }
    }

    // Persist the window size to Settings.json when the user resizes it.
    // The size members update every frame; the file write is throttled.
    {
        ImVec2 sz = ImGui::GetWindowSize();
        int w = (int)sz.x, h = (int)sz.y;
        if (w != saved_win_w_ || h != saved_win_h_) {
            saved_win_w_ = w;
            saved_win_h_ = h;
            if (g_config) {
                g_config->SetInt("plugin.navdisplay.window.width", w);
                g_config->SetInt("plugin.navdisplay.window.height", h);
                auto now = std::chrono::steady_clock::now();
                if (std::chrono::duration_cast<std::chrono::milliseconds>(
                        now - last_win_size_save_).count() > 500) {
                    g_config->Save();
                    last_win_size_save_ = now;
                }
            }
        }
    }

    ImGui::End();
}

} // namespace ISFP
