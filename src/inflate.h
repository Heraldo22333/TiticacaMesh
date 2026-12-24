#pragma once
#include <cstdint>
#include <cstring>
#include <vector>
#include <stdexcept>
#include <algorithm>

// Descompresor RFC 1951 (DEFLATE) y RFC 1950 (zlib) en C++ puro, cero dependencias externas.
// Se usa para el DEM incrustado (RCDATA), archivos .zip y GeoTIFF (.tif) comprimidos con DEFLATE.
namespace tm_inflate {

struct BitReader {
    const uint8_t* data;
    size_t size;
    size_t bytePos = 0;
    uint32_t bitBuf = 0;
    int bitCount = 0;

    BitReader(const uint8_t* d, size_t s) : data(d), size(s) {}

    uint32_t readBits(int n) {
        while (bitCount < n) {
            if (bytePos >= size) return 0;
            bitBuf |= static_cast<uint32_t>(data[bytePos++]) << bitCount;
            bitCount += 8;
        }
        uint32_t val = bitBuf & ((1u << n) - 1u);
        bitBuf >>= n;
        bitCount -= n;
        return val;
    }

    void alignByte() {
        bitBuf = 0;
        bitCount = 0;
    }
};

struct HuffTree {
    static constexpr int MAX_BITS = 15;
    int count[MAX_BITS + 1] = {};
    int symbol[320] = {};

    bool build(const int* lengths, int numSymbols) {
        std::memset(count, 0, sizeof(count));
        for (int i = 0; i < numSymbols; i++) {
            if (lengths[i] < 0 || lengths[i] > MAX_BITS) return false;
            count[lengths[i]]++;
        }
        count[0] = 0;
        int offs[MAX_BITS + 1] = {};
        for (int b = 1; b < MAX_BITS; b++) offs[b + 1] = offs[b] + count[b];
        for (int i = 0; i < numSymbols; i++) {
            if (lengths[i] != 0) symbol[offs[lengths[i]]++] = i;
        }
        return true;
    }

    int decode(BitReader& br) const {
        int code = 0, first = 0, index = 0;
        for (int len = 1; len <= MAX_BITS; len++) {
            code |= static_cast<int>(br.readBits(1));
            int c = count[len];
            if (code - c < first) return symbol[index + (code - first)];
            index += c;
            first = (first + c) << 1;
            code <<= 1;
        }
        return -1;
    }
};

inline bool inflateRaw(const uint8_t* src, size_t srcLen, std::vector<uint8_t>& out, size_t reserveHint = 0) {
    out.clear();
    if (reserveHint > 0) out.reserve(reserveHint);

    static const int lenBase[29]  = {3,4,5,6,7,8,9,10,11,13,15,17,19,23,27,31,35,43,51,59,67,83,99,115,131,163,195,227,258};
    static const int lenExtra[29] = {0,0,0,0,0,0,0,0,1,1,1,1,2,2,2,2,3,3,3,3,4,4,4,4,5,5,5,5,0};
    static const int distBase[30] = {1,2,3,4,5,7,9,13,17,25,33,49,65,97,129,193,257,385,513,769,1025,1537,2049,3073,4097,6145,8193,12289,16385,24577};
    static const int distExtra[30]= {0,0,0,0,1,1,2,2,3,3,4,4,5,5,6,6,7,7,8,8,9,9,10,10,11,11,12,12,13,13};
    static const int clOrder[19]  = {16,17,18,0,8,7,9,6,10,5,11,4,12,3,13,2,14,1,15};

    // Arboles fijos RFC 1951
    HuffTree fixedLit, fixedDist;
    {
        int lens[288];
        int i = 0;
        for (; i <= 143; i++) lens[i] = 8;
        for (; i <= 255; i++) lens[i] = 9;
        for (; i <= 279; i++) lens[i] = 7;
        for (; i <= 287; i++) lens[i] = 8;
        fixedLit.build(lens, 288);
        int dlens[32];
        for (int j = 0; j < 32; j++) dlens[j] = 5;
        fixedDist.build(dlens, 32);
    }

    BitReader br(src, srcLen);
    bool bfinal = false;
    while (!bfinal) {
        bfinal = br.readBits(1) != 0;
        uint32_t btype = br.readBits(2);
        if (btype == 0) {
            br.alignByte();
            if (br.bytePos + 4 > br.size) return false;
            uint16_t len = static_cast<uint16_t>(br.data[br.bytePos] | (br.data[br.bytePos + 1] << 8));
            br.bytePos += 4;
            if (br.bytePos + len > br.size) return false;
            out.insert(out.end(), br.data + br.bytePos, br.data + br.bytePos + len);
            br.bytePos += len;
        } else if (btype == 1 || btype == 2) {
            HuffTree dynLit, dynDist;
            const HuffTree* litTree = &fixedLit;
            const HuffTree* distTree = &fixedDist;
            if (btype == 2) {
                int hlit  = static_cast<int>(br.readBits(5)) + 257;
                int hdist = static_cast<int>(br.readBits(5)) + 1;
                int hclen = static_cast<int>(br.readBits(4)) + 4;
                int clLens[19] = {};
                for (int i = 0; i < hclen; i++) clLens[clOrder[i]] = static_cast<int>(br.readBits(3));
                HuffTree clTree;
                if (!clTree.build(clLens, 19)) return false;

                int total = hlit + hdist;
                int lengths[320] = {};
                int idx = 0;
                while (idx < total) {
                    int sym = clTree.decode(br);
                    if (sym < 0) return false;
                    if (sym < 16) {
                        lengths[idx++] = sym;
                    } else if (sym == 16) {
                        if (idx == 0) return false;
                        int rep = static_cast<int>(br.readBits(2)) + 3;
                        int prev = lengths[idx - 1];
                        while (rep-- > 0 && idx < total) lengths[idx++] = prev;
                    } else if (sym == 17) {
                        int rep = static_cast<int>(br.readBits(3)) + 3;
                        while (rep-- > 0 && idx < total) lengths[idx++] = 0;
                    } else if (sym == 18) {
                        int rep = static_cast<int>(br.readBits(7)) + 11;
                        while (rep-- > 0 && idx < total) lengths[idx++] = 0;
                    } else return false;
                }
                if (!dynLit.build(lengths, hlit)) return false;
                if (!dynDist.build(lengths + hlit, hdist)) return false;
                litTree = &dynLit;
                distTree = &dynDist;
            }

            while (true) {
                int sym = litTree->decode(br);
                if (sym < 0) return false;
                if (sym < 256) {
                    out.push_back(static_cast<uint8_t>(sym));
                } else if (sym == 256) {
                    break;
                } else {
                    int lidx = sym - 257;
                    if (lidx < 0 || lidx >= 29) return false;
                    int length = lenBase[lidx] + static_cast<int>(br.readBits(lenExtra[lidx]));
                    int dsym = distTree->decode(br);
                    if (dsym < 0 || dsym >= 30) return false;
                    int dist = distBase[dsym] + static_cast<int>(br.readBits(distExtra[dsym]));
                    if (dist <= 0 || static_cast<size_t>(dist) > out.size()) return false;
                    size_t start = out.size() - static_cast<size_t>(dist);
                    for (int k = 0; k < length; k++) out.push_back(out[start + k]);
                }
            }
        } else {
            return false;
        }
    }
    return true;
}

inline bool inflateZlib(const uint8_t* src, size_t srcLen, std::vector<uint8_t>& out, size_t reserveHint = 0) {
    if (srcLen < 6) return false;
    uint8_t cmf = src[0], flg = src[1];
    if ((cmf & 0x0F) != 8) return false;
    if (((static_cast<uint16_t>(cmf) << 8) | flg) % 31 != 0) return false;
    size_t hdr = (flg & 0x20) ? 6 : 2;
    if (hdr + 4 > srcLen) return false;
    return inflateRaw(src + hdr, srcLen - hdr - 4, out, reserveHint);
}

} // namespace tm_inflate
