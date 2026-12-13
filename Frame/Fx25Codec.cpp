#include "Fx25Codec.hpp"

#include <cstring>

namespace frame::fx25 {
namespace {
constexpr uint64_t Tag07 = 0x1EB7B9CDBC09C00EULL;
constexpr uint8_t Flag = 0x7E;

struct Gf {
    uint8_t exp[510]{};
    uint8_t log[256]{};
    Gf() {
        uint16_t x = 1;
        for (unsigned i = 0; i < 255; ++i) {
            exp[i] = uint8_t(x); log[x] = uint8_t(i);
            x <<= 1; if (x & 0x100u) x ^= 0x11Du;
        }
        for (unsigned i = 255; i < 510; ++i) exp[i] = exp[i - 255];
    }
    uint8_t mul(uint8_t a, uint8_t b) const {
        return (!a || !b) ? 0 : exp[unsigned(log[a]) + unsigned(log[b])];
    }
    uint8_t div(uint8_t a, uint8_t b) const {
        if (!a) return 0;
        if (!b) return 0;
        int e = int(log[a]) - int(log[b]); if (e < 0) e += 255;
        return exp[unsigned(e)];
    }
    uint8_t alpha(int e) const {
        e %= 255; if (e < 0) e += 255; return exp[unsigned(e)];
    }
    uint8_t power(uint8_t a, unsigned n) const {
        return n == 0 ? 1 : (!a ? 0 : alpha(int(log[a]) * int(n)));
    }
};
const Gf& gf() { static const Gf value{}; return value; }

struct Generator {
    uint8_t c[ParityBytes + 1]{};
    Generator() {
        c[0] = 1;
        size_t degree = 0;
        for (unsigned r = 1; r <= ParityBytes; ++r) {
            uint8_t next[ParityBytes + 1]{};
            const uint8_t root = gf().alpha(int(r));
            next[0] = c[0];
            for (size_t i = 1; i <= degree; ++i)
                next[i] = uint8_t(c[i] ^ gf().mul(c[i - 1], root));
            next[degree + 1] = gf().mul(c[degree], root);
            std::memcpy(c, next, sizeof(c)); ++degree;
        }
    }
};
const Generator& gen() { static const Generator value{}; return value; }

void putTag(uint8_t* out) {
    for (size_t i = 0; i < TagBytes; ++i) out[i] = uint8_t(Tag07 >> (8 * i));
}

bool bit(uint8_t* data, size_t& count, bool value) {
    if (count >= DataBytes * 8) return false;
    const uint8_t mask = uint8_t(1u << (count % 8));
    if (value) data[count / 8] |= mask;
    else data[count / 8] &= uint8_t(~mask);
    ++count; return true;
}

bool appendFlag(uint8_t* data, size_t& count) {
    for (unsigned i = 0; i < 8; ++i)
        if (!bit(data, count, (Flag >> i) & 1u)) return false;
    return true;
}

bool appendStuffed(uint8_t* data, size_t& count, uint8_t value,
                   bool msbFirst, unsigned& ones) {
    for (unsigned i = 0; i < 8; ++i) {
        const unsigned shift = msbFirst ? 7 - i : i;
        const bool b = (value >> shift) & 1u;
        if (!bit(data, count, b)) return false;
        if (b) {
            if (++ones == 5) { if (!bit(data, count, false)) return false; ones = 0; }
        } else ones = 0;
    }
    return true;
}

bool makeData(const uint8_t* ax25, size_t length, uint8_t data[DataBytes]) {
    if (!ax25 || length < 2) return false;
    std::memset(data, 0, DataBytes);
    size_t count = 0;
    if (!appendFlag(data, count)) return false;
    unsigned ones = 0;
    for (size_t i = 0; i + 2 < length; ++i)
        if (!appendStuffed(data, count, ax25[i], false, ones)) return false;
    // FX.25 maps AX.25's FCS bits in reverse-bit order so every serialized
    // FX.25 octet is LSB-first while preserving AX.25 FCS transmission order.
    if (!appendStuffed(data, count, ax25[length - 2], true, ones) ||
        !appendStuffed(data, count, ax25[length - 1], true, ones) ||
        !appendFlag(data, count)) return false;
    // Continue with complete LSB-first 0x7E flag patterns. This also handles
    // the fractional pad octet when the AX.25 closing flag is not byte-aligned.
    unsigned padBit = 0;
    while (count < DataBytes * 8) {
        if (!bit(data, count, (Flag >> padBit) & 1u)) return false;
        padBit = (padBit + 1) % 8;
    }
    return true;
}

void rsEncode(const uint8_t data[DataBytes], uint8_t codeword[DataBytes + ParityBytes]) {
    uint8_t work[DataBytes + ParityBytes]{};
    std::memcpy(work, data, DataBytes);
    for (size_t i = 0; i < DataBytes; ++i) {
        const uint8_t factor = work[i];
        if (!factor) continue;
        for (size_t j = 0; j <= ParityBytes; ++j)
            work[i + j] ^= gf().mul(gen().c[j], factor);
    }
    std::memcpy(codeword, data, DataBytes);
    std::memcpy(codeword + DataBytes, work + DataBytes, ParityBytes);
}

uint8_t eval(const uint8_t* c, size_t degree, uint8_t x) {
    uint8_t value = c[degree];
    while (degree) value = uint8_t(gf().mul(value, x) ^ c[--degree]);
    return value;
}

bool rsDecode(uint8_t codeword[DataBytes + ParityBytes]) {
    uint8_t s[ParityBytes]{};
    bool clean = true;
    for (size_t i = 0; i < ParityBytes; ++i) {
        const uint8_t root = gf().alpha(int(i + 1));
        uint8_t v = 0;
        for (size_t j = 0; j < DataBytes + ParityBytes; ++j)
            v = uint8_t(gf().mul(v, root) ^ codeword[j]);
        s[i] = v; clean &= v == 0;
    }
    if (clean) return true;

    uint8_t c[ParityBytes + 1]{}, b[ParityBytes + 1]{};
    c[0] = b[0] = 1;
    size_t degree = 0, shift = 1;
    uint8_t last = 1;
    for (size_t n = 0; n < ParityBytes; ++n) {
        uint8_t d = s[n];
        for (size_t i = 1; i <= degree; ++i) d ^= gf().mul(c[i], s[n - i]);
        if (!d) { ++shift; continue; }
        uint8_t saved[ParityBytes + 1]; std::memcpy(saved, c, sizeof(c));
        const uint8_t scale = gf().div(d, last);
        for (size_t i = 0; i + shift <= ParityBytes; ++i)
            c[i + shift] ^= gf().mul(scale, b[i]);
        if (2 * degree <= n) {
            degree = n + 1 - degree;
            std::memcpy(b, saved, sizeof(b)); last = d; shift = 1;
        } else ++shift;
    }
    if (!degree || degree > ParityBytes / 2) return false;

    size_t positions[ParityBytes / 2]{};
    size_t found = 0;
    for (size_t p = 0; p < DataBytes + ParityBytes; ++p) {
        const int power = int(DataBytes + ParityBytes - 1 - p);
        if (eval(c, degree, gf().alpha(-power)) == 0) {
            if (found == degree) return false;
            positions[found++] = p;
        }
    }
    if (found != degree) return false;

    uint8_t omega[ParityBytes]{};
    for (size_t i = 0; i < ParityBytes; ++i)
        for (size_t j = 0; j <= degree && j <= i; ++j)
            omega[i] ^= gf().mul(c[j], s[i - j]);
    for (size_t e = 0; e < found; ++e) {
        const int power = int(DataBytes + ParityBytes - 1 - positions[e]);
        const uint8_t z = gf().alpha(-power);
        uint8_t derivative = 0;
        for (size_t j = 1; j <= degree; j += 2)
            derivative ^= gf().mul(c[j], gf().power(z, unsigned(j - 1)));
        if (!derivative) return false;
        const uint8_t magnitude = gf().div(eval(omega, ParityBytes - 1, z), derivative);
        codeword[positions[e]] ^= magnitude; // fcr=1, so Forney scale factor is 1.
    }
    for (size_t i = 0; i < ParityBytes; ++i) {
        const uint8_t root = gf().alpha(int(i + 1));
        uint8_t v = 0;
        for (size_t j = 0; j < DataBytes + ParityBytes; ++j)
            v = uint8_t(gf().mul(v, root) ^ codeword[j]);
        if (v) return false;
    }
    return true;
}

bool isFlag(const uint8_t* bits, size_t start) {
    for (unsigned i = 0; i < 8; ++i)
        if (((bits[(start + i) / 8] >> ((start + i) % 8)) & 1u) != ((Flag >> i) & 1u))
            return false;
    return true;
}

bool recoverAx25(const uint8_t data[DataBytes], uint8_t* out,
                 size_t capacity, size_t& length) {
    const size_t bitLimit = DataBytes * 8;
    if (!isFlag(data, 0)) return false;
    size_t end = 0;
    for (size_t p = 8; p + 8 <= bitLimit; ++p)
        if (isFlag(data, p)) { end = p; break; }
    if (!end) return false;

    uint8_t body[DataBytes]{};
    size_t nbits = 0;
    unsigned ones = 0;
    for (size_t p = 8; p < end; ++p) {
        const bool v = (data[p / 8] >> (p % 8)) & 1u;
        if (ones == 5) {
            if (v) return false;
            ones = 0; continue;
        }
        if (nbits >= sizeof(body) * 8) return false;
        if (v) body[nbits / 8] |= uint8_t(1u << (nbits % 8));
        ++nbits;
        if (v) ++ones; else ones = 0;
    }
    if (!nbits || nbits % 8) return false;
    length = nbits / 8;
    if (length < 18 || length > capacity) return false;
    for (size_t i = 0; i + 2 < length; ++i) out[i] = body[i];
    // Undo the FCS bit reorientation performed when it was inserted in FX.25.
    for (size_t i = length - 2; i < length; ++i) {
        uint8_t value = 0;
        for (unsigned bit = 0; bit < 8; ++bit)
            value = uint8_t((value << 1) | ((body[(i * 8 + bit) / 8] >> ((i * 8 + bit) % 8)) & 1u));
        out[i] = value;
    }
    return true;
}
} // namespace

bool encode(const uint8_t* ax25, size_t ax25Size,
            uint8_t* output, size_t outputCapacity, size_t& outputSize) {
    outputSize = 0;
    if (!ax25 || !output || outputCapacity < EncodedBytes) return false;
    uint8_t data[DataBytes]{};
    uint8_t codeword[DataBytes + ParityBytes]{};
    if (!makeData(ax25, ax25Size, data)) return false;
    rsEncode(data, codeword);
    // FX.25 over-air order: four flag octets, 64-bit tag, RS codeword,
    // then two flag octets. The radio serial port sends each octet LSB-first.
    size_t at = 0;
    for (size_t i = 0; i < PreambleFlags; ++i) output[at++] = Flag;
    putTag(output + at); at += TagBytes;
    std::memcpy(output + at, codeword, sizeof(codeword)); at += sizeof(codeword);
    for (size_t i = 0; i < PostambleFlags; ++i) output[at++] = Flag;
    outputSize = EncodedBytes;
    return true;
}

bool decode(const uint8_t* input, size_t inputSize,
            uint8_t* ax25, size_t ax25Capacity, size_t& ax25Size) {
    ax25Size = 0;
    if (!input || !ax25 || inputSize != BlockBytes) return false;
    uint8_t expected[TagBytes]{}; putTag(expected);
    unsigned tagErrors = 0;
    for (size_t i = 0; i < TagBytes; ++i) {
        uint8_t diff = uint8_t(input[i] ^ expected[i]);
        while (diff) { tagErrors += diff & 1u; diff >>= 1; }
    }
    // FX.25 correlation tags are 32 bits apart; accept up to 15 tag bit errors.
    if (tagErrors > 15) return false;

    uint8_t codeword[DataBytes + ParityBytes]{};
    std::memcpy(codeword, input + TagBytes, sizeof(codeword));
    if (!rsDecode(codeword)) return false;
    return recoverAx25(codeword, ax25, ax25Capacity, ax25Size);
}

void StreamDecoder::reset() {
    window_ = 0; seen_ = 0; codeBits_ = 0; collecting_ = false;
    std::memset(block_, 0, sizeof(block_));
}

bool StreamDecoder::pushBit(bool value, uint8_t block[BlockBytes]) {
    if (!block) return false;
    if (collecting_) {
        const size_t byte = TagBytes + codeBits_ / 8;
        if (value) block_[byte] |= uint8_t(1u << (codeBits_ % 8));
        if (++codeBits_ == (DataBytes + ParityBytes) * 8) {
            std::memcpy(block, block_, BlockBytes);
            reset();
            return true;
        }
        return false;
    }

    window_ = (window_ << 1) | (value ? 1u : 0u);
    if (seen_ < 64) ++seen_;
    if (seen_ != 64) return false;

    uint8_t tag[TagBytes]{}; putTag(tag);
    uint64_t expected = 0;
    for (size_t i = 0; i < TagBytes; ++i)
        for (unsigned b = 0; b < 8; ++b)
            expected = (expected << 1) | ((tag[i] >> b) & 1u);
    uint64_t difference = window_ ^ expected;
    unsigned errors = 0;
    while (difference) { errors += unsigned(difference & 1u); difference >>= 1; }
    // Standard FX.25 tag correlation accepts up to 15 bit errors.
    if (errors > 15) return false;

    ++tagMatches_;
    std::memset(block_, 0, sizeof(block_));
    std::memcpy(block_, tag, TagBytes);
    collecting_ = true;
    codeBits_ = 0;
    return false;
}

} // namespace frame::fx25
