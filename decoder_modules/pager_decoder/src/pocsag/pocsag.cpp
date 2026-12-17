#include "pocsag.h"
#include <string.h>
#include <chrono>
#include <utils/flog.h>

#define POCSAG_FRAME_SYNC_CODEWORD  ((uint32_t)(0b01111100110100100001010111011000))
#define POCSAG_IDLE_CODEWORD        ((uint32_t)0x7A89C197)
#define POCSAG_BATCH_BIT_COUNT      (POCSAG_BATCH_CODEWORD_COUNT*32)
#define POCSAG_DATA_BITS_PER_CW     20

// BCH(31,21) generator polynomial x^10+x^9+x^8+x^6+x^5+x^3+1
#define POCSAG_GEN_POLY             ((uint32_t)(0b11101101001))

namespace pocsag {
    const char NUMERIC_CHARSET[] = {
        '0',
        '1',
        '2',
        '3',
        '4',
        '5',
        '6',
        '7',
        '8',
        '9',
        '*',
        'U',
        ' ',
        '-',
        ']',
        '['
    };

    // Remainder of the 31 bit codeword (bits 31..1 of the 32 bit word) divided by the generator
    static uint32_t bchSyndrome(uint32_t cw) {
        uint32_t v = cw >> 1; // 31 bits
        for (int i = 30; i >= 10; i--) {
            if (v & (1u << i)) { v ^= POCSAG_GEN_POLY << (i - 10); }
        }
        return v & 0x3FF;
    }

    static int parity(uint32_t v) {
        v ^= v >> 16;
        v ^= v >> 8;
        v ^= v >> 4;
        v ^= v >> 2;
        v ^= v >> 1;
        return v & 1;
    }

    Decoder::Decoder() {
        // Zero out batch
        memset(batch, 0, sizeof(batch));

        // Build syndrome table for all single and double bit errors in the 31 bit BCH part
        for (int i = 1; i < 32; i++) {
            uint32_t e1 = 1u << i;
            syndromeTable[bchSyndrome(e1)] = e1;
        }
        for (int i = 1; i < 32; i++) {
            for (int j = i + 1; j < 32; j++) {
                uint32_t e2 = (1u << i) | (1u << j);
                uint32_t s = bchSyndrome(e2);
                if (syndromeTable.find(s) == syndromeTable.end()) { syndromeTable[s] = e2; }
            }
        }
    }

    void Decoder::process(uint8_t* symbols, int count) {
        for (int i = 0; i < count; i++) {
            // Get symbol
            uint32_t s = symbols[i] & 1;

            if (!synced) {
                // Append new symbol to sync shift register
                syncSR = (syncSR << 1) | s;

                // Test for sync, in both polarities
                if (distance(syncSR, POCSAG_FRAME_SYNC_CODEWORD) <= POCSAG_SYNC_DIST) {
                    synced = true;
                    inverted = false;
                }
                else if (distance(~syncSR, POCSAG_FRAME_SYNC_CODEWORD) <= POCSAG_SYNC_DIST) {
                    synced = true;
                    inverted = true;
                }

                if (synced) {
                    batchOffset = 0;
                    memset(batch, 0, sizeof(batch));
                }
                else if (msgActive && ++bitsSinceBatch > 32) {
                    // No sync codeword right after the previous batch: transmission ended
                    flushMessage();
                }

                // Go to next symbol
                continue;
            }

            if (inverted) { s ^= 1; }

            // Append bit to batch
            batch[batchOffset >> 5] |= (s << (31 - (batchOffset & 0b11111)));
            batchOffset++;

            // On end of batch, decode and reset
            if (batchOffset >= POCSAG_BATCH_BIT_COUNT) {
                decodeBatch();
                batchOffset = 0;
                synced = false;
                syncSR = 0;
                bitsSinceBatch = 0;
                memset(batch, 0, sizeof(batch));
            }
        }
    }

    int Decoder::distance(uint32_t a, uint32_t b) {
        return __builtin_popcount(a ^ b);
    }

    bool Decoder::correctCodeword(Codeword in, Codeword& out) {
        uint32_t syn = bchSyndrome(in);
        if (syn == 0) {
            // BCH part ok, a parity error alone is a single bit error in bit 0
            out = parity(in) ? (in ^ 1) : in;
            if (out != in) { correctedCodewords++; }
            return true;
        }
        auto it = syndromeTable.find(syn);
        if (it == syndromeTable.end()) { return false; }
        uint32_t fixed = in ^ it->second;
        int nerr = __builtin_popcount(it->second);
        // With two corrected bits the parity must already be right (max 2 errors)
        if (parity(fixed)) {
            if (nerr >= 2) { return false; }
            fixed ^= 1;
        }
        out = fixed;
        correctedCodewords++;
        return true;
    }

    void Decoder::flushMessage() {
        if (!msgActive) { return; }
        msgActive = false;

        // Numeric decoding (4 bit BCD, each digit transmitted LSB first)
        std::string num;
        for (uint32_t data : dataWords) {
            for (int d = 4; d >= 0; d--) {
                int nib = (data >> (d * 4)) & 0xF;
                int rev = ((nib & 1) << 3) | ((nib & 2) << 1) | ((nib & 4) >> 1) | ((nib & 8) >> 3);
                num += NUMERIC_CHARSET[rev];
            }
        }
        while (!num.empty() && num.back() == ' ') { num.pop_back(); }

        // Alphanumeric decoding (7 bit ASCII, LSB first, packed across codewords)
        std::string alpha;
        int printable = 0, total = 0;
        char currChar = 0;
        int currOffset = 0;
        for (uint32_t data : dataWords) {
            for (int i = 19; i >= 0; i--) {
                currChar |= ((data >> i) & 1) << (currOffset++);
                if (currOffset >= 7) {
                    unsigned char c = (unsigned char)currChar;
                    if (c >= 0x20 && c < 0x7F) {
                        alpha += (char)c;
                        printable++;
                    }
                    else if (c == '\n' || c == '\r') {
                        alpha += ' ';
                        printable++;
                    }
                    else if (c != 0 && c != 0x03 && c != 0x04 && c != 0x17) {
                        // Other control characters (NUL/ETX/EOT/ETB are padding/terminators)
                        char buf[8];
                        snprintf(buf, sizeof(buf), "<%02X>", c);
                        alpha += buf;
                    }
                    total++;
                    currChar = 0;
                    currOffset = 0;
                }
            }
        }
        while (!alpha.empty() && alpha.back() == ' ') { alpha.pop_back(); }

        if (dataWords.empty()) {
            onMessage(addr, function, MESSAGE_TYPE_TONE, "");
        }
        else {
            // Function 3 is conventionally alphanumeric, 0 numeric. Some networks use other
            // functions for either format, so fall back to a printability heuristic.
            bool numLooksValid = (num.find_first_of("U[]") == std::string::npos);
            bool alphaLooksValid = (total > 0) && (printable * 10 >= total * 9);
            bool useAlpha;
            if (function == 3) { useAlpha = true; }
            else if (function == 0) { useAlpha = !numLooksValid && alphaLooksValid; }
            else { useAlpha = alphaLooksValid && !(numLooksValid && dataWords.size() <= 2); }
            if (useAlpha) { onMessage(addr, function, MESSAGE_TYPE_ALPHANUMERIC, alpha); }
            else { onMessage(addr, function, MESSAGE_TYPE_NUMERIC, num); }
        }

        dataWords.clear();
    }

    void Decoder::decodeBatch() {
        batches++;
        lastBatchTime = std::chrono::steady_clock::now().time_since_epoch().count();
        for (int i = 0; i < POCSAG_BATCH_CODEWORD_COUNT; i++) {
            // Get codeword
            Codeword cw = batch[i];

            // Correct errors. If corrupted, skip; end the message after two corrupted in a row
            if (!correctCodeword(cw, cw)) {
                badCodewords++;
                if (++badInARow >= 2) { flushMessage(); }
                continue;
            }
            badInARow = 0;
            goodCodewords++;

            // Get codeword type
            CodewordType type = (CodewordType)((cw >> 31) & 1);
            if (cw == POCSAG_IDLE_CODEWORD) {
                type = CODEWORD_TYPE_IDLE;
            }

            // Decode codeword
            if (type == CODEWORD_TYPE_IDLE) {
                // If a message is in progress, send it out
                flushMessage();
            }
            else if (type == CODEWORD_TYPE_ADDRESS) {
                // If a message is in progress, send it out
                flushMessage();

                // Function bits
                function = (cw >> 11) & 0b11;

                // Decode address (18 MSBs) and append lower 3 bits from frame position
                addr = ((cw >> 13) & 0b111111111111111111) << 3;
                addr |= (i >> 1);

                msgActive = true;
                dataWords.clear();
            }
            else if (type == CODEWORD_TYPE_MESSAGE && msgActive) {
                // Extract the 20 data bits
                dataWords.push_back((cw >> 11) & 0xFFFFF);
            }
        }
    }
}
