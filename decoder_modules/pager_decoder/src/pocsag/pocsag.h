#pragma once
#include <atomic>
#include <string>
#include <stdint.h>
#include <unordered_map>
#include <vector>
#include <utils/new_event.h>

#define POCSAG_SYNC_DIST            4
#define POCSAG_BATCH_CODEWORD_COUNT 16

namespace pocsag {
    enum CodewordType {
        CODEWORD_TYPE_IDLE      = -1,
        CODEWORD_TYPE_ADDRESS   = 0,
        CODEWORD_TYPE_MESSAGE   = 1
    };

    enum MessageType {
        MESSAGE_TYPE_NUMERIC        = 0b00,
        MESSAGE_TYPE_ALPHANUMERIC   = 0b11,
        MESSAGE_TYPE_TONE           = 0b100
    };

    using Codeword = uint32_t;
    using Address = uint32_t;

    class Decoder {
    public:
        Decoder();

        void process(uint8_t* symbols, int count);

        // Address, function (0..3), message type, text
        NewEvent<Address, int, MessageType, const std::string&> onMessage;

        // Statistics, written by the DSP thread, readable from any thread
        std::atomic<uint64_t> batches{0};
        std::atomic<uint64_t> correctedCodewords{0};
        std::atomic<uint64_t> badCodewords{0};
        std::atomic<uint64_t> goodCodewords{0};  // valid after (or without) correction
        std::atomic<int64_t> lastBatchTime{0};   // steady_clock ns of the last batch after a sync word

    private:
        static int distance(uint32_t a, uint32_t b);
        bool correctCodeword(Codeword in, Codeword& out);
        void flushMessage();
        void decodeBatch();

        uint32_t syncSR = 0;
        bool synced = false;
        bool inverted = false;
        int batchOffset = 0;
        int bitsSinceBatch = 0;

        Codeword batch[POCSAG_BATCH_CODEWORD_COUNT];

        // BCH(31,21) syndrome -> error pattern (1 and 2 bit errors), built per instance
        std::unordered_map<uint32_t, uint32_t> syndromeTable;

        // Current message
        bool msgActive = false;
        Address addr = 0;
        int function = 0;
        std::vector<uint32_t> dataWords;
        int badInARow = 0;
    };
}
