#pragma once
// SDR++ DSP block wrapping dv::Receiver: FM discriminator samples (48 kHz) in, clear voice
// (8 kHz mono) out.
//
// The decoder thread never blocks on the audio output: PCM goes into a ring buffer that a
// separate feeder thread drains into `out` (same approach as the TETRA module). If the
// audio side stalls, audio is dropped instead of back-pressuring the demod chain, the VFO
// and with it every other VFO on the shared IQ splitter.

#include <dsp/processor.h>
#include <dsp/buffer/ring_buffer.h>
#include <atomic>
#include <chrono>
#include <thread>
#include <vector>
#include "dv/receiver.h"

namespace dsp {

    class DVDecoderBlock : public Processor<float, float> {
        using base_type = Processor<float, float>;
    public:
        DVDecoderBlock() {}

        ~DVDecoderBlock() {
            // stop worker + feeder threads (~block() would only call block::doStop)
            if (base_type::_block_init) { base_type::stop(); }
        }

        void init(stream<float>* in) override {
            pcm.reserve(8192);
            feedBuf.resize(AUDIO_FEED_CHUNK);
            audioRing.init(AUDIO_RING_SIZE);
            rx.setAudioCallback([this](const float* d, int n) { pcm.insert(pcm.end(), d, d + n); });
            base_type::init(in);
        }

        int run() override {
            int count = base_type::_in->read();
            if (count < 0) { return -1; }
            pcm.clear();
            rx.process(base_type::_in->readBuf, count);
            base_type::_in->flush();
            if (!pcm.empty()) {
                if (audioRing.getWritable() >= (int)pcm.size()) { audioRing.write(pcm.data(), (int)pcm.size()); }
                else { dropped += pcm.size(); }
            }
            return count;
        }

        dv::Receiver rx;

    protected:
        void doStart() override {
            base_type::doStart();
            feederThread = std::thread(&DVDecoderBlock::feederLoop, this);
        }

        void doStop() override {
            audioRing.stopReader();
            base_type::out.stopWriter();
            if (feederThread.joinable()) { feederThread.join(); }
            base_type::doStop();  // stops the decoder thread, clears out write-stop
            audioRing.clearReadStop();
        }

    private:
        // Jitter buffer: voice arrives in bursts (DMR: 60 ms per slot every 60 ms, P25: 180 ms
        // per LDU). After running dry, resume only once AUDIO_PREBUFFER is queued; silence is
        // fed meanwhile so that the downstream buffers stay filled.
        void feederLoop() {
            bool playing = false;
            while (true) {
                if (audioRing.getReadStop()) { break; }
                if (!playing && audioRing.getReadable() >= AUDIO_PREBUFFER) { playing = true; }
                if (playing && audioRing.getReadable() < AUDIO_FEED_CHUNK) { playing = false; }
                if (playing) {
                    if (audioRing.read(feedBuf.data(), AUDIO_FEED_CHUNK) < 0) { break; }
                    memcpy(base_type::out.writeBuf, feedBuf.data(), AUDIO_FEED_CHUNK * sizeof(float));
                }
                else {
                    memset(base_type::out.writeBuf, 0, AUDIO_FEED_CHUNK * sizeof(float));
                }
                if (!base_type::out.swap(AUDIO_FEED_CHUNK)) { break; }
                if (!playing) { std::this_thread::sleep_for(std::chrono::milliseconds(10)); }
            }
        }

        static constexpr int AUDIO_FEED_CHUNK = 160;   // 20 ms @ 8 kHz
        static constexpr int AUDIO_PREBUFFER = 2400;   // 300 ms @ 8 kHz
        static constexpr int AUDIO_RING_SIZE = 8000;   // max 1 s buffered audio

        std::vector<float> pcm, feedBuf;
        buffer::RingBuffer<float> audioRing;
        std::thread feederThread;
        std::atomic<uint64_t> dropped{ 0 };
    };

}
