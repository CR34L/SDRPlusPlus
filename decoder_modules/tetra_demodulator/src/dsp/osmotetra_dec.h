#pragma once

#include <dsp/processor.h>
#include <utils/flog.h>
#include "tetradec_lib.h"
#include <dsp/buffer/ring_buffer.h>
#include <atomic>
#include <cassert>
#include <chrono>
#include <thread>

// #include <osmocom/core/utils.h>
// #include <osmocom/core/talloc.h>

extern "C" {
    #include "tetra_common.h"
    #include "crypto/tetra_crypto.h"
    #include <phy/tetra_burst.h>
    #include <phy/tetra_burst_sync.h>
    #include "c-code/channel.h"
    #include "c-code/source.h"
}

#ifndef OSMOTETRA_SYNC_CHUNK
#define OSMOTETRA_SYNC_CHUNK 64 // bits per tetra_burst_sync_in() call, must be < TETRA_BITS_PER_TS
#endif

namespace dsp {

    class osmotetradec : public Processor<uint8_t, float> {
        using base_type = Processor<uint8_t, float>;
    public:
        osmotetradec() {}
        
        ~osmotetradec() {
            // Stop worker + feeder threads before freeing decoder state.
            // (~block() would only call block::doStop, not our override.)
            if (base_type::_block_init) { base_type::stop(); }
            free(tms->fragslots);
            free(trs);
            free(tms->t_display_st);
            free(tms->tcs);
            free(tms);
            
            free(conv_data);
            free(pcm_buf);
            free(feed_buf);
            // talloc_free(trs);
            // talloc_free(tms->t_display_st);
            // talloc_free(tms->tcs);
            // talloc_free(tms);
        }

        osmotetradec(stream<uint8_t>* in) { init(in); }
        
        void init(stream<uint8_t>* in) override {
            /* Initialize tetra mac state and crypto state */
// #ifdef OTC_GLOBAL
//             tms = talloc_zero(OTC_GLOBAL, struct tetra_mac_state);
// #else
//             tms = talloc_zero(tetra_tall_ctx, struct tetra_mac_state);
// #endif
//             tetra_mac_state_init(tms);
//             tms->tcs = talloc_zero(NULL, struct tetra_crypto_state);
//             tms->t_display_st = talloc_zero(NULL, struct tetra_display_state);
//             tetra_crypto_state_init(tms->tcs);
// 
// #ifdef OTC_GLOBAL
//             trs = talloc_zero(OTC_GLOBAL, struct tetra_rx_state);
// #else
//             trs = talloc_zero(tetra_tall_ctx, struct tetra_rx_state);
// #endif
            // private copy of the C decoder for this instance (see tetradec_lib.h)
            decLib.load();
            // this instance's TDMA time (read after each burst to find its timeslot)
            phyState = (struct tetra_phy_state*)decLib.symbol("t_phy_state");

            tms = (struct tetra_mac_state*)malloc(sizeof(struct tetra_mac_state));
            memset(tms, 0, sizeof(struct tetra_mac_state));
            if (decLib.loaded()) { decLib.mac_state_init(tms); }
            tms->tcs = (struct tetra_crypto_state*)malloc(sizeof(struct tetra_crypto_state));
            memset(tms->tcs, 0, sizeof(struct tetra_crypto_state));
            tms->t_display_st = (struct tetra_display_state*)malloc(sizeof(struct tetra_display_state));
            memset(tms->t_display_st, 0, sizeof(struct tetra_display_state));
            if (decLib.loaded()) { decLib.crypto_state_init(tms->tcs); }
            trs = (struct tetra_rx_state*)malloc(sizeof(struct tetra_rx_state));
            memset(trs, 0, sizeof(struct tetra_rx_state));
            tms->fragslots = (struct fragslot*)malloc(sizeof(struct fragslot)*FRAGSLOT_NR_SLOTS);
            memset(tms->fragslots, 0, sizeof(struct fragslot)*FRAGSLOT_NR_SLOTS);

            conv_data = (float*)malloc(sizeof(float)*STREAM_BUFFER_SIZE);
            memset(conv_data, 0, sizeof(float)*STREAM_BUFFER_SIZE);


            trs->burst_cb_priv = tms;

            tms->put_voice_data = put_voice_data;
            tms->put_voice_data_ctx = this;
            tms->last_frame = 0;
            tms->curr_active_timeslot = 0;

            if (decLib.loaded()) { decLib.init_decod_tetra(); }

            out_tmp_buff.init(32768);

            pcm_buf = (float*)malloc(sizeof(float)*STREAM_BUFFER_SIZE);
            feed_buf = (float*)malloc(sizeof(float)*AUDIO_FEED_CHUNK);
            audio_ring.init(AUDIO_RING_SIZE);

            base_type::init(in);
        }

        //return current RX state. 0=unlocked, 1=know_next_start, 2=locked
        int getRxState() {
            switch(trs->state) {
                case RX_S_LOCKED:
                    return 2;
                case RX_S_KNOW_FSTART:
                    return 1;
                default:
                    return 0;
            }
        }

        int getCurrHyperframe() {
            return tms->t_display_st->curr_hyperframe;
        }
        int getCurrMultiframe() {
            return tms->t_display_st->curr_multiframe;
        }
        int getCurrFrame() {
            return tms->t_display_st->curr_frame;
        }
        int getTimeslotContent(int ts) { //0-other, 1-NORM1, 2-NORM2, 3-SYNC, 4-VOICE
            return tms->t_display_st->timeslot_content[ts];
        }
        int getDlUsage() {
            return tms->t_display_st->dl_usage;
        }
        int getUlUsage() {
            return tms->t_display_st->ul_usage;
        }
        char getAccess1Code() {
            return tms->t_display_st->access1_code;
        }
        char getAccess2Code() {
            return tms->t_display_st->access2_code;
        }
        int getAccess1() {
            return tms->t_display_st->access1;
        }
        int getAccess2() {
            return tms->t_display_st->access2;
        }
        int getDlFreq() {
            return tms->t_display_st->dl_freq;
        }
        int getUlFreq() {
            return tms->t_display_st->ul_freq;
        }
        int getMcc() {
            return tms->t_display_st->mcc;
        }
        int getMnc() {
            return tms->t_display_st->mnc;
        }
        int getCc() {
            return tms->t_display_st->cc;
        }
        bool getLastCrcFail() {
            return tms->t_display_st->last_crc_fail;
        }
        bool getAdvancedLink() {
            return tms->t_display_st->advanced_link;
        }
        bool getAirEncryption() {
            return tms->t_display_st->air_encryption;
        }
        bool getSndcpData() {
            return tms->t_display_st->sndcp_data;
        }
        bool getCircuitData() {
            return tms->t_display_st->circuit_data;
        }
        bool getVoiceService() {
            return tms->t_display_st->voice_service;
        }
        bool getNormalMode() {
            return tms->t_display_st->normal_mode;
        }
        bool getMigrationSupported() {
            return tms->t_display_st->migration_supported;
        }
        bool getNeverMinimumMode() {
            return tms->t_display_st->never_minimum_mode;
        }
        bool getPriorityCell() {
            return tms->t_display_st->priority_cell;
        }
        bool getDeregMandatory() {
            return tms->t_display_st->dereg_mandatory;
        }
        bool getRegMandatory() {
            return tms->t_display_st->reg_mandatory;
        }

        inline int process(int count, const uint8_t* in, float* out)  {
            int outcnt = 0;
            /* tetra_burst_sync_in() handles at most ONE timeslot (510 bits) per
             * call once locked; whatever is left stays in bitbuf[4096], and
             * make_bitbuf_space() throws the oldest bits away when it overflows.
             * Feeding big chunks therefore drops bits -> bit slips, lost lock,
             * CRC failures and choppy voice. Feed small chunks like osmo-tetra
             * does, so every burst gets processed. */
            const int CHUNK = OSMOTETRA_SYNC_CHUNK;
            if (probeResetReq.load()) {
                // forget the network ids so the probe only reports ones decoded after the reset
                // (the decoder sets them again from the next SYNC burst)
                tms->t_display_st->mcc = -1;
                tms->t_display_st->mnc = -1;
                tms->t_display_st->cc = -1;
                probeResetReq = false;
            }
            for (int off = 0; off < count; off += CHUNK) {
                int stBefore = trs->state;
                unsigned int startBefore = trs->bitbuf_start_bitnum;
                if (decLib.loaded()) { decLib.burst_sync_in(trs, (uint8_t*)in + off, std::min(CHUNK, count - off)); }
                probeCountBurst(stBefore, startBefore);
                // stats
                bool lockedNow = (trs->state == RX_S_LOCKED);
                if (statWasLocked && !lockedNow) { statLockLost++; }
                statWasLocked = lockedNow;
                bool crcNow = tms->t_display_st->last_crc_fail;
                if (crcNow && !statLastCrc) { statCrcFail++; }
                statLastCrc = crcNow;
            }
            if(out_tmp_buff.getReadable(false) > 0) {
                outcnt += out_tmp_buff.read(out, out_tmp_buff.getReadable(false));
            }
            outSymsCtr += outcnt;
            inSymsCtr += count;
            int requiredOut = inSymsCtr * 8 / 36;
            int remainingOut = requiredOut - outSymsCtr;
            bool decoding = (tms->t_display_st->timeslot_content[0] == 4) | (tms->t_display_st->timeslot_content[1] == 4) | (tms->t_display_st->timeslot_content[2] == 4) | (tms->t_display_st->timeslot_content[3] == 4);
            if(remainingOut > 0 && !decoding) {
                memset(&(out[outcnt]), 0, remainingOut*sizeof(float));
                outcnt += remainingOut;
                statSilence += remainingOut;
            }
            if (decoding != statWasDecoding) { statDecodingToggles++; statWasDecoding = decoding; }
            outSymsCtr -= (std::min(outSymsCtr, requiredOut));
            inSymsCtr -= requiredOut * 36 / 8;
            return outcnt;
        }

        // The decoder thread never blocks on the audio output: PCM goes into a
        // ring buffer that a separate feeder thread drains into `out`. If the
        // audio side stalls (e.g. while SDR++ swaps the stream's sink), audio is
        // dropped instead of back-pressuring the demod chain, the VFO and with it
        // the shared IQ splitter (which would starve every other VFO/sink and can
        // deadlock CoreAudio on macOS).
        int run() override {
            int count = base_type::_in->read();
            if (count < 0) { return -1; }

            int outCount = process(count, base_type::_in->readBuf, pcm_buf);
            base_type::_in->flush();
            statBits += count;
            logStats();

            if (outCount > 0) {
                if (audio_ring.getWritable() >= outCount) {
                    audio_ring.write(pcm_buf, outCount);
                } else {
                    droppedSamples += outCount;
                }
            }
            return count;
        }

        // Decoder probe (decoder_probe.h): counters since resetProbe(), readable from any thread
        struct ProbeStats {
            bool locked;
            uint32_t burstsOk, burstsBad;
            int mcc, mnc, cc; // mcc < 0: no network ids decoded since the reset
            bool encrypted;
        };
        ProbeStats getProbeStats() {
            ProbeStats s;
            s.locked = probeLocked;
            s.burstsOk = probeOk;
            s.burstsBad = probeBad;
            s.mcc = probeMcc;
            s.mnc = probeMnc;
            s.cc = probeCc;
            s.encrypted = probeEnc;
            return s;
        }
        void resetProbe() {
            probeResetReq = true;
            probeOk = 0;
            probeBad = 0;
            probeMcc = -1;
            probeEnc = false;
            probeLocked = false;
        }

        uint64_t getDroppedAudioSamples() { return droppedSamples; }
        bool decoderLoaded() const { return decLib.loaded(); }
        TetraDecLib& decoderLib() { return decLib; }

        static void put_voice_data(void* ctx, int count, int16_t* data) {
            osmotetradec* _this = (osmotetradec*) ctx;

            _this->statVoiceFrames++;
            volk_16i_s32f_convert_32f(_this->conv_data, data, 32768.0f, count);
            if(_this->out_tmp_buff.getWritable(false) >= count) {
                _this->out_tmp_buff.write(_this->conv_data, count);
            }
        }

    protected:
        void doStart() override {
            base_type::doStart();
            feederThread = std::thread(&osmotetradec::feederLoop, this);
        }

        void doStop() override {
            audio_ring.stopReader();
            base_type::out.stopWriter();
            if (feederThread.joinable()) { feederThread.join(); }
            base_type::doStop(); // stops decoder thread, clears out write-stop
            audio_ring.clearReadStop();
        }

    private:
        // Called after every tetra_burst_sync_in() chunk. The synchroniser handles at most
        // one burst per call; a burst was taken out of its buffer when it was not hunting
        // for sync before and its buffer start moved by at least one timeslot.
        // A burst that loses the lock (training sequence not found) counts as bad.
        // Otherwise only bursts whose CRC result is visible in last_crc_fail are counted:
        // SYNC bursts (SB2 decoded last) and half-slot NORM_2 bursts (BLK2 decoded last).
        // Full-slot NORM_1 bursts end with the AACH, which always clears the flag, and the
        // decoder never flags a failed SCH/F, so their CRC result can't be seen here.
        void probeCountBurst(int stBefore, unsigned int startBefore) {
            bool lockedNow = (trs->state == RX_S_LOCKED);
            probeLocked = lockedNow;
            if (stBefore == RX_S_UNLOCKED) { return; }
            if (trs->bitbuf_start_bitnum - startBefore < TETRA_BITS_PER_TS) { return; }
            if (!lockedNow) {
                probeBad++;
                return;
            }
            const tetra_display_state* d = tms->t_display_st;
            const int tn = phyState ? (int)phyState->time.tn : 0;
            if (tn < 1 || tn > 4) { return; }
            const int content = d->timeslot_content[tn - 1];
            if (content != 2 && content != 3) { return; }
            if (d->last_crc_fail) {
                probeBad++;
                return;
            }
            probeOk++;
            // the network ids come from SB1 of a SYNC burst
            if (content == 3 && d->mcc >= 0 && !probeResetReq) {
                probeMcc = d->mcc;
                probeMnc = d->mnc;
                probeCc = d->cc;
                probeEnc = d->air_encryption;
            }
        }
        struct tetra_phy_state* phyState = nullptr;
        std::atomic<bool> probeResetReq{false}, probeLocked{false}, probeEnc{false};
        std::atomic<uint32_t> probeOk{0}, probeBad{0};
        std::atomic<int> probeMcc{-1}, probeMnc{0}, probeCc{0};

        // Debug statistics, logged every 5 s (TETRA_STATS lines in the SDR++ log)
        void logStats() {
            auto now = std::chrono::steady_clock::now();
            if (now - statLast < std::chrono::seconds(5)) { return; }
            double secs = std::chrono::duration<double>(now - statLast).count();
            statLast = now;
            uint64_t dropped = droppedSamples.exchange(0);
            flog::info("TETRA_STATS {0}s bits={1} lockLost={2} crcFail={3} voiceFrames={4} ({5} ms) silenceIns={6} decToggles={7} ring={8} underruns={9} dropped={10} locked={11}",
                       (int)secs, (int)statBits, statLockLost, statCrcFail, statVoiceFrames, statVoiceFrames * 60, (int)statSilence,
                       statDecodingToggles, audio_ring.getReadable(), (int)statUnderruns.exchange(0), (int)dropped, getRxState());
            statBits = 0; statLockLost = 0; statCrcFail = 0; statVoiceFrames = 0; statSilence = 0; statDecodingToggles = 0;
        }
        std::chrono::steady_clock::time_point statLast = std::chrono::steady_clock::now();
        long statBits = 0, statSilence = 0;
        int statLockLost = 0, statCrcFail = 0, statVoiceFrames = 0, statDecodingToggles = 0;
        bool statWasLocked = false, statLastCrc = false, statWasDecoding = false;
        std::atomic<int> statUnderruns{0};

        // Jitter buffer: voice arrives in 60 ms blocks and frame 18 of every
        // multiframe carries none, so there are regular gaps of up to ~110 ms.
        // After running dry, only resume once AUDIO_PREBUFFER is queued. While
        // (re)buffering, silence is fed downstream so the resampler/sink buffers
        // stay full; otherwise they would swallow most of the prebuffer when
        // playback resumes and the next gap would run dry again. The sink's
        // back-pressure paces this; the short sleep only caps the rate if the
        // stream has no real sink.
        void feederLoop() {
            bool playing = false;
            while (true) {
                if (audio_ring.getReadStop()) { break; }
                if (!playing && audio_ring.getReadable() >= AUDIO_PREBUFFER) { playing = true; }
                if (playing && audio_ring.getReadable() < AUDIO_FEED_CHUNK) {
                    playing = false;
                    statUnderruns++;
                }
                if (playing) {
                    if (audio_ring.read(feed_buf, AUDIO_FEED_CHUNK) < 0) { break; }
                    memcpy(base_type::out.writeBuf, feed_buf, AUDIO_FEED_CHUNK * sizeof(float));
                }
                else {
                    memset(base_type::out.writeBuf, 0, AUDIO_FEED_CHUNK * sizeof(float));
                }
                if (!base_type::out.swap(AUDIO_FEED_CHUNK)) { break; }
                if (!playing) { std::this_thread::sleep_for(std::chrono::milliseconds(10)); }
            }
        }

        static constexpr int AUDIO_FEED_CHUNK = 160;  // 20 ms @ 8 kHz
        static constexpr int AUDIO_PREBUFFER = 1600;  // 200 ms @ 8 kHz
        static constexpr int AUDIO_RING_SIZE = 8000;  // max 1 s buffered audio

        TetraDecLib decLib; // declared before use in init()
        float *pcm_buf = NULL;
        float *feed_buf = NULL;
        buffer::RingBuffer<float> audio_ring;
        std::thread feederThread;
        std::atomic<uint64_t> droppedSamples{0};

        int inSymsCtr = 0;
        int outSymsCtr = 0;
        void *tetra_tall_ctx = NULL;
        struct tetra_rx_state *trs = NULL;
        struct tetra_mac_state *tms = NULL;
        float *conv_data = NULL;
        buffer::RingBuffer<float> out_tmp_buff;
    };

}
