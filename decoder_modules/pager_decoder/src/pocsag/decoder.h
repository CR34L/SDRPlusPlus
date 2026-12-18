#pragma once
#include "../decoder.h"
#include <signal_path/vfo_manager.h>
#include <utils/optionlist.h>
#include <gui/widgets/symbol_diagram.h>
#include <gui/style.h>
#include <dsp/sink/handler_sink.h>
#include <config.h>
#include "dsp.h"
#include "pocsag.h"
#include <atomic>
#include <mutex>

#define BAUDRATE    2400
#define SAMPLERATE  (BAUDRATE*10)

extern ConfigManager config;

class POCSAGDecoder : public Decoder {
public:
    POCSAGDecoder(const std::string& name, VFOManager::VFO* vfo) : diag(0.6, BAUDRATE) {
        this->name = name;
        this->vfo = vfo;

        // Define baudrate options
        baudrates.define(512, "512 Baud", 512);
        baudrates.define(1200, "1200 Baud", 1200);
        baudrates.define(2400, "2400 Baud", 2400);

        // Load baudrate (per instance)
        int baud = BAUDRATE;
        config.acquire();
        if (config.conf.contains(name) && config.conf[name].contains("pocsagBaudrate")) {
            baud = config.conf[name]["pocsagBaudrate"];
        }
        config.release();
        if (!baudrates.keyExists(baud)) { baud = BAUDRATE; }
        brId = baudrates.keyId(baud);
        currBaud = baud;

        // Init DSP
        vfo->setBandwidthLimits(12500, 12500, true);
        vfo->setSampleRate(SAMPLERATE, 12500);
        dsp.init(vfo->output, SAMPLERATE, baud);
        reshape.init(&dsp.soft, BAUDRATE, (baud / 30) - BAUDRATE);
        dataHandler.init(&dsp.out, _dataHandler, this);
        diagHandler.init(&reshape.out, _diagHandler, this);

        // Init decoder
        decoder.onMessage.bind(&POCSAGDecoder::messageHandler, this);
    }

    ~POCSAGDecoder() {
        stop();
    }

    void showMenu() {
        ImGui::LeftLabel("Baudrate");
        ImGui::FillWidth();
        int id = brId;
        if (ImGui::Combo(("##pager_decoder_pocsag_br_" + name).c_str(), &id, baudrates.txt)) {
            setBaudrate(baudrates.value(id));
        }

        ImGui::FillWidth();
        diag.draw();
    }

    // Switch the baudrate and save it (menu and decoder probe SET_MODE)
    void setBaudrate(int baud) override {
        std::lock_guard<std::mutex> lck(baudMtx);
        if (!baudrates.keyExists(baud) || baud == currBaud) { return; }
        brId = baudrates.keyId(baud);
        currBaud = baud;
        dsp.setBaudrate(baud);
        reshape.setSkip((baud / 30) - BAUDRATE);
        config.acquire();
        config.conf[name]["pocsagBaudrate"] = baud;
        config.release(true);
    }

    int getBaudrate() override { return currBaud; }

    ProbeCounters probeCounters() override {
        ProbeCounters c;
        c.ok = decoder.goodCodewords;
        c.bad = decoder.badCodewords;
        c.lastSyncTime = decoder.lastBatchTime;
        return c;
    }

    void setVFO(VFOManager::VFO* vfo) {
        this->vfo = vfo;
        vfo->setBandwidthLimits(12500, 12500, true);
        vfo->setSampleRate(SAMPLERATE, 12500);
        dsp.setInput(vfo->output);
    }

    void start() {
        dsp.start();
        reshape.start();
        dataHandler.start();
        diagHandler.start();
    }

    void stop() {
        dsp.stop();
        reshape.stop();
        dataHandler.stop();
        diagHandler.stop();
    }

private:
    static void _dataHandler(uint8_t* data, int count, void* ctx) {
        POCSAGDecoder* _this = (POCSAGDecoder*)ctx;
        _this->decoder.process(data, count);
    }

    static void _diagHandler(float* data, int count, void* ctx) {
        POCSAGDecoder* _this = (POCSAGDecoder*)ctx;
        float* buf = _this->diag.acquireBuffer();
        memcpy(buf, data, count * sizeof(float));
        _this->diag.releaseBuffer();
    }

    void messageHandler(pocsag::Address addr, int function, pocsag::MessageType type, const std::string& msg) {
        PagerMessage m;
        m.address = addr;
        m.function = function;
        m.type = (type == pocsag::MESSAGE_TYPE_ALPHANUMERIC) ? "Alpha" : (type == pocsag::MESSAGE_TYPE_NUMERIC) ? "Numeric" : "Tone";
        m.text = msg;
        flog::debug("POCSAG [{}] func {} {}: '{}'", (uint32_t)addr, function, m.type, msg);
        if (onMessage) { onMessage(m); }
    }

    std::string name;
    VFOManager::VFO* vfo;

    POCSAGDSP dsp;
    dsp::buffer::Reshaper<float> reshape;
    dsp::sink::Handler<uint8_t> dataHandler;
    dsp::sink::Handler<float> diagHandler;

    pocsag::Decoder decoder;

    ImGui::SymbolDiagram diag;

    std::mutex baudMtx; // serialises baudrate changes (GUI and probe thread)
    std::atomic<int> brId{2};
    std::atomic<int> currBaud{BAUDRATE};

    OptionList<int, int> baudrates;
};