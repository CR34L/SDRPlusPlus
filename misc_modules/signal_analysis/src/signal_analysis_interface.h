#pragma once

// Module-com interface of the Signal Analysis module (this fork).
enum {
    // in: double* frequency in Hz, out: int* remembered demodulator (radio ID) or -1
    SIGANA_IFACE_CMD_GET_SAVED_MODE
};
