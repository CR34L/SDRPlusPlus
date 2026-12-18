#pragma once

// Module-com interface of the frequency manager (this fork), so other modules
// (e.g. the scanner) can store bookmarks.
enum {
    FREQMAN_IFACE_CMD_ADD_BOOKMARK
};

// in: FreqManBookmark*. The list is created (shown on the waterfall) if it doesn't
// exist; a bookmark already in the list at the same frequency is left as it is.
// An empty/NULL list means the list currently selected in the frequency manager.
struct FreqManBookmark {
    const char* list;
    const char* name;
    double frequency;
    double bandwidth;
    int mode;   // radio demodulator ID: NFM, WFM, AM, DSB, USB, CW, LSB, RAW
};
