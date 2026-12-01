#pragma once

// Boot evidence for resets that leave no core dump: the last panic (kept in RTC memory across resets, written
// before ESP-IDF's panic handler runs) and the duration of each setup() phase.

// Counts this boot (boots that reach setup()); call once, first thing in setup().
void bootDiagBegin();

// Ends the setup() phase that started at the previous mark. `label` must be a string literal.
void bootMark(const char *label);

// "setup ms ..." and "prev fault ..." lines.
void bootDiagPrint();
