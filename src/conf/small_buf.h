#pragma once

#include <cstdio>

// Gives a freshly opened FILE a 128 B stdio buffer (freed by fclose). Without it stdio allocates
// st_blksize, which littlefs reports as its 4 KB block, per open file; littlefs caches on its own.
inline FILE *smallBuf(FILE *f) {
    if (f) setvbuf(f, nullptr, _IOFBF, 128);
    return f;
}
