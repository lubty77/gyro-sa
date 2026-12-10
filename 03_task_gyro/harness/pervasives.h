/* Pervasives header for classical Heptagon generated C code */
#ifndef DECADES_PERVASIVES_H
#define DECADES_PERVASIVES_H

#include <stdint.h>
#include <stdbool.h>

typedef float real;
typedef char* string;

static inline int between(int idx, int n) {
    return (idx >= n) ? n - 1 : (idx < 0 ? 0 : idx);
}
static inline int int_of_bool(bool b) { return b; }
static inline bool bool_of_int(int i) { return i; }
static inline float float_of_int(int i) { return (float)i; }
static inline int int_of_float(float f) { return (int)f; }

#endif /* DECADES_PERVASIVES_H */
