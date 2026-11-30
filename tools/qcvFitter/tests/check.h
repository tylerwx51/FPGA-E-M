// Minimal test helpers: CHECK(cond) records a failure and continues;
// main() returns check_result().
#pragma once
#include <cstdio>
#include <string>

static int check_failures = 0;
#define CHECK(c)                                                                    \
  do {                                                                              \
    if (!(c)) {                                                                     \
      fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #c);          \
      check_failures++;                                                             \
    }                                                                               \
  } while (0)
#define CHECK_EQ(a, b)                                                              \
  do {                                                                              \
    auto va_ = (a);                                                                 \
    auto vb_ = (b);                                                                 \
    if (!(va_ == vb_)) {                                                            \
      fprintf(stderr, "%s:%d: CHECK_EQ failed: %s == %s\n", __FILE__, __LINE__, #a, #b); \
      check_failures++;                                                             \
    }                                                                               \
  } while (0)
#define CHECK_THROWS(expr)                                                          \
  do {                                                                              \
    bool thrown_ = false;                                                           \
    try {                                                                           \
      (void)(expr);                                                                 \
    } catch (const std::exception &) {                                              \
      thrown_ = true;                                                               \
    }                                                                               \
    if (!thrown_) {                                                                 \
      fprintf(stderr, "%s:%d: expected an exception: %s\n", __FILE__, __LINE__, #expr); \
      check_failures++;                                                             \
    }                                                                               \
  } while (0)
static int check_result(const char *name) {
  if (check_failures)
    fprintf(stderr, "%s: %d failures\n", name, check_failures);
  else
    printf("%s: ok\n", name);
  return check_failures ? 1 : 0;
}
