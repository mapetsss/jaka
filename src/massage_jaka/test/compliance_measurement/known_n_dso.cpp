#include <cstddef>
#include <cstdlib>
#include <pthread.h>

// A real separately linked DSO; no observer API, shared sink or counter writes.
// Volatile dispatch plus escaped address prevents allocation elision at -O3.
extern "C" __attribute__((noinline)) int a2_owned_dso_allocate_and_lock(unsigned n) noexcept
{
  using Allocate = void * (*)(std::size_t);
  Allocate volatile allocate = &std::malloc;
  pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
  for (unsigned i = 0; i < n; ++i) {
    void * value = allocate(67U + i);
    if (!value) {pthread_mutex_destroy(&mutex); return 1;}
    asm volatile("" : : "g"(value) : "memory");
    const int locked = pthread_mutex_lock(&mutex);
    std::free(value);
    if (locked) {pthread_mutex_destroy(&mutex); return 2;}
    if (pthread_mutex_unlock(&mutex)) {pthread_mutex_destroy(&mutex); return 3;}
  }
  return pthread_mutex_destroy(&mutex);
}
