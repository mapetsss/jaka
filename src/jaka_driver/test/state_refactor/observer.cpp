// Linked ONLY into state_refactor_benchmark_observer, never the raw binary.
// Pinned Linux/glibc apparatus: direct __libc_* forwarding avoids dlsym/malloc
// recursion even during loader startup. Source/runtime receipts pin libc.
#include "measurement.hpp"
#include <cerrno>
#include <cstdlib>
#include <dlfcn.h>
#include <pthread.h>

extern "C" {
void * __libc_malloc(std::size_t);
void * __libc_calloc(std::size_t, std::size_t);
void * __libc_realloc(void *, std::size_t);
void * __libc_memalign(std::size_t, std::size_t);
void __libc_free(void *);
int state_bench_libc_mutex_lock(pthread_mutex_t *);
int state_bench_libc_mutex_trylock(pthread_mutex_t *);
}
// The internal glibc aliases are non-default versioned symbols on this pinned
// x86_64 host. Bind explicitly; never recursively resolve our public override.
__asm__(".symver state_bench_libc_mutex_lock,__pthread_mutex_lock@GLIBC_2.2.5");
__asm__(".symver state_bench_libc_mutex_trylock,__pthread_mutex_trylock@GLIBC_2.2.5");
namespace {
using Create = int (*)(pthread_t *, const pthread_attr_t *, void * (*)(void *), void *);
Create real_create;
void allocation(void * value) noexcept {if (value && state_bench::depth) ++state_bench::counts.allocations;}
}
void state_bench_prepare_observer()
{
  real_create = reinterpret_cast<Create>(dlsym(RTLD_NEXT, "pthread_create"));
  if (!real_create) std::abort();
}
extern "C" void * malloc(std::size_t n) noexcept {void * p = __libc_malloc(n); allocation(p); return p;}
extern "C" void * calloc(std::size_t n, std::size_t size) noexcept {void * p = __libc_calloc(n, size); allocation(p); return p;}
extern "C" void * realloc(void * p, std::size_t n) noexcept {void * value = __libc_realloc(p, n); allocation(value); return value;}
extern "C" void free(void * p) noexcept {__libc_free(p);}
extern "C" void * aligned_alloc(std::size_t alignment, std::size_t n) noexcept
{void * p = __libc_memalign(alignment, n); allocation(p); return p;}
extern "C" void * memalign(std::size_t alignment, std::size_t n) noexcept
{void * p = __libc_memalign(alignment, n); allocation(p); return p;}
extern "C" int posix_memalign(void ** output, std::size_t alignment, std::size_t n) noexcept
{
  if (alignment < sizeof(void *) || (alignment & (alignment - 1)) || alignment % sizeof(void *)) return EINVAL;
  void * value = __libc_memalign(alignment, n);
  allocation(value);
  if (!value) return ENOMEM;
  *output = value; return 0;
}
extern "C" int pthread_mutex_lock(pthread_mutex_t * mutex) noexcept
{
  const int code = state_bench_libc_mutex_lock(mutex);
  if (state_bench::depth && !code) ++state_bench::counts.locks;
  return code;
}
extern "C" int pthread_mutex_trylock(pthread_mutex_t * mutex) noexcept
{
  const int code = state_bench_libc_mutex_trylock(mutex);
  if (state_bench::depth && !code) ++state_bench::counts.locks;
  return code;
}
extern "C" int pthread_create(pthread_t * thread, const pthread_attr_t * attrs,
  void * (*function)(void *), void * argument) noexcept
{
  if (!real_create) std::abort(); // no silent bootstrap miss
  const int code = real_create(thread, attrs, function, argument);
  if (state_bench::depth && !code) ++state_bench::counts.threads;
  return code;
}
