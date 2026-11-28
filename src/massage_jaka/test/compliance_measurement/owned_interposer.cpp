// Private Linux/glibc x86_64 observer. Never linked into production or raw.
#include "owned_measurement.hpp"

#include <cerrno>
#include <cstdlib>
#include <dlfcn.h>
#include <pthread.h>

#if !defined(__GLIBC__) || !defined(__x86_64__)
#error "This observer requires the pinned Linux/glibc x86_64 runtime"
#endif

extern "C" {
void * __libc_malloc(std::size_t);
void * __libc_calloc(std::size_t, std::size_t);
void * __libc_realloc(void *, std::size_t);
void * __libc_memalign(std::size_t, std::size_t);
void __libc_free(void *);
int a2_libc_mutex_lock(pthread_mutex_t *);
int a2_libc_mutex_trylock(pthread_mutex_t *);
}
__asm__(".symver a2_libc_mutex_lock,__pthread_mutex_lock@GLIBC_2.2.5");
__asm__(".symver a2_libc_mutex_trylock,__pthread_mutex_trylock@GLIBC_2.2.5");

namespace
{
using Create = int (*)(pthread_t *, const pthread_attr_t *, void * (*)(void *), void *);
static_assert(std::atomic<Create>::is_always_lock_free, "pthread_create target must be lock-free");
std::atomic<Create> real_create{nullptr};
void allocation(void * value) noexcept
{if (value) a2_owned::observe(a2_owned::Event::Allocation);}
}

bool a2_owned::prepare_interposer() noexcept
{
  // Cold explicit initialization, before any control threads are created.
  const auto function = reinterpret_cast<Create>(dlsym(RTLD_NEXT, "pthread_create"));
  real_create.store(function, std::memory_order_release);
  return function != nullptr;
}
extern "C" void * malloc(std::size_t n) noexcept
{void * value = __libc_malloc(n); allocation(value); return value;}
extern "C" void * calloc(std::size_t n, std::size_t size) noexcept
{void * value = __libc_calloc(n, size); allocation(value); return value;}
extern "C" void * realloc(void * p, std::size_t n) noexcept
{void * value = __libc_realloc(p, n); allocation(value); return value;}
extern "C" void free(void * p) noexcept {__libc_free(p);}
extern "C" void * aligned_alloc(std::size_t alignment, std::size_t n) noexcept
{void * value = __libc_memalign(alignment, n); allocation(value); return value;}
extern "C" void * memalign(std::size_t alignment, std::size_t n) noexcept
{void * value = __libc_memalign(alignment, n); allocation(value); return value;}
extern "C" int posix_memalign(void ** output, std::size_t alignment, std::size_t n) noexcept
{
  if (alignment < sizeof(void *) || (alignment & (alignment - 1)) || alignment % sizeof(void *)) {
    return EINVAL;
  }
  void * value = __libc_memalign(alignment, n); allocation(value);
  if (!value) return ENOMEM;
  *output = value; return 0;
}
extern "C" int pthread_mutex_lock(pthread_mutex_t * mutex) noexcept
{
  const int code = a2_libc_mutex_lock(mutex);
  if (!code) a2_owned::observe(a2_owned::Event::Lock);
  return code;
}
extern "C" int pthread_mutex_trylock(pthread_mutex_t * mutex) noexcept
{
  const int code = a2_libc_mutex_trylock(mutex);
  if (!code) a2_owned::observe(a2_owned::Event::Lock);
  return code;
}
extern "C" int pthread_create(pthread_t * thread, const pthread_attr_t * attrs,
  void * (*function)(void *), void * argument) noexcept
{
  const auto create = real_create.load(std::memory_order_acquire);
  if (!create) std::abort();  // explicit missing-init failure, never silently miss
  const int code = create(thread, attrs, function, argument);
  if (!code) a2_owned::observe(a2_owned::Event::Thread);
  // No implicit ownership inheritance: the real worker/callback registers its
  // captured owner+epoch. Fixture/DDS threads never gain a global active tag.
  return code;
}
