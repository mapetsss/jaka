// A real separate DSO ensures executable allocator interposition reaches code
// that calls operator new through libstdc++; no direct observer calls here.
#include <vector>
#include <cstdint>
namespace {volatile std::uintptr_t allocation_address;}
extern "C" std::size_t state_bench_dso_vector()
{
  std::vector<int> values;
  values.reserve(19);
  values.push_back(7);
  allocation_address = reinterpret_cast<std::uintptr_t>(values.data());
  asm volatile("" : : "g"(values.data()) : "memory");
  return values.capacity() + values.front();
}
