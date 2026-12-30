/* fixed_math：Cortex-M3 紧凑 64 位除法运行时，仅用 32 位运算实现，
   不引入 libgcc 的 __udivmoddi4。ARM RTABI __aeabi_{u,s}divmod：
   (r0,r1) 为分子，(r2,r3) 为分母，商返回 (r0,r1)，余数返回 (r2,r3)，
   与双 uint64_t 结构体返回布局一致。 */
#include <stdint.h>
#include <stdbool.h>

typedef struct
{
    uint64_t quot;
    uint64_t rem;
} Fixed_DivMod64_t;

static Fixed_DivMod64_t Fixed_DivU64ByU64(uint64_t num, uint64_t den)
{
    uint64_t quot = 0ULL;
    uint64_t rem = 0ULL;
    int32_t i;

    for (i = 63; i >= 0; --i) {
        rem = (rem << 1) | ((num >> i) & 1ULL);
        quot <<= 1;
        if (rem >= den) {
            rem -= den;
            quot |= 1ULL;
        }
    }
    Fixed_DivMod64_t out;
    out.quot = quot;
    out.rem = rem;
    return out;
}

static Fixed_DivMod64_t Fixed_DivU64ByU32(uint64_t num, uint32_t den)
{
    uint32_t hi = (uint32_t)(num >> 32);
    uint32_t lo = (uint32_t)num;
    uint32_t q_hi = 0U;
    uint32_t q_lo = 0U;
    uint32_t rem = 0U;
    uint32_t i;

    for (i = 0U; i < 32U; ++i) {
        uint64_t cur = ((uint64_t)rem << 1) | ((hi >> 31U) & 1U);
        hi <<= 1;
        q_hi <<= 1;
        if (cur >= (uint64_t)den) {
            rem = (uint32_t)(cur - (uint64_t)den);
            q_hi |= 1U;
        } else {
            rem = (uint32_t)cur;
        }
    }
    for (i = 0U; i < 32U; ++i) {
        uint64_t cur = ((uint64_t)rem << 1) | ((lo >> 31U) & 1U);
        lo <<= 1;
        q_lo <<= 1;
        if (cur >= (uint64_t)den) {
            rem = (uint32_t)(cur - (uint64_t)den);
            q_lo |= 1U;
        } else {
            rem = (uint32_t)cur;
        }
    }
    Fixed_DivMod64_t out;
    out.quot = ((uint64_t)q_hi << 32) | (uint64_t)q_lo;
    out.rem = (uint64_t)rem;
    return out;
}

static Fixed_DivMod64_t Fixed_DivU64Core(uint64_t num, uint64_t den)
{
    Fixed_DivMod64_t out;
    if (den == 0ULL) {
        out.quot = ~0ULL;
        out.rem = num;
        return out;
    }
    if ((den >> 32) == 0ULL) {
        return Fixed_DivU64ByU32(num, (uint32_t)den);
    }
    if (num < den) {
        out.quot = 0ULL;
        out.rem = num;
        return out;
    }
    return Fixed_DivU64ByU64(num, den);
}

/* C 结构体返回经 r0 传递隐藏指针，对外入口用裸汇编包装上述 C 实现。 */
__attribute__((noinline, used))
static uint64_t Fixed_DivU64Value(uint64_t num, uint64_t den, uint64_t *rem)
{
    Fixed_DivMod64_t r = Fixed_DivU64Core(num, den);
    *rem = r.rem;
    return r.quot;
}

__attribute__((noinline, used))
static int64_t Fixed_DivS64Value(int64_t num, int64_t den, uint64_t *rem)
{
    bool neg_quot = ((num < 0) != (den < 0));
    bool neg_rem = (num < 0);
    uint64_t a = (num < 0) ? (0ULL - (uint64_t)num) : (uint64_t)num;
    uint64_t b = (den < 0) ? (0ULL - (uint64_t)den) : (uint64_t)den;
    uint64_t r = 0ULL;
    uint64_t q = Fixed_DivU64Value(a, b, &r);
    *rem = neg_rem ? (0ULL - r) : r;
    return (int64_t)(neg_quot ? (0ULL - q) : q);
}

__attribute__((naked, used))
void Fixed_AeabiUldivmodEntry(void) __asm__("__aeabi_uldivmod");
__attribute__((naked, used))
void Fixed_AeabiUldivmodEntry(void)
{
    __asm__ volatile(
        "push {r4, lr}\n\t"
        "sub sp, sp, #16\n\t"
        "add r4, sp, #8\n\t"
        "str r4, [sp, #0]\n\t"
        "bl Fixed_DivU64Value\n\t"
        "ldr r2, [sp, #8]\n\t"
        "ldr r3, [sp, #12]\n\t"
        "add sp, sp, #16\n\t"
        "pop {r4, pc}\n\t"
    );
}

__attribute__((naked, used))
void Fixed_AeabiLdivmodEntry(void) __asm__("__aeabi_ldivmod");
__attribute__((naked, used))
void Fixed_AeabiLdivmodEntry(void)
{
    __asm__ volatile(
        "push {r4, lr}\n\t"
        "sub sp, sp, #16\n\t"
        "add r4, sp, #8\n\t"
        "str r4, [sp, #0]\n\t"
        "bl Fixed_DivS64Value\n\t"
        "ldr r2, [sp, #8]\n\t"
        "ldr r3, [sp, #12]\n\t"
        "add sp, sp, #16\n\t"
        "pop {r4, pc}\n\t"
    );
}