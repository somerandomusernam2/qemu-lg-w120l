/* SPDX-License-Identifier: LGPL-2.1-or-later
 * W120L ARM64 Android coroutine backend for QEMU 8.2.
 * Preserve AAPCS64 call-preserved registers, FP state and SP. x18 belongs
 * to Android and must remain on the host thread, even across migration.
 * A coroutine switch is not a libc longjmp between unrelated stacks.
 */
#include "qemu/osdep.h"
#include "qemu/coroutine_int.h"
#include "qemu/coroutine-tls.h"

typedef struct {
    Coroutine base;
    void *stack;
    size_t size;
    uintptr_t sp;
} AndroidFiber;

QEMU_DEFINE_STATIC_CO_TLS(Coroutine *, current);
QEMU_DEFINE_STATIC_CO_TLS(AndroidFiber, leader);

extern CoroutineAction w120l_swap(uintptr_t *save, const uintptr_t *load,
                                  CoroutineAction action);
asm(".text\n"
    ".p2align 4\n"
    ".hidden w120l_swap\n"
    ".type w120l_swap,%function\n"
    "w120l_swap:\n"
    "hint #34\n"
    "sub sp,sp,#176\n"
    "stp x19,x20,[sp,#0]\n"
    "stp x21,x22,[sp,#16]\n"
    "stp x23,x24,[sp,#32]\n"
    "stp x25,x26,[sp,#48]\n"
    "stp x27,x28,[sp,#64]\n"
    "stp x29,x30,[sp,#80]\n"
    "stp d8,d9,[sp,#96]\n"
    "stp d10,d11,[sp,#112]\n"
    "stp d12,d13,[sp,#128]\n"
    "stp d14,d15,[sp,#144]\n"
    "mrs x9,fpcr\n"
    "mrs x10,fpsr\n"
    "stp x9,x10,[sp,#160]\n"
    "mov x9,sp\n"
    "str x9,[x0]\n"
    "ldr x9,[x1]\n"
    "mov sp,x9\n"
    "ldp x19,x20,[sp,#0]\n"
    "ldp x21,x22,[sp,#16]\n"
    "ldp x23,x24,[sp,#32]\n"
    "ldp x25,x26,[sp,#48]\n"
    "ldp x27,x28,[sp,#64]\n"
    "ldp x29,x30,[sp,#80]\n"
    "ldp d8,d9,[sp,#96]\n"
    "ldp d10,d11,[sp,#112]\n"
    "ldp d12,d13,[sp,#128]\n"
    "ldp d14,d15,[sp,#144]\n"
    "ldp x9,x10,[sp,#160]\n"
    "msr fpcr,x9\n"
    "msr fpsr,x10\n"
    "add sp,sp,#176\n"
    "mov w0,w2\n"
    "ret\n"
    ".size w120l_swap,.-w120l_swap\n");

static void android_fiber_start(void)
{
    Coroutine *co = get_current();
    for (;;) {
        co->entry(co->entry_arg);
        qemu_coroutine_switch(co, co->caller, COROUTINE_TERMINATE);
    }
}
Coroutine *qemu_coroutine_new(void)
{
    AndroidFiber *co = g_new0(AndroidFiber, 1);
    co->size = COROUTINE_STACK_SIZE;
    co->stack = qemu_alloc_stack(&co->size);
    co->sp = QEMU_ALIGN_DOWN((uintptr_t)co->stack + co->size, 16) - 176;
    memset((void *)co->sp, 0, 176);
    ((uintptr_t *)co->sp)[11] = (uintptr_t)android_fiber_start;
    return &co->base;
}
void qemu_coroutine_delete(Coroutine *base)
{
    AndroidFiber *co = DO_UPCAST(AndroidFiber, base, base);
    qemu_free_stack(co->stack, co->size);
    g_free(co);
}
CoroutineAction __attribute__((noinline))
qemu_coroutine_switch(Coroutine *from, Coroutine *to, CoroutineAction action)
{
    AndroidFiber *a = DO_UPCAST(AndroidFiber, base, from);
    AndroidFiber *b = DO_UPCAST(AndroidFiber, base, to);
    set_current(to);
    return w120l_swap(&a->sp, &b->sp, action);
}
Coroutine *qemu_coroutine_self(void)
{
    Coroutine *co = get_current();
    if (!co) {
        co = &get_ptr_leader()->base;
        set_current(co);
    }
    return co;
}
bool qemu_in_coroutine(void)
{
    Coroutine *co = get_current();
    return co && co->caller;
}
