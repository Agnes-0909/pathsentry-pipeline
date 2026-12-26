/* Only the C10B readback with digest prefix 736fa0. Addressed fragments,
   not a standalone firmware image. Never flash the intermediate ELF. */
SECTIONS
{
    .init_site 0x080022e2 : { KEEP(*(.init_site)) }
    .rx_site   0x080041bc : { KEEP(*(.rx_site)) }
    .tick_site 0x0800559a : { KEEP(*(.tick_site)) }
    .guard     0x08013000 : { *(.text .text.*) *(.rodata .rodata.*) }
    .guard_state 0x20004000 (NOLOAD) : { *(.guard_state) }
    .unsupported (NOLOAD) : { *(.bss .bss.* .data .data.* COMMON) }
    /DISCARD/ : { *(.ARM.exidx* .ARM.extab* .comment .note*) }
    ASSERT(SIZEOF(.init_site)==4 && SIZEOF(.rx_site)==4 && SIZEOF(.tick_site)==8, "site size")
    ASSERT(SIZEOF(.guard)>0 && SIZEOF(.guard)<=2048, "one flash page only")
    ASSERT(SIZEOF(.guard_state)<=32 && SIZEOF(.unsupported)==0, "uninitialized RAM")
}
