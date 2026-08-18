    .text
    .globl clock_gettime
    .type clock_gettime, @function
clock_gettime:
    /* Capture the caller's EBX before PIC code can reuse it as a GOT base.
       At URControl 5.25.2 VA 0x08689772 it is RealRobotDeviceSim*. */
    pushl %ebp
    movl %esp, %ebp
    pushl %ebx
    pushl 4(%ebp)        /* return address */
    pushl %ebx           /* RealRobotDeviceSim candidate */
    pushl 12(%ebp)       /* timespec* */
    pushl 8(%ebp)        /* clock id */
    call contact_clock_gettime
    addl $16, %esp
    popl %ebx
    leave
    ret
    .size clock_gettime, .-clock_gettime

    .section .note.GNU-stack,"",@progbits
