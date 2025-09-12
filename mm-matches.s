.syntax unified
.thumb
.global countMatches
.type countMatches, %function
/*
 * countMatches: ARM Assembly implementation of the matching algorithm.
 *
 * Inputs:
 *   R0 = pointer to the first sequence (seq1)
 *   R1 = pointer to the second sequence (seq2)
 *
 * Assumes sequences are of fixed length (3 elements).
 *
 * The function performs two passes:
 *   - Pass 1: Identifies exact matches (same value and position) and updates
 *     temporary arrays (cpy1 and cpy2) to mark matched elements.
 *   - Pass 2: Finds approximate matches (same value, different position) by
 *     comparing unmatched elements in cpy2 with cpy1.
 *
 * Returns: A combined result in R0:
 *   - Lower byte (0xFF): Exact matches.
 *   - Upper byte (approx << 8): Approximate matches.
 */
countMatches:
    push {r4-r11, lr}       @ Save registers and link register
    sub sp, sp, #24         @ Allocate 24 bytes on the stack for scratch arrays:
                            @ [sp]..[sp+11] -> cpy1, [sp+12]..[sp+23] -> cpy2

    @ --- Copy input sequences into temporary arrays ---
    mov r6, #0              @ r6 = index (0 to 2)
copy_loop:
    cmp r6, #3              @ Check if index == 3 (end of loop)
    beq copy_done
    mov r7, r6, LSL #2      @ r7 = index * 4 (byte offset)
    add r8, r0, r7          @ r8 = address of seq1[index]
    ldr r9, [r8]            @ Load seq1[index] into r9
    add r10, sp, r7         @ r10 = address of cpy1[index]
    str r9, [r10]           @ Store seq1[index] into cpy1[index]
    add r8, r1, r7          @ r8 = address of seq2[index]
    ldr r9, [r8]            @ Load seq2[index] into r9
    add r10, sp, r7
    add r10, r10, #12       @ r10 = address of cpy2[index] (cpy2 starts at sp+12)
    str r9, [r10]           @ Store seq2[index] into cpy2[index]
    add r6, r6, #1          @ Increment index
    b copy_loop             @ Repeat until index == 3
copy_done:

    @ --- Initialize counters ---
    mov r4, #0              @ r4 = exact match counter
    mov r5, #0              @ r5 = approximate match counter

    @ --- First pass: Find exact matches ---
    mov r6, #0              @ r6 = index for first pass
first_pass:
    cmp r6, #3              @ Check if index == 3 (end of loop)
    beq first_pass_done
    mov r7, r6, LSL #2      @ r7 = index * 4 (byte offset)
    add r8, sp, r7          @ r8 = address of cpy1[index]
    ldr r9, [r8]            @ Load cpy1[index] into r9
    add r10, sp, r7
    add r10, r10, #12       @ r10 = address of cpy2[index]
    ldr r11, [r10]          @ Load cpy2[index] into r11
    cmp r9, r11             @ Compare cpy1[index] and cpy2[index]
    bne first_pass_skip     @ If not equal, skip to next iteration
    add r4, r4, #1          @ Increment exact match counter
    mov r9, #-1
    str r9, [sp, r7]        @ Mark cpy1[index] as matched (-1)
    add r10, sp, r7
    add r10, r10, #12
    mov r9, #-2
    str r9, [r10]           @ Mark cpy2[index] as matched (-2)
first_pass_skip:
    add r6, r6, #1          @ Increment index
    b first_pass            @ Repeat until index == 3
first_pass_done:

    @ --- Second pass: Find approximate matches ---
    mov r6, #0              @ r6 = index for second pass (cpy2)
second_pass:
    cmp r6, #3              @ Check if index == 3 (end of loop)
    beq second_pass_done
    mov r7, r6, LSL #2      @ r7 = index * 4 (byte offset for cpy2)
    add r8, sp, r7
    add r8, r8, #12         @ r8 = address of cpy2[index]
    ldr r9, [r8]            @ Load cpy2[index] into r9
    cmp r9, #0
    ble second_pass_skip    @ If cpy2[index] <= 0, skip to next iteration
    mov r7, #0              @ r7 = inner loop index (cpy1)
inner_loop:
    cmp r7, #3              @ Check if inner index == 3 (end of loop)
    beq inner_loop_done
    mov r8, r7, LSL #2      @ r8 = inner index * 4 (byte offset for cpy1)
    add r10, sp, r8         @ r10 = address of cpy1[inner index]
    ldr r11, [r10]          @ Load cpy1[inner index] into r11
    cmp r11, r9             @ Compare cpy1[inner index] with cpy2[index]
    bne inner_loop_next
    add r5, r5, #1          @ Increment approximate match counter
    mov r11, #-1
    str r11, [r10]          @ Mark cpy1[inner index] as matched (-1)
    b inner_loop_done       @ Break out of inner loop
inner_loop_next:
    add r7, r7, #1          @ Increment inner index
    b inner_loop            @ Repeat until inner index == 3
inner_loop_done:
second_pass_skip:
    add r6, r6, #1          @ Increment outer index
    b second_pass           @ Repeat until outer index == 3
second_pass_done:

    @ --- Combine results ---
    lsl r5, r5, #8          @ Shift approximate matches left by 8 bits
    orr r0, r4, r5          @ Combine exact (low byte) and approximate (high byte)

    add sp, sp, #24         @ Free stack space
    pop {r4-r11, pc}        @ Restore registers and return