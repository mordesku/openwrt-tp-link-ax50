# ARC HS38, MR3 only. Copy the assembled ranges [0x3fe00,0x40000) and [0x5f626,0x5f62a).
# Preserve body length and move protected BA actions past the cleared prefix before dispatch.
 .text
 .org 0x3fe00
normalize_ba:
 sub r3,r12,24
 ldh r0,[r2]
 btst r0,14
 beq done
 brlo r3,6,done
 ld r0,[r2,24]
 brne r0,0,done
 ld r0,[r2,28]
 brne r0,0,done
 ldb r0,[r2,33]
 breq r0,2,delba
 brhi r0,1,done
 brne r3,9,done
 ldb r0,[r2,40]
 ld r1,[r2,32]
 st r1,[r2,24]
 ld r1,[r2,36]
 st r1,[r2,28]
 stb r0,[r2,32]
 b done
delba:
 brne r3,6,done
 ld r1,[r2,32]
 st r1,[r2,24]
 ldh r1,[r2,36]
 sth r1,[r2,28]
done:
 j [blink]
 .org 0x3ffc0
 .word 0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0
 .org 0x5f626
 bl normalize_ba
