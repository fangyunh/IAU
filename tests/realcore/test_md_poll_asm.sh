#!/usr/bin/env bash
# test_md_poll_asm.sh: hermetic check of scripts/realcore/next/md_poll_asm.sh --objs on two tiny objects
# (no SPDK build): the same object gives diff=0; one changed immediate gives diff=2 with equal
# instruction counts; bad arguments exit 2; a missing symbol exits 1.  P2.1 tool fix: a moved
# __LINE__ argument of a spdk_log call plus a grown preceding function (an extra relocation that
# objdump also prints under --disassemble=f) give diff=0 with the new address in addr=; the same
# change of a non-log call's %edx argument still gives diff=2.  A function with a .cold part gets a
# second line sym=f.cold: a change confined to the cold part shows there only, and a .cold part
# missing from one object reports addr=-/... with exit 0.  Hand-written assembly: line arguments set
# on two branches that jump to one merged spdk_log call are both masked (not for a non-log call),
# and a .cold part's relocated jump back is not affected by which symbol follows it.
set -u
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"; S="$ROOT/scripts/realcore/next/md_poll_asm.sh"; fail=0
T="$(mktemp -d)"; trap 'rm -rf "$T"' EXIT
printf 'int g;\nint f(int x) { if (x > 3) g = x; return x + 1; }\n' > "$T/a.c"
printf 'int g;\nint f(int x) { if (x > 3) g = x; return x + 2; }\n' > "$T/b.c"
{ gcc -O2 -c "$T/a.c" -o "$T/a.o" && gcc -O2 -c "$T/b.c" -o "$T/b.o"; } || { echo "FAIL: gcc"; exit 1; }
out=$(bash "$S" --objs "$T/a.o" "$T/a.o" --sym f --out "$T/o1") || { echo "FAIL: same rc"; fail=1; }
echo "$out" | grep -q '^MD_POLL_ASM sym=f .* diff=0$' || { echo "FAIL: same -> $out"; fail=1; }
out=$(bash "$S" --objs "$T/a.o" "$T/b.o" --sym f --out "$T/o2") || { echo "FAIL: diff rc"; fail=1; }
echo "$out" | grep -q '^MD_POLL_ASM sym=f insns=\([0-9]*\)/\1 .* diff=2$' || { echo "FAIL: diff -> $out"; fail=1; }
bash "$S" --objs "$T/a.o" >/dev/null 2>&1; [ $? -eq 2 ] || { echo "FAIL: bad args rc"; fail=1; }
H='void spdk_log(int l, const char *f, const int n, const char *fn, const char *fmt, ...);\nvoid other(int a, int b, int c);\nint g, h;\n'
printf "$H"'void pre(void) { g = 1; }\nint f(int x) { if (x > 3) spdk_log(1, "f.c", 10, "f", "x"); if (x > 9) other(1, 2, 10); return x + 1; }\n' > "$T/c.c"
printf "$H"'void pre(void) { g = 1; h = 2; }\nint f(int x) { if (x > 3) spdk_log(1, "f.c", 11, "f", "x"); if (x > 9) other(1, 2, 10); return x + 1; }\n' > "$T/d.c"
printf "$H"'void pre(void) { g = 1; h = 2; }\nint f(int x) { if (x > 3) spdk_log(1, "f.c", 11, "f", "x"); if (x > 9) other(1, 2, 11); return x + 1; }\n' > "$T/e.c"
for x in c d e; do gcc -O2 -c "$T/$x.c" -o "$T/$x.o" || { echo "FAIL: gcc $x"; exit 1; }; done
out=$(bash "$S" --objs "$T/c.o" "$T/d.o" --sym f --out "$T/o4") || { echo "FAIL: log rc"; fail=1; }
echo "$out" | grep -q '^MD_POLL_ASM sym=f insns=\([0-9]*\)/\1 .* addr=\(0x[0-9a-f]*\)/0x[0-9a-f]* diff=0$' &&
  ! echo "$out" | grep -q ' addr=\(0x[0-9a-f]*\)/\1 ' || { echo "FAIL: log line + leaked reloc -> $out"; fail=1; }
out=$(bash "$S" --objs "$T/d.o" "$T/e.o" --sym f --out "$T/o5") || { echo "FAIL: non-log rc"; fail=1; }
echo "$out" | grep -q '^MD_POLL_ASM sym=f .* addr=\(0x[0-9a-f]*\)/\1 diff=2$' || { echo "FAIL: non-log edx -> $out"; fail=1; }
K='void slow(int a) __attribute__((cold));\nint f(int x) { if (__builtin_expect(x > 3, 0)) { slow(x); slow(%d); } return x + 1; }\n'
printf "$K" 7 > "$T/k1.c"; printf "$K" 8 > "$T/k2.c"
for x in k1 k2; do gcc -O2 -c "$T/$x.c" -o "$T/$x.o" || { echo "FAIL: gcc $x"; exit 1; }; done
out=$(bash "$S" --objs "$T/k1.o" "$T/k2.o" --sym f --out "$T/o6") || { echo "FAIL: cold rc"; fail=1; }
{ echo "$out" | grep -q '^MD_POLL_ASM sym=f .* diff=0$' &&
  echo "$out" | grep -q '^MD_POLL_ASM sym=f.cold insns=\([0-9]*\)/\1 .* diff=2$' &&
  [ "$(echo "$out" | wc -l)" -eq 2 ]; } || { echo "FAIL: cold part -> $out"; fail=1; }
out=$(bash "$S" --objs "$T/a.o" "$T/k1.o" --sym f --out "$T/o7") || { echo "FAIL: cold one-sided rc"; fail=1; }
echo "$out" | grep -q '^MD_POLL_ASM sym=f.cold insns=0/[1-9][0-9]* .* addr=-/0x0 diff=[1-9]' || { echo "FAIL: one-sided cold -> $out"; fail=1; }
Q='\t.text\n\t.globl f\n\t.type f, @function\nf:\n\ttestl %%edi, %%edi\n\tje .L1\n\tmovl $%d, %%edx\n\tjmp .L2\n.L1:\n\tmovl $%d, %%edx\n.L2:\n\txorl %%edi, %%edi\n\tcall %s\n\tret\n\t.size f, .-f\n'
printf "$Q" 10 20 spdk_log > "$T/q1.s"; printf "$Q" 11 21 spdk_log > "$T/q2.s"
printf "$Q" 10 20 other > "$T/q3.s"; printf "$Q" 11 21 other > "$T/q4.s"
P='\t.text\n\t.globl f\n\t.type f, @function\nf:\n\tcmpl $3, %%edi\n\tjg .Lc\n.Lb:\n\tleal 1(%%rdi), %%eax\n\tret\n\t.size f, .-f\n\t.section .text.unlikely\n\t.type f.cold, @function\nf.cold:\n.Lc:\n\tmovl $7, %%edi\n\tjmp .Lb\n\t.size f.cold, .-f.cold\n%b'
printf "$P" '' > "$T/p1.s"; printf "$P" '\t.type h, @function\nh:\n\tret\n\t.size h, .-h\n' > "$T/p2.s"
for x in q1 q2 q3 q4 p1 p2; do gcc -c "$T/$x.s" -o "$T/$x.o" || { echo "FAIL: as $x"; exit 1; }; done
out=$(bash "$S" --objs "$T/q1.o" "$T/q2.o" --sym f --out "$T/o8") || { echo "FAIL: merged log rc"; fail=1; }
echo "$out" | grep -q '^MD_POLL_ASM sym=f .* diff=0$' || { echo "FAIL: merged log call -> $out"; fail=1; }
out=$(bash "$S" --objs "$T/q3.o" "$T/q4.o" --sym f --out "$T/o9") || { echo "FAIL: merged non-log rc"; fail=1; }
echo "$out" | grep -q '^MD_POLL_ASM sym=f .* diff=4$' || { echo "FAIL: merged non-log call -> $out"; fail=1; }
out=$(bash "$S" --objs "$T/p1.o" "$T/p2.o" --sym f --out "$T/o10") || { echo "FAIL: cold jump rc"; fail=1; }
{ echo "$out" | grep -q '^MD_POLL_ASM sym=f .* diff=0$' &&
  echo "$out" | grep -q '^MD_POLL_ASM sym=f.cold .* diff=0$'; } || { echo "FAIL: cold jump back -> $out"; fail=1; }
bash "$S" --objs "$T/a.o" "$T/b.o" --sym nosuch --out "$T/o3" >/dev/null 2>&1; [ $? -eq 1 ] || { echo "FAIL: missing sym rc"; fail=1; }
[ "$fail" -eq 0 ] && echo "test_md_poll_asm OK"; exit "$fail"
