#!/usr/bin/env python3
"""Random vector programs for the Zve32x unit (docs/vector.md), checked against Spike.

Writes one assembly program: random vsetvli/vsetivli/vsetvl, every Zve32x integer
instruction with random registers, masks and scalars, loads and stores of every kind on a
16 KiB data area, the odd write to vstart or vxrm. Register groups are mostly legal, but some
are not on purpose, as are some vtypes (vill) and misaligned addresses: those trap, and the
trap handler logs mcause, mtval and vstart, clears vstart and skips the instruction. Scalar
results (vsetvl's rd, vmv.x.s, vcpop.m, vfirst.m) are logged too. At the end the program
stores all 32 vector registers and the vector CSRs, and everything (the data area included)
lies between begin_signature and end_signature: Spike's +signature and tb_sys's write the same
file if the core agrees with Spike.

usage: vrand.py <seed> <out.S> [--n N]
       tests/vec/vrand.sh runs it (build, Spike, tb_sys, compare)
"""
import argparse
import random

# ------------------------------------------------------------------ instruction table
# kinds: vv vx vi (vd, vs2, vs1/rs1/imm), vvm/vxm/vim (v0 carry/merge, no vm), m (mask unary),
# w* narrowing/widening are just flags on the same forms
OPI = {
    # name: forms
    'vadd': 'vv vx vi', 'vsub': 'vv vx', 'vrsub': 'vx vi',
    'vminu': 'vv vx', 'vmin': 'vv vx', 'vmaxu': 'vv vx', 'vmax': 'vv vx',
    'vand': 'vv vx vi', 'vor': 'vv vx vi', 'vxor': 'vv vx vi',
    'vrgather': 'vv vx vi', 'vrgatherei16': 'vv',
    'vslideup': 'vx vi', 'vslidedown': 'vx vi',
    'vadc': 'vvm vxm vim', 'vmadc': 'vvm vxm vim vv vx vi', 'vsbc': 'vvm vxm', 'vmsbc': 'vvm vxm vv vx',
    'vmerge': 'vvm vxm vim',
    'vmseq': 'vv vx vi', 'vmsne': 'vv vx vi', 'vmsltu': 'vv vx', 'vmslt': 'vv vx',
    'vmsleu': 'vv vx vi', 'vmsle': 'vv vx vi', 'vmsgtu': 'vx vi', 'vmsgt': 'vx vi',
    'vsaddu': 'vv vx vi', 'vsadd': 'vv vx vi', 'vssubu': 'vv vx', 'vssub': 'vv vx',
    'vsll': 'vv vx vi', 'vsmul': 'vv vx', 'vsrl': 'vv vx vi', 'vsra': 'vv vx vi',
    'vssrl': 'vv vx vi', 'vssra': 'vv vx vi',
    'vnsrl': 'wv wx wi', 'vnsra': 'wv wx wi', 'vnclipu': 'wv wx wi', 'vnclip': 'wv wx wi',
    'vredsum': 'vs', 'vredand': 'vs', 'vredor': 'vs', 'vredxor': 'vs', 'vredminu': 'vs',
    'vredmin': 'vs', 'vredmaxu': 'vs', 'vredmax': 'vs', 'vwredsumu': 'vs', 'vwredsum': 'vs',
    'vaaddu': 'vv vx', 'vaadd': 'vv vx', 'vasubu': 'vv vx', 'vasub': 'vv vx',
    'vslide1up': 'vx', 'vslide1down': 'vx',
    'vdivu': 'vv vx', 'vdiv': 'vv vx', 'vremu': 'vv vx', 'vrem': 'vv vx',
    'vmulhu': 'vv vx', 'vmul': 'vv vx', 'vmulhsu': 'vv vx', 'vmulh': 'vv vx',
    'vmadd': 'vv vx', 'vnmsub': 'vv vx', 'vmacc': 'vv vx', 'vnmsac': 'vv vx',
    'vwaddu': 'vv vx', 'vwadd': 'vv vx', 'vwsubu': 'vv vx', 'vwsub': 'vv vx',
    'vwaddu.w': 'vv vx', 'vwadd.w': 'vv vx', 'vwsubu.w': 'vv vx', 'vwsub.w': 'vv vx',
    'vwmulu': 'vv vx', 'vwmulsu': 'vv vx', 'vwmul': 'vv vx',
    'vwmaccu': 'vv vx', 'vwmacc': 'vv vx', 'vwmaccsu': 'vv vx', 'vwmaccus': 'vx',
}
MACC = {'vmadd', 'vnmsub', 'vmacc', 'vnmsac', 'vwmaccu', 'vwmacc', 'vwmaccsu', 'vwmaccus'}
UNARY = ['vzext.vf2', 'vzext.vf4', 'vsext.vf2', 'vsext.vf4', 'vmsbf.m', 'vmsof.m', 'vmsif.m',
         'viota.m', 'vid.v']
MASKL = ['vmandn', 'vmand', 'vmor', 'vmxor', 'vmorn', 'vmnand', 'vmnor', 'vmxnor']
XREGS = ['a2', 'a3', 'a4', 'a5']
SEWS = [8, 16, 32]
LMULS = ['mf8', 'mf4', 'mf2', 'm1', 'm2', 'm4', 'm8']
LMULV = {'mf8': 1 / 8, 'mf4': 1 / 4, 'mf2': 1 / 2, 'm1': 1, 'm2': 2, 'm4': 4, 'm8': 8}


class Gen:
    def __init__(self, seed):
        self.r = random.Random(seed)
        self.out = []
        self.sew = 8
        self.lmul = 1
        self.nres = 0           # scalar results logged
        self.nlbl = 0
        self.vstart = None

    def e(self, s):
        self.out.append('    ' + s)

    def op(self, s):
        # the memory instruction itself: a vstart write chosen for it goes right before
        if self.vstart is not None:
            self.e(f'csrwi vstart, {self.vstart}')
            self.vstart = None
        self.e(s)

    def reg(self, align=1, bad=0.08):
        """a vector register, aligned to align (a group) most of the time"""
        r = self.r
        if r.random() < bad:
            return r.randrange(32)
        a = max(1, int(align))
        return r.randrange(0, 32, a)

    def vm(self):
        return ', v0.t' if self.r.random() < 0.4 else ''

    def xval(self):
        r = self.r
        c = r.random()
        if c < 0.3:
            return r.randrange(-16, 16)
        if c < 0.5:
            return r.choice([0, 1, -1, 0x7f, 0x80, 0xff, 0x7fff, 0x8000, 0xffff, 0x7fffffff,
                             -0x80000000, 31, 32, 33, 7, 8, 15, 16])
        return r.randrange(-2**31, 2**31)

    def result(self, xr):
        self.e(f'sw {xr}, {4 * (self.nres % 256)}(s1)')
        self.nres += 1

    # ---- vset
    def vset(self):
        r = self.r
        sew = r.choice(SEWS) if r.random() > 0.03 else 64
        lm = r.choice(LMULS)
        ta = r.choice(['ta', 'tu'])
        ma = r.choice(['ma', 'mu'])
        c = r.random()
        if c < 0.15:
            avl = r.randrange(0, 32)
            self.e(f'vsetivli t1, {avl}, e{sew}, {lm}, {ta}, {ma}')
        elif c < 0.3:
            # vsetvl with an encoded vtype, now and then a reserved one
            vt = {8: 0, 16: 1, 32: 2, 64: 3}[sew] << 3 | \
                {'mf8': 5, 'mf4': 6, 'mf2': 7, 'm1': 0, 'm2': 1, 'm4': 2, 'm8': 3}[lm] | \
                (ta == 'ta') << 6 | (ma == 'ma') << 7
            if r.random() < 0.1:
                vt = r.choice([4, 0x100, 0x80000000, r.randrange(256)])
            self.e(f'li t2, {vt}')
            self.e(f'li t0, {r.randrange(0, 140)}')
            self.e('vsetvl t1, t0, t2')
        elif c < 0.35:
            self.e(f'vsetvli t1, x0, e{sew}, {lm}, {ta}, {ma}')     # vl = VLMAX
        elif c < 0.38:
            self.e(f'vsetvli x0, x0, e{sew}, {lm}, {ta}, {ma}')     # keep vl (if VLMAX allows)
        else:
            avl = r.choice([0, 1, 2, 3, 5, 7, 8, 9, 15, 16, 17, 31, 32, 33, 64, 100, 127, 128, 200,
                            r.randrange(0, 130)])
            self.e(f'li t0, {avl}')
            self.e(f'vsetvli t1, t0, e{sew}, {lm}, {ta}, {ma}')
        self.result('t1')
        if sew <= 32:
            self.sew, self.lmul = sew, LMULV[lm]

    # ---- arithmetic
    def arith(self):
        r = self.r
        name = r.choice(list(OPI))
        form = r.choice(OPI[name].split())
        g = max(1, self.lmul)
        wide = name.startswith('vw') and not name.startswith('vwred')
        narrow = name in ('vnsrl', 'vnsra', 'vnclipu', 'vnclip')
        gd = 2 * g if wide else g
        g2 = 2 * g if (narrow or name.endswith('.w')) else g
        vd, vs2, vs1 = self.reg(gd), self.reg(g2), self.reg(g)
        xr = r.choice(XREGS)
        imm = r.randrange(-16, 16)
        uimm = r.randrange(0, 32)
        if name in ('vslideup', 'vslidedown', 'vrgather', 'vsll', 'vsrl', 'vsra', 'vssrl', 'vssra',
                    'vnsrl', 'vnsra', 'vnclipu', 'vnclip'):
            imm = uimm
        vm = self.vm()
        if form == 'vs':
            self.e(f'{name}.vs v{self.reg(1)}, v{vs2}, v{self.reg(1)}{vm}')
            return
        if form in ('vvm', 'vxm', 'vim'):
            src = {'vvm': f'v{vs1}', 'vxm': xr, 'vim': str(imm)}[form]
            self.e(f'{name}.{form} v{vd}, v{vs2}, {src}, v0')
            return
        suf = {'vv': 'vv', 'vx': 'vx', 'vi': 'vi', 'wv': 'wv', 'wx': 'wx', 'wi': 'wi'}[form]
        if name.endswith('.w'):
            base = name[:-2]
            suf = {'vv': 'wv', 'vx': 'wx'}[form]
            name = base
        if name in ('vmadc', 'vmsbc'):
            vm = ''
        src = {'vv': f'v{vs1}', 'wv': f'v{vs1}', 'vx': xr, 'wx': xr, 'vi': str(imm),
               'wi': str(imm)}[form]
        if name in MACC:
            # vd, vs1/rs1, vs2
            self.e(f'{name}.{suf} v{vd}, {src}, v{vs2}{vm}')
        else:
            self.e(f'{name}.{suf} v{vd}, v{vs2}, {src}{vm}')

    def misc(self):
        r = self.r
        g = max(1, self.lmul)
        c = r.randrange(10)
        if c == 0:
            self.e(f'vmv.x.s t1, v{self.reg(1)}')
            self.result('t1')
        elif c == 1:
            self.e(f'vcpop.m t1, v{self.reg(1)}{self.vm()}')
            self.result('t1')
        elif c == 2:
            self.e(f'vfirst.m t1, v{self.reg(1)}{self.vm()}')
            self.result('t1')
        elif c == 3:
            self.e(f'vmv.s.x v{self.reg(1)}, {r.choice(XREGS)}')
        elif c == 4:
            self.e(f'{r.choice(MASKL)}.mm v{self.reg(1)}, v{self.reg(1)}, v{self.reg(1)}')
        elif c == 5:
            op = r.choice(UNARY)
            if op == 'vid.v':
                self.e(f'vid.v v{self.reg(g)}{self.vm()}')
            elif op.endswith('.m') and op != 'viota.m':
                self.e(f'{op} v{self.reg(1)}, v{self.reg(1)}{self.vm()}')
            elif op == 'viota.m':
                self.e(f'viota.m v{self.reg(g)}, v{self.reg(1)}{self.vm()}')
            else:
                f = int(op[-1])
                self.e(f'{op} v{self.reg(g)}, v{self.reg(max(1, g / f))}{self.vm()}')
        elif c == 6:
            self.e(f'vcompress.vm v{self.reg(g)}, v{self.reg(g)}, v{self.reg(1)}')
        elif c == 7:
            n = r.choice([1, 2, 4, 8])
            self.e(f'vmv{n}r.v v{self.reg(n)}, v{self.reg(n)}')
        elif c == 8:
            k = r.choice(['vmv.v.v', 'vmv.v.x', 'vmv.v.i'])
            src = {'vmv.v.v': f'v{self.reg(g)}', 'vmv.v.x': r.choice(XREGS),
                   'vmv.v.i': str(r.randrange(-16, 16))}[k]
            self.e(f'{k} v{self.reg(g)}, {src}')
        else:
            self.e(f'csrwi vxrm, {r.randrange(4)}')

    # ---- loads and stores
    def addr(self, eew):
        """a0 = somewhere in the middle of the data area, mostly aligned to eew"""
        r = self.r
        off = r.randrange(-1024, 1024)
        if r.random() < 0.93:
            off &= ~(eew // 8 - 1)
        self.e(f'addi a0, s0, {off}')

    def mem(self):
        r = self.r
        eew = r.choice([8, 16, 32]) if r.random() > 0.02 else 64
        st = r.random() < 0.45
        kind = r.choices(['unit', 'stride', 'index', 'seg', 'whole', 'mask', 'ff'],
                         [4, 3, 3, 2, 1, 1, 1])[0]
        emul = max(1, eew / self.sew * self.lmul) if self.sew else 1
        vm = self.vm()
        self.addr(eew)
        if r.random() < 0.06:
            self.vstart = r.randrange(0, 20)
        L = 's' if st else 'l'
        if kind == 'unit':
            self.op(f'v{L}e{eew}.v v{self.reg(emul)}, (a0){vm}')
        elif kind == 'ff' and not st:
            self.op(f'vle{eew}ff.v v{self.reg(emul)}, (a0){vm}')
        elif kind == 'stride':
            s = r.choice([0, eew // 8, -(eew // 8), 2 * eew // 8, r.randrange(-32, 33)])
            self.e(f'li a1, {s}')
            self.op(f'v{L}se{eew}.v v{self.reg(emul)}, (a0), a1{vm}')
        elif kind == 'index':
            # index register groups reloaded from the table (small, mostly aligned offsets)
            ie = eew
            demul = max(1, self.lmul)
            iemul = max(1, ie / self.sew * self.lmul)
            vi = r.choice([8, 16, 24])
            self.e(f'vl8re8.v v{vi}, (s2)')
            o = r.choice(['u', 'o'])
            vd = self.reg(demul)
            self.op(f'v{L}{o}xei{ie}.v v{vd}, (a0), v{vi}{vm}')
        elif kind == 'seg':
            nf = r.randrange(2, 9)
            emul = max(1, eew / self.sew * self.lmul)
            sub = r.choice(['', 's', 'ux', 'ox'])
            vd = self.reg(emul)
            if sub == '':
                ins = f'v{L}seg{nf}e{eew}.v v{vd}, (a0){vm}'
                if not st and r.random() < 0.3:
                    ins = f'vlseg{nf}e{eew}ff.v v{vd}, (a0){vm}'
            elif sub == 's':
                self.e(f'li a1, {r.choice([nf * eew // 8, eew // 8, 0, r.randrange(-64, 64)])}')
                ins = f'v{L}sseg{nf}e{eew}.v v{vd}, (a0), a1{vm}'
            else:
                vi = r.choice([8, 16, 24])
                self.e(f'vl8re8.v v{vi}, (s2)')
                ins = f'v{L}{sub}seg{nf}ei{eew}.v v{self.reg(max(1, self.lmul))}, (a0), v{vi}{vm}'
            self.op(ins)
        elif kind == 'whole':
            n = r.choice([1, 2, 4, 8])
            if st:
                self.op(f'vs{n}r.v v{self.reg(n)}, (a0)')
            else:
                self.op(f'vl{n}re{eew}.v v{self.reg(n)}, (a0)')
        else:
            self.op(f'v{"s" if st else "l"}m.v v{self.reg(1)}, (a0)')

    def body(self, n):
        r = self.r
        self.vset()
        for _ in range(n):
            c = r.random()
            if c < 0.1:
                self.vset()
            elif c < 0.5:
                self.arith()
            elif c < 0.65:
                self.misc()
            elif c < 0.95:
                self.mem()
            else:
                self.e(f'li {r.choice(XREGS)}, {self.xval()}')

    def program(self, n):
        r = self.r
        self.body(n)
        body = '\n'.join(self.out)
        data = ', '.join(f'0x{r.getrandbits(32):08x}' for _ in range(4096))
        # index table: offsets with the top two bytes 0 and the low byte a multiple of 4
        idx = ', '.join(f'0x{(r.randrange(64) * 4) | (r.randrange(16) << 8):08x}' for _ in range(32))
        vinit = ', '.join(f'0x{r.getrandbits(32):08x}' for _ in range(128))
        xinit = '\n'.join(f'    li {x}, {self.xval()}' for x in XREGS)
        return TEMPLATE.format(body=body, data=data, idx=idx, vinit=vinit, xinit=xinit)


TEMPLATE = r'''# generated by tests/vec/vrand.py
    .section .text.init
    .globl _start
_start:
    la t0, trap
    csrw mtvec, t0
    li t0, 0x200            # mstatus.VS = Initial
    csrs mstatus, t0
    la s0, vdata + 8192
    la s1, results
    la s2, idxtab
    la s3, traplog
    la t0, vinit            # every vector register from a random table
    vl8re32.v v0, (t0)
    vl8re32.v v8, (t0)
    vl8re32.v v16, (t0)
    vl8re32.v v24, (t0)
{xinit}
{body}
    # the end: vector registers, CSRs (vill, vtype, vl, vstart, vxsat, vxrm)
    csrw vstart, x0
    la t0, vregs
    vs8r.v v0, (t0)
    addi t0, t0, 512
    vs8r.v v8, (t0)
    addi t0, t0, 512
    vs8r.v v16, (t0)
    addi t0, t0, 512
    vs8r.v v24, (t0)
    la t0, vcsrs
    csrr t1, vtype
    sw t1, 0(t0)
    csrr t1, vl
    sw t1, 4(t0)
    csrr t1, vstart
    sw t1, 8(t0)
    csrr t1, vcsr
    sw t1, 12(t0)
    csrr t1, vlenb
    sw t1, 16(t0)
    fence.i                 # (tb_sys: cleans the data cache)
    li t0, 1
    la t1, tohost
    sw t0, 0(t1)
1:  j 1b

    # trap handler: log mcause, mtval, vstart, mepc; clear vstart; skip the instruction
    .align 4
trap:
    csrr t5, mcause
    sw t5, 0(s3)
    csrr t5, mtval
    sw t5, 4(s3)
    csrr t5, vstart
    sw t5, 8(s3)
    csrr t5, mepc
    sw t5, 12(s3)
    addi s3, s3, 16
    la t6, traplog_end
    bltu s3, t6, 2f
    addi s3, s3, -16
2:  csrw vstart, x0
    addi t5, t5, 4
    csrw mepc, t5
    mret

    .section .tohost, "aw", @progbits
    .align 6
    .globl tohost
tohost: .dword 0
    .align 6
    .globl fromhost
fromhost: .dword 0

    .data
    .align 6
idxtab: .word {idx}
vinit: .word {vinit}
    .align 6
    .globl begin_signature
begin_signature:
vdata: .word {data}
results: .zero 1024
traplog: .zero 1024
traplog_end:
vregs: .zero 2048
vcsrs: .zero 32
    .globl end_signature
end_signature:
'''


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('seed', type=int)
    ap.add_argument('out')
    ap.add_argument('--n', type=int, default=300)
    a = ap.parse_args()
    g = Gen(a.seed)
    open(a.out, 'w').write(g.program(a.n))


if __name__ == '__main__':
    main()
