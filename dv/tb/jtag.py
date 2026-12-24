"""A JTAG debugger for the cocotb testbench: drives rv32i_tb_top's jtag_* pins the way an
adapter would (rv32i_dtm samples them with clk), and speaks the RISC-V debug spec 0.13 DMI on
top, like OpenOCD does. DebugTest uses it to halt, step and poke random programs.
"""
from cocotb.triggers import ClockCycles

# DTM
IR_DTMCS, IR_DMI = 0x10, 0x11
ABITS = 7
# DM registers
DATA0, DMCONTROL, DMSTATUS, ABSTRACTCS, COMMAND = 0x04, 0x10, 0x11, 0x16, 0x17
SBCS, SBADDRESS0, SBDATA0 = 0x38, 0x39, 0x3C
# CSRs
DCSR, DPC = 0x7B0, 0x7B1


class DebugError(Exception):
    pass


class Jtag:
    def __init__(self, dut, hold=4):
        self.dut = dut
        self.hold = hold            # clocks each pin state is held: TCK = clk / (2 * hold)

    async def _pins(self, tck, tms, tdi):
        d = self.dut
        d.jtag_tck.value = tck
        d.jtag_tms.value = tms
        d.jtag_tdi.value = tdi
        await ClockCycles(d.clk, self.hold)

    async def clock(self, tms, tdi=0):
        """One TCK cycle. Returns TDO as it was before the rising edge."""
        await self._pins(0, tms, tdi)
        tdo = int(self.dut.jtag_tdo.value)
        await self._pins(1, tms, tdi)
        return tdo

    async def reset(self):
        for _ in range(6):
            await self.clock(1)
        await self.clock(0)                         # Run-Test/Idle

    async def _shift(self, value, n):
        out = 0
        for i in range(n):
            out |= await self.clock(1 if i == n - 1 else 0, (value >> i) & 1) << i
        await self.clock(1)                         # Exit1 -> Update
        await self.clock(0)                         # -> Run-Test/Idle
        return out

    async def ir(self, v):
        for tms in (1, 1, 0, 0):                    # Select-DR, Select-IR, Capture-IR, Shift-IR
            await self.clock(tms)
        return await self._shift(v, 5)

    async def dr(self, v, n):
        for tms in (1, 0, 0):                       # Select-DR, Capture-DR, Shift-DR
            await self.clock(tms)
        return await self._shift(v, n)


class Debugger:
    """DMI accesses and the debug operations built from them."""

    def __init__(self, dut, hold=4):
        self.j = Jtag(dut, hold)
        self.dut = dut

    async def attach(self):
        await self.j.reset()
        await self.j.ir(IR_DTMCS)
        dtmcs = await self.j.dr(0, 32)
        if dtmcs & 0xF != 1 or (dtmcs >> 4) & 0x3F != ABITS:
            raise DebugError(f"dtmcs {dtmcs:#x}: not a 0.13 DTM with abits {ABITS}")
        await self.j.ir(IR_DMI)
        await self.write(DMCONTROL, 0)
        await self.write(DMCONTROL, 1)              # dmactive

    async def _dmi(self, op, addr, data):
        v = (addr << 34) | ((data & 0xFFFFFFFF) << 2) | op
        r = await self.j.dr(v, ABITS + 34)
        return (r >> 2) & 0xFFFFFFFF, r & 3

    async def read(self, addr):
        await self._dmi(1, addr, 0)
        data, st = await self._dmi(0, 0, 0)
        if st:
            raise DebugError(f"dmi read {addr:#x}: status {st}")
        return data

    async def write(self, addr, data):
        await self._dmi(2, addr, data)
        _, st = await self._dmi(0, 0, 0)
        if st:
            raise DebugError(f"dmi write {addr:#x}: status {st}")

    # ---- run control
    async def status(self):
        return await self.read(DMSTATUS)

    async def wait(self, bit, what, tries=200):
        for _ in range(tries):
            s = await self.status()
            if s >> bit & 1:
                return s
        raise DebugError(f"timed out waiting for {what} (dmstatus {s:#x})")

    async def halt(self):
        await self.write(DMCONTROL, (1 << 31) | 1)
        await self.wait(9, "allhalted")
        await self.write(DMCONTROL, 1)

    async def resume(self):
        await self.write(DMCONTROL, (1 << 30) | 1)
        await self.wait(17, "allresumeack")
        await self.write(DMCONTROL, 1)

    # ---- abstract commands (Access Register, 32-bit)
    async def _cmd(self, regno, write):
        await self.write(COMMAND, (2 << 20) | (1 << 17) | (int(write) << 16) | regno)
        cs = await self.read(ABSTRACTCS)
        if cs >> 12 & 1:
            raise DebugError("abstract command still busy")
        err = cs >> 8 & 7
        if err:
            await self.write(ABSTRACTCS, 7 << 8)
        return err

    async def reg_read(self, regno):
        err = await self._cmd(regno, False)
        if err:
            raise DebugError(f"read regno {regno:#x}: cmderr {err}")
        return await self.read(DATA0)

    async def reg_write(self, regno, v):
        await self.write(DATA0, v)
        err = await self._cmd(regno, True)
        if err:
            raise DebugError(f"write regno {regno:#x}: cmderr {err}")

    async def try_reg(self, regno, write=False, v=0):
        """cmderr of the access (0 = done), clearing it."""
        if write:
            await self.write(DATA0, v)
        return await self._cmd(regno, write)

    gpr_read = lambda self, r: self.reg_read(0x1000 + r)
    gpr_write = lambda self, r, v: self.reg_write(0x1000 + r, v)

    # ---- system bus
    async def mem_read(self, addr, size=2):
        await self.write(SBCS, (1 << 20) | (size << 17))        # sbreadonaddr
        await self.write(SBADDRESS0, addr)
        return await self._sb_done(await self.read(SBDATA0), "read", addr)

    async def mem_write(self, addr, v, size=2):
        await self.write(SBCS, size << 17)
        await self.write(SBADDRESS0, addr)
        await self.write(SBDATA0, v)
        await self._sb_done(0, "write", addr)

    async def _sb_done(self, v, what, addr):
        cs = await self.read(SBCS)
        if cs >> 21 & 1:
            raise DebugError(f"sb {what} {addr:#x}: still busy")
        if cs >> 22 & 1 or cs >> 12 & 7:
            await self.write(SBCS, (1 << 22) | (7 << 12))
            raise DebugError(f"sb {what} {addr:#x}: sbcs {cs:#x}")
        return v
