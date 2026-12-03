#!/usr/bin/env python3
#
#   Copyright (C) 2026  b43-tools contributors
#
#   This program is free software; you can redistribute it and/or modify
#   it under the terms of the GNU General Public License version 2
#   as published by the Free Software Foundation.
#
#   This program is distributed in the hope that it will be useful,
#   but WITHOUT ANY WARRANTY; without even the implied warranty of
#   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
#   GNU General Public License for more details.
"""A virtual D11 chip: the PSM running the real ucode and the hardware around
it, shared by host and ucode. It knows a core revision only through its
core.py profile, PHY and radio only as devices (RegisterFile, devices.py)
with what the board gives them: the PHY version word, the radio's identity
registers, and the way to them only as the profile's protocols (buses.py).

Host MMIO, as b43 uses it (radio_read_flag, the bit the driver sets in the
radio's address to read it, 0x200 on the LCN and LCN40 radios, is not part
of the address):
  0x160/0x164/0x166  object window. Control word routing << 16 | offset in
                     32-bit cells; 32-bit data access moves a cell, 16-bit
                     ones its low half (0x164) or high half (0x166); AUTOINC
                     steps after an access that ends a cell. Spaces: UCODE
                     (decoded when the PSM starts), SHARED, SCRATCH (r0..r63),
                     HW, RCMTA.
  0x3FC/0x3FE        PHY address/data: the device the ucode reaches.
  0x3F6/0x3FA/0x3F8  radio address/data/data high; 0x3D8/0x3DA from corerev 24.
  0x3E0              PHY_VER, the board's word.
  0x130/0x134        template RAM address/data, 4 bytes a write. The ucode
                     reaches it through the profile's template bus, or
                     before corerev 40 through the TX engine (txe.py).
  0x120              MACCONTROL: PSM_RUN runs the PSM, PSM_JMP_0 restarts it
                     at 0; its high half is SPR 0x041.
  0x124/0x128/0x12C  MACCMD, GEN_IRQ_REASON (write 1 to clear), IRQ mask:
                     SPR 0x047, 0x042/0x043, 0x044/0x045. The ucode clears
                     MACCMD bits and raises IRQ bits by writing them.
  0x180/0x184        TSF; 0x188/0x18C beacon interval (us << 6) and first TBTT.
  0x400 + 2n         SPR n; the profile's host_regs act on host accesses.
  0x170/0x174        XMITSTAT_0/1: the TX status the ucode reported (txe.py),
                     a read of 0x174 taking it off the queue; 0 with none.
With dma, the DMA engines (dma.py) at 0x200..0x2FF and the FIFOs' interrupt
registers from 0x20 move frames between the host's rings, in the memory of
set_host()'s host, and the TX FIFOs, and the ucode's pushes (rxe.py) to the
receive ring of FIFO 0; GEN_IRQ_REASON then reads bit 15
(DMAINT) while a FIFO's interrupt is pending, and bit 29 (TFS) while a TX
status is queued.
Any other register reads back what was written; reads of it are counted.
models() tells the registers the chip answers on its own from those it only
reads back, for a board that has something better for them (board.py).

Initvals go through the MMIO when the ucode first raises MAC_SUSPENDED after
PSM_RUN, as brcms_b_coreinit writes them.

The ucode reaches the profile's buses, a transaction taking bus_latency
instructions (0: it completes after the one that issued it).
Conditions: COND_TRUE, the profile's macctl_conds from MACCONTROL (enabled,
INFRA, AP), condition register
4 (0x40..0x4F) from SPR_BRC, 5 (0x50..0x5F) from SPR_PSM_COND; with a TX
engine (IFS, START, DONE in instructions) COND_TX_NOW after bit 0 of
SPR_TXE0_CTL, COND_TX_POWER and COND_TX_DONE after the profile's tx_go, the TX
errors of txe.py in place of COND_TX_DONE; with the TSF running
COND_TX_TBTTEXPIRE at each TBTT; the receive conditions of the frames given
to rx_frame() (rxe.py). Each is held until the ucode's EOI,
but those rxe.py holds for as long as their cause lasts; every other
condition is false. The TX and RX engines are models, not known semantics.

nap stops the PSM, unless an event was raised since the ucode last tested it
(the main loop tests the events in turn and naps at its end, so one raised
during the pass would otherwise wait for the next wake-up), until a
condition not raised when it stopped, a host write,
a TX engine condition on its way, the expiry of a TSF general-purpose timer
(GPT0..2: STAT bit 15 arms it for CNT ticks, or VAL if CNT is zero, at 8 MHz
with bit 14 else 88 MHz; CNT reads as the ticks left), or SPR_MAC_MAX_NAP
read in microseconds. Other wake-ups of the hardware are not known; nap_us
caps the nap in their place (vchipd: 100 us; the stock driver sees
MAC_SUSPENDED within about 20 us of a MAC disable on vd625).

With mhz F the TSF advances one microsecond every F instructions (a model).
Each host access lets access_us pass first, so that the ucode runs between
them as on the chip, where an access over the bus takes about that long.
event(text), if given, sees each DMA descriptor (dma.py) and each frame the
TX engine hands to the PHY: "AIR fifo bytes".
settle() runs the PSM until idle: back at a (pc, call stack, carry, raised
conditions) with no net change and no read since of the TSF or of a device
waiting on a timer. wait() and advance()
let time pass, the clock jumping to the next TBTT while the ucode is idle;
advance() does not run an idle PSM again until the host writes.
"""

import struct

import buses
import dma
import psmlib
import rxe
import txe

MACCTL, MACCMD, IRQ_REASON, IRQ_MASK = 0x120, 0x124, 0x128, 0x12C
MACCTL_PSM_RUN, MACCTL_PSM_JMP0 = 0x2, 0x4
IHR_BASE = 0x400
SPR_MAX_NAP, SPR_MAC_CTLHI, SPR_IRQ_LO, SPR_IRQ_HI = 0x040, 0x041, 0x042, 0x043
SPR_IRQMASK_LO, SPR_IRQMASK_HI, SPR_MAC_CMD = 0x044, 0x045, 0x047
MMIO_PHY_VER = 0x3E0
COND_TX_NOW, COND_TX_POWER, COND_TX_DONE = 0x20, 0x21, 0x22
CONDREG_BRC = 0x40              # condition register 4 mirrors SPR_BRC
CONDREG_PSM = 0x50              # condition register 5 mirrors SPR_PSM_COND
SPR_BRC, SPR_TXE0_CTL = 0x048, 0x080
SPR_PSM_COND = 0x06C            # spr.inc: "PSM external condition bits"
SPR_TSF_WORD0 = 0x119           # SPR_TSF_WORD0..3, MMIO 0x632..0x638
TSF_SPRS = range(SPR_TSF_WORD0, SPR_TSF_WORD0 + 4)
TSF_TIMERLOW, TSF_TIMERHIGH = 0x180, 0x184
TSF_CFPREP, TSF_CFPSTART, CFPREP_CBI_SHIFT = 0x188, 0x18C, 6
COND_TBTT = 0x2C                # OpenFWWF's COND_TX_TBTTEXPIRE
# TSF general-purpose timers: STAT, CNT lo/hi, VAL lo/hi (spr.inc's
# SPR_TSF_GPTn_*). STAT bit 15 enables, bit 14 picks an 8 MHz base over 88 MHz.
GPTS = ((0x123, 0x125, 0x127, 0x129, 0x12B),
        (0x124, 0x126, 0x128, 0x12A, 0x12C),
        (0x133, 0x134, 0x135, 0x136, 0x137))
GPT_STAT = {g[0]: i for i, g in enumerate(GPTS)}
GPT_CNT = {s: i for i, g in enumerate(GPTS) for s in g[1:3]}
GPT_EN, GPT_8MHZ = 0x8000, 0x4000
# Corerev 40+ beacons. A station hears only the primary 20 MHz channel: a
# beacon sent on another sub-band of the block reaches none (b43-next#43).
SPR_TX_SEND40, TX_BEACON40 = 0x320, 0x8000  # (a queued frame is 0x8001)
SPR_TX_PHYCTL1 = 0x08A          # the PHY control word 1 in use: sub-band in bits 2:0
SHM_CHANSPEC = 0xA0 // 2        # B43_SHM_SH_CHAN, the primary's sub-band in bits 10:8
IRQ_MAC_SUSPENDED = 0x0001
IRQ_DMAINT, IRQ_TFS = 1 << 15, 1 << 29
XMITSTAT_0, XMITSTAT_1 = 0x170, 0x174
XMITSTAT = (XMITSTAT_0, XMITSTAT_1)
HOSTF_WORDS = (0x05E >> 1, 0x060 >> 1, 0x062 >> 1, 0x078 >> 1, 0x0D4 >> 1)
OBJADDR, OBJDATA, OBJDATA_HI = 0x160, 0x164, 0x166
OBJ_UCODE, OBJ_SHARED, OBJ_SCRATCH, OBJ_HW, OBJ_RCMTA = range(5)
OBJ_AUTOINC_W, OBJ_AUTOINC_R = 0x01000000, 0x02000000
RAM_CONTROL, RAM_DATA = 0x130, 0x134
RADIO24_CONTROL, RADIO24_DATA = 0x3D8, 0x3DA
RADIO_CONTROL, RADIO_DATA_HIGH, RADIO_DATA_LOW = 0x3F6, 0x3F8, 0x3FA
PHY_CONTROL, PHY_DATA = 0x3FC, 0x3FE
MODELLED = {OBJADDR, OBJDATA, OBJDATA_HI, MACCTL, MACCMD, IRQ_REASON, IRQ_MASK,
            RAM_CONTROL, MMIO_PHY_VER, PHY_CONTROL, PHY_DATA, RADIO_CONTROL,
            RADIO24_CONTROL, RADIO_DATA_LOW, RADIO24_DATA, RADIO_DATA_HIGH}
SCRATCH_REGS = 64

B43_IV_OFFSET_MASK, B43_IV_32BIT = 0x7FFF, 0x8000


def load_inits(path):
    """A d11init blob: big-endian {u16 addr, u16 size, u32 value} records
    up to the 0xFFFF terminator (brcms_c_write_inits); or a b43 initvals .fw,
    big-endian {u16 offset|32BIT, u16 or u32 value} records after the header
    (b43_write_initvals). Both as (addr, size, value)."""
    data = open(path, "rb").read()
    iv = psmlib.strip_fw_header(data, 'i')
    if iv is not None:
        return load_b43_inits(iv)
    inits = []
    for off in range(0, len(data) - 7, 8):
        addr, size, value = struct.unpack_from(">HHI", data, off)
        if addr == 0xFFFF:
            break
        inits.append((addr, size, value))
    return inits


def load_b43_inits(data):
    inits, off = [], 0
    while off + 4 <= len(data):
        offset_size = struct.unpack_from(">H", data, off)[0]
        addr = offset_size & B43_IV_OFFSET_MASK
        if offset_size & B43_IV_32BIT:
            inits.append((addr, 4, struct.unpack_from(">I", data, off + 2)[0]))
            off += 6
        else:
            inits.append((addr, 2, struct.unpack_from(">H", data, off + 2)[0]))
            off += 4
    return inits


class RegisterFile:
    """A device behind a bus that holds what was written and reads 0 where
    nothing was. The interface the chip expects of every device:

      read(addr) / write(addr, value)   a transaction, from host or ucode
      known(addr)                       whether anyone set the register
      seed(addr, value)                 set it unless someone already did
      observe(addr, value)              the value a real device returned
      latch(addr, bits=0)               set bits the hardware holds until a
                                        write of 1 clears them; the bits held,
                                        or None where none are
      snapshot()                        a comparable copy of the state

    A model of a PHY or a radio extends it with what its registers do."""

    def __init__(self, name, initial=None, bits=16):
        self.name = name
        self.regs = dict(initial or {})
        self.mask = (1 << bits) - 1

    def read(self, addr):
        return self.regs.get(addr, 0)

    def write(self, addr, value):
        self.regs[addr] = value & self.mask

    def known(self, addr):
        return addr in self.regs

    def seed(self, addr, value):
        self.regs.setdefault(addr, value & self.mask)

    def observe(self, addr, value):
        self.regs[addr] = value & self.mask

    def latch(self, addr, bits=0):
        return None

    def waiting(self):
        """Whether a read could return something else later with no write."""
        return False

    def next_change(self):
        """When, in microseconds, a read could next return something else."""
        return None

    def snapshot(self):
        return dict(self.regs)


def host_read(dev, addr):
    """A host read of a device: its host_read() where it has one, which may
    answer from what it knows of the board, else its read()."""
    return dev.host_read(addr) if hasattr(dev, "host_read") else dev.read(addr)


class Recorder:
    """Events of the chip, for an observer."""

    def step(self, pc, ins, ext_flags):
        pass

    def unset_spr_read(self, spr, pc):
        pass

    def store(self, loc, old, new):
        pass

    def bus(self, name, kind, addr, value, source):
        pass

    def tbtt(self, tsf):
        pass

    def tx_condition(self, sel):
        pass


class Chip:
    def __init__(self, prog, hw, devices=None, inits=None, tx=None, mhz=None,
                 recorder=None, phy_version=None, skip_time_waits=False, nap_us=None,
                 bus_latency=0, access_us=0, dma_fifos=0, event=None, radio_read_flag=0):
        self.prog = prog
        self.hw = hw
        self.devices = {name: RegisterFile(name) for name in
                        ["phy", "radio"] + [bus.name for bus in hw.buses]}
        self.devices["template"] = RegisterFile("template", bits=32)    # cells by byte offset
        self.devices.update(devices or {})
        for dev in self.devices.values():
            dev.now = self.us
        self.radio = self.devices["radio"]
        self.phy = self.devices["phy"]
        self.template = self.devices["template"]
        if hw.four_wire:
            self.phy = buses.FourWireBus(hw.four_wire, self.phy, self.radio)
        reach = dict(self.devices, phy=self.phy)
        self.buses = [buses.SprBus(bus, reach[bus.name], bus_latency) for bus in hw.buses]
        self.bus_busy = False           # a transaction still running
        self.phy_version = phy_version
        if phy_version is not None:
            self.phy.seed(0, phy_version)
        self.recorder = recorder or Recorder()
        self.recording = type(self.recorder) is not Recorder
        self.m = hw.isa.PSM(prog)
        self.m.stall_threshold = float("inf")
        self.m.observer = self.observe
        self.m.on_eoi = self.eoi
        self.tx = tx                    # (ifs, start, done) or None
        self.events = set()             # raised conditions held until EOI
        self.beacons = []               # corerev 40+: (clock, sub-band, the primary's)
        self.pending = []               # (step, condition) still to raise
        self.mhz = mhz                  # instructions per TSF microsecond
        self.clock = 0                  # time, in PSM instructions
        self.tsf_base, self.tsf_clock = 0, 0
        self.tbtt_us, self.next_tbtt = 0, None
        self.clock_read_at = -1         # step of the last ucode read of something timed
        self.tsf_read_at = -1           # step of the last ucode read of the TSF
        self.inits = inits or []
        self.inits_state = "wait" if self.inits else "none"   # wait, due, done
        self.running = False
        self.macctl = 0
        self.objaddr = 0                # SHM_CONTROL
        self.ucode = []                 # program memory, 32-bit cells
        self.ucode_dirty = False
        self.obj_hw, self.obj_rcmta = {}, {}
        self.ram_control = 0
        self.phy_addr = self.radio_addr = 0
        self.mmio = {}                  # registers without a meaning here
        self.unmodelled = {}            # offset -> reads of them
        self.quiet = False              # idle, and no host write since
        self.napping = False            # stopped on nap
        self.nap_events = frozenset()   # conditions raised when it stopped
        self.nap_until = None           # clock at which SPR_MAC_MAX_NAP runs out
        self.nap_us = nap_us            # longest nap, standing in for unknown wake-ups
        self.gpt_due = [None] * len(GPTS)   # clock at which each armed timer expires
        self.gpt_rate = [8] * len(GPTS)     # its ticks per microsecond
        self.skip_time_waits = skip_time_waits
        self.watched = {bus.addr_spr for bus in hw.buses} | {hs.spr for hs in hw.handshakes}
        self.hw_dirty = False           # a watched SPR was written
        self.prog_info = None
        self.host_regs = {hr.spr: hr for hr in hw.host_regs}
        self.host_spr = set()           # SPRs the host has written
        self.host_epoch = 0             # bumped by host writes made during a run
        self.stopped = None             # exception that stopped the PSM
        self.steps = 0
        self.changes = []               # (loc, old) of state changes in this settle
        self.state_hash = 0             # xor of hash((loc, value)) over ucode writes
        self.flags_key = None
        self.raised_at = {}             # event -> step it was first seen raised
        self.tested_at = {}             # selector -> step of its last jext/jnext
        self.rxe = rxe.RxEngine(self)
        if hw.corerev < 40:
            self.txe = txe.TxEngine(self)
            self.watched |= set(txe.WATCHED)
        else:
            self.txe = txe.TxEngine40(self)
            self.watched |= set(txe.WATCHED40)
        self.watched |= {rxe.SPR_RXE_FIFOCTL1, rxe.SPR_RXE_LOOKUP40, rxe.SPR_RXE_MARK}
        self.crypto = None              # crypto.CryptoEngine, opt-in: enable_crypto()
        self.access_us = access_us
        self.event = event
        self.radio_read_flag = radio_read_flag
        self.dma = dma.Dma(None, dma_fifos, self.txe.tx_frame, self.dma_descriptor) \
            if dma_fifos else None
        self.reported = 0               # frames of txe.sent given to event
        self.delivered = 0              # pushes of rxe.fifo given to the DMA

    def set_host(self, host):
        """The memory the DMA engines reach: host.read(addr, n),
        host.write(addr, data)."""
        if self.dma is not None:
            self.dma.host = host

    def dma_descriptor(self, fifo, rx, index, ctrl1, ctrl2, data):
        if self.event:
            self.event(f"DMA {'rx' if rx else 'tx'} {fifo} {index} {ctrl1:08x} "
                       f"{ctrl2:08x} {data.hex() or '-'}")

    def dma_service(self):
        """The frames sent to event, the ucode's pushes to the RX DMA."""
        sent = self.txe.sent
        while self.reported < len(sent):
            fifo, data = sent[self.reported][1:3]
            self.reported += 1
            if self.event:
                self.event(f"AIR {fifo} {bytes(data).hex() or '-'}")
        pushed = self.rxe.fifo
        while self.dma is not None and self.delivered < len(pushed):
            p = pushed[self.delivered]
            self.delivered += 1
            self.dma.rx_frame(0, p.rxhdr + bytes(2 if p.pad else 0) + p.data)

    def hw_irq(self):
        """The GEN_IRQ_REASON bits the hardware outside the ucode holds."""
        if self.dma is None:
            return 0
        return (IRQ_DMAINT if self.dma.pending() else 0) | \
            (IRQ_TFS if self.txe.status else 0)

    def irq(self):
        """GEN_IRQ_REASON & IRQ_MASK: the interrupt line is up while not 0."""
        spr = self.m.spr
        return self.irq_reason() & \
            (spr.get(SPR_IRQMASK_LO, 0) | spr.get(SPR_IRQMASK_HI, 0) << 16)

    def report(self, out):
        w = out.write
        w(f"corerev {self.hw.corerev}, {self.hw.isa.NAME}, {len(self.prog)} instructions uploaded\n")
        w(f"PSM {'stopped: ' + self.stopped if self.stopped else 'running' if self.running else 'halted'}, "
          f"pc {self.m.pc:#06x}, {self.steps} steps, TSF {self.tsf() if self.mhz else 0} us"
          f"{', napping' if self.napping else ''}\n")
        w(f"UCODEREV {self.m.shm[0]:#06x} PATCH {self.m.shm[1]:#06x}\n")
        w(f"MACCONTROL {self.macctl:#010x}, GEN_IRQ_REASON {self.irq_reason():#010x}, "
          f"TX frames queued {sum(len(q) for q in self.txe.fifos)}, sent {len(self.txe.sent)}, "
          f"statuses queued {len(self.txe.status)}\n")
        if self.dma is not None:
            w(f"RX frames dropped for want of a buffer {self.dma.dropped}\n")
        w("MMIO registers read without a model (offset: reads):\n")
        for off, n in sorted(self.unmodelled.items()):
            w(f"  {off:#06x}: {n}\n")

    def irq_reason(self):
        """GEN_IRQ_REASON, the ucode's bits and the hardware's."""
        spr = self.m.spr
        return spr.get(SPR_IRQ_LO, 0) | spr.get(SPR_IRQ_HI, 0) << 16 | self.hw_irq()

    def observed(self, off, bits, val):
        """What the host read, where the board changed it: the devices behind
        the data ports hold it."""
        if off == PHY_DATA:
            self.phy.observe(self.phy_addr, val)
        elif off in (RADIO_DATA_LOW, RADIO24_DATA):
            self.radio.observe(self.radio_addr & ~self.radio_read_flag, val)

    def models(self, off, bits):
        """Whether the chip answers a read of off on its own, rather than
        reading back what was written: the registers it has a meaning for
        and the SPRs that have a value."""
        if off in MODELLED or (self.dma is not None and (self.dma.handles(off) or
                                                         off in XMITSTAT)):
            return True
        if self.mhz and off in (TSF_TIMERLOW, TSF_TIMERHIGH):
            return True
        if off >= IHR_BASE:
            n = (off - IHR_BASE) >> 1
            sprs = (n, n + 1)[:2 if bits == 32 else 1]
            return all(k in self.m.spr or (self.mhz and k in TSF_SPRS) for k in sprs)
        return False

    def enable_crypto(self, pad_rule=None):
        """The corerev 40+ RX crypto engine model (crypto.py): CCMP frames
        the ucode starts the engine on reach the host decrypted."""
        import crypto
        self.crypto = crypto.CryptoEngine(self, pad_rule)
        self.watched |= self.crypto.watched
        return self.crypto

    def spr_write(self, n, val):
        self.m.spr[n] = val & 0xFFFF
        self.host_spr.add(n)
        if n in self.watched:
            self.hw_dirty = True

    def xmtfifo_bank(self, k, part):
        """XMTFIFODEF and XMTFIFODEF1 per FIFO, selected by XMTFIFOCMD bits 8-10
        (ucode33_lcn40 mmio-attach reads back each FIFO's own definition)."""
        bank = self.__dict__.setdefault('_fifodef', {})
        sel = (self.m.spr.get(0x0A0, 0) >> 8) & 7
        if k in (0x090, 0x096):
            bank[(k, sel)] = part & 0xFFFF
        elif k == 0x0A0:
            for r in (0x090, 0x096):
                if (r, sel) in bank:
                    self.spr_write(r, bank[(r, sel)])

    def host_reg_write(self, off, val, bits):
        """The effect of a host MMIO write on the MAC registers, the TSF and
        the IHR; bits is 16 or 32."""
        self.poke()
        if self.mhz and off == TSF_CFPREP:
            self.tbtt_us = (val & 0xFFFFFFFF) >> CFPREP_CBI_SHIFT
            self.tbtt_align()
        elif self.mhz and off == TSF_CFPSTART:
            self.next_tbtt = val & 0xFFFFFFFF
            self.tbtt_align()
        elif self.mhz and off in (TSF_TIMERLOW, TSF_TIMERHIGH):
            shift = 0 if off == TSF_TIMERLOW else 32
            self.tsf_set(self.tsf() & ~(0xFFFFFFFF << shift) | (val & 0xFFFFFFFF) << shift)
        elif off >= IHR_BASE:
            n = (off - IHR_BASE) >> 1
            for k, part in ((n, val), (n + 1, val >> 16))[:2 if bits == 32 else 1]:
                if self.mhz and k in TSF_SPRS:
                    self.tsf_set_word(k - SPR_TSF_WORD0, part)
                    self.host_spr.add(k)
                else:
                    hr = self.host_regs.get(k)
                    self.spr_write(k, hr.after_write(part) if hr else part)
                    self.xmtfifo_bank(k, part)
        elif off == MACCMD:
            self.spr_write(SPR_MAC_CMD, val)
        elif off == IRQ_REASON:
            for n, part in ((SPR_IRQ_LO, val), (SPR_IRQ_HI, val >> 16)):
                self.m.spr[n] = self.m.spr.get(n, 0) & ~part & 0xFFFF
                self.host_spr.add(n)
        elif off == IRQ_MASK:
            self.spr_write(SPR_IRQMASK_LO, val)
            self.spr_write(SPR_IRQMASK_HI, val >> 16)

    def host_reg_observed(self, off, val):
        """A value the host read from MMIO in a capture."""
        if off == MMIO_PHY_VER:
            if self.phy_version is None:
                self.phy_version = val & 0xFFFF
            self.phy.seed(0, val)

    def host_macctl_write(self, val, mask=None):
        self.poke()
        if mask is not None:
            val = (self.macctl & ~mask) | val
        self.macctl = val
        self.spr_write(SPR_MAC_CTLHI, val >> 16)
        if self.ucode_dirty and val & (MACCTL_PSM_RUN | MACCTL_PSM_JMP0):
            self.load_ucode()
        if val & MACCTL_PSM_JMP0:
            self.m.pc = 0
            self.m.call_stack.clear()
        self.running = bool(val & MACCTL_PSM_RUN) and self.stopped is None

    def host_maccmd_write(self, val):
        self.poke()
        self.spr_write(SPR_MAC_CMD, val)

    def host_shm_write(self, word, val, words=1):
        self.poke()
        shm = self.m.shm
        shm[word & (len(shm) - 1)] = val & 0xFFFF
        if words == 2:
            shm[(word + 1) & (len(shm) - 1)] = val >> 16

    def host_shm_read(self, word):
        return self.m.shm[word & (len(self.m.shm) - 1)]

    def host_hostflags(self, index, val, mask):
        self.poke()
        w = HOSTF_WORDS[index]
        self.m.shm[w] = (self.m.shm[w] & ~mask) | (val & mask)

    def host_phy_write(self, addr, val):
        self.poke()
        self.phy.write(addr, val)

    def write_inits(self):
        for addr, size, value in self.inits:
            self.mmio_write(addr, value, 32 if size == 4 else 16)
        self.inits_state = "done"
        self.host_epoch += 1

    def poke(self):
        """A host write: the PSM may have something new to look at."""
        self.quiet = False
        self.napping = False

    def mmio_write(self, off, val, bits):
        """A host write to the D11 core's registers."""
        if self.access_us:
            self.advance(self.access_us)
        self.poke()
        if self.dma is not None and self.dma.handles(off):
            self.dma.write(off, val)
            self.dma_service()
        elif off == OBJADDR:
            self.objaddr = val & 0xFFFFFFFF
        elif off in (OBJDATA, OBJDATA_HI):
            self.obj_access(off, bits, val)
        elif off == MACCTL:
            self.host_macctl_write(val)
        elif off == RAM_CONTROL:
            self.ram_control = val & 0xFFFFFFFF
        elif off == RAM_DATA:
            self.template.write(self.ram_control & ~3, val)
            self.ram_control = (self.ram_control + 4) & 0xFFFFFFFF
        elif off == PHY_CONTROL:
            self.phy_addr = val & 0xFFFF
            if bits == 32:
                self.phy.write(self.phy_addr, (val >> 16) & 0xFFFF)
        elif off == PHY_DATA:
            self.phy.write(self.phy_addr, val)
        elif off in (RADIO_CONTROL, RADIO24_CONTROL):
            self.radio_addr = val & 0xFFFF
        elif off in (RADIO_DATA_LOW, RADIO24_DATA):
            self.radio.write(self.radio_addr, val)
        elif off == IRQ_REASON:
            self.host_reg_write(off, val & ~self.hw_irq(), bits)
        elif off in (MACCMD, IRQ_MASK, TSF_CFPREP, TSF_CFPSTART,
                     TSF_TIMERLOW, TSF_TIMERHIGH) or off >= IHR_BASE:
            self.host_reg_write(off, val, bits)
        else:
            self.mmio[off] = val & (0xFFFFFFFF if bits == 32 else 0xFFFF)

    def mmio_read(self, off, bits):
        """A host read of the D11 core's registers."""
        if self.access_us:
            self.advance(self.access_us)
        spr = self.m.spr
        if self.dma is not None:
            if self.dma.handles(off):
                return self.dma.read(off)
            if off == XMITSTAT_0:
                return self.txe.status[0].words[0] if self.txe.status else 0
            if off == XMITSTAT_1:
                st = self.txe.pop_status()
                return st.words[1] if st else 0
        if off == OBJADDR:
            return self.objaddr
        if off in (OBJDATA, OBJDATA_HI):
            return self.obj_access(off, bits)
        if off == MACCTL:
            return self.macctl
        if off == MACCMD:
            return spr.get(SPR_MAC_CMD, 0)
        if off == IRQ_REASON:
            return self.irq_reason()
        if off == IRQ_MASK:
            return spr.get(SPR_IRQMASK_LO, 0) | spr.get(SPR_IRQMASK_HI, 0) << 16
        if off == RAM_CONTROL:
            return self.ram_control
        if off == MMIO_PHY_VER:
            return self.phy_version or 0
        if off == PHY_CONTROL:
            return self.phy_addr
        if off == PHY_DATA:
            return host_read(self.phy, self.phy_addr)
        if off in (RADIO_CONTROL, RADIO24_CONTROL):
            return self.radio_addr
        if off in (RADIO_DATA_LOW, RADIO24_DATA):
            return host_read(self.radio, self.radio_addr & ~self.radio_read_flag) & 0xFFFF
        if off == RADIO_DATA_HIGH:
            return host_read(self.radio, self.radio_addr & ~self.radio_read_flag) >> 16 & 0xFFFF
        if self.mhz and off in (TSF_TIMERLOW, TSF_TIMERHIGH):
            return self.tsf() >> (0 if off == TSF_TIMERLOW else 32) & 0xFFFFFFFF
        if off >= IHR_BASE:
            n = (off - IHR_BASE) >> 1
            if self.mhz and (n in TSF_SPRS or n + 1 in TSF_SPRS):
                self.tsf_publish()
            val = spr.get(n, 0)
            if bits == 32:
                val |= spr.get(n + 1, 0) << 16
            for k in (n, n + 1)[:2 if bits == 32 else 1]:
                hr = self.host_regs.get(k)
                if hr:
                    spr[k] = hr.after_read(spr.get(k, 0))
            return val
        self.unmodelled[off] = self.unmodelled.get(off, 0) + 1
        return self.mmio.get(off, 0)

    def obj_access(self, port, bits, val=None):
        """One data access through the object window: a write if val is
        given, else a read whose value is returned."""
        ctl = self.objaddr
        space, cell = ctl >> 16 & 0xFF, ctl & 0xFFFF
        if bits == 32:
            lo = hi = True
        else:
            lo, hi = port == OBJDATA, port == OBJDATA_HI
        if val is not None:
            if lo:
                self.obj_half(space, cell, 0, val & 0xFFFF)
            if hi:
                self.obj_half(space, cell, 1, (val >> 16 if bits == 32 else val) & 0xFFFF)
            step = ctl & OBJ_AUTOINC_W
        else:
            val = 0
            if lo:
                val = self.obj_half(space, cell, 0)
            if hi:
                h = self.obj_half(space, cell, 1)
                val = val | h << 16 if bits == 32 else h
            step = ctl & OBJ_AUTOINC_R
        if step and hi:
            self.objaddr = (ctl & ~0xFFFF) | ((cell + 1) & 0xFFFF)
        return val

    def obj_half(self, space, cell, half, val=None):
        """Read one 16-bit half of a cell, or write it if val is given."""
        if space == OBJ_SHARED:
            shm = self.m.shm
            w = (2 * cell + half) & (len(shm) - 1)
            if val is None:
                return shm[w]
            shm[w] = val
            return None
        if space == OBJ_SCRATCH:
            if half:
                return 0 if val is None else None
            if val is None:
                return self.m.reg[cell % SCRATCH_REGS]
            self.m.reg[cell % SCRATCH_REGS] = val
            return None
        if space == OBJ_UCODE:
            store = self.ucode
            if cell >= len(store):
                store.extend([0] * (cell + 1 - len(store)))
            old = store[cell]
        elif space in (OBJ_HW, OBJ_RCMTA):
            store = self.obj_hw if space == OBJ_HW else self.obj_rcmta
            old = store.get(cell, 0)
        else:
            return 0 if val is None else None
        if val is None:
            return old >> 16 * half & 0xFFFF
        store[cell] = old & ~(0xFFFF << 16 * half) | val << 16 * half
        if space == OBJ_UCODE:
            self.ucode_dirty = True
        return None

    def load_ucode(self):
        """Decode the program memory with the profile's instruction set."""
        isa, words = self.hw.isa, self.ucode
        prog = []
        for i in range(len(words) // 2):
            codeword = words[2 * i + 1] << 32 | words[2 * i]
            if codeword >> isa.TOP_BIT:
                self.stopped = f"ucode word {i:#x} is not {isa.NAME}: {codeword:#018x}"
                break
            prog.append(isa.decode_instr(codeword, i))
        self.prog = self.m.prog = prog
        self.prog_info = None
        self.ucode_dirty = False

    def snapshot(self):
        """What the host could change or the ucode could react to, as a
        comparable copy."""
        return (self.macctl, self.m.pc, self.host_epoch, list(self.m.shm), dict(self.m.spr),
                {name: d.snapshot() for name, d in self.devices.items()})

    def us(self):
        """The chip's time in microseconds."""
        return self.clock / self.mhz if self.mhz else 0

    def tsf(self):
        return self.tsf_base + int((self.clock - self.tsf_clock) / self.mhz)

    def tsf_set(self, value):
        self.tsf_base, self.tsf_clock = value & (1 << 64) - 1, self.clock
        self.tbtt_align()

    def tbtt_align(self):
        if self.next_tbtt is not None and self.tbtt_us:
            t = self.tsf()
            while self.next_tbtt <= t:
                self.next_tbtt += self.tbtt_us

    def tbtt_due_clock(self):
        """The clock at which the TSF reaches the next TBTT, or None."""
        if self.next_tbtt is None:
            return None
        return self.tsf_clock + (self.next_tbtt - self.tsf_base) * self.mhz

    def next_event_clock(self):
        """The clock of the next TBTT or nap timeout, or None."""
        due = [c for c in (self.tbtt_due_clock(), self.nap_until if self.napping else None,
                           *self.gpt_due, self.rxe.next_clock(),
                           self.txe.next_clock() if self.txe else None) if c is not None]
        return min(due) if due else None

    def tsf_set_word(self, i, val):
        shift = 16 * i
        self.tsf_set(self.tsf() & ~(0xFFFF << shift) | (val & 0xFFFF) << shift)

    def tsf_publish(self):
        t = self.tsf()
        for i in range(4):
            self.m.spr[SPR_TSF_WORD0 + i] = t >> 16 * i & 0xFFFF

    def eoi(self, sel):
        self.events.discard(sel)

    def tx_schedule(self, loc, old, new):
        ifs, start, done = self.tx
        if loc == ("spr", SPR_TXE0_CTL) and new & 1 and not old & 1:
            # corerev 40+: a handed-over frame's contention (the queued
            # value, 0x4C1D) is txe.py's (TxEngine40.contend: AIFS after
            # the hand-over, withdrawn by a bit-0 clear); other values
            # (a response's 0x4021) start here as before
            if self.hw.corerev >= 40 and new & txe.TXE40_CTL_QUEUED == txe.TXE40_CTL_QUEUED:
                return
            self.pending.append((self.steps + ifs, COND_TX_NOW))
        elif self.hw.tx_go and loc == ("spr", self.hw.tx_go.spr) and \
                new & self.hw.tx_go.bits == self.hw.tx_go.bits:
            self.pending.append((self.steps + start, COND_TX_POWER))
            self.pending.append((self.steps + done, COND_TX_DONE))
            if new == TX_BEACON40 and loc == ("spr", SPR_TX_SEND40):
                # (clock, the 20 MHz sub-band it goes out on, the primary's)
                self.beacons.append((self.clock, self.m.spr.get(SPR_TX_PHYCTL1, 0) & 7,
                                     self.m.shm[SHM_CHANSPEC] >> 8 & 7))

    def conditions(self):
        """The external conditions, for a jext/jnext."""
        brc = self.m.spr.get(SPR_BRC, 0)
        psm = self.m.spr.get(SPR_PSM_COND, 0)
        held = self.held()
        mode = tuple(bool(self.macctl & bits) for _sel, bits in self.hw.macctl_conds)
        key = (mode, brc, psm, tuple(sorted(held)) if held else ())
        if key == self.flags_key:
            return
        self.flags_key = key
        flags = {sel: on for (sel, _bits), on in zip(self.hw.macctl_conds, mode)}
        for bit in range(16):
            flags[CONDREG_BRC | bit] = bool(brc >> bit & 1)
            flags[CONDREG_PSM | bit] = bool(psm >> bit & 1)
        for sel in held:
            flags[sel] = True
        self.m.ext_flags = flags

    def held(self):
        """The raised conditions: events and the engines' levels."""
        held = self.events | self.rxe.levels if self.rxe.levels else self.events
        if self.txe is not None:
            held = held | self.txe.held()
        return held

    def raise_events(self):
        """The TBTT and TX engine conditions that came due, and the timers
        that expired."""
        for i, due in enumerate(self.gpt_due):
            if due is not None and self.clock >= due:
                self.gpt_expire(i)
        if self.next_tbtt is not None and self.mhz and \
                self.tsf_base + int((self.clock - self.tsf_clock) / self.mhz) >= self.next_tbtt:
            self.events.add(COND_TBTT)
            self.recorder.tbtt(self.next_tbtt)
            if self.tbtt_us:
                self.tbtt_align()
            else:
                self.next_tbtt = None
        self.rxe.tick()
        if self.txe is not None:
            self.txe.tick()
        if self.pending:
            due = [p for p in self.pending if p[0] <= self.steps]
            for p in due:
                if p not in self.pending:
                    continue        # dropped by a TX error
                self.pending.remove(p)
                if self.txe is not None and not self.txe.due(p[1]):
                    continue
                self.events.add(p[1])
                self.recorder.tx_condition(p[1])

    def observe(self, loc, old, new):
        kind, n = loc
        final = new
        if kind == "spr" and n == SPR_MAC_CMD:
            final = old & ~new
        elif kind == "spr" and n in (SPR_IRQ_LO, SPR_IRQ_HI):
            final = old | new
        if final != new:
            self.m.spr[n] = final
        if self.tx and kind == "spr":
            self.tx_schedule(loc, old, new)
        if self.mhz and kind == "spr" and n in TSF_SPRS:
            self.tsf_set_word(n - SPR_TSF_WORD0, new)
        if kind == "spr" and n == SPR_IRQ_LO and new & IRQ_MAC_SUSPENDED \
                and self.inits_state == "wait":
            self.inits_state = "due"
        if kind == "spr" and n in GPT_STAT:
            self.gpt_write(GPT_STAT[n], final)
        if kind == "spr" and n in self.watched:
            self.hw_dirty = True
            if n == rxe.SPR_RXE_LOOKUP40 and new & 1:
                self.rxe.lookup_due = True
            elif n == rxe.SPR_RXE_FIFOCTL1:
                self.rxe.fifoctl1_written(old, new)
            elif n == rxe.SPR_RXE_MARK:
                self.rxe.mark_written()
            elif n in (txe.WATCHED40 if self.hw.corerev >= 40 else txe.WATCHED):
                self.txe.writes.append((n, new))
        if self.crypto is not None and kind == "spr" and n in self.crypto.watched:
            self.crypto.written(n, old, new)
        if self.recording:
            self.recorder.store(loc, old, new)
        if final != old:
            self.changes.append((loc, old))
            self.state_hash ^= hash((loc, old)) ^ hash((loc, final))

    def step(self):
        """One ucode instruction plus the hardware the model answers for it.
        False once the PSM has stopped."""
        m, prog = self.m, self.prog
        if self.asleep():
            self.clock += 1
            return True
        pc = m.pc
        if pc >= len(prog):
            self.stopped = f"PC {pc:#x} out of the program"
            self.running = False
            return False
        ins = prog[pc]
        if self.prog_info is None:
            self.prog_info = [self.instruction_info(i) for i in prog]
        reads_tsf, sprs, is_ext, is_nap, reads_gpt = self.prog_info[pc]
        self.raise_events()
        if reads_tsf and self.mhz:
            self.tsf_publish()
            self.clock_read_at = self.tsf_read_at = self.steps
        if reads_gpt and any(d is not None for d in self.gpt_due):
            self.gpt_publish()
            self.clock_read_at = self.steps
        if is_ext:
            self.conditions()
            self.stamp_events()
            self.tested_at[ins.extra["imm"] & 0x7F] = self.steps
        if self.recording:
            for spr in sprs:
                if spr not in m.spr and spr not in self.host_spr:
                    self.recorder.unset_spr_read(spr, pc)
            self.recorder.step(pc, ins, m.ext_flags)
        try:
            m.step()
        except Exception as e:      # noqa: BLE001
            self.stopped = f"{type(e).__name__} at {pc:#x}: {e}"
            self.running = False
            return False
        self.steps += 1
        self.clock += 1
        if is_nap:
            self.nap()
        if self.hw_dirty:
            self.hw_dirty = False
            self.service_buses()
            for hs in self.hw.handshakes:
                value = m.spr.get(hs.spr, 0)
                answer = hs.respond(value)
                if answer != value:
                    m.store(("spr", hs.spr), answer)
            self.rxe.service()
            if self.txe is not None:
                self.txe.service_all()
        elif self.bus_busy:
            self.service_buses()
        if self.inits_state == "due":
            self.write_inits()
        return True

    def gpt_write(self, i, stat):
        """A ucode write to a timer's STAT: bit 15 arms it for CNT ticks, or
        VAL if CNT is zero; clear, it stops. A model: the counting and the
        choice between CNT and VAL are read from how the ucode uses them."""
        if not stat & GPT_EN or not self.mhz:
            self.gpt_due[i] = None
            return
        _, cntlo, cnthi, vallo, valhi = GPTS[i]
        spr = self.m.spr
        ticks = spr.get(cnthi, 0) << 16 | spr.get(cntlo, 0)
        if not ticks:
            ticks = spr.get(valhi, 0) << 16 | spr.get(vallo, 0)
        self.gpt_rate[i] = 8 if stat & GPT_8MHZ else 88
        self.gpt_due[i] = self.clock + ticks / self.gpt_rate[i] * self.mhz

    def gpt_expire(self, i):
        stat, cntlo, cnthi = GPTS[i][:3]
        spr = self.m.spr
        spr[stat] = spr.get(stat, 0) & ~GPT_EN
        spr[cntlo] = spr[cnthi] = 0
        self.gpt_due[i] = None
        self.napping = False

    def gpt_publish(self):
        """CNT as the ticks left of each armed timer."""
        spr = self.m.spr
        for i, due in enumerate(self.gpt_due):
            if due is not None:
                left = max(0, int((due - self.clock) / self.mhz * self.gpt_rate[i]))
                spr[GPTS[i][1]], spr[GPTS[i][2]] = left & 0xFFFF, left >> 16 & 0xFFFF

    def stamp_events(self):
        """The step at which each raised event was first seen raised."""
        stamps = self.raised_at
        if len(stamps) != len(self.events) or any(e not in stamps for e in self.events):
            for e in [e for e in stamps if e not in self.events]:
                del stamps[e]
            for e in self.events:
                stamps.setdefault(e, self.steps)

    def nap(self):
        self.stamp_events()
        if any(self.raised_at[e] >= self.tested_at.get(e, -1) for e in self.events):
            return          # an event raised since the ucode last tested it
        self.napping = True
        self.nap_events = frozenset(self.events | self.rxe.levels)
        max_nap = self.m.spr.get(SPR_MAX_NAP, 0)
        if self.nap_us is not None:
            max_nap = min(max_nap, self.nap_us) if max_nap else self.nap_us
        self.nap_until = self.clock + max_nap * self.mhz if self.mhz and max_nap else None

    def asleep(self):
        """Whether the PSM is still stopped on nap: a new condition, a TX
        condition on its way, or SPR_MAC_MAX_NAP running out wakes it."""
        if not self.napping:
            return False
        self.raise_events()
        if not self.napping:
            return False
        if self.pending or not (self.events | self.rxe.levels) <= self.nap_events or \
                (self.nap_until is not None and self.clock >= self.nap_until):
            self.napping = False
            return False
        return True

    def instruction_info(self, ins):
        """(reads the TSF, other SPRs it reads, is a jext/jnext, is a nap,
        reads a timer)."""
        sprs = [op.value for op in (ins.op0, ins.op1) if op is not None and op.kind == "spr"]
        tsf = self.mhz and any(s in TSF_SPRS for s in sprs)
        others = tuple(s for s in sprs if not (self.mhz and s in TSF_SPRS))
        gpt = any(s in GPT_STAT or s in GPT_CNT for s in sprs)
        return tsf, others, ins.mnem in ("jext", "jnext"), ins.mnem == "nap", gpt

    def service_buses(self):
        busy = False
        for bus in self.buses:
            done = bus.tick(self.m)
            busy = busy or bus.pending is not None
            if done is None:
                continue
            kind, addr, val, src, timed = done
            if timed:
                self.clock_read_at = self.steps
            if self.recording:
                self.recorder.bus(bus.spec.name, kind, addr, val, src)
        self.bus_busy = busy

    def run(self, n):
        for _ in range(n):
            if not self.step():
                return

    def settle(self, max_steps, until=None):
        """Run until idle; return (steps until the idle cycle began, its pc),
        the pc being None if max_steps ran out, or the clock reached until,
        first. With skip_time_waits, a cycle that changes nothing but reads
        the TSF or a timed device moves the clock to when such a read could
        differ instead of running again."""
        m = self.m
        start, self.changes, seen, epoch = self.steps, [], {}, self.host_epoch
        while self.running and self.steps - start < max_steps and \
                (until is None or self.clock < until):
            if self.asleep():
                return self.steps - start, m.pc
            if epoch != self.host_epoch or self.rxe.receiving():
                seen, epoch = {}, self.host_epoch
            held = self.held()
            key = (m.pc, tuple(m.call_stack), m.carry,
                   tuple(sorted(held)) if held else ())
            prev = seen.get(key)
            if prev is not None and not self.pending and not self.bus_busy and \
                    (len(self.changes) == prev[1] or
                     self.state_hash == prev[2] and self.unchanged_since(prev[1])):
                if self.clock_read_at < prev[0]:
                    return prev[0] - start, m.pc
                if self.skip_time_waits:
                    wake = self.next_wake(tsf=self.tsf_read_at >= prev[0])
                    if until is not None:
                        wake = min(wake, until)
                    if wake > self.clock:
                        self.clock = wake
                        seen = {}
                        continue
            seen[key] = (self.steps, len(self.changes), self.state_hash)
            if not self.step():
                break
        return self.steps - start, None

    def next_wake(self, tsf):
        """The clock at which a read of a timed device, of the TBTT condition
        or, if tsf, of the TSF could next give something else."""
        wakes = [self.tsf_clock + (self.tsf() + 1 - self.tsf_base) * self.mhz] if tsf else []
        wakes += [c for c in (self.tbtt_due_clock(), *self.gpt_due) if c is not None]
        for dev in self.devices.values():
            t = dev.next_change()
            if t is not None:
                wakes.append(t * self.mhz)
        later = [w for w in wakes if w > self.clock]
        return int(min(later) + 0.999999) if later else self.clock

    def unchanged_since(self, i):
        first_old = {}
        for loc, old in self.changes[i:]:
            first_old.setdefault(loc, old)
        return all(self.m.peek(loc) == old for loc, old in first_old.items())

    def advance(self, us):
        """Let `us` microseconds pass for a host that drives the chip in time:
        the PSM runs for them, or until it is idle; idle and with nothing
        written by the host since, it does not run again, and the clock
        jumps to the next TBTT or to the end."""
        end = self.clock + int(us * self.mhz)
        while self.clock < end:
            if not self.running:
                break
            if not self.quiet:
                steps, pc = self.settle(end - self.clock, until=end)
                if pc is None:
                    continue
                self.quiet = True
            due = self.next_event_clock()
            if due is None or due >= end:
                break
            self.clock = max(self.clock, int(due) + 1)
            self.quiet = False
        self.clock = max(self.clock, end)
        self.dma_service()

    def wait(self, us, max_steps):
        """Let `us` microseconds of TSF pass. The ucode runs; while it is idle
        nothing it could observe changes but the TSF, so the clock jumps to
        the next TBTT or to the end of the wait. Returns the (TSF, steps, idle
        pc or None) of each stretch the ucode worked."""
        worked = []
        end = self.clock + us * self.mhz
        while self.clock < end:
            if not self.running:
                self.clock = end
                break
            steps, pc = self.settle(max_steps)
            if steps:
                worked.append((self.tsf(), steps, pc))
            if pc is None:
                continue
            due = self.next_event_clock()
            if due is None or due >= end:
                self.clock = end
                break
            self.clock = max(self.clock, int(due) + 1)
        return worked
