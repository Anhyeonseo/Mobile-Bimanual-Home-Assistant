"""Run the G474RE no-I/O image on an emulated Cortex-M4, without a probe.

Reset runs the linked ST startup and C smoke test. Subsequent calls use the
AAPCS register ABI to drive that exact image with the same bytes as the PC.
No UART, timer, interrupt, FPU timing or physical motor is modeled.
"""
from __future__ import annotations

from pathlib import Path
import struct
import subprocess
import tempfile

import unicorn as uc
from unicorn import arm_const as arm

FLASH, FLASH_SIZE = 0x08000000, 504 * 1024
RAM, RAM_SIZE = 0x20000000, 128 * 1024
RETURN = FLASH + FLASH_SIZE - 4
ARGS = (arm.UC_ARM_REG_R0, arm.UC_ARM_REG_R1, arm.UC_ARM_REG_R2, arm.UC_ARM_REG_R3)


class ArmImage:
    def __init__(self, elf):
        listing = subprocess.check_output(["arm-none-eabi-nm", "-S", elf], text=True)
        self.symbols = {}
        for line in listing.splitlines():
            fields = line.split()
            if len(fields) == 4:
                address, size, _, name = fields
                self.symbols[name] = int(address, 16), int(size, 16)
        with tempfile.TemporaryDirectory() as td:
            binary = Path(td) / "image.bin"
            subprocess.run(["arm-none-eabi-objcopy", "-O", "binary", elf, binary], check=True)
            self.code = binary.read_bytes()
        self.sp, reset = struct.unpack_from("<II", self.code)
        if (self.sp != RAM+RAM_SIZE or not FLASH < reset < FLASH+len(self.code)
                or not reset & 1 or FLASH+len(self.code) >= RETURN):
            raise RuntimeError("unexpected G474RE vector table or flash size")
        cpu = self.cpu()
        result = self.symbols["wb_selftest_result"][0]
        cpu.mem_write(result, b"\xff"*4)
        cpu.emu_start(reset, RETURN, count=300_000)
        status, = struct.unpack("<i", cpu.mem_read(result, 4))
        if status != 0:
            raise RuntimeError(f"ARM reset self-test failed · {status}")
        self.ram = bytes(cpu.mem_read(RAM, RAM_SIZE))

    def cpu(self):
        cpu = uc.Uc(uc.UC_ARCH_ARM, uc.UC_MODE_THUMB | uc.UC_MODE_MCLASS)
        cpu.ctl_set_cpu_model(arm.UC_CPU_ARM_CORTEX_M4)
        cpu.mem_map(FLASH, FLASH_SIZE, uc.UC_PROT_READ | uc.UC_PROT_EXEC)
        cpu.mem_write(FLASH, self.code)
        cpu.mem_map(RAM, RAM_SIZE, uc.UC_PROT_READ | uc.UC_PROT_WRITE)
        # SystemInit sets CPACR. Keep its page local to this CPU.
        cpu.mem_map(0xE000E000, 4096, uc.UC_PROT_READ | uc.UC_PROT_WRITE)
        return cpu

    def __call__(self):
        return ArmController(self)


class ArmController:
    def __init__(self, image):
        self.image = image
        self.parity = "wb_delivery" in image.symbols
        self.cpu = image.cpu()
        self.cpu.mem_write(RAM, image.ram)
        self.board = image.symbols["board"][0]

    def call(self, name, *args):
        self.cpu.reg_write(arm.UC_ARM_REG_SP, self.image.sp)
        self.cpu.reg_write(arm.UC_ARM_REG_LR, RETURN | 1)
        for reg, value in zip(ARGS, (self.board, *args)):
            self.cpu.reg_write(reg, value)
        self.cpu.emu_start(self.image.symbols[name][0] | 1, RETURN, count=500_000)
        if self.cpu.reg_read(arm.UC_ARM_REG_PC) != RETURN:
            raise RuntimeError(f"ARM call did not return · {name}")
        return self.cpu.reg_read(arm.UC_ARM_REG_R0)

    def put(self, data):
        address, size = self.image.symbols["request"]
        if len(data) > size:
            raise ValueError("ARM request buffer overflow")
        if data:
            self.cpu.mem_write(address, data)
        return address

    def output(self, name, size):
        address, capacity = self.image.symbols[name]
        if size > capacity:
            raise RuntimeError("ARM response buffer overflow")
        return bytes(self.cpu.mem_read(address, size)) if size else b""

    def init(self, boot, slots, count):
        self.call("wb_init", boot, self.put(slots), count)

    def feedback(self, values, mask):
        self.call("wb_feedback", self.put(struct.pack("<18i", *values)), mask)

    def tick(self):
        self.call("wb_tick")
        n = self.call("wb_packets", self.image.symbols["packets"][0])
        return self.output("packets", n)

    def failure_bytes(self):
        n = self.call("wb_first_failure",self.image.symbols["response"][0])
        return self.output("response",n)

    def delivery(self, data, torque, goal):
        self.call("wb_lift_drive",torque,goal & 0xffffffff)
        return bool(self.call("wb_delivery",self.put(data),len(data)))

    def evidence(self):
        return self.call("wb_evidence")

    def enable_polls(self):
        return bool(self.call("wb_bus_enable"))

    def plan(self):
        n = self.call("wb_bus_plan", self.image.symbols["response"][0])
        return self.output("response", n)

    def complete(self, data):
        return bool(self.call("wb_bus_complete", self.put(data), len(data)))

    def exchange(self, data):
        # Preserve the C stream parser across reads and return its last reply.
        capacity = self.image.symbols["request"][1]
        reply = b""
        for i in range(0, len(data), capacity):
            chunk = data[i:i+capacity]
            n = self.call("wb_exchange", self.put(chunk), len(chunk),
                          self.image.symbols["response"][0])
            reply = self.output("response", n) or reply
        return reply
