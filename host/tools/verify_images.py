"""Read-only ABI, vector and image placement checks on all four release builds."""
from pathlib import Path
import struct
import subprocess
import hashlib
import re

ROOT=Path(__file__).resolve().parents[2]
def tool(name,*args):
    return subprocess.check_output(["arm-none-eabi-"+name,*args], text=True)

def validate(elf):
    image=elf.with_suffix(".bin").read_bytes()
    assert 448 < len(image) <= 120*1024
    vectors=struct.unpack_from("<112I",image)
    nm=tool("nm",elf)
    symbols={m.group(2):int(m.group(1),16) for m in
             re.finditer(r"^([a-fA-F0-9]+) \w (\S+)$",nm,re.MULTILINE)}
    assert vectors[0]==0x20008000
    for irq,handler in [(-15,"Reset_Handler"),(-2,"PendSV_Handler"),(-1,"SysTick_Handler"),
                        (17,"DMA0_Channel6_IRQHandler"),(18,"ADC0_1_IRQHandler"),
                        (20,"CAN0_RX0_IRQHandler"),(21,"CAN0_RX1_IRQHandler"),(22,"CAN0_EWMC_IRQHandler"),
                        (31,"I2C0_EV_IRQHandler"),(32,"I2C0_ER_IRQHandler"),(37,"USART0_IRQHandler")]:
        assert vectors[irq+16]==symbols[handler]|1,handler
    abi=tool("readelf","-A",elf)
    assert all(x in abi for x in ("v7E-M","VFPv4-D16","SP only","VFP registers"))
    assert not any(x in symbols for x in ("malloc","_sbrk","_malloc_r","__aeabi_fmul","__aeabi_fdiv"))
    code=tool("objdump","-d",elf)
    carrier=code.split("<App_OnCarrier>:\n")[1].split("\n\n")[0]
    assert "vmul.f32" in carrier and re.search(r"\bvsqrt[a-z]*\.f32",carrier)
    upper=0
    for record in elf.with_suffix(".hex").read_text().splitlines():
        r=bytes.fromhex(record[1:])
        assert sum(r)%256==0 and len(r)==r[0]+5
        if r[3]==4: upper=int.from_bytes(r[4:6],"big")<<16
        if r[3]==0:
            offset=upper+int.from_bytes(r[1:3],"big")-0x08000000
            assert 0<=offset and offset+r[0]<=120*1024
            assert image[offset:offset+r[0]]==r[4:-1]
    assert symbols["_ebss"]<=0x20007000
    print(elf.stem,len(image),symbols["_ebss"]-0x20000000,hashlib.sha256(image).hexdigest())

if __name__=="__main__":
    for mode in ["FD","Classic"]:
        for model in [2808,4015]:
            name=f"{model}-{mode}"
            validate(ROOT/"build"/name/f"GD32C103-{name}.elf")
