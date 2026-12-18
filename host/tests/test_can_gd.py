import importlib.util
from pathlib import Path
import unittest

spec = importlib.util.spec_from_file_location("gd", Path(__file__).resolve().parents[1]/"examples/gd_canfd.py")
gd = importlib.util.module_from_spec(spec)
spec.loader.exec_module(gd)

class GdCan(unittest.TestCase):
    def test_broadcast(self):
        sid, d = gd.pack_group(32767, dict(zip(gd.NODES, [-2300,215,2500,-10,2300,-2500])))
        self.assertEqual(sid, 0x92)
        self.assertEqual(d, bytes.fromhex("47444331 ff7f7700 04f7 d700 c409 f6ff fc08 3cf6"))
        self.assertEqual(gd.pack_group(0,{7:0})[1][6], 0x40)
        for bad in [{1:2301},{3:-2501},{4:0}]:
            with self.assertRaises(ValueError):
                gd.pack_group(0,bad)
    def test_fast(self):
        n = 4095 | ((32768-50)<<12) | ((8192-2300)<<27)
        val = gd.unpack_feedback(0x747,n.to_bytes(5,"little")+bytes([128,255,13]))
        self.assertEqual(val,dict(node=7,raw12=4095,rad_s=-1,iq_ma=-2300,sequence=128,echo=127,flags=13))
        self.assertIsNone(gd.unpack_feedback(0x743, (1<<26).to_bytes(8,"little"))["rad_s"])
