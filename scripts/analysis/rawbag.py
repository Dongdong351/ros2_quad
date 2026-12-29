"""Read an MCAP file directly (uncompressed chunks), also one cut off by a power loss. Same calls as rosbag2_py's reader.

Usage: not run directly; the other tools in this folder import it. Needs only the Python standard library.
Limits: compressed chunks fail, only the first .mcap file in the folder is read, and the whole file is loaded into memory.
"""
import glob, os, struct
from types import SimpleNamespace

def StorageOptions(uri, storage_id="mcap"): return uri
def ConverterOptions(*a): return None
def StorageFilter(topics=None): return topics

def _str(b, o):
    n = struct.unpack_from("<I", b, o)[0]; return b[o+4:o+4+n].decode(), o+4+n

def _records(buf):
    o = 0
    while o + 9 <= len(buf):
        op, ln = buf[o], struct.unpack_from("<Q", buf, o+1)[0]
        if o + 9 + ln > len(buf): return
        yield op, buf[o+9:o+9+ln]; o += 9 + ln

class SequentialReader:
    def open(self, uri, _conv=None):
        path = uri if os.path.isfile(uri) else sorted(glob.glob(os.path.join(uri, "*.mcap")))[0]
        data = open(path, "rb").read()
        self.schemas, self.channels, self.msgs, self.filter = {}, {}, [], None
        for op, body in _records(memoryview(data)[8:]):
            if op == 6:      # chunk
                comp_len = struct.unpack_from("<I", body, 28)[0]
                assert comp_len == 0, "compressed chunk"
                n = struct.unpack_from("<Q", body, 32)[0]
                self._take(_records(body[40:40+n]))
            elif op in (3, 4, 5): self._take([(op, body)])
        self.msgs.sort(key=lambda m: m[2]); self.i = 0
    def _take(self, recs):
        for op, b in recs:
            b = bytes(b)
            if op == 3:
                sid = struct.unpack_from("<H", b, 0)[0]; name, o = _str(b, 2); self.schemas[sid] = name
            elif op == 4:
                cid, sid = struct.unpack_from("<HH", b, 0); topic, o = _str(b, 4); self.channels[cid] = (topic, sid)
            elif op == 5:
                cid, seq, log_t, pub_t = struct.unpack_from("<HIQQ", b, 0); self.msgs.append((cid, b[22:], log_t))
    def get_all_topics_and_types(self):
        return [SimpleNamespace(name=t, type=self.schemas[s]) for t, s in self.channels.values()]
    def set_filter(self, topics): self.filter = set(topics) if topics else None
    def has_next(self):
        while self.i < len(self.msgs) and self.filter and self.channels[self.msgs[self.i][0]][0] not in self.filter: self.i += 1
        return self.i < len(self.msgs)
    def read_next(self):
        cid, data, t = self.msgs[self.i]; self.i += 1
        return self.channels[cid][0], data, t
