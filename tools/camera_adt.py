"""Offline Apple Device Tree inspection and opt-in liuqin cam=5 patch. Python 3.11+."""
import argparse
from pathlib import Path
import struct
import tomllib

def require(condition, message):
    if not condition:
        raise ValueError(message)

class Node:
    def __init__(self, name):
        self.props = {}
        self.children = []
        self.add(b'name', name + b'\0')

    def add(self, key, value):
        require(key not in self.props, 'duplicate property')
        raw = struct.pack('<32sI', key, len(value)) + value + bytes(-len(value) % 4)
        self.props[key] = (value, raw)

    def get(self, key):
        return self.props.get(key, (None,))[0]

    def child(self, name):
        found = [n for n in self.children if n.get(b'name').rstrip(b'\0') == name]
        require(len(found) <= 1, 'ambiguous node '+repr(name))
        return found[0] if found else None

    def pack(self):
        return (struct.pack('<II', len(self.props), len(self.children)) +
                b''.join(p[1] for p in self.props.values()) +
                b''.join(c.pack() for c in self.children))

def parse(data):
    pos = 0
    def read(depth):
        nonlocal pos
        require(depth < 64, 'excessive nesting')
        np, nc = struct.unpack_from('<II', data, pos)
        pos += 8
        n = Node(b'')
        n.props.clear()
        for _ in range(np):
            start = pos
            key, length = struct.unpack_from('<32sI', data, pos)
            key = key.split(b'\0')[0]
            length &= 0x7fffffff
            pos += 36
            value = data[pos:pos+length]
            pos += (length+3) & ~3
            require(pos <= len(data) and key not in n.props, 'invalid property')
            n.props[key] = value, data[start:pos]
        require(n.get(b'name'), 'missing node name')
        n.children = [read(depth+1) for _ in range(nc)]
        return n
    root = read(0)
    require(root.get(b'name').rstrip(b'\0') == b'device-tree', 'wrong root')
    require(not any(data[pos:]) and root.pack() == data[:pos], 'not standalone ADT')
    return root, data[pos:]

def patch(data, verbose=False):
    root, tail = parse(data)
    compat = (root.get(b'compatible') or b'').split(b'\0')
    arm, product = root.child(b'arm-io'), root.child(b'product')
    require(arm and product, 'missing arm-io or product')
    require(b'xiaomi,liuqin' in compat or (b'qcom,sm8475' in compat and arm.child(b'liuqin-touch')),
            'not a recognized liuqin ADT')
    isp, camera = arm.child(b'isp'), product.child(b'camera')
    rear = isp and isp.get(b'camera-rear')
    if verbose:
        print('/arm-io/isp/camera-rear', rear.hex() if rear is not None else 'missing',
              '/product/camera', 'present' if camera else 'missing')
    if not isp:
        isp = Node(b'isp')
        arm.children.append(isp)
    if rear is None:
        isp.add(b'camera-rear', struct.pack('<I',1))
    else:
        require(rear == struct.pack('<I',1), 'conflicting camera-rear')
    if not camera:
        camera = Node(b'camera')
        product.children.append(camera)
    if camera.get(b'flash') is None:
        camera.add(b'flash', struct.pack('<I', 1))
    return root.pack() + tail

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('adt', type=Path)
    p.add_argument('--output', type=Path)
    p.add_argument('--config', type=Path)
    p.add_argument('--entry', default='hakios')
    a = p.parse_args()
    data = a.adt.read_bytes()
    result = patch(data, True)
    if result == data:
        print('Both camera nodes already present. No file written.')
        return
    if not a.output:
        print('Missing camera capabilities. Inspection only.')
        return
    require(a.config, 'need --config with cam=5')
    items = [e for e in tomllib.loads(a.config.read_text(encoding='utf-8-sig'))['entry']
             if e['id'] == a.entry and e['type'] == 'xnu']
    require(len(items)==1 and [t for t in items[0]['args'].split() if t.startswith('cam=')]==['cam=5'],
            'expected one matching XNU entry with cam=5')
    require(patch(result)==result, 'output failed reparse')
    with a.output.open('xb') as f:
        f.write(result)
    print('PASS', len(data), '->', len(result), a.output)

if __name__=='__main__':
    try:
        main()
    except (ValueError, OSError, KeyError, struct.error) as e:
        raise SystemExit('STOP '+str(e))
