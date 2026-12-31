"""签发仅供桌面预览的 M65 车图。源文件保持原字节，YAML 的 image 不能指定读取路径。"""
import hashlib
import io
import math
import os
import re
import stat
import struct
import unicodedata
import zipfile
import zlib

from cryptography.hazmat.backends import default_backend
from cryptography.hazmat.primitives import serialization
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey

from .archive import encode

MAX_PIXELS = 16 * 1024 * 1024
MAX_HEADER = 8192
MAX_STATE = 128 * 1024 * 1024
MAX_RECORD = 32 * 1024 * 1024
MAGIC = bytes.fromhex('db01f55b7b1f1d7b')
NUMBER = re.compile(r'-?(?:0|[1-9][0-9]*)(?:\.[0-9]+)?(?:[Ee][+-]?[0-9]+)?')


def _file(path, limit):
    if path.is_symlink() or not path.is_file() or not 0 < path.stat().st_size <= limit:
        raise ValueError(path.name+' 须为非空的普通文件，且不超过格式上限')
    with open(path, 'rb', opener=lambda p, f: os.open(p, f | os.O_NOFOLLOW | os.O_NONBLOCK)) as fd:
        before = os.fstat(fd.fileno())
        if not stat.S_ISREG(before.st_mode):
            raise ValueError(path.name+' 文件类型异常')
        data = fd.read(limit+1)
        after = path.lstat()
        if (len(data) != before.st_size or len(data) > limit or not os.path.samestat(before, after)
                or before.st_mtime_ns != after.st_mtime_ns):
            raise ValueError(path.name+' 读取期间发生变化')
    return data


def _pgm(data):
    # 255 后只消耗一个分隔符，第一格灰度可能恰好是空格、换行或 #。
    header = data[:MAX_HEADER]
    offset = 0

    def number():
        nonlocal offset
        m = re.compile(rb'(?:[ \t\r\n]|#[^\r\n]*\r?\n)*([0-9]{1,5})(?=[ \t\r\n])').match(header, offset)
        if not m:
            raise ValueError('车图 PGM 头损坏或过长')
        offset = m.end()
        return int(m[1])

    if not header.startswith((b'P5\n', b'P5\r\n', b'P5 ', b'P5\t')):
        raise ValueError('车图须为 P5 二进制灰度 PGM')
    offset = 2
    width, height, maximum = number(), number(), number()
    offset += 2 if header.startswith(b'\r\n', offset) else 1
    if (maximum != 255 or not 0 < width <= 8192 or not 0 < height <= 8192
            or width*height > MAX_PIXELS or offset+width*height != len(data)):
        raise ValueError('车图 PGM 尺寸、灰度上限或像素长度不符')
    return dict(width=width, height=height)


def _metadata(data):
    # 与桌面共同支持地图服务使用的六项扁平配置，避免解释 YAML 标签、锚点或外部路径。
    fields = {}
    for line in data.decode('utf-8').split('\n'):
        line = line.partition('#')[0].strip()
        if not line:
            continue
        key, sep, value = line.partition(':')
        key = key.strip()
        if not sep or key in fields:
            raise ValueError('车图 YAML 字段重复或格式错误')
        fields[key] = value.strip()

    def number(text):
        if not NUMBER.fullmatch(text) or not math.isfinite(float(text)):
            raise ValueError('车图 YAML 数值无效')
        return float(text)

    if (set(fields) != {'image', 'resolution', 'origin', 'negate', 'occupied_thresh', 'free_thresh'}
            or fields['image'] != 'map.pgm' or fields['negate'] not in ('0', '1')):
        raise ValueError('车图 YAML 须使用 image: map.pgm 和完整的六项地图参数')
    origin = fields['origin']
    if not origin.startswith('[') or not origin.endswith(']'):
        raise ValueError('车图 YAML 原点格式无效')
    origin = [number(n.strip()) for n in origin[1:-1].split(',')]
    res = number(fields['resolution'])
    free, occ = number(fields['free_thresh']), number(fields['occupied_thresh'])
    if len(origin) != 3 or origin[2] != 0 or not 0 <= free < occ <= 1 or res <= 0:
        raise ValueError('车图 YAML 原点、分辨率或栅格分类参数不符')
    return dict(origin=origin, resolution=res, freeThresh=free,
                occupiedThresh=occ, negate=fields['negate'] == '1')


def _fields(buf):
    """仅读取 Cartographer 预检所需的 protobuf 字段，不恢复定位器或解析压缩点云。"""
    pos = 0

    def varint():
        nonlocal pos
        value = 0
        for shift in range(0, 70, 7):
            if pos == len(buf):
                break
            byte = buf[pos]
            pos += 1
            value |= (byte & 127) << shift
            if byte < 128:
                return value
        raise ValueError('PBSTREAM 消息整数损坏')

    while pos < len(buf):
        key = varint()
        tag, wire = key >> 3, key & 7
        if not tag or wire not in (0, 1, 2, 5):
            raise ValueError('PBSTREAM 消息字段不符')
        if wire == 0:
            yield tag, varint()
        else:
            length = varint() if wire == 2 else 8 if wire == 1 else 4
            end = pos + length
            if end > len(buf):
                raise ValueError('PBSTREAM 消息字段截断')
            yield tag, buf[pos:end]
            pos = end


def _state(data, resolution):
    """校验 v2 序列、二维子图与节点总数、子图分辨率。无法替代原厂定位回放。"""
    if not data.startswith(MAGIC):
        raise ValueError('车图定位文件不是 Cartographer PBSTREAM')
    pos, index, total = 8, 0, 0
    submaps = nodes = expect_submaps = expect_nodes = 0
    try:
        while pos < len(data):
            size, = struct.unpack_from('<Q', data, pos)
            pos += 8
            if not 0 < size <= len(data)-pos:
                raise ValueError('PBSTREAM 记录长度错误')
            decoder = zlib.decompressobj(16+zlib.MAX_WBITS)
            raw = decoder.decompress(memoryview(data)[pos:pos+size], MAX_RECORD+1)
            total += len(raw)
            if (len(raw) > MAX_RECORD or total > 512*1024*1024 or not decoder.eof
                    or decoder.unused_data):
                raise ValueError('PBSTREAM 记录过大或截断')
            pos += size
            (tag, body), = _fields(memoryview(raw))
            if index == 0:
                if (tag, body) != (1, 2):
                    raise ValueError('PBSTREAM 须为 v2')
            elif (index == 1 and tag != 1 or index == 2 and tag != 2
                  or index >= 3 and not 3 <= tag <= 9 or not isinstance(body, memoryview) or not body):
                raise ValueError('PBSTREAM 记录顺序或内容不符')
            elif tag == 1:
                for field, trajectory in _fields(body):
                    if field == 4:
                        for k, _ in _fields(trajectory):
                            expect_nodes += k == 1
                            expect_submaps += k == 2
            elif tag == 3:
                submap = dict(_fields(body))[2]
                grid = dict(_fields(submap))[4]
                limits = dict(_fields(grid))[1]
                actual, = struct.unpack('<d', dict(_fields(limits))[1])
                # 原厂以 float32 保存 0.05 后扩展为 double，按原厂精度比较。
                if not math.isfinite(actual) or actual <= 0 or struct.pack('<f', actual) != struct.pack('<f', resolution):
                    raise ValueError('PBSTREAM 子图分辨率与 YAML 不一致')
                submaps += 1
            elif tag == 4:
                nodes += 1
            index += 1
    except (zlib.error, KeyError, struct.error, TypeError, IndexError) as exc:
        raise ValueError('PBSTREAM 记录损坏或缺少二维子图') from exc
    if not nodes or not submaps or nodes != expect_nodes or submaps != expect_submaps:
        raise ValueError('PBSTREAM 定位节点或二维子图不完整')


def _text(value, limit):
    if (not isinstance(value, str) or not value or value != value.strip() or len(value) > limit
            or any(unicodedata.category(c) in ('Cc', 'Cs') for c in value)):
        raise ValueError('车图名称、版本或修订说明为空、过长或含控制字符')
    return value


def sign_ugv_map(folder, key_path, name, version, source_sha256=None, revision_note=None):
    if folder.is_symlink() or not folder.is_dir():
        raise ValueError('请选择车图三件套的普通目录')
    if source_sha256 is not None and not re.fullmatch('[0-9a-f]{64}', source_sha256):
        raise ValueError('车图来源 SHA-256 无效')
    if revision_note is not None and source_sha256 is None:
        raise ValueError('修订车图必须提供来源 SHA-256')
    doc = dict(schema=1, name=_text(name, 64), version=_text(version, 64),
               sourceSha256=source_sha256, kind='edited' if revision_note is not None else 'measured',
               revisionNote='' if revision_note is None else _text(revision_note, 512))
    pgm = _file(folder/'map.pgm', MAX_PIXELS+MAX_HEADER)
    config = _file(folder/'map.yaml', 16*1024)
    state = _file(folder/'map.pbstream', MAX_STATE)
    doc.update(_pgm(pgm), **_metadata(config))
    _state(state, doc['resolution'])
    members = [('map.pgm', pgm), ('map.yaml', config), ('map.pbstream', state)]
    for member, content in members:
        doc[member[4:]+'Sha256'] = hashlib.sha256(content).hexdigest()
    key = serialization.load_pem_private_key(key_path.read_bytes(), password=None, backend=default_backend())
    if not isinstance(key, Ed25519PrivateKey):
        raise ValueError('须使用 Ed25519 发布私钥')
    raw = encode(doc)
    out = io.BytesIO()
    with zipfile.ZipFile(out, 'w', compression=zipfile.ZIP_STORED) as container:
        for member, content in [('map.json', raw), ('signature.ed25519', key.sign(raw)), *members]:
            info = zipfile.ZipInfo(member)
            info.create_system = 3
            info.external_attr = 0o600 << 16
            container.writestr(info, content)
    return out.getvalue()
