"""签名任务与地图容器。不解压到文件系统，不接受包内提供的信任根。"""
import hashlib
import io
import json
import os
from pathlib import Path
import zipfile

from cryptography.exceptions import InvalidSignature
from cryptography.hazmat.backends import default_backend
from cryptography.hazmat.primitives import serialization as pem
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey, Ed25519PublicKey

# 传输协议的最大消息体，与应用导入限制一致。
MAX_ARCHIVE = 4 * 1024 * 1024
MAX_PCD = 512 * 1024 * 1024
MAX_RACK = 4 * 1024 * 1024
PUBLIC_KEY = Path.home()/'.config/orange-task/publisher.pem'


def exclusive(path, content):
    with open(path, 'xb', opener=lambda p, f: os.open(p, f, 0o600)) as stream:
        stream.write(content)


def keygen(directory):
    directory.mkdir(mode=0o700, parents=True, exist_ok=False)
    key = Ed25519PrivateKey.generate()
    exclusive(directory/'publisher.key', key.private_bytes(
        pem.Encoding.PEM, pem.PrivateFormat.PKCS8, pem.NoEncryption()))
    exclusive(directory/'publisher.pem', key.public_key().public_bytes(
        pem.Encoding.PEM, pem.PublicFormat.SubjectPublicKeyInfo))


def encode(task):
    return json.dumps(task, ensure_ascii=False, sort_keys=True, allow_nan=False,
                      separators=(',', ':')).encode('utf-8')


def _container(raw, sig, pcd=None, rack=None):
    buffer = io.BytesIO()
    members = [('task.json' if pcd is None else 'map.json', raw), ('signature.ed25519', sig)]
    if pcd is not None:
        members.append(('map_world.pcd', pcd))
        if rack is not None:
            members.append(('rack.json', rack))
    with zipfile.ZipFile(buffer, 'w', compression=zipfile.ZIP_STORED) as archive:
        for name, data in members:
            member = zipfile.ZipInfo(name)
            member.create_system = 3
            member.external_attr = 0o600 << 16
            archive.writestr(member, data)
    payload = buffer.getvalue()
    if pcd is None and len(payload) > MAX_ARCHIVE:
        raise ValueError('任务文件超过 4 MiB')
    return payload


def _sign(doc, path, pcd=None, rack=None):
    key = pem.load_pem_private_key(path.read_bytes(), password=None, backend=default_backend())
    if not isinstance(key, Ed25519PrivateKey):
        raise ValueError('须使用 Ed25519 发布私钥')
    raw = encode(doc)
    return _container(raw, key.sign(raw), pcd, rack)


def sign(task, path):
    return _sign(task, path)


def sign_map(site, folder, path, rack_data=None):
    """只给桌面静态显示使用。签名同时绑定文件内容、场地和点云坐标变换。"""
    from map_manager.site import MONITOR_SITES, MN_LEVEL
    if site.site_id not in MONITOR_SITES or folder.name != site.uav['map_id']:
        raise ValueError('地图目录与场地不符')
    with (folder/'map_world.pcd').open('rb') as stream:
        pcd = stream.read(MAX_PCD+1)
    if not 0 < len(pcd) <= MAX_PCD or hashlib.sha256(pcd).hexdigest() != site.uav['map_sha256']:
        raise ValueError('机图文件超出大小限制或与场地指纹不符')
    doc = dict(schema=1, site=site.site_id, siteSignature=site.asset_signature,
               title='MN 单走廊调平' if site.site_id == MN_LEVEL else '双走廊 · B-clear',
               mapId=site.uav['map_id'], mapSha256=site.uav['map_sha256'],
               mapFromUavMap=site.uav['map_from_uav_map'])
    rack = None
    if rack_data is not None:
        from .rack import extract
        rack = encode(extract(rack_data, doc, folder))
        if len(rack) > MAX_RACK:
            raise ValueError('货架模型超过 4 MiB')
        doc.update(schema=2, rackSha256=hashlib.sha256(rack).hexdigest())
    return _sign(doc, path, pcd, rack)


def verify(payload, path=PUBLIC_KEY):
    if not 0 < len(payload) <= MAX_ARCHIVE:
        raise ValueError('任务文件为空或超过 4 MiB')
    try:
        with zipfile.ZipFile(io.BytesIO(payload)) as archive:
            if archive.namelist() != ['task.json', 'signature.ed25519'] or any(
                    f.compress_type != zipfile.ZIP_STORED or f.flag_bits or
                    f.file_size != f.compress_size or f.file_size > MAX_ARCHIVE
                    for f in archive.infolist()):
                raise ValueError('仅接受标准任务文件')
            raw, sig = map(archive.read, archive.namelist())
    except (zipfile.BadZipFile, NotImplementedError, RuntimeError) as exc:
        raise ValueError('任务容器损坏') from exc
    if len(sig) != 64 or payload != _container(raw, sig):
        raise ValueError('任务容器结构已变更')
    key = pem.load_pem_public_key(path.read_bytes(), backend=default_backend())
    if not isinstance(key, Ed25519PublicKey):
        raise ValueError('须使用 Ed25519 发布公钥')
    try:
        key.verify(sig, raw)
    except InvalidSignature as exc:
        raise ValueError('任务签名无效，请核对发布者和原文件') from exc
    task = json.loads(raw.decode('utf-8'))
    if not isinstance(task, dict) or encode(task) != raw:
        raise ValueError('任务 JSON 不是规范编码或存在重复字段')
    return task
