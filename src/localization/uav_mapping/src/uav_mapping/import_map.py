"""只读导入旧地图到另一目录。沿用现有栅格几何和有效载荷。"""
import argparse
import json
import os
from pathlib import Path
import shutil
import tempfile

from .prior_grid import FRAME, MAGIC, MAX_HEADER, sha256, verify


def migrate(source, destination):
    source, destination = source.resolve(), destination.resolve()
    if destination.exists() or source in destination.parents:
        raise ValueError('请指定原地图目录之外的新目录')
    destination.parent.mkdir(parents=True, exist_ok=True)
    prior = source/'prior_grid.bin'
    with tempfile.TemporaryDirectory(dir=str(destination.parent)) as temp:
        target = Path(temp)/'map'
        target.mkdir()
        for name in ('map_world.pcd', 'preview.png', 'voxelslam.yaml', 'voxelslam_state.txt'):
            path = source/name
            if path.is_file():
                shutil.copyfile(path, target/name)
        pcd_hash = sha256(target/'map_world.pcd')
        record = dict(source_id=source.name, frame=FRAME, map_sha256=pcd_hash)
        if (source/'meta.json').is_file():
            meta = json.loads((source/'meta.json').read_text())
            if meta.get('map_sha256', pcd_hash) != pcd_hash:
                raise ValueError('原图元数据与点云指纹不一致')
            record['source_meta_sha256'] = sha256(source/'meta.json')
            def upgrade(obj):
                if isinstance(obj, dict):
                    return {k:upgrade(v) for k,v in obj.items()}
                if isinstance(obj, list):
                    return [upgrade(x) for x in obj]
                if isinstance(obj, str):
                    return {'drone_map':'uav_map','drone_odom':'uav_odom','drone_base':'uav_base'}.get(obj,obj)
                return obj
            meta = upgrade(meta)
            meta['map_frame'] = FRAME
            (target/'meta.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2)+'\n')
        if prior.is_file():
            record['source_prior_sha256'] = sha256(prior)
            new = target/'prior_grid.bin'
            with prior.open('rb') as f, new.open('wb') as out:
                header = f.readline(MAX_HEADER+1)
                fields = header.decode('ascii').split()
                if (len(header)>MAX_HEADER or not header.endswith(b'\n') or len(fields)!=15
                        or fields[0]!=MAGIC or fields[1] not in ('drone_map',FRAME)):
                    raise ValueError('不支持的先验格式')
                fields[1] = FRAME
                if (target/'meta.json').exists():
                    if fields[-1] != record['source_meta_sha256']:
                        raise ValueError('先验源元数据指纹不符')
                    fields[-1] = sha256(target/'meta.json')
                out.write((' '.join(fields)+'\n').encode('ascii'))
                shutil.copyfileobj(f,out)
            verify(target)
            record.update(prior_sha256=sha256(new), payload_sha256=fields[10])
        elif 'source_meta_sha256' not in record:
            raise ValueError('缺少先验和原图元数据')
        (target/'migration.json').write_text(json.dumps(record,indent=2)+'\n')
        if destination.exists():
            raise FileExistsError(destination)
        os.rename(target,destination)
    return record


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source',type=Path)
    parser.add_argument('destination',type=Path)
    args = parser.parse_args()
    print(json.dumps(migrate(args.source,args.destination),indent=2))


if __name__ == '__main__':
    main()
