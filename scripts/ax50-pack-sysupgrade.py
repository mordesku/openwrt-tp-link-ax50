"""Create the A-only sysupgrade payload; metadata is appended with fwtool."""
import hashlib,io,json,sys,tarfile
from pathlib import Path

if len(sys.argv) != 2:
    raise SystemExit('usage: python3 scripts/ax50-pack-sysupgrade.py ARTIFACT_DIRECTORY')
base=Path(sys.argv[1])
prefix='sysupgrade-tplink_archer-ax50-v1'
parts={name:(base/file).read_bytes() for name,file in (('kernel','kernel.uImage'),('root','rootfs.squashfs'))}
manifest={'format':'ax50-a-v1','board':'tplink,archer-ax50-v1'}
for name,data in parts.items():
    manifest[name]={'size':len(data),'sha256':hashlib.sha256(data).hexdigest()}
parts['CONTROL']=b'BOARD=tplink,archer-ax50-v1\n'
parts['manifest.json']=(json.dumps(manifest,sort_keys=True)+'\n').encode()
with tarfile.open(base/'ax50-a-sysupgrade.bin','w',format=tarfile.USTAR_FORMAT) as tar:
    info=tarfile.TarInfo(prefix+'/');info.type=tarfile.DIRTYPE;info.mode=0o755
    tar.addfile(info)
    for name,data in parts.items():
        info=tarfile.TarInfo(prefix+'/'+name);info.size=len(data);info.mode=0o644
        tar.addfile(info,io.BytesIO(data))
metadata={'metadata_version':'1.1','compat_version':'1.0','supported_devices':['tplink,archer-ax50-v1'],'version':{'dist':'OpenWrt','version':'AX50 bank-A test','target':'lantiq/xrx500','board':'tplink_archer-ax50-v1'}}
(base/'sysupgrade-metadata.json').write_text(json.dumps(metadata)+'\n',encoding='utf-8')
print('Created',base/'ax50-a-sysupgrade.bin')
