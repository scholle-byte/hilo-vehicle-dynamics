"""Build a reproducible legacy add-on ZIP using only the standard library."""
from pathlib import Path
import sys
import zipfile

root = Path(__file__).resolve().parent
folder = root / 'hilo_vehicle_dynamics'
out = Path(sys.argv[1]) if len(sys.argv)>1 else root / 'HILO-Vehicle-Dynamics-0.1.0.zip'
with zipfile.ZipFile(out, 'w') as archive:
    for source in sorted(folder.glob('*.py')):
        item = zipfile.ZipInfo(source.relative_to(root).as_posix(), (2026,12,30,0,0,0))
        item.compress_type = zipfile.ZIP_DEFLATED
        item.external_attr = 0o100644 << 16
        archive.writestr(item,source.read_bytes())
with zipfile.ZipFile(out) as archive:
    if archive.testzip() is not None or 'hilo_vehicle_dynamics/__init__.py' not in archive.namelist():
        raise RuntimeError('Invalid package')
print(out)
