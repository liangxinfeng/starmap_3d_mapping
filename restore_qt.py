"""Restore only the third-party Qt runtime, verify every deployment file."""
import hashlib, subprocess, sys, tempfile, zipfile, os
from pathlib import Path
ROOT = Path(__file__).resolve().parent
WHEEL = 'pyqt5_qt5-5.15.19-py3-none-manylinux2014_x86_64.whl'
WHEEL_SHA = '31421d9c31fb29a8faee4b8b3c32658fb51a9e8c4c708075121162fa44faf80e'
INDEX_SHA = '00cf7791305f3f6e9902594abc7afb489ad287afc3f5ce1bf2d58b34c689e66b'
def digest(b):return hashlib.sha256(b).hexdigest()
def check(ok, msg):
    if not ok:raise SystemExit(msg)
def main():
    manifest=ROOT/'test-files.sha256'
    check(digest(manifest.read_bytes())==INDEX_SHA,'Wrong package manifest')
    files={line[66:]:line[:64] for line in manifest.read_text('utf8').splitlines()}
    with tempfile.TemporaryDirectory() as tmp:
        if len(sys.argv)==2:
            wheel=Path(sys.argv[1]).resolve()
        elif len(sys.argv)==1:
            subprocess.run([sys.executable,'-m','pip','download','--only-binary=:all:','--no-deps','--platform','manylinux2014_x86_64','--dest',tmp,'PyQt5-Qt5==5.15.19'],check=True)
            wheel=Path(tmp)/WHEEL
        else:raise SystemExit('usage: python3 restore_qt.py [wheel-file]')
        check(digest(wheel.read_bytes())==WHEEL_SHA,'Incorrect Qt wheel')
        with zipfile.ZipFile(wheel) as z:
            for path,expected in files.items():
                f=ROOT/path
                if f.exists():continue
                check(path.startswith('python/PyQt5/Qt5/') and f.resolve()==f,'Not a missing Qt dependency: '+path)
                data=z.read(path[len('python/'):])
                check(digest(data)==expected,'Hash mismatch: '+path)
                f.parent.mkdir(parents=True,exist_ok=True)
                with f.open('xb') as stream:stream.write(data)
        for path,expected in files.items():
            f=ROOT/path
            check(f.resolve()==f and digest(f.read_bytes())==expected,'Invalid: '+path)
    print('CloudAtlas 1.0.4 verified',len(files),'files')
if __name__=='__main__':main()
