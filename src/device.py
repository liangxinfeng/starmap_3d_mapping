import os,json,socket
from pathlib import Path
HW=json.loads((Path(os.environ['ATLAS_CONFIG'])/'hardware.json').read_text())
if os.environ.get('ATLAS_LIVE')=='1' and socket.gethostname()!=HW['host']:
    raise RuntimeError('本机与已验证设备不匹配')
