from pathlib import Path
import sys,tempfile
here=Path(__file__).resolve().parent
sys.path.insert(0,str(here.parent))
from hardware import generate, Interior, ARM
with tempfile.TemporaryDirectory() as tmp:
    folder=Path(tmp)
    generate(folder,True)
    for name in ('ToLissHUD.obj','ToLissHUDGlass.obj'):
        data=(folder/name).read_bytes()
        data=data.replace(b'ToLissHUD.png',b'CalibraHUD.png').replace(b'ToLissHUD_LIT.png',b'CalibraHUD_LIT.png')
        (here/'resources'/name.replace('ToLiss','Calibra')).write_bytes(data)
    (here/'resources/arm.txt').write_bytes(Interior(True).joint(ARM)[1].encode())
