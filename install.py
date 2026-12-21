"""Version-specific, reversible ToLiss A320 and Calibra/Laminar A330 XP12 installation."""
import argparse, hashlib, json, re, shutil, subprocess
from pathlib import Path
from hardware import generate,patch_acf,patch_cockpit,patch_a330

ROOT=Path(__file__).resolve().parent
OUT=ROOT/'build'
BACKUP=ROOT/'backups'/'before-hcu'
A320_BASE=BACKUP
NATIVE=BACKUP.parent/'before-native-switch'
PLUGIN='plugins/ToLissHUD/'
EXPECTED={
    'a320.acf':'A310CD32D755ABAA122DF900F8709E30B59CDAC9BF9D16E0F743E8C7C5BAAB77',
    'a320_StdDef.acf':'5FA422F6E308BEDEFBB4A20636BA1FAF6D81A42E7770FA7C67871FC312ABE3B7',
    'cockpit_INN.obj':'1270509E8F1739F5C3971411FDD70BB539BA9BEEE235AEBFB9DC7D211649147C'
}
A332={
    'A330-200.acf':'6C74FA35280ED2B1A9E983BCE3037D6B1F22236E72FF43B3C8EB0C044C8920EE',
    'objects/cockpit/A330_cockpit.obj':'724F70C2AA699BBB0088C94FF8F4F03751343B343DD7769B784E16ED4B9BE3AF'
}
A333={
    'A330.acf':'B48DCC23E0D2088B937F516531D5B12ACF58E3D3D28BC4FCCD9AD7B625EDA0CC',
    'objects/cockpit/A330_cockpit.obj':'9864AAFE13E3A744628C5C07584D38770832ABCEB82305FDE60C231D32544AEF'
}
def sha(data):
    return hashlib.sha256(data).hexdigest().upper()

def validate_obj(data):
    text=data.decode('latin1')
    nv,ni=map(int,re.search(r'POINT_COUNTS\s+(\d+)\s+0\s+0\s+(\d+)',text).groups())
    ids=[int(x) for line in text.splitlines() if line.startswith('IDX') for x in line.split()[1:]]
    assert len(ids)==ni and 0<=min(ids)<=max(ids)<nv
    assert len(re.findall(r'^VT\s',text,re.M))==nv
    depth=0
    for line in text.splitlines():
        l=line.strip()
        depth+=(l=='ANIM_begin')-(l=='ANIM_end')
        assert depth>=0
        if l.startswith('TRIS'):
            start,n=map(int,l.split()[1:3])
            assert n%3==0 and start+n<=ni
    assert depth==0

def stage(a):
    if not (OUT/'runways.txt').is_file(): raise RuntimeError('Generate runways.txt first')
    lr330=EXPECTED is A333
    calibra=lr330 or EXPECTED is A332
    assets=OUT/'calibra' if calibra else OUT
    assets.mkdir(exist_ok=True)
    generate(assets,calibra)
    files={}
    for name,digest in EXPECTED.items():
        original=(a/name).read_bytes()
        if sha(original)!=digest: raise RuntimeError(f'Unexpected starting version of {name}')
        if name.endswith('.acf'):
            data=patch_a330(original,43 if lr330 else 64) if calibra else patch_acf(original)
            count=45 if lr330 else 66 if calibra else 53
            assert data.count(f'P _obja/count {count}\n'.encode())==1
            assert data.count(b'_v10_att_file_stl ToLissHUD')==2
            assert len(re.findall(rb'^P _obja/\d+/_v10_att_file_stl ',data,re.M))==count
        else:
            data=patch_cockpit(original,calibra)
            validate_obj(data)
            for side in [] if calibra else [b'calibra/efis/range_capt',b'calibra/efis/range_fo']:
                assert data.count(side)==original.count(side)>0
            for name_ref in [b'xwind',b'brightness',b'declutter',b'stow_toggle']:
                assert data.count(b'ToLissHUD/'+name_ref+b' ')==1
            assert data.count(b'ToLissHUD/stow\r\n')==2  # arm and latch
        files[name]=data
    for name in ['ToLissHUD.obj','ToLissHUDGlass.obj','ToLissHUD.png','ToLissHUD_LIT.png']:
        data=(assets/name).read_bytes()
        if name.endswith('.obj'): validate_obj(data)
        files['objects/'+name]=data
    files[PLUGIN+'64/win.xpl']=(OUT/'Release/win.xpl').read_bytes()
    if (a/PLUGIN/'win_x64/win.xpl').exists():
        files[PLUGIN+'win_x64/win.xpl']=None
    files[PLUGIN+'runways.txt']=(OUT/'runways.txt').read_bytes()
    return files

def write(path,data):
    if data is None:
        if path.exists(): path.unlink()
        return
    path.parent.mkdir(parents=True,exist_ok=True)
    tmp=path.with_suffix(path.suffix+'.hud-new')
    with tmp.open('xb') as out: out.write(data)
    tmp.replace(path)
    if sha(path.read_bytes())!=sha(data): raise IOError(path)

def change(a,files):
    prior={name:(a/name).read_bytes() if (a/name).exists() else None for name in files}
    done=[]
    try:
        for name,data in files.items():
            done.append(name)
            write(a/name,data)
    except BaseException:
        for name in reversed(done): write(a/name,prior[name])
        raise

def install(a,files,*,native_switch=False):
    if BACKUP.exists(): raise RuntimeError('Backup exists. Restore before applying again.')
    for name in files:
        if not native_switch and name not in EXPECTED and name not in [PLUGIN+'win_x64/win.xpl',PLUGIN+'README.md'] and (a/name).exists():
            raise RuntimeError('Unexpected existing file '+name)
    BACKUP.mkdir(parents=True)
    manifest={'root':str(a),'before':{},'after':{}}
    for name,data in files.items():
        if (a/name).exists():
            path=BACKUP/name
            path.parent.mkdir(parents=True,exist_ok=True)
            shutil.copy2(a/name,path)
            manifest['before'][name]=sha(path.read_bytes())
        manifest['after'][name]=sha(data) if data is not None else None
    (BACKUP/'manifest.json').write_text(json.dumps(manifest,indent=2))
    change(a,files)

def switch_native(a):
    """Migrate the local build 1696 native HUD setup, retaining its own restore point."""
    fbw='plugins/AirbusFBW_A320_XP11/win_x64/AirbusFBW_A320_XP11.xpl'
    if BACKUP!=NATIVE or str(a)!=json.loads((A320_BASE/'manifest.json').read_bytes())['root']:
        raise RuntimeError('Not the local A320 installation')
    for name,digest in {
        'a320.acf':'1DAEEFE4B39A4DB39185FCAAA00DC69AC90A1B192ED4F45524E9DB2E7974B4BC',
        'a320_StdDef.acf':'CAFE514F7E79E3749681E8FF148CC98643C524C4B8562EEAED9AD7D52034B282',
        'cockpit_INN.obj':'C9BFF29CE11A9C4B84550AA3E2F24CE138D277C972B287D06984AD92983C17D2',
        fbw:'7261C1B6C0F9F6808C24DD7E0B451AD3CDD11E6DD30AF6F2DDCAE0E2164A7194',
    }.items():
        if sha((a/name).read_bytes())!=digest: raise RuntimeError('Unexpected native version: '+name)
    original=(ROOT/'backups/fbw-hud-1696'/Path(fbw).name).read_bytes()
    if sha(original)!='D28C84CC48B3BB4D0327C1C66921B1F68D35C6DFECAB4B92C231B6041FA2836B':
        raise RuntimeError('Unexpected original FBW version')
    files=stage(A320_BASE)
    files[fbw]=original
    for name in ('64/win.xpl','win_x64/win.xpl','lr-a333.ini','calibra-a332.ini'):
        if (a/PLUGIN/name).exists(): raise RuntimeError('Conflicting plugin file: '+name)
    install(a,files,native_switch=True)

def update_plugin(a,hardware=False):
    """Keep the original uninstall baseline across model and plugin upgrades."""
    import time
    manifest_path=BACKUP/'manifest.json'
    original=manifest_path.read_bytes()
    manifest=json.loads(original)
    if str(a)!=manifest['root']: raise RuntimeError('Aircraft path mismatch')
    updates={PLUGIN+'64/win.xpl':(OUT/'Release/win.xpl').read_bytes()}
    if hardware:
        base=A320_BASE if BACKUP==NATIVE else BACKUP
        updates.update({k:v for k,v in stage(base).items() if k in EXPECTED or k.startswith('objects/')})
        for name in manifest['after']:
            if name.startswith('objects/ToLissHUD') and name not in updates and name not in manifest['before']:
                updates[name]=None
    before={name:(a/name).read_bytes() if (a/name).exists() else None for name in updates}
    for name,data in before.items():
        if (sha(data) if data is not None else None)!=manifest['after'].get(name):
            raise RuntimeError('Changed after installation: '+name)
    if before==updates: return
    snapshot=BACKUP.parent/(('before-hud-' if hardware else 'before-plugin-')+str(time.time_ns()))
    snapshot.mkdir()
    write(snapshot/'manifest.json',original)
    for name,data in before.items():
        if data is not None: write(snapshot/name,data)
        if updates[name] is None: del manifest['after'][name]
        else: manifest['after'][name]=sha(updates[name])
    try:
        change(a,updates)
        write(manifest_path,json.dumps(manifest,indent=2).encode())
    except BaseException:
        change(a,before)
        if manifest_path.read_bytes()!=original: write(manifest_path,original)
        raise
    print('Snapshot',snapshot)

def restore(a):
    manifest=json.loads((BACKUP/'manifest.json').read_text())
    if str(a)!=manifest['root']: raise RuntimeError('Aircraft path mismatch')
    files={}
    for name,digest in manifest['after'].items():
        if (sha((a/name).read_bytes()) if (a/name).exists() else None)!=digest:
            raise RuntimeError('Changed after installation: '+name)
        data=None
        if name in manifest['before']:
            data=(BACKUP/name).read_bytes()
            if sha(data)!=manifest['before'][name]: raise RuntimeError('Damaged backup: '+name)
        files[name]=data
    change(a,files)
    import time
    BACKUP.rename(BACKUP.with_name('restored-'+str(time.time_ns())))

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('action',choices=['check','install','restore','update-plugin','update-hud','switch-native'])
    parser.add_argument('aircraft',type=Path)
    args=parser.parse_args()
    a=args.aircraft.resolve()
    if (a/'A330.acf').is_file():
        EXPECTED=A333
        BACKUP=ROOT/'backups'/'before-lr-a333'
    elif (a/'A330-200.acf').is_file():
        EXPECTED=A332
        BACKUP=ROOT/'backups'/'before-calibra-a332'
    elif args.action=='switch-native' or NATIVE.exists():
        BACKUP=NATIVE
    if args.action!='check' and b'X-Plane.exe' in subprocess.check_output(['tasklist','/FI','IMAGENAME eq X-Plane.exe']):
        raise RuntimeError('X-Plane is running')
    if args.action=='switch-native': switch_native(a)
    elif args.action=='restore': restore(a)
    elif args.action=='update-plugin': update_plugin(a)
    elif args.action=='update-hud': update_plugin(a,True)
    else:
        files=stage(a)
        for name,data in files.items():
            if data is not None: print(name,len(data),sha(data)[:12])
        if args.action=='install': install(a,files)
    print(args.action,'OK')
