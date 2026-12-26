"""Interactive launcher. Stores explicitly supplied settings on this laptop only."""
import ipaddress
import json
import subprocess
import sys
from pathlib import Path

root = Path(__file__).resolve().parent
config = root / 'local-settings.json'
saved = json.loads(config.read_text()) if config.exists() else {}
args = [sys.executable, 'server.py']
print('1  Dashboard, camera, localization and simulation (default)')
print('2  Bench pulses with all wheels raised')
print('3  Live trajectories on clear floor with verified drive and phone')
print('4  All controls (bench and live, one operation at a time)')
mode = input('Choose 1, 2, 3 or 4 [1] > ').strip() or '1'
if mode not in ('1','2','3','4'):
    raise SystemExit('Unknown mode')
old = saved.get('phone','')
phone = input(f'Phone Wi-Fi IPv4 [{old or "automatic"}] > ').strip() or old
if phone:
    ipaddress.IPv4Address(phone)
    args += ['--phone', phone]
    saved['phone'] = phone
if mode != '1':
    args += ['--bench' if mode=='2' else '--all' if mode=='4' else '--motors']
    old = saved.get('pwm','')
    print('Use only a setting checked for motor current, driver and load.')
    print('Type OFF to clear it and disable turns. Blank keeps the displayed setting.')
    setting = input(f'Approved pivot PWM [{old or "OFF"}] > ').strip() or old
    if setting and setting.upper() != 'OFF':
        if not setting.isdecimal() or not 1 <= int(setting) <= 200:
            raise SystemExit('Outside the firmware range.')
        args += ['--pivot-pwm',setting,'--pivot-max','200']
        saved['pwm'] = setting
    else:
        saved.pop('pwm',None)
        if mode in ('3','4'):
            config.write_text(json.dumps(saved))
            raise SystemExit('Verify pivot drive first. Use mode 2 for bench tests.')
config.write_text(json.dumps(saved))
raise SystemExit(subprocess.call(args,cwd=root))
