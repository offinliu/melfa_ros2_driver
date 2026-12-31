"""rt-toolbox3/01_preflight: is the simulator configured, reachable and safe to drive?

    _tools/in_wsl.sh rt_preflight.py runs/<run>
"""
import shutil
import subprocess
import sys

from melfa_bringup.robot_config import ConfigError, get_model, resolve_controller_type

from rt_lib import offline_build_passed, simulator_address
from stagelib import Stage

stage = Stage(sys.argv, 'rt-toolbox3', '01_preflight')
cfg = stage.cfg

ok, where = offline_build_passed()
stage.result('offline 01_build passed for this commit', ok,
             f'in {where}' if ok else f'no offline run of {where} with 01_build passing; run the offline pipeline first')

enabled = cfg.get('RT_ENABLED', 'false').lower() == 'true'
stage.result('RT ToolBox3 simulator available on this PC', enabled,
             'RT_ENABLED=true' if enabled else
             'RT_ENABLED=false in setup/local.env: install and set up RT ToolBox3, then answer setup/questionnaire.md')
if not enabled:
    stage.finish()

host, ports, problem = simulator_address(cfg)
stage.result('simulator address is the Windows host (safety)', not problem,
             problem or f'{host}, port(s) {ports}')

try:
    info = get_model(cfg['RT_MODEL'])
    ctype = resolve_controller_type(info, cfg['RT_CONTROLLER_TYPE'])
    info2 = get_model(cfg['RT_MODEL_2'])
    ctype2 = resolve_controller_type(info2, cfg['RT_CONTROLLER_TYPE_2'])
    stage.result('RC1 and RC2 model/controller types are valid', True,
                 f"rc1 {info['name']} with {ctype}; rc2 {info2['name']} with {ctype2}")
except (ConfigError, KeyError) as e:
    stage.result('RC1 and RC2 model/controller types are valid', False, str(e))

if host and not problem:
    ping = subprocess.run(['ping', '-c', '1', '-W', '2', host], capture_output=True, text=True)
    stage.note(f"ping {host}: {'answered' if ping.returncode == 0 else 'no answer (Windows often blocks ping; not a failure)'}")
    port_list = ','.join(f"'{p}'" for p in ports)
    ps = ('$r = Get-NetFirewallPortFilter -Protocol UDP | Where-Object { $_.LocalPort -in @(' + port_list + ') } '
          '| Get-NetFirewallRule | Where-Object { $_.Enabled -eq \'True\' -and $_.Direction -eq \'Inbound\' '
          '-and $_.Action -eq \'Allow\' }; '
          '$a = Get-NetFirewallRule -Direction Inbound -Action Allow | Where-Object { $_.Enabled -eq \'True\' '
          '-and ($_.DisplayName -like \'*RT*ToolBox*\' -or $_.DisplayName -like \'*MELFA*\') }; '
          '"port_rules=$(@($r).Count) app_rules=$(@($a).Count)"')
    powershell = shutil.which('powershell.exe') or \
        '/mnt/c/Windows/System32/WindowsPowerShell/v1.0/powershell.exe'
    try:
        # Listing firewall rules is slow (about a minute on this PC).
        out = subprocess.run([powershell, '-NoProfile', '-Command', ps],
                             capture_output=True, text=True, timeout=180).stdout.strip()
        stage.note(f'Windows Firewall inbound allow rules for UDP {ports}, and for RT ToolBox3 by name: {out or "?"}. '
                   'If both are 0, RT ToolBox3 may not receive the driver\'s packets.')
    except (OSError, subprocess.TimeoutExpired) as e:
        stage.note(f'Could not query Windows Firewall from WSL ({type(e).__name__}).')

stage.finish(person=(f"On Windows, RT ToolBox3 RC1 is running the {cfg.get('RT_MODEL')} project with controller "
                     f"type {cfg.get('RT_CONTROLLER_TYPE')}, and RC2 is running the {cfg.get('RT_MODEL_2')} "
                     f"project with controller type {cfg.get('RT_CONTROLLER_TYPE_2')}; both simulators are "
                     f"started, and real-time external control listens on UDP port(s) {cfg.get('RT_PORTS')}."))
